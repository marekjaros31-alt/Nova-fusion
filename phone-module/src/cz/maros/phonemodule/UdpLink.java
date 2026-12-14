package cz.maros.phonemodule;

import android.content.Context;
import android.net.DhcpInfo;
import android.net.wifi.WifiManager;
import android.os.SystemClock;

import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;

/**
 * UDP side of the module:
 *  - port 4210: discovery beacon every 2 s (cockpits / PC app find the phone)
 *  - port 4211: drive / control commands forwarded from the web GUI to the robot
 *    side (broadcast), with a dead-man stop when the GUI stops sending.
 */
public class UdpLink implements Runnable {

    public static final int BEACON_PORT = 4210;
    public static final int CONTROL_PORT = 4211;
    public static final int CHASSIS_PORT = 4212;   // odpoved podvozku (phone_drive.h v Robot007 / RC auto)
    private static final long DEADMAN_MS = 600;

    private final WifiManager wifi;
    private final String version;
    private final int httpPort;
    private volatile boolean running;
    private Thread thread;
    private DatagramSocket sock;

    private volatile float driveX, driveY;
    private volatile long lastDrive;
    private volatile boolean driveActive;
    private volatile long sentCommands;
    private volatile String chassisJson;          // posledni odpoved podvozku
    private volatile long chassisAt;
    private Thread chassisThread;
    private DatagramSocket chassisSock;

    public UdpLink(Context ctx, String version, int httpPort) {
        this.wifi = (WifiManager) ctx.getSystemService(Context.WIFI_SERVICE);
        this.version = version;
        this.httpPort = httpPort;
    }

    public synchronized void start() {
        if (running) return;
        running = true;
        thread = new Thread(this, "udp-link");
        thread.setDaemon(true);
        thread.start();
        chassisThread = new Thread(new Runnable() { public void run() { chassisLoop(); } }, "udp-chassis");
        chassisThread.setDaemon(true);
        chassisThread.start();
    }

    /** Prijem odpovedi podvozku na portu 4212: {"maros":"chassis","name":..,"l":..,"r":..,"cockpit":..}. */
    private void chassisLoop() {
        byte[] buf = new byte[512];
        while (running) {
            try {
                DatagramSocket s = new DatagramSocket(null);
                s.setReuseAddress(true);
                s.setSoTimeout(1000);
                s.bind(new java.net.InetSocketAddress(CHASSIS_PORT));
                chassisSock = s;
                while (running) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length);
                        s.receive(p);
                        String m = new String(p.getData(), 0, p.getLength(), "UTF-8");
                        if (m.indexOf("\"chassis\"") >= 0) { chassisJson = m; chassisAt = SystemClock.uptimeMillis(); }
                    } catch (java.net.SocketTimeoutException ignored) { }
                }
                s.close();
            } catch (Exception e) {
                try { Thread.sleep(2000); } catch (InterruptedException ignored) { }
            }
        }
    }

    /** Stav podvozku pro GUI, nebo null (zadny podvozek zatim neodpovedel). */
    public JSONObject chassis() {
        String j = chassisJson;
        if (j == null) return null;
        try {
            JSONObject o = new JSONObject(j);
            o.put("ageMs", SystemClock.uptimeMillis() - chassisAt);
            return o;
        } catch (Exception e) {
            return null;
        }
    }

    public synchronized void stop() {
        running = false;
        if (sock != null) sock.close();
        if (chassisSock != null) chassisSock.close();
    }

    /** x = turn (-1..1), y = forward (-1..1). */
    public void drive(float x, float y) {
        driveX = clamp(x);
        driveY = clamp(y);
        lastDrive = SystemClock.uptimeMillis();
        driveActive = true;
        sendControl(driveJson(driveX, driveY));
    }

    public void command(String cmd) {
        try {
            JSONObject o = new JSONObject();
            o.put("src", "maros-phone");
            o.put("cmd", cmd);
            sendControl(o.toString());
        } catch (Exception ignored) { }
    }

    /** Kalibrace IMU podvozku z panelu IMU: N = chassis_imu.h CMD_* (1 start kalibrace kompasu ... 10 orientace z YAML). 3x kvuli UDP. */
    public void imu(int op) {
        String j = "{\"src\":\"maros-phone\",\"cmd\":\"imu\",\"op\":" + op + "}";
        for (int i = 0; i < 3; i++) sendControl(j);
    }

    /** Jizda na kurz (podvozek s IMU): natocit na kurz h [deg] a jet vykonem p (-1..1, 0 = jen natocit). Plati 600 ms - opakovat. */
    public void heading(float h, float p) {
        lastDrive = SystemClock.uptimeMillis();
        driveActive = false;                  // kurz vede podvozek, ne joystick (nepřepisovat ho nulovým povelem)
        sendControl("{\"src\":\"maros-phone\",\"cmd\":\"hdg\",\"h\":" + Math.round(h * 10) / 10.0 + ",\"p\":" + Math.round(clamp(p) * 100) / 100.0 + "}");
    }

    /** Drzeni smeru z IMU v podvozku zap / vyp (pamatuje si ho podvozek). */
    public void hold(boolean on) {
        String j = "{\"src\":\"maros-phone\",\"cmd\":\"hold\",\"on\":" + (on ? 1 : 0) + "}";
        for (int i = 0; i < 3; i++) sendControl(j);
    }

    public long getSentCommands() { return sentCommands; }

    static float clamp(float v) { return v < -1 ? -1 : (v > 1 ? 1 : v); }

    static String driveJson(float x, float y) {
        return "{\"src\":\"maros-phone\",\"cmd\":\"drive\",\"x\":" + Math.round(x * 100) / 100.0
                + ",\"y\":" + Math.round(y * 100) / 100.0 + "}";
    }

    /** Called from HTTP worker threads (never from the main thread). */
    private void sendControl(String json) {
        send(json, CONTROL_PORT);
        sentCommands++;
    }

    private void send(String msg, int port) {
        DatagramSocket s = sock;
        if (s == null) return;
        try {
            byte[] d = msg.getBytes("UTF-8");
            s.send(new DatagramPacket(d, d.length, broadcastAddress(), port));
        } catch (Exception ignored) { }
    }

    private String beacon(String ip, boolean vpn) {
        StringBuilder ips = new StringBuilder();
        for (NetInfo.If f : NetInfo.list()) { if (ips.length() > 0) ips.append(','); ips.append('"').append(f.ip).append('"'); }
        return "{\"maros\":\"phone-module\",\"name\":\"MAROS Phone\",\"ver\":\"" + version
                + "\",\"ip\":\"" + ip + "\",\"http\":" + httpPort + ",\"ips\":[" + ips + "]" + (vpn ? ",\"via\":\"vpn\"" : "")
                + ",\"services\":[\"camera\",\"imu\",\"gps\",\"files\",\"control\",\"lidar\",\"pantilt\",\"slam\",\"nav\"]}";
    }

    private InetAddress broadcastAddress() throws Exception {
        DhcpInfo dh = wifi.getDhcpInfo();
        if (dh != null && dh.ipAddress != 0 && dh.netmask != 0) {
            int bc = (dh.ipAddress & dh.netmask) | ~dh.netmask;
            byte[] q = new byte[4];
            for (int k = 0; k < 4; k++) q[k] = (byte) ((bc >> (k * 8)) & 0xff);
            return InetAddress.getByAddress(q);
        }
        return InetAddress.getByName("255.255.255.255");
    }

    public void run() {
        try {
            sock = new DatagramSocket();
            sock.setBroadcast(true);
        } catch (Exception e) {
            running = false;
            return;
        }
        long nextBeacon = 0;
        while (running) {
            long now = SystemClock.uptimeMillis();
            if (now >= nextBeacon) {
                nextBeacon = now + 2000;
                String ip = SensorHub.ipString(wifi.getConnectionInfo() != null ? wifi.getConnectionInfo().getIpAddress() : 0);
                send(beacon(ip, false), BEACON_PORT);
                // i do ZeroTier / VPN siti (broadcast rozhrani), s IP adresou v teto siti
                for (NetInfo.If f : NetInfo.list()) {
                    if (!f.vpn || f.bcast == null) continue;
                    try {
                        byte[] d = beacon(f.ip, true).getBytes("UTF-8");
                        sock.send(new DatagramPacket(d, d.length, f.bcast, BEACON_PORT));
                    } catch (Exception ignored) { }
                }
            }
            // dead-man: GUI stopped sending drive commands -> send stop once
            if (driveActive && now - lastDrive > DEADMAN_MS) {
                driveActive = false;
                driveX = 0;
                driveY = 0;
                send(driveJson(0, 0), CONTROL_PORT);
            }
            try { Thread.sleep(100); } catch (InterruptedException ignored) { }
        }
        if (sock != null) sock.close();
        sock = null;
    }
}
