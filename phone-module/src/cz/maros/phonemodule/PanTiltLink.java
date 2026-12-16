package cz.maros.phonemodule;

import android.os.SystemClock;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;

/**
 * Pan-Tilt hlava (pan-tilt-head.yaml + pan_tilt_wifi.h) po Wi-Fi: stejne ramce jako s kokpitem (pan_tilt_link.h).
 *  - telemetrie C8 (71 B) z hlavy na UDP 4214 (hlava modul zna z jeho beaconu),
 *  - povel C9 (16 B) z modulu do hlavy na UDP 4215, opakovane 5x/s, dokud je otevrene GUI (hlava jinak po 1,5 s ztrati spojeni a drzi polohu).
 * Kdo hlavu ridi, rozhoduje hlava stejne jako mezi kokpity: drzi ten, kdo ridi; novy povel (zmena seq) prebira.
 */
public class PanTiltLink implements Runnable {
    public volatile int badPackets;   // zahozene vadne pakety (prijem bezi dal)

    public static final int TLM_PORT = 4214, CTL_PORT = 4215;
    static final int TLM_LEN = 71, TLM_LEN_V1 = 63, CTL_LEN = 16;
    static final int F_SERVO = 0x01, F_HOLD = 0x02, F_SCAN = 0x04, F_TRACK = 0x08, F_CLEAR = 0x10;
    private static final long KEEPALIVE_MS = 3000;   // GUI se musi ozyvat (SSE), jinak se povely prestanou posilat
    private static final int OFF_FRAMES = 5;           // po vypnuti serv jeste 5 ramcu "vypnuto"

    private volatile boolean running;
    private Thread rxThread, txThread;
    private DatagramSocket rxSock, txSock;

    private final Object lock = new Object();
    // telemetrie
    private JSONObject tlm;
    private long tlmAt;
    private InetAddress headAddr;
    private long frames, bad;
    // povel
    private int seq = 1, flags, pan10, tilt10, speed = 40;
    private int offLeft;
    private long lastClient;
    private long sentC9;

    public synchronized void start() {
        if (running) return;
        running = true;
        rxThread = new Thread(this, "pantilt-rx");
        rxThread.setDaemon(true);
        rxThread.start();
        txThread = new Thread(new Runnable() { public void run() { txLoop(); } }, "pantilt-tx");
        txThread.setDaemon(true);
        txThread.start();
    }

    public synchronized void stop() {
        running = false;
        if (rxSock != null) rxSock.close();
        if (txSock != null) txSock.close();
    }

    // ------------------------------------------------------------ ramce (staticke kvuli testu proti C++)

    static int xor8(byte[] p, int n) { int x = 0; for (int i = 0; i < n; i++) x ^= p[i] & 0xff; return x; }
    static int s16(byte[] d, int i) { return (short) ((d[i] & 0xff) | ((d[i + 1] & 0xff) << 8)); }
    static int u16(byte[] d, int i) { return (d[i] & 0xff) | ((d[i + 1] & 0xff) << 8); }
    static long u32(byte[] d, int i) { return (d[i] & 0xffL) | ((d[i + 1] & 0xffL) << 8) | ((d[i + 2] & 0xffL) << 16) | ((d[i + 3] & 0xffL) << 24); }
    static int clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

    /** C9 jako encode_control() v pan_tilt_link.h. */
    static byte[] encodeControl(int seq, int flags, int pan10, int tilt10, int speedDps) {
        byte[] o = new byte[CTL_LEN];
        o[0] = (byte) 0xC9; o[1] = 'P'; o[2] = 'T'; o[3] = (byte) seq; o[4] = (byte) flags;
        int p = clamp(pan10, -900, 900), t = clamp(tilt10, -450, 450);
        o[5] = (byte) p; o[6] = (byte) (p >> 8); o[7] = (byte) t; o[8] = (byte) (t >> 8);
        o[9] = (byte) -90; o[10] = (byte) 90; o[11] = (byte) -45; o[12] = (byte) 45;
        o[13] = (byte) clamp(speedDps, 1, 90); o[14] = 0;
        o[15] = (byte) xor8(o, 15);
        return o;
    }

    /** C8 jako decode_telemetry() v pan_tilt_link.h -> JSON pro GUI. null = neplatny ramec. */
    static JSONObject decodeTelemetry(byte[] d, int n) throws JSONException {
        if ((n != TLM_LEN && n != TLM_LEN_V1) || (d[0] & 0xff) != 0xC8 || d[1] != 'P' || d[2] != 'T') return null;
        if ((d[n - 1] & 0xff) != xor8(d, n - 1)) return null;
        JSONObject o = new JSONObject();
        int fl = d[8] & 0xff;
        o.put("seq", d[3] & 0xff);
        o.put("uptimeS", u32(d, 4) / 1000);
        o.put("ack", d[9] & 0xff);
        o.put("pan", s16(d, 10) / 10.0);
        o.put("tilt", s16(d, 12) / 10.0);
        int tof = u16(d, 14);
        if ((fl & 0x04) != 0 && tof != 0xFFFF) o.put("tofMm", tof);
        o.put("radar1Ok", (fl & 0x01) != 0);
        o.put("radar2Ok", (fl & 0x02) != 0);
        o.put("tofOk", (fl & 0x04) != 0);
        o.put("imuOk", (fl & 0x08) != 0);
        o.put("servoOk", (fl & 0x10) != 0);
        o.put("scan", (fl & 0x20) != 0);
        o.put("failsafe", (fl & 0x40) != 0);
        int c1 = Math.min(5, d[17] & 0xff);
        o.put("alarm", d[18] != 0);
        JSONArray r1 = new JSONArray();
        for (int i = 0; i < c1; i++) {
            int k = 19 + i * 5;
            JSONObject t = new JSONObject();
            t.put("ang", (int) d[k]);
            t.put("m", d[k + 1] & 0xff);
            t.put("dir", d[k + 2] & 0xff);
            t.put("kmh", d[k + 3] & 0xff);
            t.put("snr", d[k + 4] & 0xff);
            r1.put(t);
        }
        o.put("radar1", r1);
        int c2 = Math.min(5, d[44] & 0xff);
        JSONArray r2 = new JSONArray();
        for (int i = 0; i < c2; i++) {
            int k = 46 + i * 2;
            JSONObject t = new JSONObject();
            t.put("x", d[k] / 10.0);
            t.put("y", d[k + 1] / 10.0);
            r2.put(t);
        }
        o.put("radar2", r2);
        o.put("zones", d[45] & 0xff);
        if ((fl & 0x08) != 0) {
            o.put("roll", s16(d, 56) / 100.0);
            o.put("pitch", s16(d, 58) / 100.0);
            o.put("yaw", u16(d, 60) / 100.0);
        }
        if (n == TLM_LEN && (fl & 0x80) != 0) {
            o.put("hPa", Math.round(u32(d, 62) / 10.0) / 10.0);
            o.put("tempC", s16(d, 66) / 100.0);
            o.put("altM", s16(d, 68) / 10.0);
        }
        return o;
    }

    // ------------------------------------------------------------ prijem C8

    public void run() {
        byte[] buf = new byte[256];
        while (running) {
            try {
                DatagramSocket s = new DatagramSocket(null);
                s.setReuseAddress(true);
                s.setSoTimeout(1000);
                s.bind(new InetSocketAddress(TLM_PORT));
                rxSock = s;
                while (running) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length);
                        s.receive(p);
                        JSONObject o = decodeTelemetry(p.getData(), p.getLength());
                        synchronized (lock) {
                            if (o == null) { bad++; continue; }
                            tlm = o; tlmAt = SystemClock.uptimeMillis(); frames++;
                            headAddr = p.getAddress();
                        }
                    } catch (SocketTimeoutException ignored) { } catch (RuntimeException bad) { badPackets++; }   // vadny paket zahodit, socket drzet
                }
                s.close();
            } catch (Exception e) {
                try { Thread.sleep(2000); } catch (InterruptedException ignored) { }
            }
        }
    }

    // ------------------------------------------------------------ odesilani C9

    private void txLoop() {
        while (running) {
            try {
                if (txSock == null) txSock = new DatagramSocket();
                byte[] frame = null;
                InetAddress to;
                synchronized (lock) {
                    to = headAddr;
                    boolean clientAlive = SystemClock.uptimeMillis() - lastClient < KEEPALIVE_MS;
                    if (to != null && clientAlive && flags != 0) frame = encodeControl(seq, flags, pan10, tilt10, speed);
                    else if (to != null && offLeft > 0) { frame = encodeControl(seq, 0, pan10, tilt10, speed); offLeft--; }
                }
                if (frame != null) {
                    txSock.send(new DatagramPacket(frame, frame.length, to, CTL_PORT));
                    sentC9++;
                }
                Thread.sleep(200);
            } catch (Exception e) {
                try { Thread.sleep(1000); } catch (InterruptedException ignored) { }
            }
        }
    }

    /** GUI je otevrene (volano z /api/events). */
    public void keepAlive() { synchronized (lock) { lastClient = SystemClock.uptimeMillis(); } }

    /** Zmena povelu z GUI. null = beze zmeny. Kazda zmena zvysi seq (= novy povel, hlava ho prevezme od kokpitu). */
    public void command(Boolean servo, Boolean scan, Boolean track, Integer panDeg10, Integer tiltDeg10, boolean center) {
        synchronized (lock) {
            int f = flags;
            if (servo != null) f = servo ? (f | F_SERVO) : (f & ~(F_SERVO | F_SCAN | F_TRACK));
            if (scan != null) f = scan ? (f | F_SCAN | F_SERVO) : (f & ~F_SCAN);
            if (track != null) f = track ? (f | F_TRACK | F_SERVO) : (f & ~F_TRACK);
            if (panDeg10 != null) { pan10 = clamp(panDeg10, -900, 900); f |= F_SERVO; f &= ~F_SCAN; }
            if (tiltDeg10 != null) { tilt10 = clamp(tiltDeg10, -450, 450); f |= F_SERVO; f &= ~F_SCAN; }
            if (center) { pan10 = 0; tilt10 = 0; f |= F_SERVO; f &= ~F_SCAN; }
            boolean wasOn = flags != 0;
            flags = f;
            if (wasOn && f == 0) offLeft = OFF_FRAMES;
            seq = (seq + 1) & 0xff;
            lastClient = SystemClock.uptimeMillis();
        }
    }

    public JSONObject status() throws JSONException {
        synchronized (lock) {
            JSONObject o = new JSONObject();
            if (tlm != null) {
                o = new JSONObject(tlm.toString());
                o.put("ageMs", SystemClock.uptimeMillis() - tlmAt);
                o.put("from", headAddr != null ? headAddr.getHostAddress() : "");
            } else {
                o.put("ageMs", -1);
            }
            JSONObject c = new JSONObject();
            c.put("servo", (flags & F_SERVO) != 0);
            c.put("scan", (flags & F_SCAN) != 0);
            c.put("track", (flags & F_TRACK) != 0);
            c.put("pan", pan10 / 10.0);
            c.put("tilt", tilt10 / 10.0);
            c.put("seq", seq);
            c.put("sent", sentC9);
            c.put("mine", tlm != null && (tlm.optInt("ack", -1) == seq));   // hlava potvrdila nas posledni povel = ridime ji my
            o.put("cmd", c);
            o.put("frames", frames);
            o.put("bad", bad);
            return o;
        }
    }

    public boolean hasHead() { synchronized (lock) { return tlm != null; } }
}
