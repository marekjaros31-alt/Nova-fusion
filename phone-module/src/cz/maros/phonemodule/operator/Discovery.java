package cz.maros.phonemodule.operator;

import android.content.Context;
import android.net.wifi.WifiManager;
import android.os.Handler;
import android.os.SystemClock;

import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetSocketAddress;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Listens for MAROS module beacons (UDP broadcast port 4210). */
public class Discovery extends Thread {
    public volatile int badPackets;   // zahozene vadne pakety (prijem bezi dal)

    public static class Device {
        public String ip, name, ver;
        public int port;
        public long seen;
        public String url() { return "http://" + ip + ":" + port; }
        public String label() { return name + "  " + ip + "  v" + ver; }
    }

    public interface Listener {
        void onDevices(List<Device> list);
    }

    private static final int PORT = 4210;
    private static final long FORGET_MS = 10000;

    private final Handler main;
    private final Listener listener;
    private final WifiManager.MulticastLock lock;
    private final Map<String, Device> devices = new LinkedHashMap<String, Device>();
    private volatile boolean run = true;
    private DatagramSocket sock;

    public Discovery(Context ctx, Handler main, Listener l) {
        super("maros-discovery");
        setDaemon(true);
        this.main = main;
        this.listener = l;
        WifiManager wm = (WifiManager) ctx.getApplicationContext().getSystemService(Context.WIFI_SERVICE);
        lock = wm.createMulticastLock("maros-discovery");
        lock.setReferenceCounted(false);
    }

    public void quit() {
        run = false;
        if (sock != null) sock.close();
        if (lock.isHeld()) lock.release();
    }

    public void run() {
        try { lock.acquire(); } catch (Throwable ignored) { }
        byte[] buf = new byte[1500];
        while (run) {
            try {
                if (sock == null) {
                    DatagramSocket s = new DatagramSocket(null);
                    s.setReuseAddress(true);
                    s.setBroadcast(true);
                    s.setSoTimeout(2000);
                    s.bind(new InetSocketAddress(PORT));
                    sock = s;
                }
                DatagramPacket p = new DatagramPacket(buf, buf.length);
                try {
                    sock.receive(p);
                    handle(new String(p.getData(), 0, p.getLength(), "UTF-8"), p.getAddress().getHostAddress());
                } catch (java.net.SocketTimeoutException ignored) { } catch (RuntimeException bad) { badPackets++; }   // vadny paket zahodit, socket drzet (jinak novy bind na stejnem portu uz nic nedostane)
                expire();
            } catch (Exception e) {
                if (sock != null) sock.close();
                sock = null;
                RemoteApi.sleepMs(2000);
            }
        }
        if (sock != null) sock.close();
    }

    private void handle(String msg, String from) {
        try {
            JSONObject o = new JSONObject(msg);
            if (!o.has("maros")) return;
            String ip = o.optString("ip", from);
            if (ip.length() == 0 || ip.equals("0.0.0.0")) ip = from;
            Device d;
            boolean changed;
            synchronized (devices) {
                d = devices.get(ip);
                changed = d == null;
                if (d == null) { d = new Device(); devices.put(ip, d); }
                d.ip = ip;
                d.name = o.optString("name", "MAROS");
                d.port = o.optInt("http", 8080);
                String v = o.optString("ver", "?");
                if (!v.equals(d.ver)) changed = true;
                d.ver = v;
                d.seen = SystemClock.uptimeMillis();
            }
            if (changed) publish();
        } catch (Exception ignored) { }
    }

    private void expire() {
        boolean changed = false;
        long now = SystemClock.uptimeMillis();
        synchronized (devices) {
            List<String> dead = new ArrayList<String>();
            for (Device d : devices.values()) if (now - d.seen > FORGET_MS) dead.add(d.ip);
            for (String ip : dead) devices.remove(ip);
            changed = !dead.isEmpty();
        }
        if (changed) publish();
    }

    private void publish() {
        final List<Device> l;
        synchronized (devices) { l = new ArrayList<Device>(devices.values()); }
        main.post(new Runnable() { public void run() { listener.onDevices(l); } });
    }
}
