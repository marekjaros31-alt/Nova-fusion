package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;

/**
 * Fyzicky ovladac MAROS RC Remote v simulaci: telefon si pres UDP 4221 rekne o kanaly ({"cmd":"rcsub"} broadcastem, pak primo) a dostava je 50x za s.
 * Pouzije se jen, kdyz ma ovladac vybrano "Simulace" (tgt 0) - paky, ktere prave ridi skutecny stroj, simulaci neovladaji.
 * Kanaly: CH1 naklon, CH2 sklon (od sebe = vic), CH3 plyn, CH4 smer. Cista Java (test RcInputTest).
 */
public final class RcInput implements Runnable {
    public static final int PORT = 4221; static final long FRESH = 400;
    final int[] us = new int[16]; private volatile long at; volatile int target = -1; public volatile String name = "";
    private volatile boolean run; private volatile DatagramSocket sock; int port = PORT; String host = "255.255.255.255";

    public synchronized void open() { if (run) return; run = true; new Thread(this, "rc-remote").start(); }
    public synchronized void close() { run = false; at = 0; DatagramSocket s = sock; if (s != null) s.close(); }
    static long now() { return System.nanoTime() / 1000000; }
    /** Ovladac posila a ma vybranou simulaci. */
    public boolean active() { return at != 0 && now() - at < FRESH && target == 0; }

    boolean parse(String s) {
        try {
            JSONObject o = new JSONObject(s); if (!"rc".equals(o.optString("maros"))) return false; JSONArray a = o.optJSONArray("ch"); if (a == null || a.length() < 4) return false;
            synchronized (us) { for (int i = 0; i < us.length; i++) us[i] = Math.max(988, Math.min(2012, i < a.length() ? a.optInt(i, 1500) : 1500)); }
            name = o.optString("name", "RC"); target = o.optInt("tgt", 0); at = Math.max(1, now()); return true;
        } catch (Exception e) { return false; }
    }
    private float ax(int i) { synchronized (us) { return (us[i] - 1500) / 512f; } }
    public float roll() { return ax(0); }
    public float pitch() { return ax(1); }
    public float yaw() { return ax(3); }
    /** Plyn 0..1. */
    public float thr() { synchronized (us) { return (us[2] - 988) / 1024f; } }

    /**
     * Paky simulace {leva x, leva y, prava x, prava y, plynova paka letadla nebo -1}. Pozemni stroje: jizda pravou pakou (vraci se do stredu), plyn by po zapnuti couval.
     * Letadla: plyn je primo plynova paka. Dron a vrtulnik: plyn od kraje ke kraji, stred = drzet vysku; u stredu mala necitlivost, protoze paka se nevraci.
     */
    public float[] sticks(boolean ground, boolean plane, boolean direct) {
        float t = thr() * 2 - 1; if (!direct) t = Math.abs(t) < 0.08f ? 0 : (t - Math.signum(t) * 0.08f) / 0.92f;
        if (ground) return new float[] { 0, pitch(), roll(), 0, -1 };
        if (plane) return new float[] { yaw(), 0, roll(), pitch(), thr() };
        return new float[] { yaw(), t, roll(), pitch(), -1 };
    }

    public void run() {
        byte[] hello = "{\"cmd\":\"rcsub\"}".getBytes(), b = new byte[1000]; InetAddress to = null;
        while (run) {
            DatagramSocket s = null;
            try {
                s = new DatagramSocket(); s.setBroadcast(true); s.setSoTimeout(250); sock = s; long last = 0;
                while (run) {
                    long t = now(); if (at == 0 || t - at > 1500) to = null;
                    if (t - last > 700) { last = t; s.send(new DatagramPacket(hello, hello.length, to != null ? to : InetAddress.getByName(host), port)); }
                    DatagramPacket p = new DatagramPacket(b, b.length);
                    try { s.receive(p); } catch (java.net.SocketTimeoutException e) { continue; }
                    if (to != null && !to.equals(p.getAddress())) continue;
                    if (parse(new String(b, 0, p.getLength(), "UTF-8"))) to = p.getAddress();
                }
            } catch (Exception e) { try { Thread.sleep(1500); } catch (InterruptedException x) { return; } }                  // bez site: zkouset dal
            finally { if (s != null) s.close(); }
        }
    }
}
