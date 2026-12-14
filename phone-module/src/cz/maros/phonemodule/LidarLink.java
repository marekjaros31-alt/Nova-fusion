package cz.maros.phonemodule;

import android.os.SystemClock;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;

/**
 * Prijem skenu z LiDAR Bridge (lidarbridge.yaml + lidar_wifi.h) po Wi-Fi.
 * Bridge zjisti modul z jeho beaconu (UDP 4210) a posila mu hotove otacky na UDP 4213:
 * "MLD1", seq, RPM/2, duty %, 0, pocet binu 360 (u16 LE), 360 x mm (u16 LE, 0 = bez navratu, uhel 0 = vpred, po smeru hodin).
 */
public class LidarLink implements Runnable {

    public static final int PORT = 4213;
    public static final int BINS = 360;
    static final int PKT_LEN = 10 + BINS * 2;

    private volatile boolean running;
    private Thread thread;
    private DatagramSocket sock;

    private final Object lock = new Object();
    private final int[] mm = new int[BINS];
    private int seq, rpm, duty;
    private long counter;          // roste s kazdou prijatou otackou
    private long at;               // uptime posledni otacky
    private String from = "";
    private long frames, bad;
    private float hzSmooth;

    public synchronized void start() {
        if (running) return;
        running = true;
        thread = new Thread(this, "lidar-link");
        thread.setDaemon(true);
        thread.start();
    }

    public synchronized void stop() {
        running = false;
        if (sock != null) sock.close();
    }

    /** Rozbor paketu (staticky kvuli testu na PC). Vraci false u cizich / poskozenych dat. */
    static boolean decode(byte[] d, int n, int[] out, int[] meta) {
        if (n != PKT_LEN || d[0] != 'M' || d[1] != 'L' || d[2] != 'D' || d[3] != '1') return false;
        if (((d[8] & 0xff) | ((d[9] & 0xff) << 8)) != BINS) return false;
        meta[0] = d[4] & 0xff;            // seq
        meta[1] = (d[5] & 0xff) * 2;      // rpm
        meta[2] = d[6] & 0xff;            // duty %
        for (int i = 0; i < BINS; i++) out[i] = (d[10 + i * 2] & 0xff) | ((d[11 + i * 2] & 0xff) << 8);
        return true;
    }

    public void run() {
        byte[] buf = new byte[1500];
        int[] tmp = new int[BINS];
        int[] meta = new int[3];
        while (running) {
            try {
                DatagramSocket s = new DatagramSocket(null);
                s.setReuseAddress(true);
                s.setSoTimeout(1000);
                s.bind(new InetSocketAddress(PORT));
                sock = s;
                while (running) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length);
                        s.receive(p);
                        if (!decode(p.getData(), p.getLength(), tmp, meta)) { bad++; continue; }
                        long now = SystemClock.uptimeMillis();
                        synchronized (lock) {
                            System.arraycopy(tmp, 0, mm, 0, BINS);
                            if (at > 0) {
                                float hz = 1000f / Math.max(1, now - at);
                                hzSmooth = hzSmooth == 0 ? hz : hzSmooth * 0.8f + hz * 0.2f;
                            }
                            seq = meta[0]; rpm = meta[1]; duty = meta[2];
                            at = now; counter++; frames++;
                            from = p.getAddress() != null ? p.getAddress().getHostAddress() : "";
                        }
                    } catch (SocketTimeoutException ignored) { }
                }
                s.close();
            } catch (Exception e) {
                try { Thread.sleep(2000); } catch (InterruptedException ignored) { }
            }
        }
    }

    public long counter() { synchronized (lock) { return counter; } }

    /** Kopie posledni otacky (mm) do out; vraci pocitadlo otacek. */
    public long copy(int[] out) { synchronized (lock) { System.arraycopy(mm, 0, out, 0, BINS); return counter; } }

    /** Stav bez vzdalenosti (pro /api/status). null = zadny sken zatim neprisel. */
    public JSONObject info() throws JSONException {
        synchronized (lock) {
            if (counter == 0) return null;
            JSONObject o = new JSONObject();
            o.put("from", from);
            o.put("seq", seq);
            o.put("rpm", rpm);
            o.put("duty", duty);
            o.put("ageMs", SystemClock.uptimeMillis() - at);
            o.put("hz", Math.round(hzSmooth * 10) / 10.0);
            o.put("frames", frames);
            o.put("bad", bad);
            int valid = 0, front = 0, min = 0;
            for (int i = 0; i < BINS; i++) {
                int v = mm[i];
                if (v == 0) continue;
                valid++;
                if (min == 0 || v < min) min = v;
                if ((i <= 25 || i >= 335) && (front == 0 || v < front)) front = v;
            }
            o.put("valid", valid);
            o.put("frontMm", front);
            o.put("minMm", min);
            return o;
        }
    }

    /** Stav + 360 vzdalenosti v mm (pro GUI). */
    public JSONObject scan() throws JSONException {
        JSONObject o = info();
        if (o == null) return null;
        JSONArray a = new JSONArray();
        synchronized (lock) { for (int i = 0; i < BINS; i++) a.put(mm[i]); }
        o.put("r", a);
        return o;
    }
}
