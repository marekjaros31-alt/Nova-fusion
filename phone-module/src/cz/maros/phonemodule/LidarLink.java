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
 * "MLD1", seq, RPM/2, duty %, zdroj, pocet binu 360 (u16 LE), 360 x mm (u16 LE, 0 = bez navratu, uhel 0 = vpred, po smeru hodin).
 * Zdroj: 0 = LiDAR Bridge (LDS na robotu), 1 = Sensor Hub Drone (STL-27L). SLAM a navigace berou jen jeden: automaticky ten, ktery
 * prave posila (drzi se ho, dokud 2 s neposle nic), nebo pevne zvoleny (/api/lidar/source).
 */
public class LidarLink implements Runnable {
    public volatile int badPackets;   // zahozene vadne pakety (prijem bezi dal)

    public static final int PORT = 4213;
    public static final int BINS = 360;
    static final int PKT_LEN = 10 + BINS * 2;
    static final int PKT_IMU_LEN = PKT_LEN + 10;       // novy LiDAR Bridge: + IMU (kurz, spojity kurz, priznaky)
    static final int PKT_TS_LEN = PKT_IMU_LEN + 10;    // + cas bridge na konci otacky a delka otacky (synchronizace, narovnani skenu)
    static final int PKT_AT_LEN = PKT_TS_LEN + 20;     // + naklon lidaru (roll, pitch) a jeho zmena behem otacky (3D sken, Lidar3D)

    /** Kazda prijata otacka ze vsech zdroju (pred vyberem pro SLAM): 3D sken. */
    public interface ScanSink { void scan(int src, int[] mm, long now, double[] imu, double[] att); }
    public volatile ScanSink sink;
    /** Hodiny LiDAR Bridge -> cas telefonu. */
    public final ClockSync clock = new ClockSync();
    private long scanEnd; private int scanDur;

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
    public static final int SRC_N = 2;
    public static final String[] SRC_NAME = { "LiDAR Bridge (LDS, ~8 m)", "D800 / STL-27L (dToF, 25 m)" };
    private volatile int prefer = -1;            // -1 automaticky, 0 bridge, 1 dron
    private int active = -1;
    private final long[] srcAt = new long[SRC_N], srcFrames = new long[SRC_N];
    private final int[] srcRpm = new int[SRC_N];
    private final String[] srcFrom = { "", "" };
    private final int[][] srcMm = new int[SRC_N][BINS];     // posledni sken kazdeho zdroje (i toho, ktery SLAM zrovna nebere)

    /** -1 automaticky, 0 LiDAR Bridge, 1 Sensor Hub Drone. */
    public void setPreferred(int src) { prefer = src < -1 || src >= SRC_N ? -1 : src; }
    public int preferred() { return prefer; }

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
    public static boolean decode(byte[] d, int n, int[] out, int[] meta) {
        if ((n != PKT_LEN && n != PKT_IMU_LEN && n != PKT_TS_LEN && n != PKT_AT_LEN) || d[0] != 'M' || d[1] != 'L' || d[2] != 'D' || d[3] != '1') return false;
        if (((d[8] & 0xff) | ((d[9] & 0xff) << 8)) != BINS) return false;
        meta[0] = d[4] & 0xff;            // seq
        meta[1] = (d[5] & 0xff) * 2;      // rpm
        meta[2] = d[6] & 0xff;            // duty %
        if (meta.length > 3) meta[3] = d[7] & 0xff;   // zdroj
        for (int i = 0; i < BINS; i++) out[i] = (d[10 + i * 2] & 0xff) | ((d[11 + i * 2] & 0xff) << 8);
        if (meta.length > 6) {                                   // IMU bridge: kurz*100, spojity kurz*100, priznaky (0 = neni)
            if (n >= PKT_IMU_LEN && d[730] == 'I' && d[731] == 'M') {
                meta[4] = (d[732] & 0xff) | ((d[733] & 0xff) << 8);
                meta[5] = (d[734] & 0xff) | ((d[735] & 0xff) << 8) | ((d[736] & 0xff) << 16) | ((d[737] & 0xff) << 24);
                meta[6] = d[738] & 0xff;
            } else meta[6] = 0;
        }
        if (meta.length > 8) {                                   // cas konce otacky [ms bridge], delka [ms] (0 = neni)
            if (n >= PKT_TS_LEN && d[740] == 'T' && d[741] == 'S') {
                meta[7] = (d[742] & 0xff) | ((d[743] & 0xff) << 8) | ((d[744] & 0xff) << 16) | ((d[745] & 0xff) << 24);
                meta[8] = (d[746] & 0xff) | ((d[747] & 0xff) << 8);
            } else { meta[7] = 0; meta[8] = 0; }
        }
        if (meta.length > 14) {                                  // naklon lidaru *100: roll, pitch, zmena roll, pitch, kurzu za otacku; priznaky
            if (n == PKT_AT_LEN && d[750] == 'A' && d[751] == 'T') {
                for (int k = 0; k < 5; k++) meta[9 + k] = (short) ((d[752 + 2 * k] & 0xff) | ((d[753 + 2 * k] & 0xff) << 8));
                meta[14] = d[762] & 0xff;
                if (meta.length > 16) {                          // poloha krokoveho motoru krku [kroky] a jeji zmena behem otacky
                    meta[15] = (d[763] & 0xff) | ((d[764] & 0xff) << 8) | ((d[765] & 0xff) << 16) | ((d[766] & 0xff) << 24);
                    meta[16] = (short) ((d[767] & 0xff) | ((d[768] & 0xff) << 8));
                }
            } else meta[14] = 0;
        }
        return true;
    }

    // IMU bridge u posledniho prijateho skenu: {kurz st, spojity kurz st, priznaky (1 platne, 2 z kompasu), cas uptime ms}
    private double imuHdg = Double.NaN, imuYaw = Double.NaN; private int imuFlags; private long imuAt;

    /** IMU LiDAR Bridge pro posledni sken (lidar je pevne na podvozku): {kurz, spojity kurz, priznaky} nebo null. */
    public double[] imu() {
        synchronized (lock) {
            if (imuFlags == 0 || SystemClock.uptimeMillis() - imuAt > 1500) return null;
            return new double[] { imuHdg, imuYaw, imuFlags };
        }
    }

    public void run() {
        byte[] buf = new byte[1500];
        int[] tmp = new int[BINS];
        int[] meta = new int[17];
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
                        int src = meta[3] < SRC_N ? meta[3] : 0;
                        ScanSink sk = sink;
                        if (sk != null) {
                            double[] im = meta[6] != 0 ? new double[] { meta[4] / 100.0, meta[5] / 100.0, meta[6] } : null;
                            double[] at3 = meta[14] != 0 ? new double[] { meta[9] / 100.0, meta[10] / 100.0, meta[11] / 100.0, meta[12] / 100.0, meta[13] / 100.0, meta[14], meta[15], meta[16] } : null;
                            try { sk.scan(src, tmp, SystemClock.uptimeMillis(), im, at3); } catch (RuntimeException ignored) { }
                        }
                        synchronized (lock) {
                            srcAt[src] = now; srcFrames[src]++; srcRpm[src] = meta[1];
                            System.arraycopy(tmp, 0, srcMm[src], 0, BINS);
                            srcFrom[src] = p.getAddress() != null ? p.getAddress().getHostAddress() : "";
                            if (!accept(src, now)) continue;
                            System.arraycopy(tmp, 0, mm, 0, BINS);
                            if (at > 0) {
                                float hz = 1000f / Math.max(1, now - at);
                                hzSmooth = hzSmooth == 0 ? hz : hzSmooth * 0.8f + hz * 0.2f;
                            }
                            seq = meta[0]; rpm = meta[1]; duty = meta[2];
                            imuFlags = meta[6]; if (imuFlags != 0) { imuHdg = meta[4] / 100.0; imuYaw = meta[5] / 100.0; imuAt = now; }
                            at = now; counter++; frames++;
                            if (meta[8] > 0) { long tb = meta[7] & 0xffffffffL; clock.sample(tb, now); scanEnd = clock.toLocal(tb); scanDur = meta[8]; }
                            else { scanEnd = now; scanDur = rpm > 0 ? (int) (60000 / rpm) : 0; }
                            from = p.getAddress() != null ? p.getAddress().getHostAddress() : "";
                        }
                    } catch (SocketTimeoutException ignored) { } catch (RuntimeException bad) { badPackets++; }   // vadny paket zahodit, socket drzet
                }
                s.close();
            } catch (Exception e) {
                try { Thread.sleep(2000); } catch (InterruptedException ignored) { }
            }
        }
    }

    /** Bere se sken z tohoto zdroje? (pod zamkem) */
    private boolean accept(int src, long now) {
        int p = prefer;
        if (p >= 0) { active = p; return src == p; }
        if (active < 0 || active == src || now - srcAt[active] > 2000) { active = src; return true; }
        return false;
    }

    static boolean acceptTest(int prefer, int active, int src, long activeAge) {   // pro test na PC: stejne pravidlo jako accept()
        if (prefer >= 0) return src == prefer;
        return active < 0 || active == src || activeAge > 2000;
    }

    public long counter() { synchronized (lock) { return counter; } }
    /** IP adresa, ze ktere naposled posilal zdroj src ("" = zatim nic). */
    public String fromOf(int src) { synchronized (lock) { return src >= 0 && src < SRC_N ? srcFrom[src] : ""; } }
    /** Cas posledniho skenu (uptime ms telefonu): konec otacky podle hodin bridge (synchronizovano), jinak cas prijeti. */
    public long lastAt() { synchronized (lock) { return scanEnd != 0 ? scanEnd : at; } }
    /** Delka posledni otacky [ms] (0 = neznama). */
    public int scanDurMs() { synchronized (lock) { return scanDur; } }
    /** Je cas skenu z hodin bridge (ne jen prijeti)? */
    public boolean timed() { return clock.valid(SystemClock.uptimeMillis()); }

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
            o.put("src", active);
            o.put("srcName", active >= 0 ? SRC_NAME[active] : "");
            o.put("prefer", prefer);
            JSONArray ss = new JSONArray();
            long now = SystemClock.uptimeMillis();
            for (int i = 0; i < SRC_N; i++) {
                if (srcFrames[i] == 0) continue;
                JSONObject q = new JSONObject();
                q.put("src", i); q.put("name", SRC_NAME[i]); q.put("from", srcFrom[i]); q.put("frames", srcFrames[i]);
                q.put("rpm", srcRpm[i]); q.put("ageMs", now - srcAt[i]);
                ss.put(q);
            }
            o.put("sources", ss);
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
    public JSONObject scan() throws JSONException { return scan(false); }

    /** all = navic posledni sken kazdeho zdroje v "sources"[i].r (panel Lidary -> Surova data: oba lidary najednou). */
    public JSONObject scan(boolean all) throws JSONException {
        JSONObject o = info();
        if (o == null) return null;
        JSONArray a = new JSONArray();
        synchronized (lock) {
            for (int i = 0; i < BINS; i++) a.put(mm[i]);
            JSONArray ss = o.optJSONArray("sources");
            for (int k = 0; all && ss != null && k < ss.length(); k++) {
                JSONObject q = ss.optJSONObject(k); if (q == null) continue;
                int src = q.optInt("src", -1); if (src < 0 || src >= SRC_N) continue;
                JSONArray r = new JSONArray(); for (int i = 0; i < BINS; i++) r.put(srcMm[src][i]);
                q.put("r", r);
            }
        }
        o.put("r", a);
        return o;
    }
}
