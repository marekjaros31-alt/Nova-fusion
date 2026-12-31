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
    public volatile int badPackets;   // zahozene vadne pakety (prijem bezi dal)

    public static final int BEACON_PORT = 4210;
    public static final int CONTROL_PORT = 4211;
    public static final int CHASSIS_PORT = 4212;   // odpoved podvozku (phone_drive.h v Robot007 / RC auto)
    private static final long DEADMAN_MS = 800;   // bez povelu z GUI dele = stop (modul mezitim opakuje posledni povel 10x/s)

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
        byte[] buf = new byte[2048];
        while (running) {
            DatagramSocket s = null;
            try {
                s = new DatagramSocket(null);
                s.setReuseAddress(true);
                s.setSoTimeout(1000);
                s.bind(new java.net.InetSocketAddress(CHASSIS_PORT));
                chassisSock = s;
                while (running) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length);
                        s.receive(p);
                        String m = new String(p.getData(), 0, p.getLength(), "UTF-8");
                        if (m.indexOf("\"chassis\"") >= 0) {
                            long t = SystemClock.uptimeMillis();
                            chassisJson = m; chassisAt = t; chassisAddr = p.getAddress();      // adresa podvozku: povely pak jdou primo (unicast)
                            synchronized (rxTimes) { rxTimes[rxIdx++ % rxTimes.length] = t; chassisRx++; }
                            long tc = chassisTime(m, chassisAt); recordHdg(m, tc); recordOdo(m, tc);
                        }
                    } catch (java.net.SocketTimeoutException ignored) { } catch (RuntimeException bad) { badPackets++; }   // vadny paket zahodit, socket drzet (jinak novy bind na stejnem portu uz nic nedostane)
                }
                s.close(); s = null;
            } catch (Exception e) {
                try { Thread.sleep(1000); } catch (InterruptedException ignored) { }
            } finally {
                if (s != null) try { s.close(); } catch (Exception ignored) { }   // stary socket vzdy zavrit, jinak drzi port a novy nic nedostane
            }
        }
    }

    // ---- primy (unicast) kanal na podvozek: broadcast se na Wi-Fi neopakuje pri ztrate, jde nejnizsi rychlosti a jen v DTIM intervalech
    private volatile InetAddress chassisAddr;
    /** IP podvozku (z jeho telemetrie), "" = zatím neznámá. */
    public String chassisIp() { InetAddress a = chassisAddr; return a == null ? "" : a.getHostAddress(); }
    private final long[] rxTimes = new long[25]; private int rxIdx; public volatile long chassisRx, unicastTx, broadcastTx;

    /** Kvalita spojeni s podvozkem [%]: prijate stavy za posledni 2 s proti ocekavanym 5/s. */
    public int chassisLinkPct() {
        long now = SystemClock.uptimeMillis(); int n = 0;
        synchronized (rxTimes) { for (long t : rxTimes) if (t > 0 && now - t <= 2000) n++; }
        return Math.min(100, n * 10);
    }

    private InetAddress chassisTarget() {
        InetAddress a = chassisAddr;
        return a != null && SystemClock.uptimeMillis() - chassisAt < 3000 ? a : null;
    }

    /** Stav podvozku pro GUI, nebo null (zadny podvozek zatim neodpovedel). */
    public JSONObject chassis() {
        String j = chassisJson;
        if (j == null) return null;
        try {
            JSONObject o = new JSONObject(j);
            o.put("ageMs", SystemClock.uptimeMillis() - chassisAt);
            o.put("link", chassisLinkPct()).put("unicast", chassisTarget() != null).put("rxBad", badPackets);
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
    /** Povel navigace s rychlostí autonomie k (0,1-3, overdrive): podvozek násobí výkon. */
    /** Hranice oblasti (geofence): povolený podíl rychlosti pro povel. dirSign +1 vpřed / −1 vzad, hdg = kurz povelu (NaN = aktuální), rel = v souřadnicích IMU. */
    public interface DriveGate { double scale(int dirSign, double mag, double hdg, boolean rel, boolean stationary); }
    public volatile DriveGate gate;
    private volatile float rawDriveY;
    /** Poslední povel (pro černou skříňku): typ "drive" / "hdg", a = x nebo kurz, b = po pojistkách, raw = před nimi. */
    public volatile String lastCmd = ""; public volatile float lastA, lastB, lastRaw; public volatile boolean lastRel; public volatile long lastCmdAt;
    private void noteCmd(String t, float a, float raw, float b, boolean rel) { lastCmd = t; lastA = a; lastRaw = raw; lastB = b; lastRel = rel; lastCmdAt = SystemClock.uptimeMillis(); }
    private float gateY(float x, float y) {
        DriveGate g = gate; if (g == null) return y;
        boolean st = Math.abs(y) < 0.02f;
        double s; try { s = g.scale(y >= 0 ? 1 : -1, Math.abs(y), Double.NaN, false, st); } catch (Throwable e) { s = 1; }
        return (float) (y * Math.max(0, Math.min(1, s)));
    }
    private float gateP(float h, float p, boolean rel) {
        DriveGate g = gate; if (g == null) return p;
        double s; try { s = g.scale(p >= 0 ? 1 : -1, Math.abs(p), h, rel, Math.abs(p) < 0.02f); } catch (Throwable e) { s = 1; }
        return (float) (p * Math.max(0, Math.min(1, s)));
    }
    public void drive(float x, float y, float k) {
        if (Math.abs(k - 1) < 0.01f) { drive(x, y); return; }
        driveX = clamp(x); rawDriveY = clamp(y); driveY = gateY(driveX, rawDriveY); noteCmd("drive", driveX, rawDriveY, driveY, false); lastDrive = SystemClock.uptimeMillis(); driveActive = true;
        driveK = k; sendControl(driveJsonK()); lastDriveTx = lastDrive;
    }
    private volatile float driveK = 1f;
    private String driveJsonK() { String j = driveJson(driveX, driveY); return Math.abs(driveK - 1) < 0.01f ? j : j.substring(0, j.length() - 1) + ",\"k\":" + Math.round(driveK * 100) / 100.0 + "}"; }
    public void drive(float x, float y) {
        driveK = 1f;
        driveX = clamp(x);
        rawDriveY = clamp(y); driveY = gateY(driveX, rawDriveY); noteCmd("drive", driveX, rawDriveY, driveY, false);
        lastDrive = SystemClock.uptimeMillis();
        driveActive = true;
        sendControl(driveJson(driveX, driveY)); lastDriveTx = lastDrive;
    }
    private volatile long lastDriveTx;

    public void command(String cmd) {
        try {
            JSONObject o = new JSONObject();
            o.put("src", "maros-phone");
            o.put("cmd", cmd);
            sendControl(o.toString());
        } catch (Exception ignored) { }
    }

    /** Kalibrace IMU podvozku z panelu IMU: N = chassis_imu.h CMD_* (1 start kalibrace kompasu ... 10 orientace z YAML). 3x kvuli UDP. */
    /** Sever z mapy: podvozek stoji nosem na azimut h -> kurz IMU = h (chassis_imu.h CMD_ORIENT_HDG, ulozi se do flash). */
    public void imuHdg(double h) {
        String j = String.format(java.util.Locale.US, "{\"src\":\"maros-phone\",\"cmd\":\"imu\",\"op\":13,\"h\":%.1f}", ((h % 360) + 360) % 360);
        for (int i = 0; i < 3; i++) sendControl(j);
    }

    public void imu(int op) {
        String j = "{\"src\":\"maros-phone\",\"cmd\":\"imu\",\"op\":" + op + "}";
        for (int i = 0; i < 3; i++) sendControl(j);
    }

    /** Jizda na kurz (podvozek s IMU): natocit na kurz h [deg] a jet vykonem p (-1..1, 0 = jen natocit). Plati 600 ms - opakovat. */
    public void heading(float h, float p) { heading(h, p, false); }

    /** rel = kurz v souradnicich podvozku (jeho aktualni kurz + zmena): podvozek ho vede svym IMU i bez kompasu. */
    public void heading(float h, float p, boolean rel, float k) {
        if (Math.abs(k - 1) < 0.01f) { heading(h, p, rel); return; }
        lastDrive = SystemClock.uptimeMillis(); driveActive = false; float p0 = p; p = gateP(h, p, rel); noteCmd("hdg", h, p0, p, rel);
        sendControl("{\"src\":\"maros-phone\",\"cmd\":\"hdg\",\"h\":" + Math.round(h * 10) / 10.0 + ",\"p\":" + Math.round(clamp(p) * 100) / 100.0 + (rel ? ",\"rel\":1" : "") + ",\"k\":" + Math.round(k * 100) / 100.0 + "}");
    }
    public void heading(float h, float p, boolean rel) {
        lastDrive = SystemClock.uptimeMillis();
        driveActive = false;                  // kurz vede podvozek, ne joystick (nepřepisovat ho nulovým povelem)
        float p0 = p; p = gateP(h, p, rel); noteCmd("hdg", h, p0, p, rel);
        sendControl("{\"src\":\"maros-phone\",\"cmd\":\"hdg\",\"h\":" + Math.round(h * 10) / 10.0 + ",\"p\":" + Math.round(clamp(p) * 100) / 100.0 + (rel ? ",\"rel\":1" : "") + "}");
    }

    // ---- historie kurzu podvozku (2 s): kurz v okamziku skenu / snimku kamery -> zadne zpozdeni v rizeni smeru
    private final long[] hT = new long[64]; private final float[] hH = new float[64]; private int hN;

    private void recordHdg(String m, long now) {
        if (m.indexOf("\"imu\":true") < 0) return;
        int i = m.indexOf("\"hdg\":"); if (i < 0) return;
        int e = i + 6; while (e < m.length() && "-+.0123456789".indexOf(m.charAt(e)) >= 0) e++;
        try { float h = Float.parseFloat(m.substring(i + 6, e)); synchronized (hT) { hT[hN % 64] = now; hH[hN % 64] = h; hN++; } } catch (Exception ignored) { }
    }

    /** Kurz podvozku v case t (uptime ms; interpolace v historii 2 s), nebo NaN. */
    public double chassisHeadingAt(long t) {
        synchronized (hT) {
            if (hN == 0 || SystemClock.uptimeMillis() - hT[(hN - 1) % 64] > 500) return Double.NaN;
            int n = Math.min(hN, 64);
            for (int k = 0; k < n; k++) {
                int i = (hN - 1 - k) % 64;
                if (hT[i] <= t) {
                    if (k == 0) return hH[i];
                    int j = (hN - k) % 64;                       // novejsi
                    double f = hT[j] == hT[i] ? 0 : (t - hT[i]) / (double) (hT[j] - hT[i]);
                    double d = ((hH[j] - hH[i] + 540) % 360) - 180;
                    return ((hH[i] + d * f) % 360 + 360) % 360;
                }
            }
            return hH[(hN - n) % 64];                            // starsi nez historie: nejstarsi znamy
        }
    }

    /** Kurz podvozku z jeho IMU [deg], nebo NaN (podvozek neposila / IMU neplatne / starsi nez 500 ms). */
    public double chassisHeading() {
        try {
            org.json.JSONObject ch = chassis();
            if (ch == null || ch.optLong("ageMs", 9999) > 500 || !ch.optBoolean("imu", false) || !ch.has("hdg")) return Double.NaN;
            return ch.optDouble("hdg", Double.NaN);
        } catch (Exception e) { return Double.NaN; }
    }

    /** Nastaveni jizdy podvozku (chassis_drive.h): klice mode, vmax, acc, dec, dia, slots, track, kp, ki (cisla). 3x kvuli UDP. */
    /** Test jednoho kola: w 1 = leve, 2 = prave, 0 = stop; p vykon -1000..1000 (primo PWM); ms doba 100..5000. */
    public void wheelTest(int w, int p, int ms) {
        String j = "{\"src\":\"maros-phone\",\"cmd\":\"wtest\",\"w\":" + w + ",\"p\":" + p + ",\"ms\":" + ms + "}";
        for (int i = 0; i < 2; i++) sendControl(j);
    }

    public void driveCfg(java.util.Map<String, String> kv) {
        StringBuilder b = new StringBuilder("{\"src\":\"maros-phone\",\"cmd\":\"dcfg\"");
        for (java.util.Map.Entry<String, String> e : kv.entrySet()) {
            try { double v = Double.parseDouble(e.getValue()); if (!Double.isNaN(v) && !Double.isInfinite(v)) b.append(",\"").append(e.getKey()).append("\":").append(v); } catch (Exception ignored) { }
        }
        String j = b.append('}').toString();
        for (int i = 0; i < 3; i++) sendControl(j);
    }

    private int moveSeq = 1;
    /**
     * Pohyb na pozici: otocit o a [deg, + po smeru hodin] a/nebo ujet d [mm, + dopredu], rychlost v [mm/s] (0 = vychozi),
     * enc = uhel z enkoderu (kalibrace otocky). Podvozek dojede sam (profil, tolerance, vypnuti v cili). Vraci id povelu.
     */
    public int move(double a, double d, double v, boolean enc) {
        int id = moveSeq = moveSeq % 60000 + 1;
        String j = String.format(java.util.Locale.US, "{\"src\":\"maros-phone\",\"cmd\":\"move\",\"a\":%.2f,\"d\":%.1f,\"v\":%.0f,\"enc\":%d,\"id\":%d}", a, d, v, enc ? 1 : 0, id);
        sendControl(j); sendControl(j);                          // 2x kvuli UDP; podvozek povel se stejnym id prevezme jen jednou
        return id;
    }
    /** Profil podvozku: 0 Robzone, 1 RC Loader, 2 Small vacuum, 3 Roomba, 4 RC car (podvozek ulozi a restartuje). */
    public void chassisProfile(int p) { String j = "{\"src\":\"maros-phone\",\"cmd\":\"profile\",\"p\":" + p + "}"; sendControl(j); sendControl(j); }
    /** Geometrie RC auta: klice wb, smax, trim, sinv, umin, umax, leg, esc, kh. */
    public void carGeo(java.util.Map<String, String> kv) {
        StringBuilder b = new StringBuilder("{\"src\":\"maros-phone\",\"cmd\":\"car\"");
        for (java.util.Map.Entry<String, String> e : kv.entrySet()) b.append(",\"").append(e.getKey()).append("\":").append(e.getValue());
        String j = b.append('}').toString(); sendControl(j); sendControl(j);
    }
    /** Roomba: 1 Safe, 2 Full, 3 dokovat. */
    public void roomba(int m) { String j = "{\"src\":\"maros-phone\",\"cmd\":\"rmb\",\"m\":" + m + "}"; sendControl(j); sendControl(j); }

    private int pathSeq = 1;
    /** Draha pro interpolator podvozku: h0 = pocatecni kurz vuci aktualnimu [deg], bloky {delka mm, otoceni deg, rychlost} x n. Vraci id. */
    public int path(double h0, double[] b, int n) { return path(h0, b, n, false); }
    /** once = jednorazova draha (kalibrace kruhem RC auta): podvozek nehlida obnovovani, stav hlasi jako pohyb na pozici (mv). */
    public int path(double h0, double[] b, int n, boolean once) {
        int id = pathSeq = pathSeq % 60000 + 1;
        StringBuilder sb = new StringBuilder(64 + n * 24);
        sb.append("{\"src\":\"maros-phone\",\"cmd\":\"path\",").append(once ? "\"once\":1," : "").append("\"id\":").append(id).append(",\"h\":").append(String.format(java.util.Locale.US, "%.2f", h0)).append(",\"b\":[");
        for (int i = 0; i < n * 3; i++) { if (i > 0) sb.append(','); sb.append(String.format(java.util.Locale.US, i % 3 == 1 ? "%.2f" : "%.1f", b[i])); }
        String j = sb.append("]}").toString();
        sendControl(j); sendControl(j);                          // 2x kvuli UDP; podvozek stejne id prevezme jednou
        return id;
    }
    public void pathAbort() { for (int i = 0; i < 3; i++) sendControl("{\"src\":\"maros-phone\",\"cmd\":\"path\",\"abort\":1}"); }
    /** Stav interpolatoru {bezi, vysledek, id, blok, bloku, ujeto mm, chyba vpred, chyba vpravo, chyba kurzu, v, ceka} nebo null. */
    public double[] interpState() {
        String m = chassisJson;
        if (m == null || SystemClock.uptimeMillis() - chassisAt > 800) return null;
        int i = m.indexOf("\"ip\":["); if (i < 0) return null;
        int e = m.indexOf(']', i); if (e < 0) return null;
        String[] p = m.substring(i + 6, e).split(",");
        if (p.length < 11) return null;
        double[] r = new double[11];
        try { for (int k = 0; k < 11; k++) r[k] = Double.parseDouble(p[k].trim()); } catch (Exception ex) { return null; }
        r[8] /= 10;
        return r;
    }
    public void moveAbort() { for (int i = 0; i < 3; i++) sendControl("{\"src\":\"maros-phone\",\"cmd\":\"move\",\"abort\":1}"); }

    /** Stav pohybu na pozici z podvozku: {stav 0 stoji/1 otaci/2 jede, vysledek 0..5, id, uhel cil, uhel hotovo, draha cil, draha hotovo, v, w} nebo null. */
    public double[] moveState() {
        String m = chassisJson;
        if (m == null || SystemClock.uptimeMillis() - chassisAt > 800) return null;
        int i = m.indexOf("\"mv\":["); if (i < 0) return null;
        int e = m.indexOf(']', i); if (e < 0) return null;
        String[] p = m.substring(i + 6, e).split(",");
        if (p.length < 9) return null;
        double[] r = new double[9];
        try { for (int k = 0; k < 9; k++) r[k] = Double.parseDouble(p[k].trim()); } catch (Exception ex) { return null; }
        r[3] /= 10; r[4] /= 10;
        return r;
    }

    /** Hodiny podvozku (cas odometrie ve stavu) -> cas telefonu: stav ma znacku podvozku, prijem se zpozdi o sit. */
    public final ClockSync chClock = new ClockSync();
    private long chassisTime(String m, long recv) {
        int i = m.indexOf("\"odo\":["); if (i < 0) return recv;
        int e = m.indexOf(']', i); if (e < 0) return recv;
        String[] p = m.substring(i + 7, e).split(",");
        if (p.length < 7) return recv;
        try { long t = Long.parseLong(p[6].trim()); chClock.sample(t, recv); return chClock.toLocal(t); } catch (Exception ex) { return recv; }
    }

    /** Zdroj odometrie pro MotionSync (historie v case telefonu). */
    public final MotionSync.Odo odoSource = new MotionSync.Odo() {
        public double[] at(long t) { return odoAt(t); }
        public double[] latest() { return odoLatest(); }
    };
    /** Odometrie v case t; novejsi nez posledni zprava = dopocet rychlosti (nejvys 0,3 s). */
    public double[] odoAtX(long t) {
        double[] p = odoAt(t);
        if (p != null) return p;
        double[] l = odoLatest();
        if (l == null || t < l[0] || t - l[0] > 300) return null;
        double dt = (t - l[0]) / 1000.0;
        return new double[] { l[1] + l[4] * dt, l[2] + l[5] * dt, l[3] + l[6] * dt };
    }

    /** Posledni odometrie s rychlosti {t, x, y, th, vx, vy, w} (za sekundu) nebo null. */
    public double[] odoLatest() {
        synchronized (oT) {
            if (oN < 2) return null;
            int i = (oN - 1) % 64, j = (oN - 2) % 64;
            if (SystemClock.uptimeMillis() - oT[i] > 1500) return null;
            double dt = Math.max(0.02, (oT[i] - oT[j]) / 1000.0);
            double dth = ((oTh[i] - oTh[j] + 540) % 360) - 180;
            return new double[] { oT[i], oX[i], oY[i], oTh[i], (oX[i] - oX[j]) / dt, (oY[i] - oY[j]) / dt, dth / dt };
        }
    }

    // ---- historie odometrie podvozku (2 s): pohyb mezi dvema okamziky (skeny LiDARu) pro SLAM
    private final long[] oT = new long[64]; private final double[] oX = new double[64], oY = new double[64], oTh = new double[64]; private int oN;
    private void recordOdo(String m, long now) {
        int i = m.indexOf("\"odo\":["); if (i < 0) return;
        int e = m.indexOf(']', i); if (e < 0) return;
        String[] p = m.substring(i + 7, e).split(",");
        if (p.length < 3) return;
        try {
            double x = Double.parseDouble(p[0].trim()) / 1000.0, y = Double.parseDouble(p[1].trim()) / 1000.0, th = Double.parseDouble(p[2].trim()) / 10.0;
            synchronized (oT) { int k = oN % 64; oT[k] = now; oX[k] = x; oY[k] = y; oTh[k] = th; oN++; }
        } catch (Exception ignored) { }
    }
    /** Odometrie podvozku v case t (cas telefonu), interpolace v historii; novejsi nez posledni zprava = null. */
    public double[] odoAt(long t) {
        synchronized (oT) {
            if (oN < 2 || SystemClock.uptimeMillis() - oT[(oN - 1) % 64] > 600) return null;
            if (t > oT[(oN - 1) % 64] + 5) return null;
            int n = Math.min(oN, 64);
            for (int k = 0; k < n; k++) {
                int i = (oN - 1 - k) % 64;
                if (oT[i] <= t) {
                    if (k == 0) return new double[] { oX[i], oY[i], oTh[i] };
                    int j = (oN - k) % 64;
                    double f = oT[j] == oT[i] ? 0 : (t - oT[i]) / (double) (oT[j] - oT[i]);
                    double dth = ((oTh[j] - oTh[i] + 540) % 360) - 180;
                    return new double[] { oX[i] + (oX[j] - oX[i]) * f, oY[i] + (oY[j] - oY[i]) * f, oTh[i] + dth * f };
                }
            }
            return null;                                         // starsi nez historie
        }
    }
    /**
     * Pohyb robota z odometrie podvozku mezi casy t0 a t1 (uptime ms) v souradnicich robota v case t0:
     * {vpred m, vpravo m, otoceni deg po smeru hodin}, nebo null (podvozek neposila odometrii).
     */
    public double[] odoDelta(long t0, long t1) {
        double[] a = odoAtX(t0), b = odoAtX(t1);
        if (a == null || b == null) return null;
        double dx = b[0] - a[0], dy = b[1] - a[1], th = Math.toRadians(a[2]);
        double fwd = dx * Math.cos(th) + dy * Math.sin(th), left = -dx * Math.sin(th) + dy * Math.cos(th);
        double dth = ((b[2] - a[2] + 540) % 360) - 180;
        if (Math.hypot(fwd, left) > 1.0 || Math.abs(dth) > 90) return null;    // odometrie vynulovana / skok
        return new double[] { fwd, -left, -dth };
    }

    /** Vynulovat odometrii podvozku. */
    public void odoReset() { for (int i = 0; i < 3; i++) sendControl("{\"src\":\"maros-phone\",\"cmd\":\"odo\",\"op\":0}"); }

    /** Kalibrace podvozku: 1 start otaceni, 0 prerusit, 2 smazat otaceni, 3 start autotune jizdy, 4 smazat nastaveni jizdy. 3x kvuli UDP. */
    public void tune(int op) {
        String j = "{\"src\":\"maros-phone\",\"cmd\":\"tune\",\"op\":" + op + "}";
        for (int i = 0; i < 3; i++) sendControl(j);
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
    /** Kurz telefonu modulu pro odometrii podvozku (režim 2 „kurz z telefonu“). */
    public void sendOdoHeading(double hdg) { sendControl(String.format(java.util.Locale.US, "{\"src\":\"maros-phone\",\"cmd\":\"xhdg\",\"h\":%.1f}", hdg)); }

    private void sendControl(String json) {
        InetAddress a = chassisTarget();
        if (a != null) { sendTo(json, a, CONTROL_PORT); unicastTx++; }      // podvozek zname: primo (spolehlive, Wi-Fi ACK + opakovani)
        else { send(json, CONTROL_PORT); broadcastTx++; }                   // zatim neodpovedel: broadcast (najde ho)
        sentCommands++;
    }

    private void sendTo(String msg, InetAddress a, int port) {
        DatagramSocket s = sock;
        if (s == null) return;
        try { byte[] d = msg.getBytes("UTF-8"); s.send(new DatagramPacket(d, d.length, a, port)); } catch (Exception ignored) { }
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
                + ",\"l3d\":1,\"d8\":2,\"services\":[\"camera\",\"imu\",\"gps\",\"files\",\"control\",\"lidar\",\"pantilt\",\"slam\",\"nav\"]}";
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
        long nextBeacon = 0, nextKeep = 0;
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
            // primy beacon podvozku 1x za s: odber stavu nezavisi na broadcastu (routery ho casto zahazuji / zpozduji)
            if (now >= nextKeep) {
                nextKeep = now + 1000;
                InetAddress a = chassisAddr;
                if (a != null) sendTo(beacon(SensorHub.ipString(wifi.getConnectionInfo() != null ? wifi.getConnectionInfo().getIpAddress() : 0), false), a, BEACON_PORT);
            }
            // opakovani posledniho povelu joysticku 10x/s (dokud GUI zije): podvozek ma timeout 0,5 s, HTTP z ovladace kolisa
            if (driveActive && now - lastDrive <= DEADMAN_MS && now - lastDriveTx >= 100) { driveY = gateY(driveX, rawDriveY); sendControl(driveJsonK()); lastDriveTx = now; }
            // dead-man: GUI stopped sending drive commands -> send stop once
            if (driveActive && now - lastDrive > DEADMAN_MS) {
                driveActive = false;
                driveX = 0;
                driveY = 0;
                String st = driveJson(0, 0); InetAddress ca = chassisTarget();
                if (ca != null) { sendTo(st, ca, CONTROL_PORT); sendTo(st, ca, CONTROL_PORT); }   // stop primo 2x + broadcast (jistota)
                send(st, CONTROL_PORT);
            }
            try { Thread.sleep(50); } catch (InterruptedException ignored) { }
        }
        if (sock != null) sock.close();
        sock = null;
    }
}
