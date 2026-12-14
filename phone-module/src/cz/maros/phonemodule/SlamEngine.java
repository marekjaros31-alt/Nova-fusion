package cz.maros.phonemodule;

import android.graphics.Bitmap;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * SLAM v modulu: vlakno, ktere bere skeny z LidarLink, kurz z gyroskopu modulu (SensorHub.yawSum) a kompas
 * (IMU podvozku nebo modulu) a predava je jadru SlamCore. Parametry (pokrocile ovladani) se ukladaji, stav jde do GUI.
 */
public class SlamEngine extends Thread {

    public static final int N = SlamCore.N;

    private final ModuleService svc;
    final SlamCore core = new SlamCore();
    private final int[] scan = new int[LidarLink.BINS];
    private volatile boolean alive = true, run = true, resetReq;
    private volatile String headingMode = "auto";     // kompas: auto | chassis | module | none
    private volatile boolean useGyro = true;
    private volatile double maxRate = 0;
    private long lastCounter = -1, lastProc, lastScanT;
    private double lastYaw = Double.NaN;
    private double lastMs, avgMs;
    private final float[] scoreHist = new float[120], msHist = new float[120];
    private int histN;
    private String compassSrc = "";
    private double anchorLat = Double.NaN, anchorLon, anchorAlt = Double.NaN;
    private byte[] png;
    private int pngSeq = -1;

    public SlamEngine(ModuleService s) {
        super("maros-slam");
        svc = s;
        setDaemon(true);
        setPriority(Thread.MIN_PRIORITY + 2);
    }

    public void quit() { alive = false; interrupt(); }
    public void setRunning(boolean r) { run = r; }
    public boolean isRunning() { return run; }
    public void reset() { resetReq = true; }

    // ------------------------------------------------------------ pripravena mapa (interier), start, klice

    private String priorName = "";
    private long priorAt;

    /**
     * Pripravena mapa patra z operatora (rez modelem domu / vycistena mapa) v souradnicich SLAM (x vychod, y sever, start = 0,0).
     * mode: "loc" = jen lokalizace, "map" = mapovani nad ni. pose = {x, y, kurz, presnost kurzu}; null = start (0,0), kurz z kompasu.
     */
    public synchronized void setPrior(NavMap m, String mode, double[] pose, double homeX, double homeY, String name) {
        core.reset();
        core.setPrior(m);
        core.homeX = homeX; core.homeY = homeY;
        core.mapMode = "map".equals(mode) ? SlamCore.MAP_PRIOR : SlamCore.LOC;
        double c = compass();
        double th = pose != null && !Double.isNaN(pose[2]) ? pose[2] : Double.isNaN(c) ? 0 : c;
        double half = pose != null && pose.length > 3 && !Double.isNaN(pose[2]) ? pose[3] : Double.isNaN(c) ? 180 : 60;
        core.setPose(pose != null ? pose[0] : homeX, pose != null ? pose[1] : homeY, th, true, half);
        poseYaw = Double.NaN; lastYaw = Double.NaN; histN = 0;
        priorName = name == null ? "" : name; priorAt = System.currentTimeMillis();
        run = true;
        savePrior(m, mode, homeX, homeY);
    }

    public synchronized void clearPrior() {
        core.setPrior(null); core.mapMode = SlamCore.MAP; core.initSearch = false; priorName = "";
        try { new File(svc.getFilesDir(), "nav_prior.txt").delete(); } catch (Throwable ignored) { }
    }

    /** Novy start (napr. robot postaven do jine mistnosti): poloha + hledani kurzu. */
    public synchronized void setPose(double x, double y, double th, double half) {
        if (Double.isNaN(th)) { double c = compass(); th = Double.isNaN(c) ? 0 : c; if (Double.isNaN(c)) half = 180; }
        core.setPose(x, y, th, core.hasPrior(), half);
    }

    public synchronized void setMapMode(String m) {
        core.mapMode = "loc".equals(m) && core.hasPrior() ? SlamCore.LOC : core.hasPrior() ? SlamCore.MAP_PRIOR : SlamCore.MAP;
    }

    public synchronized void setKeyMode(String m) { core.keyMode = "auto".equals(m) ? SlamCore.KEY_AUTO : "manual".equals(m) ? SlamCore.KEY_MANUAL : SlamCore.KEY_CONT; }
    public void requestKey() { core.requestKey(); }
    public synchronized boolean deleteKey(int id) { return core.deleteKey(id); }
    public synchronized boolean inFence(double x, double y) { return core.inFence(x, y); }
    public synchronized int fencePoints(double x, double y, double th, double r, float[] of, float[] or, int from, int max) { return core.fencePoints(x, y, th, r, of, or, from, max); }
    public synchronized double[] home() { return new double[] { core.homeX, core.homeY }; }
    public synchronized boolean localized() { return !core.hasPrior() || !core.initSearch; }

    /** Naucena mapa (bez pripravene) jako NavMap pro operatora: prevzeti do pripravene mapy, vycisteni. */
    public synchronized NavMap grid() {
        SlamCore c = core;
        if (c.bx1 < c.bx0) return null;
        int w = c.bx1 - c.bx0 + 1, h = c.by1 - c.by0 + 1;
        NavMap m = new NavMap(w, h, c.res, (c.bx0 - N / 2) * c.res, (c.by0 - N / 2) * c.res);
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
            int v = c.lo[(c.by0 + y) * N + c.bx0 + x];
            m.c[y * w + x] = v > 100 ? NavMap.WALL : v < -20 ? NavMap.FREE : NavMap.UNKNOWN;
        }
        return m;
    }

    public synchronized JSONArray keysJson() throws Exception {
        JSONArray a = new JSONArray();
        for (SlamCore.Key k : core.keys) a.put(new JSONArray().put(k.id).put(r2(k.x)).put(r2(k.y)).put(Math.round(k.th)).put(Math.round(k.score * 100) / 100.0));
        return a;
    }

    private void savePrior(NavMap m, String mode, double hx, double hy) {
        try {
            JSONObject o = new JSONObject().put("map", m.encode()).put("mode", mode).put("hx", hx).put("hy", hy).put("name", priorName);
            FileOutputStream f = new FileOutputStream(new File(svc.getFilesDir(), "nav_prior.txt"));
            try { f.write(o.toString().getBytes("UTF-8")); } finally { f.close(); }
        } catch (Throwable ignored) { }
    }

    /** Po restartu modulu: posledni pripravena mapa, start kolem domova (robot obvykle stoji v doku). */
    private void loadPrior() {
        try {
            File fl = new File(svc.getFilesDir(), "nav_prior.txt");
            if (!fl.exists()) return;
            byte[] b = new byte[(int) fl.length()];
            java.io.FileInputStream in = new java.io.FileInputStream(fl);
            try { int k = 0; while (k < b.length) { int r = in.read(b, k, b.length - k); if (r < 0) break; k += r; } } finally { in.close(); }
            JSONObject o = new JSONObject(new String(b, "UTF-8"));
            NavMap m = NavMap.decode(o.getString("map"));
            synchronized (this) {
                core.setPrior(m); core.homeX = o.optDouble("hx", 0); core.homeY = o.optDouble("hy", 0);
                core.mapMode = "map".equals(o.optString("mode")) ? SlamCore.MAP_PRIOR : SlamCore.LOC;
                core.setPose(core.homeX, core.homeY, 0, true, 180);
                priorName = o.optString("name", "");
            }
        } catch (Throwable ignored) { }
    }

    // ------------------------------------------------------------ parametry

    public void defaults() {
        SlamCore c = core;
        headingMode = "auto"; useGyro = true; c.compassW = 0.004; c.thRange = 8; c.tRange = 0.30; c.thStep = 2; c.tStep = 0.05;
        c.acceptMin = 0.30; c.minMm = 150; c.maxMm = 8000; c.insMove = 0.05; c.insTurn = 2; c.occ = 85; c.free = 40; maxRate = 0;
        c.autoSigma = false; c.sigma = 0.20; c.fastTurn = 60;
        if (Math.abs(c.res - 0.05f) > 1e-4) { c.res = 0.05f; resetReq = true; }
        saveParams();
    }

    private static double cl(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

    public boolean set(java.util.Map<String, String> q) {
        SlamCore c = core;
        boolean ch = false;
        try {
            if (q.containsKey("heading")) { String h = q.get("heading"); if ("auto".equals(h) || "chassis".equals(h) || "module".equals(h) || "none".equals(h)) { headingMode = h; ch = true; } }
            if (q.containsKey("gyro")) { useGyro = "1".equals(q.get("gyro")) || "true".equals(q.get("gyro")); ch = true; }
            if (q.containsKey("compassW")) { c.compassW = cl(Double.parseDouble(q.get("compassW")), 0, 0.05); ch = true; }
            if (q.containsKey("thRange")) { c.thRange = cl(Double.parseDouble(q.get("thRange")), 1, 30); ch = true; }
            if (q.containsKey("tRange")) { c.tRange = cl(Double.parseDouble(q.get("tRange")), 0.05, 1.0); ch = true; }
            if (q.containsKey("thStep")) { c.thStep = cl(Double.parseDouble(q.get("thStep")), 0.5, 5); ch = true; }
            if (q.containsKey("tStep")) { c.tStep = cl(Double.parseDouble(q.get("tStep")), 0.02, 0.2); ch = true; }
            if (q.containsKey("accept")) { c.acceptMin = cl(Double.parseDouble(q.get("accept")), 0, 0.9); ch = true; }
            if (q.containsKey("minMm")) { c.minMm = (int) cl(Double.parseDouble(q.get("minMm")), 50, 2000); ch = true; }
            if (q.containsKey("maxMm")) { c.maxMm = (int) cl(Double.parseDouble(q.get("maxMm")), 500, 30000); ch = true; }
            if (q.containsKey("insMove")) { c.insMove = cl(Double.parseDouble(q.get("insMove")), 0.01, 1); ch = true; }
            if (q.containsKey("insTurn")) { c.insTurn = cl(Double.parseDouble(q.get("insTurn")), 0.5, 30); ch = true; }
            if (q.containsKey("occ")) { c.occ = (int) cl(Double.parseDouble(q.get("occ")), 5, 300); ch = true; }
            if (q.containsKey("free")) { c.free = (int) cl(Double.parseDouble(q.get("free")), 1, 200); ch = true; }
            if (q.containsKey("rate")) { maxRate = cl(Double.parseDouble(q.get("rate")), 0, 20); ch = true; }
            if (q.containsKey("sigma")) { double v = Double.parseDouble(q.get("sigma")); c.autoSigma = v <= 0; if (v > 0) c.sigma = cl(v, 0.03, 0.3); ch = true; }
            if (q.containsKey("fastTurn")) { c.fastTurn = cl(Double.parseDouble(q.get("fastTurn")), 10, 360); ch = true; }
            if (q.containsKey("res")) {
                float r = (float) cl(Double.parseDouble(q.get("res")), 0.02, 0.2);
                if (Math.abs(r - c.res) > 1e-4) { c.res = r; resetReq = true; }
                ch = true;
            }
        } catch (NumberFormatException ignored) { }
        if (ch) saveParams();
        return ch;
    }

    private android.content.SharedPreferences prefs() { return svc.getSharedPreferences("maros_slam3", android.content.Context.MODE_PRIVATE); }

    private void saveParams() {
        SlamCore c = core;
        prefs().edit().putFloat("res", c.res).putString("heading", headingMode).putBoolean("gyro", useGyro).putFloat("compassW", (float) c.compassW)
                .putFloat("thRange", (float) c.thRange).putFloat("tRange", (float) c.tRange).putFloat("thStep", (float) c.thStep).putFloat("tStep", (float) c.tStep)
                .putFloat("accept", (float) c.acceptMin).putInt("minMm", c.minMm).putInt("maxMm", c.maxMm)
                .putFloat("insMove", (float) c.insMove).putFloat("insTurn", (float) c.insTurn).putInt("occ", c.occ).putInt("free", c.free)
                .putFloat("rate", (float) maxRate).putFloat("sigma", c.autoSigma ? 0 : (float) c.sigma).putFloat("fastTurn", (float) c.fastTurn).commit();
    }

    private void loadParams() {
        android.content.SharedPreferences p = prefs();
        if (!p.contains("res")) return;
        SlamCore c = core;
        c.res = p.getFloat("res", 0.05f); headingMode = p.getString("heading", "auto"); useGyro = p.getBoolean("gyro", true);
        c.compassW = p.getFloat("compassW", 0.004f); c.thRange = p.getFloat("thRange", 8); c.tRange = p.getFloat("tRange", 0.3f);
        c.thStep = p.getFloat("thStep", 2); c.tStep = p.getFloat("tStep", 0.05f); c.acceptMin = p.getFloat("accept", 0.3f);
        c.minMm = p.getInt("minMm", 150); c.maxMm = p.getInt("maxMm", 8000); c.insMove = p.getFloat("insMove", 0.05f); c.insTurn = p.getFloat("insTurn", 2);
        c.occ = p.getInt("occ", 85); c.free = p.getInt("free", 40); maxRate = p.getFloat("rate", 0);
        float sg = p.getFloat("sigma", 0.2f); c.autoSigma = sg <= 0; if (sg > 0) c.sigma = sg;
        c.fastTurn = p.getFloat("fastTurn", 60);
    }

    private JSONObject paramsJson() throws Exception {
        SlamCore c = core;
        return new JSONObject().put("res", c.res).put("heading", headingMode).put("gyro", useGyro).put("compassW", c.compassW).put("thRange", c.thRange).put("tRange", c.tRange)
                .put("thStep", c.thStep).put("tStep", c.tStep).put("accept", c.acceptMin).put("minMm", c.minMm).put("maxMm", c.maxMm)
                .put("insMove", c.insMove).put("insTurn", c.insTurn).put("occ", c.occ).put("free", c.free).put("rate", maxRate)
                .put("sigma", c.autoSigma ? 0 : c.sigma).put("fastTurn", c.fastTurn);
    }

    // ------------------------------------------------------------ smycka

    public void run() {
        try { loadParams(); } catch (Throwable ignored) { }
        loadPrior();
        while (alive) {
            try {
                if (resetReq) { synchronized (this) { resetReq = false; core.reset(); poseYaw = Double.NaN; anchorLat = Double.NaN; anchorAlt = Double.NaN; histN = 0; lastYaw = Double.NaN; } }
                long c = svc.lidar.counter();
                if (!run || c == lastCounter || c == 0) { Thread.sleep(40); continue; }
                if (maxRate > 0 && System.currentTimeMillis() - lastProc < 1000 / maxRate) { Thread.sleep(20); continue; }
                lastProc = System.currentTimeMillis();
                lastCounter = c;
                svc.lidar.copy(scan);
                svc.sensors.touch();                        // IMU musi bezet
                long now = android.os.SystemClock.uptimeMillis();
                double dt = lastScanT == 0 ? 0 : (now - lastScanT) / 1000.0;
                lastScanT = now;
                double yaw = useGyro ? svc.sensors.yawSum() : Double.NaN;
                double gd = Double.isNaN(yaw) || Double.isNaN(lastYaw) ? Double.NaN : yaw - lastYaw;
                lastYaw = yaw;
                double comp = compass();
                long t0 = System.nanoTime();
                synchronized (this) {
                    boolean wasFirst = core.first;
                    core.process(scan, comp, gd, dt);
                    poseYaw = yaw; poseT = now;
                    if (wasFirst && !core.first) anchor();
                    scoreHist[histN % scoreHist.length] = (float) core.lastScore;
                    double ms = (System.nanoTime() - t0) / 1e6;
                    lastMs = ms;
                    avgMs = avgMs == 0 ? ms : avgMs * 0.9 + ms * 0.1;
                    msHist[histN % msHist.length] = (float) ms;
                    histN++;
                }
            } catch (InterruptedException e) {
                return;
            } catch (Throwable ignored) {
                try { Thread.sleep(200); } catch (InterruptedException e) { return; }
            }
        }
    }

    /** Kompas: IMU podvozku (HW-290), kdyz je cerstve, jinak modul; NaN = nepouzivat. */
    private double compass() {
        String m = headingMode;
        if ("none".equals(m)) { compassSrc = "kompas vypnutý"; return Double.NaN; }
        try {
            JSONObject ch = svc.udp.chassis();
            if (!"module".equals(m) && ch != null && ch.optBoolean("imu") && ch.optLong("ageMs", 9999) < 1500) { compassSrc = "kompas podvozku"; return ch.optDouble("hdg"); }
            JSONObject imu = svc.sensors.imuJson();
            if (!"chassis".equals(m) && imu.has("heading")) { compassSrc = "kompas modulu"; return imu.optDouble("heading"); }
        } catch (Throwable ignored) { }
        compassSrc = "bez kompasu";
        return Double.NaN;
    }

    private void anchor() {
        try {
            JSONObject g = svc.sensors.gpsJson();
            if (g.optBoolean("fix")) { anchorLat = g.optDouble("lat"); anchorLon = g.optDouble("lon"); anchorAlt = g.optDouble("altMsl", Double.NaN); }
        } catch (Throwable ignored) { }
    }

    // ------------------------------------------------------------ pro navigaci

    private double poseYaw = Double.NaN;
    private long poseT;
    /** {x, y, kurz, shoda, prah, prijato, ztraceno, gyro v okamziku skenu, meritko gyra, posun gyra, cas skenu (uptime ms)} */
    public synchronized double[] pose() { return new double[] { core.px, core.py, core.pth, core.lastScore, core.acceptMin, core.accepted, core.lost, poseYaw, core.gyroScale, core.gyroBias, poseT }; }
    public synchronized double[] boundsM() { return core.boundsM(); }
    public synchronized byte[] sample(double x0, double y0, double cs, int w, int h) { return core.sample(x0, y0, cs, w, h); }
    public int mapSeq() { return core.mapSeq; }

    // ------------------------------------------------------------ stav pro GUI

    private static double r2(double v) { return Math.round(v * 100) / 100.0; }

    public synchronized JSONObject json() {
        SlamCore c = core;
        JSONObject o = new JSONObject();
        try {
            o.put("running", run);
            o.put("scans", c.scans); o.put("accepted", c.accepted); o.put("rejected", c.rejected); o.put("inserted", c.inserted);
            o.put("acceptPct", c.scans > 0 ? Math.round(c.accepted * 1000.0 / c.scans) / 10.0 : 0);
            o.put("score", Math.round(c.lastScore * 1000) / 1000.0);
            o.put("avgScore", Math.round(c.avgScore * 1000) / 1000.0);
            o.put("ms", Math.round(lastMs)); o.put("avgMs", Math.round(avgMs));
            o.put("distM", Math.round(c.distM * 10) / 10.0);
            o.put("headingSrc", c.headingInfo + (compassSrc.length() > 0 ? " · " + compassSrc : ""));
            o.put("gyroScale", r2(c.gyroScale)); o.put("gyroBias", r2(c.gyroBias));
            o.put("sigma", Math.round(c.sigma * 1000) / 1000.0);
            o.put("lost", c.lost); o.put("relocs", c.relocs);
            if (!Double.isNaN(c.compOff)) o.put("compOff", Math.round(c.compOff * 10) / 10.0);
            o.put("res", c.res);
            o.put("mapMode", c.mapMode == SlamCore.LOC ? "loc" : c.mapMode == SlamCore.MAP_PRIOR ? "map+prior" : "map");
            o.put("keyMode", c.keyMode == SlamCore.KEY_AUTO ? "auto" : c.keyMode == SlamCore.KEY_MANUAL ? "manual" : "cont");
            o.put("keys", c.keys.size());
            if (c.keyReq) o.put("keyPending", true);
            if (c.hasPrior()) {
                JSONObject pr = new JSONObject().put("name", priorName).put("localized", !c.initSearch).put("ambiguous", c.initAmbig)
                        .put("tries", c.initTries).put("home", new JSONArray().put(r2(c.homeX)).put(r2(c.homeY)));
                if (c.pbx1 >= c.pbx0) pr.put("bounds", new JSONObject().put("x0", (c.pbx0 - N / 2) * c.res).put("y0", (c.pby0 - N / 2) * c.res)
                        .put("x1", (c.pbx1 + 1 - N / 2) * c.res).put("y1", (c.pby1 + 1 - N / 2) * c.res));
                pr.put("inFence", c.inFence(c.px, c.py));
                o.put("prior", pr);
            }
            o.put("params", paramsJson());
            if (!Double.isNaN(c.hdgDelta)) o.put("hdgDelta", Math.round(c.hdgDelta * 10) / 10.0);
            o.put("points", c.lastPts.length / 2);
            o.put("mapSeq", c.mapSeq);
            o.put("pose", new JSONObject().put("x", r2(c.px)).put("y", r2(c.py)).put("th", Math.round(c.pth * 10) / 10.0));
            int known = 0, occ = 0;
            if (c.bx1 >= c.bx0 || c.pbx1 >= c.pbx0) {
                for (int y = c.by0; y <= c.by1; y++) for (int x = c.bx0, o2 = y * N + c.bx0; x <= c.bx1; x++, o2++) {
                    short v = c.lo[o2];
                    if (v != 0) known++;
                    if (v > 100) occ++;
                }
                double[] b = c.boundsM();
                o.put("bounds", new JSONObject().put("x0", b[0]).put("y0", b[1]).put("x1", b[2]).put("y1", b[3]));
            }
            o.put("areaM2", Math.round(known * c.res * c.res * 10) / 10.0);
            o.put("occCells", occ);
            o.put("edge", c.bx1 >= c.bx0 && (c.bx0 < 20 || c.by0 < 20 || c.bx1 > N - 20 || c.by1 > N - 20));
            JSONArray t = new JSONArray();
            int step = Math.max(1, c.traj.size() / 600);
            for (int i = 0; i < c.traj.size(); i += step) t.put(new JSONArray().put(r2(c.traj.get(i)[0])).put(r2(c.traj.get(i)[1])));
            o.put("traj", t);
            JSONArray sp = new JSONArray();
            float[] lp = c.lastPts;
            for (int i = 0; i + 1 < lp.length; i += 2) sp.put(new JSONArray().put(r2(lp[i])).put(r2(lp[i + 1])));
            o.put("scan", sp);
            JSONArray h = new JSONArray(), mh = new JSONArray();
            int cnt = Math.min(histN, scoreHist.length);
            for (int i = 0; i < cnt; i++) {
                int k = (histN - cnt + i) % scoreHist.length;
                h.put(Math.round(scoreHist[k] * 1000) / 1000.0);
                mh.put(Math.round(msHist[k]));
            }
            o.put("scoreHist", h);
            o.put("msHist", mh);
            if (!Double.isNaN(anchorLat)) {
                JSONObject a = new JSONObject().put("lat", anchorLat).put("lon", anchorLon);
                if (!Double.isNaN(anchorAlt)) a.put("alt", anchorAlt);
                o.put("anchor", a);
            }
        } catch (Exception ignored) { }
        return o;
    }

    /** Mapa jako PNG (vyrez zapsane oblasti, sever nahore, 1 px = 1 bunka). */
    public synchronized byte[] png() {
        SlamCore c = core;
        if (png != null && pngSeq == c.mapSeq) return png;
        int ux0 = Math.min(c.bx0, c.pbx0), uy0 = Math.min(c.by0, c.pby0), ux1 = Math.max(c.bx1, c.pbx1), uy1 = Math.max(c.by1, c.pby1);
        boolean empty = ux1 < ux0;
        int w = empty ? 1 : ux1 - ux0 + 1, h = empty ? 1 : uy1 - uy0 + 1;
        int[] px = new int[w * h];
        for (int y = 0; y < h; y++) {
            int gy = uy1 - y;
            for (int x = 0; x < w; x++) {
                int v = empty ? 0 : c.lo[gy * N + ux0 + x];
                if (v == 0 && c.prior != null && !empty) {
                    int o = gy * N + ux0 + x;
                    if (c.fence[o] != 0) { px[y * w + x] = 0xFF5A2027; continue; }
                    if (c.prior[o] == NavMap.WALL) { px[y * w + x] = 0xFF7E8C99; continue; }
                    if (c.prior[o] == NavMap.FREE) { px[y * w + x] = 0xFF30373D; continue; }
                }
                if (v == 0) { px[y * w + x] = 0xFF1A1E22; continue; }
                int g = v < 0 ? 200 + Math.min(40, -v / 6) : Math.max(0, 140 - v / 3);
                px[y * w + x] = v > 0 ? (0xFF000000 | (g << 16) | (g << 8) | Math.min(255, g + 30)) : (0xFF000000 | (g << 16) | (g << 8) | g);
            }
        }
        Bitmap b = Bitmap.createBitmap(px, w, h, Bitmap.Config.ARGB_8888);
        ByteArrayOutputStream bo = new ByteArrayOutputStream();
        b.compress(Bitmap.CompressFormat.PNG, 100, bo);
        b.recycle();
        png = bo.toByteArray();
        pngSeq = c.mapSeq;
        return png;
    }

    public synchronized String save(File dir) throws Exception {
        SlamCore c = core;
        if (c.bx1 < c.bx0) throw new Exception("mapa je prázdná");
        dir.mkdirs();
        String base = "slam_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        FileOutputStream f = new FileOutputStream(new File(dir, base + ".png"));
        try { f.write(png()); } finally { f.close(); }
        int w = c.bx1 - c.bx0 + 1, h = c.by1 - c.by0 + 1;
        ByteArrayOutputStream pg = new ByteArrayOutputStream(w * h + 32);
        pg.write(("P5\n" + w + " " + h + "\n255\n").getBytes("US-ASCII"));
        for (int y = 0; y < h; y++) {
            int gy = c.by1 - y;
            for (int x = 0; x < w; x++) {
                int v = c.lo[gy * N + c.bx0 + x];
                pg.write(v == 0 ? 205 : v < 0 ? 254 : 0);
            }
        }
        f = new FileOutputStream(new File(dir, base + ".pgm"));
        try { pg.writeTo(f); } finally { f.close(); }
        double[] b = c.boundsM();
        String yaml = "image: " + base + ".pgm\nresolution: " + c.res + "\norigin: [" + b[0] + ", " + b[1]
                + ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
                + (!Double.isNaN(anchorLat) ? "# geo kotva pocatku (0,0): lat " + anchorLat + ", lon " + anchorLon + "; osy: x = vychod, y = sever\n" : "");
        f = new FileOutputStream(new File(dir, base + ".yaml"));
        try { f.write(yaml.getBytes("UTF-8")); } finally { f.close(); }
        return base;
    }
}
