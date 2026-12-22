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
    private volatile String headingMode = "auto";     // kompas: auto | bridge | chassis | module | none
    private double lastBridgeYaw = Double.NaN;
    private boolean gyroFromBridge;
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
    private byte[] pngL;                              // jen naucena mapa (pruhledne pozadi)
    private int pngLSeq = -1;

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
        core.setPrior(null); core.mapMode = SlamCore.MAP; core.initSearch = false; core.regionSearch = false; core.lost = 0; priorName = "";
        try { new File(svc.getFilesDir(), "nav_prior.txt").delete(); } catch (Throwable ignored) { }
    }

    /** Novy start (napr. robot postaven do jine mistnosti): poloha + hledani kurzu. */
    public synchronized void setPose(double x, double y, double th, double half) { setPose(x, y, th, half, 0.6); }

    /** Rucni synchronizace: robot je priblizne tady (half st kurzu, range m polohy), dopresni se podle mapy. */
    public synchronized void setPose(double x, double y, double th, double half, double range) {
        if (Double.isNaN(th)) { double c = compass(); th = Double.isNaN(c) ? 0 : c; if (Double.isNaN(c)) half = 180; }
        boolean map = core.hasPrior() || core.bx1 >= core.bx0;
        core.setPose(x, y, th, map, half, range);
        run = true;
    }

    /** Najit robota v mistnosti (mnohouhelnik v m SLAM) nebo v cele mape (null). */
    public synchronized void find(double[] poly) { core.findIn(poly); run = true; }

    public synchronized void setMapMode(String m) {
        core.mapMode = "loc".equals(m) && core.hasPrior() ? SlamCore.LOC : core.hasPrior() ? SlamCore.MAP_PRIOR : SlamCore.MAP;
    }

    public synchronized void setKeyMode(String m) { core.keyMode = "auto".equals(m) ? SlamCore.KEY_AUTO : "manual".equals(m) ? SlamCore.KEY_MANUAL : SlamCore.KEY_CONT; }
    public void requestKey() { core.requestKey(); }
    public synchronized boolean deleteKey(int id) { return core.deleteKey(id); }
    public synchronized int sharpen() { return core.sharpen(); }

    // ---- vizualni odometrie z panelu Vize (telefon operatora): pohyb robota mezi skeny pro fuzi
    private double voF, voR, voTh; private long voAt, voN;
    private long lastScanAt, odoAt; private int odoUsed;        // odometrie podvozku jako predpoved pohybu
    /** Tri polohy v jednom case: SLAM (skutecna), odometrie podvozku ted (aktualni), vazba mezi nimi. */
    public final MotionSync motion = new MotionSync();
    public volatile boolean deskew = true; private final int[] deskTmp = new int[360]; private int deskewed;
    public boolean odoActive() { return odoAt != 0 && android.os.SystemClock.uptimeMillis() - odoAt < 1500; }
    public volatile int voQ;

    /** Prirustek pohybu z kamery v souradnicich robota (m, m, st po smeru hodin). */
    public synchronized void addVo(double f, double r, double th, int q) {
        if (Math.abs(f) > 1 || Math.abs(r) > 1 || Math.abs(th) > 60) return;           // nesmysl (ztracena odometrie)
        voF += f; voR += r; voTh += th; voAt = android.os.SystemClock.uptimeMillis(); voN++; voQ = q;
    }

    /** Pohyb z kamery od minuleho skenu, nebo null (kamera neposila / fuze vypnuta). */
    private synchronized double[] takeVo(long now) {
        if (!core.fuse || voAt == 0 || now - voAt > 600) { voF = voR = voTh = 0; return null; }
        double[] o = { voF, voR, voTh };
        voF = voR = voTh = 0;
        return o;
    }

    public boolean voActive() { return voAt != 0 && android.os.SystemClock.uptimeMillis() - voAt < 1000; }
    public synchronized boolean inFence(double x, double y) { return core.inFence(x, y); }
    public synchronized int fencePoints(double x, double y, double th, double r, float[] of, float[] or, int from, int max) { return core.fencePoints(x, y, th, r, of, or, from, max); }
    public synchronized double[] home() { return new double[] { core.homeX, core.homeY }; }
    public synchronized boolean localized() { return !core.initSearch; }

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

    // ------------------------------------------------------------ verze mapy (ulozit / nacist / pokracovat / export)

    private volatile String version = "";

    public static File slamDir() { return new File(android.os.Environment.getExternalStorageDirectory(), "MAROS/slam"); }

    static String safe(String n) {
        String s = n == null ? "" : n.trim().replaceAll("[^A-Za-z0-9 _.\\-áčďéěíňóřšťúůýžÁČĎÉĚÍŇÓŘŠŤÚŮÝŽ]", "_");
        if (s.length() > 60) s = s.substring(0, 60);
        return s.length() == 0 ? "mapa_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) : s;
    }

    /**
     * Ulozi celou mapu jako verzi do MAROS/slam/<jmeno>/ (SD karta modulu): session.json (klice se skeny, pripravena mapa,
     * naucena mapa, start, rezimy, extra od operatora = plan + navazani na dum) a export map.png, map.pgm + map.yaml (ROS).
     */
    public String saveVersion(String name, JSONObject extra) throws Exception {
        String nm = safe(name);
        File dir = new File(slamDir(), nm);
        dir.mkdirs();
        JSONObject o = new JSONObject();
        NavMap g;
        synchronized (this) {
            SlamCore c = core;
            o.put("format", "maros-slam-1").put("name", nm).put("time", System.currentTimeMillis()).put("res", c.res);
            o.put("home", new JSONArray().put(c.homeX).put(c.homeY));
            o.put("mapMode", c.mapMode).put("keyMode", c.keyMode);
            o.put("pose", new JSONArray().put(r2(c.px)).put(r2(c.py)).put(Math.round(c.pth * 10) / 10.0));
            if (c.prior != null) o.put("prior", priorMap().encode());
            g = grid();
            if (g != null) o.put("grid", g.encode());
            JSONArray ks = new JSONArray();
            for (SlamCore.Key k : c.keys) ks.put(SlamCore.keyString(k));
            o.put("keys", ks);
            if (extra != null) o.put("extra", extra);
            o.put("priorName", priorName);
            writeExport(dir, "map");
        }
        write(new File(dir, "session.json"), o.toString());
        JSONObject meta = new JSONObject().put("name", nm).put("time", o.getLong("time")).put("keys", o.getJSONArray("keys").length())
                .put("prior", o.has("prior")).put("areaM2", json().optDouble("areaM2", 0)).put("priorName", priorName);
        if (extra != null) meta.put("prop", extra.optString("propName", ""));
        write(new File(dir, "meta.json"), meta.toString());
        version = nm;
        return nm;
    }

    public JSONArray versions() {
        JSONArray a = new JSONArray();
        File[] ds = slamDir().listFiles();
        if (ds == null) return a;
        java.util.Arrays.sort(ds, new java.util.Comparator<File>() { public int compare(File x, File y) { long a = x.lastModified(), b = y.lastModified(); return a < b ? 1 : a > b ? -1 : 0; } });
        for (File d : ds) {
            File m = new File(d, "meta.json");
            if (!d.isDirectory() || !new File(d, "session.json").exists()) continue;
            try { a.put(m.exists() ? new JSONObject(read(m)).put("dir", "MAROS/slam/" + d.getName()).put("path", d.getAbsolutePath()) : new JSONObject().put("name", d.getName()).put("time", d.lastModified()).put("dir", "MAROS/slam/" + d.getName()).put("path", d.getAbsolutePath())); }
            catch (Exception ignored) { }
        }
        return a;
    }

    /** Nacte verzi a pokracuje: pripravena + naucena mapa, klice; robot se pak musi najit (mistnost / cela mapa). */
    public JSONObject loadVersion(String name) throws Exception {
        File dir = new File(slamDir(), safe(name));
        JSONObject o = new JSONObject(read(new File(dir, "session.json")));
        NavMap pr = o.has("prior") ? NavMap.decode(o.getString("prior")) : null;
        NavMap g = o.has("grid") ? NavMap.decode(o.getString("grid")) : null;
        java.util.List<SlamCore.Key> ks = new java.util.ArrayList<SlamCore.Key>();
        JSONArray ka = o.optJSONArray("keys");
        for (int i = 0; ka != null && i < ka.length(); i++) ks.add(SlamCore.parseKey(ka.getString(i)));
        synchronized (this) {
            core.reset();
            core.setPrior(pr);
            JSONArray hm = o.optJSONArray("home");
            core.homeX = hm == null ? 0 : hm.optDouble(0, 0); core.homeY = hm == null ? 0 : hm.optDouble(1, 0);
            core.restore(ks, g);
            core.mapMode = o.optInt("mapMode", pr != null ? SlamCore.LOC : SlamCore.MAP);
            core.keyMode = o.optInt("keyMode", SlamCore.KEY_AUTO);
            JSONArray ps = o.optJSONArray("pose");
            core.setPose(ps == null ? core.homeX : ps.optDouble(0), ps == null ? core.homeY : ps.optDouble(1), ps == null ? 0 : ps.optDouble(2), true, 180, 0.6);
            priorName = o.optString("priorName", "");
            poseYaw = Double.NaN; lastYaw = Double.NaN; histN = 0;
            run = true;
            version = o.optString("name", name);
        }
        if (pr != null) savePrior(pr, core.mapMode == SlamCore.LOC ? "loc" : "map", core.homeX, core.homeY);
        JSONObject r = new JSONObject().put("name", version).put("keys", ks.size());
        if (o.has("extra")) r.put("extra", o.getJSONObject("extra"));
        return r;
    }

    public boolean deleteVersion(String name) {
        File dir = new File(slamDir(), safe(name));
        File[] fs = dir.listFiles();
        if (fs != null) for (File f : fs) f.delete();
        return dir.delete();
    }

    /** Pripravena mapa zpet jako NavMap (v souradnicich SLAM). */
    private NavMap priorMap() {
        SlamCore c = core;
        int w = c.pbx1 - c.pbx0 + 1, h = c.pby1 - c.pby0 + 1;
        NavMap m = new NavMap(w, h, c.res, (c.pbx0 - N / 2) * c.res, (c.pby0 - N / 2) * c.res);
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
            int o = (c.pby0 + y) * N + c.pbx0 + x;
            m.c[y * w + x] = c.fence[o] != 0 ? NavMap.FENCE : c.prior[o];
        }
        return m;
    }

    private static void write(File f, String s) throws Exception {
        FileOutputStream o = new FileOutputStream(f);
        try { o.write(s.getBytes("UTF-8")); } finally { o.close(); }
    }

    private static String read(File f) throws Exception {
        byte[] b = new byte[(int) f.length()];
        java.io.FileInputStream in = new java.io.FileInputStream(f);
        try { int k = 0; while (k < b.length) { int r = in.read(b, k, b.length - k); if (r < 0) break; k += r; } } finally { in.close(); }
        return new String(b, "UTF-8");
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
                core.findIn(null);                               // po restartu modulu robot nemusi stat na startu: hledat v cele mape domu
                priorName = o.optString("name", "");
            }
        } catch (Throwable ignored) { }
    }

    // ------------------------------------------------------------ parametry

    public void defaults() {
        SlamCore c = core;
        headingMode = "auto"; useGyro = true; c.compassW = 0.004; motion.gain = 0.6; c.thRange = 8; c.tRange = 0.30; c.thStep = 2; c.tStep = 0.05;
        c.acceptMin = 0.30; c.minMm = 150; c.maxMm = 8000; c.insMove = 0.05; c.insTurn = 2; c.occ = 85; c.free = 40; maxRate = 0;
        c.autoSigma = false; c.sigma = 0.20; c.fastTurn = 60; c.snap = true; c.priorLock = true; c.fuse = true;
        if (Math.abs(c.res - 0.05f) > 1e-4) { c.res = 0.05f; resetReq = true; }
        saveParams();
    }

    private static double cl(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

    public boolean set(java.util.Map<String, String> q) {
        SlamCore c = core;
        boolean ch = false;
        try {
            if (q.containsKey("heading")) { String h = q.get("heading"); if ("auto".equals(h) || "bridge".equals(h) || "chassis".equals(h) || "module".equals(h) || "none".equals(h)) { headingMode = h; ch = true; } }
            if (q.containsKey("sharp")) { c.snap = "1".equals(q.get("sharp")) || "true".equals(q.get("sharp")); ch = true; }      // ostre steny pri opakovanych prujezdech
            if (q.containsKey("lock")) { c.priorLock = "1".equals(q.get("lock")) || "true".equals(q.get("lock")); ch = true; }     // pevne zdi z planu domu
            if (q.containsKey("fuse")) { c.fuse = "1".equals(q.get("fuse")) || "true".equals(q.get("fuse")); ch = true; }      // fuze s vizualni odometrii
            if (q.containsKey("odoFix")) { motion.gain = cl(Double.parseDouble(q.get("odoFix")), 0, 1); ch = true; }      // korekce odometrie podvozku ze SLAM (0 = vypnuto)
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
        prefs().edit().putFloat("res", c.res).putString("heading", headingMode).putBoolean("gyro", useGyro).putFloat("compassW", (float) c.compassW).putFloat("odoFix", (float) motion.gain)
                .putFloat("thRange", (float) c.thRange).putFloat("tRange", (float) c.tRange).putFloat("thStep", (float) c.thStep).putFloat("tStep", (float) c.tStep)
                .putFloat("accept", (float) c.acceptMin).putInt("minMm", c.minMm).putInt("maxMm", c.maxMm)
                .putFloat("insMove", (float) c.insMove).putFloat("insTurn", (float) c.insTurn).putInt("occ", c.occ).putInt("free", c.free)
                .putFloat("rate", (float) maxRate).putFloat("sigma", c.autoSigma ? 0 : (float) c.sigma).putFloat("fastTurn", (float) c.fastTurn)
                .putBoolean("sharp", c.snap).putBoolean("lock", c.priorLock).putBoolean("fuse", c.fuse).commit();
    }

    private void loadParams() {
        android.content.SharedPreferences p = prefs();
        if (!p.contains("res")) return;
        SlamCore c = core;
        c.res = p.getFloat("res", 0.05f); headingMode = p.getString("heading", "auto"); useGyro = p.getBoolean("gyro", true);
        c.compassW = p.getFloat("compassW", 0.004f); motion.gain = p.getFloat("odoFix", 0.6f); c.thRange = p.getFloat("thRange", 8); c.tRange = p.getFloat("tRange", 0.3f);
        c.thStep = p.getFloat("thStep", 2); c.tStep = p.getFloat("tStep", 0.05f); c.acceptMin = p.getFloat("accept", 0.3f);
        c.minMm = p.getInt("minMm", 150); c.maxMm = p.getInt("maxMm", 8000); c.insMove = p.getFloat("insMove", 0.05f); c.insTurn = p.getFloat("insTurn", 2);
        c.occ = p.getInt("occ", 85); c.free = p.getInt("free", 40); maxRate = p.getFloat("rate", 0);
        float sg = p.getFloat("sigma", 0.2f); c.autoSigma = sg <= 0; if (sg > 0) c.sigma = sg;
        c.fastTurn = p.getFloat("fastTurn", 60);
        c.snap = p.getBoolean("sharp", true); c.priorLock = p.getBoolean("lock", true); c.fuse = p.getBoolean("fuse", true);
    }

    private JSONObject paramsJson() throws Exception {
        SlamCore c = core;
        return new JSONObject().put("res", c.res).put("heading", headingMode).put("gyro", useGyro).put("compassW", c.compassW).put("thRange", c.thRange).put("tRange", c.tRange)
                .put("thStep", c.thStep).put("tStep", c.tStep).put("accept", c.acceptMin).put("minMm", c.minMm).put("maxMm", c.maxMm)
                .put("insMove", c.insMove).put("insTurn", c.insTurn).put("occ", c.occ).put("free", c.free).put("rate", maxRate)
                .put("sigma", c.autoSigma ? 0 : c.sigma).put("fastTurn", c.fastTurn).put("sharp", c.snap).put("lock", c.priorLock).put("fuse", c.fuse).put("odoFix", motion.gain);
    }

    // ------------------------------------------------------------ smycka

    public void run() {
        try { loadParams(); } catch (Throwable ignored) { }
        loadPrior();
        while (alive) {
            try {
                if (resetReq) { synchronized (this) { resetReq = false; core.reset(); motion.reset(); poseYaw = Double.NaN; anchorLat = Double.NaN; anchorAlt = Double.NaN; histN = 0; lastYaw = Double.NaN; } }
                long c = svc.lidar.counter();
                if (!run || c == lastCounter || c == 0) { Thread.sleep(40); continue; }
                if (maxRate > 0 && System.currentTimeMillis() - lastProc < 1000 / maxRate) { Thread.sleep(20); continue; }
                lastProc = System.currentTimeMillis();
                lastCounter = c;
                svc.lidar.copy(scan);
                svc.sensors.touch();                        // IMU musi bezet
                long now = android.os.SystemClock.uptimeMillis();
                long scanAt = svc.lidar.lastAt();
                double dt = lastScanT == 0 ? 0 : (now - lastScanT) / 1000.0;
                lastScanT = now;
                double yaw = useGyro ? svc.sensors.yawSum() : Double.NaN;
                double gd = Double.isNaN(yaw) || Double.isNaN(lastYaw) ? Double.NaN : yaw - lastYaw;
                lastYaw = yaw;
                // IMU LiDAR Bridge (pevne na podvozku, kurz presne v okamziku skenu): otoceni mezi skeny a kompas maji prednost
                double[] bi = "module".equals(headingMode) || "chassis".equals(headingMode) || "none".equals(headingMode) ? null : svc.lidar.imu();
                boolean bridgeGyro = bi != null && useGyro;
                if (bridgeGyro) {
                    gd = Double.isNaN(lastBridgeYaw) ? Double.NaN : bi[1] - lastBridgeYaw;
                    lastBridgeYaw = bi[1];
                } else lastBridgeYaw = Double.NaN;
                if (bridgeGyro != gyroFromBridge) { gyroFromBridge = bridgeGyro; synchronized (this) { core.resetGyroCal(); } }
                // kompas bridge jen na vyslovnou volbu (nekalibrovany kompas by SLAM tahl ke spatnemu smeru); automaticky jen jeho gyro
                boolean bridgeComp = bi != null && "bridge".equals(headingMode) && ((int) bi[2] & 2) != 0;
                double comp = bridgeComp ? bi[0] : compass();
                if (bi != null) compassSrc = bridgeComp ? "IMU + kompas LiDAR Bridge" : "gyro LiDAR Bridge · " + compassSrc;
                long t0 = System.nanoTime();
                synchronized (this) {
                    boolean wasFirst = core.first;
                    // pohyb mezi skeny: odometrie podvozku (enkodery + IMU, v case skenu) ma prednost pred kamerou
                    double[] od = lastScanAt != 0 ? svc.udp.odoDelta(lastScanAt, scanAt) : null;
                    double[] vo = takeVo(now);
                    if (od != null) { odoUsed++; odoAt = now; }
                    // narovnani skenu: pohyb behem otacky (odometrie podvozku; bez ni aspon otoceni z gyra bridge)
                    int dur = svc.lidar.scanDurMs();
                    if (deskew && dur > 50 && dur < 400) {
                        double[] dm = svc.udp.odoDelta(scanAt - dur, scanAt);
                        if (dm == null && !Double.isNaN(gd) && dt > 0) dm = new double[] { 0, 0, gd / dt * dur / 1000.0 };
                        if (dm != null) { int mv = ScanDeskew.apply(scan, dm[0], dm[1], dm[2], deskTmp); if (mv > 0) deskewed++; }
                    }
                    boolean okScan = core.process(scan, comp, gd, dt, od != null ? od : vo);
                    lastScanAt = scanAt;
                    // vazba mapa <- odometrie podvozku (poloha "ted" bez zpozdeni pro navigaci a rizeni)
                    if (okScan && !core.initSearch && motion.gain > 0) motion.fix(scanAt, new double[] { core.px, core.py, core.pth }, svc.udp.odoAtX(scanAt));
                    poseYaw = gyroFromBridge ? Double.NaN : yaw; poseT = now;     // dopocet kurzu gyrem telefonu jen kdyz se jeho meritko ucilo
                    poseCh = svc.udp.chassisHeadingAt(scanAt);                    // kurz podvozku v okamziku skenu (rizeni bez zpozdeni)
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
            boolean chAbs = ch != null && (!ch.has("imuF") || (ch.optInt("imuF") & 0x08) != 0);      // F_HDG: kurz podvozku je z kompasu (ne jen gyro)
            if (!"module".equals(m) && ch != null && ch.optBoolean("imu") && chAbs && ch.optLong("ageMs", 9999) < 1500) { compassSrc = "kompas podvozku"; return ch.optDouble("hdg"); }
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
    public synchronized double[] pose() { return new double[] { core.px, core.py, core.pth, core.lastScore, core.acceptMin, core.accepted, core.lost, poseYaw, core.gyroScale, core.gyroBias, poseT, poseCh }; }
    private double poseCh = Double.NaN;
    public synchronized double[] boundsM() { return core.boundsM(); }
    public synchronized byte[] sample(double x0, double y0, double cs, int w, int h) { return core.sample(x0, y0, cs, w, h); }
    public int mapSeq() { return core.mapSeq; }

    // ------------------------------------------------------------ stav pro GUI

    private static double r2(double v) { return Math.round(v * 100) / 100.0; }

    /** Citace pro diagnostiku: {skeny, prijate, spatnych za sebou}. */
    public synchronized int[] counts() { return new int[] { (int) core.scans, (int) core.accepted, (int) core.lost }; }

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
            o.put("headingSrc", c.headingInfo + (compassSrc.length() > 0 ? " · " + compassSrc : "") + (c.fuse && odoActive() ? " · + odometrie podvozku" : c.fuse && voActive() ? " · + kamera (vizuální odometrie)" : ""));
            o.put("fusion", new JSONObject().put("on", c.fuse).put("camera", voActive()).put("odo", odoActive()).put("odoScans", odoUsed).put("deskewed", deskewed)
                    .put("sync", new JSONObject().put("ok", motion.valid(android.os.SystemClock.uptimeMillis())).put("innovM", Math.round(motion.innovAvg * 1000) / 1000.0).put("jumps", motion.jumps)
                            .put("chassisJitterMs", svc.udp.chClock.jitter()).put("bridgeTimed", svc.lidar.timed())).put("scans", c.fused).put("q", voQ));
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
            o.put("localized", !c.initSearch);
            if (c.initSearch) o.put("search", new JSONObject().put("region", c.regionSearch).put("tries", c.regionSearch ? c.regionTries : c.initTries)
                    .put("ambiguous", c.initAmbig).put("in", Math.round(c.lastCheck[0] * 100)).put("viol", Math.round(c.lastCheck[1] * 100)));
            o.put("version", version);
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
    /** Mřížka mapy pro simulaci / vzdálené zobrazení: {x0, y0, cs, w, h, g} - g = řetězec po řádcích (od y0 nahoru): 0 neznámo, 1 volno, 2 překážka. */
    public synchronized JSONObject gridJson(double cs) {
        SlamCore c = core; JSONObject o = new JSONObject();
        try {
            double[] b = c.boundsM();
            if (b == null) return o.put("w", 0).put("h", 0);
            cs = Math.max(c.res, cs);
            int w = (int) Math.ceil((b[2] - b[0]) / cs), h = (int) Math.ceil((b[3] - b[1]) / cs);
            while ((long) w * h > 160000) { cs *= 1.5; w = (int) Math.ceil((b[2] - b[0]) / cs); h = (int) Math.ceil((b[3] - b[1]) / cs); }
            byte[] g = c.sample(b[0], b[1], cs, w, h);
            char[] t = new char[g.length]; for (int i = 0; i < g.length; i++) t[i] = (char) ('0' + (g[i] < 0 || g[i] > 2 ? 0 : g[i]));
            o.put("x0", b[0]).put("y0", b[1]).put("cs", cs).put("w", w).put("h", h).put("seq", c.mapSeq).put("g", new String(t));
        } catch (Exception ignored) { }
        return o;
    }
    public synchronized byte[] png() { return png(false); }

    /**
     * Obrazek mapy. Naucena mapa (LiDAR) vyrazne: steny azurove (sytost podle jistoty), volno zelenosede; pripravena mapa
     * (plan domu) tlumene pod ni. learnedOnly = jen naucena mapa na pruhlednem pozadi (prekryv pres plan v panelu Domy).
     */
    public synchronized byte[] png(boolean learnedOnly) {
        SlamCore c = core;
        if (learnedOnly) { if (pngL != null && pngLSeq == c.mapSeq) return pngL; }
        else if (png != null && pngSeq == c.mapSeq) return png;
        int ux0 = Math.min(c.bx0, c.pbx0), uy0 = Math.min(c.by0, c.pby0), ux1 = Math.max(c.bx1, c.pbx1), uy1 = Math.max(c.by1, c.pby1);
        boolean empty = ux1 < ux0;
        int w = empty ? 1 : ux1 - ux0 + 1, h = empty ? 1 : uy1 - uy0 + 1;
        int[] px = new int[w * h];
        for (int y = 0; y < h; y++) {
            int gy = uy1 - y;
            for (int x = 0; x < w; x++) {
                int v = empty ? 0 : c.lo[gy * N + ux0 + x];
                if (v > 60) {                                                // naucena stena: azurova, sytejsi s jistotou
                    int a = Math.min(255, 150 + v / 4);
                    px[y * w + x] = (a << 24) | 0x0000E5FF; continue;
                }
                if (!learnedOnly && c.prior != null && !empty && c.prior[gy * N + ux0 + x] == NavMap.WALL) { px[y * w + x] = 0xFF4A535B; continue; }   // zed planu (pevna)
                if (v < -20) { px[y * w + x] = learnedOnly ? 0x5539704A : 0xFF27352F; continue; }    // naucene volno
                if (learnedOnly) { px[y * w + x] = v > 0 ? 0x6600E5FF : 0x00000000; continue; }
                if (c.prior != null && !empty) {
                    int o = gy * N + ux0 + x;
                    if (c.fence[o] != 0) { px[y * w + x] = 0xFF5A2027; continue; }
                    if (c.prior[o] == NavMap.WALL) { px[y * w + x] = 0xFF4A535B; continue; }   // plan domu tlumene
                    if (c.prior[o] == NavMap.FREE) { px[y * w + x] = 0xFF22272B; continue; }
                }
                px[y * w + x] = v > 0 ? 0xFF2E6A78 : v < 0 ? 0xFF222A26 : 0xFF15181B;
            }
        }
        Bitmap b = Bitmap.createBitmap(px, w, h, Bitmap.Config.ARGB_8888);
        // vyhlazeni: mapu 1 px/bunka nadvzorkujeme bilinearne (hladke steny jako u vysavacovych aplikaci, misto kostek)
        int big = Math.max(w, h);
        if (big > 0 && big < 700) {
            int scf = Math.max(1, Math.min(5, 1100 / big));
            if (scf > 1) { Bitmap s = Bitmap.createScaledBitmap(b, w * scf, h * scf, true); b.recycle(); b = s; }
        }
        ByteArrayOutputStream bo = new ByteArrayOutputStream();
        b.compress(Bitmap.CompressFormat.PNG, 100, bo);
        b.recycle();
        if (learnedOnly) { pngL = bo.toByteArray(); pngLSeq = c.mapSeq; return pngL; }
        png = bo.toByteArray();
        pngSeq = c.mapSeq;
        return png;
    }

    public synchronized String save(File dir) throws Exception {
        SlamCore c = core;
        if (c.bx1 < c.bx0) throw new Exception("mapa je prázdná");
        dir.mkdirs();
        String base = "slam_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        return writeExport(dir, base);
    }

    /** Export mapy: PNG (s pripravenou mapou), PGM + YAML pro ROS map_server (naucena mapa). */
    private String writeExport(File dir, String base) throws Exception {
        SlamCore c = core;
        dir.mkdirs();
        FileOutputStream f = new FileOutputStream(new File(dir, base + ".png"));
        try { f.write(png()); } finally { f.close(); }
        if (c.bx1 < c.bx0) return base;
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
