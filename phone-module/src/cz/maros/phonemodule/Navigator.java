package cz.maros.phonemodule;

import android.os.SystemClock;

import org.json.JSONArray;
import org.json.JSONObject;

/**
 * Autonomni jizda v modulu (10 Hz): poloha ze SLAM, prekazky z LiDARu (+ ToF podvozku a hlavy) v souradnicich robota,
 * rozhodovani v NavCore (globalni trasa + DWA + hlidac + zotaveni), povely do podvozku pres phone_drive (UDP 4211).
 * Rucni rizeni (joystick, STOP) autonomii okamzite ukonci; kokpit ma prednost (firmware); bez povelu 0,5 s podvozek zastavi sam.
 */
public class Navigator extends Thread {

    private final ModuleService svc;
    private final NavCore core = new NavCore();
    private volatile boolean alive = true;
    private boolean driving;
    private final int[] mm = new int[LidarLink.BINS];
    private final float[] of = new float[LidarLink.BINS + 4 + FENCE_PTS], orr = new float[LidarLink.BINS + 4 + FENCE_PTS];
    private static final int FENCE_PTS = 500;               // zakazane zony kolem robota jako virtualni prekazky pro DWA

    // ---- trasy po pripravene mape: jednou / hlidka dokola, navrat domu
    private final java.util.List<double[]> route = new java.util.ArrayList<double[]>();
    private int routeIdx = -1, laps;
    private boolean routeLoop;
    private String routeName = "", task = "";
    private final NavCore.MapSource map;

    public Navigator(ModuleService s) {
        super("maros-nav");
        svc = s;
        setDaemon(true);
        map = new NavCore.MapSource() {
            public double[] boundsM() { return svc.slam.boundsM(); }
            public byte[] sample(double x0, double y0, double cs, int w, int h) { return svc.slam.sample(x0, y0, cs, w, h); }
        };
    }

    public void quit() { alive = false; interrupt(); }

    // ------------------------------------------------------------ záznamník trasy: zaznamenat, přesně opakovat, navázat, porovnat průjezdy
    public final TeachRepeat teach = new TeachRepeat(new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/missions"));
    private String repeatName = null, runMsg = ""; private boolean repeatScan; private long repeatStart;
    public synchronized String recStart(String name) {
        recGps = !slamUsable();
        if (recGps && Double.isNaN(gps()[0])) return "bez SLAM se trasa zaznamenává podle polohy – zatím není poloha (RTK / GPS)";
        recLat0 = Double.NaN; teach.start(name, recGps ? "gps" : "", System.currentTimeMillis()); return null; }
    private boolean recGps; private double recLat0 = Double.NaN, recLon0;
    /** SLAM je k dispozici pro jízdu: běží, má polohu v mapě a lidar posílá skeny. */
    boolean slamUsable() {
        try { if (!svc.slam.isRunning() || !svc.slam.localized()) return false; JSONObject li = svc.lidar.info(); return li != null && li.optLong("ageMs", 9999) < 1500; } catch (Throwable e) { return false; }
    }
    /** Poloha pro záznamník: SLAM, nebo bez SLAM místní metry z GPS / fúze (x východ, y sever) a kurz IMU podvozku. */
    private double[] recPose() {
        if (!recGps) return svc.slam.pose();
        double[] g = gps(); if (Double.isNaN(g[0])) return null;
        if (Double.isNaN(recLat0)) { recLat0 = g[0]; recLon0 = g[1]; }
        double h = svc.udp.chassisHeading();
        return new double[] { (g[1] - recLon0) * 111320.0 * Math.cos(Math.toRadians(recLat0)), (g[0] - recLat0) * 111320.0, Double.isNaN(h) ? 0 : h };
    }
    public synchronized String recStop() {
        try { TeachRepeat.Route r = teach.stop(); if (r == null) return "nic nezaznamenáno";
            try { svc.slam.save(new java.io.File(teach.dir(r.name), "map")); } catch (Exception ignored) { }   // kontext: SLAM mapa, ve které trasa vznikla
            runMsg = String.format(java.util.Locale.US, "trasa „%s“ uložena: %.1f m, %d bodů, %d měření", r.name, r.length(), r.pts.size(), r.marks()); return null; }
        catch (Exception e) { return "uložení trasy: " + e.getMessage(); }
    }
    public synchronized String recMark(String kind) {
        double[] pz = recPose(); double[] g = gps(); if (pz == null) return "není poloha";
        return teach.mark(kind, pz[0], pz[1], pz[2], g[0], g[1], System.currentTimeMillis()) ? null : "záznam neběží";
    }
    /** Opakovat uloženou trasu: od začátku, nebo navázat od nejbližšího bodu (from = "near"); scan = nové 3D mračno pro porovnání. */
    public synchronized String repeat(String name, boolean near, boolean scan) { return repeat(name, near, scan, "auto"); }
    /** by = "auto" (SLAM, když je, jinak poloha), "slam", "gps" (jen RTK / fúze + IMU podvozku, bez lidaru a SLAM). */
    public synchronized String repeat(String name, boolean near, boolean scan, String by) {
        TeachRepeat.Route r;
        try { r = teach.load(name); } catch (Exception e) { return "trasa: " + e.getMessage(); }
        if (r == null || r.pts.size() < 2) return "trasa „" + name + "“ neexistuje";
        boolean geo = TeachRepeat.hasGeo(r), gpsOnly = "gps".equals(r.map);
        boolean useGps = "gps".equals(by) || gpsOnly || (!"slam".equals(by) && !slamUsable());
        if (useGps) {
            if (!geo) return "trasa nemá zeměpisné body – jede jen se SLAM (zapni lidar a SLAM)";
            GpsRoute g = new GpsRoute(TeachRepeat.geoList(r), TeachRepeat.markList(r));
            g.vmax = core.maxFwd; g.look = Math.max(0.8, core.look * 3);
            if (fusion.hdgOffN >= 2) g.preset(fusion.hdgOff);                // kurz IMU už zaměřený fúzí z RTK: bez rovné jízdy na začátku
            int from = 0;
            if (near) { double[] p = gps(); from = Double.isNaN(p[0]) ? -1 : g.nearest(p[0], p[1], 8); if (from < 0) return "robot není u trasy (do 8 m) nebo není poloha – dojeď k ní nebo opakuj od začátku"; g.startAt(from); }
            endMission(null); stop((String) null);
            bypass.reset(); gpsRun = g; repeatName = r.name; repeatScan = scan; repeatStart = System.currentTimeMillis(); task = from > 0 ? "navázání trasy (poloha)" : "trasa podle polohy";
            Lidar3D l = svc.lidar3d; if (scan && l != null) l.reset();
            runMsg = (from > 0 ? "navazuji od bodu " + from : "jedu trasu") + " „" + r.name + "“ podle polohy (RTK / fúze), bez SLAM";
            return null;
        }
        if (gpsOnly) return "trasa je jen zeměpisná";
        int from = 0;
        if (near) { double[] pz = svc.slam.pose(); from = TeachRepeat.resumeIndex(r, pz[0], pz[1], pz[2], 8); if (from < 0) return "robot není u trasy (do 8 m, stejný směr) – dojeď k ní nebo opakuj od začátku"; }
        java.util.List<double[]> pts = TeachRepeat.toNav(r, from, 0.05);
        if (pts.size() < 2) return "zbývá méně než 2 body trasy";
        endMission(null); stop((String) null);
        routeI(pts, false, r.name, from > 0 ? "navázání trasy" : "opakování trasy");
        repeatName = r.name; repeatScan = scan; repeatStart = System.currentTimeMillis();
        Lidar3D l = svc.lidar3d; if (scan && l != null) l.reset();
        runMsg = (from > 0 ? "navazuji od bodu " + from + " z " + r.pts.size() : "opakuji trasu") + " „" + r.name + "“";
        return null;
    }
    double[] gps() {
        FlowFusion f = fusion;
        if (f.have && f.src != 0) return new double[] { f.lat(), f.lon(), f.sigma };          // fúze: RTK, při výpadku tok / SLAM
        try { org.json.JSONObject g = svc.sensors.gpsJson(); if (g.optBoolean("fix")) return new double[] { g.optDouble("lat"), g.optDouble("lon"), g.optDouble("acc", Double.NaN) }; } catch (Throwable ignored) { }
        return new double[] { Double.NaN, Double.NaN, Double.NaN };
    }

    // ------------------------------------------------------------ fúze polohy: RTK + optický tok PMW3901 (podvozek) + lidar SLAM
    public final FlowFusion fusion = new FlowFusion();
    private long fuseGpsAt, flowSeq = -1;
    /** Zdroj optického toku PMW3901 v sestavě: "auto" (podvozek, jinak hub), "chassis", nebo jméno uzlu (Sensor Hub). */
    public volatile String flowSrc = "auto";
    private long chassisFlowAt;
    private final java.util.HashMap<String, long[]> hubFlow = new java.util.HashMap<String, long[]>();   // uzel -> {pořadí, čas}
    /** Rychlý paket "nav" ze Sensor Hubu: PMW3901 county (pdx, pdy, pq, pseq). */
    public void fusionNav(String node, JSONObject o, long now) {
        if (!o.has("pdx") || node == null) return;
        long sq = o.optLong("pseq", -1);
        synchronized (hubFlow) { long[] h = hubFlow.get(node); if (h != null && h[0] == sq) return; hubFlow.put(node, new long[] { sq, now }); }
        String src = flowSrc;
        if ("chassis".equals(src) || !"auto".equals(src) && !node.equals(src)) return;
        if ("auto".equals(src) && now - chassisFlowAt < 500) return;                 // automaticky: přednost má podvozek
        double hd = svc.udp.chassisHeading(); if (Double.isNaN(hd)) hd = mapNorth(svc.slam.pose()[2]);
        fusion.onFlow(o.optInt("pdx"), o.optInt("pdy"), o.optInt("pq", 0), hd, now);
    }
    private void fusionTick(long now) {
        try {
            FlowFusion f = fusion;
            if (now - fuseGpsAt >= 200) {                                   // GPS 5 Hz: nejlepší uzel (RTK base / rover) nebo GPS telefonu
                fuseGpsAt = now;
                double[] b = svc.gnodes.bestFix(svc.gnodes.now());
                if (b != null) f.onGps(b[0], b[1], b[3] <= 0.1 ? 4 : b[3] <= 0.6 ? 5 : 1, b[3], now);
                else { org.json.JSONObject g = svc.sensors.gpsJson(); if (g.optBoolean("fix")) f.onGps(g.optDouble("lat"), g.optDouble("lon"), 1, g.optDouble("acc", 5), now); }
            }
            JSONObject ch = svc.udp.chassis();                                   // PMW3901 v telemetrii podvozku: fdx, fdy (county od min. paketu), fq, fseq
            if (ch != null && ch.has("fdx") && ch.optLong("ageMs", 9999) < 300) {
                long sq = ch.optLong("fseq", -1);
                String fsrc = flowSrc;
                if (sq != flowSeq && ("auto".equals(fsrc) || "chassis".equals(fsrc))) { flowSeq = sq; chassisFlowAt = now; double hd = svc.udp.chassisHeading(); if (Double.isNaN(hd)) hd = mapNorth(svc.slam.pose()[2]); f.onFlow(ch.optInt("fdx"), ch.optInt("fdy"), ch.optInt("fq", 0), hd, now); }
            }
            if (ch != null && ch.optLong("ageMs", 9999) < 300) {                 // kolové enkodéry: "odo":[x mm, y mm, th*10 (CCW), dráha, prokluz, rozchod, čas]
                JSONArray od = ch.optJSONArray("odo");
                if (od != null && od.length() >= 7) { long ot = od.optLong(6); if (ot != odoT) { odoT = ot; f.onOdo(od.optDouble(0) / 1000.0, od.optDouble(1) / 1000.0, od.optDouble(2) / 10.0, svc.udp.chassisHeading(), now); } }
            }
            double[] p = svc.slam.pose();
            f.onSlam(p[0], p[1], p[2], geoRot(), p[6] == 0 && svc.slam.localized(), now);
        } catch (Throwable ignored) { }
    }
    /** Otočení SLAM mapy vůči severu [°] z georeference (srovnání SLAM s mapou), jinak 0. */
    private long odoT = -1;
    double geoRot() {
        try { String g = svc.getSharedPreferences("maros", 0).getString("slamGeo", null); if (g != null) return new JSONObject(g).optDouble("rot", 0); } catch (Throwable ignored) { }
        return 0;
    }
    /** Kurz podvozku od severu: IMU zaměřené fúzí / jízdou po trase, jinak SLAM s georeferencí; NaN = neznámý. */
    public double headingNorth() {
        double h = svc.udp.chassisHeading();
        double n = northOfImu(h); if (!Double.isNaN(n)) return n;
        try { if (slamUsable() && svc.getSharedPreferences("maros", 0).getString("slamGeo", null) != null) return mapNorth(svc.slam.pose()[2]); } catch (Throwable ignored) { }
        return Double.NaN;
    }
    /** Kurz v souřadnicích IMU podvozku -> od severu (NaN, dokud není odchylka zaměřená). */
    public double northOfImu(double h) {
        if (Double.isNaN(h)) return h;
        if (fusion.hdgOffN > 0) return fusion.north(h);
        GpsRoute g = gpsRun; if (g != null && !Double.isNaN(g.off)) return ((h + g.off) % 360 + 360) % 360;
        return Double.NaN;
    }
    double mapNorth(double th) { return (th + geoRot() + 720) % 360; }
    public synchronized void fusionSet(java.util.Map<String, String> q) {
        try {
            if (q.containsKey("height")) fusion.height = Math.max(0.02, Math.min(3, Double.parseDouble(q.get("height"))));
            if (q.containsKey("rot")) fusion.rot = Integer.parseInt(q.get("rot"));
            if (q.containsKey("mirror")) fusion.mirror = "1".equals(q.get("mirror"));
            if (q.containsKey("minQ")) fusion.minQ = Integer.parseInt(q.get("minQ"));
            if (q.containsKey("scale")) fusion.scale = Double.parseDouble(q.get("scale"));
            if (q.containsKey("useOdo")) fusion.useOdo = "1".equals(q.get("useOdo")) || "true".equals(q.get("useOdo"));
            if (q.containsKey("odoScale")) fusion.odoScale = Math.max(0.3, Math.min(3, Double.parseDouble(q.get("odoScale"))));
            if (q.containsKey("flowSrc")) flowSrc = q.get("flowSrc").trim().isEmpty() ? "auto" : q.get("flowSrc").trim();
            synchronized (this) { save(); }
        } catch (Exception ignored) { }
    }
    public JSONObject fusionJson() throws org.json.JSONException {
        FlowFusion f = fusion;
        JSONObject o = new JSONObject().put("src", f.srcName()).put("have", f.have).put("sigmaM", Math.round(f.sigma * 1000) / 1000.0).put("travelSinceFixM", Math.round(f.travelSinceFix * 10) / 10.0)
            .put("height", f.height).put("rot", f.rot).put("mirror", f.mirror).put("minQ", f.minQ).put("scale", Math.round(f.scale * 1000) / 1000.0).put("calibrations", f.calN);
        if (!Double.isNaN(f.checkPct)) o.put("checkPct", Math.round(f.checkPct * 10) / 10.0);
        if (f.have) o.put("lat", f.lat()).put("lon", f.lon());
        o.put("flowSrc", flowSrc).put("useOdo", f.useOdo).put("odoScale", Math.round(f.odoScale * 1000) / 1000.0).put("odoCal", f.odoCalN).put("odoLive", odoT >= 0)
            .put("imuNorth", f.hdgOffN > 0 ? (Object) (Math.round(f.hdgOff * 10) / 10.0) : JSONObject.NULL).put("imuNorthN", f.hdgOffN);
        if (!Double.isNaN(f.odoCheckPct)) o.put("odoCheckPct", Math.round(f.odoCheckPct * 10) / 10.0);
        JSONArray srcs = new JSONArray(); long now = SystemClock.uptimeMillis();
        if (chassisFlowAt > 0) srcs.put(new JSONObject().put("id", "chassis").put("name", "Podvozek").put("ageMs", now - chassisFlowAt));
        synchronized (hubFlow) { for (java.util.Map.Entry<String, long[]> en : hubFlow.entrySet()) srcs.put(new JSONObject().put("id", en.getKey()).put("name", en.getKey()).put("ageMs", now - en.getValue()[1])); }
        o.put("flowSources", srcs);
        return o;
    }
    private int recTick;
    /** Z řídicí smyčky: záznam polohy, konec opakování -> uložit průjezd a porovnat s předchozím. */
    private void teachTick() {
        if (teach.recording() && recTick++ % 5 == 0) { double[] pz = recPose(); double[] g = gps(); if (pz != null) teach.feed(pz[0], pz[1], pz[2], g[0], g[1], g[2], System.currentTimeMillis()); }
        if (repeatName != null && gpsRun == null && core.mode == NavCore.IDLE) finishRun("trasa dokončena".equals(core.state), core.msg);
    }
    private void finishRun(boolean done, String why) {
        {   final String name = repeatName; final boolean scan = repeatScan;
            repeatName = null;
            if (!done) { runMsg = "opakování „" + name + "“ přerušeno: " + why + " (navázat lze od nejbližšího bodu)"; return; }
            Lidar3D l = svc.lidar3d;
            if (!scan || l == null) { runMsg = "trasa „" + name + "“ projeta"; return; }
            final float[] xyz = l.snapshot(); final long dur = (System.currentTimeMillis() - repeatStart) / 1000;
            runMsg = "ukládám průjezd „" + name + "“…";
            new Thread(new Runnable() { public void run() {
                try {
                    String stamp = new java.text.SimpleDateFormat("yyyyMMdd-HHmmss", java.util.Locale.US).format(new java.util.Date());
                    runMsg = CloudDiff.saveRun(teach.dir(name), stamp, xyz, xyz.length / 3, "jízda " + dur + " s");
                } catch (Exception e) { runMsg = "uložení průjezdu: " + e.getMessage(); }
            } }, "run-save").start();
        }
    }

    public synchronized void goTo(double x, double y) { endMission(null); goToI(x, y); }
    private void goToI(double x, double y) { routeIdx = -1; task = "na místo"; core.goTo(x, y); }
    public synchronized void explore() { endMission(null); exploreI(); }
    private void exploreI() { routeIdx = -1; task = "průzkum"; core.explore(); }

    /** Trasa po bodech (m SLAM): robot drzi caru trasy (NavCore.follow), objede prekazky a vrati se; loop = hlidka dokola. */
    public synchronized void route(java.util.List<double[]> pts, boolean loop, String name) { endMission(null); routeI(pts, loop, name, loop ? "hlídka" : "trasa"); }
    private void routeI(java.util.List<double[]> pts, boolean loop, String name, String tk) {
        route.clear(); route.addAll(pts);
        if (route.isEmpty()) return;
        routeLoop = loop; routeName = name == null ? "" : name; laps = 0;
        routeIdx = 0; task = tk;
        core.follow(route, loop);
    }

    /** Navrat na start (dok). */
    public synchronized void home() { endMission(null); homeI(); }
    private void homeI() { double[] h = svc.slam.home(); routeIdx = -1; task = "domů"; core.goTo(h[0], h[1]); }

    // ------------------------------------------------------------ pokryti plochy a mise

    /** Nastroj a pasy: sirka [m], prekryti (0..0,5). */
    public double vacW = 0.22, mowW = 0.30, overlap = 0.15, vacSpeed = 0.25, mowSpeed = 0.35;
    private Coverage lastCov;

    /**
     * Pokryti plochy: kind = vacuum | mow; zone = mnohouhelnik (m SLAM) nebo null = cela znama mapa.
     * Vraci null = jede, jinak duvod.
     */
    private String coverI(String kind, double[] zone, double width, double ov, double angle, boolean edges) {
        double[] pose = svc.slam.pose();
        NavPlanner p = core.mapPlanner(map, pose[0], pose[1]);
        Coverage c = new Coverage();
        c.spacing = Math.max(0.05, width * (1 - cl(ov, 0, 0.6)));
        c.zone = zone; c.edges = edges; if (!Double.isNaN(angle)) c.angleDeg = angle;
        java.util.List<double[]> pts = c.plan(p, core.radius, pose[0], pose[1]);
        if (pts == null) return c.reason;
        lastCov = c;
        routeI(pts, false, ("mow".equals(kind) ? "sekání" : "vysávání") + String.format(java.util.Locale.US, " %d pásů", c.lanes), "mow".equals(kind) ? "sekání" : "vysávání");
        return null;
    }

    public synchronized String cover(String kind, double[] zone, double width, double ov, double angle, boolean edges) {
        endMission(null);
        return coverI(kind, zone, width, ov, angle, edges);
    }

    // mise: kroky {"do": explore|cover|route|goto|home|wait|save, ...}
    private final java.util.List<JSONObject> mission = new java.util.ArrayList<JSONObject>();
    private int mIdx = -1; private String mName = "", mMsg = ""; private long waitUntil; private boolean mWaiting;
    private double savedSpeed = Double.NaN;

    /** Prednastavene mise. */
    public static JSONArray preset(String name, double vacW, double mowW, double ov) throws Exception {
        JSONArray a = new JSONArray();
        if ("automap".equals(name)) { a.put(new JSONObject().put("do", "explore")); a.put(new JSONObject().put("do", "save").put("name", "automapa")); a.put(new JSONObject().put("do", "home")); }
        else if ("vacuum".equals(name)) { a.put(new JSONObject().put("do", "cover").put("kind", "vacuum").put("width", vacW).put("overlap", ov)); a.put(new JSONObject().put("do", "home")); }
        else if ("mapvacuum".equals(name)) { a.put(new JSONObject().put("do", "explore")); a.put(new JSONObject().put("do", "save").put("name", "automapa")); a.put(new JSONObject().put("do", "cover").put("kind", "vacuum").put("width", vacW).put("overlap", ov)); a.put(new JSONObject().put("do", "home")); }
        else if ("mow".equals(name)) { a.put(new JSONObject().put("do", "cover").put("kind", "mow").put("width", mowW).put("overlap", Math.max(ov, 0.2))); a.put(new JSONObject().put("do", "home")); }
        else return null;
        return a;
    }

    /** Spusteni mise (kroky v JSON). */
    public synchronized String mission(String name, JSONArray steps) {
        endMission(null);
        stop((String) null);
        if (steps == null || steps.length() == 0) return "prázdná mise";
        for (int i = 0; i < steps.length(); i++) { JSONObject o = steps.optJSONObject(i); if (o != null) mission.add(o); }
        mName = name == null ? "mise" : name; mIdx = -1; mMsg = "";
        return nextStep();
    }

    private void endMission(String why) {
        if (mIdx < 0 && mission.isEmpty()) return;
        if (!Double.isNaN(savedSpeed)) { core.maxFwd = savedSpeed; savedSpeed = Double.NaN; }
        if (why != null) mMsg = why;
        mission.clear(); mIdx = -1; mWaiting = false;
    }

    /** Dalsi krok mise; vraci duvod chyby nebo null. */
    private String nextStep() {
        while (true) {
            if (!Double.isNaN(savedSpeed)) { core.maxFwd = savedSpeed; savedSpeed = Double.NaN; }
            mIdx++;
            if (mIdx >= mission.size()) { String n = mName; endMission("mise „" + n + "“ dokončena"); core.state = "mise dokončena"; return null; }
            JSONObject st = mission.get(mIdx);
            String d = st.optString("do");
            try {
                if (st.has("speed")) { savedSpeed = core.maxFwd; core.maxFwd = cl(st.getDouble("speed") / Math.max(0.1, core.vce()), 0.1, 1); }
                if ("explore".equals(d)) { exploreI(); return null; }
                if ("home".equals(d)) { homeI(); return null; }
                if ("goto".equals(d)) { goToI(st.getDouble("x"), st.getDouble("y")); return null; }
                if ("wait".equals(d)) { mWaiting = true; waitUntil = SystemClock.uptimeMillis() + (long) (st.optDouble("s", 10) * 1000); task = "čekám"; return null; }
                if ("save".equals(d)) { try { svc.slam.saveVersion(st.optString("name", "mise"), null); } catch (Exception e) { mMsg = "uložení mapy: " + e.getMessage(); } continue; }
                if ("route".equals(d)) {
                    java.util.List<double[]> pts = new java.util.ArrayList<double[]>();
                    JSONArray a = st.getJSONArray("pts");
                    for (int i = 0; i < a.length(); i++) pts.add(new double[] { a.getJSONArray(i).getDouble(0), a.getJSONArray(i).getDouble(1) });
                    routeI(pts, st.optBoolean("loop"), st.optString("name", ""), st.optBoolean("loop") ? "hlídka" : "trasa"); return null;
                }
                if ("cover".equals(d)) {
                    String kind = st.optString("kind", "vacuum");
                    double[] zone = null;
                    JSONArray z = st.optJSONArray("zone");
                    if (z != null && z.length() >= 3) { zone = new double[z.length() * 2]; for (int i = 0; i < z.length(); i++) { zone[i * 2] = z.getJSONArray(i).getDouble(0); zone[i * 2 + 1] = z.getJSONArray(i).getDouble(1); } }
                    if (st.has("around")) {                       // obdelnik kolem robota (sirka x vyska m)
                        double[] pz = svc.slam.pose(); double hw = st.getJSONArray("around").getDouble(0) / 2, hh = st.getJSONArray("around").getDouble(1) / 2;
                        zone = new double[] { pz[0] - hw, pz[1] - hh, pz[0] + hw, pz[1] - hh, pz[0] + hw, pz[1] + hh, pz[0] - hw, pz[1] + hh };
                    }
                    if (!st.has("speed")) { savedSpeed = core.maxFwd; core.maxFwd = cl(("mow".equals(kind) ? mowSpeed : vacSpeed) / Math.max(0.1, core.vce()), 0.1, 1); }
                    String r = coverI(kind, zone, st.optDouble("width", "mow".equals(kind) ? mowW : vacW), st.optDouble("overlap", overlap), st.optDouble("angle", Double.NaN), st.optBoolean("edges"));
                    if (r != null) { if (st.optBoolean("skip")) { mMsg = r; continue; } endMission("mise zastavena: " + r); return r; }
                    return null;
                }
                mMsg = "neznámý krok: " + d;
            } catch (Exception e) { endMission("mise: chybný krok " + (mIdx + 1) + " (" + e.getMessage() + ")"); return mMsg; }
        }
    }

    /** Volano z rizeni, kdyz je jadro v klidu: hotovo -> dalsi krok mise, chyba -> konec mise. */
    private void missionTick() {
        if (mIdx < 0 || mIdx >= mission.size()) return;
        if (mWaiting) { if (SystemClock.uptimeMillis() >= waitUntil) { mWaiting = false; nextStep(); } return; }
        if (core.mode != NavCore.IDLE) return;
        String st = core.state;
        boolean ok = "v cíli".equals(st) || "trasa dokončena".equals(st) || "mapování skončilo".equals(st) || st.startsWith("dojel");
        if (ok) nextStep();
        else if (mission.get(mIdx).optBoolean("skip")) { mMsg = core.msg; nextStep(); }
        else endMission("mise zastavena v kroku " + (mIdx + 1) + ": " + core.msg);
    }

    public synchronized void stop(String why) {
        if (why != null) endMission(null);
        routeIdx = -1;
        if (gpsRun != null) { gpsRun = null; svc.udp.drive(0, 0); driving = false; if (repeatName != null) finishRun(false, why == null ? "zastaveno" : why); }
        boolean was = core.mode != NavCore.IDLE;
        core.stop(why);
        core.success = false;
        if (segUsed) { svc.udp.moveAbort(); segUsed = false; seg.reset(); }
        if (pathUsed) { svc.udp.pathAbort(); pathUsed = false; npath.reset(); }
        if (was || driving) { svc.udp.drive(0, 0); driving = false; }
    }
    /** Rucni rizeni ma vzdy prednost. */
    public void manual() { if (core.mode != NavCore.IDLE || mIdx >= 0) stop("ukončeno ručním řízením"); }
    public boolean active() { return core.mode != NavCore.IDLE; }

    /** Rizeni smeru podvozkem (jeho IMU / kompas): kdyz podvozek hlasi kurz z IMU, navigace posila kurz + vykon misto zataceni. */
    public volatile boolean chassisMode = true;
    private volatile boolean chassisUsed;
    /** Jizda po usecich (pohyb na pozici v podvozku): vychozi, kdyz ho podvozek umi (stav "mv"). */
    public volatile boolean segMode = true;
    final NavSeg seg = new NavSeg();
    final NavPath npath = new NavPath();
    public volatile boolean syncMode = true; private volatile boolean predUsed;
    private volatile boolean pathUsed;
    private final NavPath.Field field = new NavPath.Field() {
        public double clearance(double x, double y) { return core.clearanceAt(x, y); }
        public boolean unknown(double x, double y) { return core.unknownAt(x, y); }
    };
    private final NavPath.Out pathOut = new NavPath.Out() {
        public int path(double h0, double[] b, int n) { return svc.udp.path(h0, b, n); }
        public void abort() { svc.udp.pathAbort(); }
        public int back(double mm) { svc.udp.pathAbort(); return svc.udp.move(0, mm, 150, false); }
    };
    private volatile boolean segUsed, lastPoseOk = true;
    private final NavSeg.Out segOut = new NavSeg.Out() {
        public int move(double a, double d, double v) { return svc.udp.move(a, d, v, false); }
        public void abort() { svc.udp.moveAbort(); }
    };

    // ---- profil podvozku: RC auto ma vlastni model (nejmensi polomer otaceni, otocka popojizdenim v podvozku)
    private long carChk; private boolean carMode;
    private void carModel(long now) {
        if (now - carChk < 1000) return;
        carChk = now;
        JSONObject ch = svc.udp.chassis(); if (ch == null) return;
        JSONArray pr = ch.optJSONArray("prof"), ca = ch.optJSONArray("car");
        int kind = pr != null ? pr.optInt(1) : 0;
        boolean car = (kind == 2 || kind == 4) && ca != null && ca.length() >= 11;   // auto / lod s kormidlem: oblouky do nejmensiho polomeru
        diag.car = kind >= 2;                                                     // auto a lode: otaceni se nehodnoti z enkoderu kol
        if (car) {
            double minR = ca.optInt(10, 500) / 1000.0;
            npath.car = true; npath.rMin = Math.max(0.12, minR * 1.03); npath.rMax = Math.max(0.9, minR * 2.0);
            npath.startRMax = Math.max(0.6, minR * 1.8); npath.spinDeg = 10;   // auto: kazda vetsi odchylka kurzu = rozjezdovy oblouk
        } else if (carMode) {
            npath.car = false; npath.rMin = 0.12; npath.rMax = 0.9; npath.startRMax = 0.6; npath.spinDeg = 35;
        }
        if (car != carMode) { carMode = car; applySize(); }       // auto / diferenciální: jiný poloměr ze stejného rozměru
        carMode = car;
    }

    private static int mm(double m) { return m > 8 ? -1 : (int) Math.round(m * 1000); }
    private static double cl(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

    public synchronized void set(java.util.Map<String, String> q) {
        try {
            if (q.containsKey("radius")) core.radius = cl(Double.parseDouble(q.get("radius")), 0.1, 1.0);
            if (q.containsKey("width")) core.radius = cl(Double.parseDouble(q.get("width")) / 2, 0.1, 1.0);   // sirka podvozku [m] = sirka pasu stopy
            if (q.containsKey("len")) len = cl(Double.parseDouble(q.get("len")), 0, 3);       // rozměr podvozku [m] -> poloměr navigace (ChassisSize)
            if (q.containsKey("wid")) wid = cl(Double.parseDouble(q.get("wid")), 0, 2);
            if (q.containsKey("len") || q.containsKey("wid")) applySize();
            if (q.containsKey("ovd")) core.ovd = cl(Double.parseDouble(q.get("ovd")), 0.1, 3.0);    // rychlost autonomie 10-300 % (overdrive)
            if (q.containsKey("margin")) core.margin = cl(Double.parseDouble(q.get("margin")), 0, 1.0);
            if (q.containsKey("speed")) core.maxFwd = cl(Double.parseDouble(q.get("speed")), 0.1, 1.0);
            if (q.containsKey("turn")) core.maxTurn = cl(Double.parseDouble(q.get("turn")), 0.1, 1.0);
            if (q.containsKey("look")) core.look = cl(Double.parseDouble(q.get("look")), 0.15, 1.5);
            if (q.containsKey("stopDist")) core.stopDist = cl(Double.parseDouble(q.get("stopDist")), 0.15, 2.0);
            if (q.containsKey("tofGuard")) tof.enabled = "1".equals(q.get("tofGuard")) || "true".equals(q.get("tofGuard"));
            if (q.containsKey("tofMargin")) tof.margin = cl(Double.parseDouble(q.get("tofMargin")), 0.05, 3);
            if (q.containsKey("tofDecel")) tof.decel = cl(Double.parseDouble(q.get("tofDecel")), 0.3, 10);
            if (q.containsKey("tofReact")) tof.react = cl(Double.parseDouble(q.get("tofReact")), 0, 2);
            if (q.containsKey("bypass")) bypass.enabled = "1".equals(q.get("bypass")) || "true".equals(q.get("bypass"));
            if (q.containsKey("bypassMax")) bypass.maxDev = cl(Double.parseDouble(q.get("bypassMax")), 0.5, 10);
            if (q.containsKey("bypassWait")) bypass.waitMs = (long) (cl(Double.parseDouble(q.get("bypassWait")), 0, 30) * 1000);
            if (q.containsKey("goalTol")) core.goalTol = cl(Double.parseDouble(q.get("goalTol")), 0.05, 1.0);
            if (q.containsKey("unknownCost")) core.unknownCost = cl(Double.parseDouble(q.get("unknownCost")), 1, 20);
            if (q.containsKey("unknown")) core.allowUnknown = "1".equals(q.get("unknown")) || "true".equals(q.get("unknown"));
            if (q.containsKey("vCal")) core.vCal = cl(Double.parseDouble(q.get("vCal")), 0.1, 2);
            if (q.containsKey("wCal")) core.wCal = cl(Double.parseDouble(q.get("wCal")), 20, 360);
            if (q.containsKey("calib")) core.calibrate = "1".equals(q.get("calib")) || "true".equals(q.get("calib"));
            if (q.containsKey("pid")) core.usePid = "1".equals(q.get("pid")) || "true".equals(q.get("pid"));
            if (q.containsKey("hKp")) core.hKp = cl(Double.parseDouble(q.get("hKp")), 0.3, 10);
            if (q.containsKey("hAcc")) core.hAcc = cl(Double.parseDouble(q.get("hAcc")), 20, 1000);
            if (q.containsKey("rKp")) core.rKp = cl(Double.parseDouble(q.get("rKp")), 0, 3);
            if (q.containsKey("rKi")) core.rKi = cl(Double.parseDouble(q.get("rKi")), 0, 10);
            if (q.containsKey("rKd")) core.rKd = cl(Double.parseDouble(q.get("rKd")), 0, 0.3);
            if (q.containsKey("minTurn")) core.minTurn = cl(Double.parseDouble(q.get("minTurn")), 0, 0.4);
            if (q.containsKey("lag")) { core.lag = cl(Double.parseDouble(q.get("lag")), 0.05, 0.8); }
            if (q.containsKey("autoLag")) core.autoLag = "1".equals(q.get("autoLag")) || "true".equals(q.get("autoLag"));
            if (q.containsKey("hTol")) core.hTol = cl(Double.parseDouble(q.get("hTol")), 0.5, 15);
            if (q.containsKey("seg")) segMode = "1".equals(q.get("seg")) || "true".equals(q.get("seg"));
            if (q.containsKey("chassisHdg")) chassisMode = "1".equals(q.get("chassisHdg")) || "true".equals(q.get("chassisHdg"));
            if (q.containsKey("sup")) core.supervised = "1".equals(q.get("sup")) || "true".equals(q.get("sup"));
            if (q.containsKey("sideTol")) core.sideTol = cl(Double.parseDouble(q.get("sideTol")), 0, 0.05);
            if (q.containsKey("narrowTol")) core.narrowTol = cl(Double.parseDouble(q.get("narrowTol")), 0.02, 0.3);
            if (q.containsKey("narrowSpeed")) core.narrowSpeed = cl(Double.parseDouble(q.get("narrowSpeed")), 0.03, 0.2);
            if (q.containsKey("vacW")) vacW = cl(Double.parseDouble(q.get("vacW")), 0.05, 1.5);
            if (q.containsKey("mowW")) mowW = cl(Double.parseDouble(q.get("mowW")), 0.05, 2.0);
            if (q.containsKey("overlap")) overlap = cl(Double.parseDouble(q.get("overlap")), 0, 0.6);
            if (q.containsKey("vacSpeed")) vacSpeed = cl(Double.parseDouble(q.get("vacSpeed")), 0.05, 1.0);
            if (q.containsKey("mowSpeed")) mowSpeed = cl(Double.parseDouble(q.get("mowSpeed")), 0.05, 1.5);
            if (q.containsKey("pidDefaults")) { NavCore d = new NavCore(); core.usePid = d.usePid; core.hKp = d.hKp; core.hAcc = d.hAcc; core.rKp = d.rKp; core.rKi = d.rKi; core.rKd = d.rKd; core.minTurn = d.minTurn; core.hTol = d.hTol; core.lag = d.lag; core.autoLag = d.autoLag; }
            save();
        } catch (NumberFormatException ignored) { }
    }

    public double len = 0, wid = 0;                 // rozměr podvozku [m] (0 = poloměr zadaný ručně)
    private void applySize() { double r = ChassisSize.radius(len, wid, carMode); if (!Double.isNaN(r)) core.radius = r; }

    private android.content.SharedPreferences prefs() { return svc.getSharedPreferences("maros_nav2", android.content.Context.MODE_PRIVATE); }

    private void save() {
        prefs().edit().putFloat("len", (float) len).putFloat("wid", (float) wid).putFloat("ovd", (float) core.ovd).putFloat("radius", (float) core.radius).putFloat("margin", (float) core.margin).putFloat("speed", (float) core.maxFwd)
                .putFloat("turn", (float) core.maxTurn).putFloat("look", (float) core.look).putFloat("stopDist", (float) core.stopDist).putBoolean("tofGuard", tof.enabled).putFloat("tofMargin", (float) tof.margin).putFloat("tofDecel", (float) tof.decel).putFloat("tofReact", (float) tof.react).putBoolean("bypass", bypass.enabled).putFloat("bypassMax", (float) bypass.maxDev).putLong("bypassWait", bypass.waitMs)
                .putFloat("goalTol", (float) core.goalTol).putFloat("unknownCost", (float) core.unknownCost).putBoolean("unknown", core.allowUnknown)
                .putFloat("vCal", (float) core.vCal).putFloat("wCal", (float) core.wCal).putBoolean("calib", core.calibrate)
                .putBoolean("pid", core.usePid).putFloat("hKp", (float) core.hKp).putFloat("hAcc", (float) core.hAcc).putFloat("rKp", (float) core.rKp)
                .putFloat("rKi", (float) core.rKi).putFloat("rKd", (float) core.rKd).putFloat("minTurn", (float) core.minTurn).putFloat("hTol", (float) core.hTol)
                .putFloat("lag", (float) core.lag).putBoolean("autoLag", core.autoLag)
                .putBoolean("sup", core.supervised).putFloat("sideTol", (float) core.sideTol).putFloat("narrowTol", (float) core.narrowTol).putFloat("narrowSpeed", (float) core.narrowSpeed)
                .putFloat("vacW", (float) vacW).putFloat("mowW", (float) mowW).putFloat("overlap", (float) overlap).putFloat("vacSpeed", (float) vacSpeed).putFloat("mowSpeed", (float) mowSpeed)
                .putBoolean("r350", true).putBoolean("w300", true).putBoolean("chassisHdg", chassisMode).putBoolean("seg", segMode)
                .putFloat("flH", (float) fusion.height).putInt("flRot", fusion.rot).putBoolean("flMir", fusion.mirror).putInt("flQ", fusion.minQ).putFloat("flScale", (float) fusion.scale).putString("flSrc", flowSrc)
                .putBoolean("flOdo", fusion.useOdo).putFloat("flOdoK", (float) fusion.odoScale).commit();
    }

    private void load() {
        android.content.SharedPreferences p = prefs();
        fusion.height = p.getFloat("flH", 0.08f); fusion.rot = p.getInt("flRot", 0); fusion.mirror = p.getBoolean("flMir", false); fusion.minQ = p.getInt("flQ", 30); fusion.scale = p.getFloat("flScale", 1f); flowSrc = p.getString("flSrc", "auto");
        fusion.useOdo = p.getBoolean("flOdo", true); fusion.odoScale = p.getFloat("flOdoK", 1f);
        if (!p.contains("radius")) return;
        core.radius = p.getFloat("radius", 0.15f); core.margin = p.getFloat("margin", 0.12f);
        if (!p.getBoolean("r350", false) && Math.abs(core.radius - 0.25) < 1e-3) { core.radius = 0.18; core.margin = 0.12; }
        if (!p.getBoolean("w300", false) && Math.abs(core.radius - 0.18) < 1e-3) core.radius = 0.15;   // podvozek sirky 300 mm: pas stopy 300 mm
        core.supervised = p.getBoolean("sup", true);
        core.sideTol = p.getFloat("sideTol", (float) core.sideTol); core.narrowTol = p.getFloat("narrowTol", (float) core.narrowTol); core.narrowSpeed = p.getFloat("narrowSpeed", (float) core.narrowSpeed);
        chassisMode = p.getBoolean("chassisHdg", true);
        segMode = p.getBoolean("seg", true);
        vacW = p.getFloat("vacW", (float) vacW); mowW = p.getFloat("mowW", (float) mowW); overlap = p.getFloat("overlap", (float) overlap); vacSpeed = p.getFloat("vacSpeed", (float) vacSpeed); mowSpeed = p.getFloat("mowSpeed", (float) mowSpeed); core.maxFwd = p.getFloat("speed", 0.35f);
        core.maxTurn = p.getFloat("turn", 0.45f); core.look = p.getFloat("look", 0.4f); core.stopDist = p.getFloat("stopDist", 0.35f);
        tof.enabled = p.getBoolean("tofGuard", true); tof.margin = p.getFloat("tofMargin", 0.3f); tof.decel = p.getFloat("tofDecel", 2f); tof.react = p.getFloat("tofReact", 0.3f);
        bypass.enabled = p.getBoolean("bypass", true); bypass.maxDev = p.getFloat("bypassMax", 3f); bypass.waitMs = p.getLong("bypassWait", 2000);
        core.goalTol = p.getFloat("goalTol", 0.2f); core.unknownCost = p.getFloat("unknownCost", 3); core.allowUnknown = p.getBoolean("unknown", true);
        len = p.getFloat("len", 0); wid = p.getFloat("wid", 0); core.ovd = p.getFloat("ovd", 1.0f);
        core.vCal = p.getFloat("vCal", 0.5f); core.wCal = p.getFloat("wCal", 120); core.calibrate = p.getBoolean("calib", true);
        if (p.contains("hKp")) {
            core.usePid = p.getBoolean("pid", true); core.hKp = p.getFloat("hKp", (float) core.hKp); core.hAcc = p.getFloat("hAcc", (float) core.hAcc);
            core.rKp = p.getFloat("rKp", (float) core.rKp); core.rKi = p.getFloat("rKi", (float) core.rKi); core.rKd = p.getFloat("rKd", (float) core.rKd);
            core.minTurn = p.getFloat("minTurn", (float) core.minTurn); core.hTol = p.getFloat("hTol", (float) core.hTol);
            core.lag = p.getFloat("lag", (float) core.lag); core.autoLag = p.getBoolean("autoLag", true);
        }
    }

    // ------------------------------------------------------------ smycka 10 Hz

    public void run() {
        try { load(); } catch (Throwable ignored) { }
        long lastSave = 0;
        int tick = 0;
        while (alive) {
            try {
                ctl(tick++ % 3 == 0);                  // rizeni 25 Hz, planovani a DWA kazdy 3. krok (~8 Hz)
                synchronized (this) { teachTick(); speedTick(SystemClock.uptimeMillis()); if (tick % 2 == 0) gpsTick(SystemClock.uptimeMillis()); if (tick % 2 == 1) logTick(SystemClock.uptimeMillis()); }
                if (tick % 2 == 0) fusionTick(SystemClock.uptimeMillis());
                if (tick % 6 == 0) diagTick();          // diagnostika mereni ~4 Hz (i bez navigace - rucni jizda)
                if (core.mode != NavCore.IDLE && SystemClock.uptimeMillis() - lastSave > 30000) { lastSave = SystemClock.uptimeMillis(); synchronized (this) { save(); } }  // kalibrace
                Thread.sleep(40);
            } catch (InterruptedException e) {
                return;
            } catch (Throwable t) {
                stop("chyba: " + t.getMessage());
                try { Thread.sleep(500); } catch (InterruptedException e) { return; }
            }
        }
    }

    /** Body prekazek v souradnicich robota (vpred, vpravo): LiDAR + ToF podvozku a hlavy. -1 = LiDAR nebezi. */
    private int obstacles() {
        JSONObject li;
        try { li = svc.lidar.info(); } catch (Exception e) { li = null; }
        if (li == null || li.optLong("ageMs", 9999) > 1500) return -1;
        svc.lidar.copy(mm);
        int n = 0;
        for (int i = 0; i < LidarLink.BINS; i++) {
            int v = mm[i];
            if (v < 60 || v > 12000) continue;
            double a = Math.toRadians(i);
            of[n] = (float) (v / 1000.0 * Math.cos(a));
            orr[n] = (float) (v / 1000.0 * Math.sin(a));
            n++;
        }
        try {   // ToF podvozku (smer tofAz od predku, po smeru hodin)
            JSONObject ch = svc.udp.chassis();
            if (ch != null && ch.optLong("ageMs", 9999) < 800 && ch.optInt("tofMm", -1) > 30) {
                double r = ch.optInt("tofMm") / 1000.0, a = Math.toRadians(ch.optDouble("tofAz", 0));
                of[n] = (float) (r * Math.cos(a)); orr[n] = (float) (r * Math.sin(a)); n++;
            }
            JSONObject hd = svc.head.status();
            if (hd != null && hd.optLong("ageMs", -1) >= 0 && hd.optLong("ageMs") < 800 && hd.has("tofMm") && hd.optInt("tofMm") > 30) {
                double r = hd.optInt("tofMm") / 1000.0, a = Math.toRadians(hd.optDouble("pan", 0));
                of[n] = (float) (r * Math.cos(a)); orr[n] = (float) (r * Math.sin(a)); n++;
            }
        } catch (Throwable ignored) { }
        return n;
    }

    // ------------------------------------------------------------ trasa jen podle polohy (RTK / fúze + IMU), bez SLAM: RC auto bez lidaru, jeden D800
    private GpsRoute gpsRun;
    private void gpsTick(long now) {
        GpsRoute g = gpsRun; if (g == null) return;
        double[] p = gps(); double chH = svc.udp.chassisHeading();
        int o = g.step(p[0], p[1], Double.isNaN(p[2]) ? 9 : p[2], chH, now);
        core.state = g.msg;
        if (g.state == GpsRoute.DONE || g.state == GpsRoute.FAIL) {
            svc.udp.drive(0, 0); driving = false; gpsRun = null; boolean ok = g.state == GpsRoute.DONE; core.state = g.msg;
            if (repeatName != null) finishRun(ok, g.msg);
            return;
        }
        double fr = frontClear();
        boolean blocked = o != 0 && fr < core.radius + Math.max(0.35, core.stopDist);
        final GpsRoute gg = g; final double hN = headingNorth();
        Bypass.Probe pr = new Bypass.Probe() {
            public Boolean free(double sh) {
                if (lastObsN < 0 || Double.isNaN(hN)) return null;                    // jen ToF / neznámý kurz: volno pozná až po natočení
                double b = gg.aimBearing(sh); if (Double.isNaN(b)) return null;
                return corridorFree(((b - hN) % 360 + 540) % 360 - 180, 1.0);
            }
            public boolean fenceOk(double sh) {
                if (!svc.fence.active()) return true;
                double[] q = gg.shiftedLatLon(sh); return svc.fence.clearance(q[0], q[1]) >= svc.fence.margin + 0.3;
            }
        };
        int bs0 = bypass.state;
        double stopAt = core.radius + Math.max(0.35, core.stopDist);
        if (lastObsN >= 0 && tof.enabled) {                                          // s lidarem: zastavení ToF brzdou je pro objíždění taky překážka
            double td = tofFront();
            if (!Double.isNaN(td)) { double ts = tof.stopDist(Math.max(tof.minSpeed, Double.isNaN(groundSpeed()) ? 0 : groundSpeed())) + 0.15; fr = Math.min(fr, td + core.radius); stopAt = Math.max(stopAt, ts + core.radius); }
            blocked = o != 0 && fr < stopAt;
        }
        g.shift = o == 0 ? g.shift : bypass.step(fr, stopAt, g.along, g.xtrack, g.travel, now, pr, 1);
        if (o != 0) {
            int sd = bypass.side == 0 ? 1 : bypass.side;
            if (bypass.reverse) { svc.udp.drive(0, -0.25f); driving = true; core.state = bypass.msg; return; }
            if (bypass.state == Bypass.WAIT || bypass.state == Bypass.FAIL || (blocked && !bypass.turn)) { svc.udp.drive(0, 0); driving = false; core.state = String.format(java.util.Locale.US, "%s (%.2f m)", bypass.msg, fr); return; }
            if (bypass.turn) {                                                       // natočit se k volnu: robot na místě, auto couvá s protočeným volantem
                if (carMode) svc.udp.drive(-sd * 0.8f, -0.25f); else svc.udp.drive(sd * 0.5f, 0);
                driving = true; core.state = bypass.msg; return;
            }
            if (bypass.straight) {                                                   // kus rovně stranou v aktuálním kurzu
                double ch = svc.udp.chassisHeading();
                if (carMode || Double.isNaN(ch)) svc.udp.drive(0, 0.3f); else svc.udp.heading((float) ch, 0.3f, true);
                driving = true; core.state = bypass.msg; return;
            }
        }
        if (tof.scale == 0 && tof.state.length() > 0) core.state = tof.state + " – čekám";
        else if (bypass.state != Bypass.IDLE && bypass.msg.length() > 0) core.state = bypass.msg + " · " + g.msg;
        else if (bs0 != Bypass.IDLE && bypass.state == Bypass.IDLE) core.state = g.msg;
        double vce = Math.max(0.1, core.vce());
        if (o == 1) { svc.udp.heading((float) g.hdg, (float) cl(g.power * g.vmax / vce, -1, 1), true, (float) core.ovd); driving = true; }
        else if (o == 2) { svc.udp.drive((float) g.turn, (float) cl(g.fwd * g.vmax / vce, -1, 1)); driving = true; }
        else { svc.udp.drive(0, 0); driving = false; }
    }
    private final Bypass bypass = new Bypass(); private int lastObsN = -1;
    /** ToF záchranná brzda vpředu (volitelná): kolizní kurz podle rychlosti, u každé jízdy. */
    public final TofGuard tof = new TofGuard();
    private double gsE = Double.NaN, gsN, gsV = Double.NaN; private long gsT;
    /** Černá skříňka jízd (MAROS/drivelog). */
    public final DriveLog log = new DriveLog(new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/drivelog"));
    private void logTick(long now) {
        UdpLink u = svc.udp;
        boolean act = gpsRun != null || core.mode != NavCore.IDLE || (now - u.lastCmdAt < 1500 && (Math.abs(u.lastRaw) > 0.02 || Math.abs(u.lastB) > 0.02)) || teach.recording();
        if (!act && log.current().length() == 0) return;
        try {
            JSONObject r = new JSONObject();
            double[] g = gps(); FlowFusion f = fusion;
            if (!Double.isNaN(g[0])) r.put("lat", Math.round(g[0] * 1e8) / 1e8).put("lon", Math.round(g[1] * 1e8) / 1e8).put("sig", r2(Double.isNaN(g[2]) ? 99 : g[2]));
            r.put("src", f.have ? f.src : 0);
            double hn = headingNorth(), im = u.chassisHeading(), v = groundSpeed();
            if (!Double.isNaN(hn)) r.put("hdg", Math.round(hn)); if (!Double.isNaN(im)) r.put("imu", Math.round(im)); if (!Double.isNaN(v)) r.put("v", r2(v));
            if (now - u.lastCmdAt < 1500) r.put("cmd", u.lastCmd).put("ca", r2(u.lastA)).put("raw", r2(u.lastRaw)).put("out", r2(u.lastB));
            if (svc.fence.active()) { r.put("fence", svc.fence.state); if (!Double.isNaN(svc.fence.clear)) r.put("fc", r2(svc.fence.clear)); }
            if (tof.enabled) { if (!Double.isNaN(tof.distM)) r.put("td", r2(tof.distM)); if (!Double.isNaN(tof.stopM)) r.put("ts", r2(tof.stopM)); if (tof.state.length() > 0) r.put("tof", tof.state); }
            if (bypass.state != Bypass.IDLE) r.put("bp", bypass.state).put("bm", bypass.msg).put("sh", r2(bypass.shift));
            GpsRoute gr = gpsRun; if (gr != null) r.put("rt", repeatName == null ? "" : repeatName).put("al", r2(gr.along)).put("xt", r2(gr.xtrack)).put("rm", gr.msg);
            if (core.mode != NavCore.IDLE || core.state.length() > 0) r.put("nav", core.state);
            log.tick(act, System.currentTimeMillis(), now, r);
        } catch (Throwable ignored) { }
    }
    /** Stav pojistek a polohy pro HUD operátora (posílá se v proudu událostí 2× za sekundu). */
    public synchronized JSONObject guardJson() {
        JSONObject o = new JSONObject();
        try {
            FlowFusion f = fusion; double[] g = gps();
            o.put("pos", new JSONObject().put("src", f.have ? f.srcName() : (Double.isNaN(g[0]) ? "–" : "GPS telefonu")).put("sig", Double.isNaN(g[2]) ? JSONObject.NULL : (Object) r2(g[2])).put("q", f.have ? f.src : 0));
            if (svc.fence.active()) o.put("fence", new JSONObject().put("state", svc.fence.state).put("clear", Double.isNaN(svc.fence.clear) ? JSONObject.NULL : (Object) r2(svc.fence.clear)).put("scale", r2(svc.fence.scale)));
            if (tof.enabled && !Double.isNaN(tof.distM)) o.put("tof", new JSONObject().put("d", r2(tof.distM)).put("stop", Double.isNaN(tof.stopM) ? JSONObject.NULL : (Object) r2(tof.stopM)).put("scale", r2(tof.scale)));
            if (bypass.state != Bypass.IDLE) o.put("bypass", bypass.msg);
            GpsRoute gr = gpsRun; if (gr != null) o.put("route", new JSONObject().put("name", repeatName == null ? "" : repeatName).put("along", Math.round(gr.along)).put("len", Math.round(gr.length())).put("msg", gr.msg));
            else if (core.mode != NavCore.IDLE) o.put("route", new JSONObject().put("name", task).put("msg", core.state));
            if (log.current().length() > 0) o.put("log", log.current());
        } catch (Throwable ignored) { }
        return o;
    }
    /** ToF vpředu [m] (podvozek ±25° od předku, hlava natočená dopředu), NaN = neměří. */
    public double tofFront() {
        double best = Double.NaN;
        try {
            JSONObject ch = svc.udp.chassis();
            if (ch != null && ch.optLong("ageMs", 9999) < 300 && ch.optInt("tofMm", -1) > 30 && Math.abs(ch.optDouble("tofAz", 0)) < 25) best = ch.optInt("tofMm") / 1000.0;
            JSONObject hd = svc.head.status();
            if (hd != null && hd.optLong("ageMs", -1) >= 0 && hd.optLong("ageMs") < 300 && hd.optInt("tofMm", -1) > 30 && Math.abs(hd.optDouble("pan", 0)) < 25) { double r = hd.optInt("tofMm") / 1000.0; best = Double.isNaN(best) ? r : Math.min(best, r); }
        } catch (Throwable ignored) { }
        return best;
    }
    /** Rychlost po zemi [m/s] z fúze polohy (NaN = neznámá). */
    public double groundSpeed() { return SystemClock.uptimeMillis() - gsT < 1500 ? gsV : Double.NaN; }
    /** Převod povelu 0..1 na m/s pro odhad brzdné dráhy. */
    public double cmdSpeedK() { return Math.max(0.3, core.vce()); }
    private void speedTick(long now) {
        FlowFusion f = fusion; if (!f.have) return;
        if (Double.isNaN(gsE)) { gsE = f.e; gsN = f.n; gsT = now; return; }
        if (now - gsT < 200) return;
        double v = Math.hypot(f.e - gsE, f.n - gsN) / ((now - gsT) / 1000.0);
        gsV = Double.isNaN(gsV) ? v : gsV + (v - gsV) * 0.5; gsE = f.e; gsN = f.n; gsT = now;
    }
    /** Volno v pásu šířky podvozku směrem rel [° od předku, po směru hodin] do vzdálenosti L (lidar); null = lidar není. */
    private Boolean corridorFree(double relDeg, double L) {
        int n = lastObsN; if (n < 0) return null;
        double c = Math.cos(Math.toRadians(relDeg)), sn = Math.sin(Math.toRadians(relDeg)), w = core.radius + 0.1;
        for (int i = 0; i < n; i++) { double a = of[i] * c + orr[i] * sn, l = -of[i] * sn + orr[i] * c; if (a > 0 && a < L + core.radius && Math.abs(l) < w) return Boolean.FALSE; }
        return Boolean.TRUE;
    }
    /** Volno vpředu [m] v pásu šířky podvozku: lidar (je-li) + ToF podvozku a hlavy; bez senzorů nekonečno (dozor operátora). */
    private double frontClear() {
        double best = Double.POSITIVE_INFINITY;
        int n = obstacles(); lastObsN = n;
        if (n >= 0) { for (int i = 0; i < n; i++) if (of[i] > -core.radius * 0.5 && of[i] < 3 && Math.abs(orr[i]) < core.radius + 0.15) best = Math.min(best, Math.max(0, of[i])); return best; }
        return best;                                                                   // bez lidaru neobjíždí: ToF je jen záchranná brzda (TofGuard v povelu)
    }

    private boolean lidarDown;

    /** Automaticke vyhodnoceni mereni (enkodery, IMU, SLAM) pro panel Diagnostika. */
    public final MotionDiag diag = new MotionDiag();

    private void diagTick() {
        try {
            long now = SystemClock.uptimeMillis();
            double[] p = svc.slam.pose();
            boolean slamOk = svc.slam.isRunning() && svc.slam.localized() && p[6] == 0 && p[3] >= p[4] * 0.9;
            JSONObject ch = svc.udp.chassis(), li = null;
            try { li = svc.lidar.info(); } catch (Exception ignored) { }
            JSONArray en = ch == null ? null : ch.optJSONArray("enc"), dc = ch == null ? null : ch.optJSONArray("dcfg");
            boolean chOk = en != null && en.length() >= 6 && ch.optLong("ageMs", 9999) < 1500;
            double imu = ch != null && ch.optBoolean("imu") && ch.has("hdg") ? ch.optDouble("hdg") : Double.NaN;
            int[] cnt = svc.slam.counts();
            diag.sample(now, slamOk, p[0], p[1], p[2], chOk, chOk ? en.optInt(0) : 0, chOk ? en.optInt(1) : 0, chOk ? en.optInt(5) / 100.0 : 0,
                    dc != null && dc.length() > 5 ? dc.optInt(5) : 255, dc != null && dc.length() > 15 ? dc.optInt(15) / 10.0 : 0,
                    chOk ? en.optInt(2) : 0, chOk ? en.optInt(3) : 0, imu, cnt[0], cnt[1], svc.slam.motion.innovAvg, svc.slam.motion.jumps,
                    li == null ? 99999 : li.optLong("ageMs", 99999), ch == null ? 99999 : ch.optLong("ageMs", 99999));
        } catch (Throwable ignored) { }
    }

    /** JSON panelu Diagnostika: hodnoceni mereni + strazce pasu. */
    public JSONObject diagJson() {
        JSONObject o = new JSONObject();
        try {
            JSONArray a = new JSONArray();
            for (MotionDiag.Item it : diag.items()) {
                JSONObject j = new JSONObject().put("key", it.key).put("name", it.name).put("level", it.level).put("levelText", MotionDiag.LEVEL[it.level]).put("text", it.text).put("n", it.n);
                double pv = it.fix.length() > 0 ? diag.proposed(it.fix) : Double.NaN;
                if (!Double.isNaN(pv)) j.put("fix", it.fix).put("cur", it.fix.equals("ppm") ? r2(diag.ppm) : r2(diag.track)).put("new", r2(pv));
                a.put(j);
            }
            o.put("items", a).put("segments", diag.segments).put("ppm", r2(diag.ppm)).put("track", r2(diag.track));
            o.put("guard", new JSONObject().put("front", mm(npath.rsvF)).put("left45", mm(npath.rsvL)).put("right45", mm(npath.rsvR)).put("speed", Math.round(npath.speedF * 100))
                    .put("collideM", r2(npath.collideS)).put("threats", npath.threats.size()).put("detours", npath.detours).put("active", pathUsed));
        } catch (Exception ignored) { }
        return o;
    }

    /** Pouzit navrzenou korekci (ppm / track) - posle se do podvozku a mereni teto velicina zacne znovu. */
    public String diagApply(String key) {
        double v = diag.proposed(key);
        if (Double.isNaN(v)) return null;
        java.util.Map<String, String> kv = new java.util.HashMap<String, String>();
        kv.put(key, String.format(java.util.Locale.US, "%.1f", v));
        svc.udp.driveCfg(kv); diag.resetKey(key);
        if ("ppm".equals(key)) diag.resetKey("track");                // rozchod se pocita z enkoderu: po zmene pulzu na metr merit znovu
        return String.format(java.util.Locale.US, "%s → %.1f", key, v);
    }

    /** Poloha ze SLAM posunuta o pohyb od okamziku skenu: kurz z gyra, poloha z chtene rychlosti (odstrani zpozdeni SLAM). */
    private double[] fused(double[] p, long now) {
        // synchronizovano: poloha TED = vazba mapa <- odometrie podvozku (SLAM ji opravuje), bez zpozdeni skenu i site
        if (syncMode && svc.slam.motion.valid(now)) { double[] q = svc.slam.motion.poseAt(now, svc.udp.odoSource); if (q != null) { predUsed = true; return q; } }
        predUsed = false;
        double sec = Math.max(0, Math.min(0.6, (now - (long) p[10]) / 1000.0));
        // s podvozkem s IMU se kurz telefonem nedopocitava (gyro telefonu ma zpozdeni ~1 s) - kurz drzi podvozek
        boolean ch = chassisMode && !Double.isNaN(p.length > 11 ? p[11] : Double.NaN);
        double th = core.usePid && !ch ? NavCore.fuseHeading(p[2], p[7], svc.sensors.yawSum(), p[8], p[9], sec) : p[2];
        double t = Math.toRadians(th), d = core.usePid ? core.vDes * sec : 0;
        return new double[] { p[0] + d * Math.sin(t), p[1] + d * Math.cos(t), th };
    }

    private synchronized void ctl(boolean plan) {
        if (core.mode == NavCore.IDLE) {
            // navigace skoncila sama: pri uspechu podvozek dojede posledni usek presne do cile, jinak pohyb hned zrusit
            if (segUsed) { if (!core.success) svc.udp.moveAbort(); segUsed = false; seg.reset(); }
            if (pathUsed) { if (!core.success) svc.udp.pathAbort(); pathUsed = false; npath.reset(); }   // pri uspechu dojede draha presne do cile
            return;
        }
        svc.sensors.touch();
        long now = SystemClock.uptimeMillis();
        double[] p = svc.slam.pose();
        double[] fp = fused(p, now);
        if (plan) {
            if (!svc.slam.isRunning()) { stop("SLAM je pozastavený – bez mapy a polohy nejedu"); return; }
            int n = obstacles();
            lidarDown = n < 0;
            if (lidarDown) { svc.udp.drive(0, 0); driving = false; core.state = "LiDAR neposílá skeny – stojím"; return; }
            if (!svc.slam.localized()) { svc.udp.drive(0, 0); driving = false; core.state = "čekám na nalezení polohy v připravené mapě"; return; }
            if (svc.slam.inFence(fp[0], fp[1])) { stop("robot je v zakázané zóně – vyjeď ručně"); return; }
            n = svc.slam.fencePoints(fp[0], fp[1], fp[2], 1.2, of, orr, n, n + FENCE_PTS);
            npath.live(of, orr, n, fp[0], fp[1], fp[2], core.radius);       // zive body pred robotem do pasu stopy (sektory vpred a 45 st)
            boolean poseOk = p[6] == 0 && p[3] >= p[4] * 0.9;
            lastPoseOk = poseOk;
            core.step(now, map, fp, poseOk, of, orr, n);
            if (routeIdx >= 0) {                                         // trasa: postup (nejblizsi bod trasy), kola hlidky
                if (core.mode == NavCore.FOLLOW) { laps = core.laps; routeIdx = nearestWp(fp[0], fp[1]); }
                else if (core.mode == NavCore.IDLE) routeIdx = -1;
            }
            missionTick();
        }
        if (lidarDown) return;
        // podvozek s IMU: posilat chteny kurz a vykon, smer drzi podvozek sam v motorove smycce (jako v rucnim rezimu) - zadne kliceni
        double chH = chassisMode ? svc.udp.chassisHeading() : Double.NaN;
        // draha jako CNC: nejkratsi s rezervou, oblouky, body s vyhledem -> interpolator podvozku (uzka mista a zotaveni po usecich)
        final double[] ips = segMode && !Double.isNaN(chH) ? svc.udp.interpState() : null;
        if (ips != null && core.mode != NavCore.IDLE && core.narrow == 0 && !core.recovering()) {
            if (segUsed) { svc.udp.moveAbort(); segUsed = false; seg.reset(); }
            double base = !Double.isNaN(p[11]) ? p[11] : chH, ref = !Double.isNaN(p[11]) ? p[2] : fp[2];
            double dTh = NavSeg.angDiff(chH, base);                       // otoceni od okamziku skenu
            if (predUsed) { ref = fp[2]; dTh = 0; }                          // poloha uz je "ted" (synchronizovana odometrie)
            final double bx = fp[0], by = fp[1], bth = ref + dTh;
            final long tnow = now;
            carModel(now);
            if (npath.onReplan == null) npath.onReplan = new Runnable() { public void run() { core.replan(); } };
            npath.tick(now, fp[0], fp[1], ref, dTh, core.path, field, core.radius, 0, core.mode == NavCore.EXPLORE, true, lastPoseOk, core.holding(), ips, pathOut,
                    new Runnable() { public void run() { double t = Math.toRadians(bth), d = core.radius + 0.06; core.addBump(bx + d * Math.sin(t), by + d * Math.cos(t), tnow); } });
            core.cmdX = 0; core.cmdY = (float) cl(core.spdDes / Math.max(0.1, core.vce()), -1, 1); core.cmdV = core.spdDes; core.wMeas = Double.NaN;
            driving = npath.state == NavPath.STREAM || npath.state == NavPath.BACKOFF; chassisUsed = true; pathUsed = true;
            return;
        }
        if (pathUsed) { svc.udp.pathAbort(); pathUsed = false; npath.reset(); }
        if (seg.onBlock == null) seg.onBlock = new Runnable() { public void run() {
            double[] pp = svc.slam.pose(); double t = Math.toRadians(pp[2]), d = core.radius + 0.06; core.addBump(pp[0] + d * Math.sin(t), pp[1] + d * Math.cos(t), SystemClock.uptimeMillis()); } };
        // jizda po usecich: podvozek dostane "otoc o uhel / ujed vzdalenost" a dojede sam (presny dojezd, vypnuti v cili)
        double[] mvs = segMode && !Double.isNaN(chH) ? svc.udp.moveState() : null;
        if (mvs != null && core.mode != NavCore.IDLE) {
            double base = !Double.isNaN(p[11]) ? p[11] : chH, ref = !Double.isNaN(p[11]) ? p[2] : fp[2];
            // chteny kurz ve SLAM (poloha ze skenu) -> zmena kurzu podvozku; otoceni od okamziku skenu se odecte
            double e = Double.isNaN(core.hdgDes) ? Double.NaN : predUsed ? NavSeg.angDiff(core.hdgDes, fp[2]) : NavSeg.angDiff(core.hdgDes, ref) - NavSeg.angDiff(chH, base);
            double dStop = core.stopAhead(fp[0], fp[1], seg.capM);
            seg.tick(now, chH, e, core.spdDes, dStop, lastPoseOk, mvs, segOut);
            core.cmdX = 0; core.cmdY = (float) cl(core.spdDes / Math.max(0.1, core.vce()), -1, 1); core.cmdV = core.spdDes; core.wMeas = Double.NaN;
            driving = seg.state == NavSeg.DRIVE || seg.state == NavSeg.ALIGN; chassisUsed = true; segUsed = true;
            return;
        }
        if (segUsed) { svc.udp.moveAbort(); segUsed = false; seg.reset(); }    // podvozek prestal hlasit pohyb na pozici
        if (!Double.isNaN(chH) && core.mode != NavCore.IDLE && !Double.isNaN(core.hdgDes)) {
            // chteny kurz je ve SLAM (poloha ze skenu) -> kurz podvozku v okamziku TOHO skenu + rozdil (zadne zpozdeni telefonu ani SLAM)
            double base = !Double.isNaN(p[11]) ? p[11] : chH, ref = !Double.isNaN(p[11]) ? p[2] : fp[2];
            double d = ((core.hdgDes - ref + 540) % 360) - 180;
            chH = base;
            float pw = (float) cl(core.spdDes / Math.max(0.1, core.vce()), -1, 1);
            svc.udp.heading((float) (chH + d), pw, true, (float) core.ovd);
            core.cmdX = 0; core.cmdY = pw; core.cmdV = core.spdDes; core.wMeas = Double.NaN;
            driving = true; chassisUsed = true;
            return;
        }
        chassisUsed = false;
        double w = Double.NaN;
        if (core.usePid && p[8] != 0) { double r = svc.sensors.yawRate(); if (!Double.isNaN(r)) w = (r - p[9]) * p[8]; }
        float[] cmd = core.control(now, fp[2], w);
        svc.udp.drive(cmd[0], cmd[1], (float) core.ovd);
        driving = cmd[0] != 0 || cmd[1] != 0;
        if (core.mode == NavCore.IDLE && driving) { svc.udp.drive(0, 0); driving = false; }
    }

    // ------------------------------------------------------------ stav

    private static double r2(double v) { return Math.round(v * 100) / 100.0; }

    private int nearestWp(double x, double y) {
        int bi = 0; double bd = 1e9;
        for (int i = 0; i < route.size(); i++) { double d = Math.hypot(route.get(i)[0] - x, route.get(i)[1] - y); if (d < bd) { bd = d; bi = i; } }
        return bi;
    }

    public synchronized JSONObject json() {
        JSONObject o = new JSONObject();
        try {
            o.put("mode", core.mode == NavCore.GOTO ? "goto" : core.mode == NavCore.EXPLORE ? "explore" : core.mode == NavCore.FOLLOW ? "follow" : "idle");
            if (core.mode == NavCore.FOLLOW || core.route.size() > 1 && routeIdx >= 0)
                o.put("follow", new JSONObject().put("progress", Math.round(core.progress() * 1000) / 10.0).put("xte", r2(core.xte)).put("xteAvg", Math.round(core.xteAvg() * 1000) / 1000.0)
                        .put("xteMax", r2(core.xteMax)).put("hdgErr", Math.round(core.routeHdgErr)).put("detour", core.detour).put("detours", core.detours).put("lenM", Math.round(core.routeLen * 10) / 10.0));
            if (core.narrow != 0 || core.narrowPassed > 0)
                o.put("narrow", new JSONObject().put("state", core.narrow).put("gapMm", Double.isNaN(core.nGap) ? -1 : Math.round(core.nGap * 1000)).put("passed", core.narrowPassed));
            if (mIdx >= 0 || mMsg.length() > 0) {
                JSONObject m = new JSONObject().put("name", mName).put("step", mIdx + 1).put("n", mission.size()).put("msg", mMsg).put("active", mIdx >= 0);
                JSONArray sa = new JSONArray(); for (JSONObject q : mission) sa.put(q.optString("do") + (q.has("kind") ? ":" + q.optString("kind") : "")); m.put("steps", sa);
                o.put("mission", m);
            }
            if (lastCov != null) o.put("coverage", new JSONObject().put("lanes", lastCov.lanes).put("areaM2", Math.round(lastCov.area * 10) / 10.0).put("lenM", Math.round(lastCov.length)).put("angle", lastCov.angleUsed)
                    .put("spacing", r2(lastCov.spacing)));
            o.put("task", core.mode == NavCore.IDLE && routeIdx < 0 && gpsRun == null ? "" : task);
            try { if (svc.fence.active()) o.put("fence", svc.fence.status()); } catch (Throwable ignored) { }
            if (tof.state.length() > 0) o.put("tof", new JSONObject().put("state", tof.state).put("distM", Double.isNaN(tof.distM) ? JSONObject.NULL : (Object) r2(tof.distM)).put("stopM", Double.isNaN(tof.stopM) ? JSONObject.NULL : (Object) r2(tof.stopM)));
            GpsRoute gr = gpsRun;
            if (gr != null) o.put("gpsRoute", new JSONObject().put("along", r2(gr.along)).put("len", r2(gr.length())).put("xtrack", r2(gr.xtrack)).put("off", Double.isNaN(gr.off) ? JSONObject.NULL : (Object) r2(gr.off)).put("aligning", gr.state == GpsRoute.ALIGN).put("marks", gr.marksPassed));
            if (routeIdx >= 0) {
                JSONArray rp = new JSONArray();
                for (double[] q : route) rp.put(new JSONArray().put(r2(q[0])).put(r2(q[1])));
                o.put("route", new JSONObject().put("name", routeName).put("idx", routeIdx).put("n", route.size()).put("loop", routeLoop).put("laps", laps).put("pts", rp));
            }
            o.put("state", core.state);
            o.put("msg", core.msg);
            JSONObject tj = new JSONObject().put("recording", teach.recording()).put("msg", runMsg).put("repeating", repeatName != null).put("byGps", gpsRun != null).put("slam", slamUsable());
            TeachRepeat.Route cr = teach.current(); if (cr != null) tj.put("name", cr.name).put("pts", cr.pts.size()).put("lenM", Math.round(cr.length() * 10) / 10.0).put("marks", cr.marks());
            JSONArray rl = new JSONArray(); for (String n : teach.list()) rl.put(n); tj.put("routes", rl);
            o.put("teach", tj);
            if (core.hasGoal) o.put("goal", new JSONArray().put(r2(core.gx)).put(r2(core.gy)));
            JSONArray pa = new JSONArray();
            for (double[] q : core.path) pa.put(new JSONArray().put(r2(q[0])).put(r2(q[1])));
            o.put("path", pa);
            JSONArray f = new JSONArray();
            for (int i = 0; i < core.frontiers.size() && i < 40; i++) f.put(new JSONArray().put(r2(core.frontiers.get(i)[0])).put(r2(core.frontiers.get(i)[1])));
            o.put("frontiers", f);
            o.put("cmd", new JSONArray().put(r2(core.cmdX)).put(r2(core.cmdY)));
            o.put("speed", r2(core.cmdV));
            o.put("clear", r2(core.minClear));
            o.put("explored", core.explored);
            o.put("recoveries", core.recoveries);
            o.put("params", new JSONObject().put("len", len).put("wid", wid).put("ovd", core.ovd).put("car", carMode).put("radius", core.radius).put("margin", core.margin).put("speed", core.maxFwd).put("turn", core.maxTurn)
                    .put("look", core.look).put("stopDist", core.stopDist).put("tofGuard", tof.enabled).put("tofMargin", tof.margin).put("tofDecel", tof.decel).put("tofReact", tof.react).put("bypass", bypass.enabled).put("bypassMax", bypass.maxDev).put("bypassWait", bypass.waitMs / 1000.0).put("goalTol", core.goalTol).put("unknownCost", core.unknownCost)
                    .put("unknown", core.allowUnknown).put("vCal", r2(core.vCal)).put("wCal", Math.round(core.wCal)).put("calib", core.calibrate)
                    .put("pid", core.usePid).put("hKp", core.hKp).put("hAcc", core.hAcc).put("rKp", core.rKp).put("rKi", core.rKi).put("rKd", core.rKd)
                    .put("minTurn", r2(core.minTurn)).put("hTol", core.hTol).put("lag", r2(core.lag)).put("autoLag", core.autoLag)
                    .put("sup", core.supervised).put("sideTol", core.sideTol).put("narrowTol", core.narrowTol).put("narrowSpeed", core.narrowSpeed)
                    .put("chassisHdg", chassisMode).put("seg", segMode).put("vacW", vacW).put("mowW", mowW).put("overlap", overlap).put("vacSpeed", vacSpeed).put("mowSpeed", mowSpeed));
            o.put("pidOn", core.usePid && !Double.isNaN(core.wMeas));
            o.put("pose", predUsed ? "sync" : "slam");
            o.put("steer", pathUsed ? "path" : segUsed ? "segments" : chassisUsed ? "chassis" : "phone");
            if (pathUsed) {
                JSONArray pl = new JSONArray(); for (double[] q : npath.poly) pl.put(new JSONArray().put(r2(q[0])).put(r2(q[1])));
                if (pl.length() > 1) o.put("path", pl);                          // mapy kresli drahu, kterou robot opravdu jede (zkracena)
                o.put("drive", new JSONObject().put("state", NavPath.NAMES[npath.state]).put("info", npath.info).put("blocks", npath.nb).put("arcs", npath.arcs)
                        .put("viewpoints", npath.viewpoints).put("bumps", npath.bumps).put("sends", npath.sends).put("startArcs", npath.startArcs));
                JSONArray bd = new JSONArray();
                for (double[] q : npath.band) bd.put(new JSONArray().put(r2(q[0])).put(r2(q[1])).put(r2(q[2])).put(r2(q[3])));
                o.put("band", bd);                                                // pas stopy sirky podvozku (mapy ho kresli)
                JSONArray th = new JSONArray();
                for (double[] q : npath.threats) th.put(new JSONArray().put(r2(q[0])).put(r2(q[1])).put((int) q[2]).put(r2(q[3])));
                o.put("threats", th);                                             // predpovezene hrozby kolize v pasu
                o.put("guard", new JSONObject().put("front", mm(npath.rsvF)).put("left45", mm(npath.rsvL)).put("right45", mm(npath.rsvR))
                        .put("speed", Math.round(npath.speedF * 100)).put("collideM", r2(npath.collideS)).put("minReserve", mm(npath.minReserve)).put("live", npath.liveCount()));
            }
            if (segUsed) o.put("seg", new JSONObject().put("state", NavSeg.NAMES[seg.state]).put("info", seg.info).put("a", Math.round(seg.lastA * 10) / 10.0)
                    .put("dMm", Math.round(seg.lastD)).put("v", Math.round(seg.lastV)).put("moves", seg.moves).put("blocks", seg.blocks));                 // kdo drzi smer: IMU podvozku / telefon (PID s gyrem)
            if (!Double.isNaN(core.hdgDes)) o.put("hdgDes", Math.round(core.hdgDes));
            if (!Double.isNaN(core.wMeas)) o.put("wMeas", Math.round(core.wMeas));
            o.put("wDes", Math.round(core.wTgt));
            if (core.hMode) o.put("hErr", Math.round(core.hErr * 10) / 10.0);
            o.put("overshoot", Math.round(core.overshoot * 10) / 10.0);
        } catch (Exception ignored) { }
        return o;
    }
}
