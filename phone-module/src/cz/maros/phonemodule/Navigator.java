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

    public synchronized void goTo(double x, double y) { routeIdx = -1; task = "na místo"; core.goTo(x, y); }
    public synchronized void explore() { routeIdx = -1; task = "průzkum"; core.explore(); }

    /** Trasa po bodech (m SLAM); loop = hlidka dokola. */
    public synchronized void route(java.util.List<double[]> pts, boolean loop, String name) {
        route.clear(); route.addAll(pts);
        if (route.isEmpty()) return;
        routeLoop = loop; routeName = name == null ? "" : name; laps = 0;
        routeIdx = 0; task = loop ? "hlídka" : "trasa";
        core.goTo(route.get(0)[0], route.get(0)[1]);
    }

    /** Navrat na start (dok). */
    public synchronized void home() { double[] h = svc.slam.home(); routeIdx = -1; task = "domů"; core.goTo(h[0], h[1]); }

    public synchronized void stop(String why) {
        routeIdx = -1;
        boolean was = core.mode != NavCore.IDLE;
        core.stop(why);
        if (was || driving) { svc.udp.drive(0, 0); driving = false; }
    }
    /** Rucni rizeni ma vzdy prednost. */
    public void manual() { if (core.mode != NavCore.IDLE) stop("ukončeno ručním řízením"); }
    public boolean active() { return core.mode != NavCore.IDLE; }

    private static double cl(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

    public synchronized void set(java.util.Map<String, String> q) {
        try {
            if (q.containsKey("radius")) core.radius = cl(Double.parseDouble(q.get("radius")), 0.1, 1.0);
            if (q.containsKey("margin")) core.margin = cl(Double.parseDouble(q.get("margin")), 0, 1.0);
            if (q.containsKey("speed")) core.maxFwd = cl(Double.parseDouble(q.get("speed")), 0.1, 1.0);
            if (q.containsKey("turn")) core.maxTurn = cl(Double.parseDouble(q.get("turn")), 0.1, 1.0);
            if (q.containsKey("look")) core.look = cl(Double.parseDouble(q.get("look")), 0.15, 1.5);
            if (q.containsKey("stopDist")) core.stopDist = cl(Double.parseDouble(q.get("stopDist")), 0.15, 2.0);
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
            if (q.containsKey("pidDefaults")) { NavCore d = new NavCore(); core.usePid = d.usePid; core.hKp = d.hKp; core.hAcc = d.hAcc; core.rKp = d.rKp; core.rKi = d.rKi; core.rKd = d.rKd; core.minTurn = d.minTurn; core.hTol = d.hTol; core.lag = d.lag; core.autoLag = d.autoLag; }
            save();
        } catch (NumberFormatException ignored) { }
    }

    private android.content.SharedPreferences prefs() { return svc.getSharedPreferences("maros_nav2", android.content.Context.MODE_PRIVATE); }

    private void save() {
        prefs().edit().putFloat("radius", (float) core.radius).putFloat("margin", (float) core.margin).putFloat("speed", (float) core.maxFwd)
                .putFloat("turn", (float) core.maxTurn).putFloat("look", (float) core.look).putFloat("stopDist", (float) core.stopDist)
                .putFloat("goalTol", (float) core.goalTol).putFloat("unknownCost", (float) core.unknownCost).putBoolean("unknown", core.allowUnknown)
                .putFloat("vCal", (float) core.vCal).putFloat("wCal", (float) core.wCal).putBoolean("calib", core.calibrate)
                .putBoolean("pid", core.usePid).putFloat("hKp", (float) core.hKp).putFloat("hAcc", (float) core.hAcc).putFloat("rKp", (float) core.rKp)
                .putFloat("rKi", (float) core.rKi).putFloat("rKd", (float) core.rKd).putFloat("minTurn", (float) core.minTurn).putFloat("hTol", (float) core.hTol)
                .putFloat("lag", (float) core.lag).putBoolean("autoLag", core.autoLag).commit();
    }

    private void load() {
        android.content.SharedPreferences p = prefs();
        if (!p.contains("radius")) return;
        core.radius = p.getFloat("radius", 0.25f); core.margin = p.getFloat("margin", 0.15f); core.maxFwd = p.getFloat("speed", 0.35f);
        core.maxTurn = p.getFloat("turn", 0.45f); core.look = p.getFloat("look", 0.4f); core.stopDist = p.getFloat("stopDist", 0.35f);
        core.goalTol = p.getFloat("goalTol", 0.2f); core.unknownCost = p.getFloat("unknownCost", 3); core.allowUnknown = p.getBoolean("unknown", true);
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

    private boolean lidarDown;

    /** Poloha ze SLAM posunuta o pohyb od okamziku skenu: kurz z gyra, poloha z chtene rychlosti (odstrani zpozdeni SLAM). */
    private double[] fused(double[] p, long now) {
        double sec = Math.max(0, Math.min(0.6, (now - (long) p[10]) / 1000.0));
        double th = core.usePid ? NavCore.fuseHeading(p[2], p[7], svc.sensors.yawSum(), p[8], p[9], sec) : p[2];
        double t = Math.toRadians(th), d = core.usePid ? core.vDes * sec : 0;
        return new double[] { p[0] + d * Math.sin(t), p[1] + d * Math.cos(t), th };
    }

    private synchronized void ctl(boolean plan) {
        if (core.mode == NavCore.IDLE) return;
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
            boolean poseOk = p[6] == 0 && p[3] >= p[4] * 0.9;
            core.step(now, map, fp, poseOk, of, orr, n);
            if (routeIdx >= 0 && core.mode == NavCore.IDLE) {          // bod trasy dosazen -> dalsi
                if ("v cíli".equals(core.state) || core.state.startsWith("dojel")) {
                    routeIdx++;
                    if (routeIdx >= route.size() && routeLoop) { routeIdx = 0; laps++; }
                    if (routeIdx < route.size()) core.goTo(route.get(routeIdx)[0], route.get(routeIdx)[1]);
                    else { routeIdx = -1; core.state = "trasa dokončena"; }
                } else routeIdx = -1;
            }
        }
        if (lidarDown) return;
        double w = Double.NaN;
        if (core.usePid && p[8] != 0) { double r = svc.sensors.yawRate(); if (!Double.isNaN(r)) w = (r - p[9]) * p[8]; }
        float[] cmd = core.control(now, fp[2], w);
        svc.udp.drive(cmd[0], cmd[1]);
        driving = cmd[0] != 0 || cmd[1] != 0;
        if (core.mode == NavCore.IDLE && driving) { svc.udp.drive(0, 0); driving = false; }
    }

    // ------------------------------------------------------------ stav

    private static double r2(double v) { return Math.round(v * 100) / 100.0; }

    public synchronized JSONObject json() {
        JSONObject o = new JSONObject();
        try {
            o.put("mode", core.mode == NavCore.GOTO ? "goto" : core.mode == NavCore.EXPLORE ? "explore" : "idle");
            o.put("task", core.mode == NavCore.IDLE && routeIdx < 0 ? "" : task);
            if (routeIdx >= 0) {
                JSONArray rp = new JSONArray();
                for (double[] q : route) rp.put(new JSONArray().put(r2(q[0])).put(r2(q[1])));
                o.put("route", new JSONObject().put("name", routeName).put("idx", routeIdx).put("n", route.size()).put("loop", routeLoop).put("laps", laps).put("pts", rp));
            }
            o.put("state", core.state);
            o.put("msg", core.msg);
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
            o.put("params", new JSONObject().put("radius", core.radius).put("margin", core.margin).put("speed", core.maxFwd).put("turn", core.maxTurn)
                    .put("look", core.look).put("stopDist", core.stopDist).put("goalTol", core.goalTol).put("unknownCost", core.unknownCost)
                    .put("unknown", core.allowUnknown).put("vCal", r2(core.vCal)).put("wCal", Math.round(core.wCal)).put("calib", core.calibrate)
                    .put("pid", core.usePid).put("hKp", core.hKp).put("hAcc", core.hAcc).put("rKp", core.rKp).put("rKi", core.rKi).put("rKd", core.rKd)
                    .put("minTurn", r2(core.minTurn)).put("hTol", core.hTol).put("lag", r2(core.lag)).put("autoLag", core.autoLag));
            o.put("pidOn", core.usePid && !Double.isNaN(core.wMeas));
            if (!Double.isNaN(core.wMeas)) o.put("wMeas", Math.round(core.wMeas));
            o.put("wDes", Math.round(core.wTgt));
            if (core.hMode) o.put("hErr", Math.round(core.hErr * 10) / 10.0);
            o.put("overshoot", Math.round(core.overshoot * 10) / 10.0);
        } catch (Exception ignored) { }
        return o;
    }
}
