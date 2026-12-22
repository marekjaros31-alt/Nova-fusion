package cz.maros.phonemodule.operator;

import android.graphics.Bitmap;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;

import cz.maros.phonemodule.NavCore;
import cz.maros.phonemodule.SlamCore;
import cz.maros.phonemodule.http.HttpServer;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.util.HashMap;
import java.util.Map;

/**
 * Virtuální Phone modul: HTTP API jako skutečný modul (ApiRouter), ale data jdou z virtuálního robota simulace
 * (SimView.VRobot – skutečný SLAM a NavCore, simulovaný lidar a podvozek) a video z kamery robota v 3D scéně.
 * Panel operátora (OperatorActivity) se na něj připojí jako na skutečný modul (http://127.0.0.1:18080).
 * Stav se skládá v hlavním vlákně (tick 10× za s), HTTP vlákna čtou jen hotové snímky; povely jdou do hlavního vlákna.
 */
public final class VirtualModule implements HttpServer.Handler {
    public static final int PORT = 18080;
    public static final String URL = "http://127.0.0.1:" + PORT;
    private static VirtualModule inst;
    public static synchronized VirtualModule get() { if (inst == null) inst = new VirtualModule(); return inst; }

    private final Handler main = new Handler(Looper.getMainLooper());
    private HttpServer srv;
    private volatile SimView sim;
    private volatile boolean on;
    private volatile String ev = "{}", slamJ = "{}", navJ = "{}", trackJ = "{\"robot\":[],\"operator\":[]}";
    private volatile long evSeq;
    private volatile byte[] png = new byte[0], jpeg;
    private int pngSeq = Integer.MIN_VALUE, n;
    private final Object evLock = new Object(), camLock = new Object();
    private volatile long jpegSeq, lastSnapReq, scanSent;
    private volatile int streams, fps = 8;
    private long lastCam, startedAt = SystemClock.uptimeMillis();
    private double battery = 92, tE = Double.NaN, tN;
    private final java.util.ArrayList<double[]> track = new java.util.ArrayList<double[]>();

    public boolean running() { return on; }

    public synchronized void start(SimView s) throws IOException {
        sim = s; on = true;
        if (srv == null) { srv = new HttpServer(PORT, this); srv.start(); }
    }

    public synchronized void stop() {
        on = false;
        if (srv != null) { srv.stop(); srv = null; }
        synchronized (evLock) { evLock.notifyAll(); }
        synchronized (camLock) { camLock.notifyAll(); }
    }

    // ------------------------------------------------------------ stav (hlavní vlákno)

    /** Volat z hlavního vlákna ~10× za s: skládá události, SLAM, navigaci, mapu a snímky kamery. */
    public void tick() {
        SimView s = sim; if (s == null || !on) return;
        SimView.VRobot r = s.vr;
        long now = SystemClock.uptimeMillis();
        double[] v = s.vehState();
        try {
            JSONObject o = new JSONObject();
            o.put("t", System.currentTimeMillis());
            o.put("imu", new JSONObject().put("heading", r2(v[3])).put("pitch", r2(v[4])).put("roll", r2(v[5])).put("mount", "virtuální"));
            if (r != null) {
                double wl = r.vNow() - r.wNow() * Math.PI / 180 * 0.11, wr = r.vNow() + r.wNow() * Math.PI / 180 * 0.11;
                o.put("chassis", new JSONObject().put("name", "Virtuální podvozek" + (r.chassisOn ? "" : " (vypnutý)")).put("l", Math.round(wl * 1000)).put("r", Math.round(wr * 1000))
                        .put("ageMs", r.chassisOn ? 40 : 99999).put("tofMm", front(r)).put("bumps", r.bumps));
                if (r.lidarOn && r.lastScan() != scanSent) {
                    scanSent = r.lastScan();
                    JSONArray a = new JSONArray(); int[] mm = r.scan(); for (int i = 0; i < 360; i++) a.put(mm[i]);
                    o.put("lidar", new JSONObject().put("r", a).put("frontMm", front(r)).put("rpm", 300).put("src", "virtuální LiDAR Bridge"));
                }
            }
            if (n % 5 == 0) {
                battery = Math.max(5, battery - 0.0008);
                o.put("gps", new JSONObject().put("enabled", true).put("fix", true).put("lat", v[7]).put("lon", v[8]).put("acc", 1.2).put("kmh", r2(v[6] * 3.6))
                        .put("satsUsed", 16).put("satsSeen", 24).put("src", "simulace"));
                o.put("cam", new JSONObject().put("camera", "sim").put("torch", false).put("zoomRatio", 1).put("nativeZoom", 1).put("running", true)
                        .put("error", s.camErr != null ? s.camErr : ""));
                o.put("battery", new JSONObject().put("pct", (int) Math.round(battery)).put("charging", false).put("tempC", 31));
                o.put("wifi", new JSONObject().put("rssi", -42).put("ssid", "virtuální"));
                o.put("streams", streams);
                o.put("ver", "virtuální");
            }
            ev = o.toString();
            synchronized (evLock) { evSeq++; evLock.notifyAll(); }
            if (n % 3 == 0) {
                JSONObject nv = r != null ? navJson(r) : new JSONObject().put("mode", "idle").put("state", "virtuální robot neběží – spusť misi robota");
                navJ = nv.toString();
                slamJ = (r != null ? slamJson(r, nv) : new JSONObject().put("running", false).put("nav", nv)).toString();
                if (r != null && r.slam.mapSeq != pngSeq && n % 15 == 0) { png = png(r.slam); pngSeq = r.slam.mapSeq; }   // mapa 1× za 1,5 s (PNG je drahé)
                if (Double.isNaN(tE) || Math.hypot(v[0] - tE, v[1] - tN) > 0.5) {     // stopa robota (lat, lon, čas)
                    tE = v[0]; tN = v[1];
                    track.add(new double[] { v[7], v[8], System.currentTimeMillis() });
                    if (track.size() > 4000) track.remove(0);
                    JSONArray ta = new JSONArray();
                    for (double[] q : track) ta.put(new JSONArray().put(Math.round(q[0] * 1e7) / 1e7).put(Math.round(q[1] * 1e7) / 1e7).put((long) q[2]));
                    trackJ = new JSONObject().put("robot", ta).put("operator", new JSONArray()).toString();
                }
            }
        } catch (Exception ignored) { }
        n++;
        // video: jen když se dívá stream nebo chce snímek
        if ((streams > 0 || now - lastSnapReq < 3000) && now - lastCam >= 1000 / Math.max(1, fps)) {
            lastCam = now;
            byte[] j = s.robotCam(480, 360, 70);
            synchronized (camLock) { jpeg = j; jpegSeq++; camLock.notifyAll(); }
        }
    }

    private static int front(SimView.VRobot r) {
        int[] mm = r.scan(); int m = 0;
        for (int i = -10; i <= 10; i++) { int q = mm[(i + 360) % 360]; if (q > 60 && (m == 0 || q < m)) m = q; }
        return m;
    }

    private static JSONObject navJson(SimView.VRobot r) throws Exception {
        NavCore c = r.core;
        JSONObject o = new JSONObject();
        o.put("mode", c.mode == NavCore.GOTO ? "goto" : c.mode == NavCore.EXPLORE ? "explore" : c.mode == NavCore.FOLLOW ? "follow" : "idle");
        o.put("task", c.mode == NavCore.IDLE ? "" : r.task);
        o.put("state", c.state); o.put("msg", c.msg);
        if (c.hasGoal) o.put("goal", new JSONArray().put(r2(c.gx)).put(r2(c.gy)));
        JSONArray pa = new JSONArray(); for (double[] q : new java.util.ArrayList<double[]>(c.path)) pa.put(new JSONArray().put(r2(q[0])).put(r2(q[1])));
        o.put("path", pa);
        JSONArray f = new JSONArray(); java.util.List<double[]> fr = new java.util.ArrayList<double[]>(c.frontiers);
        for (int i = 0; i < fr.size() && i < 40; i++) f.put(new JSONArray().put(r2(fr.get(i)[0])).put(r2(fr.get(i)[1])));
        o.put("frontiers", f);
        o.put("cmd", new JSONArray().put(r2(c.cmdX)).put(r2(c.cmdY)));
        o.put("speed", r2(r.vNow())); o.put("clear", r2(c.minClear)); o.put("explored", c.explored); o.put("recoveries", c.recoveries);
        o.put("success", c.success); o.put("bumps", r.bumps); o.put("virtual", true);
        o.put("params", new JSONObject().put("len", r.len).put("wid", r.wid).put("ovd", c.ovd).put("car", r.car).put("radius", c.radius).put("margin", c.margin).put("speed", c.maxFwd).put("turn", c.maxTurn).put("look", c.look)
                .put("stopDist", c.stopDist).put("goalTol", c.goalTol).put("unknownCost", c.unknownCost).put("vCal", r2(c.vCal)).put("wCal", Math.round(c.wCal)));
        o.put("pose", "slam"); o.put("steer", "phone");
        return o;
    }

    private static JSONObject slamJson(SimView.VRobot r, JSONObject nav) throws Exception {
        SlamCore c = r.slam;
        JSONObject o = new JSONObject();
        o.put("running", r.slamRun); o.put("virtual", true);
        o.put("scans", c.scans); o.put("accepted", c.accepted); o.put("rejected", c.rejected); o.put("inserted", c.inserted);
        o.put("acceptPct", c.scans > 0 ? Math.round(c.accepted * 1000.0 / c.scans) / 10.0 : 0);
        o.put("score", Math.round(c.lastScore * 1000) / 1000.0);
        o.put("distM", Math.round(c.distM * 10) / 10.0);
        o.put("headingSrc", "virtuální kompas podvozku + odometrie");
        o.put("lost", c.lost); o.put("res", c.res); o.put("mapMode", "map"); o.put("localized", true);
        o.put("mapSeq", c.mapSeq);
        o.put("pose", new JSONObject().put("x", r2(c.px)).put("y", r2(c.py)).put("th", Math.round(c.pth * 10) / 10.0));
        double[] b = c.boundsM();
        if (b != null) o.put("bounds", new JSONObject().put("x0", b[0]).put("y0", b[1]).put("x1", b[2]).put("y1", b[3]));
        JSONArray t = new JSONArray(); java.util.List<float[]> tr = c.traj; int step = Math.max(1, tr.size() / 600);
        for (int i = 0; i < tr.size(); i += step) t.put(new JSONArray().put(r2(tr.get(i)[0])).put(r2(tr.get(i)[1])));
        o.put("traj", t);
        JSONArray sp = new JSONArray(); float[] lp = c.lastPts;
        for (int i = 0; i + 1 < lp.length; i += 2) sp.put(new JSONArray().put(r2(lp[i])).put(r2(lp[i + 1])));
        o.put("scan", sp);
        o.put("home", new JSONArray().put(r2(c.homeX)).put(r2(c.homeY)));
        o.put("nav", nav);
        return o;
    }

    /** Mapa SLAM jako PNG – barvy jako SlamEngine.png (stěny azurově, volno zelenošedě). */
    private static byte[] png(SlamCore c) {
        int N = SlamCore.N;
        boolean empty = c.bx1 < c.bx0;
        int w = empty ? 1 : c.bx1 - c.bx0 + 1, h = empty ? 1 : c.by1 - c.by0 + 1;
        int[] px = new int[w * h];
        for (int y = 0; y < h && !empty; y++) {
            int gy = c.by1 - y;
            for (int x = 0; x < w; x++) {
                int v = c.lo[gy * N + c.bx0 + x];
                px[y * w + x] = v > 60 ? (Math.min(255, 150 + v / 4) << 24) | 0x0000E5FF : v < -20 ? 0xFF27352F : v > 0 ? 0xFF2E6A78 : v < 0 ? 0xFF222A26 : 0xFF15181B;
            }
        }
        Bitmap bm = Bitmap.createBitmap(px, w, h, Bitmap.Config.ARGB_8888);
        int big = Math.max(w, h);
        if (big > 0 && big < 700) { int k = Math.max(1, Math.min(5, 1100 / big)); if (k > 1) { Bitmap s2 = Bitmap.createScaledBitmap(bm, w * k, h * k, true); bm.recycle(); bm = s2; } }
        ByteArrayOutputStream bo = new ByteArrayOutputStream();
        bm.compress(Bitmap.CompressFormat.PNG, 100, bo); bm.recycle();
        return bo.toByteArray();
    }

    private static double r2(double v) { return Math.round(v * 100) / 100.0; }

    // ------------------------------------------------------------ HTTP (vlákna serveru)

    public void handle(HttpServer.Request req, HttpServer.Response res) throws IOException {
        String p = req.path;
        boolean post = "POST".equals(req.method);
        if (p.equals("/") || p.equals("/index.html")) { res.sendText(200, "MAROS – virtuální Phone modul (simulace)"); return; }
        if (p.equals("/api/events")) { events(res); return; }
        if (p.equals("/stream") || p.equals("/stream.mjpg")) { stream(req, res); return; }
        if (p.equals("/snapshot.jpg") || p.equals("/snapshot")) { snapshot(res); return; }
        if (p.equals("/api/status")) {
            res.sendJson("{\"app\":\"MAROS Phone Module\",\"ver\":\"virtuální\",\"device\":\"Virtuální robot (simulace)\",\"virtual\":true,\"uptimeS\":"
                    + (SystemClock.uptimeMillis() - startedAt) / 1000 + ",\"name\":\"Virtuální robot\"}"); return;
        }
        if (p.equals("/api/login")) { res.sendJson("{\"ok\":true,\"local\":true}"); return; }
        if (p.equals("/api/slam/map.png")) { Map<String, String> h = new HashMap<String, String>(); h.put("Cache-Control", "no-store"); res.send(200, "image/png", png, h); return; }
        if (p.equals("/api/slam") && !post) { res.sendJson(slamJ); return; }
        if (p.equals("/api/nav") && !post) { res.sendJson(navJ); return; }
        if (p.equals("/api/track") && !post) { res.sendJson(trackJ); return; }
        if (p.equals("/api/cameras")) { res.sendJson("{\"cameras\":[{\"key\":\"sim\",\"label\":\"Kamera robota (simulace)\",\"facing\":\"back\"}],\"selected\":\"sim\"}"); return; }
        if (p.equals("/api/gnss/nodes")) { res.sendJson("{\"nodes\":[]}"); return; }
        if (p.equals("/api/net")) { res.sendJson("{\"ip\":\"127.0.0.1\",\"port\":" + PORT + ",\"virtual\":true}"); return; }
        if (!post) { res.sendJson("{\"virtual\":true}"); return; }
        final SimView s = sim; final SimView.VRobot r = s != null ? s.vr : null;
        if (p.equals("/api/drive")) {
            if (r != null) { r.extX = req.qf("x", 0); r.extY = req.qf("y", 0); r.extT = SystemClock.uptimeMillis(); }
            res.sendJson("{\"ok\":true}"); return;
        }
        if (r == null) { res.sendError(409, "virtuální robot neběží – v simulaci spusť misi robota (jen simulace)"); return; }
        if (p.equals("/api/cmd")) {
            if ("stop".equals(req.q("c", ""))) main.post(new Runnable() { public void run() { r.stop("STOP"); } });
            res.sendJson("{\"ok\":true}"); return;
        }
        if (p.equals("/api/nav")) { nav(req, res, r); return; }
        if (p.equals("/api/slam")) {
            final boolean reset = req.qb("reset"); final String run = req.q("run", "");
            main.post(new Runnable() { public void run() { if (reset) r.slamReset(); if (run.length() > 0) r.slamRun = !"0".equals(run); } });
            res.sendJson("{\"ok\":true" + (req.qb("save") ? ",\"msg\":\"virtuální mapa se neukládá\"" : "") + "}"); return;
        }
        if (p.equals("/api/camera")) { String f = req.q("fps", ""); if (f.length() > 0) try { fps = Math.max(1, Math.min(15, Integer.parseInt(f))); } catch (Exception ignored) { } }
        res.sendJson("{\"ok\":true,\"virtual\":true}");
    }

    private void nav(HttpServer.Request req, HttpServer.Response res, final SimView.VRobot r) throws IOException {
        Runnable a = null; String msg = "ok";
        if (req.qb("stop")) a = new Runnable() { public void run() { r.stop("zastaveno z panelu"); } };
        else if (req.qb("explore") || "automap".equals(req.q("mission", "")) || "mapvacuum".equals(req.q("mission", ""))) a = new Runnable() { public void run() { r.explore(); } };
        else if (req.qb("home")) a = new Runnable() { public void run() { r.home(); } };
        else if (req.q("goto", "").length() > 0) {
            final double[] g = xy(req.q("goto", ""));
            if (g == null) { res.sendError(400, "goto=x,y"); return; }
            a = new Runnable() { public void run() { r.core.goTo(g[0], g[1]); r.task = "na bod"; } };
        } else if (req.q("route", "").length() > 0) {
            final java.util.List<double[]> l = new java.util.ArrayList<double[]>();
            for (String q : req.q("route", "").split(";")) { double[] g = xy(q); if (g != null) l.add(g); }
            final boolean loop = req.qb("loop");
            if (l.isEmpty()) { res.sendError(400, "route=x,y;x,y"); return; }
            a = new Runnable() { public void run() { r.core.follow(l, loop); r.task = loop ? "hlídka" : "trasa přes body"; } };
        } else if (req.q("mission", "").length() > 0) { res.sendError(400, "virtuální robot zatím umí jen mapování (automap), na bod, trasu a domů"); return; }
        if (a == null && (req.query.containsKey("len") || req.query.containsKey("wid") || req.query.containsKey("ovd") || req.query.containsKey("speed") || req.query.containsKey("radius"))) {
            final java.util.Map<String, String> q = new java.util.HashMap<String, String>(req.query);
            a = new Runnable() { public void run() { r.setParams(q); } }; msg = "nastavení podvozku a rychlosti uloženo";
        }
        if (a != null) main.post(a); else msg = "parametry se ve virtuálním modulu nemění";
        res.sendJson("{\"ok\":true,\"msg\":\"" + msg + "\"}");
    }

    private static double[] xy(String s) {
        try { String[] p = s.split(","); return new double[] { Double.parseDouble(p[0].trim()), Double.parseDouble(p[1].trim()) }; } catch (Exception e) { return null; }
    }

    private void events(HttpServer.Response res) throws IOException {
        Map<String, String> h = new HashMap<String, String>(); h.put("Cache-Control", "no-cache");
        res.head(200, "text/event-stream; charset=utf-8", -1, h);
        OutputStream out = res.stream();
        out.write("retry: 2000\n\n".getBytes("UTF-8")); out.flush();
        long seen = -1;
        try {
            while (on) {
                String e;
                synchronized (evLock) { if (evSeq == seen) evLock.wait(1000); if (evSeq == seen) continue; seen = evSeq; e = ev; }
                out.write(("data: " + e + "\n\n").getBytes("UTF-8")); out.flush();
            }
        } catch (InterruptedException ignored) { }
    }

    private void stream(HttpServer.Request req, HttpServer.Response res) throws IOException {
        int f = req.qi("fps", 8); fps = Math.max(1, Math.min(15, f));
        Map<String, String> h = new HashMap<String, String>(); h.put("Cache-Control", "no-cache, no-store"); h.put("Pragma", "no-cache");
        res.head(200, "multipart/x-mixed-replace; boundary=marosframe", -1, h);
        OutputStream out = res.stream();
        streams++;
        long seen = -1;
        try {
            while (on) {
                byte[] j;
                synchronized (camLock) { if (jpegSeq == seen) camLock.wait(2000); if (jpegSeq == seen || jpeg == null) continue; seen = jpegSeq; j = jpeg; }
                out.write(("--marosframe\r\nContent-Type: image/jpeg\r\nContent-Length: " + j.length + "\r\n\r\n").getBytes("US-ASCII"));
                out.write(j); out.write("\r\n".getBytes("US-ASCII")); out.flush();
            }
        } catch (InterruptedException ignored) {
        } finally { streams--; }
    }

    private void snapshot(HttpServer.Response res) throws IOException {
        lastSnapReq = SystemClock.uptimeMillis();
        long t0 = lastSnapReq; byte[] j = jpeg;
        try { synchronized (camLock) { long s0 = jpegSeq; while (jpegSeq == s0 && SystemClock.uptimeMillis() - t0 < 2000) camLock.wait(500); j = jpeg; } } catch (InterruptedException ignored) { }
        if (j == null) { res.sendError(503, "kamera simulace zatím nedala snímek"); return; }
        res.send(200, "image/jpeg", j);
    }
}
