package cz.maros.phonemodule;

import android.content.Context;
import android.media.AudioManager;
import android.media.ToneGenerator;
import android.os.Build;
import android.os.SystemClock;
import android.os.Vibrator;

import org.json.JSONArray;
import org.json.JSONObject;

import cz.maros.phonemodule.http.HttpServer;
import cz.maros.phonemodule.http.HttpServer.Request;
import cz.maros.phonemodule.http.HttpServer.Response;

import java.io.File;
import java.io.IOException;
import java.io.OutputStream;
import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.atomic.AtomicInteger;

/** All HTTP routes of the module. */
public class ApiRouter implements HttpServer.Handler {

    private final ModuleService svc;
    private final Context ctx;
    private byte[] indexHtml;
    private final AtomicInteger streamClients = new AtomicInteger();
    private final AtomicInteger eventClients = new AtomicInteger();
    // poloha operatora (MAROS Mobile / rezim Operator ji posila POST /api/operator)
    private volatile JSONObject operator;
    private volatile long operatorAt;

    public ApiRouter(ModuleService svc) {
        this.svc = svc;
        this.ctx = svc;
    }

    public int getStreamClients() { return streamClients.get(); }
    public int getEventClients() { return eventClients.get(); }

    public void handle(Request req, Response res) throws IOException {
        String p = req.path;
        boolean post = "POST".equals(req.method);
        if (!NetInfo.isLocal(req.remote) && !remoteOk(req, res)) return;     // ZeroTier / VPN / jina sit: heslo
        try {
            if (p.equals("/") || p.equals("/index.html")) { index(res); return; }
            if (p.equals("/stream") || p.equals("/stream.mjpg")) { stream(req, res); return; }
            if (p.equals("/snapshot.jpg") || p.equals("/snapshot")) { snapshot(res); return; }
            if (p.equals("/dl")) { download(req, res); return; }
            if (p.equals("/tiles")) { tileGet(req, res); return; }
            if (p.equals("/api/track") && !post) { res.sendJson(svc.track.json().toString()); return; }
            if (p.equals("/api/tiles")) { res.sendJson(svc.tiles.statsJson().toString()); return; }
            if (p.equals("/api/cameras")) { cameras(res); return; }
            if (p.equals("/api/login")) { res.sendJson("{\"ok\":true,\"local\":" + NetInfo.isLocal(req.remote) + "}"); return; }
            if (p.equals("/api/net")) { net(req, res, post); return; }
            if (p.equals("/api/slam") && !post) { res.sendJson(slamJson().toString()); return; }
            if (p.equals("/api/slam/keys") && !post) { res.sendJson(new JSONObject().put("keys", svc.slam.keysJson()).toString()); return; }
            if (p.equals("/api/slam/versions") && !post) { res.sendJson(new JSONObject().put("versions", svc.slam.versions()).put("dir", "MAROS/slam").toString()); return; }
            if (p.equals("/api/slam/grid") && !post) {      // naucena mapa jako NavMap (prevzeti do pripravene mapy) + klice
                NavMap g = svc.slam.grid();
                JSONObject o = new JSONObject();
                o.put("map", g == null ? JSONObject.NULL : g.encode());
                o.put("keys", svc.slam.keysJson());
                res.sendJson(o.toString());
                return;
            }
            if (p.equals("/api/nav") && !post) { res.sendJson(svc.nav.json().toString()); return; }
            if (p.equals("/api/route")) { route(req, res, post); return; }
            if (p.equals("/api/gnss/nodes")) { res.sendJson(svc.gnodes.json(svc.gnodes.now()).toString()); return; }
            if (p.equals("/api/lidar/source")) {    // GET i POST, src=auto|bridge|drone: ze ktereho lidaru bere SLAM a navigace skeny
                String v = req.q("src", "auto");
                svc.lidar.setPreferred("bridge".equals(v) ? 0 : "drone".equals(v) ? 1 : -1);
                JSONObject li = svc.lidar.info();
                res.sendJson(li != null ? li.toString() : "{\"prefer\":" + svc.lidar.preferred() + "}");
                return;
            }
            if (p.equals("/api/navsens")) { res.sendJson("{\"nav\":" + svc.gnodes.navJson(svc.gnodes.now()).toString() + "}"); return; }   // strop, lidar, MTF-01P dronu (10x za s)
            if (p.equals("/api/gnss/agnss")) { agnss(req, res, post); return; }
            if (p.equals("/api/gnss/eph")) { ephApi(req, res, post); return; }
            if (p.equals("/api/gnss/cmd")) { if (!post) { res.sendError(405, "use POST"); return; } gnssCmd(req, res); return; }
            if (p.equals("/api/gnss")) { svc.sensors.touch(); res.sendJson(svc.sensors.gnssJson().toString()); return; }
            if (p.equals("/api/slam/grid")) { res.sendJson(svc.slam.gridJson(req.qf("cs", 0.1f)).toString()); return; }   // mřížka mapy (0/1/2) pro simulaci
            if (p.equals("/api/slam/map.png")) {
                Map<String, String> hh = new HashMap<String, String>();
                hh.put("Cache-Control", "no-store");
                res.send(200, "image/png", svc.slam.png(req.qb("learned")), hh);     // learned=1: jen naucena mapa na pruhlednem pozadi
                return;
            }
            if (p.equals("/api/d800")) {             // novy D800 SLAM: stav + prepinani rezimu (GET stav, POST ?mode=hector|toolbox|cartographer)
                D800Slam s = svc.d800slam;
                if (post) { String md = req.q("mode", "");
                    if ("hector".equalsIgnoreCase(md)) s.mode = D800Slam.Mode.HECTOR;
                    else if ("toolbox".equalsIgnoreCase(md) || "slam_toolbox".equalsIgnoreCase(md)) s.mode = D800Slam.Mode.SLAM_TOOLBOX;
                    else if ("cartographer".equalsIgnoreCase(md)) s.mode = D800Slam.Mode.CARTOGRAPHER;
                    if (req.qb("reset")) s.reset();
                }
                double[] ps = s.pose();
                JSONObject o = new JSONObject();
                o.put("mode", s.mode.name()).put("x", ps[0]).put("y", ps[1]).put("th", Math.toDegrees(ps[2]))
                 .put("scans", s.scans).put("keyframes", s.keyframeCount()).put("loops", s.loops).put("res", s.res)
                 .put("hz", Math.round(svc.d800.hz() * 10) / 10.0).put("rxHz", Math.round(svc.d800.rxHz() * 10) / 10.0).put("cover", Math.round(svc.d800.cover())).put("lost", svc.d800.lost()).put("ageMs", svc.d800.ageMs());
                res.sendJson(o.toString());
                return;
            }
            if (p.equals("/api/d800/map.png")) {
                Map<String, String> hh = new HashMap<String, String>(); hh.put("Cache-Control", "no-store");
                res.send(200, "image/png", d800Png(svc.d800slam), hh);
                return;
            }
            if (p.equals("/api/chassis")) {          // jen stav podvozku (panel Podvozek, ~5 Hz)
                JSONObject ch = svc.udp.chassis();
                res.sendJson(ch != null ? ch.toString() : "{}");
                return;
            }
            if (p.equals("/api/diag")) { res.sendJson(svc.nav.diagJson().toString()); return; }   // panel Diagnostika: hodnoceni mereni
            if (p.equals("/api/status")) { svc.sensors.touch(); res.sendJson(status().toString()); return; }
            if (p.equals("/api/events")) { events(res); return; }
            if (p.equals("/api/roots")) { res.sendJson(svc.files.rootsJson().toString()); return; }
            if (p.equals("/api/list")) { list(req, res); return; }
            if (p.equals("/api/lidar3d") && !post) { res.sendJson(svc.lidar3d.json(SystemClock.uptimeMillis()).toString()); return; }
            if (p.equals("/api/lidar3d/points")) {   // since=index&max=: binarni body (viz Lidar3D.points)
                Map<String, String> hh = new HashMap<String, String>(); hh.put("Cache-Control", "no-store");
                res.send(200, "application/octet-stream", svc.lidar3d.points(req.qi("since", 0), Math.max(1, Math.min(60000, req.qi("max", 30000)))), hh);
                return;
            }
            if (p.equals("/api/lidar3d/ply")) { res.send(200, "application/octet-stream", svc.lidar3d.ply()); return; }
            if (p.equals("/api/guard")) { res.sendJson(svc.nav.guardJson().toString()); return; }   // stav pojistek a polohy (panel MAROS ve webu zařízení)
            if (p.equals("/api/devices")) { res.sendJson(devicesJson().toString()); return; }    // všechna zařízení projektu, která modul vidí (s odkazy na jejich web)
            if (p.equals("/api/fence")) {                   // GET i POST – hranice oblasti: GET zóny + stav; POST JSON {"enabled","margin","zones":[{"name","allow","pts":[[lat,lon],..]}]}; POST ?enable=0|1
                if (post) {
                    String en = req.q("enable", null);
                    if (en != null) svc.fence.enabled = "1".equals(en) || "true".equals(en);
                    else svc.fence.set(new JSONObject(req.readBodyString(1024 * 1024)));
                    svc.fenceSave();
                }
                res.sendJson(svc.fence.json().put("status", svc.fence.status()).toString());
                return;
            }
            if (p.equals("/api/fusion")) {                  // GET i POST – fúze polohy RTK + PMW3901 + SLAM; POST height=&rot=&mirror=&minQ=&scale=
                if (post) svc.nav.fusionSet(req.query);
                res.sendJson(svc.nav.fusionJson().toString());
                return;
            }
            if (p.equals("/api/teach")) {                   // ?route=název -> body trasy (SLAM x, y, kurz, GPS) a průjezdy; bez route seznam tras
                String rn = req.q("route", null);
                if (rn == null) { JSONArray l = new JSONArray(); for (String n : svc.nav.teach.list()) l.put(n); JSONArray pl = new JSONArray(); for (String n : svc.nav.teach.places()) pl.put(n); res.sendJson(new JSONObject().put("routes", l).put("places", pl).toString()); return; }
                TeachRepeat.Route r = svc.nav.teach.load(rn);
                if (r == null && new java.io.File(svc.nav.teach.dir(rn), "runs").isDirectory()) { r = new TeachRepeat.Route(); r.name = rn; }   // místo jen se skeny (z ruky)
                if (r == null) { res.sendError(404, "trasa neexistuje"); return; }
                JSONArray pa = new JSONArray();
                for (TeachRepeat.Pt q : r.pts) { JSONArray a2 = new JSONArray().put(Math.round(q.x * 1000) / 1000.0).put(Math.round(q.y * 1000) / 1000.0).put(Math.round(q.th)); a2.put(Double.isNaN(q.lat) ? JSONObject.NULL : (Object) q.lat).put(Double.isNaN(q.lon) ? JSONObject.NULL : (Object) q.lon).put(q.mark == null ? "" : q.mark); pa.put(a2); }
                JSONArray runs = new JSONArray(); java.io.File[] rs = new java.io.File(svc.nav.teach.dir(rn), "runs").listFiles();
                if (rs != null) { java.util.Arrays.sort(rs); for (java.io.File d : rs) { java.io.File sm = new java.io.File(d, "summary.txt"); String txt = ""; try { if (sm.isFile()) txt = new String(CloudDiff.readFile(sm), "UTF-8"); } catch (Exception ignored) { }
                    runs.put(new JSONObject().put("run", d.getName()).put("summary", txt).put("changes", new java.io.File(d, "changes.ply").isFile())); } }
                res.sendJson(new JSONObject().put("name", r.name).put("gpsOnly", "gps".equals(r.map)).put("geo", TeachRepeat.hasGeo(r)).put("lenM", Math.round(r.length() * 10) / 10.0).put("pts", pa).put("runs", runs).toString());
                return;
            }
            if (p.equals("/api/teach/upload") && post) {   // naplánovaná trasa z telefonu: {"name":..,"frame":"geo"|"slam","pts":[[lat,lon,"značka"],..]}
                JSONObject b = new JSONObject(req.readBodyString(2 * 1024 * 1024));
                JSONArray pa = b.optJSONArray("pts"); if (pa == null || pa.length() < 2) { res.sendError(400, "trasa potřebuje aspoň 2 body"); return; }
                boolean geo = !"slam".equals(b.optString("frame", "geo"));
                JSONObject g = slamGeo();
                boolean gpsOnly = geo && g == null;          // bez georeference SLAM: trasa jen zeměpisná – pojede podle RTK / fúze (RC auto bez lidaru, jeden D800)
                java.util.List<double[]> xy = new java.util.ArrayList<double[]>(), ll = new java.util.ArrayList<double[]>(); java.util.List<String> mk = new java.util.ArrayList<String>();
                for (int i = 0; i < pa.length(); i++) {
                    JSONArray q = pa.getJSONArray(i);
                    if (gpsOnly) { double la = q.getDouble(0), lo = q.getDouble(1); JSONArray q0 = pa.getJSONArray(0); xy.add(TeachRepeat.geoToLocal(la, lo, q0.getDouble(0), q0.getDouble(1))); ll.add(new double[] { la, lo }); }
                    else if (geo) { double la = q.getDouble(0), lo = q.getDouble(1); xy.add(TeachRepeat.geoToSlam(la, lo, g.getDouble("x0"), g.getDouble("y0"), g.getDouble("lat"), g.getDouble("lon"), g.getDouble("rot"))); ll.add(new double[] { la, lo }); }
                    else xy.add(new double[] { q.getDouble(0), q.getDouble(1) });
                    mk.add(q.length() > 2 ? q.optString(2, "") : "");
                }
                TeachRepeat.Route r = TeachRepeat.planned(b.optString("name", "trasa"), xy, geo ? ll : null, mk, System.currentTimeMillis());
                if (gpsOnly) r.map = "gps";
                svc.nav.teach.save(r);
                res.sendJson(new JSONObject().put("ok", true).put("gpsOnly", gpsOnly).put("name", r.name).put("lenM", Math.round(r.length() * 10) / 10.0).put("pts", r.pts.size()).toString());
                return;
            }
            if (p.equals("/api/teach/delete") && post) { boolean ok = svc.nav.teach.delete(req.q("route", "")); res.sendJson(new JSONObject().put("ok", ok).toString()); return; }
            if (p.equals("/api/teach/scan") && post) {    // sken z ruky (3D lidar) jako průjezd místa / trasy: name=místo; porovná s minulým skenem
                Lidar3D l = svc.lidar3d; if (l == null || l.count() == 0) { res.sendError(409, "3D lidar zatím nemá body"); return; }
                final float[] xyz = l.snapshot(); String nm = req.q("name", "sken");
                String stamp = new java.text.SimpleDateFormat("yyyyMMdd-HHmmss", java.util.Locale.US).format(new java.util.Date());
                String sum = CloudDiff.saveRun(svc.nav.teach.dir(nm), stamp, xyz, xyz.length / 3, "sken z ruky");
                if (req.qb("reset")) l.reset();
                res.sendJson(new JSONObject().put("ok", true).put("summary", sum).toString());
                return;
            }
            if (p.equals("/api/drivelog")) {                // černá skříňka: seznam záznamů jízd, ?name= stažení, POST enable=0|1
                if (post && req.q("enable", null) != null) svc.nav.log.enabled = req.qb("enable");
                String nm = req.q("name", null);
                if (nm != null) { java.io.File f = svc.nav.log.file(nm); if (f == null) { res.sendError(404, "záznam není"); return; } res.send(200, "application/x-ndjson; charset=utf-8", CloudDiff.readFile(f)); return; }
                JSONArray a = new JSONArray(); for (String[] e : svc.nav.log.list()) a.put(new JSONObject().put("name", e[0]).put("size", Long.parseLong(e[1])));
                res.sendJson(new JSONObject().put("logs", a).put("current", svc.nav.log.current()).put("enabled", svc.nav.log.enabled).toString());
                return;
            }
            if (p.equals("/api/teach/ply")) {               // ?route=&run=&what=cloud|changes
                java.io.File f = new java.io.File(new java.io.File(new java.io.File(svc.nav.teach.dir(req.q("route", "")), "runs"), req.q("run", "").replaceAll("[^0-9A-Za-z_-]", "")), "changes".equals(req.q("what", "cloud")) ? "changes.ply" : "cloud.ply");
                if (!f.isFile()) { res.sendError(404, "není"); return; }
                res.send(200, "application/octet-stream", CloudDiff.readFile(f));
                return;
            }
            if (p.equals("/api/lidar")) {
                JSONObject l = svc.lidar.scan("1".equals(req.q("all", "")));
                if (l == null) res.sendError(404, "zadny sken z LiDAR Bridge (lidar_wifi_enabled v lidarbridge.yaml, stejna Wi-Fi)");
                else res.sendJson(l.toString());
                return;
            }
            if (p.equals("/api/photos")) { res.sendJson(svc.files.photos().toString()); return; }
            if (p.equals("/api/thumb")) { thumb(req, res); return; }

            if (p.startsWith("/api/") && !post) { res.sendError(405, "use POST"); return; }

            if (p.equals("/api/lidar3d")) {          // POST: konfigurace (Lidar3D.KEYS), run=1/0, reset=1
                Lidar3D l3 = svc.lidar3d;
                for (String k : Lidar3D.KEYS) l3.configure(k, req.q(k, null));
                if (req.qb("reset")) l3.reset();
                if (req.query.containsKey("run")) {
                    l3.running = req.qb("run");
                    if (l3.running && l3.lidars == 2) svc.lidar.setPreferred(1 - l3.scanSrc);   // SLAM jen z vodorovneho lidaru
                }
                res.sendJson(l3.json(SystemClock.uptimeMillis()).toString());
                return;
            }
            if (p.equals("/api/camera")) { camera(req, res); return; }
            if (p.equals("/api/photo")) { photo(res); return; }
            if (p.equals("/api/phone")) { phone(req, res); return; }
            if (p.equals("/api/drive")) {
                svc.nav.manual();                    // rucni rizeni ma vzdy prednost pred autonomii
                svc.udp.drive(req.qf("x", 0), req.qf("y", 0));
                res.sendJson("{\"ok\":true}");
                return;
            }
            if (p.equals("/api/drive/hdg")) {       // h=kurz [deg] | rel=zmena kurzu vuci soucasnemu [deg]; p=vykon -1..1 (0 = jen natocit); opakovat po < 600 ms
                if (req.query.containsKey("rel")) {   // vizualni jizda / navigace: podvozek vede smer svym IMU (i bez kompasu)
                    double ch = svc.udp.chassisHeading();
                    if (Double.isNaN(ch)) { res.sendError(409, "podvozek nehlásí kurz z IMU"); return; }
                    int age = req.qi("age", 0);                // odchylka zmerena ze snimku starého age ms: pricist ke kurzu podvozku v tom okamziku
                    if (age > 0 && age < 2000) { double c0 = svc.udp.chassisHeadingAt(android.os.SystemClock.uptimeMillis() - age); if (!Double.isNaN(c0)) ch = c0; }
                    svc.nav.manual();
                    svc.udp.heading((float) (ch + req.qf("rel", 0)), req.qf("p", 0), true);
                    res.sendJson("{\"ok\":true,\"hdg\":" + Math.round(ch * 10) / 10.0 + "}");
                    return;
                }
                if (!req.query.containsKey("h")) { res.sendError(400, "h"); return; }
                svc.nav.manual();
                svc.udp.heading(req.qf("h", 0), req.qf("p", 0));
                res.sendJson("{\"ok\":true}");
                return;
            }
            if (p.equals("/api/drive/hold")) {      // on=1/0: drzeni smeru z IMU v podvozku
                if (!post) { res.sendError(405, "use POST"); return; }
                svc.udp.hold(req.qb("on"));
                res.sendJson("{\"ok\":true}");
                return;
            }
            if (p.equals("/api/chassis/odo")) {      // POST: vynulovat odometrii
                if (!post) { res.sendError(405, "use POST"); return; }
                svc.udp.odoReset(); res.sendJson("{\"ok\":true}"); return;
            }
            if (p.equals("/api/chassis/dcfg")) {     // POST mode, vmax, acc, dec, dia, slots, track, kp, ki: nastaveni jizdy (podvozek kontroluje rozsahy)
                if (!post) { res.sendError(405, "use POST"); return; }
                java.util.Map<String, String> kv = new java.util.LinkedHashMap<String, String>();
                for (String k : new String[] { "mode", "vmax", "acc", "dec", "dia", "slots", "track", "kp", "ki", "ppm", "ohdg" }) { String v = req.q(k, ""); if (v.length() > 0) kv.put(k, v); }
                if (kv.isEmpty()) { res.sendError(400, "no params"); return; }
                svc.udp.driveCfg(kv); res.sendJson("{\"ok\":true}"); return;
            }
            if (p.equals("/api/diag/apply")) {        // POST k=ppm|track: pouzit navrzenou korekci z diagnostiky
                String k = req.q("k", "");
                if (!k.equals("ppm") && !k.equals("track")) { res.sendError(400, "k=ppm|track"); return; }
                String r = svc.nav.diagApply(k);
                if (r == null) { res.sendError(409, "korekce neni k dispozici (malo duveryhodnych mereni)"); return; }
                res.sendJson("{\"ok\":true,\"applied\":\"" + r + "\"}"); return;
            }
            if (p.equals("/api/diag/reset")) { svc.nav.diag.reset(); res.sendJson("{\"ok\":true}"); return; }
            if (p.equals("/api/chassis/profile")) {   // POST p=0..4: profil podvozku (Robzone, RC Loader, Small vacuum, Roomba, RC car) - podvozek se restartuje
                if (!post) { res.sendError(405, "use POST"); return; }
                int pr = (int) req.qf("p", -1);
                if (pr < 0 || pr > 6) { res.sendError(400, "p=0..6"); return; }
                svc.nav.stop("zmena profilu"); svc.udp.chassisProfile(pr); res.sendJson("{\"ok\":true}"); return;
            }
            if (p.equals("/api/chassis/car")) {       // POST wb, smax, trim, sinv, umin, umax, leg, esc, kh: geometrie RC auta
                if (!post) { res.sendError(405, "use POST"); return; }
                java.util.Map<String, String> kv = new java.util.LinkedHashMap<String, String>();
                for (String k : new String[] { "wb", "smax", "trim", "sinv", "umin", "umax", "leg", "esc", "kh", "wbl", "wbr", "tau", "kd", "spow" }) { float v = req.qf(k, Float.NaN); if (!Float.isNaN(v)) kv.put(k, String.format(java.util.Locale.US, "%.2f", v)); }
                if (kv.isEmpty()) { res.sendError(400, "zadny parametr"); return; }
                svc.udp.carGeo(kv); res.sendJson("{\"ok\":true}"); return;
            }
            if (p.equals("/api/chassis/roomba")) {    // POST m=1 Safe | 2 Full | 3 dokovat
                if (!post) { res.sendError(405, "use POST"); return; }
                int m = (int) req.qf("m", 0);
                if (m < 1 || m > 3) { res.sendError(400, "m=1..3"); return; }
                if (m == 3) svc.nav.stop("dokovani");
                svc.udp.roomba(m); res.sendJson("{\"ok\":true}"); return;
            }
            if (p.equals("/api/chassis/circle")) {    // POST r=mm, dir=1|-1, turn=deg: RC auto - kruh na plny rejd (kalibrace rozvoru)
                if (!post) { res.sendError(405, "use POST"); return; }
                double r = req.qf("r", 0), dir = req.qf("dir", 1) >= 0 ? 1 : -1, tn = req.qf("turn", 360);
                if (r < 100 || r > 5000 || tn < 30 || tn > 720) { res.sendError(400, "r=100..5000 mm, turn=30..720"); return; }
                svc.nav.stop("kalibrace kruhem");
                double len = 2 * Math.PI * r * tn / 360.0; int n = (int) Math.ceil(tn / 90.0); double[] b = new double[n * 3];
                for (int i = 0; i < n; i++) { b[i * 3] = len / n; b[i * 3 + 1] = dir * tn / n; b[i * 3 + 2] = -0.4; }
                int id = svc.udp.path(0, b, n, true); res.sendJson("{\"ok\":true,\"id\":" + id + "}"); return;
            }
            if (p.equals("/api/chassis/wtest")) {    // POST w=1 leve | 2 prave | 0 stop, p=-1000..1000 (primo PWM), ms=100..5000: test jednoho kola
                if (!post) { res.sendError(405, "use POST"); return; }
                int w = (int) req.qf("w", -1), pw = (int) req.qf("p", 0), ms = (int) req.qf("ms", 1500);
                if (w < 0 || w > 2 || Math.abs(pw) > 1000 || ms < 100 || ms > 5000) { res.sendError(400, "w=0..2, p=-1000..1000, ms=100..5000"); return; }
                svc.nav.stop("test kola");
                svc.udp.wheelTest(w, pw, ms); res.sendJson("{\"ok\":true}"); return;
            }
            if (p.equals("/api/chassis/move")) {     // POST a=deg (+ po smeru hodin) d=mm (+ vpred) v=mm/s enc=1 (uhel z enkoderu) | abort=1
                if (!post) { res.sendError(405, "use POST"); return; }
                if (req.qb("abort")) { svc.udp.moveAbort(); res.sendJson("{\"ok\":true}"); return; }
                double a = req.qf("a", 0), d = req.qf("d", 0), v = req.qf("v", 0);
                if (Math.abs(a) > 3600 || Math.abs(d) > 50000 || v < 0 || v > 3000 || (a == 0 && d == 0)) { res.sendError(400, "a=-3600..3600, d=-50000..50000 mm, v=0..3000"); return; }
                svc.nav.stop("ruční pohyb na pozici");
                int id = svc.udp.move(a, d, v, req.qb("enc"));
                res.sendJson("{\"ok\":true,\"id\":" + id + "}");
                return;
            }
            if (p.equals("/api/chassis/tune")) {    // op=1 start kalibrace otaceni podvozku, 0 prerusit, 2 smazat (zpet na YAML)
                if (!post) { res.sendError(405, "use POST"); return; }
                int op = req.qi("op", -1);
                if (op < 0 || op > 4) { res.sendError(400, "op=0..4"); return; }
                if (op == 1 || op == 3) svc.nav.stop(op == 1 ? "kalibrace otáčení podvozku" : "autotune jízdy podvozku");
                svc.udp.tune(op);
                res.sendJson("{\"ok\":true}");
                return;
            }
            if (p.equals("/api/chassis/imu")) {     // op=1..10 (chassis_imu.h): kalibrace kompasu, nula gyra, orientace (panel IMU)
                if (!post) { res.sendError(405, "use POST"); return; }
                int op = req.qi("op", 0);
                if (op < 1 || op > 13) { res.sendError(400, "op=1..13"); return; }
                if (op == 13) {                     // sever z mapy: robot stoji na bodu synchronizace nosem na azimut h
                    double hh; try { hh = Double.parseDouble(req.q("h", "x")); } catch (Exception e) { res.sendError(400, "op=13 potřebuje h=azimut 0..360"); return; }
                    svc.udp.imuHdg(hh);
                } else svc.udp.imu(op);
                res.sendJson("{\"ok\":true}");
                return;
            }
            if (p.equals("/api/imu/zero")) {        // nulovani naklonu telefonu modulu (zero=1 nastavit, clear=1 zrusit)
                if (!post) { res.sendError(405, "use POST"); return; }
                if (req.qb("clear")) svc.sensors.clearZero(); else svc.sensors.zeroNow();
                res.sendJson(svc.sensors.imuJson().toString());
                return;
            }
            if (p.equals("/api/head")) { head(req, res); return; }
            if (p.equals("/api/operator")) { operator(req, res); return; }
            if (p.equals("/api/cmd")) { if ("stop".equals(req.q("c", ""))) svc.nav.stop("STOP"); svc.udp.command(req.q("c", "")); res.sendJson("{\"ok\":true}"); return; }
            if (p.equals("/api/tile")) { tilePut(req, res); return; }
            if (p.equals("/api/slam/version")) {  // save=jmeno (telo JSON = extra od operatora) | load=jmeno | delete=jmeno
                String sv = req.q("save", null), ld = req.q("load", null), dl = req.q("delete", null);
                JSONObject o = new JSONObject();
                if (sv != null) {
                    String body = req.contentLength > 0 ? req.readBodyString(8 * 1024 * 1024) : "";
                    o.put("saved", svc.slam.saveVersion(sv, body.length() > 1 ? new JSONObject(body) : null));
                }
                if (ld != null) { svc.nav.stop("načtena jiná verze mapy"); o.put("loaded", svc.slam.loadVersion(ld)); }
                if (dl != null) o.put("deleted", svc.slam.deleteVersion(dl));
                o.put("versions", svc.slam.versions());
                res.sendJson(o.toString());
                return;
            }
            if (p.equals("/api/slam/geo")) {    // GET = georeference SLAM↔lat/lon; POST tělo JSON {x0,y0,lat,lon,rot,...} | clear=1
                if (post && req.qb("clear")) rprefs().edit().remove("slamGeo").commit();
                else if (post) { JSONObject b = new JSONObject(req.readBodyString(64 * 1024)); b.put("at", System.currentTimeMillis()); rprefs().edit().putString("slamGeo", b.toString()).commit(); }
                res.sendJson(new JSONObject().put("geo", slamGeo() == null ? JSONObject.NULL : slamGeo()).toString());
                return;
            }
            if (p.equals("/api/slam/prior")) {  // telo JSON: {map: NavMap.encode(), mode: loc|map, pose: [x,y,kurz,presnost], home: [x,y], name} | clear=1
                if (req.qb("clear")) { svc.nav.stop("připravená mapa odebrána"); svc.slam.clearPrior(); res.sendJson(slamJson().toString()); return; }
                JSONObject b = new JSONObject(req.readBodyString(6 * 1024 * 1024));
                NavMap m = NavMap.decode(b.getString("map"));
                org.json.JSONArray ps = b.optJSONArray("pose"), hm = b.optJSONArray("home");
                double[] pose = ps == null ? null : new double[] { ps.optDouble(0, 0), ps.optDouble(1, 0), ps.optDouble(2, Double.NaN), ps.optDouble(3, 30) };
                svc.nav.stop("nová připravená mapa");
                svc.slam.setPrior(m, b.optString("mode", "loc"), pose, hm == null ? 0 : hm.optDouble(0, 0), hm == null ? 0 : hm.optDouble(1, 0), b.optString("name", ""));
                res.sendJson(slamJson().toString());
                return;
            }
            if (p.equals("/api/nav")) {         // goto=x,y | explore=1 | stop=1 | route=x,y;x,y&loop=1&name= | home=1 | parametry (radius, margin, speed, ...)
                svc.nav.set(req.query);
                if (req.qb("stop")) svc.nav.stop("zastaveno z GUI");
                if (req.qb("explore")) svc.nav.explore();
                if (req.qb("home")) svc.nav.home();
                String rt = req.q("route", null);
                if (rt != null) {
                    java.util.List<double[]> pts = new java.util.ArrayList<double[]>();
                    try { for (String pt : rt.split(";")) { if (pt.trim().length() == 0) continue; String[] xy = pt.split(","); pts.add(new double[] { Double.parseDouble(xy[0]), Double.parseDouble(xy[1]) }); } }
                    catch (Exception e) { res.sendError(400, "route=x,y;x,y… v metrech SLAM mapy"); return; }
                    if (pts.isEmpty()) { res.sendError(400, "prázdná trasa"); return; }
                    svc.nav.route(pts, req.qb("loop"), req.q("name", ""));
                }
                String err = null;
                String rec = req.q("rec", null);                   // záznamník trasy: rec=start&name= | rec=stop | rec=mark&kind=
                if ("start".equals(rec)) err = svc.nav.recStart(req.q("name", "trasa"));
                else if ("stop".equals(rec)) err = svc.nav.recStop();
                else if ("mark".equals(rec)) err = svc.nav.recMark(req.q("kind", "mereni"));
                String rpt = req.q("repeat", null);                // repeat=název&from=near|start&scan=1
                if (rpt != null) err = svc.nav.repeat(rpt, "near".equals(req.q("from", "start")), req.qb("scan"), req.q("by", "auto"));
                String ms = req.q("mission", null);                // automap | vacuum | mapvacuum | mow | JSON pole kroku
                if (ms != null) {
                    try {
                        JSONArray st = ms.trim().startsWith("[") ? new JSONArray(ms) : Navigator.preset(ms, svc.nav.vacW, svc.nav.mowW, svc.nav.overlap);
                        if (st == null) { res.sendError(400, "mission=automap|vacuum|mapvacuum|mow|[kroky]"); return; }
                        if (req.query.containsKey("around") && !ms.trim().startsWith("[")) {      // jen okoli robota (sirka x vyska m)
                            String[] wh = req.q("around", "4,4").split(",");
                            for (int i = 0; i < st.length(); i++) if ("cover".equals(st.getJSONObject(i).optString("do")))
                                st.getJSONObject(i).put("around", new JSONArray().put(Double.parseDouble(wh[0])).put(Double.parseDouble(wh.length > 1 ? wh[1] : wh[0])));
                        }
                        err = svc.nav.mission(req.q("name", ms.trim().startsWith("[") ? "mise" : ms), st);
                    } catch (Exception e) { res.sendError(400, "mise: " + e.getMessage()); return; }
                }
                String cv = req.q("cover", null);                  // vacuum | mow (&zone=x,y;x,y…&width=&overlap=&angle=&edges=1)
                if (cv != null) {
                    double[] zone = null;
                    String zs = req.q("zone", null);
                    try {
                        if (zs != null && zs.length() > 0) { String[] pt = zs.split(";"); zone = new double[pt.length * 2]; for (int i = 0; i < pt.length; i++) { String[] xy = pt[i].split(","); zone[i * 2] = Double.parseDouble(xy[0]); zone[i * 2 + 1] = Double.parseDouble(xy[1]); } }
                        boolean mow = "mow".equals(cv);
                        err = svc.nav.cover(mow ? "mow" : "vacuum", zone, req.qf("width", (float) (mow ? svc.nav.mowW : svc.nav.vacW)), req.qf("overlap", (float) svc.nav.overlap),
                                req.query.containsKey("angle") ? req.qf("angle", 0) : Double.NaN, req.qb("edges"));
                    } catch (Exception e) { res.sendError(400, "cover: " + e.getMessage()); return; }
                }
                if (err != null) { JSONObject o = slamJson(); o.put("error", err); res.sendJson(o.toString()); return; }
                String gt = req.q("goto", null);
                if (gt != null) {
                    String[] xy = gt.split(",");
                    try { svc.nav.goTo(Double.parseDouble(xy[0]), Double.parseDouble(xy[1])); }
                    catch (Exception e) { res.sendError(400, "goto=x,y v metrech SLAM mapy"); return; }
                }
                res.sendJson(slamJson().toString());
                return;
            }
            if (p.equals("/api/slam")) {        // run=1/0, reset=1, save=1
                if (req.query.containsKey("run")) svc.slam.setRunning(req.qb("run"));
                if (req.qb("defaults")) svc.slam.defaults();
                svc.slam.set(req.query);                 // pokrocile parametry (heading, thRange, tRange, accept, res, ...)
                if (req.qb("reset")) { svc.nav.stop("nová mapa"); svc.slam.reset(); }
                if (req.query.containsKey("mapMode")) svc.slam.setMapMode(req.q("mapMode", "map"));     // loc | map
                if (req.query.containsKey("keyMode")) svc.slam.setKeyMode(req.q("keyMode", "cont"));    // cont | auto | manual
                if (req.qb("key")) svc.slam.requestKey();
                if (req.query.containsKey("voF")) { svc.slam.addVo(req.qf("voF", 0), req.qf("voR", 0), req.qf("voTh", 0), req.qi("voQ", 0)); res.sendJson("{\"ok\":true}"); return; }   // fuze: pohyb z kamery
                if (req.qb("sharpen")) { res.sendJson(new JSONObject().put("removed", svc.slam.sharpen()).toString()); return; }   // zostrit rozmazanou mapu
                if (req.query.containsKey("kfdel")) svc.slam.deleteKey(req.qi("kfdel", -1));
                String pz = req.q("pose", null);                                                       // x,y[,kurz[,presnost st[,rozsah m]]]
                if (pz != null) {
                    String[] q = pz.split(",");
                    try {
                        svc.nav.stop("nová poloha");
                        svc.slam.setPose(Double.parseDouble(q[0]), Double.parseDouble(q[1]), q.length > 2 && q[2].length() > 0 ? Double.parseDouble(q[2]) : Double.NaN,
                                q.length > 3 ? Double.parseDouble(q[3]) : 30, q.length > 4 ? Double.parseDouble(q[4]) : 0.6);
                    } catch (Exception e) { res.sendError(400, "pose=x,y[,kurz[,presnost[,rozsah]]]"); return; }
                }
                String fd = req.q("find", null);                                                       // all | x,y;x,y;… (mistnost v m SLAM)
                if (fd != null) {
                    double[] poly = null;
                    if (!"all".equals(fd)) {
                        String[] pts = fd.split(";");
                        poly = new double[pts.length * 2];
                        try { for (int i = 0; i < pts.length; i++) { String[] xy = pts[i].split(","); poly[i * 2] = Double.parseDouble(xy[0]); poly[i * 2 + 1] = Double.parseDouble(xy[1]); } }
                        catch (Exception e) { res.sendError(400, "find=all | x,y;x,y;…"); return; }
                    }
                    svc.nav.stop("hledám robota");
                    svc.slam.find(poly);
                }
                String saved = null;
                if (req.qb("save")) {
                    try { saved = svc.slam.save(new File(android.os.Environment.getExternalStorageDirectory(), "MAROS/slam")); }
                    catch (Exception e) { res.sendError(500, "uložení: " + e.getMessage()); return; }
                }
                JSONObject o = slamJson();
                try { if (saved != null) o.put("saved", "MAROS/slam/" + saved); } catch (Exception ignored) { }
                res.sendJson(o.toString());
                return;
            }
            if (p.equals("/api/track")) { if (req.qb("clear")) svc.track.clear(); res.sendJson("{\"ok\":true}"); return; }
            if (p.equals("/api/upload")) { upload(req, res); return; }
            if (p.equals("/api/mkdir")) { mkdir(req, res); return; }
            if (p.equals("/api/delete")) { delete(req, res); return; }
            if (p.equals("/api/rename")) { rename(req, res); return; }
            if (p.equals("/api/install")) { install(req, res); return; }
            res.sendError(404, "not found: " + p);
        } catch (IOException e) {
            if (!res.isCommitted()) res.sendError(400, e.getMessage());
        } catch (Exception e) {
            if (!res.isCommitted()) res.sendError(500, String.valueOf(e));
        }
    }

    // ------------------------------------------------------------ GUI

    /** Zařízení projektu viditelná z modulu: podvozek, Pan-Tilt hlava, lidary, uzly GNSS (RTK base, Sensor Huby…). */
    JSONObject devicesJson() throws org.json.JSONException {
        JSONArray a = new JSONArray(); java.util.Map<String, JSONObject> byIp = new java.util.LinkedHashMap<String, JSONObject>();
        a.put(new JSONObject().put("kind", "module").put("name", "Modul telefonu " + svc.version).put("state", "toto webové rozhraní").put("url", "/"));
        try {
            JSONObject ch = svc.udp.chassis(); String ip = svc.udp.chassisIp();
            if (ch != null) dev(byIp, ip, "chassis", ch.optString("dev", ch.optString("name", "Podvozek")), ch.optLong("ageMs", -1) < 2000 ? "spojeno" : "ztraceno", ch.optLong("ageMs", -1));
        } catch (Throwable ignored) { }
        try {
            JSONObject hd = svc.head.status(); String ip = hd == null ? "" : hd.optString("from", "");
            if (ip.length() > 0) dev(byIp, ip, "head", "Pan-Tilt hlava", hd.optLong("ageMs", -1) >= 0 && hd.optLong("ageMs") < 2000 ? "spojeno" : "ztraceno", hd.optLong("ageMs", -1));
        } catch (Throwable ignored) { }
        try {
            JSONObject li = svc.lidar.info(); JSONArray ss = li == null ? null : li.optJSONArray("sources");
            if (ss != null) for (int i = 0; i < ss.length(); i++) { JSONObject q = ss.getJSONObject(i); String ip = q.optString("from", "").replaceAll(":.*", "").replace("/", ""); dev(byIp, ip, "lidar", q.optString("name"), q.optLong("ageMs") < 2000 ? q.optInt("rpm") + " ot./min" : "ztraceno", q.optLong("ageMs")); }
        } catch (Throwable ignored) { }
        try {
            JSONArray gn = svc.gnodes.json(svc.gnodes.now()).optJSONArray("rx");
            if (gn != null) for (int i = 0; i < gn.length(); i++) { JSONObject q = gn.getJSONObject(i); dev(byIp, q.optString("ip", ""), "gnss", q.optString("dev", "uzel GNSS") + (q.optString("chip").length() > 0 ? " (" + q.optString("chip") + ")" : ""), q.optBoolean("fresh") ? "spojeno" : "ztraceno", q.optLong("age")); }
        } catch (Throwable ignored) { }
        for (JSONObject d : byIp.values()) a.put(d);
        return new JSONObject().put("devices", a);
    }
    private static void dev(java.util.Map<String, JSONObject> m, String ip, String kind, String name, String state, long age) throws org.json.JSONException {
        String k = ip == null || ip.length() == 0 ? kind + ":" + name : ip;
        JSONObject d = m.get(k);
        if (d == null) { d = new JSONObject().put("kind", kind).put("name", name).put("state", state); if (age >= 0) d.put("ageMs", age); if (ip != null && ip.length() > 0) d.put("ip", ip).put("url", "http://" + ip + "/"); m.put(k, d); }
        else if (!d.optString("name").contains(name)) d.put("name", d.optString("name") + " · " + name);
    }

    private void index(Response res) throws IOException {
        byte[] b = indexHtml;
        if (b == null) {
            b = FileApi.readAll(ctx.getAssets().open("index.html"));
            indexHtml = b;
        }
        Map<String, String> h = new HashMap<String, String>();
        h.put("Cache-Control", "no-cache");
        res.send(200, "text/html; charset=utf-8", b, h);
    }

    // ------------------------------------------------------------ camera

    private void stream(Request req, Response res) throws IOException {
        int fps = req.qi("fps", svc.cam.getMaxFps());
        if (fps < 1) fps = 1;
        if (fps > 30) fps = 30;
        long minGap = 1000 / fps;
        String boundary = "marosframe";
        Map<String, String> h = new HashMap<String, String>();
        h.put("Cache-Control", "no-cache, no-store");
        h.put("Pragma", "no-cache");
        res.head(200, "multipart/x-mixed-replace; boundary=" + boundary, -1, h);
        OutputStream out = res.stream();
        svc.cam.acquire();
        streamClients.incrementAndGet();
        try {
            long last = 0;
            long lastSent = 0;
            int empty = 0;
            while (svc.isAlive()) {
                long wait = minGap - (SystemClock.uptimeMillis() - lastSent);
                if (wait > 0) Thread.sleep(wait);
                CameraCtl.Jpeg j = svc.cam.nextJpeg(last, 3000);
                if (j == null) {
                    // kamera zatim nedava snimky (startuje / opakuje start): spojeni drzet, vzdat to po ~60 s
                    if (++empty > 20) break;
                    continue;
                }
                empty = 0;
                last = j.seq;
                lastSent = SystemClock.uptimeMillis();
                String hdr = "--" + boundary + "\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + j.data.length + "\r\n\r\n";
                out.write(hdr.getBytes("US-ASCII"));
                out.write(j.data);
                out.write("\r\n".getBytes("US-ASCII"));
                out.flush();
            }
        } catch (InterruptedException ignored) {
        } finally {
            streamClients.decrementAndGet();
            svc.cam.release();
        }
    }

    private void snapshot(Response res) throws IOException {
        svc.cam.acquire();
        try {
            CameraCtl.Jpeg j = svc.cam.nextJpeg(0, 6000);
            if (j == null) { res.sendError(503, "camera not ready"); return; }
            Map<String, String> h = new HashMap<String, String>();
            h.put("Cache-Control", "no-store");
            res.send(200, "image/jpeg", j.data, h);
        } catch (InterruptedException e) {
            res.sendError(503, "interrupted");
        } finally {
            svc.cam.release();
        }
    }

    private void camera(Request req, Response res) throws IOException {
        CameraCtl c = svc.cam;
        String size = req.q("size", null);
        if (size != null) {
            int x = size.indexOf('x');
            if (x > 0) {
                try {
                    c.setSize(Integer.parseInt(size.substring(0, x)), Integer.parseInt(size.substring(x + 1)));
                } catch (NumberFormatException ignored) { }
            }
        }
        if (req.query.containsKey("q")) c.setQuality(req.qi("q", 60));
        if (req.query.containsKey("fps")) c.setMaxFps(req.qi("fps", 15));
        if (req.query.containsKey("torch")) c.setTorch(req.qb("torch"));
        if (req.query.containsKey("zoom")) c.setZoom(req.qi("zoom", 0));
        if (req.query.containsKey("zoomRatio")) {       // pomer (2.5), "native" = bezeztratovy podle senzoru, "1" = bez zoomu
            String z = req.q("zoomRatio", "1");
            try { c.setZoomRatio("native".equals(z) ? c.nativeZoom() : Double.parseDouble(z)); } catch (NumberFormatException ignored) { }
        }
        if (req.query.containsKey("exp")) c.setExposure(req.qi("exp", 0));
        if (req.query.containsKey("focus")) c.setFocusMode(req.q("focus", "auto"));
        if (req.qb("af")) c.focusNow();
        if (req.query.containsKey("select")) c.select(req.q("select", ""));
        try { Thread.sleep(150); } catch (InterruptedException ignored) { }
        try {
            res.sendJson(c.status().toString());
        } catch (Exception e) {
            res.sendError(500, String.valueOf(e));
        }
    }

    // ------------------------------------------------------------ vzdaleny pristup (ZeroTier / VPN)

    private android.content.SharedPreferences rprefs() { return ctx.getSharedPreferences("maros", Context.MODE_PRIVATE); }

    /** Rezim vzdaleneho pristupu: "password" (vychozi: jen s heslem), "open" (bez hesla), "off" (vypnuto). */
    private String remoteMode() { return rprefs().getString("remote.mode", "password"); }

    /** Klient mimo mistni sit: podle rezimu pustit, chtit heslo (cookie maros_key / ?key=) nebo odmitnout. */
    private boolean remoteOk(Request req, Response res) throws IOException {
        String mode = remoteMode();
        if ("open".equals(mode)) return true;
        if ("off".equals(mode)) { res.sendText(403, "Vzdálený přístup je v modulu vypnutý (Stav › Vzdálený přístup, z místní sítě)."); return false; }
        String hash = rprefs().getString("remote.hash", "");
        if (hash.length() == 0) {
            loginPage(res, 403, "Vzdálený přístup potřebuje heslo. Nastav ho v modulu z místní sítě: webové GUI › Stav › Vzdálený přístup.", false);
            return false;
        }
        String key = req.query.get("key");
        if (key != null && NetInfo.hash(key).equals(hash)) {
            res.extraHeader = "Set-Cookie: maros_key=" + hash + "; Path=/; Max-Age=2592000; HttpOnly";
            return true;
        }
        String ck = req.headers.get("cookie");
        if (ck != null && ck.contains("maros_key=" + hash)) return true;
        if (p(req).equals("/") || p(req).equals("/index.html")) loginPage(res, 401, key != null ? "Špatné heslo." : "", true);
        else res.sendError(401, "vzdálený přístup: přihlas se heslem (login)");
        return false;
    }

    private static String p(Request r) { return r.path; }

    private void loginPage(Response res, int code, String msg, boolean form) throws IOException {
        String html = "<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><title>MAROS Phone – přihlášení</title>"
                + "<style>body{font-family:sans-serif;background:#0b0d10;color:#e6e9ec;display:flex;min-height:100vh;align-items:center;justify-content:center;margin:0}"
                + "form,div.b{background:#151a20;padding:24px;border-radius:12px;max-width:340px}input,button{font-size:16px;padding:10px;border-radius:8px;border:1px solid #333;width:100%;box-sizing:border-box;margin-top:10px}"
                + "button{background:#4fc3f7;color:#000;border:0;font-weight:bold}.m{color:#ef9a9a;margin-top:8px}</style></head><body>"
                + (form ? "<form onsubmit=\"location.href='/?key='+encodeURIComponent(document.getElementById('k').value)+location.hash;return false\"><b>MAROS Phone</b> – vzdálený přístup<br>"
                + "<input id=k type=password placeholder='Heslo modulu' autofocus><button>Přihlásit</button>" : "<div class=b><b>MAROS Phone</b> – vzdálený přístup")
                + (msg.length() > 0 ? "<div class=m>" + HttpServer.jsonEscape(msg) + "</div>" : "") + (form ? "</form>" : "</div>") + "</body></html>";
        res.send(code, "text/html; charset=utf-8", html.getBytes("UTF-8"));
    }

    /** GET: rozhrani (Wi-Fi, ZeroTier, VPN...) a nastaveni; POST mode=password|open|off, password=... (prazdne = smazat). */
    private void net(Request req, Response res, boolean post) throws IOException {
        if (post) {
            android.content.SharedPreferences.Editor e = rprefs().edit();
            String m = req.q("mode", null);
            if (m != null && ("password".equals(m) || "open".equals(m) || "off".equals(m))) e.putString("remote.mode", m);
            String pw = req.q("password", null);
            if (pw != null) {
                if (pw.length() == 0) e.remove("remote.hash");
                else if (pw.length() < 6) { res.sendError(400, "heslo aspoň 6 znaků"); return; }
                else e.putString("remote.hash", NetInfo.hash(pw));
            }
            e.commit();
        }
        try {
            JSONObject o = new JSONObject();
            o.put("ifaces", NetInfo.json());
            o.put("vpn", NetInfo.vpnUp());
            o.put("clientLocal", NetInfo.isLocal(req.remote));
            o.put("client", req.remote != null ? req.remote.getHostAddress() : "");
            o.put("mode", remoteMode());
            o.put("hasPassword", rprefs().getString("remote.hash", "").length() > 0);
            o.put("port", ModuleService.HTTP_PORT);
            res.sendJson(o.toString());
        } catch (Exception ex) { res.sendError(500, String.valueOf(ex)); }
    }

    /** SLAM + stav navigace (jeden dotaz pro GUI). */
    /** Vykreslí occupancy grid nového D800 SLAMu do PNG (ořez na obsazenou oblast, bilineární vyhlazení jako vysavačová mapa). */
    private byte[] d800Png(D800Slam slam) {
        D800Slam.Grid g = slam.mapGrid();
        int n = g.n; int minx = n, miny = n, maxx = -1, maxy = -1;
        for (int cy = 0; cy < n; cy++) for (int cx = 0; cx < n; cx++) { float l = g.lo[cy * n + cx]; if (l > 1.5f || l < -1.5f) { if (cx < minx) minx = cx; if (cx > maxx) maxx = cx; if (cy < miny) miny = cy; if (cy > maxy) maxy = cy; } }
        try {
            if (maxx < minx) { android.graphics.Bitmap e = android.graphics.Bitmap.createBitmap(1, 1, android.graphics.Bitmap.Config.ARGB_8888); java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream(); e.compress(android.graphics.Bitmap.CompressFormat.PNG, 100, bo); return bo.toByteArray(); }
            int w = maxx - minx + 1, h = maxy - miny + 1;
            int[] px = new int[w * h];
            for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
                float l = g.lo[(maxy - y) * n + (minx + x)];                 // y dolů = sever nahoru
                int c;
                if (l > 0.5f) { int a = Math.min(255, 150 + (int) (l * 12)); c = (a << 24) | 0x0000E5FF; }   // stěna (azurová)
                else if (l < -0.5f) c = 0xFF1E2A24;                          // volno
                else c = 0xFF12161A;                                         // neznámo
                px[y * w + x] = c;
            }
            android.graphics.Bitmap b = android.graphics.Bitmap.createBitmap(px, w, h, android.graphics.Bitmap.Config.ARGB_8888);
            int big = Math.max(w, h);
            if (big > 0 && big < 700) { int sc = Math.max(1, Math.min(5, 1100 / big)); if (sc > 1) { android.graphics.Bitmap s = android.graphics.Bitmap.createScaledBitmap(b, w * sc, h * sc, true); b.recycle(); b = s; } }
            java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream(); b.compress(android.graphics.Bitmap.CompressFormat.PNG, 100, bo); b.recycle();
            return bo.toByteArray();
        } catch (Throwable t) { return new byte[0]; }
    }

    /** Georeference SLAM mapy (z operátorské aplikace, SLAM sync v bodu): null = není. */
    private JSONObject slamGeo() { try { String g = rprefs().getString("slamGeo", null); return g == null ? null : new JSONObject(g); } catch (Exception e) { return null; } }

    private JSONObject slamJson() {
        JSONObject o = svc.slam.json();
        try { o.put("nav", svc.nav.json()); } catch (Exception ignored) { }
        try { JSONObject g = slamGeo(); if (g != null) o.put("geo", g); } catch (Exception ignored) { }
        return o;
    }

    /** Kamery telefonu a vybrana: {cameras: [{key, label, facing, mm, api}], selected}. */
    private void cameras(Response res) throws IOException {
        try {
            JSONObject o = new JSONObject();
            o.put("cameras", svc.cam.cameras());
            o.put("selected", svc.cam.status().optString("camera"));
            res.sendJson(o.toString());
        } catch (Exception e) {
            res.sendError(500, String.valueOf(e));
        }
    }

    private void photo(Response res) throws IOException {
        File f = svc.cam.takePhoto(CameraCtl.photoDir(), 20000);
        JSONObject o = new JSONObject();
        try {
            o.put("ok", true);
            o.put("path", f.getPath());
            o.put("name", f.getName());
            o.put("size", f.length());
        } catch (Exception ignored) { }
        res.sendJson(o.toString());
    }

    // ------------------------------------------------------------ status / events

    JSONObject status() {
        JSONObject o = new JSONObject();
        try {
            o.put("app", "MAROS Phone Module");
            o.put("ver", svc.version);
            o.put("device", Build.MANUFACTURER + " " + Build.MODEL);
            o.put("android", Build.VERSION.RELEASE + " (API " + Build.VERSION.SDK_INT + ")");
            o.put("uptimeS", (SystemClock.uptimeMillis() - svc.startedAt) / 1000);
            o.put("ip", svc.sensors.getIp());
            o.put("port", ModuleService.HTTP_PORT);
            o.put("httpConn", svc.http.getActiveConnections());
            o.put("streams", streamClients.get());
            o.put("udpSent", svc.udp.getSentCommands());
            o.put("chassis", svc.udp.chassis() != null ? svc.udp.chassis() : JSONObject.NULL);
            o.put("battery", svc.sensors.batteryJson());
            o.put("wifi", svc.sensors.wifiJson());
            o.put("cam", svc.cam.status());
            o.put("imu", svc.sensors.imuJson());
            o.put("gps", svc.sensors.gpsJson());
            o.put("sensors", svc.sensors.sensorList());
            o.put("storage", svc.files.rootsJson());
            o.put("net", NetInfo.json());
            o.put("screen", svc.screenMode());
            o.put("tiles", svc.tiles.statsJson());
            o.put("perm", perms());
            o.put("install", InstallReceiver.last);
            o.put("head", svc.head.status());
            o.put("operator", operatorJson() != null ? operatorJson() : JSONObject.NULL);
            JSONObject li = svc.lidar.info();
            o.put("lidar", li != null ? li : JSONObject.NULL);
            Runtime rt = Runtime.getRuntime();
            o.put("heapUsedKB", (rt.totalMemory() - rt.freeMemory()) / 1024);
            o.put("heapMaxKB", rt.maxMemory() / 1024);
        } catch (Exception e) {
            try { o.put("error", String.valueOf(e)); } catch (Exception ignored) { }
        }
        return o;
    }

    /** Server-Sent Events: live IMU/GPS/camera/battery at 10 Hz. */
    private void events(Response res) throws IOException {
        Map<String, String> h = new HashMap<String, String>();
        h.put("Cache-Control", "no-cache");
        res.head(200, "text/event-stream; charset=utf-8", -1, h);
        OutputStream out = res.stream();
        out.write("retry: 2000\n\n".getBytes("UTF-8"));
        out.flush();
        eventClients.incrementAndGet();
        try {
            int n = 0;
            long lidarSent = -1;
            while (svc.isAlive()) {
                svc.sensors.touch();
                JSONObject o = new JSONObject();
                o.put("t", System.currentTimeMillis());
                o.put("imu", svc.sensors.imuJson());
                svc.head.keepAlive();
                if (n % 2 == 0) o.put("head", svc.head.status());
                if (n % 5 == 0) { JSONObject op = operatorJson(); if (op != null) o.put("operator", op); }
                long lc = svc.lidar.counter();
                if (lc != lidarSent && lc > 0) {             // nova otacka LiDARu (max ~5x/s): plny sken
                    JSONObject ls = svc.lidar.scan();
                    if (ls != null) o.put("lidar", ls);
                    lidarSent = lc;
                }
                JSONObject ch = svc.udp.chassis();
                if (ch != null) o.put("chassis", ch);
                if (n % 5 == 0) {
                    try { o.put("guard", svc.nav.guardJson()); } catch (Throwable ignored) { }
                    o.put("gps", svc.sensors.gpsJson());
                    o.put("cam", svc.cam.status());
                    o.put("battery", svc.sensors.batteryJson());
                    o.put("wifi", svc.sensors.wifiJson());
                    o.put("streams", streamClients.get());
                    o.put("ver", svc.version);
                    o.put("perm", perms());
                }
                out.write(("data: " + o.toString() + "\n\n").getBytes("UTF-8"));
                out.flush();
                n++;
                Thread.sleep(100);
            }
        } catch (InterruptedException ignored) {
        } catch (org.json.JSONException ignored) {
        } finally {
            eventClients.decrementAndGet();
        }
    }

    /** What the phone still has to allow (shown as a banner in the GUI). */
    JSONObject perms() {
        JSONObject p = new JSONObject();
        try {
            p.put("camera", Compat.granted(ctx, Compat.P_CAMERA));
            p.put("location", Compat.granted(ctx, Compat.P_FINE) || Compat.granted(ctx, Compat.P_COARSE));
            p.put("files", Compat.allFiles() && (Compat.SDK >= 30 || Compat.granted(ctx, Compat.P_WRITE)));
            p.put("install", Compat.canInstall(ctx));
            p.put("battery", Compat.ignoringBattery(ctx));
        } catch (Exception ignored) { }
        return p;
    }

    // ------------------------------------------------------------ files

    private File need(Request req, String key) throws IOException {
        if (!svc.files.storageAccess()) throw new IOException("V telefonu povol MAROS Phone 'Přístup ke všem souborům'");
        File f = svc.files.resolve(req.q(key, ""));
        if (f == null) throw new IOException("path not allowed");
        if (!f.exists()) throw new IOException("not found: " + f.getPath());
        return f;
    }

    private void list(Request req, Response res) throws Exception {
        if (!svc.files.storageAccess()) { res.sendError(403, "V telefonu povol MAROS Phone 'Přístup ke všem souborům'"); return; }
        File d = svc.files.resolve(req.q("path", ""));
        if (d == null || !d.isDirectory()) { res.sendError(404, "no such directory"); return; }
        res.sendJson(svc.files.list(d).toString());
    }

    private void download(Request req, Response res) throws IOException {
        File f = need(req, "path");
        if (f.isDirectory()) { res.sendError(400, "is a directory"); return; }
        svc.files.download(req, res, f, req.qb("inline"));
    }

    private void thumb(Request req, Response res) throws IOException {
        File f = need(req, "path");
        int s = req.qi("s", 240);
        if (s < 32) s = 32;
        if (s > 1024) s = 1024;
        byte[] b = svc.files.thumbnail(f, s);
        Map<String, String> h = new HashMap<String, String>();
        h.put("Cache-Control", "max-age=3600");
        res.send(200, "image/jpeg", b, h);
    }

    // ------------------------------------------------------------ mapove dlazdice (mezipamet v modulu)

    private void tileGet(Request req, Response res) throws IOException {
        byte[] b = svc.tiles.read(req.q("s", ""), req.qi("z", -1), req.qi("x", -1), req.qi("y", -1));
        if (b == null) { res.sendError(404, "tile not cached"); return; }
        Map<String, String> h = new HashMap<String, String>();
        h.put("Cache-Control", "max-age=2592000");
        res.send(200, TileStore.type(b, b.length), b, h);
    }

    /**
     * Planovana trasa z mapy operatora (RoutePlan JSON): POST ulozi, GET vrati {"ok":true,"route":{...}|null}.
     * Zatim jen uloziste – pripraveno pro rizeni podvozku podle GPS a pro letovy kontroler (mise dronu).
     */
    private void route(Request req, Response res, boolean post) throws IOException {
        File f = new File(svc.getFilesDir(), "route.json");
        if (post) {
            if (req.contentLength <= 0 || req.contentLength > 2000000) { res.sendError(413, "route size"); return; }
            byte[] b = new byte[(int) req.contentLength];
            int off = 0, r;
            while (off < b.length && (r = req.body.read(b, off, b.length - off)) > 0) off += r;
            try { new JSONObject(new String(b, 0, off, "UTF-8")); } catch (Exception e) { res.sendError(400, "bad json"); return; }
            java.io.FileOutputStream o = new java.io.FileOutputStream(f);
            try { o.write(b, 0, off); } finally { o.close(); }
            res.sendJson("{\"ok\":true,\"bytes\":" + off + "}");
            return;
        }
        if (!f.exists()) { res.sendJson("{\"ok\":true,\"route\":null}"); return; }
        byte[] b = new byte[(int) f.length()];
        java.io.DataInputStream in = new java.io.DataInputStream(new java.io.FileInputStream(f));
        try { in.readFully(b); } finally { in.close(); }
        res.sendJson("{\"ok\":true,\"route\":" + new String(b, "UTF-8") + "}");
    }

    private void tilePut(Request req, Response res) throws IOException {
        if (req.contentLength <= 0 || req.contentLength > TileStore.MAX_TILE) { res.sendError(413, "tile size"); return; }
        byte[] b = new byte[(int) req.contentLength];
        int off = 0, r;
        while (off < b.length && (r = req.body.read(b, off, b.length - off)) > 0) off += r;
        boolean ok = off == b.length && svc.tiles.write(req.q("s", ""), req.qi("z", -1), req.qi("x", -1), req.qi("y", -1), b, off);
        res.sendJson("{\"ok\":" + ok + "}");
    }

    private void upload(Request req, Response res) throws IOException {
        File dir = need(req, "dir");
        String name = req.q("name", "");
        if (req.contentLength <= 0) { res.sendError(411, "Content-Length required"); return; }
        File f = svc.files.upload(req, dir, name);
        res.sendJson("{\"ok\":true,\"path\":\"" + HttpServer.jsonEscape(f.getPath()) + "\",\"size\":" + f.length() + "}");
    }

    private void mkdir(Request req, Response res) throws IOException {
        File dir = need(req, "dir");
        svc.files.mkdir(dir, req.q("name", ""));
        res.sendJson("{\"ok\":true}");
    }

    private void delete(Request req, Response res) throws IOException {
        svc.files.delete(need(req, "path"));
        res.sendJson("{\"ok\":true}");
    }

    private void rename(Request req, Response res) throws IOException {
        File t = svc.files.rename(need(req, "path"), req.q("name", ""));
        res.sendJson("{\"ok\":true,\"path\":\"" + HttpServer.jsonEscape(t.getPath()) + "\"}");
    }

    private void install(Request req, Response res) throws IOException {
        File f = need(req, "path");
        svc.wakeScreen(30000);
        svc.files.installApk(f);
        res.sendJson("{\"ok\":true,\"msg\":\"Potvrď instalaci na displeji telefonu\"}");
    }

    // ------------------------------------------------------------ A-GNSS uzlu GNSS

    private void agnss(Request req, Response res, boolean post) throws IOException {
        if (post) {
            try {
                JSONObject s = new JSONObject();
                for (String k : new String[] { "mode", "pos", "eph" }) if (req.query.containsKey(k)) s.put(k, req.q(k, ""));
                if (req.query.containsKey("autonomous")) s.put("autonomous", req.qb("autonomous"));
                if (req.query.containsKey("lat") && req.query.containsKey("lon")) {
                    s.put("lat", Double.parseDouble(req.q("lat", "0"))); s.put("lon", Double.parseDouble(req.q("lon", "0")));
                    s.put("alt", Double.parseDouble(req.q("alt", "0")));
                }
                svc.gnodes.settings(s);
            } catch (Exception e) { res.sendError(400, String.valueOf(e)); return; }
        }
        res.sendJson(svc.gnodes.settingsJson().toString());
    }

    /** Efemeridy z telefonu operatora (NTRIP/TCP): f = ramce RTCM v hex oddelene carkou; GET = stav mezipameti. */
    private void ephApi(Request req, Response res, boolean post) throws IOException {
        int ok = 0;
        if (post) {
            String f = req.q("f", "");
            long t = System.currentTimeMillis();
            for (String h : f.split(",")) {
                h = h.trim();
                if (h.length() < 12 || h.length() > 400 || (h.length() & 1) != 0) continue;
                byte[] b = new byte[h.length() / 2];
                try { for (int i = 0; i < b.length; i++) b[i] = (byte) Integer.parseInt(h.substring(i * 2, i * 2 + 2), 16); } catch (Exception e) { continue; }
                if (svc.gnodes.eph.ingestFrame(b, 0, b.length, GnssEph.SRC_NTRIP, req.q("name", "operátor"), t)) ok++;
            }
        }
        JSONObject o = svc.gnodes.eph.json(System.currentTimeMillis());
        try { o.put("accepted", ok); } catch (Exception ignored) { }
        res.sendJson(o.toString());
    }

    private void gnssCmd(Request req, Response res) throws IOException {
        final GnssNodes g = svc.gnodes;
        GnssNodes.Out o = g.command(req.q("node", ""), req.q("dev", ""), req.q("op", ""), req.q("arg", null), g.now(), System.currentTimeMillis());
        if (o == null) { res.sendError(400, "neznámý přijímač, příkaz nebo ho čip neumí"); return; }
        final GnssNodes.Out out = o;
        new Thread(new Runnable() { public void run() { g.send(out); } }, "gnss-cmd").start();
        res.sendJson("{\"ok\":true,\"bytes\":" + o.data.length + "}");
    }

    // ------------------------------------------------------------ operator

    private void operator(Request req, Response res) throws IOException {
        if (!req.query.containsKey("lat") || !req.query.containsKey("lon")) { res.sendError(400, "lat a lon"); return; }
        try {
            JSONObject o = new JSONObject();
            o.put("lat", Double.parseDouble(req.q("lat", "0")));   // double: float by souradnice orezal na ~1 m
            o.put("lon", Double.parseDouble(req.q("lon", "0")));
            if (req.query.containsKey("acc")) o.put("acc", req.qf("acc", 0));
            if (req.query.containsKey("kmh")) o.put("kmh", req.qf("kmh", 0));
            if (req.query.containsKey("bearing")) o.put("bearing", req.qf("bearing", 0));
            if (req.query.containsKey("hdg")) o.put("hdg", req.qf("hdg", 0));
            if (req.query.containsKey("alt")) o.put("alt", req.qf("alt", 0));     // nadmorska vyska (NMEA GGA telefonu operatora)
            if (req.query.containsKey("sats")) { o.put("sats", req.qi("sats", 0)); o.put("satsSeen", req.qi("satsSeen", 0)); }
            o.put("name", req.q("name", "operátor"));
            o.put("ip", req.remote != null ? req.remote.getHostAddress() : "");
            operator = o;
            operatorAt = SystemClock.uptimeMillis();
            svc.track.operator(o.getDouble("lat"), o.getDouble("lon"), o.optDouble("acc", 0), o.optDouble("alt", Double.NaN));
            res.sendJson("{\"ok\":true}");
        } catch (Exception e) {
            res.sendError(400, String.valueOf(e));
        }
    }

    JSONObject operatorJson() {
        JSONObject o = operator;
        if (o == null) return null;
        try {
            JSONObject c = new JSONObject(o.toString());
            c.put("ageMs", SystemClock.uptimeMillis() - operatorAt);
            return c;
        } catch (Exception e) {
            return null;
        }
    }

    // ------------------------------------------------------------ pan-tilt hlava

    private static Boolean qbool(Request req, String k) {
        return req.query.containsKey(k) ? Boolean.valueOf(req.qb(k)) : null;
    }

    private static Integer qdeg10(Request req, String k) {
        if (!req.query.containsKey(k)) return null;
        return Integer.valueOf(Math.round(req.qf(k, 0) * 10));
    }

    private void head(Request req, Response res) throws IOException {
        svc.head.command(qbool(req, "servo"), qbool(req, "scan"), qbool(req, "track"), qdeg10(req, "pan"), qdeg10(req, "tilt"), req.qb("center"));
        try {
            res.sendJson(svc.head.status().toString());
        } catch (Exception e) {
            res.sendError(500, String.valueOf(e));
        }
    }

    // ------------------------------------------------------------ phone

    private void phone(Request req, Response res) throws IOException {
        if (req.query.containsKey("vibrate")) {
            Vibrator v = (Vibrator) ctx.getSystemService(Context.VIBRATOR_SERVICE);
            if (v != null) v.vibrate(Math.max(20, Math.min(3000, req.qi("vibrate", 300))));
        }
        if (req.qb("beep")) {
            try {
                ToneGenerator tg = new ToneGenerator(AudioManager.STREAM_NOTIFICATION, 100);
                tg.startTone(ToneGenerator.TONE_PROP_BEEP, 250);
                Thread.sleep(300);
                tg.release();
            } catch (Exception ignored) { }
        }
        if (req.qb("wake")) svc.wakeScreen(15000);
        if (req.query.containsKey("screen")) svc.setScreenMode(req.q("screen", "auto"));
        res.sendJson("{\"ok\":true,\"screen\":\"" + svc.screenMode() + "\"}");
    }

}
