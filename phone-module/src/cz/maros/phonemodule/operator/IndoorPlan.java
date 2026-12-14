package cz.maros.phonemodule.operator;

import cz.maros.phonemodule.NavMap;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.ArrayList;
import java.util.List;

/**
 * Pripravena navigacni mapa patra nemovitosti (prostredi Mapovani a navigace interieru): mapa v m modelu (rez patrem,
 * upravy, prevzaty SLAM), start (stred mistnosti), trasy. Ulozeno ve files/props/<id>/indoor_<patro>.json.
 * SLAM robota: x vychod, y sever, pocatek = start; model = R(rot) * slam + start, rot = natoceni nemovitosti (yaw).
 */
public final class IndoorPlan {

    public static final class Route {
        public String name = "";
        public boolean loop;
        public final List<double[]> pts = new ArrayList<double[]>();
    }

    public NavMap map;
    public int storey;
    public double cut = 0.20;                        // vyska LiDARu nad podlahou (rez) [m]
    public double sx = Double.NaN, sy = Double.NaN;  // start v m modelu
    public double shdg = Double.NaN;                 // smer startu (azimut v modelu), NaN = z kompasu podvozku
    public String startName = "";
    public final List<Route> routes = new ArrayList<Route>();
    public int active = -1;

    public boolean hasStart() { return !Double.isNaN(sx); }

    // ------------------------------------------------------------ souradnice

    public static double[] toSlam(double x, double y, double ox, double oy, double rot) {
        double a = Math.toRadians(rot), c = Math.cos(a), s = Math.sin(a), dx = x - ox, dy = y - oy;
        return new double[] { dx * c + dy * s, -dx * s + dy * c };
    }

    public static double[] toModel(double x, double y, double ox, double oy, double rot) {
        double a = Math.toRadians(rot), c = Math.cos(a), s = Math.sin(a);
        return new double[] { x * c - y * s + ox, x * s + y * c + oy };
    }

    /** Mapa prevzorkovana do souradnic SLAM (pocatek = start). */
    public NavMap slamMap(double rot) {
        double[] xs = { map.x0, map.x0 + map.w * map.res, map.x0, map.x0 + map.w * map.res }, ys = { map.y0, map.y0, map.y0 + map.h * map.res, map.y0 + map.h * map.res };
        double ax = 1e18, ay = 1e18, bx = -1e18, by = -1e18;
        for (int i = 0; i < 4; i++) { double[] q = toSlam(xs[i], ys[i], sx, sy, rot); ax = Math.min(ax, q[0]); ay = Math.min(ay, q[1]); bx = Math.max(bx, q[0]); by = Math.max(by, q[1]); }
        double r = map.res;
        NavMap o = new NavMap((int) Math.ceil((bx - ax) / r) + 1, (int) Math.ceil((by - ay) / r) + 1, r, ax, ay);
        for (int j = 0; j < o.h; j++) for (int i = 0; i < o.w; i++) {
            double[] m = toModel(o.cx(i), o.cy(j), sx, sy, rot);
            o.c[j * o.w + i] = map.at(m[0], m[1]);
        }
        // tenke steny pri otoceni: kazda stena modelu se zapise i do sve bunky v SLAM
        for (int j = 0; j < map.h; j++) for (int i = 0; i < map.w; i++) if (map.c[j * map.w + i] == NavMap.WALL) {
            double[] q = toSlam(map.cx(i), map.cy(j), sx, sy, rot);
            o.set(o.ix(q[0]), o.iy(q[1]), NavMap.WALL);
        }
        return o;
    }

    /**
     * Prevzeti mapy ze SLAM robota: steny videne LiDARem pribudou, volno videne LiDARem prepise i stenu z modelu
     * (zavrene dvere v modelu, zmena dispozice). Zakazane zony zustanou. Vraci pocet zmenenych bunek.
     */
    public int merge(NavMap slam, double rot) { return merge(slam, rot, sx, sy); }

    /** Prevzeti s navazanim SLAM -> model (rot, pocatek SLAM v modelu). */
    public int merge(NavMap slam, double rot, double ox, double oy) {
        int n = 0;
        for (int j = 0; j < map.h; j++) for (int i = 0; i < map.w; i++) {
            int k = j * map.w + i;
            if (map.c[k] == NavMap.FENCE) continue;
            double[] q = toSlam(map.cx(i), map.cy(j), ox, oy, rot);
            byte v = slam.at(q[0], q[1]);
            if (v == NavMap.UNKNOWN || v == map.c[k]) continue;
            map.c[k] = v; n++;
        }
        return n;
    }

    // ------------------------------------------------------------ ulozeni

    public static File file(File propDir, int storey) { return new File(propDir, "indoor_" + storey + ".json"); }

    public JSONObject toJson() throws Exception {
        JSONObject o = new JSONObject();
        o.put("map", map.encode()); o.put("storey", storey); o.put("cut", cut);
        if (hasStart()) o.put("start", new JSONObject().put("x", sx).put("y", sy).put("hdg", Double.isNaN(shdg) ? JSONObject.NULL : (Object) shdg).put("name", startName));
        JSONArray rs = new JSONArray();
        for (Route r : routes) {
            JSONArray p = new JSONArray();
            for (double[] q : r.pts) p.put(new JSONArray().put(Math.round(q[0] * 100) / 100.0).put(Math.round(q[1] * 100) / 100.0));
            rs.put(new JSONObject().put("name", r.name).put("loop", r.loop).put("pts", p));
        }
        o.put("routes", rs); o.put("active", active);
        return o;
    }

    public static IndoorPlan fromJson(JSONObject o) throws Exception {
        IndoorPlan p = new IndoorPlan();
        p.map = NavMap.decode(o.getString("map"));
        p.storey = o.optInt("storey", 0); p.cut = o.optDouble("cut", 0.20);
        JSONObject s = o.optJSONObject("start");
        if (s != null) { p.sx = s.optDouble("x"); p.sy = s.optDouble("y"); p.shdg = s.isNull("hdg") ? Double.NaN : s.optDouble("hdg", Double.NaN); p.startName = s.optString("name", ""); }
        JSONArray rs = o.optJSONArray("routes");
        for (int i = 0; rs != null && i < rs.length(); i++) {
            JSONObject r = rs.getJSONObject(i);
            Route q = new Route(); q.name = r.optString("name"); q.loop = r.optBoolean("loop");
            JSONArray pt = r.optJSONArray("pts");
            for (int k = 0; pt != null && k < pt.length(); k++) q.pts.add(new double[] { pt.getJSONArray(k).getDouble(0), pt.getJSONArray(k).getDouble(1) });
            p.routes.add(q);
        }
        p.active = Math.min(o.optInt("active", -1), p.routes.size() - 1);
        return p;
    }

    public void save(File f) throws Exception {
        File t = new File(f.getPath() + ".tmp");
        FileOutputStream o = new FileOutputStream(t);
        try { o.write(toJson().toString().getBytes("UTF-8")); } finally { o.close(); }
        if (!t.renameTo(f)) { f.delete(); t.renameTo(f); }
    }

    public static IndoorPlan load(File f) {
        try {
            if (!f.exists()) return null;
            byte[] b = new byte[(int) f.length()];
            FileInputStream in = new FileInputStream(f);
            try { int k = 0; while (k < b.length) { int r = in.read(b, k, b.length - k); if (r < 0) break; k += r; } } finally { in.close(); }
            return fromJson(new JSONObject(new String(b, "UTF-8")));
        } catch (Exception e) { return null; }
    }
}
