package cz.maros.phonemodule.operator;

import android.content.Context;
import android.content.SharedPreferences;
import android.os.SystemClock;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Synchronizace reálných komponent v bodu (Level 1/2): komponenty (podvozek, LiDAR Bridge, Sensor Huby, dron, modul,
 * telefon operátora, RTK base) stojí ve skutečnosti v bodu synchronizace z mapy (poloha + směr). Sezení sbírá jejich
 * živou GPS polohu, kurz a odometrii a počítá rozdíl proti bodu: korekce severu (v zařízení, kde to jde, jinak
 * HeadingCal v telefonu) a korekce GPS polohy (tabulka). Vybrané komponenty a korekce se ukládají.
 */
public final class SyncSession {
    public static final int K_MODULE = 0, K_CHASSIS = 1, K_NODE = 2, K_OPERATOR = 3, K_BASE = 4;
    public static final long FRESH_MS = 4000;

    public static final class Comp {
        public String key, title, url = "", node = ""; public int kind;
        public double lat, lon; public int q; public long posAt;               // poslední GPS
        public double raw = Double.NaN; public long hdgAt;                        // surový kurz (bez korekce HeadingCal)
        public double odoX, odoY, odoTh; public long odoAt;                       // odometrie podvozku [m, m, ° proti hod.]
        public boolean pos(long now) { return posAt > 0 && now - posAt < FRESH_MS; }
        public boolean hdg(long now) { return hdgAt > 0 && now - hdgAt < FRESH_MS && !Double.isNaN(raw); }
        public boolean odo(long now) { return odoAt > 0 && now - odoAt < FRESH_MS; }
        /** Kurz s korekcí severu z telefonu. */
        public double hdgTrue() { return HeadingCal.apply(key, raw); }
    }

    private final SharedPreferences sp;
    private final Map<String, Comp> comps = new LinkedHashMap<String, Comp>();
    public volatile boolean active;
    public volatile MissionPoints.P point;
    // ukotvení odometrie podvozku v bodu (po vynulování)
    public volatile boolean odoAnch; public volatile String odoKey; public volatile long odoAnchAt;

    public SyncSession(Context c) { sp = c.getSharedPreferences("maros_sync", Context.MODE_PRIVATE); HeadingCal.init(c); }

    // ------------------------------------------------------------ výběr komponent
    public boolean selected(String key) { return sp.getBoolean("sel." + key, true); }
    public void select(String key, boolean on) { sp.edit().putBoolean("sel." + key, on).apply(); }
    public synchronized List<Comp> all() { return new ArrayList<Comp>(comps.values()); }
    public synchronized List<Comp> chosen() { List<Comp> l = new ArrayList<Comp>(); for (Comp c : comps.values()) if (selected(c.key)) l.add(c); return l; }

    private Comp comp(String key, String title, int kind) {
        Comp c = comps.get(key);
        if (c == null) { c = new Comp(); c.key = key; c.kind = kind; comps.put(key, c); }
        c.title = title; return c;
    }

    // ------------------------------------------------------------ živá data
    /** /api/status modulu: GPS a kurz telefonu modulu, kurz podvozku. */
    public synchronized void feedStatus(String url, String name, JSONObject o) {
        long now = SystemClock.uptimeMillis();
        JSONObject g = o.optJSONObject("gps"), im = o.optJSONObject("imu"), ch = o.optJSONObject("chassis");
        Comp m = comp("module:" + url, "Modul " + name, K_MODULE); m.url = url;
        if (g != null && g.optBoolean("fix") && g.has("lat")) { m.lat = g.optDouble("lat"); m.lon = g.optDouble("lon"); m.q = g.optInt("q", 1); m.posAt = now; }
        if (im != null && im.has("heading")) { m.raw = im.optDouble("heading", Double.NaN); m.hdgAt = now; }
        if (ch != null && ch.optLong("ageMs", 99999) < 3000) {
            String cn = ch.optString("name", "");
            Comp c = comp(HeadingCal.chassisKey(ch), "Podvozek" + (cn.length() > 0 ? " " + cn : ""), K_CHASSIS); c.url = url;
            if (ch.optBoolean("imu") && ch.has("hdg")) { c.raw = ch.optDouble("hdg", Double.NaN); c.hdgAt = now; }
            if (m.pos(now)) { c.lat = m.lat; c.lon = m.lon; c.q = m.q; c.posAt = m.posAt; }      // podvozek nemá GPS: poloha modulu na robotu
        }
    }
    /** /api/chassis modulu: odometrie [x mm, y mm, th×10 °, ...] (x vpřed při resetu, y vlevo, th proti směru hodin). */
    public synchronized void feedChassis(String url, JSONObject ch) {
        if (ch == null) return;
        JSONArray od = ch.optJSONArray("odo");
        if (od == null || od.length() < 3) return;
        Comp c = comp(HeadingCal.chassisKey(ch), "Podvozek" + (ch.optString("name", "").length() > 0 ? " " + ch.optString("name") : ""), K_CHASSIS); c.url = url;
        c.odoX = od.optDouble(0) / 1000.0; c.odoY = od.optDouble(1) / 1000.0; c.odoTh = od.optDouble(2) / 10.0; c.odoAt = SystemClock.uptimeMillis();
        if (ch.optBoolean("imu") && ch.has("hdg")) { c.raw = ch.optDouble("hdg", Double.NaN); c.hdgAt = c.odoAt; }
    }
    /** /api/gnss/nodes: ESP uzly s GPS a IMU (LiDAR Bridge, Sensor Huby, dron) + RTK base. */
    public synchronized void feedNodes(JSONObject nodes, String via) {
        long now = SystemClock.uptimeMillis();
        for (Rovers.R r : Rovers.find(nodes, FRESH_MS)) {
            Comp c = comp(HeadingCal.nodeKey(r.node), title(r.node), K_NODE); c.node = r.node; c.url = via;
            c.lat = r.lat; c.lon = r.lon; c.q = r.q; c.posAt = now - Math.min(r.age, FRESH_MS);
            if (r.imu && !Double.isNaN(r.hdg)) { c.raw = HeadingCal.wrap360(r.hdg - HeadingCal.offset(c.key)); c.hdgAt = c.posAt; }
        }
        String[] lb = new String[1];
        double[] b = BaseStation.find(nodes, lb);
        if (b != null) { Comp c = comp("base", "RTK base" + (lb[0] != null && lb[0].length() > 0 ? " " + lb[0] : ""), K_BASE); c.lat = b[0]; c.lon = b[1]; c.q = 4; c.posAt = now; }
    }
    /** Telefon operátora: GPS a kurz (kompas + deklinace). */
    public synchronized void feedOperator(boolean posOk, double lat, double lon, boolean hdgOk, double yaw) {
        long now = SystemClock.uptimeMillis();
        Comp c = comp("phone", "Telefon operátora", K_OPERATOR);
        if (posOk) { c.lat = lat; c.lon = lon; c.q = 1; c.posAt = now; }
        if (hdgOk) { c.raw = HeadingCal.wrap360(yaw - HeadingCal.offset(c.key)); c.hdgAt = now; }
    }
    private static String title(String node) {
        String n = node.toLowerCase(Locale.ROOT);
        if (n.contains("lidar")) return "LiDAR Bridge";
        if (n.contains("rover")) return "Sensor Hub rover";
        if (n.contains("dron")) return n.contains("hub") || n.contains("sensor") ? "Sensor Hub Drone" : "Dron";
        if (n.contains("sensor") || n.contains("hub")) return "Sensor Hub";
        return node;
    }

    // ------------------------------------------------------------ rozdíly proti bodu
    /** Rozdíl polohy: kde komponenta MÁ být (bod) minus kde podle GPS JE: {de, dn, vzdálenost} [m]. */
    public double[] dPos(Comp c) {
        MissionPoints.P p = point; if (p == null) return null;
        double k = 111320.0, de = (p.lon - c.lon) * k * Math.cos(Math.toRadians(p.lat)), dn = (p.lat - c.lat) * k;
        return new double[] { de, dn, Math.hypot(de, dn) };
    }
    /** Rozdíl kurzu: směr bodu minus kurz komponenty (s korekcí) [°]. */
    public double dHdg(Comp c) { MissionPoints.P p = point; return p == null || !p.hasHdg() ? Double.NaN : HeadingCal.wrap180(p.hdg - c.hdgTrue()); }

    // ------------------------------------------------------------ tabulka korekcí
    public JSONObject corr() { try { return new JSONObject(sp.getString("corr", "{}")); } catch (Exception e) { return new JSONObject(); } }
    private void putCorr(String key, String field, Object v, String how) {
        try {
            JSONObject all = corr(), o = all.optJSONObject(key); if (o == null) o = new JSONObject();
            o.put(field, v).put("t", System.currentTimeMillis()).put("how", how); if (point != null) o.put("pt", point.id);
            all.put(key, o); sp.edit().putString("corr", all.toString()).apply();
        } catch (Exception ignored) { }
    }
    /** Zapsat korekci GPS (rozdíl bod − GPS). */
    public boolean recordGps(Comp c) {
        if (!c.pos(SystemClock.uptimeMillis())) return false;
        double[] d = dPos(c); if (d == null) return false;
        try { putCorr(c.key, "gps", new JSONArray().put(r3(d[0])).put(r3(d[1])).put(r3(d[2])).put(c.q), "bod P" + point.id); } catch (Exception e) { return false; }
        return true;
    }
    /** Zapsat korekci kurzu (zaznam, ať byla kalibrace v zařízení nebo v telefonu). */
    public void recordHdg(Comp c, double dh, String how) { putCorr(c.key, "hdg", r3(dh), how); }
    public void clearCorr() { sp.edit().remove("corr").apply(); }
    private static double r3(double v) { return Math.round(v * 1000) / 1000.0; }

    /** Korekce GPS polohy komponenty {de, dn} [m], null = není. */
    public double[] gpsCorr(String key) {
        JSONObject o = corr().optJSONObject(key); JSONArray a = o == null ? null : o.optJSONArray("gps");
        return a == null || a.length() < 2 ? null : new double[] { a.optDouble(0), a.optDouble(1) };
    }

    public String qText(int q) { return Rovers.qText(q); }
}
