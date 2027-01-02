package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Pohyblive prijimace GNSS z prehledu uzlu modulu (/api/gnss/nodes) pro mapu operatora a simulaci:
 * Sensor Hub (RTK rover LC29H(EA), jinak u-blox), dron... Jeden zaznam na uzel - prijimac s nejlepsim fixem
 * (RTK fix > RTK float > DGPS > GPS). Smer z IMU uzlu (pole "imu" u prijimace 0), jinak z kurzu pri pohybu.
 * Zakladna (survey-in / RTCM 1005 / chip BS) se preskakuje - tu kresli BaseStation. Ciste Java.
 */
public final class Rovers {
    private Rovers() { }

    public static final class R {
        public String node = "", dev = "", chip = "";
        public double lat, lon, alt = Double.NaN, hdop = Double.NaN, hdg = Double.NaN;
        public int q, sats;
        public boolean imu;                 // smer je z IMU (jinak z kurzu GNSS nebo neznamy)
        public long age;                    // ms od posledni telemetrie

        public String label() {
            return node + " · " + qText(q) + (sats > 0 ? " · " + sats + " sat" : "")
                    + (Double.isNaN(hdg) ? "" : String.format(Locale.US, " · %03.0f°%s", hdg, imu ? " IMU" : ""));
        }
    }

    public static String qText(int q) {
        switch (q) { case 4: return "RTK FIX"; case 5: return "RTK FLOAT"; case 2: return "DGPS"; case 1: return "GPS"; default: return "bez fixu"; }
    }

    /** Slouci dva prehledy uzlu: kazdy prijimac (node/dev) jednou, s mladsi telemetrii. */
    public static JSONObject merge(JSONObject a, JSONObject b) {
        java.util.LinkedHashMap<String, JSONObject> m = new java.util.LinkedHashMap<String, JSONObject>();
        for (JSONObject o : new JSONObject[] { a, b }) {
            JSONArray l = o == null ? null : o.optJSONArray("rx");
            for (int i = 0; l != null && i < l.length(); i++) {
                JSONObject e = l.optJSONObject(i);
                if (e == null) continue;
                String k = e.optString("node") + "/" + e.optString("dev");
                JSONObject q = m.get(k);
                if (q == null || !q.has("tlm") || e.has("tlm") && e.optLong("age", 99999) < q.optLong("age", 99999)) m.put(k, e);
            }
        }
        JSONObject out = new JSONObject();
        JSONArray rx = new JSONArray();
        for (JSONObject e : m.values()) rx.put(e);
        try { out.put("rx", rx); } catch (org.json.JSONException ignored) { }
        return out;
    }

    /** Poradi kvality: 4 RTK fix > 5 float > 2 DGPS > 1 GPS > ostatni. */
    static int rank(int q) { return q == 4 ? 5 : q == 5 ? 4 : q == 2 ? 3 : q == 1 ? 2 : q > 0 ? 1 : 0; }

    public static boolean isBase(JSONObject e, JSONObject t) {
        if (t.optJSONObject("rtk") != null || t.optString("svin", "").length() > 0) return true;
        return e.optString("chip", "").toUpperCase(Locale.ROOT).contains("BS");
    }

    /** Uzly s platnou polohou (telemetrie mladsi nez maxAgeMs). */
    public static List<R> find(JSONObject nodes, long maxAgeMs) {
        List<R> out = new ArrayList<R>();
        JSONArray rx = nodes == null ? null : nodes.optJSONArray("rx");
        if (rx == null) return out;
        Map<String, R> best = new HashMap<String, R>();
        Map<String, double[]> imu = new HashMap<String, double[]>();
        for (int i = 0; i < rx.length(); i++) {
            JSONObject e = rx.optJSONObject(i);
            JSONObject t = e == null ? null : e.optJSONObject("tlm");
            if (t == null || isBase(e, t)) continue;
            long age = e.optLong("age", 0);
            if (age > maxAgeMs) continue;
            String node = e.optString("node", t.optString("node", "?"));
            JSONArray im = t.optJSONArray("imu");
            if (im != null && im.length() >= 3) imu.put(node, new double[] { HeadingCal.apply(HeadingCal.nodeKey(node), im.optDouble(2, Double.NaN)) });   // + kalibrace severu (panel IMU)
            if (!t.optBoolean("fix") || !t.has("lat")) continue;
            double la = t.optDouble("lat", Double.NaN), lo = t.optDouble("lon", Double.NaN);
            if (Double.isNaN(la) || Double.isNaN(lo) || (Math.abs(la) < 1e-6 && Math.abs(lo) < 1e-6)) continue;
            R r = new R();
            r.node = node; r.dev = e.optString("dev", t.optString("dev", "")); r.chip = e.optString("chip", t.optString("chip", ""));
            r.lat = la; r.lon = lo; r.alt = t.optDouble("alt", Double.NaN); r.hdop = t.optDouble("hdop", Double.NaN);
            r.q = t.optInt("q", 0); r.sats = t.optInt("sats", 0); r.age = age;
            if (t.optDouble("spd", 0) > 2) r.hdg = t.optDouble("crs", Double.NaN);   // kurz jen pri pohybu (> 2 km/h)
            R o = best.get(node);
            if (o == null || rank(r.q) > rank(o.q) || (rank(r.q) == rank(o.q) && r.age < o.age)) best.put(node, r);
        }
        for (R r : best.values()) {
            double[] h = imu.get(r.node);
            if (h != null && !Double.isNaN(h[0])) { r.hdg = ((h[0] % 360) + 360) % 360; r.imu = true; }
            out.add(r);
        }
        return out;
    }

    /** Barva znacky podle kvality fixu. */
    public static int color(int q) { return q == 4 ? 0xFF66BB6A : q == 5 ? 0xFFFFEE58 : q == 2 ? 0xFF4FC3F7 : 0xFFFFA726; }
}
