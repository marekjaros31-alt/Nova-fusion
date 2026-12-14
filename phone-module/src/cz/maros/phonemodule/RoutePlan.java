package cz.maros.phonemodule;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Planovana trasa: body zadane na mape (vzduchem pro dron, nebo po silnici) a vypocitana geometrie s pokyny.
 * Spolecna pro mapu operatora (navigace), simulaci a modul (do budoucna podvozek / letovy kontroler).
 * Format JSON: {mode:"air"|"road", profile, cruise, wps:[{lat,lon,alt,name}], geo:[[lat,lon,alt]...],
 * steps:[{lat,lon,at,text,icon}], dist, dur, src}.
 */
public class RoutePlan {
    public static final int AIR = 0, ROAD = 1;
    /** Ikony manevru: rovne, mirne/vpravo/ostre (kladne), vlevo (zaporne), kruhovy objezd, otocka, start, cil, bod trasy. */
    public static final int I_STRAIGHT = 0, I_SLIGHT = 1, I_TURN = 2, I_SHARP = 3, I_ROUND = 7, I_UTURN = 8, I_DEPART = 9, I_ARRIVE = 10, I_WAYPOINT = 11;

    public static final class Wp {
        public double lat, lon;
        /** Vyska nad terenem [m] (jen trasa vzduchem). */
        public double alt = 50;
        public String name = "";
        public Wp() { }
        public Wp(double la, double lo, double a) { lat = la; lon = lo; alt = a; }
    }

    public static final class Step {
        public double lat, lon;
        /** Vzdalenost od startu trasy [m]. */
        public double at;
        public String text = "";
        public int icon;
        /** Hlasovy pokyn uz zaznel (daleko / blizko). */
        public boolean saidFar, saidNear;
    }

    public int mode = ROAD;
    /** Profil silnicni trasy: car, bike, foot. */
    public String profile = "car";
    /** Cestovni rychlost [m/s] pro odhad casu (vzduch) a autopilot simulace. */
    public double cruise = 8;
    public final List<Wp> wps = new ArrayList<Wp>();

    // vypocet
    public double[] gLat = new double[0], gLon = new double[0], gAlt = new double[0], gCum = new double[0];
    public final List<Step> steps = new ArrayList<Step>();
    /** Vzdalenost bodu trasy od startu po geometrii [m]. */
    public double[] wpAt = new double[0];
    public double dist, dur;
    public String src = "";
    public volatile int version;

    public boolean ready() { return gLat.length >= 2; }

    public String profileName() {
        return mode == AIR ? "vzduchem" : "foot".equals(profile) ? "pěšky / robot" : "bike".equals(profile) ? "na kole" : "autem";
    }

    // ------------------------------------------------------------ geometrie

    public static double distM(double la1, double lo1, double la2, double lo2) {
        double p1 = Math.toRadians(la1), p2 = Math.toRadians(la2), dp = p2 - p1, dl = Math.toRadians(lo2 - lo1);
        double h = Math.sin(dp / 2) * Math.sin(dp / 2) + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) * Math.sin(dl / 2);
        return 2 * 6371000 * Math.asin(Math.min(1, Math.sqrt(h)));
    }

    public static double bearing(double la1, double lo1, double la2, double lo2) {
        double p1 = Math.toRadians(la1), p2 = Math.toRadians(la2), dl = Math.toRadians(lo2 - lo1);
        double y = Math.sin(dl) * Math.cos(p2), x = Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl);
        return (Math.toDegrees(Math.atan2(y, x)) + 360) % 360;
    }

    /** Nastavi geometrii (alt muze byt null) a spocita kumulativni vzdalenosti. */
    public void setGeometry(double[] la, double[] lo, double[] al) {
        int n = la.length;
        gLat = la; gLon = lo;
        gAlt = al != null ? al : nan(n);
        gCum = new double[n];
        for (int i = 1; i < n; i++) gCum[i] = gCum[i - 1] + distM(la[i - 1], lo[i - 1], la[i], lo[i]);
        dist = n > 0 ? gCum[n - 1] : 0;
        wpAt = new double[wps.size()];
        for (int k = 0; k < wps.size(); k++) wpAt[k] = locate(wps.get(k).lat, wps.get(k).lon, k == 0 ? 0 : wpAt[k - 1]);
        version++;
    }

    private static double[] nan(int n) { double[] a = new double[n]; java.util.Arrays.fill(a, Double.NaN); return a; }

    /** Vzdalenost bodu (prumetu na trasu) od startu, hledano od "from" dal. */
    public double locate(double lat, double lon, double from) {
        double best = Double.MAX_VALUE, at = from;
        double ml = 111320 * Math.cos(Math.toRadians(lat));
        for (int i = 0; i + 1 < gLat.length; i++) {
            if (gCum[i + 1] < from - 1) continue;
            double ax = (gLon[i] - lon) * ml, ay = (gLat[i] - lat) * 111320, bx = (gLon[i + 1] - lon) * ml, by = (gLat[i + 1] - lat) * 111320;
            double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
            double t = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, -(ax * dx + ay * dy) / l2));
            double d2 = (ax + t * dx) * (ax + t * dx) + (ay + t * dy) * (ay + t * dy);
            if (d2 < best - 1e-6) { best = d2; at = gCum[i] + t * (gCum[i + 1] - gCum[i]); }
        }
        return at;
    }

    /** Bod na trase ve vzdalenosti s od startu: {lat, lon, alt nad terenem (NaN), index segmentu}. */
    public double[] at(double s) {
        int n = gLat.length;
        if (n == 0) return null;
        if (s <= 0 || n == 1) return new double[] { gLat[0], gLon[0], gAlt[0], 0 };
        if (s >= dist) return new double[] { gLat[n - 1], gLon[n - 1], gAlt[n - 1], n - 2 };
        int lo = 0, hi = n - 1;
        while (hi - lo > 1) { int m = (lo + hi) >>> 1; if (gCum[m] <= s) lo = m; else hi = m; }
        double L = gCum[hi] - gCum[lo], t = L < 1e-6 ? 0 : (s - gCum[lo]) / L;
        double a = Double.isNaN(gAlt[lo]) || Double.isNaN(gAlt[hi]) ? Double.NaN : gAlt[lo] + t * (gAlt[hi] - gAlt[lo]);
        return new double[] { gLat[lo] + t * (gLat[hi] - gLat[lo]), gLon[lo] + t * (gLon[hi] - gLon[lo]), a, lo };
    }

    /** Trasa vzduchem: primo mezi body, vyska nad terenem plynule mezi body; pokyny v kazdem bodu. */
    public void buildAir() {
        int n = wps.size();
        List<double[]> pts = new ArrayList<double[]>();
        for (int i = 0; i < n; i++) {
            Wp w = wps.get(i);
            if (i > 0) {                                   // zhustit kazdych ~40 m (vyska nad terenem se kresli po terenu)
                Wp p = wps.get(i - 1);
                double L = distM(p.lat, p.lon, w.lat, w.lon);
                int k = (int) Math.min(60, Math.floor(L / 40));
                for (int j = 1; j <= k; j++) {
                    double t = j / (k + 1.0);
                    pts.add(new double[] { p.lat + t * (w.lat - p.lat), p.lon + t * (w.lon - p.lon), p.alt + t * (w.alt - p.alt) });
                }
            }
            pts.add(new double[] { w.lat, w.lon, w.alt });
        }
        double[] la = new double[pts.size()], lo = new double[pts.size()], al = new double[pts.size()];
        for (int i = 0; i < la.length; i++) { la[i] = pts.get(i)[0]; lo[i] = pts.get(i)[1]; al[i] = pts.get(i)[2]; }
        steps.clear();
        setGeometry(la, lo, al);
        for (int i = 0; i < n; i++) {
            Wp w = wps.get(i);
            Step s = new Step();
            s.lat = w.lat; s.lon = w.lon; s.at = wpAt[i];
            if (i == 0) { s.icon = I_DEPART; s.text = String.format(Locale.US, "Vzlet, stoupej na %.0f m", w.alt); }
            else if (i == n - 1) { s.icon = I_ARRIVE; s.text = String.format(Locale.US, "Cíl – výška %.0f m", w.alt); }
            else {
                Wp p = wps.get(i - 1), q = wps.get(i + 1);
                double turn = ((bearing(w.lat, w.lon, q.lat, q.lon) - bearing(p.lat, p.lon, w.lat, w.lon) + 540) % 360) - 180;
                s.icon = I_WAYPOINT;
                s.text = String.format(Locale.US, "Bod %d, %s, výška %.0f m", i + 1, turnText(turn), q.alt);
            }
            steps.add(s);
        }
        dur = dist / Math.max(0.5, cruise);
        src = "přímo";
    }

    static String turnText(double turn) {
        double a = Math.abs(turn);
        if (a < 15) return "rovně";
        String side = turn > 0 ? "vpravo" : "vlevo";
        return a < 45 ? "mírně " + side : a < 120 ? side : "ostře " + side;
    }

    /** Ikona podle uhlu zatoceni (kladne vpravo). */
    public static int turnIcon(double turn) {
        double a = Math.abs(turn);
        int k = a < 15 ? I_STRAIGHT : a < 45 ? I_SLIGHT : a < 120 ? I_TURN : a < 165 ? I_SHARP : I_UTURN;
        return k == I_STRAIGHT || k == I_UTURN ? k : turn > 0 ? k : -k;
    }

    // ------------------------------------------------------------ JSON

    public JSONObject toJson() {
        JSONObject o = new JSONObject();
        try {
            o.put("mode", mode == AIR ? "air" : "road");
            o.put("profile", profile);
            o.put("cruise", cruise);
            JSONArray w = new JSONArray();
            for (Wp p : wps) {
                JSONObject j = new JSONObject();
                j.put("lat", p.lat); j.put("lon", p.lon); j.put("alt", p.alt);
                if (p.name.length() > 0) j.put("name", p.name);
                w.put(j);
            }
            o.put("wps", w);
            JSONArray g = new JSONArray();
            for (int i = 0; i < gLat.length; i++) {
                JSONArray q = new JSONArray();
                q.put(r6(gLat[i])); q.put(r6(gLon[i]));
                if (!Double.isNaN(gAlt[i])) q.put(Math.round(gAlt[i] * 10) / 10.0);
                g.put(q);
            }
            o.put("geo", g);
            JSONArray st = new JSONArray();
            for (Step s : steps) {
                JSONObject j = new JSONObject();
                j.put("lat", r6(s.lat)); j.put("lon", r6(s.lon)); j.put("at", Math.round(s.at)); j.put("text", s.text); j.put("icon", s.icon);
                st.put(j);
            }
            o.put("steps", st);
            o.put("dist", Math.round(dist)); o.put("dur", Math.round(dur)); o.put("src", src);
        } catch (Exception ignored) { }
        return o;
    }

    private static double r6(double v) { return Math.round(v * 1e6) / 1e6; }

    public static RoutePlan fromJson(JSONObject o) {
        RoutePlan p = new RoutePlan();
        p.mode = "air".equals(o.optString("mode")) ? AIR : ROAD;
        p.profile = o.optString("profile", "car");
        p.cruise = o.optDouble("cruise", 8);
        JSONArray w = o.optJSONArray("wps");
        if (w != null) for (int i = 0; i < w.length(); i++) {
            JSONObject j = w.optJSONObject(i);
            if (j == null) continue;
            Wp q = new Wp(j.optDouble("lat"), j.optDouble("lon"), j.optDouble("alt", 50));
            q.name = j.optString("name", "");
            p.wps.add(q);
        }
        JSONArray g = o.optJSONArray("geo");
        if (g != null && g.length() >= 2) {
            int n = g.length();
            double[] la = new double[n], lo = new double[n], al = new double[n];
            for (int i = 0; i < n; i++) {
                JSONArray q = g.optJSONArray(i);
                la[i] = q.optDouble(0); lo[i] = q.optDouble(1); al[i] = q.length() > 2 ? q.optDouble(2) : Double.NaN;
            }
            p.setGeometry(la, lo, al);
        }
        JSONArray st = o.optJSONArray("steps");
        if (st != null) for (int i = 0; i < st.length(); i++) {
            JSONObject j = st.optJSONObject(i);
            if (j == null) continue;
            Step s = new Step();
            s.lat = j.optDouble("lat"); s.lon = j.optDouble("lon"); s.at = j.optDouble("at"); s.text = j.optString("text"); s.icon = j.optInt("icon");
            p.steps.add(s);
        }
        if (o.has("dist")) p.dist = o.optDouble("dist");
        p.dur = o.optDouble("dur", 0);
        p.src = o.optString("src", "");
        return p;
    }

    /** Kopie jen zadani (body a nastaveni), bez vypoctu. */
    public RoutePlan copyInput() {
        RoutePlan p = new RoutePlan();
        p.mode = mode; p.profile = profile; p.cruise = cruise;
        for (Wp w : wps) { Wp q = new Wp(w.lat, w.lon, w.alt); q.name = w.name; p.wps.add(q); }
        return p;
    }

    /** Delka a cas lidsky. */
    public String summary() {
        String d = dist >= 1000 ? String.format(Locale.US, "%.1f km", dist / 1000) : String.format(Locale.US, "%.0f m", dist);
        long s = Math.round(dur);
        String t = s >= 3600 ? String.format(Locale.US, "%d h %02d min", s / 3600, (s % 3600) / 60) : s >= 60 ? String.format(Locale.US, "%d min", Math.max(1, Math.round(s / 60.0))) : s + " s";
        return d + " · " + t + " · " + profileName() + (src.length() > 0 ? " · " + src : "");
    }
}
