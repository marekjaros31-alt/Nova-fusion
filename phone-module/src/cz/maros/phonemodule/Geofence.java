package cz.maros.phonemodule;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Hranice povolené oblasti (geofence) – nastavuje si ji uživatel: povolené oblasti (robot musí být uvnitř aspoň jedné)
 * a zakázané zóny (bazén, záhon, silnice…). Hlídá jakoukoli jízdu podvozku: trasu podle polohy, SLAM navigaci i ruční řízení.
 *
 * Vůle k hranici = rezerva + nejistota polohy (při výpadku RTK se oblast úměrně zmenší). Blízko hranice zpomalí,
 * na hranici pustí jen pohyb, který vede dovnitř (pomalu). Bez polohy jen pomalá jízda. Čistá Java (host test GeofenceTest).
 */
public final class Geofence {
    public static final class Zone {
        public String name; public boolean allow; public final List<double[]> ll = new ArrayList<double[]>();   // {lat, lon}
        double[] e, n;
    }
    public final List<Zone> zones = new ArrayList<Zone>();
    public volatile boolean enabled = true;
    public double margin = 0.5, slowBand = 1.5, escape = 0.3, noPos = 0.3;
    double lat0 = Double.NaN, lon0, kx;
    // stav (pro HUD / API)
    public double clear = Double.NaN, need, scale = 1; public String state = "vypnuto", zone = "";
    private double trendC = Double.NaN; private long trendT, blockUntil; private int lastSg, outSg;

    public synchronized boolean active() { return enabled && !zones.isEmpty(); }

    public synchronized void set(JSONObject o) throws JSONException {
        zones.clear(); lat0 = Double.NaN;
        enabled = o.optBoolean("enabled", true);
        margin = Math.max(0, Math.min(10, o.optDouble("margin", margin)));
        JSONArray zs = o.optJSONArray("zones");
        if (zs != null) for (int i = 0; i < zs.length(); i++) {
            JSONObject z = zs.getJSONObject(i); JSONArray pts = z.getJSONArray("pts");
            if (pts.length() < 3) continue;
            Zone q = new Zone(); q.name = z.optString("name", "zóna " + (i + 1)); q.allow = z.optBoolean("allow", true);
            for (int k = 0; k < pts.length(); k++) { JSONArray p = pts.getJSONArray(k); q.ll.add(new double[] { p.getDouble(0), p.getDouble(1) }); }
            zones.add(q);
        }
        prep();
    }
    public synchronized JSONObject json() throws JSONException {
        JSONObject o = new JSONObject().put("enabled", enabled).put("margin", margin);
        JSONArray zs = new JSONArray();
        for (Zone z : zones) {
            JSONArray pts = new JSONArray(); for (double[] p : z.ll) pts.put(new JSONArray().put(p[0]).put(p[1]));
            zs.put(new JSONObject().put("name", z.name).put("allow", z.allow).put("pts", pts));
        }
        return o.put("zones", zs);
    }
    public synchronized JSONObject status() throws JSONException {
        JSONObject o = new JSONObject().put("active", active()).put("state", state).put("scale", Math.round(scale * 100) / 100.0).put("zones", zones.size());
        if (!Double.isNaN(clear)) o.put("clearM", Math.round(clear * 100) / 100.0).put("needM", Math.round(need * 100) / 100.0);
        if (zone.length() > 0) o.put("zone", zone);
        return o;
    }
    void prep() {
        if (zones.isEmpty()) return;
        lat0 = zones.get(0).ll.get(0)[0]; lon0 = zones.get(0).ll.get(0)[1]; kx = 111320.0 * Math.cos(Math.toRadians(lat0));
        for (Zone z : zones) {
            int m = z.ll.size(); z.e = new double[m]; z.n = new double[m];
            for (int i = 0; i < m; i++) { z.e[i] = (z.ll.get(i)[1] - lon0) * kx; z.n[i] = (z.ll.get(i)[0] - lat0) * 111320.0; }
        }
    }

    /** Volno k hranici [m]: kladné = v pořádku (uvnitř povolené, mimo zakázané), záporné = za hranicí. */
    public synchronized double clearance(double lat, double lon) { if (zones.isEmpty()) return Double.POSITIVE_INFINITY; return clr((lon - lon0) * kx, (lat - lat0) * 111320.0); }
    double clr(double pe, double pn) {
        double allowC = Double.NEGATIVE_INFINITY, denyC = Double.POSITIVE_INFINITY; boolean anyAllow = false; zone = "";
        String wa = "", wd = "";
        for (Zone z : zones) {
            double d = edge(z, pe, pn); boolean in = inside(z, pe, pn);
            if (z.allow) { anyAllow = true; double c = in ? d : -d; if (c > allowC) { allowC = c; wa = z.name; } }
            else { double c = in ? -d : d; if (c < denyC) { denyC = c; wd = z.name; } }
        }
        double c = anyAllow ? Math.min(allowC, denyC) : denyC;
        zone = anyAllow && allowC <= denyC ? wa : wd;
        return c;
    }
    static boolean inside(Zone z, double x, double y) {
        boolean in = false; int m = z.e.length;
        for (int i = 0, j = m - 1; i < m; j = i++)
            if ((z.n[i] > y) != (z.n[j] > y) && x < (z.e[j] - z.e[i]) * (y - z.n[i]) / (z.n[j] - z.n[i]) + z.e[i]) in = !in;
        return in;
    }
    static double edge(Zone z, double x, double y) {
        double best = Double.MAX_VALUE; int m = z.e.length;
        for (int i = 0, j = m - 1; i < m; j = i++) {
            double dx = z.e[i] - z.e[j], dy = z.n[i] - z.n[j], L2 = dx * dx + dy * dy, t = L2 < 1e-9 ? 0 : ((x - z.e[j]) * dx + (y - z.n[j]) * dy) / L2;
            t = Math.max(0, Math.min(1, t)); best = Math.min(best, Math.hypot(x - z.e[j] - t * dx, y - z.n[j] - t * dy));
        }
        return best;
    }

    /**
     * Povolený podíl rychlosti 0..1 pro povel. dir = směr, kterým povel podvozek pohne, od severu [°] (NaN = neznámý;
     * u couvání otočený o 180°), stationary = povel nevede k pohybu (otáčení na místě).
     * Povel, který vede dovnitř (i brzda / couvání pryč od hranice), projde vždy naplno – omezuje se jen pohyb ven.
     */
    public synchronized double gate(double lat, double lon, double sigma, double dir, boolean stationary, long now) { return gate(lat, lon, sigma, dir, stationary, 1, now); }
    /** sg = znaménko povelu (+1 vpřed, −1 vzad) – při neznámém směru se blokuje jen to znaménko, se kterým se robot vzdaloval. */
    public synchronized double gate(double lat, double lon, double sigma, double dir, boolean stationary, int sg, long now) {
        double r = gate0(lat, lon, sigma, dir, stationary, sg, now); if (!stationary) lastSg = sg; return r;
    }
    private double gate0(double lat, double lon, double sigma, double dir, boolean stationary, int sg, long now) {
        if (!active()) { state = enabled ? "bez zón" : "vypnuto"; scale = 1; clear = Double.NaN; return 1; }
        if (Double.isNaN(lat) || Double.isNaN(sigma) || sigma > 5) { state = "bez polohy – jen pomalu"; clear = Double.NaN; scale = stationary ? 1 : noPos; return scale; }
        double pe = (lon - lon0) * kx, pn = (lat - lat0) * 111320.0, c = clr(pe, pn);
        need = margin + Math.min(2.0, sigma); clear = c;
        if (Double.isNaN(trendC) || now - trendT > 1000) { trendC = c; trendT = now; }
        if (stationary) { state = c < need ? "na hranici – otáčení povoleno" : "v oblasti"; scale = 1; return 1; }
        if (c >= need + slowBand) { state = "v oblasti"; scale = 1; return 1; }
        double sNear = c >= need ? 0.3 + 0.7 * (c - need) / slowBand : 0;
        double toward;                                                       // zlepší povel volno k hranici?
        if (!Double.isNaN(dir)) {
            double h = Math.toRadians(dir), c2 = clr(pe + 0.4 * Math.sin(h), pn + 0.4 * Math.cos(h)); clr(pe, pn);
            toward = c2 - c;
        } else toward = Double.NaN;
        if (c >= need) {
            if (!Double.isNaN(toward) && toward > 0.02) { scale = 1; state = "u hranice – jede dovnitř"; return 1; }
            scale = sNear; state = String.format(Locale.US, "u hranice „%s“ %.1f m – zpomaluji", zone, c); return scale;
        }
        // v rezervě / za hranicí: jen pohyb dovnitř (naplno – může to být brzda)
        if (!Double.isNaN(toward)) {
            scale = toward > 0.02 ? 1 : 0;
            state = toward > 0.02 ? (c < 0 ? "za hranicí – vracím se dovnitř" : "u hranice – jede dovnitř") : String.format(Locale.US, "STOP: hranice „%s“ (%.1f m)", zone, c);
            return scale;
        }
        // směr neznámý: pomalu; když se volno zmenšuje, blok povelů toho znaménka, se kterým se vzdaloval (opačný = brzda / zpět projde)
        if (now - trendT > 400 && c < trendC - 0.03 && lastSg != 0) { blockUntil = now + 2000; outSg = lastSg; trendC = c; trendT = now; }
        if (now < blockUntil) {
            if (sg == outSg) { scale = 0; state = "STOP: hranice – vzdaluješ se, jeď opačně"; return 0; }
            scale = 1; state = "u hranice – opačný směr povolen"; return 1;
        }
        scale = escape; state = "u hranice, směr neznámý – jen pomalu"; return scale;
    }

    /** Zóny pro kreslení: {allow, e[], n[]} v místních metrech od zadaného počátku (pro simulaci / mapu). */
    public synchronized List<double[][]> local(double la0, double lo0) {
        List<double[][]> o = new ArrayList<double[][]>(); double k = 111320.0 * Math.cos(Math.toRadians(la0));
        for (Zone z : zones) {
            double[] e = new double[z.ll.size()], n = new double[z.ll.size()];
            for (int i = 0; i < e.length; i++) { e[i] = (z.ll.get(i)[1] - lo0) * k; n[i] = (z.ll.get(i)[0] - la0) * 111320.0; }
            o.add(new double[][] { { z.allow ? 1 : 0 }, e, n });
        }
        return o;
    }
}
