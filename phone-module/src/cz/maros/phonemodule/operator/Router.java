package cz.maros.phonemodule.operator;

import cz.maros.phonemodule.RoutePlan;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.net.URLEncoder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.PriorityQueue;

/**
 * Vypocet trasy a hledani adres.
 * - Po silnici: OSRM (FOSSGIS routing.openstreetmap.de – auto, kolo, pesky; zaloha router.project-osrm.org),
 *   bez internetu nahradni vypocet A* po silnicich a cestach z mapovych dat OSM, ktera uz jsou v telefonu.
 * - Vzduchem: primo mezi body.
 * - Adresy: Nominatim (OpenStreetMap) – hledani adresy a adresa mista (max 1 dotaz za sekundu).
 * Vse na pozadi, vysledek v callbacku (na vlakne vypoctu – volajici si ho preda do UI).
 */
public class Router {

    public interface Done { void done(RoutePlan p, String err); }

    public interface Found { void found(List<Place> list, String err); }

    public static final class Place {
        public String name, detail;
        public double lat, lon;
    }

    private static final String UA = "MAROS-Operator/1 (robot map; github.com/marekjaros31-alt)";
    private static long lastNominatim;

    // ------------------------------------------------------------ trasa

    /** Spocita trasu (kopii zadani) na pozadi. */
    public static void compute(final RoutePlan in, final OsmLayer osm, final Done cb) {
        new Thread("route") {
            public void run() {
                RoutePlan p = in.copyInput();
                String err = null;
                try {
                    if (p.wps.size() < 2) throw new Exception("zadej aspoň 2 body");
                    if (p.mode == RoutePlan.AIR) p.buildAir();
                    else {
                        try { osrm(p); }
                        catch (Exception net) {
                            if (!offline(p, osm)) throw new Exception("trasu nelze spočítat: " + net.getMessage() + "; v telefonu nejsou silnice okolí (zapni vrstvu Silnice a projeď mapu)");
                            err = "bez internetu – náhradní trasa z uložených silnic (bez jednosměrek)";
                        }
                    }
                } catch (Exception e) { cb.done(null, e.getMessage()); return; }
                cb.done(p, err);
            }
        }.start();
    }

    private static String get(String url, int timeout) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
        try {
            c.setConnectTimeout(8000); c.setReadTimeout(timeout);
            c.setRequestProperty("User-Agent", UA);
            c.setRequestProperty("Accept-Language", "cs,en");
            int code = c.getResponseCode();
            if (code != 200) throw new Exception("HTTP " + code);
            InputStream in = c.getInputStream();
            ByteArrayOutputStream bo = new ByteArrayOutputStream(1 << 15);
            byte[] b = new byte[8192];
            for (int r; (r = in.read(b)) > 0; ) bo.write(b, 0, r);
            in.close();
            return bo.toString("UTF-8");
        } finally { c.disconnect(); }
    }

    private static void osrm(RoutePlan p) throws Exception {
        StringBuilder co = new StringBuilder();
        for (RoutePlan.Wp w : p.wps) {
            if (co.length() > 0) co.append(';');
            co.append(String.format(Locale.US, "%.6f,%.6f", w.lon, w.lat));
        }
        String prof = "foot".equals(p.profile) ? "routed-foot" : "bike".equals(p.profile) ? "routed-bike" : "routed-car";
        String q = "/route/v1/driving/" + co + "?overview=full&geometries=polyline6&steps=true";
        String[] urls = { "https://routing.openstreetmap.de/" + prof + q, "car".equals(p.profile) ? "https://router.project-osrm.org" + q : null };
        Exception last = null;
        for (String u : urls) {
            if (u == null) continue;
            try { parseOsrm(p, new JSONObject(get(u, 25000))); p.src = "OSRM"; return; }
            catch (Exception e) { last = e; }
        }
        throw last != null ? last : new Exception("směrovací služba nedostupná");
    }

    /** Odpoved OSRM -> geometrie a pokyny. */
    static void parseOsrm(RoutePlan p, JSONObject o) throws Exception {
        if (!"Ok".equals(o.optString("code"))) throw new Exception("OSRM: " + o.optString("message", o.optString("code")));
        JSONObject r = o.getJSONArray("routes").getJSONObject(0);
        List<double[]> pts = decodePolyline(r.getString("geometry"), 1e6);
        double[] la = new double[pts.size()], lo = new double[pts.size()];
        for (int i = 0; i < la.length; i++) { la[i] = pts.get(i)[0]; lo[i] = pts.get(i)[1]; }
        p.steps.clear();
        p.setGeometry(la, lo, null);
        p.dur = r.optDouble("duration", 0);
        JSONArray legs = r.optJSONArray("legs");
        double at = 0;
        int nl = legs == null ? 0 : legs.length();
        for (int li = 0; li < nl; li++) {
            JSONArray steps = legs.getJSONObject(li).optJSONArray("steps");
            if (steps == null) continue;
            for (int si = 0; si < steps.length(); si++) {
                JSONObject s = steps.getJSONObject(si);
                JSONObject m = s.optJSONObject("maneuver");
                if (m == null) continue;
                String type = m.optString("type"), mod = m.optString("modifier", "");
                boolean lastLeg = li == nl - 1;
                if ("depart".equals(type) && li > 0) { at += s.optDouble("distance", 0); continue; }   // start dalsi etapy = prujezd bodem
                if ("arrive".equals(type) && !lastLeg) type = "waypoint";
                RoutePlan.Step st = new RoutePlan.Step();
                JSONArray loc = m.optJSONArray("location");
                if (loc != null) { st.lon = loc.optDouble(0); st.lat = loc.optDouble(1); }
                st.at = at;
                String name = s.optString("name", ""), ref = s.optString("ref", "");
                if (name.length() == 0) name = ref;
                st.text = czText(type, mod, name, m.optInt("exit", 0), li + 1);
                st.icon = icon(type, mod);
                if ("waypoint".equals(type) || !("continue".equals(type) && mod.equals("straight") && si > 0)) p.steps.add(st);
                at += s.optDouble("distance", 0);
            }
        }
        if (p.steps.isEmpty() || p.steps.get(p.steps.size() - 1).icon != RoutePlan.I_ARRIVE) {
            RoutePlan.Step st = new RoutePlan.Step();
            st.lat = la[la.length - 1]; st.lon = lo[lo.length - 1]; st.at = p.dist; st.text = "Cíl"; st.icon = RoutePlan.I_ARRIVE;
            p.steps.add(st);
        }
    }

    static int icon(String type, String mod) {
        if ("depart".equals(type)) return RoutePlan.I_DEPART;
        if ("arrive".equals(type)) return RoutePlan.I_ARRIVE;
        if ("waypoint".equals(type)) return RoutePlan.I_WAYPOINT;
        if (type.startsWith("roundabout") || type.startsWith("rotary") || "exit roundabout".equals(type) || "exit rotary".equals(type)) return RoutePlan.I_ROUND;
        if ("uturn".equals(mod)) return RoutePlan.I_UTURN;
        int k = mod.startsWith("slight") ? RoutePlan.I_SLIGHT : mod.startsWith("sharp") ? RoutePlan.I_SHARP : mod.endsWith("right") || mod.endsWith("left") ? RoutePlan.I_TURN : RoutePlan.I_STRAIGHT;
        return mod.endsWith("left") ? -k : k;
    }

    private static String side(String mod) {
        if (mod.equals("left")) return "vlevo";
        if (mod.equals("right")) return "vpravo";
        if (mod.equals("slight left")) return "mírně vlevo";
        if (mod.equals("slight right")) return "mírně vpravo";
        if (mod.equals("sharp left")) return "ostře vlevo";
        if (mod.equals("sharp right")) return "ostře vpravo";
        if (mod.equals("uturn")) return "do protisměru";
        return "rovně";
    }

    /** Cesky pokyn z manevru OSRM. */
    static String czText(String type, String mod, String name, int exit, int leg) {
        String on = name.length() > 0 ? " na " + name : "";
        if ("depart".equals(type)) return "Vyjeďte" + (name.length() > 0 ? " po " + name : "");
        if ("arrive".equals(type)) return "Cíl";
        if ("waypoint".equals(type)) return "Průjezdní bod " + (leg + 1);
        if (type.startsWith("roundabout") || type.startsWith("rotary")) return exit > 0 ? "Na kruhovém objezdu vyjeďte " + exit + ". výjezdem" + on : "Vjeďte na kruhový objezd";
        if (type.startsWith("exit")) return "Vyjeďte z kruhového objezdu" + on;
        if ("uturn".equals(mod)) return "Otočte se" + on;
        if ("fork".equals(type)) return "Na rozcestí se držte " + (mod.contains("left") ? "vlevo" : "vpravo") + on;
        if ("merge".equals(type)) return "Připojte se" + on;
        if ("on ramp".equals(type)) return "Najeďte " + side(mod) + on;
        if ("off ramp".equals(type)) return "Sjeďte " + side(mod) + on;
        if ("end of road".equals(type)) return "Na konci silnice odbočte " + side(mod) + on;
        if ("new name".equals(type) || "continue".equals(type)) return mod.equals("straight") || mod.length() == 0 ? "Pokračujte" + on : "Pokračujte " + side(mod) + on;
        if (mod.equals("straight")) return "Jeďte rovně" + on;
        return "Odbočte " + side(mod) + on;
    }

    /** Google/OSRM polyline (precision 1e5 nebo 1e6). */
    static List<double[]> decodePolyline(String s, double prec) {
        List<double[]> out = new ArrayList<double[]>();
        int i = 0, lat = 0, lon = 0;
        while (i < s.length()) {
            int[] v = new int[2];
            for (int k = 0; k < 2; k++) {
                int res = 0, sh = 0, b;
                do { b = s.charAt(i++) - 63; res |= (b & 0x1f) << sh; sh += 5; } while (b >= 0x20 && i < s.length());
                v[k] = (res & 1) != 0 ? ~(res >> 1) : res >> 1;
            }
            lat += v[0]; lon += v[1];
            out.add(new double[] { lat / prec, lon / prec });
        }
        return out;
    }

    // ------------------------------------------------------------ bez internetu: A* po ulozenych silnicich OSM

    private static final class Node { double x, y; List<int[]> adj = new ArrayList<int[]>(); }   // adj: {soused, cesta}

    /** Nahradni trasa z dlazdic OsmLayer v okoli bodu (jen co uz je v pameti/telefonu). */
    static boolean offline(RoutePlan p, OsmLayer osm) {
        if (osm == null) return false;
        double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
        for (RoutePlan.Wp w : p.wps) { double[] q = OsmLayer.w20(w.lat, w.lon); x0 = Math.min(x0, q[0]); y0 = Math.min(y0, q[1]); x1 = Math.max(x1, q[0]); y1 = Math.max(y1, q[1]); }
        double mPx = 156543.03392 * Math.cos(Math.toRadians(p.wps.get(0).lat)) / (1 << OsmLayer.ZW);   // metru na px z20
        double margin = 800 / mPx;
        List<OsmLayer.Tile> tiles = osm.loaded(x0 - margin, y0 - margin, x1 + margin, y1 + margin);
        if (tiles.isEmpty()) return false;
        boolean foot = "foot".equals(p.profile), bike = "bike".equals(p.profile);
        Map<Long, Integer> idx = new HashMap<Long, Integer>();
        List<Node> nodes = new ArrayList<Node>();
        List<String> names = new ArrayList<String>();
        List<Float> cost = new ArrayList<Float>();
        for (OsmLayer.Tile t : tiles) for (OsmLayer.Road r : t.r) {
            if (!foot && r.kind == 6 && !bike) continue;            // auto: ne pesiny
            if (foot && r.kind == 0) continue;                       // pesky: ne dalnice
            float f = foot ? (r.kind >= 5 ? 0.9f : r.kind <= 2 ? 1.3f : 1f) : bike ? (r.kind <= 1 ? 1.5f : r.kind == 6 ? 1.1f : 1f)
                    : new float[] { 0.6f, 0.75f, 0.85f, 0.95f, 1.1f, 1.6f, 3f }[r.kind];
            int ri = names.size(); names.add(r.name); cost.add(f);
            int prev = -1;
            for (int i = 0; i < r.x.length; i++) {
                long k = (Math.round(r.x[i]) << 32) ^ (Math.round(r.y[i]) & 0xFFFFFFFFL);
                Integer id = idx.get(k);
                if (id == null) { Node nd = new Node(); nd.x = r.x[i]; nd.y = r.y[i]; id = nodes.size(); nodes.add(nd); idx.put(k, id); }
                if (prev >= 0 && prev != id) { nodes.get(prev).adj.add(new int[] { id, ri }); nodes.get(id).adj.add(new int[] { prev, ri }); }
                prev = id;
            }
        }
        if (nodes.size() < 2) return false;
        List<double[]> geo = new ArrayList<double[]>();
        List<Integer> roadOf = new ArrayList<Integer>();
        for (int w = 0; w + 1 < p.wps.size(); w++) {
            int a = nearest(nodes, p.wps.get(w), mPx), b = nearest(nodes, p.wps.get(w + 1), mPx);
            if (a < 0 || b < 0) return false;
            List<int[]> path = astar(nodes, cost, a, b, foot ? 0.9 : bike ? 1 : 0.6);
            if (path == null) return false;
            if (geo.isEmpty()) { Node s = nodes.get(a); geo.add(new double[] { s.x, s.y }); roadOf.add(path.isEmpty() ? -1 : path.get(0)[1]); }
            for (int[] e : path) { Node q = nodes.get(e[0]); geo.add(new double[] { q.x, q.y }); roadOf.add(e[1]); }
        }
        int n = geo.size();
        if (n < 2) return false;
        double[] la = new double[n], lo = new double[n];
        for (int i = 0; i < n; i++) { la[i] = latW(geo.get(i)[1]); lo[i] = lonW(geo.get(i)[0]); }
        p.steps.clear();
        p.setGeometry(la, lo, null);
        // pokyny: start, zatoceni nad 35 st v krizovatkach, prujezdni body, cil
        RoutePlan.Step s0 = new RoutePlan.Step();
        s0.lat = la[0]; s0.lon = lo[0]; s0.at = 0; s0.icon = RoutePlan.I_DEPART;
        String n0 = roadOf.size() > 1 && roadOf.get(1) >= 0 ? names.get(roadOf.get(1)) : "";
        s0.text = "Vyjeďte" + (n0.length() > 0 ? " po " + n0 : "");
        p.steps.add(s0);
        for (int i = 1; i + 1 < n; i++) {
            double b1 = RoutePlan.bearing(la[i - 1], lo[i - 1], la[i], lo[i]), b2 = RoutePlan.bearing(la[i], lo[i], la[i + 1], lo[i + 1]);
            double turn = ((b2 - b1 + 540) % 360) - 180;
            boolean nameChange = !names.get(Math.max(0, roadOf.get(i + 1))).equals(names.get(Math.max(0, roadOf.get(i))));
            if (Math.abs(turn) < 35 || !nameChange && Math.abs(turn) < 70) continue;
            RoutePlan.Step st = new RoutePlan.Step();
            st.lat = la[i]; st.lon = lo[i]; st.at = p.gCum[i];
            String nm = roadOf.get(i + 1) >= 0 ? names.get(roadOf.get(i + 1)) : "";
            st.icon = RoutePlan.turnIcon(turn);
            st.text = (Math.abs(turn) < 45 ? "Držte se " : "Odbočte ") + RoutePlanText.turn(turn) + (nm.length() > 0 ? " na " + nm : "");
            p.steps.add(st);
        }
        for (int k = 1; k + 1 < p.wps.size(); k++) {
            RoutePlan.Step st = new RoutePlan.Step();
            st.lat = p.wps.get(k).lat; st.lon = p.wps.get(k).lon; st.at = p.wpAt[k]; st.icon = RoutePlan.I_WAYPOINT; st.text = "Průjezdní bod " + (k + 1);
            p.steps.add(st);
        }
        RoutePlan.Step se = new RoutePlan.Step();
        se.lat = la[n - 1]; se.lon = lo[n - 1]; se.at = p.dist; se.icon = RoutePlan.I_ARRIVE; se.text = "Cíl";
        p.steps.add(se);
        java.util.Collections.sort(p.steps, new java.util.Comparator<RoutePlan.Step>() {
            public int compare(RoutePlan.Step a, RoutePlan.Step b) { return Double.compare(a.at, b.at); }
        });
        double v = "foot".equals(p.profile) ? 1.3 : "bike".equals(p.profile) ? 4.5 : 11;
        p.dur = p.dist / v;
        p.src = "offline";
        return true;
    }

    /** Text smeru (sdileny s RoutePlan). */
    static final class RoutePlanText {
        static String turn(double t) {
            double a = Math.abs(t);
            String s = t > 0 ? "vpravo" : "vlevo";
            return a < 45 ? s : a < 120 ? s : "ostře " + s;
        }
    }

    private static int nearest(List<Node> nodes, RoutePlan.Wp w, double mPx) {
        double[] q = OsmLayer.w20(w.lat, w.lon);
        int best = -1; double bd = 400 / mPx;                    // do 400 m
        for (int i = 0; i < nodes.size(); i++) {
            Node nd = nodes.get(i);
            if (nd.adj.isEmpty()) continue;
            double dd = Math.hypot(nd.x - q[0], nd.y - q[1]);
            if (dd < bd) { bd = dd; best = i; }
        }
        return best;
    }

    /** A*: vraci hrany {uzel, cesta} od a (bez a) do b. */
    private static List<int[]> astar(List<Node> nodes, List<Float> cost, int a, int b, double minCost) {
        int n = nodes.size();
        final double[] g = new double[n], f = new double[n];
        int[] from = new int[n], via = new int[n];
        java.util.Arrays.fill(g, Double.MAX_VALUE);
        java.util.Arrays.fill(from, -1);
        boolean[] closed = new boolean[n];
        Node tb = nodes.get(b);
        PriorityQueue<double[]> pq = new PriorityQueue<double[]>(64, new java.util.Comparator<double[]>() {
            public int compare(double[] x, double[] y) { return Double.compare(x[0], y[0]); }
        });
        g[a] = 0;
        pq.add(new double[] { Math.hypot(nodes.get(a).x - tb.x, nodes.get(a).y - tb.y) * minCost, a });
        int iter = 0;
        while (!pq.isEmpty() && iter++ < 400000) {
            int u = (int) pq.poll()[1];
            if (closed[u]) continue;
            closed[u] = true;
            if (u == b) break;
            Node nu = nodes.get(u);
            for (int[] e : nu.adj) {
                int v = e[0];
                if (closed[v]) continue;
                Node nv = nodes.get(v);
                double ng = g[u] + Math.hypot(nv.x - nu.x, nv.y - nu.y) * cost.get(e[1]);
                if (ng < g[v]) { g[v] = ng; from[v] = u; via[v] = e[1]; pq.add(new double[] { ng + Math.hypot(nv.x - tb.x, nv.y - tb.y) * minCost, v }); }
            }
        }
        if (a != b && from[b] < 0) return null;
        List<int[]> path = new ArrayList<int[]>();
        for (int v = b; v != a; v = from[v]) path.add(0, new int[] { v, via[v] });
        return path;
    }

    private static double lonW(double wx) { return wx / (256.0 * (1 << OsmLayer.ZW)) * 360 - 180; }
    private static double latW(double wy) { double n = Math.PI - 2 * Math.PI * wy / (256.0 * (1 << OsmLayer.ZW)); return Math.toDegrees(Math.atan(Math.sinh(n))); }

    // ------------------------------------------------------------ adresy (Nominatim)

    private static synchronized void politeWait() {
        long w = 1100 - (System.currentTimeMillis() - lastNominatim);
        if (w > 0) try { Thread.sleep(w); } catch (InterruptedException ignored) { }
        lastNominatim = System.currentTimeMillis();
    }

    /** Hledani adresy / mista (prednostne v okoli lat/lon). */
    public static void search(final String q, final double nearLat, final double nearLon, final Found cb) {
        new Thread("geocode") {
            public void run() {
                List<Place> out = new ArrayList<Place>();
                try {
                    politeWait();
                    String u = "https://nominatim.openstreetmap.org/search?format=jsonv2&addressdetails=1&limit=10&accept-language=cs&q=" + URLEncoder.encode(q, "UTF-8");
                    if (!Double.isNaN(nearLat)) u += String.format(Locale.US, "&viewbox=%.4f,%.4f,%.4f,%.4f", nearLon - 1.5, nearLat + 1, nearLon + 1.5, nearLat - 1);
                    JSONArray a = new JSONArray(get(u, 15000));
                    for (int i = 0; i < a.length(); i++) {
                        JSONObject o = a.getJSONObject(i);
                        Place pl = new Place();
                        pl.lat = o.optDouble("lat"); pl.lon = o.optDouble("lon");
                        String[] nm = shortName(o);
                        pl.name = nm[0]; pl.detail = nm[1];
                        out.add(pl);
                    }
                    cb.found(out, out.isEmpty() ? "nic nenalezeno" : null);
                } catch (Exception e) { cb.found(out, "hledání adres nedostupné: " + e.getMessage()); }
            }
        }.start();
    }

    /** Adresa mista (zpetne geokodovani). */
    public static void reverse(final double lat, final double lon, final Found cb) {
        new Thread("geocode") {
            public void run() {
                List<Place> out = new ArrayList<Place>();
                try {
                    politeWait();
                    String u = String.format(Locale.US, "https://nominatim.openstreetmap.org/reverse?format=jsonv2&addressdetails=1&zoom=18&accept-language=cs&lat=%.6f&lon=%.6f", lat, lon);
                    JSONObject o = new JSONObject(get(u, 15000));
                    if (o.has("error")) throw new Exception(o.optString("error"));
                    Place pl = new Place();
                    pl.lat = lat; pl.lon = lon;
                    String[] nm = shortName(o);
                    pl.name = nm[0]; pl.detail = nm[1];
                    out.add(pl);
                    cb.found(out, null);
                } catch (Exception e) { cb.found(out, "adresa nedostupná: " + e.getMessage()); }
            }
        }.start();
    }

    /** {kratky nazev (ulice c.p. / misto), obec a zbytek}. */
    static String[] shortName(JSONObject o) {
        JSONObject a = o.optJSONObject("address");
        String disp = o.optString("display_name", "");
        if (a == null) return new String[] { disp, "" };
        String road = first(a, "road", "pedestrian", "footway", "path", "square", "place", "hamlet");
        String hn = a.optString("house_number", "");
        String city = first(a, "city", "town", "village", "municipality", "suburb");
        String nm = o.optString("name", "");
        String main;
        if (road.length() > 0) main = road + (hn.length() > 0 ? " " + hn : "");
        else if (nm.length() > 0) main = nm;
        else main = city.length() > 0 ? city : disp;
        if (nm.length() > 0 && !main.startsWith(nm) && road.length() > 0) main = nm + ", " + main;
        String det = city;
        String pc = a.optString("postcode", "");
        if (pc.length() > 0) det = pc + " " + det;
        String cty = a.optString("country", "");
        if (cty.length() > 0 && !"Česko".equals(cty)) det += (det.length() > 0 ? ", " : "") + cty;
        return new String[] { main, det.trim() };
    }

    private static String first(JSONObject a, String... k) {
        for (String s : k) { String v = a.optString(s, ""); if (v.length() > 0) return v; }
        return "";
    }
}
