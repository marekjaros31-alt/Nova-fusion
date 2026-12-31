package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Mise pro aplikaci Litchi (DJI Mavic Pro a dalsi): zapis a cteni CSV pro Litchi Mission Hub. Cista Java (test MavicTest).
 * Primky = "Straight Lines": dron v kazdem bode zastavi a udela akce. Krivky = "Curved Turns": body proleti obloukem o velikosti curvesize, akce se neprovedou.
 */
public final class Litchi {
    private Litchi() { }
    /** Bodu v jedne misi (pametovy limit firmwaru Mavicu Pro), vzdalenost sousednich bodu [m]. */
    public static final int MAX = 99; static final double GAP = 1, FAR = 1999, TOL = 0.5; static final int ACT = 15;
    public static final class Row { public double lat, lon, alt, hdg, curve = 0.2, speed; public int dir; public double e, n; public final List<int[]> act = new ArrayList<int[]>(); }

    static boolean curved(FlightPlan f) { return f.curve != FlightPlan.C_LINE; }
    /** Body mise. Kola se rozepisou za sebe, krivka se nahradi body s oblouky do 0,5 m od planu. */
    public static List<Row> rows(Traj t) {
        FlightPlan f = t.f; if (t.n < 2) throw new IllegalArgumentException("Plán potřebuje aspoň dva body");
        if (f.world != 0) throw new IllegalArgumentException("Trasa je na cvičné mapě, nejdřív ji umísti do reality");
        if (f.veh != FlightPlan.V_MAVIC) throw new IllegalArgumentException("Export pro Litchi je jen pro Mavic. Zkopíruj trasu do režimu Mavic (Soubor › Zkopírovat trasu do jiného režimu)");
        if (f.altRef == FlightPlan.AGL && (t.U == null || t.noTerrain)) throw new IllegalArgumentException("Výška nad terénem: v telefonu chybí výšková data. Otevři místo s internetem, nebo přepni výšky na „nad startem“.");
        return build(t);
    }
    static List<Row> build(Traj t) {
        FlightPlan f = t.f; boolean cv = curved(f), line = !cv && f.altRef == FlightPlan.REL; int np = f.pts.size(); boolean shut = Math.hypot(t.E[0] - t.E[t.n - 1], t.N[0] - t.N[t.n - 1]) < GAP; int room = (MAX - 1) / f.loops;
        if (line && np + (f.loops - 1) * (np - (shut ? 1 : 0)) > MAX || room < 2) throw new IllegalArgumentException("Mise má s koly moc bodů, do Mavicu se vejde " + MAX + ". Uber kola nebo body");
        int[] ix; if (line) { ix = new int[np]; for (int i = 0; i < np; i++) ix[i] = t.idx(t.ptS[i]); } else ix = thin(t, t.simplify(room, cv ? 0.25 : 0.5));
        List<Row> o = new ArrayList<Row>();
        for (int k = 0; k < f.loops; k++) for (int q = 0; q < ix.length; q++) {
            if (k > 0 && q == 0 && shut) continue; int i = ix[q]; Row r = new Row(); r.lat = f.lat(t.N[i]); r.lon = f.lon(t.E[i]); r.e = t.E[i]; r.n = t.N[i]; r.alt = PlanIo.rel(t, i); if (line) { r.lat = f.pts.get(q).lat; r.lon = f.pts.get(q).lon; }
            boolean end = q == ix.length - 1; int b = end ? shut && ix.length > 1 ? ix[1] : i : ix[q + 1], a = end && shut ? 0 : i; double v = 0; int c = 0; for (int j = a; j <= b; j++) { if (cv) v += t.V[j]; else v = Math.max(v, t.V[j]); c++; }
            if (cv) v /= Math.max(1, c); if (end && !shut || v <= 0) v = f.speed; r.speed = Math.max(1, Math.min(Mavic.V_MISSION, v)); r.hdg = t.Y[i];
            if (!cv) for (int j = 0; j < np; j++) if (f.pts.get(j).hold > 0 && Math.abs(t.ptS[j] - t.S[i]) <= t.ds) { int ms = f.pts.get(j).hold * 1000; while (ms > 0 && r.act.size() < ACT - 1) { r.act.add(new int[] { 0, Math.min(ms, 30000) }); ms -= 30000; } }
            o.add(r);
        }
        for (int i = 0; i + 1 < o.size(); i++) o.get(i).dir = ((o.get(i + 1).hdg - o.get(i).hdg + 540) % 360) - 180 < 0 ? 1 : 0;
        if (cv) for (int i = 1; i + 1 < o.size(); i++) { Row a = o.get(i - 1), b = o.get(i), c = o.get(i + 1); double[] p = { b.e - a.e, b.n - a.n, b.alt - a.alt }, q = { c.e - b.e, c.n - b.n, c.alt - b.alt }; double lp = len(p), lq = len(q), th = Math.acos(Math.max(-1, Math.min(1, (p[0] * q[0] + p[1] * q[1] + p[2] * q[2]) / Math.max(1e-9, lp * lq))));
            b.curve = Math.max(0.2, Math.min(0.45 * Math.min(lp, lq), TOL / Math.max(1e-6, Math.tan(th / 4)))); }
        else if (f.shot == FlightPlan.S_VIDEO && o.size() > 1) { o.get(0).act.add(0, new int[] { 2, 0 }); o.get(o.size() - 1).act.add(new int[] { 3, 0 }); }
        return o;
    }
    private static double len(double[] a) { return Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }
    /** Vynecha body blizsi nez GAP k predchozimu (Litchi je odmitne); posledni zustava. */
    private static int[] thin(Traj t, int[] k) {
        List<Integer> o = new ArrayList<Integer>(); for (int i : k) if (o.isEmpty() || d(t, o.get(o.size() - 1), i) >= GAP) o.add(i); int l = k[k.length - 1];
        if (o.get(o.size() - 1) != l) { if (o.size() > 1) o.set(o.size() - 1, l); else o.add(l); } int[] r = new int[o.size()]; for (int i = 0; i < r.length; i++) r[i] = o.get(i); return r;
    }
    private static double d(Traj t, int a, int b) { return len(new double[] { t.E[a] - t.E[b], t.N[a] - t.N[b], PlanIo.rel(t, a) - PlanIo.rel(t, b) }); }

    static void check(Traj t, List<Traj.Issue> o) {
        FlightPlan f = t.f; boolean cv = curved(f); List<Row> r; try { r = build(t); } catch (IllegalArgumentException e) { o.add(new Traj.Issue(true, e.getMessage(), 0)); return; }
        for (int i = 1; i < r.size(); i++) { Row a = r.get(i - 1), b = r.get(i); double d = len(new double[] { a.e - b.e, a.n - b.n, a.alt - b.alt }); if (d < 0.6 || d > FAR) { o.add(new Traj.Issue(true, String.format(Locale.US, "Body mise %d a %d jsou od sebe %.1f m, Litchi bere 0,6 až %.0f m", i, i + 1, d, FAR), 0)); break; } }
        for (int i = 0; i < t.n; i++) { double h = PlanIo.rel(t, i); if (h > 500 || h < -200) { o.add(new Traj.Issue(true, "Litchi bere výšky od −200 do 500 m nad startem", t.S[i])); break; } }
        if (cv) { for (int i = 0; i < f.pts.size(); i++) if (f.pts.get(i).hold > 0) { o.add(new Traj.Issue(false, "Na křivce Mavic nečeká – čekání v bodě " + (i + 1) + " se přeskočí. Pro čekání zvol Přímky", t.ptS[i])); break; } if (f.shot == FlightPlan.S_VIDEO) o.add(new Traj.Issue(false, "Na křivce se video samo nezapne, spusť ho na ovladači před misí", 0)); }
    }

    // ------------------------------------------------------------ zapis
    public static String write(Traj t) {
        FlightPlan f = t.f; List<Row> l = rows(t); boolean poi = f.yawMode == FlightPlan.Y_POI && !Double.isNaN(f.poiLat); StringBuilder s = new StringBuilder("latitude,longitude,altitude(m),heading(deg),curvesize(m),rotationdir,gimbalmode,gimbalpitchangle");
        for (int i = 1; i <= ACT; i++) s.append(",actiontype").append(i).append(",actionparam").append(i); s.append(",altitudemode,speed(m/s),poi_latitude,poi_longitude,poi_altitude(m),poi_altitudemode,photo_timeinterval,photo_distinterval\n");
        for (Row r : l) {
            s.append(String.format(Locale.US, "%.8f,%.8f,%.2f,%.1f,%.2f,%d,%d,%.0f", r.lat, r.lon, r.alt, r.hdg >= 359.95 ? 0 : r.hdg, r.curve, r.dir, poi ? 1 : 2, poi ? 0 : f.gimbal));
            for (int i = 0; i < ACT; i++) { int[] a = i < r.act.size() ? r.act.get(i) : null; s.append(a == null ? ",-1,0" : "," + a[0] + "," + a[1]); }
            s.append(String.format(Locale.US, ",0,%.2f,%s,%.2f,0,-1,%s\n", r.speed, poi ? String.format(Locale.US, "%.8f,%.8f", f.poiLat, f.poiLon) : "0,0", poi ? f.poiAlt : 0, f.shot > 0 ? String.format(Locale.US, "%.1f", f.shot) : "-1"));
        }
        return s.toString();
    }
    /** Co v Litchi po importu nastavit rucne (v souboru to neni). */
    public static String howto(FlightPlan f) {
        return "1. Na počítači otevři flylitchi.com/hub a přihlas se stejným účtem jako v aplikaci.\n2. Missions › Import a vyber soubor.\n3. Settings nastav:\n   • Path Mode: " + (curved(f) ? "Curved Turns" : "Straight Lines") + "\n   • Heading Mode: Custom (WD)\n   • Finish Action: " + (f.end == FlightPlan.E_RTH ? "RTH" : f.end == FlightPlan.E_LAND ? "Land" : "None (zůstane viset)")
                + "\n4. Zkontroluj body a výšky na mapě a misi ulož (Save).\n5. V aplikaci Litchi na telefonu u ovladače ji otevři v režimu Waypoint a spusť.\n\nVýšky platí od místa vzletu, startuj tam, kde má plán start. Přepínač na ovladači nech v RC, přes Wi‑Fi mise nejdou.";
    }

    // ------------------------------------------------------------ cteni
    static boolean is(String head) { String h = head.toLowerCase(Locale.ROOT); return h.contains("latitude") && h.contains("curvesize"); }
    static FlightPlan read(String s) {
        String[] ln = s.split("\r?\n"), h = ln[0].toLowerCase(Locale.ROOT).split(","); FlightPlan f = FlightPlan.fresh(FlightPlan.M_DJI); f.curve = FlightPlan.C_LINE; f.end = FlightPlan.E_HOLD; double vs = 0, vm = 0; int vn = 0; boolean arc = false;
        for (int i = 1; i < ln.length; i++) {
            if (ln[i].trim().length() == 0) continue; String[] c = ln[i].split(",", -1); FlightPlan.P p; double agl;
            try {
                double al = v(h, c, "altitude(", 10); if (col(h, "altitude(ft)") >= 0) al *= 0.3048; p = PlanIo.pt(v(h, c, "latitude", Double.NaN), v(h, c, "longitude", Double.NaN), al, f.pts.size()); agl = v(h, c, "altitudemode", 0); double cs = v(h, c, "curvesize(", 0.2); if (col(h, "curvesize(ft)") >= 0) cs *= 0.3048; arc |= cs > 0.5;
                p.speed = Math.max(0, Math.min(40, v(h, c, "speed(m/s)", 0))); for (int k = 1; k <= ACT; k++) if (v(h, c, "actiontype" + k, -1) == 0) p.hold += (int) Math.round(v(h, c, "actionparam" + k, 0) / 1000);
                double a = v(h, c, "poi_latitude", 0), b = v(h, c, "poi_longitude", 0); if (Double.isNaN(f.poiLat) && FlightPlan.okLL(a, b)) { f.poiLat = a; f.poiLon = b; f.poiAlt = v(h, c, "poi_altitude(", 0) * (col(h, "poi_altitude(ft)") >= 0 ? 0.3048 : 1); f.yawMode = FlightPlan.Y_POI; }
                if (f.pts.isEmpty()) { f.gimbal = FlightPlan.num(v(h, c, "gimbalpitchangle", 0), -90, 20, 0); double q = v(h, c, "photo_distinterval", -1); if (q > 0) f.shot = q; }
            } catch (NumberFormatException e) { throw new IllegalArgumentException("Litchi řádek " + (i + 1) + " nejde přečíst"); }
            if (agl == 1) f.altRef = FlightPlan.AGL; if (p.speed > 0) { vs += p.speed; vn++; } f.pts.add(p); if (f.pts.size() > 1000) throw new IllegalArgumentException("Mise má moc bodů");
        }
        // Litchi: rychlost plati od bodu dal, tady k bodu
        for (int i = f.pts.size() - 1; i > 0; i--) f.pts.get(i).speed = f.pts.get(i - 1).speed; if (!f.pts.isEmpty()) f.pts.get(0).speed = 0; if (vn > 0) f.speed = Math.max(0.5, Math.min(Mavic.V_MISSION, vs / vn)); if (arc) f.curve = FlightPlan.C_SMOOTH; return f;
    }
    private static int col(String[] h, String n) { for (int i = 0; i < h.length; i++) if (h[i].trim().equals(n) || n.endsWith("(") && h[i].trim().startsWith(n)) return i; return -1; }
    private static double v(String[] h, String[] c, String n, double def) { int i = col(h, n); return i < 0 || i >= c.length || c[i].trim().length() == 0 ? def : Double.parseDouble(c[i].trim()); }
}
