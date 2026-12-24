package cz.maros.phonemodule;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Záznamník trasy pro přesné opakování měření (robot, RC auto – venku i uvnitř).
 *
 * Záznam: při jízdě (ručně i autonomně) se ukládá poloha ze SLAM (x, y [m], kurz [°]) a zároveň GPS/RTK (lat, lon, přesnost),
 * bod po posunu o 0,25 m nebo otočení o 15°. Body měření (např. 3D sken lidarem D800) se označí značkou.
 * Opakování: trasa se zjednoduší (Douglas–Peucker 5 cm) a předá navigaci (NavCore: SLAM + DWA objíždí překážky lidarem).
 * Navázání: z místa, kde robot stojí, se najde nejbližší bod trasy se stejným směrem jízdy (rozdíl kurzu < 90°) a jede se od něj.
 * Uložení: MAROS/missions/&lt;název&gt;/route.txt, každý průjezd s vlastním mračnem v runs/&lt;čas&gt;/ (MissionRuns, CloudDiff).
 * Čistá Java (host test TeachRepeatTest).
 */
public final class TeachRepeat {
    public static final class Pt { public double x, y, th, lat = Double.NaN, lon = Double.NaN, acc = Double.NaN; public long t; public String mark; }
    public static final class Route {
        public String name = "trasa", map = ""; public long created; public final List<Pt> pts = new ArrayList<Pt>();
        public double length() { double L = 0; for (int i = 1; i < pts.size(); i++) L += Math.hypot(pts.get(i).x - pts.get(i - 1).x, pts.get(i).y - pts.get(i - 1).y); return L; }
        public int marks() { int n = 0; for (Pt p : pts) if (p.mark != null) n++; return n; }
    }

    public static final double STEP_M = 0.25, STEP_DEG = 15;
    public final File root;
    Route rec; Pt last;
    public TeachRepeat(File root) { this.root = root; }

    public synchronized boolean recording() { return rec != null; }
    public synchronized Route current() { return rec; }
    public synchronized void start(String name, String mapVersion, long now) {
        rec = new Route(); rec.name = clean(name); rec.map = mapVersion == null ? "" : mapVersion; rec.created = now; last = null;
    }
    /** Poloha z řídicí smyčky (10–25 Hz). lat/lon NaN = bez GPS. */
    public synchronized void feed(double x, double y, double th, double lat, double lon, double acc, long now) {
        if (rec == null || Double.isNaN(x) || Double.isNaN(y)) return;
        if (last != null && Math.hypot(x - last.x, y - last.y) < STEP_M && Math.abs(wrap(th - last.th)) < STEP_DEG) return;
        Pt p = new Pt(); p.x = x; p.y = y; p.th = th; p.lat = lat; p.lon = lon; p.acc = acc; p.t = now;
        rec.pts.add(p); last = p;
    }
    /** Značka (bod měření) na aktuální poloze. */
    public synchronized boolean mark(String kind, double x, double y, double th, double lat, double lon, long now) {
        if (rec == null) return false;
        Pt p = new Pt(); p.x = x; p.y = y; p.th = th; p.lat = lat; p.lon = lon; p.t = now; p.mark = kind == null || kind.isEmpty() ? "mereni" : clean(kind);
        rec.pts.add(p); last = p; return true;
    }
    /** Konec záznamu: uloží a vrátí trasu (null = nic nezaznamenáno). */
    public synchronized Route stop() throws Exception {
        Route r = rec; rec = null; last = null;
        if (r == null || r.pts.size() < 2) return null;
        save(r); return r;
    }

    // ---------------------------------------------------------------- opakování
    /** Index bodu, od kterého navázat: nejbližší se stejným směrem jízdy; mimo trasu dál než maxDist = -1. */
    public static int resumeIndex(Route r, double x, double y, double th, double maxDist) {
        int best = -1; double bd = 1e18;
        for (int i = 0; i < r.pts.size(); i++) {
            Pt p = r.pts.get(i); double d = Math.hypot(p.x - x, p.y - y);
            if (d > maxDist) continue;
            double hd = Math.abs(wrap(headingAt(r, i) - th)), cost = d + (hd > 90 ? 1e6 : hd / 90.0 * 0.5);
            if (cost < bd) { bd = cost; best = i; }
        }
        if (best >= 0 && bd >= 1e6) return -1;
        return best;
    }
    static double headingAt(Route r, int i) {
        int a = Math.max(0, i - 1), b = Math.min(r.pts.size() - 1, i + 1); if (a == b) return r.pts.get(i).th;
        Pt p = r.pts.get(a), q = r.pts.get(b);
        return Math.hypot(q.x - p.x, q.y - p.y) < 0.05 ? r.pts.get(i).th : Math.toDegrees(Math.atan2(q.x - p.x, q.y - p.y));
    }
    /** Body pro navigaci od indexu (zjednodušené, ale značky měření zůstanou jako vrcholy). */
    public static List<double[]> toNav(Route r, int from, double eps) {
        List<double[]> in = new ArrayList<double[]>(); List<Boolean> keep = new ArrayList<Boolean>();
        for (int i = Math.max(0, from); i < r.pts.size(); i++) { Pt p = r.pts.get(i); in.add(new double[] { p.x, p.y }); keep.add(p.mark != null); }
        if (in.size() < 3) return in;
        boolean[] k = new boolean[in.size()]; k[0] = k[in.size() - 1] = true;
        for (int i = 0; i < k.length; i++) if (keep.get(i)) k[i] = true;
        int a = 0;
        for (int b = 1; b < k.length; b++) if (k[b]) { dp(in, a, b, eps, k); a = b; }
        List<double[]> out = new ArrayList<double[]>();
        for (int i = 0; i < k.length; i++) if (k[i]) out.add(in.get(i));
        return out;
    }
    static void dp(List<double[]> p, int a, int b, double eps, boolean[] k) {
        if (b - a < 2) return;
        double[] A = p.get(a), B = p.get(b); double dx = B[0] - A[0], dy = B[1] - A[1], L = Math.max(1e-9, Math.hypot(dx, dy));
        int m = -1; double md = eps;
        for (int i = a + 1; i < b; i++) { double[] q = p.get(i); double d = Math.abs((q[0] - A[0]) * dy - (q[1] - A[1]) * dx) / L; if (d > md) { md = d; m = i; } }
        if (m < 0) return;
        k[m] = true; dp(p, a, m, eps, k); dp(p, m, b, eps, k);
    }

    /** Trasa naplánovaná v telefonu (simulace / body na mapě): body v SLAM souřadnicích (xy) a volitelně GPS; kurz z následujícího bodu. */
    public static Route planned(String name, List<double[]> xy, List<double[]> ll, List<String> marks, long now) {
        Route r = new Route(); r.name = clean(name); r.created = now;
        for (int i = 0; i < xy.size(); i++) {
            Pt p = new Pt(); p.x = xy.get(i)[0]; p.y = xy.get(i)[1]; p.t = now;
            int j = i + 1 < xy.size() ? i + 1 : i - 1;
            p.th = j >= 0 && j < xy.size() ? (Math.toDegrees(Math.atan2((xy.get(Math.max(i, j))[0] - xy.get(Math.min(i, j))[0]), (xy.get(Math.max(i, j))[1] - xy.get(Math.min(i, j))[1]))) + 360) % 360 : 0;
            if (ll != null && i < ll.size()) { p.lat = ll.get(i)[0]; p.lon = ll.get(i)[1]; }
            String m = marks != null && i < marks.size() ? marks.get(i) : null; p.mark = m == null || m.isEmpty() ? null : clean(m);
            r.pts.add(p);
        }
        return r;
    }
    /** Má trasa zeměpisné body (všechny)? Pak jde jet i bez SLAM podle RTK / fúze. */
    public static boolean hasGeo(Route r) { if (r.pts.size() < 2) return false; for (Pt p : r.pts) if (Double.isNaN(p.lat) || Double.isNaN(p.lon) || (p.lat == 0 && p.lon == 0)) return false; return true; }
    public static List<double[]> geoList(Route r) { List<double[]> o = new ArrayList<double[]>(); for (Pt p : r.pts) o.add(new double[] { p.lat, p.lon }); return o; }
    public static List<Boolean> markList(Route r) { List<Boolean> o = new ArrayList<Boolean>(); for (Pt p : r.pts) o.add(p.mark != null); return o; }
    /** Zeměpisné body -> místní metry od prvního bodu (x východ, y sever) pro trasu bez SLAM. */
    public static double[] geoToLocal(double lat, double lon, double lat0, double lon0) { return new double[] { (lon - lon0) * 111320.0 * Math.cos(Math.toRadians(lat0)), (lat - lat0) * 111320.0 }; }
    /** Zeměpisné body -> SLAM přes georeferenci (x0, y0 ↔ lat, lon; rot = světový azimut − SLAM kurz). */
    public static double[] geoToSlam(double lat, double lon, double x0, double y0, double gLat, double gLon, double rot) {
        double e = (lon - gLon) * 111320.0 * Math.cos(Math.toRadians(gLat)), n = (lat - gLat) * 111320.0, r = Math.toRadians(rot);
        // svět = R(rot)·(slam − s0): e = vx·cos r + vy·sin r, n = −vx·sin r + vy·cos r  →  inverze
        double vx = e * Math.cos(r) - n * Math.sin(r), vy = e * Math.sin(r) + n * Math.cos(r);
        return new double[] { x0 + vx, y0 + vy };
    }
    public synchronized boolean delete(String name) {
        File d = dir(name); if (!d.isDirectory()) return false;
        return rm(d);
    }
    static boolean rm(File f) { File[] c = f.listFiles(); if (c != null) for (File x : c) rm(x); return f.delete(); }
    /** Místa se skeny (i bez trasy, např. sken z ruky). */
    public synchronized List<String> places() {
        List<String> out = new ArrayList<String>(); File[] fs = root.listFiles();
        if (fs != null) for (File d : fs) if (new File(d, "runs").isDirectory() && !new File(d, "route.txt").isFile()) out.add(d.getName());
        java.util.Collections.sort(out); return out;
    }

    // ---------------------------------------------------------------- soubory
    public File dir(String name) { return new File(root, clean(name)); }
    public synchronized void save(Route r) throws Exception {
        File d = dir(r.name); d.mkdirs();
        File f = new File(d, "route.txt"), tmp = new File(d, "route.txt.part");
        Writer w = new OutputStreamWriter(new FileOutputStream(tmp), "UTF-8");
        try {
            w.write("MTR1 " + r.created + " " + (r.map.isEmpty() ? "-" : clean(r.map)) + "\n");
            for (Pt p : r.pts) w.write(String.format(Locale.US, "%.3f %.3f %.1f %.8f %.8f %.2f %d %s\n", p.x, p.y, p.th, p.lat, p.lon, p.acc, p.t, p.mark == null ? "-" : p.mark));
        } finally { w.close(); }
        if (f.exists()) f.delete();
        if (!tmp.renameTo(f)) throw new Exception("nejde uložit trasu");
    }
    public synchronized Route load(String name) throws Exception {
        File f = new File(dir(name), "route.txt"); if (!f.isFile()) return null;
        BufferedReader br = new BufferedReader(new InputStreamReader(new FileInputStream(f), "UTF-8"));
        try {
            String h = br.readLine(); if (h == null || !h.startsWith("MTR1")) return null;
            String[] hp = h.split(" "); Route r = new Route(); r.name = clean(name);
            if (hp.length > 1) try { r.created = Long.parseLong(hp[1]); } catch (NumberFormatException ignored) { }
            if (hp.length > 2 && !"-".equals(hp[2])) r.map = hp[2];
            for (String l; (l = br.readLine()) != null; ) {
                String[] a = l.trim().split(" "); if (a.length < 8) continue;
                Pt p = new Pt(); p.x = Double.parseDouble(a[0]); p.y = Double.parseDouble(a[1]); p.th = Double.parseDouble(a[2]);
                p.lat = Double.parseDouble(a[3]); p.lon = Double.parseDouble(a[4]); p.acc = Double.parseDouble(a[5]); p.t = Long.parseLong(a[6]); p.mark = "-".equals(a[7]) ? null : a[7];
                r.pts.add(p);
            }
            return r;
        } finally { br.close(); }
    }
    public synchronized List<String> list() {
        List<String> out = new ArrayList<String>(); File[] fs = root.listFiles();
        if (fs != null) for (File d : fs) if (new File(d, "route.txt").isFile()) out.add(d.getName());
        java.util.Collections.sort(out); return out;
    }
    static String clean(String s) { String c = s == null ? "" : s.trim().replaceAll("[^\\p{L}\\p{N}._-]+", "_"); return c.isEmpty() ? "trasa" : c.length() > 60 ? c.substring(0, 60) : c; }
    static double wrap(double a) { a %= 360; if (a > 180) a -= 360; if (a < -180) a += 360; return a; }
}
