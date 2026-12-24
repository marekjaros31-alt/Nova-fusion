package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Silniční síť simulace (čistá Java, bez Androidu – testuje se na PC).
 *
 * Z os silnic OSM, budov a parkovišť spočítá jednou (na pozadí) povrch silnic, po kterém se jezdí i který se kreslí:
 * <ul>
 * <li>výškový profil každé silnice z terénu vyhlazený podél osy, v křižovatkách sjednocený (silnice na sebe navazují),
 *     mosty rovně mezi opěrami;</li>
 * <li>vozovka rovná napříč, šířka z OSM, zúžená tak, aby nevjela do budov, volitelně upravená podle ortofota;</li>
 * <li>chodníky s obrubníkem (12 cm) v zástavbě až k fasádám, uliček parkovišť stání, plochy parkovišť a náměstí;</li>
 * <li>terén v pásu silnice srovnaný na její výšku a plynule přechází do svahu (násyp / zářez), takže silnice neplave
 *     ani se neztrácí pod terénem a auto jede po silnici, ne po původním terénu.</li>
 * </ul>
 * Dotaz {@link #probe} (druh povrchu a výška v bodě) je rychlý: mřížka úseků po 16 m.
 */
public final class RoadNet {

    public interface Dem { double h(double e, double n); }                 // výška terénu [m] nebo NaN
    /** Barva ortofota v bodě (0xFFRRGGBB) nebo 0, když není. */
    public interface Ortho { int rgb(double e, double n); }

    /** Vstupní silnice (v metrech e/n). */
    public static final class Way {
        public double[] e, n; public double w; public int kind, sidewalk = -1, service, layer;
        public boolean bridge, tunnel, track, unpaved, footSidewalk; public Object src; public long key;
    }
    /** Mnohoúhelník (parkoviště type 1, náměstí 2, budova 0). */
    public static final class Poly {
        public final double[] e, n; public final int type; final double x0, y0, x1, y1;
        /** Začátky kruhů (vodní plocha s ostrovy), null = jeden kruh. */
        public int[] ring; public int sub; public long key;
        public Poly(double[] e, double[] n, int type, int[] ring) { this(e, n, type); this.ring = ring; }
        int ringEnd(int r) { return ring == null ? e.length : r + 1 < ring.length ? ring[r + 1] : e.length; }
        int ringStart(int r) { return ring == null ? 0 : ring[r]; }
        int rings() { return ring == null ? 1 : ring.length; }
        /** Hrubý rastr 8 m: 0 venku, 1 uvnitř, 2 u kraje (přesný test) – rychlý dotaz i u velké nádrže. */
        byte[] rs; int rw, rh; static final double RC = 8;
        void raster() {
            rw = (int) Math.ceil((x1 - x0) / RC) + 1; rh = (int) Math.ceil((y1 - y0) / RC) + 1; rs = new byte[rw * rh];
            double[] xs = new double[64];
            for (int j = 0; j < rh; j++) {
                double y = y0 + (j + 0.5) * RC; int nx = 0;
                for (int r = 0; r < rings(); r++) { int a = ringStart(r), b = ringEnd(r); for (int i = a, k = b - 1; i < b; k = i++) if ((n[i] > y) != (n[k] > y)) { if (nx == xs.length) xs = Arrays.copyOf(xs, nx * 2); xs[nx++] = (e[k] - e[i]) * (y - n[i]) / (n[k] - n[i]) + e[i]; } }
                Arrays.sort(xs, 0, nx);
                for (int q = 0; q + 1 < nx; q += 2) { int i0 = (int) Math.ceil((xs[q] - x0) / RC - 0.5), i1 = (int) Math.floor((xs[q + 1] - x0) / RC - 0.5); for (int i = Math.max(0, i0); i <= Math.min(rw - 1, i1); i++) rs[j * rw + i] = 1; }
            }
            for (int r = 0; r < rings(); r++) { int a = ringStart(r), b = ringEnd(r);                 // hrany: buňky kolem označit „u kraje“
                for (int i = a; i < b; i++) { int k = i + 1 < b ? i + 1 : a; double L = Math.hypot(e[k] - e[i], n[k] - n[i]); int st = Math.max(1, (int) (L / (RC / 2)));
                    for (int q = 0; q <= st; q++) { double x = e[i] + (e[k] - e[i]) * q / st, y = n[i] + (n[k] - n[i]) * q / st; int cx = (int) ((x - x0) / RC), cy = (int) ((y - y0) / RC);
                        for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) { int u = cx + dx, v = cy + dy; if (u >= 0 && v >= 0 && u < rw && v < rh) rs[v * rw + u] = 2; } } } }
        }
        /** -1 = určitě venku daleko od kraje, 1 = uvnitř daleko od kraje, 0 = u kraje / mimo rastr (počítat přesně). */
        int quick(double x, double y) {
            if (rs == null) return 0;
            if (x < x0 - RC || x > x1 + RC || y < y0 - RC || y > y1 + RC) return -1;
            int u = (int) ((x - x0) / RC), v = (int) ((y - y0) / RC);
            if (u < 0 || v < 0 || u >= rw || v >= rh) return 0;
            byte b = rs[v * rw + u]; return b == 2 ? 0 : b == 1 ? 1 : -1;
        }
        public Poly(double[] e, double[] n, int type) {
            this.e = e; this.n = n; this.type = type;
            double a = 1e30, b = 1e30, c = -1e30, d = -1e30;
            for (int i = 0; i < e.length; i++) { a = Math.min(a, e[i]); b = Math.min(b, n[i]); c = Math.max(c, e[i]); d = Math.max(d, n[i]); }
            x0 = a; y0 = b; x1 = c; y1 = d;
        }
        boolean inside(double x, double y) {
            if (x < x0 || x > x1 || y < y0 || y > y1) return false;
            boolean in = false;
            for (int r = 0; r < rings(); r++) {
                int a = ringStart(r), b = ringEnd(r);
                for (int i = a, j = b - 1; i < b; j = i++)
                    if ((n[i] > y) != (n[j] > y) && x < (e[j] - e[i]) * (y - n[i]) / (n[j] - n[i]) + e[i]) in = !in;
            }
            return in;
        }
    }

    public static final int OUT = 0, ROAD = 1, WALK = 2, PARK = 3, PLAZA = 4, PATH = 5, RAIL = 6;
    /** Druh cesty pro železnici a tramvaj (jako v OsmLayer). */
    public static final int K_RAIL = 7, K_TRAM = 8;
    public static final double CURB = 0.12;
    /** O kolik je terén pod silnicí pod jejím povrchem (kreslí se pak čistě nad ním). */
    public static final double LOWER = 0.10;
    static final double FLAT = 1.0, CELL = 16, DS = 3.0;

    /** Zpracovaná silnice: zhuštěná osa a v každém bodě výška, poloviční šířka vozovky a šířky chodníků / stání. */
    static final class R {
        int kind, service, k; boolean bridge, flat, path, unpaved, foot, major, under, open0, open1, rail, tram;
        double[] e, n, s, z, hw, sl, sr, pl, pr; boolean[] nearJ, wall; long[] node;
        double reach; Way src;
    }

    final List<R> roads = new ArrayList<R>();
    final List<Poly> areas = new ArrayList<Poly>(), blds = new ArrayList<Poly>();
    final HashMap<Long, int[]> grid = new HashMap<Long, int[]>(), bridgeGrid = new HashMap<Long, int[]>(), areaGrid = new HashMap<Long, int[]>(), bldGrid = new HashMap<Long, int[]>();
    /** Hrany budov (x0, y0, x1, y1) a jejich mřížka – pro paprsky ke fasádám. */
    double[] be = new double[0]; int nbe; final HashMap<Long, int[]> bldEdges = new HashMap<Long, int[]>();
    /** Uzly křižovatek (klíč → [výška]) a stupeň. */
    final HashMap<Long, double[]> nodes = new HashMap<Long, double[]>();
    public double cx, cy, radius;
    public int version;
    public final Map<Long, Float> fit = new HashMap<Long, Float>();       // šířka podle ortofota pro silnici (klíč)
    public int fitted;

    // ------------------------------------------------------------------------------------------------ stavba

    /** Bijektivní promíchání (splitmix64): Long.hashCode = horní XOR dolní polovina, takže mřížka (i, j) dávala stejné
     *  hashe po celých úhlopříčkách a HashMap se zvrhla na stromy (½ času stavby sítě). Klíče se jen porovnávají, nedekódují. */
    static long mix(long z) { z = (z ^ (z >>> 30)) * 0xbf58476d1ce4e5b9L; z = (z ^ (z >>> 27)) * 0x94d049bb133111ebL; return z ^ (z >>> 31); }
    static long nkey(double e, double n) { return mix(((long) Math.round(e * 20) << 32) ^ (Math.round(n * 20) & 0xFFFFFFFFL) ^ 0x4000000000000001L); }
    public static long ckey(int i, int j) { return mix(((long) i << 32) ^ (j & 0xFFFFFFFFL)); }
    static int ci(double v) { return (int) Math.floor(v / CELL); }
    static void addCell(HashMap<Long, int[]> g, int i, int j, int v) {
        long k = ckey(i, j); int[] a = g.get(k);
        if (a == null) a = new int[] { 1, v, 0, 0 }; else { if (a[0] + 1 >= a.length) a = Arrays.copyOf(a, a.length * 2); a[++a[0]] = v; }
        g.put(k, a);
    }
    static void addBox(HashMap<Long, int[]> g, double x0, double y0, double x1, double y1, int v) {
        int i0 = ci(x0), i1 = ci(x1), j0 = ci(y0), j1 = ci(y1);
        if ((long) (i1 - i0 + 1) * (j1 - j0 + 1) > 2500) return;
        for (int i = i0; i <= i1; i++) for (int j = j0; j <= j1; j++) addCell(g, i, j, v);
    }

    /** Klíč silnice podle souřadnic (stejná cesta z více dlaždic OSM jen jednou). */
    public static long wayKey(double[] e, double[] n) {
        long h = 1469598103934665603L;
        for (int i = 0; i < e.length; i++) { h = (h ^ Math.round(e[i] * 10)) * 1099511628211L; h = (h ^ Math.round(n[i] * 10)) * 1099511628211L; }
        return h;
    }

    /**
     * Postaví síť. ways: silnice v okolí, areas: parkoviště a náměstí, buildings: obrysy budov (type 0), dem: terén,
     * fit: šířky změřené z ortofota (může být null).
     */
    public static RoadNet build(List<Way> ways, List<Poly> areas, List<Poly> buildings, Dem dem, Map<Long, Float> fit, double cx, double cy, double radius) {
        RoadNet rn = new RoadNet();
        rn.cx = cx; rn.cy = cy; rn.radius = radius;
        if (fit != null) rn.fit.putAll(fit);
        // budovy
        for (Poly b : buildings) {
            if (!finite(b.e, b.n)) { rn.bad("budova (neplatné souřadnice)", b.key, null); continue; }
            int bi = rn.blds.size(); rn.blds.add(b);
            addBox(rn.bldGrid, b.x0, b.y0, b.x1, b.y1, bi);
            for (int i = 0; i < b.e.length; i++) {
                int j = (i + 1) % b.e.length;
                if (rn.be.length < (rn.nbe + 1) * 4) rn.be = Arrays.copyOf(rn.be, Math.max(64, rn.be.length * 2));
                int o = rn.nbe * 4; rn.be[o] = b.e[i]; rn.be[o + 1] = b.n[i]; rn.be[o + 2] = b.e[j]; rn.be[o + 3] = b.n[j];
                addBox(rn.bldEdges, Math.min(b.e[i], b.e[j]), Math.min(b.n[i], b.n[j]), Math.max(b.e[i], b.e[j]), Math.max(b.n[i], b.n[j]), rn.nbe);
                rn.nbe++;
            }
        }
        for (Poly a : areas) { if (!finite(a.e, a.n)) { rn.bad("plocha (neplatné souřadnice)", a.key, null); continue; } int ai = rn.areas.size(); rn.areas.add(a); addBox(rn.areaGrid, a.x0 - 2, a.y0 - 2, a.x1 + 2, a.y1 + 2, ai); }
        // silnice: bez duplikátů a tunelů; počty výskytů vrcholů (křižovatky)
        java.util.HashSet<Long> seen = new java.util.HashSet<Long>();
        List<Way> ws = new ArrayList<Way>();
        HashMap<Long, int[]> deg = new HashMap<Long, int[]>();
        for (Way w : ways) {
            if (w.e.length < 2) continue;
            if (!finite(w.e, w.n)) { rn.bad("silnice (neplatné souřadnice)", w.key, null); continue; }
            if (w.tunnel) { double L = 0; for (int i = 1; i < w.e.length; i++) L += Math.hypot(w.e[i] - w.e[i - 1], w.n[i] - w.n[i - 1]); if (L > 150 || w.kind >= 6) continue; }   // krátký tunel = podjezd, dlouhý se nekreslí
            if (w.key == 0) w.key = wayKey(w.e, w.n) ^ (w.kind >= K_RAIL ? 0x5A5A5A5AL * w.kind : 0);   // kolej ve stejné ose jako ulice není duplikát
            if (!seen.add(w.key)) continue;
            ws.add(w);
            java.util.HashSet<Long> mine = new java.util.HashSet<Long>();
            for (int i = 0; i < w.e.length; i++) { long k = nkey(w.e[i], w.n[i]); if (!mine.add(k)) continue; int[] c = deg.get(k); if (c == null) deg.put(k, c = new int[1]); c[0]++; }
        }
        // chodníky zakreslené zvlášť (footway=sidewalk) do mřížky
        HashMap<Long, int[]> footGrid = new HashMap<Long, int[]>(); List<double[]> footSeg = new ArrayList<double[]>();
        for (Way w : ws) if (w.footSidewalk) for (int i = 0; i + 1 < w.e.length; i++) {
            footSeg.add(new double[] { w.e[i], w.n[i], w.e[i + 1], w.n[i + 1] });
            addBox(footGrid, Math.min(w.e[i], w.e[i + 1]) - 1, Math.min(w.n[i], w.n[i + 1]) - 1, Math.max(w.e[i], w.e[i + 1]) + 1, Math.max(w.n[i], w.n[i + 1]) + 1, footSeg.size() - 1);
        }
        for (Way w : ws) {
            try { R r = rn.densify(w, deg); if (r != null) rn.roads.add(r); } catch (Throwable t) { rn.bad("silnice", w.key, t); }
        }
        for (java.util.Iterator<R> it = rn.roads.iterator(); it.hasNext(); ) { R r = it.next(); try { rn.widths(r, footGrid, footSeg); } catch (Throwable t) { rn.bad("šířka", 0, t); it.remove(); } }
        for (R r : rn.roads) rn.profile(r, dem);
        rn.railChains(dem);
        rn.reconcile(false);
        rn.gradeSep();
        rn.bridgeWalks();
        rn.index();
        return rn;
    }

    R densify(Way w, HashMap<Long, int[]> deg) {
        R r = new R(); r.src = w; r.kind = w.kind; r.service = w.service; r.bridge = w.bridge;
        r.unpaved = w.unpaved; r.foot = w.footSidewalk; r.under = w.tunnel;
        r.rail = w.kind == K_RAIL; r.tram = w.kind == K_TRAM;
        r.path = w.kind == 6 || w.track || w.unpaved || r.tram;
        r.flat = !r.path && !r.bridge;
        r.major = w.kind <= 2 || r.rail;
        double ds = r.path ? 4 : DS;
        int cap = 16; double[] e = new double[cap], n = new double[cap]; long[] nd = new long[cap]; int k = 0;
        for (int i = 0; i < w.e.length; i++) {
            int steps = 1;
            if (i + 1 < w.e.length) steps = Math.max(1, (int) Math.ceil(Math.hypot(w.e[i + 1] - w.e[i], w.n[i + 1] - w.n[i]) / ds));
            for (int s = 0; s < steps && (i + 1 < w.e.length || s == 0); s++) {
                if (k + 1 >= cap) { cap *= 2; e = Arrays.copyOf(e, cap); n = Arrays.copyOf(n, cap); nd = Arrays.copyOf(nd, cap); }
                double t = (double) s / steps;
                e[k] = i + 1 < w.e.length ? w.e[i] + (w.e[i + 1] - w.e[i]) * t : w.e[i];
                n[k] = i + 1 < w.e.length ? w.n[i] + (w.n[i + 1] - w.n[i]) * t : w.n[i];
                if (s == 0) { long key = nkey(w.e[i], w.n[i]); int[] c = deg.get(key); nd[k] = c != null && c[0] >= 2 ? key : 0; }
                k++;
            }
        }
        if (k < 2) return null;
        r.k = k; r.e = Arrays.copyOf(e, k); r.n = Arrays.copyOf(n, k); r.node = Arrays.copyOf(nd, k);
        r.s = new double[k];
        for (int i = 1; i < k; i++) r.s[i] = r.s[i - 1] + Math.hypot(r.e[i] - r.e[i - 1], r.n[i] - r.n[i - 1]);
        r.z = new double[k]; r.hw = new double[k]; r.sl = new double[k]; r.sr = new double[k]; r.pl = new double[k]; r.pr = new double[k]; r.nearJ = new boolean[k]; r.wall = new boolean[k];
        return r;
    }

    /** Normála (doleva) v bodě i zhuštěné osy (průměr sousedních úseků). */
    static double[] nrm(R r, int i, double[] out) {
        double dx = 0, dy = 0;
        if (i > 0) { double ex = r.e[i] - r.e[i - 1], ey = r.n[i] - r.n[i - 1], l = Math.hypot(ex, ey); if (l > 1e-9) { dx += ex / l; dy += ey / l; } }
        if (i + 1 < r.k) { double ex = r.e[i + 1] - r.e[i], ey = r.n[i + 1] - r.n[i], l = Math.hypot(ex, ey); if (l > 1e-9) { dx += ex / l; dy += ey / l; } }
        double l = Math.hypot(dx, dy); if (l < 1e-9) { dx = 1; dy = 0; l = 1; }
        dx /= l; dy /= l;
        double sc = 1;
        if (i > 0 && i + 1 < r.k) {                                            // pokos v ohybu (max 2×)
            double ex = r.e[i] - r.e[i - 1], ey = r.n[i] - r.n[i - 1], le = Math.hypot(ex, ey);
            if (le > 1e-9) sc = 1 / Math.max(0.5, Math.abs((-dy) * (-ey / le) + dx * (ex / le)));
        }
        out[0] = -dy; out[1] = dx; out[2] = sc; out[3] = dx; out[4] = dy;
        return out;
    }

    /** Vzdálenost k nejbližší fasádě po paprsku z (x, y) ve směru (dx, dy), nejvýš max. */
    double ray(double x, double y, double dx, double dy, double max) {
        double ex = x + dx * max, ey = y + dy * max, best = max;
        int i0 = ci(Math.min(x, ex)), i1 = ci(Math.max(x, ex)), j0 = ci(Math.min(y, ey)), j1 = ci(Math.max(y, ey));
        for (int i = i0; i <= i1; i++) for (int j = j0; j <= j1; j++) {
            int[] a = bldEdges.get(ckey(i, j)); if (a == null) continue;
            for (int q = 1; q <= a[0]; q++) {
                int o = a[q] * 4; double ax = be[o], ay = be[o + 1], bx = be[o + 2], by = be[o + 3];
                double sx = bx - ax, sy = by - ay, den = dx * sy - dy * sx;
                if (Math.abs(den) < 1e-12) continue;
                double t = ((ax - x) * sy - (ay - y) * sx) / den, u = ((ax - x) * dy - (ay - y) * dx) / den;
                if (t >= 0 && t < best && u >= 0 && u <= 1) best = t;
            }
        }
        return best;
    }

    boolean inBuilding(double x, double y) {
        int[] a = bldGrid.get(ckey(ci(x), ci(y))); if (a == null) return false;
        for (int q = 1; q <= a[0]; q++) if (blds.get(a[q]).inside(x, y)) return true;
        return false;
    }

    /** Šířka vozovky, chodníky a stání v každém bodě: z OSM / ortofota, zúžené před budovami, chodníky v zástavbě. */
    void widths(R r, HashMap<Long, int[]> footGrid, List<double[]> footSeg) {
        Way w = r.src;
        if (r.rail) {                                                          // kolejové lože: koruna ~3,8 m, bez chodníků, budovy ho nezužují
            Arrays.fill(r.hw, w.service >= 4 ? 1.75 : 1.95); r.reach = r.hw[0]; return;
        }
        if (r.tram) { Arrays.fill(r.hw, 1.3); return; }
        double wd = w.w;
        Float f = fit.get(w.key);
        if (f != null && r.flat) wd = Math.max(w.w * 0.65, Math.min(w.w * 1.5, f));
        double hw0 = Math.max(r.path ? 0.6 : 1.3, wd / 2);
        int k = r.k; double[] cl = new double[k], cr = new double[k], nv = new double[5];
        boolean[] urb = new boolean[k];
        for (int i = 0; i < k; i++) {
            nrm(r, i, nv);
            if (r.path || r.bridge) { cl[i] = cr[i] = 30; continue; }
            cl[i] = ray(r.e[i], r.n[i], nv[0], nv[1], 30); cr[i] = ray(r.e[i], r.n[i], -nv[0], -nv[1], 30);
            urb[i] = Math.min(cl[i], cr[i]) < 26;
        }
        for (int i = 0; i < k; i++) {
            double lim = Math.max(1.2, Math.min(cl[i], cr[i]) - 0.15);
            r.hw[i] = r.path || r.bridge ? hw0 : Math.min(hw0, lim);
        }
        if (r.path || r.bridge) return;
        smoothMin(r.hw, 2);
        // zástavba: většina v okolí ±5 bodů
        boolean[] u2 = new boolean[k];
        for (int i = 0; i < k; i++) { int c = 0, m = 0; for (int j = Math.max(0, i - 5); j <= Math.min(k - 1, i + 5); j++) { m++; if (urb[j]) c++; } u2[i] = c * 2 > m; }
        boolean[] u3 = new boolean[k];                                          // chodník pokračuje ~25 m za poslední dům (mezery, mostky, konce ulic)
        for (int i = 0; i < k; i++) for (int j = Math.max(0, i - 8); j <= Math.min(k - 1, i + 8) && !u3[i]; j++) if (u2[j]) u3[i] = true;
        u2 = u3;
        int tag = w.sidewalk;
        boolean autoKind = r.kind >= 1 && r.kind <= 4 && r.service == 0;
        boolean sepL = (tag & 8) != 0 && tag >= 0 && (tag & 1) == 0, sepR = (tag & 8) != 0 && tag >= 0 && (tag & 2) == 0;
        if (tag < 0 && autoKind) { sepL = separate(r, footGrid, footSeg, 1); sepR = separate(r, footGrid, footSeg, -1); }
        for (int side = 0; side < 2; side++) {
            double[] c = side == 0 ? cl : cr, out = side == 0 ? r.sl : r.sr, pk = side == 0 ? r.pl : r.pr;
            boolean expl = tag >= 0 && (tag & (side == 0 ? 1 : 2)) != 0, sep = side == 0 ? sepL : sepR, none = tag == 0;
            for (int i = 0; i < k; i++) {
                double gap = c[i] - r.hw[i];
                if (r.service == 1) { pk[i] = gap >= 2.5 ? Math.min(5.0, gap - 0.1) : 0; continue; }
                boolean want = !none && !sep && (expl || tag < 0 && autoKind && u2[i]);
                if (!want) continue;
                double sw = gap <= 3.6 ? gap - 0.05 : (expl && !u2[i] ? 1.8 : 2.2);
                out[i] = sw < 0.8 ? 0 : Math.min(4.5, sw);
            }
            median(out, 2);
            for (int i = 0; i < k; i++) out[i] = Math.min(out[i], Math.max(0, c[i] - r.hw[i] - 0.05));
            for (int i = 0; i < k; i++) if (out[i] < 0.8) out[i] = 0;
        }
        double mo = 0;
        for (int i = 0; i < k; i++) mo = Math.max(mo, r.hw[i] + Math.max(Math.max(r.sl[i], r.sr[i]), Math.max(r.pl[i], r.pr[i])));
        r.reach = mo;
    }

    /** Vede podél strany (1 vlevo, -1 vpravo) samostatně zakreslený chodník? */
    boolean separate(R r, HashMap<Long, int[]> g, List<double[]> seg, int side) {
        if (seg.isEmpty()) return false;
        double[] nv = new double[5]; int tot = 0, hit = 0;
        for (int i = 0; i < r.k; i += 4) {
            nrm(r, i, nv); tot++;
            double px = r.e[i] + side * nv[0] * (r.hw[i] + 1.8), py = r.n[i] + side * nv[1] * (r.hw[i] + 1.8);
            int[] a = g.get(ckey(ci(px), ci(py))); if (a == null) continue;
            for (int q = 1; q <= a[0]; q++) {
                double[] s = seg.get(a[q]);
                double dx = s[2] - s[0], dy = s[3] - s[1], l2 = dx * dx + dy * dy; if (l2 < 1e-6) continue;
                double t = Math.max(0, Math.min(1, ((px - s[0]) * dx + (py - s[1]) * dy) / l2));
                double d = Math.hypot(px - s[0] - dx * t, py - s[1] - dy * t), par = Math.abs(dx * nv[3] + dy * nv[4]) / Math.sqrt(l2);
                if (d < 2.2 && par > 0.7) { hit++; break; }
            }
        }
        return tot > 0 && hit * 10 >= tot * 3;
    }

    static void smoothMin(double[] a, int rad) {
        double[] b = a.clone();
        for (int i = 0; i < a.length; i++) { double s = 0; int m = 0; for (int j = Math.max(0, i - rad); j <= Math.min(a.length - 1, i + rad); j++) { s += b[j]; m++; } a[i] = Math.min(b[i] + 0.05, s / m); }
    }
    static void median(double[] a, int rad) {
        double[] b = a.clone(), t = new double[rad * 2 + 1];
        for (int i = 0; i < a.length; i++) { int m = 0; for (int j = Math.max(0, i - rad); j <= Math.min(a.length - 1, i + rad); j++) t[m++] = b[j]; Arrays.sort(t, 0, m); a[i] = t[m / 2]; }
    }

    /** Výškový profil: terén vyhlazený podél osy (hlavní silnice víc), most rovně mezi konci. */
    void profile(R r, Dem dem) {
        int k = r.k; double[] raw = new double[k]; int good = 0;
        for (int i = 0; i < k; i++) { raw[i] = dem.h(r.e[i], r.n[i]); if (!Double.isNaN(raw[i])) good++; }
        if (good == 0) { Arrays.fill(r.z, Double.NaN); return; }
        for (int i = 0; i < k; i++) if (Double.isNaN(raw[i])) {                  // díry v datech: nejbližší známá
            double best = Double.NaN, bd = 1e30;
            for (int j = 0; j < k; j++) if (!Double.isNaN(raw[j]) && Math.abs(r.s[j] - r.s[i]) < bd) { bd = Math.abs(r.s[j] - r.s[i]); best = raw[j]; }
            raw[i] = best;
        }
        double sg = r.rail ? 40 : r.path ? 2.5 : r.kind <= 1 ? 14 : r.kind <= 3 ? 9 : 6;
        if (r.bridge || r.under) {
            double a = raw[0], b = raw[k - 1], L = Math.max(1e-6, r.s[k - 1]);
            for (int i = 0; i < k; i++) r.z[i] = a + (b - a) * r.s[i] / L;
            return;
        }
        int j0 = 0;
        for (int i = 0; i < k; i++) {
            while (r.s[i] - r.s[j0] > 2.5 * sg) j0++;
            double sw = 0, sz = 0;
            for (int j = j0; j < k && r.s[j] - r.s[i] <= 2.5 * sg; j++) { double d = (r.s[j] - r.s[i]) / sg, wt = Math.exp(-0.5 * d * d); sw += wt; sz += wt * raw[j]; }
            r.z[i] = sz / sw;
        }
        if (r.rail) {                                                          // trať: rovnoměrný sklon, nejvýš 2,5 %
            double g = r.src.service >= 4 ? 0.02 : 0.025;
            for (int pass = 0; pass < 3; pass++) {
                for (int i = 1; i < k; i++) { double ds = r.s[i] - r.s[i - 1]; r.z[i] = Math.max(r.z[i - 1] - g * ds, Math.min(r.z[i - 1] + g * ds, r.z[i])); }
                for (int i = k - 2; i >= 0; i--) { double ds = r.s[i + 1] - r.s[i]; r.z[i] = Math.max(r.z[i + 1] - g * ds, Math.min(r.z[i + 1] + g * ds, r.z[i])); }
            }
        }
    }

    /** Trať jako celek: navazující úseky (i mosty) se profilují spolu – rovnoměrný sklon přes styky úseků,
     *  mosty přes údolí vedou rovně mezi opěrami, zlomy sklonu se zaoblí. */
    void railChains(Dem dem) {
        HashMap<Long, List<R>> ends = new HashMap<Long, List<R>>();
        for (R r : roads) if (r.rail && !Double.isNaN(r.z[0])) for (long key : new long[] { r.node[0], r.node[r.k - 1] }) { if (key == 0) continue; List<R> l = ends.get(key); if (l == null) ends.put(key, l = new ArrayList<R>()); l.add(r); }
        java.util.HashSet<R> done = new java.util.HashSet<R>();
        for (R st : roads) {
            if (!st.rail || done.contains(st) || Double.isNaN(st.z[0])) continue;
            // najít začátek řetězu: jdi zpět, dokud styk spojuje právě dva úseky
            R cur = st; boolean fwd = true; java.util.HashSet<R> guard = new java.util.HashSet<R>();
            while (guard.add(cur)) {
                long key = fwd ? cur.node[0] : cur.node[cur.k - 1]; List<R> l = key == 0 ? null : ends.get(key);
                if (l == null || l.size() != 2) break;
                R o = l.get(0) == cur ? l.get(1) : l.get(0); if (done.contains(o)) break;
                fwd = o.node[o.k - 1] == key; cur = o;
            }
            List<R> ch = new ArrayList<R>(); List<Boolean> dir = new ArrayList<Boolean>();
            java.util.HashSet<R> in = new java.util.HashSet<R>();
            while (cur != null && in.add(cur)) {
                ch.add(cur); dir.add(fwd); done.add(cur);
                long key = fwd ? cur.node[cur.k - 1] : cur.node[0]; List<R> l = key == 0 ? null : ends.get(key); R nx = null;
                if (l != null && l.size() == 2) { R o = l.get(0) == cur ? l.get(1) : l.get(0); if (!in.contains(o) && !done.contains(o)) { nx = o; fwd = o.node[0] == key; } }
                cur = nx;
            }
            // spojené body
            int tot = 0; for (R r : ch) tot += r.k;
            double[] s = new double[tot], raw = new double[tot]; boolean[] br = new boolean[tot]; int m = 0; double s0 = 0;
            for (int c = 0; c < ch.size(); c++) {
                R r = ch.get(c); boolean f = dir.get(c); double L = r.s[r.k - 1];
                for (int q = 0; q < r.k; q++) { int i = f ? q : r.k - 1 - q; s[m] = s0 + (f ? r.s[i] : L - r.s[i]); raw[m] = dem.h(r.e[i], r.n[i]); br[m] = r.bridge || r.under; m++; }
                s0 += L;
            }
            int firstOk = -1; for (int i = 0; i < m; i++) if (!Double.isNaN(raw[i])) { firstOk = i; break; }
            if (firstOk < 0) continue;
            for (int i = 0; i < m; i++) if (Double.isNaN(raw[i])) raw[i] = i > 0 && !Double.isNaN(raw[i - 1]) ? raw[i - 1] : raw[firstOk];
            // most: přímka mezi terénem u opěr (údolí pod ním se nepromítne)
            for (int i = 0; i < m; ) {
                if (!br[i]) { i++; continue; }
                int a = i; while (i < m && br[i]) i++; int b = i - 1;
                double za = raw[Math.max(0, a - 1)], zb = raw[Math.min(m - 1, b + 1)], sa = s[Math.max(0, a - 1)], sb = s[Math.min(m - 1, b + 1)];
                for (int j = a; j <= b; j++) raw[j] = sb > sa ? za + (zb - za) * (s[j] - sa) / (sb - sa) : za;
            }
            // výškopis (DMR) už násep i zářez obsahuje: profil = vyhlazený terén, sklon se srovná jen tam, kde je to do ±1,2 m od dat
            double g = ch.get(0).src.service >= 4 ? 0.02 : 0.025;
            double[] base = gauss(s, raw, 25), z = base.clone();
            for (int pass = 0; pass < 3; pass++) limitGrade(s, z, g);
            for (int i = 0; i < m; i++) z[i] = br[i] ? z[i] : base[i] + Math.max(-1.2, Math.min(1.2, z[i] - base[i]));
            z = gauss(s, z, 10);
            m = 0;
            for (int c = 0; c < ch.size(); c++) { R r = ch.get(c); boolean f = dir.get(c); for (int q = 0; q < r.k; q++) { int i = f ? q : r.k - 1 - q; r.z[i] = z[m++]; } }
        }
    }
    static double[] gauss(double[] s, double[] v, double sg) {
        int k = s.length; double[] o = new double[k]; int j0 = 0;
        for (int i = 0; i < k; i++) {
            while (s[i] - s[j0] > 2.5 * sg) j0++;
            double sw = 0, sz = 0;
            for (int j = j0; j < k && s[j] - s[i] <= 2.5 * sg; j++) { double d = (s[j] - s[i]) / sg, wt = Math.exp(-0.5 * d * d); sw += wt; sz += wt * v[j]; }
            o[i] = sz / sw;
        }
        return o;
    }
    static void limitGrade(double[] s, double[] z, double g) {
        int k = s.length;
        for (int i = 1; i < k; i++) { double ds = s[i] - s[i - 1]; z[i] = Math.max(z[i - 1] - g * ds, Math.min(z[i - 1] + g * ds, z[i])); }
        for (int i = k - 2; i >= 0; i--) { double ds = s[i + 1] - s[i]; z[i] = Math.max(z[i + 1] - g * ds, Math.min(z[i + 1] + g * ds, z[i])); }
    }

    /** Křižovatky: všechny silnice ve sdíleném uzlu mají stejnou výšku, oprava se rozloží podél silnice. */
    void reconcile(boolean useMin) {
        HashMap<Long, double[]> acc = new HashMap<Long, double[]>();           // součet a počet (silnice / cesty zvlášť)
        for (R r : roads) for (int i = 0; i < r.k; i++) {
            if (r.node[i] == 0 || Double.isNaN(r.z[i])) continue;
            double[] a = acc.get(r.node[i]); if (a == null) acc.put(r.node[i], a = new double[6]);
            if (r.rail) { a[0] = r.z[i]; a[1] = 1e9; a[4]++; a[5] += i == 0 || i == r.k - 1 ? 1 : 2; continue; }
            if (a[1] >= 1e9) { a[4]++; continue; }                             // uzel s kolejí: výška koleje (přejezd)
            if (r.path) { a[2] += r.z[i]; a[3]++; } else { if (useMin) { a[0] = a[1] == 0 ? r.z[i] : Math.min(a[0], r.z[i]); a[1] = 1; } else { a[0] += r.z[i]; a[1]++; } a[5] += i == 0 || i == r.k - 1 ? 1 : 2; }
            a[4]++;
        }
        // uzel: výška, počet silnic/cest, počet ramen silnic (průjezd = 2, konec = 1) – křižovatka od 3 ramen
        for (Map.Entry<Long, double[]> en : acc.entrySet()) { double[] a = en.getValue(); nodes.put(en.getKey(), new double[] { a[1] >= 1e9 ? a[0] : a[1] > 0 ? a[0] / a[1] : a[2] / a[3], a[4], a[5] }); }
        for (R r : roads) {
            if (Double.isNaN(r.z[0]) || r.rail) continue;
            int na = 0; double[] as = new double[r.k], ac = new double[r.k];
            for (int i = 0; i < r.k; i++) if (r.node[i] != 0) { double[] h = nodes.get(r.node[i]); if (h != null && h[1] >= 2) { as[na] = r.s[i]; ac[na] = h[0] - r.z[i]; na++; } }
            if (na == 0) continue;
            int a = 0;
            for (int i = 0; i < r.k; i++) {
                double s = r.s[i], c;
                while (a + 1 < na && as[a + 1] <= s) a++;
                if (s <= as[0]) c = ac[0] * Math.max(0, 1 - (as[0] - s) / 40);
                else if (s >= as[na - 1]) c = ac[na - 1] * Math.max(0, 1 - (s - as[na - 1]) / 40);
                else { double t = (s - as[a]) / Math.max(1e-9, as[a + 1] - as[a]); c = ac[a] + (ac[a + 1] - ac[a]) * t; }
                r.z[i] += c;
            }
            for (int i = 0; i < r.k; i++) if (r.node[i] != 0) {
                double[] h = nodes.get(r.node[i]); if (h == null || h[2] < 3) continue;
                for (int j = i; j >= 0 && r.s[i] - r.s[j] < 25; j--) r.nearJ[j] = true;
                for (int j = i; j < r.k && r.s[j] - r.s[i] < 25; j++) r.nearJ[j] = true;
            }
        }
    }

    static final double CLEAR = 5.0;                     // podjezd: od vozovky dole po vozovku nahoře (4,1 m výška + mostovka)

    /** Mimoúrovňová křížení: silnice, které se kříží bez společného uzlu (most, podjezd, jiná vrstva OSM). Horní
     *  dostane v místě křížení most, dolní se v případě potřeby zahloubí (plynulé rampy, opěrné zdi). */
    void gradeSep() {
        HashMap<Long, int[]> sg = new HashMap<Long, int[]>();
        for (int ri = 0; ri < roads.size(); ri++) {
            R r = roads.get(ri); if (r.path || Double.isNaN(r.z[0]) || ri >= 65535) continue;
            for (int i = 0; i + 1 < r.k; i++) addBox(sg, Math.min(r.e[i], r.e[i + 1]), Math.min(r.n[i], r.n[i + 1]), Math.max(r.e[i], r.e[i + 1]), Math.max(r.n[i], r.n[i + 1]), (ri << 15) | Math.min(i, 32767));
        }
        HashMap<R, List<double[]>> spans = new HashMap<R, List<double[]>>();
        List<Object[]> dips = new ArrayList<Object[]>();
        java.util.HashSet<Long> done = new java.util.HashSet<Long>();
        for (int[] cell : sg.values()) for (int a = 1; a <= cell[0]; a++) for (int b = a + 1; b <= cell[0]; b++) {
            int ra = cell[a] >>> 15, ia = cell[a] & 32767, rb = cell[b] >>> 15, ib = cell[b] & 32767;
            if (ra == rb) continue;
            long pk = mix(((long) Math.min(cell[a], cell[b]) << 32) | (Math.max(cell[a], cell[b]) & 0xFFFFFFFFL));
            if (!done.add(pk)) continue;
            R A = roads.get(ra), B = roads.get(rb);
            double ax = A.e[ia], ay = A.n[ia], adx = A.e[ia + 1] - ax, ady = A.n[ia + 1] - ay, bx = B.e[ib], by = B.n[ib], bdx = B.e[ib + 1] - bx, bdy = B.n[ib + 1] - by;
            double den = adx * bdy - ady * bdx; if (Math.abs(den) < 1e-9) continue;
            double ta = ((bx - ax) * bdy - (by - ay) * bdx) / den, tb = ((bx - ax) * ady - (by - ay) * adx) / den;
            if (ta < 0 || ta > 1 || tb < 0 || tb > 1) continue;
            long na = A.node[ta < 0.5 ? ia : ia + 1], nb = B.node[tb < 0.5 ? ib : ib + 1];
            if ((ta < 0.05 || ta > 0.95) && (tb < 0.05 || tb > 0.95) && na != 0 && na == nb) continue;     // společný uzel = křižovatka
            boolean aUp;
            if (A.bridge != B.bridge) aUp = A.bridge;
            else if (A.under != B.under) aUp = B.under;
            else if (A.src.layer != B.src.layer) aUp = A.src.layer > B.src.layer;
            else continue;                                                       // ve stejné úrovni (chybí uzel v OSM)
            R U = aUp ? A : B, D = aUp ? B : A; int iu = aUp ? ia : ib, id = aUp ? ib : ia; double tu = aUp ? ta : tb, td = aUp ? tb : ta;
            double su = U.s[iu] + (U.s[iu + 1] - U.s[iu]) * tu, sd = D.s[id] + (D.s[id + 1] - D.s[id]) * td;
            double zu = U.z[iu] + (U.z[iu + 1] - U.z[iu]) * tu, zd = D.z[id] + (D.z[id + 1] - D.z[id]) * td;
            double cosA = Math.abs(adx * bdx + ady * bdy) / Math.max(1e-9, Math.hypot(adx, ady) * Math.hypot(bdx, bdy)), sinA = Math.max(0.35, Math.sqrt(Math.max(0, 1 - cosA * cosA)));
            double halfD = (D.hw[id] + Math.max(D.sl[id], D.sr[id]) + 2.5) / sinA, halfU = (U.hw[iu] + Math.max(U.sl[iu], U.sr[iu]) + 2.0) / sinA;
            if (!U.bridge && !U.path) { List<double[]> l = spans.get(U); if (l == null) spans.put(U, l = new ArrayList<double[]>()); l.add(new double[] { su - halfD, su + halfD }); }
            if (zu - zd < (U.rail ? 4.6 : CLEAR) && D.flat && !D.rail) dips.add(new Object[] { D, sd, Math.min(U.rail ? 2.0 : 99, (U.rail ? 4.6 : CLEAR) - (zu - zd)), halfU });   // pod tratí podle dat (výšky už podjezd mají), nejvýš 2 m
        }
        HashMap<R, double[]> cuts = new HashMap<R, double[]>();
        for (Object[] d : dips) {                                               // dolní silnici zahloubit (rampy do 7 %), více křížení = nejhlubší
            R D = (R) d[0]; double sd = (Double) d[1], dz = (Double) d[2], half = (Double) d[3], ramp = Math.max(25, dz / 0.07);
            double[] cut = cuts.get(D); if (cut == null) cuts.put(D, cut = new double[D.k]);
            for (int i = 0; i < D.k; i++) {
                double x = Math.abs(D.s[i] - sd), w = x <= half ? 1 : x >= half + ramp ? 0 : 1 - smooth((x - half) / ramp);
                cut[i] = Math.max(cut[i], dz * w);
            }
        }
        for (Map.Entry<R, double[]> en : cuts.entrySet()) { R D = en.getKey(); double[] cut = en.getValue(); for (int i = 0; i < D.k; i++) { D.z[i] -= cut[i]; if (cut[i] > 0.9) D.wall[i] = true; } }
        if (!dips.isEmpty()) { nodes.clear(); reconcile(true); }                // křižovatky v rampě podjezdu klesnou s ní
        if (spans.isEmpty()) return;
        List<R> out = new ArrayList<R>();
        for (R r : roads) {
            List<double[]> l = spans.get(r);
            if (l == null) { out.add(r); continue; }
            java.util.Collections.sort(l, new java.util.Comparator<double[]>() { public int compare(double[] p, double[] q) { return Double.compare(p[0], q[0]); } });
            List<int[]> rg = new ArrayList<int[]>();
            for (double[] sp : l) {
                int a = 0; while (a < r.k - 1 && r.s[a] < sp[0]) a++;
                int b = r.k - 1; while (b > 0 && r.s[b] > sp[1]) b--;
                a = Math.max(1, a - 1); b = Math.min(r.k - 2, b + 1);
                if (b - a < 2) continue;
                if (!rg.isEmpty() && a <= rg.get(rg.size() - 1)[1] + 2) rg.get(rg.size() - 1)[1] = Math.max(rg.get(rg.size() - 1)[1], b); else rg.add(new int[] { a, b });
            }
            if (rg.isEmpty()) { out.add(r); continue; }
            int pos = 0;
            for (int[] g : rg) {
                if (g[0] - pos >= 1) { R p = slice(r, pos, g[0], false); p.open0 = pos > 0; p.open1 = true; out.add(p); }
                R br = slice(r, g[0], g[1], true); br.open0 = br.open1 = true; out.add(br);
                pos = g[1];
            }
            if (r.k - 1 - pos >= 1) { R p = slice(r, pos, r.k - 1, false); p.open0 = true; out.add(p); }
        }
        roads.clear(); roads.addAll(out);
    }
    static double smooth(double x) { x = Math.max(0, Math.min(1, x)); return x * x * (3 - 2 * x); }
    /** Kus silnice od a do b (včetně); most = mostovka nad podjezdem. */
    static R slice(R r, int a, int b, boolean bridge) {
        R p = new R(); p.src = r.src; p.kind = r.kind; p.service = r.service; p.unpaved = r.unpaved; p.foot = r.foot; p.major = r.major; p.under = r.under; p.rail = r.rail; p.tram = r.tram;
        p.bridge = bridge || r.bridge; p.path = r.path; p.flat = !p.path && !p.bridge; p.k = b - a + 1; p.reach = r.reach;
        p.e = Arrays.copyOfRange(r.e, a, b + 1); p.n = Arrays.copyOfRange(r.n, a, b + 1); p.z = Arrays.copyOfRange(r.z, a, b + 1);
        p.hw = Arrays.copyOfRange(r.hw, a, b + 1); p.sl = Arrays.copyOfRange(r.sl, a, b + 1); p.sr = Arrays.copyOfRange(r.sr, a, b + 1);
        p.pl = Arrays.copyOfRange(r.pl, a, b + 1); p.pr = Arrays.copyOfRange(r.pr, a, b + 1); p.nearJ = Arrays.copyOfRange(r.nearJ, a, b + 1);
        p.wall = Arrays.copyOfRange(r.wall, a, b + 1); p.node = Arrays.copyOfRange(r.node, a, b + 1);
        p.s = new double[p.k]; for (int i = 1; i < p.k; i++) p.s[i] = p.s[i - 1] + Math.hypot(p.e[i] - p.e[i - 1], p.n[i] - p.n[i - 1]);
        if (bridge) { p.node[0] = 0; p.node[p.k - 1] = 0; }
        return p;
    }

    /** Mosty dostanou chodníky, když je mají silnice, na které navazují (mostek přes potok v ulici). */
    void bridgeWalks() {
        HashMap<Long, List<double[]>> ends = new HashMap<Long, List<double[]>>();
        for (R r : roads) {
            if (!r.flat) continue;
            for (int end = 0; end < 2; end++) {
                int i = end == 0 ? 0 : r.k - 1; double sw = 0;
                for (int j = 0; j < Math.min(4, r.k); j++) { int jj = end == 0 ? j : r.k - 1 - j; sw = Math.max(sw, Math.max(r.sl[jj], r.sr[jj])); }
                long kk = nkey(r.e[i], r.n[i]); List<double[]> l = ends.get(kk); if (l == null) ends.put(kk, l = new ArrayList<double[]>());
                l.add(new double[] { sw, r.hw[i] });
            }
        }
        java.util.HashSet<Long> bends = new java.util.HashSet<Long>();
        for (R r : roads) if (r.bridge) { bends.add(nkey(r.e[0], r.n[0])); bends.add(nkey(r.e[r.k - 1], r.n[r.k - 1])); }
        for (R r : roads) if (r.flat) { if (bends.contains(nkey(r.e[0], r.n[0]))) r.open0 = true; if (bends.contains(nkey(r.e[r.k - 1], r.n[r.k - 1]))) r.open1 = true; }
        for (R r : roads) {
            if (!r.bridge) continue;
            double sw = 1e9; int got = 0;
            for (int end = 0; end < 2; end++) {
                int i = end == 0 ? 0 : r.k - 1; List<double[]> l = ends.get(nkey(r.e[i], r.n[i]));
                if (l == null) continue;
                double m = 0; for (double[] q : l) m = Math.max(m, q[0]);
                sw = Math.min(sw, m); got++;
            }
            if (got == 0 || sw < 0.8 || sw > 100) continue;
            sw = Math.min(sw, 2.5);
            for (int i = 0; i < r.k; i++) { if (r.sl[i] < 0.8) r.sl[i] = sw; if (r.sr[i] < 0.8) r.sr[i] = sw; }
        }
    }

    /** Mřížka: po 8 úsecích, obal rozšířený o dosah vlivu (chodník + přechod do svahu). */
    void index() {
        for (int ri = 0; ri < roads.size(); ri++) {
            R r = roads.get(ri);
            if (Double.isNaN(r.z[0]) || r.path) continue;
            double reach = r.bridge ? 0 : r.reach + FLAT + 14;
            for (int c = 0; c * 8 < r.k - 1; c++) {
                int a = c * 8, b = Math.min(r.k - 1, a + 8);
                double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30, hm = 0;
                for (int i = a; i <= b; i++) { x0 = Math.min(x0, r.e[i]); y0 = Math.min(y0, r.n[i]); x1 = Math.max(x1, r.e[i]); y1 = Math.max(y1, r.n[i]); hm = Math.max(hm, r.hw[i]); }
                double sm = 0; for (int i = a; i <= b; i++) sm = Math.max(sm, Math.max(r.sl[i], r.sr[i]));
                double m = r.bridge ? hm + sm + 0.5 : reach;
                addBox(r.bridge ? bridgeGrid : grid, x0 - m, y0 - m, x1 + m, y1 + m, ri * 4096 + c);
            }
        }
        version++;
    }

    // ------------------------------------------------------------------------------------------------ dotaz

    /** Výsledek dotazu: druh povrchu, výška povrchu, výška silnic v okolí (z), váha přechodu do terénu. */
    public static final class Q {
        public int type; public double surf, z, alpha, under = Double.NaN, waterZ = Double.NaN; public boolean nearRoad, unpaved;
        WQ wq;
        int self = -1;
    }

    /**
     * Povrch v bodě (e, n): demH = původní terén. Na vozovce výška silnice, na chodníku + obrubník, na parkovišti
     * rovně, vedle silnice plynulý přechod (násyp / zářez) do terénu. Mosty se tu nepočítají (viz {@link #deck}).
     */
    public Q probe(double e, double n, double demH, Q q) {
        q.type = OUT; q.surf = demH; q.z = Double.NaN; q.alpha = 0; q.nearRoad = false; q.unpaved = false; q.under = Double.NaN; q.waterZ = Double.NaN;
        int[] ents = grid.get(ckey(ci(e), ci(n)));
        double ws = 0, zs = 0, bestOut = 1e9; boolean inRoad = false, inRail = false, inWalk = false, inStall = false, bestWalk = false, bestWall = false;
        if (ents != null) for (int q2 = 1; q2 <= ents[0]; q2++) {
            int ri = ents[q2] >> 12, c = ents[q2] & 4095;
            if (ri == q.self) continue;
            R r = roads.get(ri);
            int a = c * 8, b = Math.min(r.k - 1, a + 8);
            for (int i = a; i < b; i++) {
                double ax = r.e[i], ay = r.n[i], dx = r.e[i + 1] - ax, dy = r.n[i + 1] - ay, l2 = dx * dx + dy * dy;
                if (l2 < 1e-12) continue;
                double t = ((e - ax) * dx + (n - ay) * dy) / l2;
                if (t < 0 || t > 1) {                                             // konec u mostu: bez zaobleného čela
                    double sp = r.s[i] + t * (r.s[i + 1] - r.s[i]);
                    if (sp < 0 && r.open0 || sp > r.s[r.k - 1] && r.open1) continue;
                    t = t < 0 ? 0 : 1;
                }
                double px = e - ax - dx * t, py = n - ay - dy * t, d2 = px * px + py * py;
                double hw = r.hw[i] + (r.hw[i + 1] - r.hw[i]) * t, lim = r.reach + FLAT + 14;
                if (d2 > lim * lim) continue;
                double d = Math.sqrt(d2), z = r.z[i] + (r.z[i + 1] - r.z[i]) * t;
                boolean left = dx * py - dy * px > 0;
                double sw = left ? r.sl[i] + (r.sl[i + 1] - r.sl[i]) * t : r.sr[i] + (r.sr[i + 1] - r.sr[i]) * t;
                double pk = left ? r.pl[i] + (r.pl[i + 1] - r.pl[i]) * t : r.pr[i] + (r.pr[i + 1] - r.pr[i]) * t;
                double w = 1 / (0.5 + d2); w *= w; ws += w; zs += w * z;
                if (d <= hw) { if (r.rail) inRail = true; else inRoad = true; }
                else if (sw > 0 && d <= hw + sw) inWalk = true;
                else if (pk > 0 && d <= hw + pk) inStall = true;
                double dout = d - hw - Math.max(sw, pk);
                if (dout < bestOut) { bestOut = dout; bestWalk = sw > 0; bestWall = r.wall[i] || r.wall[i + 1]; }
            }
        }
        if (ws > 0) { q.z = zs / ws; q.nearRoad = bestOut < 6; }
        if (inRoad) { q.type = ROAD; q.surf = q.z; q.alpha = 1; return q; }
        if (inRail) { q.type = RAIL; q.surf = q.z + 0.3; q.alpha = 1; return q; }      // kolejové lože (koruna nad pláněm)
        if (!bridgeGrid.isEmpty() && bridgeGrid.containsKey(ckey(ci(e), ci(n)))) {
            double dk = deck(e, n, Double.isNaN(q.z) ? 1e9 : q.z + 0.7);
            if (!Double.isNaN(dk) && !Double.isNaN(q.z) && Math.abs(dk - q.z) < 0.8) { q.type = ROAD; q.surf = dk; q.alpha = 1; return q; }   // nájezd na most: žádný obrubník napříč
            double up = deck(e, n, 1e9);
            if (!Double.isNaN(up) && (Double.isNaN(q.z) || up > q.z + 2)) q.under = up;                // pod mostovkou: terén nesmí prorazit
        }
        if (inWalk && !inBuilding(e, n)) { q.type = WALK; q.surf = q.z + CURB; q.alpha = 1; return q; }
        if (inStall && !inBuilding(e, n)) { q.type = PARK; q.surf = q.z; q.alpha = 1; return q; }
        int[] ar = areaGrid.get(ckey(ci(e), ci(n)));
        if (ar != null) for (int k2 = 1; k2 <= ar[0]; k2++) {
            Poly p = areas.get(ar[k2]);
            if (!p.inside(e, n) || inBuilding(e, n)) continue;
            q.type = p.type == 1 ? PARK : PLAZA;
            double f = ws > 0 ? Math.max(0, Math.min(1, (bestOut - 2) / 10)) : 1;
            double base = Double.isNaN(demH) ? q.z : demH;
            q.surf = ws > 0 ? q.z * (1 - f) + base * f : base; q.alpha = 1;
            return q;
        }
        if (ws > 0 && !Double.isNaN(demH)) {
            double target = q.z + (bestWalk ? CURB : 0);
            double B = bestWall ? 0.4 : Math.max(1.5, Math.min(14, 1.6 * Math.abs(target - demH))), fl = bestWall ? 0.3 : FLAT;
            double x = bestOut <= fl ? 0 : (bestOut - fl) / B;
            if (x < 1) { double sm = x * x * (3 - 2 * x); q.alpha = 1 - sm; q.surf = demH + (target - demH) * q.alpha; }
        }
        if (!wl.isEmpty() || !wp.isEmpty()) { WQ w = q.wq != null ? q.wq : (q.wq = new WQ()); water(e, n, w); if (!Double.isNaN(q.surf)) q.surf = carve(q.surf, w); q.waterZ = w.inside ? w.surf : Double.NaN; }
        if (!Double.isNaN(q.under) && !Double.isNaN(q.surf)) q.surf = Math.min(q.surf, q.under - 2.2);       // pod mostem volno (i když terén z dat „vidí“ mostovku)
        return q;
    }

    /** Výška mostovky u bodu, nejvyšší pod výškou hh + 1 m (patrové mosty), nebo NaN. */
    public double deck(double e, double n, double hh) {
        int[] ents = bridgeGrid.get(ckey(ci(e), ci(n)));
        if (ents == null) return Double.NaN;
        double best = Double.NaN;
        for (int q2 = 1; q2 <= ents[0]; q2++) {
            R r = roads.get(ents[q2] >> 12); int c = ents[q2] & 4095, a = c * 8, b = Math.min(r.k - 1, a + 8);
            double bd = 1e9, bz = Double.NaN;
            for (int i = a; i < b; i++) {
                double ax = r.e[i], ay = r.n[i], dx = r.e[i + 1] - ax, dy = r.n[i + 1] - ay, l2 = dx * dx + dy * dy; if (l2 < 1e-12) continue;
                double t = ((e - ax) * dx + (n - ay) * dy) / l2;
                double sp = r.s[i] + t * (r.s[i + 1] - r.s[i]);
                if (sp < 0 || sp > r.s[r.k - 1]) continue;                              // za koncem mostu už most není
                t = Math.max(0, Math.min(1, t));
                double d = Math.hypot(e - ax - dx * t, n - ay - dy * t);
                double sw = Math.max(r.sl[i], r.sr[i]);
                if (d > r.hw[i] + sw + 0.3 || d >= bd) continue;
                bd = d; bz = r.z[i] + (r.z[i + 1] - r.z[i]) * t + (sw > 0 && d > r.hw[i] ? CURB : 0);
            }
            if (!Double.isNaN(bz) && bz <= hh + 1.0 && (Double.isNaN(best) || bz > best)) best = bz;
        }
        return best;
    }

    /** Výška terénu pro síť terénu: pod silnicí o kousek níž, ať se silnice kreslí čistě nad ním. */
    public double terrain(double e, double n, double demH, Q q) {
        probe(e, n, demH, q);
        if (q.type == OUT) return q.surf - LOWER * q.alpha;
        return (q.type == WALK || q.type == RAIL ? q.z : q.surf) - LOWER;
    }

    /** Leží bod na zpevněné ploše (vozovka, chodník, parkoviště) nebo na cestě – stromy tam nebudou. */
    public boolean paved(double e, double n, double margin) {
        Q q = new Q(); probe(e, n, Double.NaN, q);
        if (q.type != OUT || !Double.isNaN(q.waterZ)) return true;              // ani ve vodě strom nestojí
        if (margin > 0) for (int k = 0; k < 4; k++) { probe(e + (k == 0 ? margin : k == 1 ? -margin : 0), n + (k == 2 ? margin : k == 3 ? -margin : 0), Double.NaN, q); if (q.type != OUT) return true; }
        return onPath(e, n) || !Double.isNaN(deck(e, n, 1e9));
    }

    /** Na cestě / polňačce (jen pro stromy a přilnavost). */
    public boolean onPath(double e, double n) {
        for (R r : pathsNear(e, n)) for (int i = 0; i + 1 < r.k; i++) {
            double ax = r.e[i], ay = r.n[i], dx = r.e[i + 1] - ax, dy = r.n[i + 1] - ay, l2 = dx * dx + dy * dy; if (l2 < 1e-12) continue;
            double t = Math.max(0, Math.min(1, ((e - ax) * dx + (n - ay) * dy) / l2));
            if (Math.hypot(e - ax - dx * t, n - ay - dy * t) <= r.hw[i]) return true;
        }
        return false;
    }
    HashMap<Long, int[]> pathGrid;
    List<R> pathsNear(double e, double n) {
        if (pathGrid == null) {
            HashMap<Long, int[]> g = new HashMap<Long, int[]>();
            for (int ri = 0; ri < roads.size(); ri++) { R r = roads.get(ri); if (!r.path) continue; double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30; for (int i = 0; i < r.k; i++) { x0 = Math.min(x0, r.e[i]); y0 = Math.min(y0, r.n[i]); x1 = Math.max(x1, r.e[i]); y1 = Math.max(y1, r.n[i]); } addBox(g, x0 - 3, y0 - 3, x1 + 3, y1 + 3, ri); }
            pathGrid = g;
        }
        List<R> out = new ArrayList<R>(); int[] a = pathGrid.get(ckey(ci(e), ci(n)));
        if (a != null) for (int q = 1; q <= a[0]; q++) out.add(roads.get(a[q]));
        return out;
    }

    /** Patří silnice do sítě (kreslí se tady, ne postaru)? */
    public boolean has(long key) { return keys().contains(key); }
    java.util.HashSet<Long> keySet;
    java.util.HashSet<Long> keys() { if (keySet == null) { java.util.HashSet<Long> s = new java.util.HashSet<Long>(); for (R r : roads) s.add(r.src.key); keySet = s; } return keySet; }

    // ------------------------------------------------------------------------------------------------ ortofoto

    /**
     * Šířka vozovky z ortofota: kolmo na osu každých ~8 m hledá okraj šedého asfaltu (od osy ven, barva podobná ose),
     * medián přes celou silnici. Vrací počet změřených silnic; výsledky v {@link #fit} (klíč silnice).
     */
    public int fitOrtho(Ortho o, double maxDist) {
        int done = 0; double[] nv = new double[5];
        for (R r : roads) {
            if (!r.flat || r.kind > 4 && r.service == 0 || fit.containsKey(r.src.key)) continue;
            double mid = Math.hypot(r.e[r.k / 2] - cx, r.n[r.k / 2] - cy); if (mid > maxDist) continue;
            double w0 = r.src.w, lim = w0 / 2 * 1.8 + 3;
            List<Double> wsm = new ArrayList<Double>(); int tried = 0;
            for (int i = 1; i + 1 < r.k; i += 3) {
                if (r.nearJ[i]) continue;
                nrm(r, i, nv); tried++;
                int c0 = o.rgb(r.e[i], r.n[i]); if (c0 == 0 || !gray(c0)) continue;
                double L = edge(o, r.e[i], r.n[i], nv[0], nv[1], c0, lim), Rr = edge(o, r.e[i], r.n[i], -nv[0], -nv[1], c0, lim);
                if (Double.isNaN(L) || Double.isNaN(Rr)) continue;
                double wd = L + Rr; if (wd < 2.4 || wd > 2.2 * w0 + 2) continue;
                wsm.add(wd);
            }
            float val = (float) w0;
            if (wsm.size() >= 3 && wsm.size() * 4 >= tried) { java.util.Collections.sort(wsm); val = (float) (double) wsm.get(wsm.size() / 2); }
            fit.put(r.src.key, val); done++;
        }
        fitted += done;
        return done;
    }
    static boolean gray(int c) {
        int r = (c >> 16) & 255, g = (c >> 8) & 255, b = c & 255, mx = Math.max(r, Math.max(g, b)), mn = Math.min(r, Math.min(g, b)), l = (r * 3 + g * 6 + b) / 10;
        return mx - mn < 42 && l > 35 && l < 215;
    }
    static boolean like(int c, int ref) {
        int d = Math.abs(((c >> 16) & 255) - ((ref >> 16) & 255)) + Math.abs(((c >> 8) & 255) - ((ref >> 8) & 255)) + Math.abs((c & 255) - (ref & 255));
        return d < 75 && gray(c);
    }
    /** Vzdálenost od osy k okraji asfaltu (3 vzorky po sobě jiné), NaN = nenašlo se. */
    static double edge(Ortho o, double x, double y, double dx, double dy, int ref, double lim) {
        int miss = 0; double first = Double.NaN;
        for (double t = 0.8; t <= lim; t += 0.3) {
            int c = o.rgb(x + dx * t, y + dy * t); if (c == 0) return Double.NaN;
            if (like(c, ref)) { miss = 0; first = Double.NaN; }
            else { if (miss == 0) first = t; if (++miss >= 3) return first; }
        }
        return Double.NaN;
    }

    // ------------------------------------------------------------------------------------------------ síť pro kreslení

    /** Kus sítě (statický VBO): vrcholy relativně ke kotvě, vrstva 0 plochy, 1 vozovky a chodníky, 2 značení. */
    public static final class Chunk {
        public double ae, an; public int layer, n; public float[] xyz = new float[3 * 3 * 256]; public int[] col = new int[3 * 256];
        void v(double e, double n0, double u, int c) {
            if (n == col.length) { col = Arrays.copyOf(col, n * 2); xyz = Arrays.copyOf(xyz, n * 6); }
            xyz[3 * n] = (float) (e - ae); xyz[3 * n + 1] = (float) (n0 - an); xyz[3 * n + 2] = (float) u; col[n++] = c;
        }
    }

    final HashMap<Long, Chunk> chunks = new HashMap<Long, Chunk>();
    /** Prvky, které se nepodařilo zpracovat (vynechané, zbytek sítě se postaví) – počet, první chyba, klíče OSM pro diagnostiku. */
    public int skipped; public String firstErr = ""; public final List<String> badKeys = new ArrayList<String>();
    static boolean finite(double[] e, double[] n) { for (int i = 0; i < e.length; i++) if (Double.isNaN(e[i]) || Double.isInfinite(e[i]) || Double.isNaN(n[i]) || Double.isInfinite(n[i])) return false; return true; }
    synchronized void bad(String what, long key, Throwable t) {
        skipped++;
        if (firstErr.length() == 0) { if (t == null) firstErr = what; else { StackTraceElement[] st = t.getStackTrace(); firstErr = what + ": " + t + (st.length > 0 ? " @" + st[0].getMethodName() + ":" + st[0].getLineNumber() : ""); } }
        if (badKeys.size() < 40) badKeys.add(what + " " + key);
    }
    /** Ortofoto pro barvu velkých ploch (náměstí, parkoviště, plochy u nádraží) po vrcholech – jako fotografická textura; null = pevná barva. */
    public Ortho photo;
    void tri3(int layer, double e0, double n0, double u0, int c0, double e1, double n1, double u1, int c1, double e2, double n2, double u2, int c2) {
        if (tris >= budget || Double.isNaN(u0) || Double.isNaN(u1) || Double.isNaN(u2)) return;
        int i = (int) Math.floor(e0 / 200), j = (int) Math.floor(n0 / 200);
        long k = ((long) layer << 60) ^ ((long) (i & 0x3FFFFFF) << 30) ^ (j & 0x3FFFFFFF);
        Chunk ch = chunks.get(k);
        if (ch == null) { ch = new Chunk(); ch.layer = layer; ch.ae = i * 200.0; ch.an = j * 200.0; chunks.put(k, ch); }
        ch.v(e0, n0, u0, c0); ch.v(e1, n1, u1, c1); ch.v(e2, n2, u2, c2); tris++;
    }
    /** Barva z ortofota (mírně zesvětlená kvůli stínování), jinak výchozí. */
    int photoCol(double e, double n, int def) {
        Ortho o = photo; if (o == null) return def;
        int c = o.rgb(e, n); if (c == 0) return def;
        return shade(c, 1.06) | 0xFF000000;
    }
    int tris, budget;
    double lx = Math.sin(Math.toRadians(225)), ly = Math.cos(Math.toRadians(225));

    void tri(int layer, double e0, double n0, double u0, double e1, double n1, double u1, double e2, double n2, double u2, int c) {
        if (tris >= budget || Double.isNaN(u0) || Double.isNaN(u1) || Double.isNaN(u2)) return;
        int i = (int) Math.floor(e0 / 200), j = (int) Math.floor(n0 / 200);
        long k = ((long) layer << 60) ^ ((long) (i & 0x3FFFFFF) << 30) ^ (j & 0x3FFFFFFF);
        Chunk ch = chunks.get(k);
        if (ch == null) { ch = new Chunk(); ch.layer = layer; ch.ae = i * 200.0; ch.an = j * 200.0; chunks.put(k, ch); }
        ch.v(e0, n0, u0, c); ch.v(e1, n1, u1, c); ch.v(e2, n2, u2, c); tris++;
    }
    void quad(int layer, double ea, double na, double ua, double eb, double nb, double ub, double ec, double nc, double uc, double ed, double nd, double ud, int c) {
        tri(layer, ea, na, ua, eb, nb, ub, ec, nc, uc, c); tri(layer, ea, na, ua, ec, nc, uc, ed, nd, ud, c);
    }
    /** Svislá stěna mezi (e0, n0) a (e1, n1) od výšky a po b, odstín podle natočení ke slunci. */
    void wall(int layer, double e0, double n0, double a0, double b0, double e1, double n1, double a1, double b1, int c) {
        double dx = e1 - e0, dy = n1 - n0, l = Math.hypot(dx, dy); if (l < 1e-6) return;
        double f = 0.72 + 0.35 * Math.max(0, (dy / l) * lx - (dx / l) * ly);
        quad(layer, e0, n0, a0, e1, n1, a1, e1, n1, b1, e0, n0, b0, shade(c, f));
    }
    static int shade(int c, double f) {
        int r = (int) Math.min(255, ((c >> 16) & 255) * f), g = (int) Math.min(255, ((c >> 8) & 255) * f), b = (int) Math.min(255, (c & 255) * f);
        return 0xFF000000 | r << 16 | g << 8 | b;
    }

    static final int ASPH = 0xFF4E5257, ASPH2 = 0xFF575B60, ASPH_S = 0xFF5D6065, PAVE = 0xFFA7A199, CURBC = 0xFFC9C7C1, MARK = 0xFFE4E4E0,
            PLAZAC = 0xFFB2A998, DIRT = 0xFF9A8366, FOOT = 0xFF8F8C86, CONC = 0xFFA3A19C, GUARD = 0xFF6E7378;

    final Q mq = new Q();
    /** Výška povrchu silnice ve vrcholu: mimo křižovatky z vlastního profilu, v nich ze společného pole (sedí na sebe). */
    double zAt(R r, int i, double e, double n) {
        if (!r.nearJ[i]) return r.z[i];
        probe(e, n, Double.NaN, mq); return Double.isNaN(mq.z) ? r.z[i] : mq.z;
    }
    int typeAt(double e, double n) { return probe(e, n, Double.NaN, mq).type; }
    /** Je bod ve vozovce jiné silnice než ri? */
    boolean otherRoad(int ri, double e, double n) { mq.self = ri; int t = probe(e, n, Double.NaN, mq).type; mq.self = -1; return t == ROAD; }

    /** Síť všech silnic do kousků po 200 m (nejvýš budget trojúhelníků, nejbližší napřed). */
    Dem mdem;
    public List<Chunk> mesh(Dem dem, int budgetTris) {
        chunks.clear(); tris = 0; budget = budgetTris; mdem = dem;
        Integer[] ord = new Integer[roads.size()];
        final double[] dist = new double[roads.size()];
        for (int i = 0; i < ord.length; i++) { ord[i] = i; R r = roads.get(i); dist[i] = Math.hypot(r.e[r.k / 2] - cx, r.n[r.k / 2] - cy) + (r.path ? 150 : 0); }
        Arrays.sort(ord, new java.util.Comparator<Integer>() { public int compare(Integer a, Integer b) { return Double.compare(dist[a], dist[b]); } });
        for (Poly a : areas) { try { areaMesh(a, dem); } catch (Throwable t) { bad("plocha", a.key, t); } }
        for (int oi : ord) {
            R r = roads.get(oi);
            if (Double.isNaN(r.z[0])) continue;
            try {
                if (r.bridge) bridgeMesh(r);
                else if (r.tram) tramMesh(r, dem);
                else if (r.path) pathMesh(r, dem);
                else if (r.rail) railMesh(r);
                else roadMesh(oi, r);
            } catch (Throwable t) { bad(r.bridge ? "most" : r.rail ? "kolej" : "silnice", 0, t); }
        }
        try { piers(dem); } catch (Throwable t) { bad("pilíře", 0, t); }
        waterMesh();
        return new ArrayList<Chunk>(chunks.values());
    }

    void roadMesh(int ri, R r) {
        int k = r.k; double[] nv = new double[5];
        double[] le = new double[k], ln = new double[k], re = new double[k], rnn = new double[k], zc = new double[k], zl = new double[k], zr = new double[k], nx = new double[k], ny = new double[k], sc = new double[k];
        for (int i = 0; i < k; i++) {
            nrm(r, i, nv); nx[i] = nv[0]; ny[i] = nv[1]; sc[i] = nv[2];
            double h = r.hw[i] * nv[2];
            le[i] = r.e[i] + nv[0] * h; ln[i] = r.n[i] + nv[1] * h; re[i] = r.e[i] - nv[0] * h; rnn[i] = r.n[i] - nv[1] * h;
            zc[i] = zAt(r, i, r.e[i], r.n[i]); zl[i] = zAt(r, i, le[i], ln[i]); zr[i] = zAt(r, i, re[i], rnn[i]);
        }
        int asph = r.service > 0 || r.kind >= 5 ? ASPH_S : r.kind >= 4 ? ASPH2 : ASPH;
        final double U = 0.02;
        for (int i = 0; i + 1 < k; i++) {
            quad(1, le[i], ln[i], zl[i] + U, le[i + 1], ln[i + 1], zl[i + 1] + U, r.e[i + 1], r.n[i + 1], zc[i + 1] + U, r.e[i], r.n[i], zc[i] + U, asph);
            quad(1, r.e[i], r.n[i], zc[i] + U, r.e[i + 1], r.n[i + 1], zc[i + 1] + U, re[i + 1], rnn[i + 1], zr[i + 1] + U, re[i], rnn[i], zr[i] + U, asph);
        }
        // konce: kotouč (zaoblený konec / kout křižovatky) a prstenec chodníku
        for (int end = 0; end < 2; end++) {
            if (end == 0 ? r.open0 : r.open1) continue;                         // navazuje most (podjezd): bez čela
            int i = end == 0 ? 0 : k - 1;
            double ce = r.e[i], cn = r.n[i], rad = r.hw[i], sw = Math.max(r.sl[i], r.sr[i]);
            double a0 = Math.atan2(end == 0 ? -(r.n[1] - r.n[0]) : r.n[k - 1] - r.n[k - 2], end == 0 ? -(r.e[1] - r.e[0]) : r.e[k - 1] - r.e[k - 2]);
            int S = 12;
            for (int q = 0; q < S; q++) {
                double t0 = a0 - Math.PI / 2 + Math.PI * q / S, t1 = a0 - Math.PI / 2 + Math.PI * (q + 1) / S;
                double x0 = ce + Math.cos(t0) * rad, y0 = cn + Math.sin(t0) * rad, x1 = ce + Math.cos(t1) * rad, y1 = cn + Math.sin(t1) * rad;
                double zc0 = zAt(r, i, ce, cn), z0 = zAt(r, i, x0, y0), z1 = zAt(r, i, x1, y1);
                tri(1, ce, cn, zc0 + U, x0, y0, z0 + U, x1, y1, z1 + U, asph);
                if (sw > 0.3) {
                    double R2 = rad + sw, mx = ce + Math.cos((t0 + t1) / 2) * (rad + sw / 2), my = cn + Math.sin((t0 + t1) / 2) * (rad + sw / 2);
                    if (typeAt(mx, my) != WALK) continue;
                    double X0 = ce + Math.cos(t0) * R2, Y0 = cn + Math.sin(t0) * R2, X1 = ce + Math.cos(t1) * R2, Y1 = cn + Math.sin(t1) * R2;
                    double top0 = z0 + CURB + 0.015, top1 = z1 + CURB + 0.015;
                    quad(1, x0, y0, top0, X0, Y0, top0, X1, Y1, top1, x1, y1, top1, PAVE);
                    wall(1, x1, y1, z1, top1, x0, y0, z0, top0, CURBC);
                    wall(1, X0, Y0, top0 - 0.3, top0, X1, Y1, top1 - 0.3, top1, PAVE);
                }
            }
        }
        // chodníky a stání po stranách
        for (int side = 0; side < 2; side++) {
            double sg = side == 0 ? 1 : -1; double[] sw = side == 0 ? r.sl : r.sr, pk = side == 0 ? r.pl : r.pr;
            boolean prev = false;
            for (int i = 0; i + 1 < k; i++) {
                double w0 = sw[i], w1 = sw[i + 1];
                boolean walk = w0 > 0.3 && w1 > 0.3;
                double ie0 = r.e[i] + sg * nx[i] * r.hw[i] * sc[i], in0 = r.n[i] + sg * ny[i] * r.hw[i] * sc[i];
                double ie1 = r.e[i + 1] + sg * nx[i + 1] * r.hw[i + 1] * sc[i + 1], in1 = r.n[i + 1] + sg * ny[i + 1] * r.hw[i + 1] * sc[i + 1];
                double zi0 = side == 0 ? zl[i] : zr[i], zi1 = side == 0 ? zl[i + 1] : zr[i + 1];
                if (walk) {
                    double me = (r.e[i] + r.e[i + 1]) / 2 + sg * (nx[i] + nx[i + 1]) / 2 * (r.hw[i] + w0 / 2), mn = (r.n[i] + r.n[i + 1]) / 2 + sg * (ny[i] + ny[i + 1]) / 2 * (r.hw[i] + w0 / 2);
                    double ce2 = (ie0 + ie1) / 2 + sg * (nx[i] + nx[i + 1]) / 2 * 0.25, cn2 = (in0 + in1) / 2 + sg * (ny[i] + ny[i + 1]) / 2 * 0.25;
                    walk = typeAt(me, mn) == WALK && typeAt(ce2, cn2) == WALK;
                }
                if (walk) {
                    double oe0 = r.e[i] + sg * nx[i] * (r.hw[i] + w0) * sc[i], on0 = r.n[i] + sg * ny[i] * (r.hw[i] + w0) * sc[i];
                    double oe1 = r.e[i + 1] + sg * nx[i + 1] * (r.hw[i + 1] + w1) * sc[i + 1], on1 = r.n[i + 1] + sg * ny[i + 1] * (r.hw[i + 1] + w1) * sc[i + 1];
                    double ke0 = r.e[i] + sg * nx[i] * (r.hw[i] + 0.15) * sc[i], kn0 = r.n[i] + sg * ny[i] * (r.hw[i] + 0.15) * sc[i];
                    double ke1 = r.e[i + 1] + sg * nx[i + 1] * (r.hw[i + 1] + 0.15) * sc[i + 1], kn1 = r.n[i + 1] + sg * ny[i + 1] * (r.hw[i + 1] + 0.15) * sc[i + 1];
                    double t0 = zi0 + CURB + 0.015, t1 = zi1 + CURB + 0.015;
                    quad(1, ie0, in0, t0, ie1, in1, t1, ke1, kn1, t1, ke0, kn0, t0, CURBC);              // obrubník nahoře
                    quad(1, ke0, kn0, t0, ke1, kn1, t1, oe1, on1, t1, oe0, on0, t0, PAVE);              // dlažba
                    if (side == 0) wall(1, ie1, in1, zi1, t1, ie0, in0, zi0, t0, CURBC); else wall(1, ie0, in0, zi0, t0, ie1, in1, zi1, t1, CURBC);
                    if (side == 0) wall(1, oe0, on0, t0 - 0.3, t0, oe1, on1, t1 - 0.3, t1, PAVE); else wall(1, oe1, on1, t1 - 0.3, t1, oe0, on0, t0 - 0.3, t0, PAVE);
                    if (!prev) wall(1, ie0, in0, zi0, t0, oe0, on0, zi0, t0, CURBC);                  // čelo začátku
                } else if (prev) {
                    double oe0 = r.e[i] + sg * nx[i] * (r.hw[i] + sw[i]) * sc[i], on0 = r.n[i] + sg * ny[i] * (r.hw[i] + sw[i]) * sc[i];
                    wall(1, oe0, on0, zi0, zi0 + CURB + 0.015, ie0, in0, zi0, zi0 + CURB + 0.015, CURBC);   // čelo konce
                } else if (!walk) {
                    // krajnice bez chodníku: tmavý okraj dolů (zakryje terén pod hranou)
                    if (side == 0) wall(1, ie0, in0, zi0 - 0.35, zi0 + U, ie1, in1, zi1 - 0.35, zi1 + U, 0xFF3E4246); else wall(1, ie1, in1, zi1 - 0.35, zi1 + U, ie0, in0, zi0 - 0.35, zi0 + U, 0xFF3E4246);
                }
                prev = walk;
                // stání u uličky parkoviště: asfalt + čáry po 2,5 m
                double p0 = pk[i], p1 = pk[i + 1];
                if (p0 > 0.5 && p1 > 0.5) {
                    double me = (r.e[i] + r.e[i + 1]) / 2 + sg * nx[i] * (r.hw[i] + p0 / 2), mn = (r.n[i] + r.n[i + 1]) / 2 + sg * ny[i] * (r.hw[i] + p0 / 2);
                    if (typeAt(me, mn) == PARK) {
                        double oe0 = r.e[i] + sg * nx[i] * (r.hw[i] + p0) * sc[i], on0 = r.n[i] + sg * ny[i] * (r.hw[i] + p0) * sc[i];
                        double oe1 = r.e[i + 1] + sg * nx[i + 1] * (r.hw[i + 1] + p1) * sc[i + 1], on1 = r.n[i + 1] + sg * ny[i + 1] * (r.hw[i + 1] + p1) * sc[i + 1];
                        quad(1, ie0, in0, zi0 + U, ie1, in1, zi1 + U, oe1, on1, zi1 + U, oe0, on0, zi0 + U, asph);
                    }
                }
            }
        }
        // opěrné zdi v zářezu podjezdu: od chodníku / krajnice nahoru k terénu
        if (mdem != null) for (int side = 0; side < 2; side++) {
            double sg = side == 0 ? 1 : -1; double[] sw = side == 0 ? r.sl : r.sr;
            for (int i = 0; i + 1 < k; i++) {
                if (!r.wall[i] || !r.wall[i + 1]) continue;
                double o0 = r.hw[i] + sw[i] + 0.3, o1 = r.hw[i + 1] + sw[i + 1] + 0.3;
                double e0 = r.e[i] + sg * nx[i] * o0 * sc[i], n0 = r.n[i] + sg * ny[i] * o0 * sc[i], e1 = r.e[i + 1] + sg * nx[i + 1] * o1 * sc[i + 1], n1 = r.n[i + 1] + sg * ny[i + 1] * o1 * sc[i + 1];
                double g0 = mdem.h(e0 + sg * nx[i] * 1.2, n0 + sg * ny[i] * 1.2), g1 = mdem.h(e1 + sg * nx[i + 1] * 1.2, n1 + sg * ny[i + 1] * 1.2);
                double b0 = (side == 0 ? zl[i] : zr[i]) + (sw[i] > 0 ? CURB : 0) - 0.3, b1 = (side == 0 ? zl[i + 1] : zr[i + 1]) + (sw[i + 1] > 0 ? CURB : 0) - 0.3;
                if (Double.isNaN(g0) || Double.isNaN(g1) || g0 < b0 + 0.6 && g1 < b1 + 0.6) continue;
                double t0 = Math.max(b0 + 0.6, g0 + 0.3), t1 = Math.max(b1 + 0.6, g1 + 0.3);
                if (side == 0) wall(1, e1, n1, b1, t1, e0, n0, b0, t0, CONC); else wall(1, e0, n0, b0, t0, e1, n1, b1, t1, CONC);
            }
        }
        markings(ri, r, nx, ny, zc, asph);
    }

    /** Značení: přerušovaná středová čára a okraje (hlavní silnice), čáry stání, přechody u křižovatek ve městě. */
    void markings(int ri, R r, double[] nx, double[] ny, double[] zc, int asph) {
        int k = r.k; final double U = 0.045;
        boolean center = r.kind <= 3 && r.service == 0 && r.hw[k / 2] * 2 >= 5.5;
        double dash = r.kind == 0 ? 6 : 3, gap = r.kind == 0 ? 12 : 6;
        for (int i = 0; i + 1 < k; i++) {
            double s0 = r.s[i], s1 = r.s[i + 1], L = s1 - s0; if (L < 1e-6) continue;
            double de = (r.e[i + 1] - r.e[i]) / L, dn = (r.n[i + 1] - r.n[i]) / L;
            if (center) {
                double per = dash + gap, a = Math.floor(s0 / per) * per;
                for (double st = a; st < s1; st += per) {
                    double q0 = Math.max(s0, st), q1 = Math.min(s1, st + dash); if (q1 <= q0) continue;
                    double e0 = r.e[i] + de * (q0 - s0), n0 = r.n[i] + dn * (q0 - s0), e1 = r.e[i] + de * (q1 - s0), n1 = r.n[i] + dn * (q1 - s0);
                    if (otherRoad(ri, (e0 + e1) / 2, (n0 + n1) / 2)) continue;
                    double z0 = zc[i] + (zc[i + 1] - zc[i]) * (q0 - s0) / L + U, z1 = zc[i] + (zc[i + 1] - zc[i]) * (q1 - s0) / L + U;
                    double w = 0.065;
                    quad(2, e0 - dn * w, n0 + de * w, z0, e1 - dn * w, n1 + de * w, z1, e1 + dn * w, n1 - de * w, z1, e0 + dn * w, n0 - de * w, z0, MARK);
                }
            }
            if (r.kind <= 2 && r.service == 0 && r.sl[i] == 0 && r.sr[i] == 0) for (int sd = -1; sd <= 1; sd += 2) {          // okrajové čáry mimo město
                double off = sd * (r.hw[i] - 0.35), e0 = r.e[i] + nx[i] * off, n0 = r.n[i] + ny[i] * off, e1 = r.e[i + 1] + nx[i + 1] * off, n1 = r.n[i + 1] + ny[i + 1] * off;
                if (otherRoad(ri, (e0 + e1) / 2, (n0 + n1) / 2)) continue;
                double w = 0.06;
                quad(2, e0 - dn * w, n0 + de * w, zc[i] + U, e1 - dn * w, n1 + de * w, zc[i + 1] + U, e1 + dn * w, n1 - de * w, zc[i + 1] + U, e0 + dn * w, n0 - de * w, zc[i] + U, MARK);
            }
            if (r.service == 1) for (int sd = -1; sd <= 1; sd += 2) {                               // čáry stání
                double[] pk = sd > 0 ? r.pl : r.pr; if (pk[i] < 2) continue;
                for (double st = Math.ceil(s0 / 2.5) * 2.5; st < s1; st += 2.5) {
                    double e0 = r.e[i] + de * (st - s0), n0 = r.n[i] + dn * (st - s0), z = zc[i] + (zc[i + 1] - zc[i]) * (st - s0) / L + U;
                    double a = r.hw[i] + 0.1, b = r.hw[i] + Math.min(4.8, pk[i] - 0.1);
                    double xa = e0 + sd * nx[i] * a, ya = n0 + sd * ny[i] * a, xb = e0 + sd * nx[i] * b, yb = n0 + sd * ny[i] * b;
                    if (typeAt((xa + xb) / 2, (ya + yb) / 2) != PARK) continue;
                    double w = 0.06;
                    quad(2, xa - de * w, ya - dn * w, z, xb - de * w, yb - dn * w, z, xb + de * w, yb + dn * w, z, xa + de * w, ya + dn * w, z, MARK);
                }
            }
        }
        // přechody pro chodce na koncích u křižovatek (ve městě, s chodníky)
        if (r.kind >= 2 && r.kind <= 4 && r.service == 0) for (int end = 0; end < 2; end++) {
            int i = end == 0 ? 0 : k - 1;
            if (r.node[i] == 0) continue;
            double[] nd = nodes.get(r.node[i]); if (nd == null || nd[2] < 3) continue;
            boolean walks = false;
            for (int j = 0; j < k && Math.abs(r.s[end == 0 ? j : k - 1 - j] - r.s[i]) < 30; j++) { int jj = end == 0 ? j : k - 1 - j; if (r.sl[jj] + r.sr[jj] >= 1) { walks = true; break; } }
            if (!walks) continue;
            double want = 0; for (int j = 0; j < k && Math.abs(r.s[j] - r.s[i]) < 40; j++) { int jj = end == 0 ? j : k - 1 - j; if (!otherRoadOrWalk(ri, r.e[jj], r.n[jj])) { want = Math.abs(r.s[jj] - r.s[i]) + 1.8; break; } }
            if (want <= 0) continue;
            double sAt = end == 0 ? want : r.s[k - 1] - want;
            int j = 0; while (j + 1 < k - 1 && r.s[j + 1] < sAt) j++;
            double L = r.s[j + 1] - r.s[j]; if (L < 1e-6) continue;
            double t = (sAt - r.s[j]) / L, ce = r.e[j] + (r.e[j + 1] - r.e[j]) * t, cn = r.n[j] + (r.n[j + 1] - r.n[j]) * t, z = zc[j] + (zc[j + 1] - zc[j]) * t + U;
            double de = (r.e[j + 1] - r.e[j]) / L, dn = (r.n[j + 1] - r.n[j]) / L, hw = r.hw[j];
            for (double off = -hw + 0.5; off + 0.5 <= hw - 0.3; off += 1.0) {
                double pe = ce + nx[j] * (off + 0.25), pn = cn + ny[j] * (off + 0.25);
                quad(2, pe - de * 1.5 - nx[j] * 0.25, pn - dn * 1.5 - ny[j] * 0.25, z, pe + de * 1.5 - nx[j] * 0.25, pn + dn * 1.5 - ny[j] * 0.25, z,
                        pe + de * 1.5 + nx[j] * 0.25, pn + dn * 1.5 + ny[j] * 0.25, z, pe - de * 1.5 + nx[j] * 0.25, pn - dn * 1.5 + ny[j] * 0.25, z, MARK);
            }
        }
    }
    boolean otherRoadOrWalk(int ri, double e, double n) {
        mq.self = ri; probe(e, n, Double.NaN, mq); mq.self = -1;
        if (mq.type == ROAD) return true;
        // chodník jiné silnice (ne vlastní): vlastní chodník probe se self nevidí, takže WALK = cizí
        return mq.type == WALK;
    }

    /** Plocha parkoviště / náměstí: ořez uší, trojúhelníky zjemněné na hrany ≤ 6 m, výška z povrchu. */
    void areaMesh(Poly a, Dem dem) {
        int m = a.e.length; if (m < 3) return;
        int[] tr = earcut(a.e, a.n);
        int col = a.type == 1 ? ASPH_S : PLAZAC;
        for (int q = 0; q + 2 < tr.length; q += 3) sub(a, dem, a.e[tr[q]], a.n[tr[q]], a.e[tr[q + 1]], a.n[tr[q + 1]], a.e[tr[q + 2]], a.n[tr[q + 2]], col, 0);
        for (int i = 0; i < m; i++) {                                     // okraj dolů
            int j = (i + 1) % m;
            double z0 = areaZ(a, dem, a.e[i], a.n[i]), z1 = areaZ(a, dem, a.e[j], a.n[j]);
            wall(0, a.e[i], a.n[i], z0 - 0.3, z0 + 0.01, a.e[j], a.n[j], z1 - 0.3, z1 + 0.01, col);
        }
    }
    double areaZ(Poly a, Dem dem, double e, double n) {
        double d = dem.h(e, n); probe(e, n, d, mq);
        if (mq.type == PARK || mq.type == PLAZA || mq.type == ROAD) return mq.surf;
        return Double.isNaN(d) ? mq.z : d;
    }
    void sub(Poly a, Dem dem, double e0, double n0, double e1, double n1, double e2, double n2, int c, int depth) {
        double l01 = Math.hypot(e1 - e0, n1 - n0), l12 = Math.hypot(e2 - e1, n2 - n1), l20 = Math.hypot(e0 - e2, n0 - n2), mx = Math.max(l01, Math.max(l12, l20));
        boolean ph = photo != null && tris < budget / 4 && (a.x1 - a.x0) * (a.y1 - a.y0) > 150;   // fotka jen do čtvrtiny rozpočtu – silnice a voda mají přednost
        if (mx > (ph ? 2.5 : 6) && depth < (ph ? 14 : 10)) {
            if (mx == l01) { double me = (e0 + e1) / 2, mn = (n0 + n1) / 2; sub(a, dem, e0, n0, me, mn, e2, n2, c, depth + 1); sub(a, dem, me, mn, e1, n1, e2, n2, c, depth + 1); }
            else if (mx == l12) { double me = (e1 + e2) / 2, mn = (n1 + n2) / 2; sub(a, dem, e0, n0, e1, n1, me, mn, c, depth + 1); sub(a, dem, e0, n0, me, mn, e2, n2, c, depth + 1); }
            else { double me = (e2 + e0) / 2, mn = (n2 + n0) / 2; sub(a, dem, e0, n0, e1, n1, me, mn, c, depth + 1); sub(a, dem, me, mn, e1, n1, e2, n2, c, depth + 1); }
            return;
        }
        if (ph) { tri3(0, e0, n0, areaZ(a, dem, e0, n0) + 0.012, photoCol(e0, n0, c), e1, n1, areaZ(a, dem, e1, n1) + 0.012, photoCol(e1, n1, c), e2, n2, areaZ(a, dem, e2, n2) + 0.012, photoCol(e2, n2, c)); return; }
        tri(0, e0, n0, areaZ(a, dem, e0, n0) + 0.012, e1, n1, areaZ(a, dem, e1, n1) + 0.012, e2, n2, areaZ(a, dem, e2, n2) + 0.012, c);
    }
    /** Ořez uší (nekonvexní mnohoúhelník) → indexy trojúhelníků. */
    static int[] earcut(double[] e, double[] n) {
        int k = e.length; int[] ix = new int[k], out = new int[Math.max(0, (k - 2) * 3)]; int no = 0;
        double area = 0; for (int i = 0; i < k; i++) { int j = (i + 1) % k; area += e[i] * n[j] - e[j] * n[i]; }
        for (int i = 0; i < k; i++) ix[i] = area > 0 ? i : k - 1 - i;
        int m = k, guard = k * k + 10;
        while (m > 3 && guard-- > 0) {
            boolean cut = false;
            for (int i = 0; i < m; i++) {
                int a = ix[(i + m - 1) % m], b = ix[i], d = ix[(i + 1) % m];
                double cr = (e[b] - e[a]) * (n[d] - n[a]) - (n[b] - n[a]) * (e[d] - e[a]);
                if (cr <= 1e-9) continue;
                boolean in = false;
                for (int q = 0; q < m && !in; q++) { int v = ix[q]; if (v == a || v == b || v == d) continue; in = inTri(e[v], n[v], e[a], n[a], e[b], n[b], e[d], n[d]); }
                if (in) continue;
                out[no++] = a; out[no++] = b; out[no++] = d;
                System.arraycopy(ix, i + 1, ix, i, m - i - 1); m--; cut = true; break;
            }
            if (!cut) break;
        }
        for (int i = 1; i + 1 < m && no + 3 <= out.length; i++) { out[no++] = ix[0]; out[no++] = ix[i]; out[no++] = ix[i + 1]; }
        return Arrays.copyOf(out, no);
    }
    static boolean inTri(double px, double py, double ax, double ay, double bx, double by, double cx, double cy) {
        double d1 = (px - bx) * (ay - by) - (ax - bx) * (py - by), d2 = (px - cx) * (by - cy) - (bx - cx) * (py - cy), d3 = (px - ax) * (cy - ay) - (cx - ax) * (py - ay);
        boolean neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
        return !(neg && pos);
    }

    /** Cesta, polňačka, pěšina: pás na upraveném terénu (terén nemění). */
    void pathMesh(R r, Dem dem) {
        int k = r.k; double[] nv = new double[5];
        int col = r.foot ? PAVE : r.unpaved || r.src.track ? DIRT : FOOT;
        double pe = 0, pn = 0, qe = 0, qn = 0, pz = 0, qz = 0;
        for (int i = 0; i < k; i++) {
            nrm(r, i, nv); double h = r.hw[i] * nv[2];
            double ae = r.e[i] + nv[0] * h, an = r.n[i] + nv[1] * h, be2 = r.e[i] - nv[0] * h, bn = r.n[i] - nv[1] * h;
            double za = probe(ae, an, dem.h(ae, an), mq).surf + 0.03, zb = probe(be2, bn, dem.h(be2, bn), mq).surf + 0.03;
            if (i > 0) quad(1, pe, pn, pz, ae, an, za, be2, bn, zb, qe, qn, qz, col);
            pe = ae; pn = an; pz = za; qe = be2; qn = bn; qz = zb;
        }
    }

    static final int BALLAST = 0xFF857D72, SLEEPER = 0xFF8C8882, RAILC = 0xFF9AA0A6, RAILT = 0xFFC4C9CE, RAILD = 0xFF4A4C50;
    /** Koleje na náspu: kolejové lože (koruna a svahy), betonové pražce po 0,6 m, dvě kolejnice. */
    void railMesh(R r) {
        int k = r.k; double[] nv = new double[5];
        double[] nx = new double[k], ny = new double[k], zc = new double[k];
        for (int i = 0; i < k; i++) { nrm(r, i, nv); nx[i] = nv[0]; ny[i] = nv[1]; zc[i] = zAt(r, i, r.e[i], r.n[i]); }
        trackMesh(r, nx, ny, zc, true, 0);
    }
    /** Pražce a kolejnice nad výškou z (+lift): ballast = s ložem a svahy (trať), jinak jen kolejnice (most, tramvaj). */
    void trackMesh(R r, double[] nx, double[] ny, double[] zc, boolean ballast, double lift) {
        int k = r.k; double top = 0.3 + lift, hw = r.hw[0];
        for (int i = 0; i + 1 < k; i++) {
            double z0 = zc[i], z1 = zc[i + 1];
            if (ballast) {
                double a = 1.45, b = hw + 0.75;                                  // koruna lože a pata svahu
                double[] o = { -b, -a, a, b }; double[] h = { -0.05, top, top, -0.05 };
                for (int q = 0; q < 3; q++)
                    quad(1, r.e[i] + nx[i] * o[q], r.n[i] + ny[i] * o[q], z0 + h[q], r.e[i + 1] + nx[i + 1] * o[q], r.n[i + 1] + ny[i + 1] * o[q], z1 + h[q],
                            r.e[i + 1] + nx[i + 1] * o[q + 1], r.n[i + 1] + ny[i + 1] * o[q + 1], z1 + h[q + 1], r.e[i] + nx[i] * o[q + 1], r.n[i] + ny[i] * o[q + 1], z0 + h[q + 1], q == 1 ? BALLAST : shade(BALLAST, 0.85));
            }
            // pražce
            double s0 = r.s[i], s1 = r.s[i + 1], L = s1 - s0; if (L < 1e-6) continue;
            double de = (r.e[i + 1] - r.e[i]) / L, dn = (r.n[i + 1] - r.n[i]) / L;
            for (double st = Math.ceil(s0 / 0.6) * 0.6; st < s1; st += 0.6) {
                double t = (st - s0) / L, ce = r.e[i] + de * (st - s0), cn = r.n[i] + dn * (st - s0), z = z0 + (z1 - z0) * t + top + 0.02;
                double px = nx[i] * 1.3, py = ny[i] * 1.3, fx = de * 0.13, fy = dn * 0.13;
                quad(2, ce - px - fx, cn - py - fy, z, ce + px - fx, cn + py - fy, z, ce + px + fx, cn + py + fy, z, ce - px + fx, cn - py + fy, z, SLEEPER);
            }
            // kolejnice (rozchod 1 435 mm): hlava + boky
            for (int sd = -1; sd <= 1; sd += 2) {
                double g = sd * 0.7175, w = 0.036;
                double ae = r.e[i] + nx[i] * g, an = r.n[i] + ny[i] * g, be = r.e[i + 1] + nx[i + 1] * g, bn = r.n[i + 1] + ny[i + 1] * g;
                double za = z0 + top + 0.17, zb = z1 + top + 0.17;
                quad(2, ae - nx[i] * w, an - ny[i] * w, za, be - nx[i + 1] * w, bn - ny[i + 1] * w, zb, be + nx[i + 1] * w, bn + ny[i + 1] * w, zb, ae + nx[i] * w, an + ny[i] * w, za, RAILT);
                wall(2, ae + nx[i] * w, an + ny[i] * w, za - 0.15, za, be + nx[i + 1] * w, bn + ny[i + 1] * w, zb - 0.15, zb, RAILC);
                wall(2, be - nx[i + 1] * w, bn - ny[i + 1] * w, zb - 0.15, zb, ae - nx[i] * w, an - ny[i] * w, za - 0.15, za, RAILC);
            }
        }
    }
    /** Tramvaj: v ulici zapuštěné kolejnice, mimo ulici na štěrku s pražci. */
    void tramMesh(R r, Dem dem) {
        int k = r.k; double[] nv = new double[5], nx = new double[k], ny = new double[k], zc = new double[k]; boolean street = false; int onRoad = 0;
        for (int i = 0; i < k; i++) { nrm(r, i, nv); nx[i] = nv[0]; ny[i] = nv[1]; probe(r.e[i], r.n[i], dem.h(r.e[i], r.n[i]), mq); zc[i] = mq.surf; if (mq.type == ROAD) onRoad++; }
        street = onRoad * 2 > k;
        if (!street) { for (int i = 0; i < k; i++) zc[i] -= 0.25; trackMesh(r, nx, ny, zc, true, 0); return; }
        for (int i = 0; i + 1 < k; i++) for (int sd = -1; sd <= 1; sd += 2) {
            double g = sd * 0.7175, w = 0.05;
            double ae = r.e[i] + nx[i] * g, an = r.n[i] + ny[i] * g, be = r.e[i + 1] + nx[i + 1] * g, bn = r.n[i + 1] + ny[i + 1] * g;
            quad(2, ae - nx[i] * w, an - ny[i] * w, zc[i] + 0.04, be - nx[i + 1] * w, bn - ny[i + 1] * w, zc[i + 1] + 0.04, be + nx[i + 1] * w, bn + ny[i + 1] * w, zc[i + 1] + 0.04, ae + nx[i] * w, an + ny[i] * w, zc[i] + 0.04, RAILD);
        }
    }

    /** Most: mostovka, boky, zábradlí a pilíře. */
    void bridgeMesh(R r) {
        int k = r.k; double[] nv = new double[5];
        double[] le = new double[k], ln = new double[k], re = new double[k], rnn = new double[k], nx = new double[k], ny = new double[k], sc = new double[k];
        double sw = 0; for (int i = 0; i < k; i++) sw = Math.max(sw, Math.max(r.sl[i], r.sr[i]));
        for (int i = 0; i < k; i++) { nrm(r, i, nv); nx[i] = nv[0]; ny[i] = nv[1]; sc[i] = nv[2]; double h = (r.hw[i] + sw + (sw > 0 ? 0.15 : 0.4)) * nv[2]; le[i] = r.e[i] + nv[0] * h; ln[i] = r.n[i] + nv[1] * h; re[i] = r.e[i] - nv[0] * h; rnn[i] = r.n[i] - nv[1] * h; }
        int asph = r.rail ? BALLAST : r.kind >= 5 ? ASPH_S : ASPH;
        if (r.rail) { double[] zc = new double[k]; for (int i = 0; i < k; i++) zc[i] = r.z[i] - 0.25; trackMesh(r, nx, ny, zc, false, 0); }
        for (int i = 0; i + 1 < k; i++) {
            double z0 = r.z[i] + 0.02, z1 = r.z[i + 1] + 0.02;
            if (sw > 0) {                                                         // vozovka a chodníky s obrubníkem
                for (int sd = -1; sd <= 1; sd += 2) {
                    double a0 = r.hw[i] * sc[i], a1 = r.hw[i + 1] * sc[i + 1], b0 = (r.hw[i] + sw + 0.15) * sc[i], b1 = (r.hw[i + 1] + sw + 0.15) * sc[i + 1];
                    double ie0 = r.e[i] + sd * nx[i] * a0, in0 = r.n[i] + sd * ny[i] * a0, ie1 = r.e[i + 1] + sd * nx[i + 1] * a1, in1 = r.n[i + 1] + sd * ny[i + 1] * a1;
                    double oe0 = r.e[i] + sd * nx[i] * b0, on0 = r.n[i] + sd * ny[i] * b0, oe1 = r.e[i + 1] + sd * nx[i + 1] * b1, on1 = r.n[i + 1] + sd * ny[i + 1] * b1;
                    quad(1, r.e[i], r.n[i], z0, r.e[i + 1], r.n[i + 1], z1, ie1, in1, z1, ie0, in0, z0, asph);
                    quad(1, ie0, in0, z0 + CURB, ie1, in1, z1 + CURB, oe1, on1, z1 + CURB, oe0, on0, z0 + CURB, PAVE);
                    if (sd > 0) wall(1, ie1, in1, z1, z1 + CURB, ie0, in0, z0, z0 + CURB, CURBC); else wall(1, ie0, in0, z0, z0 + CURB, ie1, in1, z1, z1 + CURB, CURBC);
                }
            } else
            quad(1, le[i], ln[i], z0, le[i + 1], ln[i + 1], z1, re[i + 1], rnn[i + 1], z1, re[i], rnn[i], z0, asph);
            quad(1, re[i], rnn[i], z0 - 0.9, re[i + 1], rnn[i + 1], z1 - 0.9, le[i + 1], ln[i + 1], z1 - 0.9, le[i], ln[i], z0 - 0.9, CONC);   // spodek
            wall(1, le[i + 1], ln[i + 1], z1 - 0.9, z1 + 0.15, le[i], ln[i], z0 - 0.9, z0 + 0.15, CONC);
            wall(1, re[i], rnn[i], z0 - 0.9, z0 + 0.15, re[i + 1], rnn[i + 1], z1 - 0.9, z1 + 0.15, CONC);
            double rb = sw > 0 ? CURB : 0.15;
            wall(1, le[i], ln[i], z0 + rb, z0 + rb + 0.95, le[i + 1], ln[i + 1], z1 + rb, z1 + rb + 0.95, GUARD);          // zábradlí / svodidla (oboustranně)
            wall(1, le[i + 1], ln[i + 1], z1 + rb, z1 + rb + 0.95, le[i], ln[i], z0 + rb, z0 + rb + 0.95, GUARD);
            wall(1, re[i], rnn[i], z0 + rb, z0 + rb + 0.95, re[i + 1], rnn[i + 1], z1 + rb, z1 + rb + 0.95, GUARD);
            wall(1, re[i + 1], rnn[i + 1], z1 + rb, z1 + rb + 0.95, re[i], rnn[i], z0 + rb, z0 + rb + 0.95, GUARD);
        }
    }

    /** Pilíře mostů (dole terén) – zvlášť, protože potřebují terén. */
    void piers(Dem dem) {
        for (R r : roads) {
            if (!r.bridge || Double.isNaN(r.z[0])) continue;
            for (double st = 20; st < r.s[r.k - 1] - 10; st += 25) {
                int j = 0; while (j + 1 < r.k - 1 && r.s[j + 1] < st) j++;
                double L = Math.max(1e-6, r.s[j + 1] - r.s[j]), t = (st - r.s[j]) / L;
                double e = r.e[j] + (r.e[j + 1] - r.e[j]) * t, n = r.n[j] + (r.n[j + 1] - r.n[j]) * t, top = r.z[j] + (r.z[j + 1] - r.z[j]) * t - 0.9, g = dem.h(e, n);
                if (Double.isNaN(g) || top - g < 2) continue;
                double s = 0.45;
                double[][] c = { { e - s, n - s }, { e + s, n - s }, { e + s, n + s }, { e - s, n + s } };
                for (int q = 0; q < 4; q++) { double[] a = c[q], b = c[(q + 1) % 4]; wall(1, a[0], a[1], g - 0.5, top, b[0], b[1], g - 0.5, top, CONC); }
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ voda

    /** Vodní tok (OSM waterway): kind 20 řeka, 21 kanál, 22 potok, 23 strouha. */
    public static final class WLine { public double[] e, n; public double w; public int kind; public boolean tunnel; public long key; }
    static final class WL { double[] e, n, s, z; double hw; int kind, k; boolean hid; boolean[] lake; }
    final List<WL> wl = new ArrayList<WL>(); final List<Poly> wp = new ArrayList<Poly>();
    double[] wpLevel = new double[0]; int[][] wpLines = new int[0][];
    final HashMap<Long, int[]> wlGrid = new HashMap<Long, int[]>(), wpGrid = new HashMap<Long, int[]>(), weGrid = new HashMap<Long, int[]>();
    double[] we = new double[0]; int nwe;                                   // hrany vodních ploch (x0, y0, x1, y1, plocha)
    static final double SHORE = 6;

    /** Přidat vodu: hladina řek z terénu vyhlazená a po proudu nestoupá, rybníky a nádrže rovně (spodní pětina výšek břehu). */
    public void addWater(List<WLine> lines, List<Poly> polys, Dem dem) {
        java.util.HashSet<Long> seen = new java.util.HashSet<Long>();
        for (WLine w : lines) {
            if (w.e.length < 2) continue;
            if (!finite(w.e, w.n)) { bad("tok (neplatné souřadnice)", w.key, null); continue; }
            long key = w.key != 0 ? w.key : wayKey(w.e, w.n); if (!seen.add(key)) continue;
            int cap = 16; double[] e = new double[cap], n = new double[cap]; int k = 0;
            for (int i = 0; i < w.e.length; i++) {
                int steps = i + 1 < w.e.length ? Math.max(1, (int) Math.ceil(Math.hypot(w.e[i + 1] - w.e[i], w.n[i + 1] - w.n[i]) / 4)) : 1;
                for (int s2 = 0; s2 < steps; s2++) {
                    if (k + 1 >= cap) { cap *= 2; e = Arrays.copyOf(e, cap); n = Arrays.copyOf(n, cap); }
                    double t = (double) s2 / steps;
                    e[k] = i + 1 < w.e.length ? w.e[i] + (w.e[i + 1] - w.e[i]) * t : w.e[i]; n[k] = i + 1 < w.e.length ? w.n[i] + (w.n[i + 1] - w.n[i]) * t : w.n[i]; k++;
                }
            }
            if (k < 2) continue;
            WL l = new WL(); l.k = k; l.e = Arrays.copyOf(e, k); l.n = Arrays.copyOf(n, k); l.hw = Math.max(0.5, w.w / 2); l.kind = w.kind; l.hid = w.tunnel;
            double[] raw = new double[k]; int good = 0; for (int i = 0; i < k; i++) { raw[i] = dem.h(l.e[i], l.n[i]); if (!Double.isNaN(raw[i])) good++; }
            if (good == 0) continue;
            for (int i = 0; i < k; i++) if (Double.isNaN(raw[i])) raw[i] = i > 0 ? raw[i - 1] : raw[Math.min(k - 1, i + 1)];
            if (raw[0] < raw[k - 1]) {                                             // po proudu dolů (OSM někdy obráceně)
                for (int i = 0; i < k / 2; i++) { double t; t = l.e[i]; l.e[i] = l.e[k - 1 - i]; l.e[k - 1 - i] = t; t = l.n[i]; l.n[i] = l.n[k - 1 - i]; l.n[k - 1 - i] = t; t = raw[i]; raw[i] = raw[k - 1 - i]; raw[k - 1 - i] = t; }
            }
            l.s = new double[k]; for (int i = 1; i < k; i++) l.s[i] = l.s[i - 1] + Math.hypot(l.e[i] - l.e[i - 1], l.n[i] - l.n[i - 1]);
            l.z = uniformProfile(l.s, raw, l.kind == 20 ? 0.25 : l.kind == 21 ? 0.3 : l.kind == 22 ? 0.45 : 0.35);
            int li = wl.size(); wl.add(l);
            for (int c = 0; c * 8 < k - 1; c++) {
                int a = c * 8, b = Math.min(k - 1, a + 8); double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
                for (int i = a; i <= b; i++) { x0 = Math.min(x0, l.e[i]); y0 = Math.min(y0, l.n[i]); x1 = Math.max(x1, l.e[i]); y1 = Math.max(y1, l.n[i]); }
                double m = l.hw + SHORE + 1; addBox(wlGrid, x0 - m, y0 - m, x1 + m, y1 + m, li * 4096 + c);
            }
        }
        java.util.HashSet<Long> pk = new java.util.HashSet<Long>();
        List<Double> lev = new ArrayList<Double>(); List<int[]> lin = new ArrayList<int[]>();
        for (Poly p : polys) {
            if (p.key != 0 && !pk.add(p.key)) continue;
            if (!finite(p.e, p.n)) { bad("vodní plocha (neplatné souřadnice)", p.key, null); continue; }
            if ((p.x1 - p.x0) * (p.y1 - p.y0) > 64e6) continue;                  // nad 8 × 8 km (moře) ne
            List<Double> hs = new ArrayList<Double>();
            for (int r = 0; r < p.rings(); r++) {
                int a = p.ringStart(r), b = p.ringEnd(r);
                for (int i = a; i < b; i++) {
                    int j = i + 1 < b ? i + 1 : a; double L = Math.hypot(p.e[j] - p.e[i], p.n[j] - p.n[i]); int st = Math.max(1, (int) (L / 4));
                    for (int q = 0; q < st; q++) { double h = dem.h(p.e[i] + (p.e[j] - p.e[i]) * q / st, p.n[i] + (p.n[j] - p.n[i]) * q / st); if (!Double.isNaN(h)) hs.add(h); }
                }
            }
            if (hs.isEmpty()) continue;
            java.util.Collections.sort(hs);
            int pi = wp.size(); wp.add(p); lev.add(hs.get(hs.size() / 5) - 0.1);
            if ((p.x1 - p.x0) * (p.y1 - p.y0) > 4000) p.raster();
            List<Integer> mine = new ArrayList<Integer>();                      // toky v ploše (řeka s břehy): hladina podle toku
            for (int li = 0; li < wl.size(); li++) { WL l = wl.get(li); for (int i = 0; i < l.k; i += 3) if (p.inside(l.e[i], l.n[i])) { mine.add(li); break; } }
            int[] mi = new int[mine.size()]; for (int i = 0; i < mi.length; i++) mi[i] = mine.get(i); lin.add(mi);
            addBox(wpGrid, p.x0 - SHORE - 1, p.y0 - SHORE - 1, p.x1 + SHORE + 1, p.y1 + SHORE + 1, pi);
            for (int r = 0; r < p.rings(); r++) {
                int a = p.ringStart(r), b = p.ringEnd(r);
                for (int i = a; i < b; i++) {
                    int j = i + 1 < b ? i + 1 : a;
                    if (we.length < (nwe + 1) * 5) we = Arrays.copyOf(we, Math.max(80, we.length * 2));
                    int o = nwe * 5; we[o] = p.e[i]; we[o + 1] = p.n[i]; we[o + 2] = p.e[j]; we[o + 3] = p.n[j]; we[o + 4] = pi;
                    addBox(weGrid, Math.min(p.e[i], p.e[j]) - SHORE - 1, Math.min(p.n[i], p.n[j]) - SHORE - 1, Math.max(p.e[i], p.e[j]) + SHORE + 1, Math.max(p.n[i], p.n[j]) + SHORE + 1, nwe);
                    nwe++;
                }
            }
        }
        wpLevel = new double[lev.size()]; for (int i = 0; i < wpLevel.length; i++) wpLevel[i] = lev.get(i);
        for (WL l : wl) {                                                     // tok uvnitř rybníka / nádrže: jen rovná hladina plochy
            l.lake = new boolean[l.k];
            for (int pi = 0; pi < wp.size(); pi++) { Poly p = wp.get(pi); if (p.sub == 1) continue; for (int i = 0; i < l.k; i++) if (!l.lake[i] && l.e[i] >= p.x0 && l.e[i] <= p.x1 && l.n[i] >= p.y0 && l.n[i] <= p.y1 && p.inside(l.e[i], l.n[i])) l.lake[i] = true; }
        }
        wpLines = lin.toArray(new int[0][]);
        version++;
    }
    public int waterCount() { return wl.size() + wp.size(); }

    /**
     * Rovnoměrně klesající hladina: terén pod tokem se proloží nerostoucí funkcí (izotonická regrese), mezi středy
     * úseků lineárně (plynulý spád místo schodů), a hladina zůstane o „below“ pod terénem (koryto pod okolím).
     */
    static double[] uniformProfile(double[] s, double[] raw, double below) {
        int k = s.length; double[] v = new double[k], w = new double[k]; int[] st = new int[k], en = new int[k]; int nb = 0;
        for (int i = 0; i < k; i++) {                                          // PAVA pro nerostoucí posloupnost
            v[nb] = raw[i]; w[nb] = 1; st[nb] = i; en[nb] = i; nb++;
            while (nb > 1 && v[nb - 2] < v[nb - 1]) { double ww = w[nb - 2] + w[nb - 1]; v[nb - 2] = (v[nb - 2] * w[nb - 2] + v[nb - 1] * w[nb - 1]) / ww; w[nb - 2] = ww; en[nb - 2] = en[nb - 1]; nb--; }
        }
        double[] z = new double[k];
        double[] cs = new double[nb], cv = new double[nb];
        for (int b = 0; b < nb; b++) { cs[b] = (s[st[b]] + s[en[b]]) / 2; cv[b] = v[b]; }
        int b = 0;
        for (int i = 0; i < k; i++) {
            while (b + 1 < nb && cs[b + 1] < s[i]) b++;
            double zi;
            if (nb == 1 || s[i] <= cs[0]) zi = cv[0];
            else if (b + 1 >= nb) zi = cv[nb - 1];
            else { double t = (s[i] - cs[b]) / Math.max(1e-9, cs[b + 1] - cs[b]); zi = cv[b] + (cv[b + 1] - cv[b]) * t; }
            z[i] = zi - below;
        }
        for (int i = 0; i < k; i++) z[i] = Math.min(z[i], raw[i] - below * 0.6);          // nikde nad terénem
        for (int i = 1; i < k; i++) z[i] = Math.min(z[i], z[i - 1]);                  // a pořád dolů
        return z;
    }

    /** Voda v bodě: hladina (NaN = žádná), vzdálenost od kraje dovnitř (in) nebo ven (out), hloubka koryta. */
    public static final class WQ { public double surf = Double.NaN, in, out = 1e9, maxD; public boolean inside; }
    double lineZ(int li, double e, double n, double[] dOut) {
        WL l = wl.get(li); double bd = 1e18, bz = Double.NaN;
        for (int i = 0; i + 1 < l.k; i++) {
            double ax = l.e[i], ay = l.n[i], dx = l.e[i + 1] - ax, dy = l.n[i + 1] - ay, l2 = dx * dx + dy * dy; if (l2 < 1e-12) continue;
            double t = Math.max(0, Math.min(1, ((e - ax) * dx + (n - ay) * dy) / l2)), d = (e - ax - dx * t) * (e - ax - dx * t) + (n - ay - dy * t) * (n - ay - dy * t);
            if (d < bd) { bd = d; bz = l.z[i] + (l.z[i + 1] - l.z[i]) * t; }
        }
        if (dOut != null) dOut[0] = Math.sqrt(bd);
        return bz;
    }
    public WQ water(double e, double n, WQ q) {
        q.surf = Double.NaN; q.in = 0; q.out = 1e9; q.inside = false; q.maxD = 0;
        long ck = ckey(ci(e), ci(n));
        int[] ents = wlGrid.get(ck);
        if (ents != null) for (int k = 1; k <= ents[0]; k++) {
            WL l = wl.get(ents[k] >> 12); if (l.hid) continue; int c = ents[k] & 4095, a = c * 8, b = Math.min(l.k - 1, a + 8);
            for (int i = a; i < b; i++) {
                if (l.lake != null && l.lake[i] && l.lake[i + 1]) continue;
                double ax = l.e[i], ay = l.n[i], dx = l.e[i + 1] - ax, dy = l.n[i + 1] - ay, l2 = dx * dx + dy * dy; if (l2 < 1e-12) continue;
                double t = Math.max(0, Math.min(1, ((e - ax) * dx + (n - ay) * dy) / l2)), d = Math.hypot(e - ax - dx * t, n - ay - dy * t);
                double z = l.z[i] + (l.z[i + 1] - l.z[i]) * t, md = l.kind == 20 ? 2.2 : l.kind == 21 ? 1.8 : l.kind == 22 ? 0.6 : 0.35;
                if (d <= l.hw) { if (!q.inside || l.hw - d > q.in) { q.inside = true; q.in = l.hw - d; q.surf = z; q.maxD = md; } }
                else if (!q.inside && d - l.hw < q.out) { q.out = d - l.hw; q.surf = z; q.maxD = md; }
            }
        }
        int[] pe = wpGrid.get(ck);
        if (pe != null) for (int k = 1; k <= pe[0]; k++) {
            int pi = pe[k]; Poly p = wp.get(pi);
            int qk = p.quick(e, n);
            if (qk < 0) continue;                                              // daleko od vody (rastr)
            boolean in = qk > 0 || p.inside(e, n);
            double ed = qk > 0 ? SHORE + 1 : edgeDist(pi, e, n);
            double z = wpLevel[pi];
            if (p.sub == 1 && wpLines[pi].length > 0) { double bz = Double.NaN, bd = 1e18; double[] dd = new double[1]; for (int li : wpLines[pi]) { double zz = lineZ(li, e, n, dd); if (dd[0] < bd) { bd = dd[0]; bz = zz; } } if (!Double.isNaN(bz)) z = bz; }
            double md = p.sub == 1 ? 2.2 : 2.8;
            if (in) { if (!q.inside || ed > q.in) { q.inside = true; q.in = ed; q.surf = z; q.maxD = md; } }
            else if (!q.inside && ed < q.out) { q.out = ed; q.surf = z; q.maxD = md; }
        }
        if (!q.inside && q.out > SHORE) q.surf = Double.NaN;
        return q;
    }
    double edgeDist(int pi, double e, double n) {
        int[] a = weGrid.get(ckey(ci(e), ci(n))); double best = SHORE + 1;
        if (a != null) for (int k = 1; k <= a[0]; k++) {
            int o = a[k] * 5; if ((int) we[o + 4] != pi) continue;
            double ax = we[o], ay = we[o + 1], dx = we[o + 2] - ax, dy = we[o + 3] - ay, l2 = dx * dx + dy * dy; if (l2 < 1e-12) continue;
            double t = Math.max(0, Math.min(1, ((e - ax) * dx + (n - ay) * dy) / l2));
            best = Math.min(best, Math.hypot(e - ax - dx * t, n - ay - dy * t));
        }
        return best;
    }
    /** Koryto a břeh: ve vodě dno pod hladinou (u kraje mělce), na břehu terén nejvýš kousek nad hladinou – jen snižuje. */
    double carve(double t, WQ w) {
        if (Double.isNaN(w.surf)) return t;
        if (w.inside) return Math.min(t, w.surf - Math.min(w.maxD, 0.25 + w.in * 0.35));
        return Math.min(t, w.surf + (w.maxD < 1 ? 0.4 : 0.2) + w.out * 0.45);           // potok zapuštěný, řeka s nízkým břehem
    }

    /** Síť hladin: toky jako pás, plochy po čtvercích (u břehu jemně) – barva s příznakem vody pro grafiku (vlnky, odlesk). */
    void waterMesh() {
        for (WL l : wl) {
            if (l.hid) continue;
            int col = l.kind == 20 || l.kind == 21 ? 0xFD3F7590 : 0xFD4A7C8C;
            double[] nv = new double[2]; double h = l.hw + 0.8;
            double pe = 0, pn = 0, qe = 0, qn = 0, pz = 0;
            for (int i = 0; i < l.k; i++) {
                double dx = 0, dy = 0;
                if (i > 0) { dx += l.e[i] - l.e[i - 1]; dy += l.n[i] - l.n[i - 1]; }
                if (i + 1 < l.k) { dx += l.e[i + 1] - l.e[i]; dy += l.n[i + 1] - l.n[i]; }
                double ll = Math.max(1e-9, Math.hypot(dx, dy)); nv[0] = -dy / ll; nv[1] = dx / ll;
                double ae = l.e[i] + nv[0] * h, an = l.n[i] + nv[1] * h, be2 = l.e[i] - nv[0] * h, bn = l.n[i] - nv[1] * h, z = l.z[i] + 0.02;
                if (i > 0 && !(l.lake[i] && l.lake[i - 1])) quad(0, pe, pn, pz, ae, an, z, be2, bn, z, qe, qn, pz, col);
                pe = ae; pn = an; qe = be2; qn = bn; pz = z;
            }
        }
        WQ q = new WQ();
        for (int pi = 0; pi < wp.size(); pi++) {
            Poly p = wp.get(pi); int col = p.sub == 1 ? 0xFD3F7590 : 0xFD3A6E86;
            double size = 64; while (size < Math.max(p.x1 - p.x0, p.y1 - p.y0)) size *= 2;
            try { fill(pi, p, p.x0, p.y0, size, col, q); } catch (Throwable t) { bad("voda", p.key, t); }
        }
    }
    void fill(int pi, Poly p, double x, double y, double size, int col, WQ q) {
        if (x > p.x1 || y > p.y1 || tris >= budget) return;
        if (size <= Poly.RC && p.rs != null) { int k = p.quick(x + size / 2, y + size / 2); if (k < 0) return; if (k > 0 && p.quick(x, y) > 0 && p.quick(x + size, y + size) > 0 && p.quick(x + size, y) > 0 && p.quick(x, y + size) > 0) { quadW(pi, p, x, y, size, col, q); return; } }
        boolean edge = cellEdge(pi, x, y, size), c = p.inside(x + size / 2, y + size / 2);
        if (!edge && size <= 128) {
            if (!c) return;
            quadW(pi, p, x, y, size, col, q); return;
        }
        if (size <= 2.0) { if (c || p.inside(x, y) || p.inside(x + size, y + size)) quadW(pi, p, x - 0.4, y - 0.4, size + 0.8, col, q); return; }
        double h = size / 2;
        fill(pi, p, x, y, h, col, q); fill(pi, p, x + h, y, h, col, q); fill(pi, p, x, y + h, h, col, q); fill(pi, p, x + h, y + h, h, col, q);
    }
    boolean cellEdge(int pi, double x, double y, double size) {
        Poly p = wp.get(pi);
        if (size <= 64) {                                                      // malé buňky: hrany z mřížky
            for (int i = ci(x); i <= ci(x + size); i++) for (int j = ci(y); j <= ci(y + size); j++) {
                int[] a = weGrid.get(ckey(i, j)); if (a == null) continue;
                for (int k = 1; k <= a[0]; k++) { int o = a[k] * 5; if ((int) we[o + 4] != pi) continue;
                    if (Math.max(we[o], we[o + 2]) >= x && Math.min(we[o], we[o + 2]) <= x + size && Math.max(we[o + 1], we[o + 3]) >= y && Math.min(we[o + 1], we[o + 3]) <= y + size) return true; }
            }
            return false;
        }
        for (int r = 0; r < p.rings(); r++) {
            int a = p.ringStart(r), b = p.ringEnd(r);
            for (int i = a; i < b; i++) {
                int j = i + 1 < b ? i + 1 : a;
                double ex0 = Math.min(p.e[i], p.e[j]), ex1 = Math.max(p.e[i], p.e[j]), ey0 = Math.min(p.n[i], p.n[j]), ey1 = Math.max(p.n[i], p.n[j]);
                if (ex1 >= x && ex0 <= x + size && ey1 >= y && ey0 <= y + size) return true;
            }
        }
        return false;
    }
    void quadW(int pi, Poly p, double x, double y, double s2, int col, WQ q) {
        double z0 = wz(pi, x, y), z1 = wz(pi, x + s2, y), z2 = wz(pi, x + s2, y + s2), z3 = wz(pi, x, y + s2);
        quad(0, x, y, z0, x + s2, y, z1, x + s2, y + s2, z2, x, y + s2, z3, col);
    }
    double wz(int pi, double e, double n) {
        if (wp.get(pi).sub != 1 || wpLines[pi].length == 0) return wpLevel[pi] + 0.02;     // rybník, nádrž: úplně rovně
        double bz = Double.NaN, bd = 1e18; double[] dd = new double[1];
        for (int li : wpLines[pi]) { double zz = lineZ(li, e, n, dd); if (dd[0] < bd) { bd = dd[0]; bz = zz; } }
        return (Double.isNaN(bz) ? wpLevel[pi] : bz) + 0.02;
    }

    // ------------------------------------------------------------------------------------------------ parkující auta

    /** Místa, kde může stát auto: stání u uliček parkovišť, plochy parkovišť (řady), kraj obytných ulic.
     *  {e, n, kurz [rad, směr přídě], délka, šířka, referenční asfalt e, n}. */
    public List<double[]> parkSlots(double maxDist) {
        List<double[]> out = new ArrayList<double[]>(); double[] nv = new double[5];
        Q q = new Q();
        for (int ri = 0; ri < roads.size(); ri++) {
            R r = roads.get(ri);
            if (!r.flat || Double.isNaN(r.z[0])) continue;
            boolean aisle = r.service == 1, street = r.kind >= 3 && r.kind <= 5 && r.service != 1;   // silnice II. třídy a vyšší: krajnice ne; III. třída a ulice jen v zástavbě
            if (!aisle && !street) continue;
            double step = aisle ? 2.5 : 3.0;
            for (double st = step / 2; st < r.s[r.k - 1]; st += step) {
                int j = 0; while (j + 1 < r.k - 1 && r.s[j + 1] < st) j++;
                double L = Math.max(1e-6, r.s[j + 1] - r.s[j]), t = (st - r.s[j]) / L;
                double e = r.e[j] + (r.e[j + 1] - r.e[j]) * t, n = r.n[j] + (r.n[j + 1] - r.n[j]) * t;
                if (Math.hypot(e - cx, n - cy) > maxDist || r.nearJ[j]) continue;
                nrm(r, j, nv); double hd = Math.atan2(nv[3], nv[4]);           // kurz podél silnice (od severu)
                for (int sd = -1; sd <= 1; sd += 2) {
                    if (aisle) {
                        double pk = sd > 0 ? r.pl[j] : r.pr[j]; if (pk < 4.2) continue;
                        double off = r.hw[j] + 2.4, pe = e + sd * nv[0] * off, pn = n + sd * nv[1] * off;
                        if (probe(pe, pn, Double.NaN, q).type != PARK) continue;
                        out.add(new double[] { pe, pn, hd + sd * Math.PI / 2, 4.4, 1.85, e, n });
                    } else {                                                      // mimo vozovku: krajnice (podél) a předzahrádka (kolmo k ulici)
                        double sw = sd > 0 ? r.sl[j] : r.sr[j], outer = r.hw[j] + sw;
                        if (!nearHouse(e + sd * nv[0] * (outer + 4), n + sd * nv[1] * (outer + 4), 30)) continue;   // jen v zástavbě (mimo obec štěrková krajnice, ne parkování)
                        for (int kind2 = 0; kind2 < 2; kind2++) {
                            boolean par = kind2 == 0;
                            if (par && sw > 0.8) continue;                              // za chodníkem podél ulice nikdo nestojí, jen kolmo v předzahrádce / vjezdu
                            double off = outer + (par ? 1.2 : 2.7), pe = e + sd * nv[0] * off, pn = n + sd * nv[1] * off;
                            double h2 = par ? hd + (sd > 0 ? Math.PI : 0) : hd + sd * Math.PI / 2, fx = Math.sin(h2), fy = Math.cos(h2);
                            boolean ok = true;
                            for (int c = -1; c <= 1 && ok; c++) {
                                double xe = pe + fx * 2.1 * c, xn = pn + fy * 2.1 * c;
                                if (inBuilding(xe, xn) || probe(xe, xn, Double.NaN, q).type != OUT || onPath(xe, xn)) ok = false;
                            }
                            if (!ok) continue;
                            double ax = Math.cos(h2), ay = -Math.sin(h2);                // napříč autem
                            out.add(new double[] { pe, pn, h2, 4.4, 1.85, pe - ax * 1.9, pn - ay * 1.9, pe + ax * 1.9, pn + ay * 1.9 });
                        }
                    }
                }
            }
        }
        for (Poly a : areas) {                                                // plocha parkoviště: řady stání podél nejdelší hrany
            if (a.type != 1 || Math.hypot((a.x0 + a.x1) / 2 - cx, (a.y0 + a.y1) / 2 - cy) > maxDist) continue;
            int m = a.e.length, bi = 0; double bl = 0;
            for (int i = 0; i < m; i++) { int j = (i + 1) % m; double l = Math.hypot(a.e[j] - a.e[i], a.n[j] - a.n[i]); if (l > bl) { bl = l; bi = i; } }
            double ux = (a.e[(bi + 1) % m] - a.e[bi]) / bl, uy = (a.n[(bi + 1) % m] - a.n[bi]) / bl, vx = -uy, vy = ux;
            double lo = 1e9, hi = -1e9, lo2 = 1e9, hi2 = -1e9;
            for (int i = 0; i < m; i++) { double pu = a.e[i] * ux + a.n[i] * uy, pv = a.e[i] * vx + a.n[i] * vy; lo = Math.min(lo, pu); hi = Math.max(hi, pu); lo2 = Math.min(lo2, pv); hi2 = Math.max(hi2, pv); }
            if ((hi - lo) * (hi2 - lo2) > 40000) continue;
            for (double pv = lo2 + 3.2; pv < hi2 - 2; pv += 5.6) for (double pu = lo + 1.5; pu < hi - 1.2; pu += 2.6) {
                double pe = pu * ux + pv * vx, pn = pu * uy + pv * vy;
                if (!a.inside(pe, pn) || inBuilding(pe, pn)) continue;
                if (probe(pe, pn, Double.NaN, q).type == ROAD) continue;
                out.add(new double[] { pe, pn, Math.atan2(vx, vy), 4.4, 1.85, pe + vx * 4, pn + vy * 4 });
            }
        }
        return out;
    }

    /** Auta, která jsou vidět na ortofotu: v místě stání se barva liší od asfaltu (a není zelená) → auto té barvy.
     *  {e, n, kurz, barva}. Bez ortofota nic. */
    public List<double[]> parkedCars(Ortho o, double maxDist, int max) {
        List<double[]> out = new ArrayList<double[]>();
        for (double[] sl : parkSlots(maxDist)) {
            if (out.size() >= max) break;
            boolean dup = false;
            for (double[] c : out) if (Math.hypot(c[0] - sl[0], c[1] - sl[1]) < 3.4) { dup = true; break; }
            if (dup) continue;
            int ref = o.rgb(sl[5], sl[6]); if (ref == 0) continue;
            int ref2 = sl.length > 8 ? o.rgb(sl[7], sl[8]) : 0;
            double se = Math.sin(sl[2]), ce = Math.cos(sl[2]);
            int diff = 0, tot = 0, green = 0; int[] cs = new int[15];
            for (int a = -2; a <= 2; a++) for (int b = -1; b <= 1; b++) {
                double along = a * sl[3] * 0.18, across = b * sl[4] * 0.3;
                int c = o.rgb(sl[0] + se * along + ce * across, sl[1] + ce * along - se * across); if (c == 0) continue;
                tot++;
                int r = (c >> 16) & 255, g = (c >> 8) & 255, bb = c & 255;
                if (g > r + 18 && g > bb + 12) { green++; continue; }
                int d = Math.abs(r - ((ref >> 16) & 255)) + Math.abs(g - ((ref >> 8) & 255)) + Math.abs(bb - (ref & 255));
                int d2 = ref2 == 0 ? 999 : Math.abs(r - ((ref2 >> 16) & 255)) + Math.abs(g - ((ref2 >> 8) & 255)) + Math.abs(bb - (ref2 & 255));
                if (d > 55 && d2 > 55) cs[diff++] = c;
            }
            if (tot < 10 || green * 5 > tot || diff * 5 < tot * (ref2 != 0 ? 3 : 2)) continue;
            double ml = 0, ml2 = 0; for (int i = 0; i < diff; i++) { double l = lumi(cs[i]) / 10.0; ml += l; ml2 += l * l; }
            ml /= diff; double sd2 = Math.sqrt(Math.max(0, ml2 / diff - ml * ml));
            long ar = 0, ag = 0, ab = 0; int dark = 0;
            for (int i = 0; i < diff; i++) { ar += (cs[i] >> 16) & 255; ag += (cs[i] >> 8) & 255; ab += cs[i] & 255; if (lumi(cs[i]) / 10.0 < ml * 0.62) dark++; }
            ar /= diff; ag /= diff; ab /= diff;
            long sat = Math.max(ar, Math.max(ag, ab)) - Math.min(ar, Math.min(ag, ab));
            if (ml < 32 || sd2 > (sat < 28 ? 95 : ref2 != 0 ? 38 : 50)) continue;   // stín stromu / domu, pestrá zahrada: ne auto (šedé auto má tmavá skla)
            if (ag > ar + 6 && ag >= ab + 2) continue;                          // zelenavé = keř / tráva, ne auto
            if (sat < 28) {                                                     // šedé / stříbrné: jako štěrk a asfalt – chce okna (tmavé pixely) a silný kontrast
                int strong = 0;
                for (int i = 0; i < diff; i++) { int cc = cs[i]; int d = Math.abs(((cc >> 16) & 255) - ((ref >> 16) & 255)) + Math.abs(((cc >> 8) & 255) - ((ref >> 8) & 255)) + Math.abs((cc & 255) - (ref & 255)); if (d > 90) strong++; }
                if (dark < 2 || strong * 3 < diff * 2 || ar > ab + 14 && ag > ab + 8 && sat > 14) continue;   // béžový štěrk / písek ne
            }
            int[] ls = Arrays.copyOf(cs, diff); Integer[] ix = new Integer[diff]; for (int i = 0; i < diff; i++) ix[i] = ls[i];
            Arrays.sort(ix, new java.util.Comparator<Integer>() { public int compare(Integer p, Integer q) { return lumi(p) - lumi(q); } });
            long sr = 0, sg = 0, sb = 0; int m = 0;                           // barva karoserie: střední jasy (bez skel a odlesků)
            for (int k = (int) (diff * 0.35); k < Math.max((int) (diff * 0.35) + 1, (int) (diff * 0.85)); k++) { int v = ix[k]; sr += (v >> 16) & 255; sg += (v >> 8) & 255; sb += v & 255; m++; }
            int c = 0xFF000000 | (int) (sr / m) << 16 | (int) (sg / m) << 8 | (int) (sb / m);
            out.add(new double[] { sl[0], sl[1], sl[2], c, sl[3], sl[4] });
        }
        return out;
    }
    /** Dvorky za domy (na straně od silnice): kulaté bazény (modrá / tyrkysová) a trampolíny (tmavý kruh 2,6–4,8 m se světlým okolím).
     *  {e, n, druh 0 bazén / 1 trampolína, průměr, barva}. */
    public List<double[]> yardItems(Ortho o, double maxDist, int max) {
        List<double[]> out = new ArrayList<double[]>(); final double c = 0.5; Q q = new Q();
        java.util.HashSet<Long> done = new java.util.HashSet<Long>();
        for (Poly b : blds) {
            if (out.size() >= max) break;
            double bx = (b.x0 + b.x1) / 2, by = (b.y0 + b.y1) / 2, area = (b.x1 - b.x0) * (b.y1 - b.y0);
            if (Math.hypot(bx - cx, by - cy) > maxDist || area < 40 || area > 500) continue;
            // směr k nejbližší silnici
            double best = 1e9, rx = 0, ry = 0;
            for (R r : roads) { if (r.rail || r.path) continue; for (int i = 0; i < r.k; i += 2) { double d = Math.hypot(r.e[i] - bx, r.n[i] - by); if (d < best) { best = d; rx = r.e[i] - bx; ry = r.n[i] - by; } } }
            if (best > 80) continue;
            double rl = Math.max(1e-6, Math.hypot(rx, ry)); rx /= rl; ry /= rl;
            double R0 = 26; int N = (int) (2 * R0 / c);
            byte[] cls = new byte[N * N]; int[] col = new int[N * N];
            for (int j = 0; j < N; j++) for (int i = 0; i < N; i++) {
                double e = bx - R0 + (i + 0.5) * c, n = by - R0 + (j + 0.5) * c;
                if ((e - bx) * rx + (n - by) * ry > 2) continue;                 // jen za domem / po stranách, ne před ním k silnici
                if (inBuilding(e, n) || probe(e, n, Double.NaN, q).type != OUT || !Double.isNaN(q.waterZ)) continue;
                int v = o.rgb(e, n); if (v == 0) continue;
                int rr = (v >> 16) & 255, gg = (v >> 8) & 255, bb = v & 255, l = (rr * 3 + gg * 6 + bb) / 10, sat = Math.max(rr, Math.max(gg, bb)) - Math.min(rr, Math.min(gg, bb));
                col[j * N + i] = v;
                if (bb > rr + 35 && gg > rr + 8 && bb >= gg - 25 && l > 70) cls[j * N + i] = 1;            // bazén
                else if (l < 52 && sat < 32) cls[j * N + i] = 2;                                          // tmavá plachta trampolíny / stín
                else cls[j * N + i] = 3;                                                                  // ostatní (tráva, dlažba)
            }
            int[] stack = new int[N * N], mem = new int[N * N]; boolean[] seen = new boolean[N * N];
            for (int st = 0; st < N * N; st++) {
                if (seen[st] || cls[st] != 1 && cls[st] != 2) continue;
                byte k = cls[st]; int sp = 0, cnt = 0; double se = 0, sn = 0; stack[sp++] = st; seen[st] = true; long sr = 0, sg = 0, sb = 0; boolean edge = false;
                int mm = 0;
                while (sp > 0) {
                    int p = stack[--sp]; int i = p % N, j = p / N; cnt++; se += i; sn += j; mem[mm++] = p;
                    sr += (col[p] >> 16) & 255; sg += (col[p] >> 8) & 255; sb += col[p] & 255;
                    if (i == 0 || j == 0 || i == N - 1 || j == N - 1) edge = true;
                    for (int d = 0; d < 4; d++) { int ii = i + (d == 0 ? 1 : d == 1 ? -1 : 0), jj = j + (d == 2 ? 1 : d == 3 ? -1 : 0); if (ii < 0 || jj < 0 || ii >= N || jj >= N) continue; int pp = jj * N + ii; if (!seen[pp] && cls[pp] == k) { seen[pp] = true; stack[sp++] = pp; } }
                }
                if (edge || cnt < 12) continue;
                double mi = se / cnt, mj = sn / cnt, rmax = 0;
                for (int t = 0; t < mm; t++) { int p = mem[t]; rmax = Math.max(rmax, Math.hypot(p % N - mi, p / N - mj)); }
                double A = cnt * c * c, D = 2 * Math.sqrt(A / Math.PI), round = A / (Math.PI * Math.pow((rmax + 0.5) * c, 2));
                if (round < 0.62) continue;                                          // kulatý tvar
                if (k == 1 ? D < 2.3 || D > 7.5 : D < 2.6 || D > 4.9) continue;
                boolean padRing = false;
                if (k == 2) {                                                        // trampolína: černá plachta v modrém prstenci (nebo aspoň ve světlém okolí – ne stín stromu / domu)
                    int ring = 0, blue = 0, ring2 = 0, light = 0;
                    for (double dr : new double[] { 0.4, 0.8 }) {
                        double R1 = D / 2 / c + dr;
                        for (int a2 = 0; a2 < 24; a2++) { double an = a2 * Math.PI / 12; int ii = (int) Math.round(mi + Math.sin(an) * R1), jj = (int) Math.round(mj + Math.cos(an) * R1); if (ii < 0 || jj < 0 || ii >= N || jj >= N) continue; ring++; if (cls[jj * N + ii] == 1) blue++; }
                    }
                    double R2 = D / 2 / c + 2.6;
                    for (int a2 = 0; a2 < 24; a2++) { double an = a2 * Math.PI / 12; int ii = (int) Math.round(mi + Math.sin(an) * R2), jj = (int) Math.round(mj + Math.cos(an) * R2); if (ii < 0 || jj < 0 || ii >= N || jj >= N) continue; ring2++; if (cls[jj * N + ii] != 2) light++; }
                    padRing = ring >= 36 && blue * 10 >= ring * 6;
                    if (!padRing) {
                        int lt = 0; double R1 = D / 2 / c + 1.2; int rg = 0;
                        for (int a2 = 0; a2 < 24; a2++) { double an = a2 * Math.PI / 12; int ii = (int) Math.round(mi + Math.sin(an) * R1), jj = (int) Math.round(mj + Math.cos(an) * R1); if (ii < 0 || jj < 0 || ii >= N || jj >= N) continue; rg++; if (cls[jj * N + ii] == 3) lt++; }
                        if (rg < 18 || lt * 10 < rg * 8) continue;
                    } else if (ring2 < 18 || light * 10 < ring2 * 8) continue;
                    if (padRing) D += 0.8;                                           // průměr i s modrým lemem
                } else {                                                             // bazén: modrý kruh bez černého středu (to je trampolína)
                    int in = 0, dk = 0; double R1 = D / 2 / c * 0.45;
                    for (int a2 = 0; a2 < 12; a2++) for (double f : new double[] { 0, 0.5, 1 }) { double an = a2 * Math.PI / 6; int ii = (int) Math.round(mi + Math.sin(an) * R1 * f), jj = (int) Math.round(mj + Math.cos(an) * R1 * f); if (ii < 0 || jj < 0 || ii >= N || jj >= N) continue; in++; if (cls[jj * N + ii] == 2) dk++; }
                    if (dk * 4 > in) continue;
                }
                double e = bx - R0 + (mi + 0.5) * c, n = by - R0 + (mj + 0.5) * c;
                long key = ((long) Math.floor(e / 3) << 32) ^ ((long) Math.floor(n / 3) & 0xFFFFFFFFL); if (!done.add(key)) continue;
                out.add(new double[] { e, n, k == 1 ? 0 : 1, D, 0xFF000000 | (int) (sr / cnt) << 16 | (int) (sg / cnt) << 8 | (int) (sb / cnt) });
                if (out.size() >= max) break;
            }
        }
        return out;
    }
    boolean nearHouse(double e, double n, double rad) {
        for (int k = 0; k < 12; k++) { double a = k * Math.PI / 6, rr = k % 2 == 0 ? rad : rad * 0.55; if (inBuilding(e + rr * Math.sin(a), n + rr * Math.cos(a))) return true; }
        return inBuilding(e, n);
    }
    static int lumi(int c) { return ((c >> 16) & 255) * 3 + ((c >> 8) & 255) * 6 + (c & 255); }

    /** Bod na ose chodníku: silnice, staničení, strana → {e, n, kurz}; null = tam chodník není. */
    public double[] walkPoint(int ri, double st, int side) {
        if (ri < 0 || ri >= roads.size()) return null;
        R r = roads.get(ri); if (!r.flat || st < 0 || st > r.s[r.k - 1]) return null;
        int j = 0; while (j + 1 < r.k - 1 && r.s[j + 1] < st) j++;
        double sw = side > 0 ? r.sl[j] : r.sr[j]; if (sw < 0.8) return null;
        double[] nv = new double[5]; nrm(r, j, nv);
        double L = Math.max(1e-6, r.s[j + 1] - r.s[j]), t = (st - r.s[j]) / L, off = r.hw[j] + sw * 0.55;
        double e = r.e[j] + (r.e[j + 1] - r.e[j]) * t + side * nv[0] * off, n = r.n[j] + (r.n[j + 1] - r.n[j]) * t + side * nv[1] * off;
        Q q = new Q(); if (probe(e, n, Double.NaN, q).type != WALK) return null;
        return new double[] { e, n, Math.atan2(nv[3], nv[4]), r.s[r.k - 1] };
    }
    /** Silnice s chodníkem poblíž (index, staničení, strana) – pro chodce; null = žádná. */
    public double[] walkStart(double e, double n, double rad, java.util.Random rnd) {
        for (int tries = 0; tries < 40; tries++) {
            int ri = rnd.nextInt(Math.max(1, roads.size())); if (ri >= roads.size()) return null;
            R r = roads.get(ri); if (!r.flat) continue;
            int j = rnd.nextInt(r.k); if (Math.hypot(r.e[j] - e, r.n[j] - n) > rad) continue;
            int side = rnd.nextBoolean() ? 1 : -1;
            if ((side > 0 ? r.sl[j] : r.sr[j]) < 0.8) side = -side;
            if (walkPoint(ri, r.s[j], side) != null) return new double[] { ri, r.s[j], side };
        }
        return null;
    }

    public int roadCount() { return roads.size(); }
    public int triangles() { return tris; }
}
