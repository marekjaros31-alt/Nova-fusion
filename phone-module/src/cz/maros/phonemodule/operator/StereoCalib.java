package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Kalibrace stereo dvojice šachovnicí 9 × 6 vnitřních rohů (soubor kalibracni-sachovnice-A4.pdf). Čistá Java bez Androidu (test StereoCalibTest).
 *  1. {@link #find}: rohy šachovnice s přesností pod pixel, vždy ve stejném pořadí (šachovnice 10 × 7 polí má jednoznačnou orientaci),
 *  2. {@link #solve}: ohniska, středy, zkreslení obou objektivů a vzájemná poloha kamer (společná nelineární optimalizace),
 *  3. {@link Result#maps}: srovnání obrazů, aby si řádky L a R odpovídaly (podmínka pro hloubku).
 */
public final class StereoCalib {
    private StereoCalib() { }
    public static final int NX = 9, NY = 6, N = NX * NY;

    // =================================================================== hledání šachovnice
    private static final class C { double x, y, t1, t2, b; float s; int i, j; boolean used; double ux, uy, vx, vy; }

    /** Rohy v pořadí po řádcích (x0, y0, x1, y1, ...) nebo null, když není vidět celá šachovnice. */
    public static double[] find(int[] gray, int w, int h) {
        double[] r = find(gray, w, h, 1.4, 2, 4);                                  // ostrý obraz a malá pole
        return r != null ? r : find(gray, w, h, 3.0, 4, 8);                          // rozostřený obraz nebo velká pole
    }

    private static double[] find(int[] gray, int w, int h, double sigma, int st, int ring) {
        float[] g = blur(gray, w, h, sigma); int m = Math.max(ring + 1, 2 * st);
        float[] d = new float[w * h]; float max = 0;
        for (int y = m; y < h - m; y++) for (int x = m; x < w - m; x++) {
            int o = y * w + x; float c = g[o], xx = g[o + st] - 2 * c + g[o - st], yy = g[o + st * w] - 2 * c + g[o - st * w], xy = (g[o + st * w + st] - g[o + st * w - st] - g[o - st * w + st] + g[o - st * w - st]) / 4;
            float v = xy * xy - xx * yy; d[o] = v; if (v > max) max = v;
        }
        float thr = Math.max(25f, max * 0.02f);
        List<C> cs = new ArrayList<C>();
        int nr = st + 1;
        for (int y = m; y < h - m; y++) for (int x = m; x < w - m; x++) {
            int o = y * w + x; float v = d[o]; if (v < thr) continue;
            boolean top = true;
            for (int dy = -nr; dy <= nr && top; dy++) for (int dx = -nr; dx <= nr; dx++) { int yy = y + dy, xx = x + dx; if (yy < 0 || xx < 0 || yy >= h || xx >= w) continue; float q = d[yy * w + xx]; if (q > v || q == v && (dy < 0 || dy == 0 && dx < 0)) { top = false; break; } }
            if (!top) continue;
            double sr = 0, dr = 0; double[] s = new double[16];
            for (int k = 0; k < 16; k++) s[k] = at(g, w, h, x + ring * Math.cos(k * Math.PI / 8), y + ring * Math.sin(k * Math.PI / 8));
            for (int k = 0; k < 4; k++) sr += Math.abs(s[k] + s[k + 8] - s[k + 4] - s[k + 12]);
            for (int k = 0; k < 8; k++) dr += Math.abs(s[k] - s[k + 8]);
            if (sr < 20 || sr < dr * 1.9) continue;                                 // protilehlé strany musí být stejné, sousední opačné (vnější roh šachovnice má sr = dr)
            C c = new C(); c.x = x; c.y = y; c.s = v;
            float c0 = g[o], xx = g[o + st] - 2 * c0 + g[o - st], yy = g[o + st * w] - 2 * c0 + g[o - st * w], xy = (g[o + st * w + st] - g[o + st * w - st] - g[o - st * w + st] + g[o - st * w - st]) / 4;
            double A = (xx - yy) / 2, M = (xx + yy) / 2, R = Math.sqrt(A * A + xy * xy), f = Math.atan2(xy, A), q = Math.acos(Math.max(-1, Math.min(1, -M / R)));
            c.t1 = (f + q) / 2; c.t2 = (f - q) / 2; c.b = f / 2;                    // směry obou hran a osa světlých polí
            cs.add(c);
        }
        Collections.sort(cs, new Comparator<C>() { public int compare(C a, C b) { return Float.compare(b.s, a.s); } });
        if (cs.size() > 500) cs = new ArrayList<C>(cs.subList(0, 500));
        if (cs.size() < N) return null;
        for (C seed : cs) {
            if (seed.used) continue;
            List<C> got = grow(cs, seed);
            if (got.size() < N) continue;
            C[][] q = window(got); if (q == null) continue;
            return order(q, gray, w, h, sigma > 2);
        }
        return null;
    }

    /** Od jednoho rohu po hranách k sousedům; každý dostane souřadnice (i, j) v mřížce. */
    private static List<C> grow(List<C> cs, C seed) {
        List<C> out = new ArrayList<C>(); java.util.HashMap<Integer, C> at = new java.util.HashMap<Integer, C>();
        seed.used = true; seed.i = seed.j = 0; seed.ux = Math.cos(seed.t1); seed.uy = Math.sin(seed.t1); seed.vx = Math.cos(seed.t2); seed.vy = Math.sin(seed.t2);
        out.add(seed); at.put(0, seed);
        for (int k = 0; k < out.size(); k++) {
            C c = out.get(k);
            for (int e = 0; e < 4; e++) {
                double dx = e < 2 ? c.ux : c.vx, dy = e < 2 ? c.uy : c.vy; int sg = (e & 1) == 0 ? 1 : -1; dx *= sg; dy *= sg;
                int ni = c.i + (e < 2 ? sg : 0), nj = c.j + (e < 2 ? 0 : sg), key = ni * 1000 + nj;
                if (Math.abs(ni) > 20 || Math.abs(nj) > 20 || at.containsKey(key)) continue;
                C back = at.get((c.i * 2 - ni) * 1000 + c.j * 2 - nj); double exp = back == null ? 0 : Math.hypot(c.x - back.x, c.y - back.y);
                // kde má soused ležet: pokračování předchozího kroku nebo stejný krok ve vedlejší řadě
                double ex = 0, ey = 0; int en = 0; if (back != null) { ex = 2 * c.x - back.x; ey = 2 * c.y - back.y; en = 1; }
                for (int s = -1; s <= 1; s += 2) { int oi = e < 2 ? 0 : s, oj = e < 2 ? s : 0; C a = at.get((c.i + oi) * 1000 + c.j + oj), b = at.get((ni + oi) * 1000 + nj + oj); if (a != null && b != null) { ex += c.x + b.x - a.x; ey += c.y + b.y - a.y; en++; if (exp == 0) exp = Math.hypot(b.x - a.x, b.y - a.y); } }
                if (en > 0) { ex /= en; ey /= en; }
                C best = null; double bd = 1e9;
                for (C q : cs) {
                    double x = q.x - c.x, y = q.y - c.y, l = Math.hypot(x, y), cos = 1; if (l < 3 || q.used) continue;
                    if (en > 0) { double m = Math.hypot(q.x - ex, q.y - ey); if (m > exp * 0.3 + 0.7 || m >= bd) continue; if (Math.abs(Math.cos(q.b - c.b)) < 0.8) { bd = m; best = q; } continue; }
                    if (l > bd) continue; cos = (x * dx + y * dy) / l; if (cos < 0.93) continue;
                    if (Math.abs(Math.cos(q.b - c.b)) > 0.72) continue;              // soused má světlou osu otočenou o 90°
                    double a1 = Math.abs(Math.cos(q.t1) * x + Math.sin(q.t1) * y) / l, a2 = Math.abs(Math.cos(q.t2) * x + Math.sin(q.t2) * y) / l; if (Math.max(a1, a2) < 0.9) continue;
                    double sc = l * (1 + 4 * (1 - cos)); if (sc < bd) { bd = sc; best = q; }
                }
                if (best == null) continue;
                best.used = true; best.i = ni; best.j = nj;
                double ax = Math.cos(best.t1), ay = Math.sin(best.t1), bx = Math.cos(best.t2), by = Math.sin(best.t2);
                if (Math.abs(ax * c.ux + ay * c.uy) + Math.abs(bx * c.vx + by * c.vy) < Math.abs(bx * c.ux + by * c.uy) + Math.abs(ax * c.vx + ay * c.vy)) { double t = ax; ax = bx; bx = t; t = ay; ay = by; by = t; }
                if (ax * c.ux + ay * c.uy < 0) { ax = -ax; ay = -ay; }
                if (bx * c.vx + by * c.vy < 0) { bx = -bx; by = -by; }
                best.ux = ax; best.uy = ay; best.vx = bx; best.vy = by; at.put(key, best); out.add(best);
            }
        }
        return out;
    }

    /** Plný obdélník 9 × 6 v nalezené mřížce: [dlouhá osa][krátká osa]. */
    private static C[][] window(List<C> got) {
        int i0 = 99, i1 = -99, j0 = 99, j1 = -99; C[][] m = new C[41][41];
        for (C c : got) { m[c.i + 20][c.j + 20] = c; i0 = Math.min(i0, c.i); i1 = Math.max(i1, c.i); j0 = Math.min(j0, c.j); j1 = Math.max(j1, c.j); }
        C[][] best = null; float bs = -1;                                            // víc možností (falešný roh na okraji): bere se ta s nejvýraznějším nejslabším rohem
        for (int t = 0; t < 2; t++) {
            int nx = t == 0 ? NX : NY, ny = t == 0 ? NY : NX;
            for (int i = i0; i + nx - 1 <= i1; i++) for (int j = j0; j + ny - 1 <= j1; j++) {
                C[][] q = new C[NX][NY]; boolean ok = true; float ms = 1e30f;
                for (int a = 0; a < nx && ok; a++) for (int b = 0; b < ny; b++) { C c = m[i + a + 20][j + b + 20]; if (c == null) { ok = false; break; } ms = Math.min(ms, c.s); if (t == 0) q[a][b] = c; else q[b][a] = c; }
                if (ok && ms > bs) { bs = ms; best = q; }
            }
        }
        return best;
    }

    private static double[] order(C[][] q, int[] gray, int w, int h, boolean soft) {
        double lx = q[NX - 1][0].x - q[0][0].x, ly = q[NX - 1][0].y - q[0][0].y, sx = q[0][NY - 1].x - q[0][0].x, sy = q[0][NY - 1].y - q[0][0].y;
        boolean fb = lx * sy - ly * sx < 0;                                          // krátká osa musí být vpravo od dlouhé (obraz není zrcadlený)
        C o = q[0][fb ? NY - 1 : 0], ex = q[1][fb ? NY - 1 : 0], ey = q[0][fb ? NY - 2 : 1];
        double ax = ex.x - o.x, ay = ex.y - o.y, bx = ey.x - o.x, by = ey.y - o.y, al = Math.hypot(ax, ay), bl = Math.hypot(bx, by); ax /= al; ay /= al; bx /= bl; by /= bl;
        double cb = Math.cos(o.b), sb = Math.sin(o.b); double p = Math.abs((ax + bx) * cb + (ay + by) * sb) / Math.hypot(ax + bx, ay + by), m = Math.abs((ax - bx) * cb + (ay - by) * sb) / Math.hypot(ax - bx, ay - by);
        boolean rot = p > m;                                                         // v rohu (0, 0) je vnější pole černé, jinak otočit o 180°
        double[] r = new double[2 * N]; double gap = 1e9;
        for (int b = 0; b < NY; b++) for (int a = 0; a < NX; a++) {
            int u = rot ? NX - 1 - a : a, v = rot ? NY - 1 - b : b; if (fb) v = NY - 1 - v;
            C c = q[u][v]; r[(b * NX + a) * 2] = c.x; r[(b * NX + a) * 2 + 1] = c.y;
            if (u + 1 < NX) gap = Math.min(gap, Math.hypot(q[u + 1][v].x - c.x, q[u + 1][v].y - c.y)); if (v + 1 < NY) gap = Math.min(gap, Math.hypot(q[u][v + 1].x - c.x, q[u][v + 1].y - c.y));
        }
        if (gap < 5) return null;                                                    // moc daleko, rohy by byly nepřesné
        float[] g = blur(gray, w, h, soft ? 1.2 : 0.7); int hw = (int) Math.max(2, Math.min(soft ? 9 : 6, gap * 0.38));
        for (int k = 0; k < N; k++) if (!sub(g, w, h, r, k * 2, hw)) return null;
        double[] H = homography(r, 1); if (H == null) return null;                      // všechny rohy musí ležet v jedné rovině (rezerva na zkreslení objektivu)
        for (int i = 0; i < N; i++) { double X = i % NX, Y = i / NX, z = H[6] * X + H[7] * Y + H[8]; if (Math.hypot((H[0] * X + H[1] * Y + H[2]) / z - r[i * 2], (H[3] * X + H[4] * Y + H[5]) / z - r[i * 2 + 1]) > Math.max(1.2, gap * 0.22)) return null; }
        return r;
    }

    /** Přesný střed rohu: gradienty v okolí musí být kolmé na spojnici se středem. */
    private static boolean sub(float[] g, int w, int h, double[] r, int o, int hw) {
        double x0 = r[o], y0 = r[o + 1], x = x0, y = y0;
        for (int it = 0; it < 15; it++) {
            double a = 0, b = 0, c = 0, p = 0, q = 0;
            if (x < hw + 2 || y < hw + 2 || x > w - hw - 3 || y > h - hw - 3) return false;
            for (int j = -hw; j <= hw; j++) for (int i = -hw; i <= hw; i++) {
                double px = x + i, py = y + j, gx = (at(g, w, h, px + 1, py) - at(g, w, h, px - 1, py)) / 2, gy = (at(g, w, h, px, py + 1) - at(g, w, h, px, py - 1)) / 2, e = Math.exp(-(i * i + j * j) / (0.5 * hw * hw * 2));
                double xx = gx * gx * e, xy = gx * gy * e, yy = gy * gy * e; a += xx; b += xy; c += yy; p += xx * i + xy * j; q += xy * i + yy * j;
            }
            double det = a * c - b * b; if (det < 1e-9) return false;
            double dx = (c * p - b * q) / det, dy = (a * q - b * p) / det; x += dx; y += dy;
            if (Math.abs(x - x0) > hw || Math.abs(y - y0) > hw) return false;
            if (dx * dx + dy * dy < 1e-6) break;
        }
        r[o] = x; r[o + 1] = y; return true;
    }

    private static double at(float[] g, int w, int h, double x, double y) {
        if (x < 0) x = 0; if (y < 0) y = 0; if (x > w - 1.001) x = w - 1.001; if (y > h - 1.001) y = h - 1.001;
        int i = (int) x, j = (int) y; double a = x - i, b = y - j; int o = j * w + i;
        return (g[o] * (1 - a) + g[o + 1] * a) * (1 - b) + (g[o + w] * (1 - a) + g[o + w + 1] * a) * b;
    }

    private static float[] blur(int[] s, int w, int h, double sigma) {
        int r = (int) Math.ceil(sigma * 2.5); float[] k = new float[2 * r + 1]; float sum = 0;
        for (int i = -r; i <= r; i++) sum += k[i + r] = (float) Math.exp(-i * i / (2 * sigma * sigma)); for (int i = 0; i < k.length; i++) k[i] /= sum;
        float[] t = new float[w * h], o = new float[w * h];
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) { float v = 0; for (int i = -r; i <= r; i++) { int q = x + i; v += k[i + r] * s[y * w + (q < 0 ? 0 : q >= w ? w - 1 : q)]; } t[y * w + x] = v; }
        for (int i = -r; i <= r; i++) { float f = k[i + r]; for (int y = 0; y < h; y++) { int q = y + i; q = (q < 0 ? 0 : q >= h ? h - 1 : q) * w; int p = y * w; for (int x = 0; x < w; x++) o[p + x] += f * t[q + x]; } }
        return o;
    }

    // =================================================================== výpočet kamer
    /** Kamera: fx, fy, cx, cy, k1, k2, p1, p2 v pixelech snímku w × h. X_prava = R · X_leva + T [mm]. */
    public static final class Result {
        public int w, h, views, dropped; public double[] l = new double[8], r = new double[8], rot = new double[3], t = new double[3]; public double rms;
        public double base() { return Math.sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]); }
        /** Vzájemné natočení kamer [°]. */
        public double angle() { return Math.toDegrees(Math.sqrt(rot[0] * rot[0] + rot[1] * rot[1] + rot[2] * rot[2])); }
        public String save() {
            StringBuilder s = new StringBuilder("1;" + w + ";" + h + ";" + views + ";" + rms);
            for (double[] a : new double[][] { l, r, rot, t }) for (double v : a) s.append(';').append(v);
            return s.toString();
        }
        public static Result load(String s) {
            try {
                String[] p = s.split(";"); if (p.length != 27 || !p[0].equals("1")) return null;
                Result q = new Result(); q.w = Integer.parseInt(p[1]); q.h = Integer.parseInt(p[2]); q.views = Integer.parseInt(p[3]); q.rms = Double.parseDouble(p[4]); int k = 5;
                for (double[] a : new double[][] { q.l, q.r, q.rot, q.t }) for (int i = 0; i < a.length; i++) { a[i] = Double.parseDouble(p[k++]); if (Double.isNaN(a[i]) || Double.isInfinite(a[i])) return null; }
                return q.w > 0 && q.h > 0 && q.l[0] > 0 && q.r[0] > 0 && q.base() > 1 ? q : null;
            } catch (Exception e) { return null; }
        }

        /** Tabulky srovnání pro výstup ow × oh: pro každý pixel souřadnice (x, y) ve vstupním snímku sw × sh. */
        public Rect maps(int ow, int oh, int sw, int sh) {
            // každá kamera se pootočí o polovinu rozdílu, potom obě tak, aby osa x ležela na spojnici kamer
            double[] half = rod(new double[] { rot[0] / 2, rot[1] / 2, rot[2] / 2 }), hl = half, hr = tr(half);
            double[] b = mv(hr, t); double n = base(), sg = b[0] > 0 ? 1 : -1; double[] ex = { sg * b[0] / n, sg * b[1] / n, sg * b[2] / n };
            double q = Math.hypot(ex[0], ex[1]); double[] ey = { -ex[1] / q, ex[0] / q, 0 }, ez = { ex[1] * ey[2] - ex[2] * ey[1], ex[2] * ey[0] - ex[0] * ey[2], ex[0] * ey[1] - ex[1] * ey[0] };
            double[] W = { ex[0], ex[1], ex[2], ey[0], ey[1], ey[2], ez[0], ez[1], ez[2] };
            double[] rl = mm(W, hl), rr = mm(W, hr);
            Rect m = new Rect(); m.w = ow; m.h = oh; m.sign = b[0] < 0 ? 1 : -1; m.baseMm = n;
            m.f = (l[0] / w + r[0] / w) / 2 * ow;
            double[] cl = center(l, rl), cr = center(r, rr);
            m.cx = ow / 2.0 - m.f * (cl[0] + cr[0]) / 2; m.cy = oh / 2.0 - m.f * (cl[1] + cr[1]) / 2;
            m.l = map(l, tr(rl), m, sw, sh); m.r = map(r, tr(rr), m, sw, sh);
            return m;
        }
        private double[] center(double[] k, double[] R) { double[] u = undist(k, w / 2.0, h / 2.0), v = mv(R, new double[] { u[0], u[1], 1 }); return new double[] { v[0] / v[2], v[1] / v[2] }; }
        private float[] map(double[] k, double[] Ri, Rect m, int sw, int sh) {
            float[] o = new float[m.w * m.h * 2]; double sx = sw / (double) w, sy = sh / (double) h; double[] p = new double[2];
            for (int y = 0; y < m.h; y++) for (int x = 0; x < m.w; x++) {
                double[] v = mv(Ri, new double[] { (x + 0.5 - m.cx) / m.f, (y + 0.5 - m.cy) / m.f, 1 }); int i = (y * m.w + x) * 2;
                if (v[2] < 0.05) { o[i] = -9; o[i + 1] = -9; continue; }
                proj(k, v[0], v[1], v[2], p); o[i] = (float) ((p[0] + 0.5) * sx - 0.5); o[i + 1] = (float) ((p[1] + 0.5) * sy - 0.5);
            }
            return o;
        }
        /** O kolik pixelů se liší řádek téhož bodu v srovnaných obrazech (kontrola kvality). */
        public double rowError(double[] pl, double[] pr) {
            Rect m = maps(2, 2, w, h); double[] half = rod(new double[] { rot[0] / 2, rot[1] / 2, rot[2] / 2 }); double e = 0;
            double[] b = mv(tr(half), t); double n = base(), sg = b[0] > 0 ? 1 : -1; double[] ex = { sg * b[0] / n, sg * b[1] / n, sg * b[2] / n }; double q = Math.hypot(ex[0], ex[1]); double[] ey = { -ex[1] / q, ex[0] / q, 0 }, ez = { ex[1] * ey[2] - ex[2] * ey[1], ex[2] * ey[0] - ex[0] * ey[2], ex[0] * ey[1] - ex[1] * ey[0] };
            for (int i = 0; i < N; i++) {
                double[] a = undist(l, pl[i * 2], pl[i * 2 + 1]), c = undist(r, pr[i * 2], pr[i * 2 + 1]), u = mv(half, new double[] { a[0], a[1], 1 }), v = mv(tr(half), new double[] { c[0], c[1], 1 });
                double yl = (ey[0] * u[0] + ey[1] * u[1]) / (ez[0] * u[0] + ez[1] * u[1] + ez[2] * u[2]), yr = (ey[0] * v[0] + ey[1] * v[1]) / (ez[0] * v[0] + ez[1] * v[1] + ez[2] * v[2]); e += (yl - yr) * (yl - yr);
            }
            return Math.sqrt(e / N) * m.f / 2 * w;
        }
    }

    /** Srovnávací tabulky. sign = -1: kamery jsou prohozené. Hloubka [m] = f * baseMm / 1000 / posun. */
    public static final class Rect {
        public int w, h, sign; public double f, cx, cy, baseMm; public float[] l, r;
        /** Srovnaný obraz; mimo snímek -1. */
        public static int[] apply(int[] g, int sw, int sh, float[] map, int w, int h) {
            int[] o = new int[w * h];
            for (int i = 0; i < o.length; i++) {
                float x = map[i * 2], y = map[i * 2 + 1]; if (!(x >= 0 && y >= 0 && x < sw - 1 && y < sh - 1)) { o[i] = -1; continue; }
                int a = (int) x, b = (int) y, q = b * sw + a; float u = x - a, v = y - b;
                o[i] = (int) ((g[q] * (1 - u) + g[q + 1] * u) * (1 - v) + (g[q + sw] * (1 - u) + g[q + sw + 1] * u) * v + 0.5f);
            }
            return o;
        }
    }

    /** Ze společných snímků (rohy L a R, {@link #find}) spočítá kalibraci; null = nejde (málo různých poloh). sq = strana pole [mm]. */
    public static Result solve(List<double[]> L, List<double[]> R, int w, int h, double sq) {
        List<double[]> a = new ArrayList<double[]>(L), b = new ArrayList<double[]>(R); int drop = 0;
        for (int round = 0; ; round++) {
            if (a.size() < 6) return null;
            Result q = once(a, b, w, h, sq); if (q == null) return null;
            q.views = a.size(); q.dropped = drop;
            if (round == 3) return q;
            double[] e = lastErr.clone(), s = e.clone(); Arrays.sort(s); double lim = Math.max(0.6 * w / 640, s[s.length / 2] * 2.5); boolean any = false;
            for (int i = e.length - 1; i >= 0; i--) if (e[i] > lim && a.size() > 6) { a.remove(i); b.remove(i); drop++; any = true; }   // rozmazaný nebo nesoučasný snímek
            if (!any) return q;
        }
    }
    private static double[] lastErr;

    private static Result once(List<double[]> L, List<double[]> R, int w, int h, double sq) {
        int n = L.size(); double[][] pl = new double[n][], pr = new double[n][]; double[] kl = mono(L, w, h, sq, pl), kr = mono(R, w, h, sq, pr);
        if (kl == null || kr == null) return null;
        // počáteční poloha pravé kamery: medián přes snímky
        double[][] rel = new double[6][n];
        for (int i = 0; i < n; i++) { double[] A = rod(pl[i]), B = rod(pr[i]), Q = mm(B, tr(A)), v = unrod(Q), c = mv(Q, new double[] { pl[i][3], pl[i][4], pl[i][5] }); for (int k = 0; k < 3; k++) { rel[k][i] = v[k]; rel[3 + k][i] = pr[i][3 + k] - c[k]; } }
        double[] s = new double[22]; System.arraycopy(kl, 0, s, 0, 8); System.arraycopy(kr, 0, s, 8, 8); for (int k = 0; k < 6; k++) { Arrays.sort(rel[k]); s[16 + k] = rel[k][n / 2]; }
        double e = lm(s, pl, L, R, w, h, sq); if (Double.isNaN(e)) return null;
        Result q = new Result(); q.w = w; q.h = h; System.arraycopy(s, 0, q.l, 0, 8); System.arraycopy(s, 8, q.r, 0, 8); System.arraycopy(s, 16, q.rot, 0, 3); System.arraycopy(s, 19, q.t, 0, 3); q.rms = e;
        return q.l[0] > w * 0.2 && q.l[0] < w * 8 && q.r[0] > w * 0.2 && q.r[0] < w * 8 ? q : null;
    }

    private static double[] mono(List<double[]> P, int w, int h, double sq, double[][] pose) {
        int n = P.size(); double[][] H = new double[n][]; double num = 0, den = 0, cx = (w - 1) / 2.0, cy = (h - 1) / 2.0;
        for (int i = 0; i < n; i++) {
            double[] p = P.get(i), q = p.clone(); for (int k = 0; k < N; k++) { q[k * 2] -= cx; q[k * 2 + 1] -= cy; }
            double[] m = H[i] = homography(q, sq); if (m == null) return null;
            double s1 = Math.sqrt(m[0] * m[0] + m[3] * m[3] + 1e4 * w * m[6] * m[6]); double a1 = m[0] / s1, a2 = m[3] / s1, a3 = m[6] / s1, b1 = m[1] / s1, b2 = m[4] / s1, b3 = m[7] / s1;
            double u = a1 * b1 + a2 * b2, v = a3 * b3; num -= u * v; den += u * u; u = a1 * a1 + a2 * a2 - b1 * b1 - b2 * b2; v = a3 * a3 - b3 * b3; num -= u * v; den += u * u;
        }
        double inv = den > 0 ? num / den : 0, f = inv > 0 ? 1 / Math.sqrt(inv) : 0; if (!(f > 0.35 * w && f < 4 * w)) f = 0.77 * w;
        for (int i = 0; i < n; i++) {
            double[] m = H[i], a = { m[0] / f, m[3] / f, m[6] }, b = { m[1] / f, m[4] / f, m[7] }, t = { m[2] / f, m[5] / f, m[8] };
            double la = Math.sqrt(dot(a, a)), lb = Math.sqrt(dot(b, b)), sc = 2 / (la + lb); if (t[2] < 0) sc = -sc;
            for (int k = 0; k < 3; k++) { a[k] *= sc; b[k] *= sc; t[k] *= sc; }
            double na = Math.sqrt(dot(a, a)); for (int k = 0; k < 3; k++) a[k] /= na; double d = dot(a, b); for (int k = 0; k < 3; k++) b[k] -= d * a[k]; double nb = Math.sqrt(dot(b, b)); for (int k = 0; k < 3; k++) b[k] /= nb;
            double[] c = { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] }, v = unrod(new double[] { a[0], b[0], c[0], a[1], b[1], c[1], a[2], b[2], c[2] });
            pose[i] = new double[] { v[0], v[1], v[2], t[0], t[1], t[2] };
        }
        double[] k = { f, f, cx, cy, 0, 0, 0, 0 }; double e = lm(k, pose, P, null, w, h, sq);
        return Double.isNaN(e) ? null : k;
    }

    /** Chyby promítnutí jednoho snímku: levá (a pravá) kamera. */
    private static void res(double[] s, double[] p, double[] L, double[] R, double sq, double[] out) {
        double[] A = rod(p), B = null, q = new double[2], ks = s; if (R != null) B = rod(new double[] { s[16], s[17], s[18] });
        double[] kr = R == null ? null : Arrays.copyOfRange(s, 8, 16);
        for (int i = 0; i < N; i++) {
            double X = (i % NX) * sq, Y = (i / NX) * sq, x = A[0] * X + A[1] * Y + p[3], y = A[3] * X + A[4] * Y + p[4], z = A[6] * X + A[7] * Y + p[5];
            proj(ks, x, y, z, q); out[i * 2] = q[0] - L[i * 2]; out[i * 2 + 1] = q[1] - L[i * 2 + 1];
            if (R != null) { proj(kr, B[0] * x + B[1] * y + B[2] * z + s[19], B[3] * x + B[4] * y + B[5] * z + s[20], B[6] * x + B[7] * y + B[8] * z + s[21], q); out[(N + i) * 2] = q[0] - R[i * 2]; out[(N + i) * 2 + 1] = q[1] - R[i * 2 + 1]; }
        }
    }

    /** Levenberg–Marquardt: společné parametry s (8 nebo 22) a poloha šachovnice v každém snímku (6), polohy se vylučují po blocích. Vrací RMS [px]. */
    private static double lm(double[] s, double[][] pose, List<double[]> L, List<double[]> R, int w, int h, double sq) {
        int ns = s.length, n = L.size(), nr = R == null ? 2 * N : 4 * N; double lam = 1e-3; double[] pri = new double[ns], pv = s.clone();
        for (int c = 0; c + 7 < ns && c < 16; c += 8) { pri[c + 2] = 1 / (0.1 * w); pri[c + 3] = 1 / (0.1 * w); pri[c + 4] = 1; pri[c + 5] = 1; pri[c + 6] = pri[c + 7] = 50; pv[c + 2] = (w - 1) / 2.0; pv[c + 3] = (h - 1) / 2.0; pv[c + 4] = pv[c + 5] = pv[c + 6] = pv[c + 7] = 0; }   // slabé předpoklady: bez nich by málo snímků dalo nesmysl
        double cost = cost(s, pose, L, R, sq, pri, pv); if (Double.isNaN(cost)) return cost;
        double[] r0 = new double[nr], r1 = new double[nr];
        for (int it = 0; it < 60; it++) {
            double[][] U = new double[ns][ns]; double[] gs = new double[ns]; double[][][] V = new double[n][6][6], W = new double[n][ns][6]; double[][] gp = new double[n][6];
            for (int i = 0; i < n; i++) {
                double[] RR = R == null ? null : R.get(i); res(s, pose[i], L.get(i), RR, sq, r0); double[][] J = new double[ns + 6][nr];
                for (int k = 0; k < ns + 6; k++) { double[] q = k < ns ? s : pose[i]; int z = k < ns ? k : k - ns; double o = q[z], d = Math.max(1e-7, Math.abs(o) * 1e-6); q[z] = o + d; res(s, pose[i], L.get(i), RR, sq, r1); q[z] = o; for (int m = 0; m < nr; m++) J[k][m] = (r1[m] - r0[m]) / d; }
                for (int a = 0; a < ns; a++) { for (int b = a; b < ns; b++) U[a][b] += dot(J[a], J[b]); for (int b = 0; b < 6; b++) W[i][a][b] = dot(J[a], J[ns + b]); gs[a] += dot(J[a], r0); }
                for (int a = 0; a < 6; a++) { for (int b = 0; b < 6; b++) V[i][a][b] = dot(J[ns + a], J[ns + b]); gp[i][a] = dot(J[ns + a], r0); }
            }
            for (int a = 0; a < ns; a++) { U[a][a] += pri[a] * pri[a]; gs[a] += pri[a] * pri[a] * (s[a] - pv[a]); for (int b = 0; b < a; b++) U[a][b] = U[b][a]; }
            boolean better = false; double gain = 0;
            for (int tr = 0; tr < 12 && !better; tr++) {
                double[][] S = new double[ns][]; double[] g = gs.clone(); for (int a = 0; a < ns; a++) { S[a] = U[a].clone(); S[a][a] *= 1 + lam; S[a][a] += 1e-12; }
                double[][][] Vi = new double[n][][]; boolean ok = true;
                for (int i = 0; i < n && ok; i++) {
                    double[][] v = new double[6][]; for (int a = 0; a < 6; a++) { v[a] = V[i][a].clone(); v[a][a] *= 1 + lam; } Vi[i] = inv(v); if (Vi[i] == null) { ok = false; break; }
                    double[][] T = new double[ns][6]; for (int a = 0; a < ns; a++) for (int b = 0; b < 6; b++) for (int c = 0; c < 6; c++) T[a][b] += W[i][a][c] * Vi[i][c][b];
                    for (int a = 0; a < ns; a++) { for (int b = 0; b < ns; b++) S[a][b] -= dot(T[a], W[i][b]); g[a] -= dot(T[a], gp[i]); }
                }
                double[][] Si = ok ? inv(S) : null; if (Si == null) { lam *= 10; continue; }
                double[] s2 = new double[ns], ds = new double[ns]; for (int a = 0; a < ns; a++) { ds[a] = -dot(Si[a], g); s2[a] = s[a] + ds[a]; }
                double[][] p2 = new double[n][6];
                for (int i = 0; i < n; i++) { double[] q = new double[6]; for (int b = 0; b < 6; b++) { q[b] = -gp[i][b]; for (int a = 0; a < ns; a++) q[b] -= W[i][a][b] * ds[a]; } for (int a = 0; a < 6; a++) p2[i][a] = pose[i][a] + dot(Vi[i][a], q); }
                double c2 = cost(s2, p2, L, R, sq, pri, pv);
                if (c2 < cost) { gain = (cost - c2) / cost; cost = c2; System.arraycopy(s2, 0, s, 0, ns); for (int i = 0; i < n; i++) System.arraycopy(p2[i], 0, pose[i], 0, 6); lam = Math.max(1e-9, lam / 8); better = true; }
                else lam *= 6;
            }
            if (!better || gain < 1e-8) break;
        }
        double sum = 0; lastErr = new double[n];
        for (int i = 0; i < n; i++) { res(s, pose[i], L.get(i), R == null ? null : R.get(i), sq, r0); double e = dot(r0, r0); sum += e; lastErr[i] = Math.sqrt(e / (nr / 2)); }
        return Math.sqrt(sum / (n * (nr / 2.0)));
    }
    private static double cost(double[] s, double[][] pose, List<double[]> L, List<double[]> R, double sq, double[] pri, double[] pv) {
        double c = 0; double[] o = new double[R == null ? 2 * N : 4 * N]; for (int i = 0; i < pose.length; i++) { res(s, pose[i], L.get(i), R == null ? null : R.get(i), sq, o); c += dot(o, o); }
        for (int a = 0; a < s.length; a++) { double d = pri[a] * (s[a] - pv[a]); c += d * d; } return c;
    }

    // =================================================================== matematika
    static void proj(double[] k, double X, double Y, double Z, double[] o) {
        if (Z < 1e-6) { o[0] = o[1] = 1e5; return; }
        double x = X / Z, y = Y / Z, r = x * x + y * y; if (r > 4) { o[0] = o[1] = 1e5; return; }
        double d = 1 + r * (k[4] + r * k[5]); o[0] = k[0] * (x * d + 2 * k[6] * x * y + k[7] * (r + 2 * x * x)) + k[2]; o[1] = k[1] * (y * d + k[6] * (r + 2 * y * y) + 2 * k[7] * x * y) + k[3];
    }
    static double[] undist(double[] k, double u, double v) {
        double x0 = (u - k[2]) / k[0], y0 = (v - k[3]) / k[1], x = x0, y = y0;
        for (int i = 0; i < 20; i++) { double r = x * x + y * y, d = 1 + r * (k[4] + r * k[5]), a = 2 * k[6] * x * y + k[7] * (r + 2 * x * x), b = k[6] * (r + 2 * y * y) + 2 * k[7] * x * y; x = (x0 - a) / d; y = (y0 - b) / d; }
        return new double[] { x, y };
    }
    private static double[] homography(double[] p, double sq) {
        double mx = 0, my = 0; for (int i = 0; i < N; i++) { mx += p[i * 2] / N; my += p[i * 2 + 1] / N; } double sd = 0; for (int i = 0; i < N; i++) sd += Math.hypot(p[i * 2] - mx, p[i * 2 + 1] - my) / N; if (sd < 1) return null;
        double ox = (NX - 1) * sq / 2, oy = (NY - 1) * sq / 2, os = 3 * sq; double[][] A = new double[9][9];
        for (int i = 0; i < N; i++) {
            double X = ((i % NX) * sq - ox) / os, Y = ((i / NX) * sq - oy) / os, u = (p[i * 2] - mx) / sd, v = (p[i * 2 + 1] - my) / sd;
            for (double[] r : new double[][] { { X, Y, 1, 0, 0, 0, -u * X, -u * Y, -u }, { 0, 0, 0, X, Y, 1, -v * X, -v * Y, -v } }) for (int a = 0; a < 9; a++) for (int b = 0; b < 9; b++) A[a][b] += r[a] * r[b];
        }
        double[] q = smallest(A), H = mm(new double[] { sd, 0, mx, 0, sd, my, 0, 0, 1 }, mm(q, new double[] { 1 / os, 0, -ox / os, 0, 1 / os, -oy / os, 0, 0, 1 }));
        return Math.abs(H[8]) < 1e-12 ? null : H;
    }
    /** Vlastní vektor nejmenšího vlastního čísla symetrické matice (Jacobi). */
    private static double[] smallest(double[][] A) {
        int n = A.length; double[][] V = new double[n][n]; for (int i = 0; i < n; i++) V[i][i] = 1;
        for (int sw = 0; sw < 60; sw++) {
            double off = 0; for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++) off += A[i][j] * A[i][j]; if (off < 1e-22) break;
            for (int p = 0; p < n; p++) for (int q = p + 1; q < n; q++) {
                if (Math.abs(A[p][q]) < 1e-300) continue; double th = (A[q][q] - A[p][p]) / (2 * A[p][q]), t = (th >= 0 ? 1 : -1) / (Math.abs(th) + Math.sqrt(th * th + 1)), c = 1 / Math.sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < n; k++) { double a = A[k][p], b = A[k][q]; A[k][p] = c * a - s * b; A[k][q] = s * a + c * b; } for (int k = 0; k < n; k++) { double a = A[p][k], b = A[q][k]; A[p][k] = c * a - s * b; A[q][k] = s * a + c * b; }
                for (int k = 0; k < n; k++) { double a = V[k][p], b = V[k][q]; V[k][p] = c * a - s * b; V[k][q] = s * a + c * b; }
            }
        }
        int m = 0; for (int i = 1; i < n; i++) if (A[i][i] < A[m][m]) m = i; double[] r = new double[n]; for (int i = 0; i < n; i++) r[i] = V[i][m]; return r;
    }
    private static double[][] inv(double[][] m) {
        int n = m.length; double[][] a = new double[n][2 * n]; double[] sc = new double[n];
        for (int i = 0; i < n; i++) { if (!(m[i][i] > 0)) return null; sc[i] = 1 / Math.sqrt(m[i][i]); }
        for (int i = 0; i < n; i++) { for (int j = 0; j < n; j++) a[i][j] = m[i][j] * sc[i] * sc[j]; a[i][n + i] = 1; }
        for (int c = 0; c < n; c++) {
            int p = c; for (int i = c + 1; i < n; i++) if (Math.abs(a[i][c]) > Math.abs(a[p][c])) p = i; if (!(Math.abs(a[p][c]) > 1e-14)) return null; double[] t = a[c]; a[c] = a[p]; a[p] = t;
            double d = a[c][c]; for (int j = c; j < 2 * n; j++) a[c][j] /= d; for (int i = 0; i < n; i++) if (i != c) { double f = a[i][c]; if (f != 0) for (int j = c; j < 2 * n; j++) a[i][j] -= f * a[c][j]; }
        }
        double[][] r = new double[n][n]; for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) r[i][j] = a[i][n + j] * sc[i] * sc[j]; return r;
    }
    static double[] rod(double[] v) {
        double t = Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); if (t < 1e-12) return new double[] { 1, -v[2], v[1], v[2], 1, -v[0], -v[1], v[0], 1 };
        double x = v[0] / t, y = v[1] / t, z = v[2] / t, c = Math.cos(t), s = Math.sin(t), k = 1 - c;
        return new double[] { c + x * x * k, x * y * k - z * s, x * z * k + y * s, y * x * k + z * s, c + y * y * k, y * z * k - x * s, z * x * k - y * s, z * y * k + x * s, c + z * z * k };
    }
    static double[] unrod(double[] R) {
        double c = Math.max(-1, Math.min(1, (R[0] + R[4] + R[8] - 1) / 2)), t = Math.acos(c), x = R[7] - R[5], y = R[2] - R[6], z = R[3] - R[1], s = Math.sqrt(x * x + y * y + z * z);
        if (s > 1e-6) return new double[] { x / s * t, y / s * t, z / s * t };
        if (c > 0) return new double[] { x / 2, y / 2, z / 2 };
        double a = Math.sqrt(Math.max(0, (R[0] + 1) / 2)), b = Math.sqrt(Math.max(0, (R[4] + 1) / 2)), d = Math.sqrt(Math.max(0, (R[8] + 1) / 2));
        if (a >= b && a >= d) { b = Math.copySign(b, R[1]); d = Math.copySign(d, R[2]); } else if (b >= d) { a = Math.copySign(a, R[1]); d = Math.copySign(d, R[5]); } else { a = Math.copySign(a, R[2]); b = Math.copySign(b, R[5]); }
        return new double[] { a * t, b * t, d * t };
    }
    static double[] tr(double[] a) { return new double[] { a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8] }; }
    static double[] mm(double[] a, double[] b) { double[] r = new double[9]; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j]; return r; }
    static double[] mv(double[] a, double[] v) { return new double[] { a[0] * v[0] + a[1] * v[1] + a[2] * v[2], a[3] * v[0] + a[4] * v[1] + a[5] * v[2], a[6] * v[0] + a[7] * v[1] + a[8] * v[2] }; }
    private static double dot(double[] a, double[] b) { double s = 0; for (int i = 0; i < a.length; i++) s += a[i] * b[i]; return s; }

    // =================================================================== posun mezi obrazy
    /**
     * Posun (disparita) v pixelech pro každý bod levého obrazu, 0 = neznámý. Součet rozdílů v bloku (2r+1)² klouzavým oknem, kontrola
     * jednoznačnosti, shody z pravého obrazu zpět a doladění pod pixel. Hodnoty -1 ve vstupu = mimo obraz.
     */
    public static float[] disparity(int[] gl, int[] gr, int w, int h, int maxD, int r) {
        int n = w * h; maxD = Math.max(1, Math.min(maxD, w - 2)); long ml = 0, mr = 0; int cl = 0, cr = 0;
        for (int i = 0; i < n; i++) { if (gl[i] >= 0) { ml += gl[i]; cl++; } if (gr[i] >= 0) { mr += gr[i]; cr++; } }
        int off = cl > 0 && cr > 0 ? (int) (ml / cl - mr / cr) : 0;                       // rozdíl jasu obou kamer
        int BIG = 120, area = (2 * r + 1) * (2 * r + 1), INF = 1 << 29;
        int[] best = new int[n], bd = new int[n], sec = new int[n], sd = new int[n], rb = new int[n], rd = new int[n], prev = new int[n], cur = new int[n], pb = new int[n], nb = new int[n], col = new int[w], ad = new int[n];
        Arrays.fill(best, INF); Arrays.fill(sec, INF); Arrays.fill(rb, INF); Arrays.fill(pb, INF); Arrays.fill(nb, INF); Arrays.fill(prev, INF);
        for (int d = 0; d <= maxD; d++) {
            for (int y = 0; y < h; y++) { int o = y * w; for (int x = 0; x < w; x++) { int a = gl[o + x], b = x >= d ? gr[o + x - d] : -1; if (a < 0 || b < 0) ad[o + x] = BIG; else { int q = a - b - off; if (q < 0) q = -q; ad[o + x] = q > BIG ? BIG : q; } } }
            Arrays.fill(col, 0); for (int y = -r; y <= r; y++) { int o = Math.max(0, Math.min(h - 1, y)) * w; for (int x = 0; x < w; x++) col[x] += ad[o + x]; }
            for (int y = 0; y < h; y++) {
                int s = 0, o = y * w; for (int x = -r; x <= r; x++) s += col[Math.max(0, Math.min(w - 1, x))];
                for (int x = 0; x < w; x++) { cur[o + x] = s; s += col[Math.min(w - 1, x + r + 1)] - col[Math.max(0, x - r)]; }
                int a = Math.min(h - 1, y + r + 1) * w, b = Math.max(0, y - r) * w; for (int x = 0; x < w; x++) col[x] += ad[a + x] - ad[b + x];
            }
            for (int i = 0; i < n; i++) {
                int c = cur[i], x = i % w; if (x < d) { cur[i] = INF; continue; }
                if (bd[i] == d - 1 && d > 0) nb[i] = c;
                if (c < best[i]) { if (d - bd[i] > 2) { sec[i] = best[i]; sd[i] = bd[i]; } best[i] = c; bd[i] = d; pb[i] = d > 0 ? prev[i] : INF; nb[i] = INF; }
                else if (d - bd[i] > 2 && c < sec[i]) { sec[i] = c; sd[i] = d; }
                int q = i - d; if (c < rb[q]) { rb[q] = c; rd[q] = d; }
            }
            int[] t = prev; prev = cur; cur = t;
        }
        float[] out = new float[n];
        for (int i = 0; i < n; i++) {
            int d = bd[i]; if (d <= 0 || d >= maxD || gl[i] < 0 || best[i] > area * 24) continue;
            if (sec[i] < INF && best[i] * 100L > sec[i] * 88L) continue;                    // podobně dobrá shoda jinde (jednolitá plocha, opakující se vzor)
            if (Math.abs(rd[i - d] - d) > 1) continue;                                     // bod zakrytý v jedné kameře
            float f = d; if (pb[i] < INF && nb[i] < INF) { float q = pb[i] + nb[i] - 2f * best[i]; if (q > 0) f += Math.max(-0.5f, Math.min(0.5f, (pb[i] - nb[i]) / (2 * q))); }
            out[i] = f;
        }
        return out;
    }

    // =================================================================== vedení uživatele
    /** Společná poloha šachovnice v obou obrazech (průměr rohů L a R). */
    public static double[] mean(double[] a, double[] b) { double[] r = new double[a.length]; for (int i = 0; i < r.length; i++) r[i] = (a[i] + b[i]) / 2; return r; }

    /** Poloha šachovnice v obraze: střed (0..1), velikost a náklony; podle toho se pozná, jestli je nový záběr jiný než uložené. */
    public static double[] feature(double[] p, int w, int h) {
        double x = 0, y = 0; for (int i = 0; i < N; i++) { x += p[i * 2] / N / w; y += p[i * 2 + 1] / N / h; }
        double top = len(p, 0, NX - 1), bot = len(p, N - NX, N - 1), lef = len(p, 0, N - NX), rig = len(p, NX - 1, N - 1);
        return new double[] { x, y, Math.sqrt((top + bot) / 2 / w * (lef + rig) / 2 / h), Math.log(rig / lef), Math.log(bot / top), (top + bot) / (lef + rig) * (NY - 1) / (double) (NX - 1) };
    }
    private static double len(double[] p, int a, int b) { return Math.hypot(p[a * 2] - p[b * 2], p[a * 2 + 1] - p[b * 2 + 1]); }
    public static double diff(double[] a, double[] b) {
        double d = 0, k[] = { 1, 1, 1.5, 2, 2, 0.5 }; for (int i = 0; i < 6; i++) d += Math.abs(a[i] - b[i]) * k[i]; return d;
    }
    public static double motion(double[] a, double[] b) { double s = 0; for (int i = 0; i < N; i++) s += Math.hypot(a[i * 2] - b[i * 2], a[i * 2 + 1] - b[i * 2 + 1]); return s / N; }

    /** Co ještě chybí k dobré kalibraci; null = poloh je dost. */
    public static String hint(List<double[]> f) {
        int l = 0, r = 0, t = 0, b = 0, near = 0 /* náklon aspoň ~14° bez ohledu na vzdálenost */, tl = 0, tr = 0, tu = 0, td = 0;
        for (double[] q : f) { if (q[0] < 0.42) l++; if (q[0] > 0.58) r++; if (q[1] < 0.43) t++; if (q[1] > 0.57) b++; double a = q[3] / q[2], c = q[4] / q[2]; if (q[2] > 0.16) near++; if (a < -0.33) tr++; if (a > 0.33) tl++; if (c < -0.2) tu++; if (c > 0.2) td++; }
        if (f.size() < 3) return "Drž šachovnici celou v obou obrazech, asi 0,7 m od kamer";
        if (tl < 3) return "Nakloň šachovnici: pravou stranu blíž ke kamerám";
        if (tr < 3) return "Nakloň šachovnici: levou stranu blíž ke kamerám";
        if (td < 2) return "Nakloň šachovnici: spodek blíž ke kamerám";
        if (tu < 2) return "Nakloň šachovnici: vršek blíž ke kamerám";
        if (l < 2) return "Posuň šachovnici v obraze víc doleva";
        if (r < 2) return "Posuň šachovnici v obraze víc doprava";
        if (t < 2) return "Posuň šachovnici výš";
        if (b < 2) return "Posuň šachovnici níž";
        if (near < 3) return "Přibliž šachovnici ke kamerám";
        return f.size() < 15 ? "Ještě pár různých poloh a vzdáleností" : null;
    }
}
