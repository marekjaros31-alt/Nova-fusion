package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;

/**
 * Hledání stromů na mřížce n × n (řádek 0 = sever, buňka res metrů) – čistá Java, stejný postup jako PC aplikace (treegen.py):
 *  - s výškou vegetace (DMP − DMR): vegetace = vyšší než 2 m, zelená v ortofotu (ExG), mimo budovy; vrcholy korun = lokální
 *    maxima vyhlazené výšky, potlačení dvojitých vrcholů, poloměr koruny z 8 paprsků (pokles pod 45 % výšky);
 *  - jen z ortofota: koruny = maxima vzdálenosti od okraje zelené plochy, výška odhadnutá z koruny;
 *  - druh: štíhlá koruna a tmavá / modrozelená barva = jehličnan.
 * Výsledek: řádky {řádek, sloupec, výška, poloměr koruny, druh 0/1}.
 */
public final class TreeFinder {
    public static final int MAX_TREES = 60000;

    /** ExG = 2g − r − b z normovaných barev; jas 0..1. rgb = 0xRRGGBB po buňkách. */
    public static float[][] colorIndex(int[] rgb) {
        float[] exg = new float[rgb.length], br = new float[rgb.length];
        for (int i = 0; i < rgb.length; i++) {
            int c = rgb[i];
            if (c < 0) { exg[i] = Float.NaN; br[i] = Float.NaN; continue; }           // dlaždice ortofota chybí
            float r = (c >> 16) & 255, g = (c >> 8) & 255, b = c & 255, s = r + g + b + 1e-3f;
            exg[i] = (2 * g - r - b) / s; br[i] = (r + g + b) / 765f;
        }
        return new float[][] { exg, br };
    }

    public static List<float[]> find(int n, double res, float[] chm, int[] rgb, boolean[] bld, int maxTrees) { return find(n, res, chm, rgb, bld, maxTrees, 0.027f, 0.045f, 2.5f); }
    /** exgChm / exgOrtho = práh zeleně s výškami / jen z ortofota, minH = nejnižší strom [m]. */
    public static List<float[]> find(int n, double res, float[] chm, int[] rgb, boolean[] bld, int maxTrees, float exgChm, float exgOrtho, float minH) {
        float[][] ci = rgb != null ? colorIndex(rgb) : null;
        List<float[]> t;
        if (chm != null) {
            boolean[] veg = new boolean[n * n]; float[] c2 = new float[n * n];
            for (int i = 0; i < n * n; i++) {
                float v = chm[i]; if (Float.isNaN(v)) v = 0;
                veg[i] = v >= Math.min(2, minH) && (ci == null || Float.isNaN(ci[0][i]) || ci[0][i] >= exgChm) && (bld == null || !bld[i]);
                c2[i] = veg[i] ? v : 0;
            }
            t = fromChm(n, res, c2, veg, maxTrees, minH);
        } else if (ci != null) {
            boolean[] veg = new boolean[n * n];
            for (int i = 0; i < n * n; i++) veg[i] = ci[0][i] >= exgOrtho && (bld == null || !bld[i]);
            t = fromOrtho(n, res, veg, maxTrees);
        } else throw new IllegalArgumentException("chybí výšky i ortofoto");
        for (float[] q : t) {                                      // druh
            boolean slim = q[3] < 0.27f * q[2];
            if (rgb != null) {
                int i = (int) q[0] * n + (int) q[1], c = rgb[i];
                if (c < 0) { q[4] = slim && q[2] > 7 ? 1 : 0; continue; }
                boolean dark = ci[1][i] < 0.28f, blue = (c & 255) > ((c >> 16) & 255) * 0.95f;
                q[4] = slim && (dark || blue) || dark && blue && q[2] > 8 ? 1 : 0;
            } else q[4] = slim && q[2] > 7 ? 1 : 0;
        }
        return t;
    }

    static List<float[]> fromChm(int n, double res, float[] chm, boolean[] veg, int maxTrees, float minH) {
        float[] sm = gauss(chm, n, Math.max(0.8 / res, 0.5));
        int win = Math.max(3, (int) Math.round(3.0 / res) | 1);
        float[] mx = maxFilter(sm, n, win), m3 = maxFilter(chm, n, 3);
        List<int[]> cand = new ArrayList<int[]>(); List<Float> hs = new ArrayList<Float>();
        for (int i = 0; i < n * n; i++) if (veg[i] && chm[i] >= minH && sm[i] == mx[i]) { cand.add(new int[] { i / n, i % n }); hs.add(m3[i]); }
        float[] h = new float[cand.size()]; for (int i = 0; i < h.length; i++) h[i] = hs.get(i);
        float[] rad = new float[h.length]; for (int i = 0; i < h.length; i++) rad[i] = (float) (1.6 / res + 0.12 * h[i] / res);
        int[] keep = nms(cand, h, rad, maxTrees);
        List<float[]> out = new ArrayList<float[]>();
        double rmax = 9.0;
        for (int k : keep) {
            int r0 = cand.get(k)[0], c0 = cand.get(k)[1]; float hh = h[k]; double sum = 0;
            for (int a = 0; a < 8; a++) {
                double an = a * Math.PI / 4, dist = rmax;
                for (double st = res; st < rmax; st += res) {
                    int rr = clamp((int) Math.round(r0 - st * Math.sin(an) / res), n), cc = clamp((int) Math.round(c0 + st * Math.cos(an) / res), n);
                    if (chm[rr * n + cc] < 0.45f * hh) { dist = st; break; }
                }
                sum += dist;
            }
            float r = (float) Math.max(0.8, Math.min(rmax, sum / 8)); r = Math.min(r, 0.6f * hh + 0.8f);
            out.add(new float[] { r0, c0, hh, r, 0 });
        }
        return out;
    }

    static List<float[]> fromOrtho(int n, double res, boolean[] veg, int maxTrees) {
        veg = open(veg, n);
        float[] dt = chamfer(veg, n);
        for (int i = 0; i < dt.length; i++) dt[i] *= res;
        int win = Math.max(3, (int) Math.round(3.5 / res) | 1);
        float[] mx = maxFilter(dt, n, win);
        List<int[]> cand = new ArrayList<int[]>(); List<Float> rs = new ArrayList<Float>();
        for (int i = 0; i < n * n; i++) if (dt[i] >= 1.0f && dt[i] == mx[i]) { cand.add(new int[] { i / n, i % n }); rs.add(Math.max(1f, Math.min(7f, dt[i]))); }
        float[] r = new float[cand.size()], sc = new float[r.length], rad = new float[r.length];
        for (int i = 0; i < r.length; i++) { r[i] = rs.get(i); sc[i] = r[i] + 1e-3f * i / Math.max(1, r.length); rad[i] = (float) (r[i] / res * 1.2); }
        int[] keep = nms(cand, sc, rad, maxTrees);
        List<float[]> out = new ArrayList<float[]>();
        for (int k : keep) { float hh = (float) Math.max(3.5, Math.min(26, 2.6 * r[k] + 1.5)); out.add(new float[] { cand.get(k)[0], cand.get(k)[1], hh, r[k], 0 }); }
        return out;
    }

    static int clamp(int v, int n) { return v < 0 ? 0 : v >= n ? n - 1 : v; }

    /** Potlačení slabších vrcholů v poloměru silnějšího (v buňkách). Vrací indexy od nejsilnějšího. */
    static int[] nms(List<int[]> cand, float[] score, float[] rad, int max) {
        Integer[] ord = new Integer[cand.size()]; for (int i = 0; i < ord.length; i++) ord[i] = i;
        final float[] s = score;
        Arrays.sort(ord, new java.util.Comparator<Integer>() { public int compare(Integer a, Integer b) { return Float.compare(s[b], s[a]); } });
        boolean[] taken = new boolean[ord.length];
        HashMap<Long, List<Integer>> grid = new HashMap<Long, List<Integer>>(); int cell = 16;
        for (int i = 0; i < ord.length; i++) { int[] p = cand.get(i); long k = ((long) (p[0] / cell) << 32) | (p[1] / cell); List<Integer> l = grid.get(k); if (l == null) { l = new ArrayList<Integer>(); grid.put(k, l); } l.add(i); }
        int[] keep = new int[Math.min(max, ord.length)]; int nk = 0;
        for (int oi = 0; oi < ord.length && nk < keep.length; oi++) {
            int i = ord[oi]; if (taken[i]) continue;
            keep[nk++] = i;
            int[] p = cand.get(i); float rr = Math.max(1f, rad[i]); int span = (int) Math.ceil(rr / cell);
            for (int a = p[0] / cell - span; a <= p[0] / cell + span; a++) for (int b = p[1] / cell - span; b <= p[1] / cell + span; b++) {
                List<Integer> l = grid.get(((long) a << 32) | b); if (l == null) continue;
                for (int j : l) { int[] q = cand.get(j); if ((q[0] - p[0]) * (q[0] - p[0]) + (q[1] - p[1]) * (q[1] - p[1]) <= rr * rr) taken[j] = true; }
            }
        }
        return Arrays.copyOf(keep, nk);
    }

    static float[] gauss(float[] a, int n, double sigma) {
        int R = Math.max(1, (int) Math.ceil(3 * sigma)); float[] k = new float[2 * R + 1]; float s = 0;
        for (int i = -R; i <= R; i++) { k[i + R] = (float) Math.exp(-i * i / (2 * sigma * sigma)); s += k[i + R]; }
        for (int i = 0; i < k.length; i++) k[i] /= s;
        float[] t = new float[n * n], o = new float[n * n];
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) { float v = 0; for (int i = -R; i <= R; i++) v += k[i + R] * a[y * n + clamp(x + i, n)]; t[y * n + x] = v; }
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) { float v = 0; for (int i = -R; i <= R; i++) v += k[i + R] * t[clamp(y + i, n) * n + x]; o[y * n + x] = v; }
        return o;
    }
    static float[] maxFilter(float[] a, int n, int win) {
        int R = win / 2; float[] t = new float[n * n], o = new float[n * n];
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) { float m = -Float.MAX_VALUE; for (int i = Math.max(0, x - R); i <= Math.min(n - 1, x + R); i++) m = Math.max(m, a[y * n + i]); t[y * n + x] = m; }
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) { float m = -Float.MAX_VALUE; for (int i = Math.max(0, y - R); i <= Math.min(n - 1, y + R); i++) m = Math.max(m, t[i * n + x]); o[y * n + x] = m; }
        return o;
    }
    /** Otevření (eroze + dilatace křížem 3 × 3) – pryč osamocené zelené pixely. */
    static boolean[] open(boolean[] m, int n) {
        boolean[] e = new boolean[n * n], d = new boolean[n * n];
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) { int i = y * n + x; e[i] = m[i] && (x == 0 || m[i - 1]) && (x == n - 1 || m[i + 1]) && (y == 0 || m[i - n]) && (y == n - 1 || m[i + n]); }
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) { int i = y * n + x; d[i] = e[i] || x > 0 && e[i - 1] || x < n - 1 && e[i + 1] || y > 0 && e[i - n] || y < n - 1 && e[i + n]; }
        return d;
    }
    /** Vzdálenost k nejbližšímu pixelu mimo masku (zkosená 3-4, v buňkách). */
    static float[] chamfer(boolean[] m, int n) {
        float[] d = new float[n * n]; float INF = 1e9f;
        for (int i = 0; i < n * n; i++) d[i] = m[i] ? INF : 0;
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) {
            int i = y * n + x; if (d[i] == 0) continue; float v = d[i];
            if (x > 0) v = Math.min(v, d[i - 1] + 1); else v = Math.min(v, 1);
            if (y > 0) { v = Math.min(v, d[i - n] + 1); if (x > 0) v = Math.min(v, d[i - n - 1] + 1.4142f); if (x < n - 1) v = Math.min(v, d[i - n + 1] + 1.4142f); } else v = Math.min(v, 1);
            d[i] = v;
        }
        for (int y = n - 1; y >= 0; y--) for (int x = n - 1; x >= 0; x--) {
            int i = y * n + x; if (d[i] == 0) continue; float v = d[i];
            if (x < n - 1) v = Math.min(v, d[i + 1] + 1); else v = Math.min(v, 1);
            if (y < n - 1) { v = Math.min(v, d[i + n] + 1); if (x < n - 1) v = Math.min(v, d[i + n + 1] + 1.4142f); if (x > 0) v = Math.min(v, d[i + n - 1] + 1.4142f); } else v = Math.min(v, 1);
            d[i] = v;
        }
        return d;
    }

    /** Výplň mnohoúhelníku (souřadnice v buňkách: x = sloupec, y = řádek) do masky. */
    public static void fillPoly(boolean[] m, int n, double[] xs, double[] ys, int np) {
        double y0 = 1e30, y1 = -1e30; for (int i = 0; i < np; i++) { y0 = Math.min(y0, ys[i]); y1 = Math.max(y1, ys[i]); }
        double[] cr = new double[np];
        for (int y = Math.max(0, (int) Math.floor(y0)); y <= Math.min(n - 1, (int) Math.ceil(y1)); y++) {
            double yc = y + 0.5; int k = 0;
            for (int i = 0, j = np - 1; i < np; j = i++) if ((ys[i] > yc) != (ys[j] > yc)) cr[k++] = xs[i] + (yc - ys[i]) / (ys[j] - ys[i]) * (xs[j] - xs[i]);
            Arrays.sort(cr, 0, k);
            for (int q = 0; q + 1 < k; q += 2) for (int x = Math.max(0, (int) Math.ceil(cr[q] - 0.5)); x <= Math.min(n - 1, (int) Math.floor(cr[q + 1] - 0.5)); x++) m[y * n + x] = true;
        }
    }
    /** Rozšíření masky o k buněk (okraje střech). */
    public static boolean[] dilate(boolean[] m, int n, int k) {
        for (int it = 0; it < k; it++) {
            boolean[] d = new boolean[n * n];
            for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) { int i = y * n + x; d[i] = m[i] || x > 0 && m[i - 1] || x < n - 1 && m[i + 1] || y > 0 && m[i - n] || y < n - 1 && m[i + n]; }
            m = d;
        }
        return m;
    }
}
