package cz.maros.phonemodule.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 3D model z obrazu kamery robota / dronu (algoritmus z VoxelMap 1.7, upravený pro jednu kameru bez ARCore):
 *  1. HLOUBKA: VoxelMap bere hloubku z ARCore Depth API. Kamera robota hloubku nemá, takže se počítá z pohybu (stereo z pohybu):
 *     pro body mřížky obrazu se zkoušejí vzdálenosti 0,3-maxM (inverzní hloubka), bod se promítne do 1-2 starších snímků se známou polohou
 *     (odometrie / SLAM panelu Vize, výška a sklon kamery z CamModel) a porovnají se okolí pixelů (ZNCC). Bere se jen jednoznačné
 *     a dostatečně texturované maximum, zpřesněné parabolou.
 *  2. TSDF: spolehlivé hloubky se slévají do objemu se vzdáleností od povrchu (kostky 4 cm v blocích 8×8×8, Tsdf).
 *  3. SÍŤ: Surface Nets, odstranění malých odletků, Taubinovo vyhlazení; export glTF (GLB) a PLY jako prostor.glb ve VoxelMap.
 * Čistá Java (host test VisionTest: syntetická místnost).
 */
public final class Model3d {
    public double voxel = 0.04, maxM = 3.0, minM = 0.3;
    public int step = 6, hyps = 48, minWeight = 3;
    public boolean carve = true;
    public boolean refine = true;                        // doladění relativního sklonu a kurzu referencí z obrazu (kolébání robota, chyba odometrie)
    public double lastFixP, lastFixY;                         // volný prostor mezi kamerou a povrchem maže chybné kostky
    public double minBase = 0.06, maxBase = 0.6, maxAngle = 25, kfMove = 0.05, kfTurn = 4;
    public float minZncc = 0.80f, minUnique = 0.04f, minStd = 7f;

    public final Tsdf tsdf;
    static final class Frame { final int w, h; final int[] g, rgb; final double e, n, hdg; final CamModel cam;
        Frame(Img im, CamModel c, double e, double n, double h) { w = im.w; this.h = im.h; g = im.gray; rgb = im.rgb; this.e = e; this.n = n; hdg = h; cam = c; }
        Frame(int w, int h, int[] g, int[] rgb, CamModel c, double e, double n, double hd) { this.w = w; this.h = h; this.g = g; this.rgb = rgb; this.e = e; this.n = n; hdg = hd; cam = c; } }
    final List<Frame> ring = new ArrayList<Frame>();
    public long frames, depthPx, triedPx, stereoMs, rejected, carved;
    double le = Double.NaN, ln, lh, cur0e, cur0n;
    public float[] preview = new float[0]; long previewAt;

    public Model3d() { tsdf = new Tsdf((float) voxel, 20000); }

    public synchronized void reset() { tsdf.clear(); ring.clear(); frames = depthPx = triedPx = rejected = carved = 0; le = Double.NaN; preview = new float[0]; live = null; liveAt = 0; }

    /** Síť pro živé zobrazení v obraze (obnovuje se po ~3 s ve vlákně modelu). */
    public volatile Tsdf.Mesh live; long liveAt;

    /** Nový snímek se známou polohou kamery (e, n, kurz); volá Vision, když odometrie / SLAM drží polohu. */
    public synchronized void add(Img im, CamModel cam, double e, double n, double hdg, long tMs) {
        if (!Double.isNaN(le) && Math.hypot(e - le, n - ln) < kfMove && Math.abs(VSlam.wrap180(hdg - lh)) < kfTurn) return;
        le = e; ln = n; lh = hdg; frames++;
        Frame cur = new Frame(im, cam, e, n, hdg); cur0e = e; cur0n = n;
        // reference: až 3 snímky s dostatečnou základnou a podobným pohledem, s co nejrůznějšími základnami (nezávislé kontroly hloubky)
        List<Frame> refs = new ArrayList<Frame>();
        for (Frame f : ring) {
            if (f.w != cur.w || f.h != cur.h) continue;
            double b = Math.hypot(f.e - e, f.n - n), a = Math.abs(VSlam.wrap180(f.hdg - hdg));
            if (b < minBase || b > maxBase || a > maxAngle) continue;
            refs.add(f);
        }
        java.util.Collections.sort(refs, new java.util.Comparator<Frame>() { public int compare(Frame x, Frame y) {
            return Double.compare(Math.hypot(y.e - cur0e, y.n - cur0n), Math.hypot(x.e - cur0e, x.n - cur0n)); } });
        while (refs.size() > 3) refs.remove(refs.size() / 2);            // nejdelší, nejkratší a prostřední základna
        if (!refs.isEmpty()) {
            long t0 = System.nanoTime();
            List<Frame> fixed = new ArrayList<Frame>();
            for (Frame rf : refs) fixed.add(refine ? refine(cur, rf) : rf);   // doladit sklon a kurz reference proti aktuálnímu snímku (kolébání, chyba kurzu)
            stereo(cur, fixed); stereoMs = (System.nanoTime() - t0) / 1000000;
        }
        ring.add(cur); if (ring.size() > 14) ring.remove(0);
        if (tMs - previewAt > 1500) { previewAt = tMs; preview = tsdf.surfacePoints(6000, minWeight); }
        if (tMs - liveAt > 3000) { liveAt = tMs; Tsdf.Mesh m = tsdf.extract(minWeight); live = Tsdf.dropSmall(m, 30); }
    }

    private static float bil(int[] g, int w, int h, double x, double y) {
        if (x < 0 || y < 0 || x >= w - 1 || y >= h - 1) return Float.NaN;
        int ix = (int) x, iy = (int) y; double fx = x - ix, fy = y - iy; int o = iy * w + ix;
        return (float) ((g[o] * (1 - fx) + g[o + 1] * fx) * (1 - fy) + (g[o + w] * (1 - fx) + g[o + w + 1] * fx) * fy);
    }

    static final int[] OFF = { -4, -2, 0, 2, 4 };

    /** Hloubka bodů mřížky snímku cur: každá reference zvlášť (ZNCC přes inverzní hloubku), bod se vezme jen, když se aspoň dvě
     *  reference shodnou (rozdíl do 2 kroků hypotézy); s jedinou referencí jen velmi jednoznačný. Pak TSDF a vyřezání volného prostoru. */
    void stereo(Frame cur, List<Frame> refs) {
        final CamModel cam = cur.cam;
        final int w = cur.w, h = cur.h, np = OFF.length * OFF.length, nr = refs.size();
        float[] a = new float[np], b = new float[np];
        double iMin = 1.0 / maxM, iMax = 1.0 / minM;
        double[][] cost = new double[nr][hyps];
        double[] bestI = new double[nr], bestC = new double[nr];
        for (int v = 6; v < h - 6; v += step) for (int u = 6; u < w - 6; u += step) {
            double sa = 0, sa2 = 0; int k = 0;
            for (int dy : OFF) for (int dx : OFF) { float q = cur.g[(v + dy) * w + u + dx]; a[k++] = q; sa += q; sa2 += q * q; }
            double ma = sa / np, va = sa2 / np - ma * ma;
            if (va < minStd * minStd) continue;
            triedPx++;
            double[] wr = cam.worldRay(u, v, cur.e, cur.n, cur.hdg);
            int good = 0;
            for (int r = 0; r < nr; r++) {
                Frame rf = refs.get(r); int best = -1; double bc = -2;
                for (int i = 0; i < hyps; i++) {
                    double z = 1.0 / (iMin + (iMax - iMin) * i / (hyps - 1.0));
                    double c = zncc(rf.cam, rf, wr[0] + wr[3] * z, wr[1] + wr[4] * z, wr[2] + wr[5] * z, a, ma, va, b);
                    cost[r][i] = Double.isNaN(c) ? -2 : c;
                    if (cost[r][i] > bc) { bc = cost[r][i]; best = i; }
                }
                bestI[r] = Double.NaN;
                if (best < 1 || best > hyps - 2 || bc < minZncc) continue;
                double second = -2; for (int i = 0; i < hyps; i++) if (Math.abs(i - best) > 2 && cost[r][i] > second) second = cost[r][i];
                if (bc - second < minUnique) continue;
                double c0 = cost[r][best - 1], c2 = cost[r][best + 1], den = c0 - 2 * bc + c2, off = Math.abs(den) > 1e-9 ? 0.5 * (c0 - c2) / den : 0;
                bestI[r] = best + Math.max(-0.5, Math.min(0.5, off)); bestC[r] = bc; good++;
            }
            // shoda referencí
            double sumI = 0; int agree = 0;
            if (nr == 1) { if (good == 1 && bestC[0] >= 0.9) { sumI = bestI[0]; agree = 1; } }
            else {
                int bestN = 0; double bestSum = 0;
                for (int r = 0; r < nr; r++) {
                    if (Double.isNaN(bestI[r])) continue;
                    int cnt = 0; double sm = 0;
                    for (int q = 0; q < nr; q++) if (!Double.isNaN(bestI[q]) && Math.abs(bestI[q] - bestI[r]) <= 2) { cnt++; sm += bestI[q]; }
                    if (cnt > bestN) { bestN = cnt; bestSum = sm; }
                }
                if (bestN >= 2) { agree = bestN; sumI = bestSum; }
            }
            if (agree == 0) { if (good > 0) rejected++; continue; }
            double z = 1.0 / (iMin + (iMax - iMin) * (sumI / agree) / (hyps - 1.0));
            if (z < minM || z > maxM) continue;
            float E = (float) (wr[0] + wr[3] * z), N = (float) (wr[1] + wr[4] * z), U = (float) (wr[2] + wr[5] * z);
            int rgb = cur.rgb != null ? cur.rgb[v * w + u] & 0xFFFFFF : -1;
            int wt = (z < 1.5 ? 2 : 1) + (agree >= 3 ? 1 : 0);
            if (carve) carved += tsdf.carve((float) wr[0], (float) wr[1], (float) wr[2], E, N, U);
            tsdf.integrate((float) wr[0], (float) wr[1], (float) wr[2], E, N, U, rgb, wt);
            depthPx++;
        }
    }

    /** Reference s doladěným sklonem a kurzem: hledání Δsklon, Δkurz (hrubě 0,5°, jemně 0,15°), které maximalizuje součet nejlepší ZNCC
     *  přes hloubku pro ~70 nejtexturovanějších bodů. Kurz se opravuje v poloze snímku, sklon v kopii modelu kamery. */
    Frame refine(Frame cur, Frame rf) {
        final int w = cur.w, h = cur.h, np = OFF.length * OFF.length;
        // vzorek bodů s nejvyšší texturou
        int[] su = new int[400], sv = new int[400]; double[] sva = new double[400]; int ns = 0;
        for (int v = 10; v < h - 10 && ns < 400; v += 12) for (int u = 10; u < w - 10 && ns < 400; u += 12) {
            double sa = 0, sa2 = 0; for (int dy : OFF) for (int dx : OFF) { float q = cur.g[(v + dy) * w + u + dx]; sa += q; sa2 += q * q; }
            double va = sa2 / np - (sa / np) * (sa / np); if (va < minStd * minStd * 2) continue;
            su[ns] = u; sv[ns] = v; sva[ns] = va; ns++;
        }
        if (ns < 15) return rf;
        Integer[] ord = new Integer[ns]; for (int i = 0; i < ns; i++) ord[i] = i;
        final double[] fva = sva; java.util.Arrays.sort(ord, new java.util.Comparator<Integer>() { public int compare(Integer x, Integer y) { return Double.compare(fva[y], fva[x]); } });
        int m = Math.min(70, ns);
        float[][] pa = new float[m][np]; double[] ma = new double[m], va = new double[m]; double[][] wr = new double[m][];
        for (int j = 0; j < m; j++) { int i = ord[j], k = 0; double sa = 0, sa2 = 0;
            for (int dy : OFF) for (int dx : OFF) { float q = cur.g[(sv[i] + dy) * w + su[i] + dx]; pa[j][k++] = q; sa += q; sa2 += q * q; }
            ma[j] = sa / np; va[j] = sa2 / np - ma[j] * ma[j]; wr[j] = cur.cam.worldRay(su[i], sv[i], cur.e, cur.n, cur.hdg); }
        double bp = 0, by = 0, bs = score(rf, 0, 0, pa, ma, va, wr, m);
        double[][] stages = { { 0.5, 3 }, { 0.15, 2 } };
        for (double[] stg : stages) {
            double cp = bp, cy = by;
            for (int a = -(int) stg[1]; a <= stg[1]; a++) for (int b = -(int) stg[1]; b <= stg[1]; b++) {
                double p = cp + a * stg[0], y = cy + b * stg[0]; if (a == 0 && b == 0) continue;
                double sc = score(rf, p, y, pa, ma, va, wr, m);
                if (sc > bs) { bs = sc; bp = p; by = y; }
            }
        }
        double s0 = score(rf, 0, 0, pa, ma, va, wr, m);
        if (bs < s0 * 1.03 + 0.5) { lastFixP = lastFixY = 0; return rf; }      // zlepšení pod 3 %: šum, nechat polohu z odometrie
        lastFixP = bp; lastFixY = by;
        if (bp == 0 && by == 0) return rf;
        return shifted(rf, bp, by);
    }
    private static Frame shifted(Frame rf, double dp, double dy) {
        CamModel c = new CamModel(); CamModel o = rf.cam;
        c.hfovDeg = o.hfovDeg; c.heightM = o.heightM; c.pitchDeg = o.pitchDeg + dp; c.yawDeg = o.yawDeg; c.rollDeg = o.rollDeg; c.set(o.w, o.h);
        return new Frame(rf.w, rf.h, rf.g, rf.rgb, c, rf.e, rf.n, rf.hdg + dy);
    }
    private double score(Frame rf, double dp, double dy, float[][] pa, double[] ma, double[] va, double[][] wr, int m) {
        Frame t = dp == 0 && dy == 0 ? rf : new Frame(rf.w, rf.h, rf.g, rf.rgb, cam(rf.cam, dp), rf.e, rf.n, rf.hdg + dy);
        double iMin = 1.0 / maxM, iMax = 1.0 / minM, sum = 0; float[] b = new float[OFF.length * OFF.length];
        for (int j = 0; j < m; j++) {
            double best = -1;
            for (int i = 0; i < hyps; i += 2) {
                double z = 1.0 / (iMin + (iMax - iMin) * i / (hyps - 1.0));
                double c = zncc(t.cam, t, wr[j][0] + wr[j][3] * z, wr[j][1] + wr[j][4] * z, wr[j][2] + wr[j][5] * z, pa[j], ma[j], va[j], b);
                if (!Double.isNaN(c) && c > best) best = c;
            }
            sum += Math.max(0, best);
        }
        return sum;
    }
    private static CamModel cam(CamModel o, double dp) {
        CamModel c = new CamModel(); c.hfovDeg = o.hfovDeg; c.heightM = o.heightM; c.pitchDeg = o.pitchDeg + dp; c.yawDeg = o.yawDeg; c.rollDeg = o.rollDeg; c.set(o.w, o.h); return c;
    }

    private static double zncc(CamModel cam, Frame r, double E, double N, double U, float[] a, double ma, double va, float[] b) {
        double[] p = cam.projectWorld(E, N, U, r.e, r.n, r.hdg);
        if (p == null) return Double.NaN;
        double sb = 0, sb2 = 0, sab = 0; int k = 0;
        for (int dy : OFF) for (int dx : OFF) {
            float q = bil(r.g, r.w, r.h, p[0] + dx, p[1] + dy);
            if (Float.isNaN(q)) return Double.NaN;
            b[k] = q; sb += q; sb2 += q * q; sab += a[k] * q; k++;
        }
        double mb = sb / k, vb = sb2 / k - mb * mb;
        if (vb < 1) return -1;
        return (sab / k - ma * mb) / Math.sqrt(va * vb);
    }

    /** Výsledná síť: Surface Nets, bez odletků, vyhlazená. */
    public synchronized Tsdf.Mesh mesh() { Tsdf.Mesh m = tsdf.extract(minWeight); m = Tsdf.dropSmall(m, 40); return Tsdf.smooth(m, 2); }

    public synchronized String summary() {
        return String.format(Locale.US, "3D model: %d snímků, hloubka %d / %d bodů (neshoda %d, vyřezáno %d), %d bloků%s, stereo %d ms", frames, depthPx, triedPx, rejected, carved, tsdf.blockCount(), tsdf.full() ? " (PAMĚŤ PLNÁ)" : "", stereoMs);
    }
}
