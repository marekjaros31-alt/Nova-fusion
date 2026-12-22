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
    public double voxel = 0.04, maxM = 4.0, minM = 0.3;
    public int step = 6, hyps = 48, minWeight = 2;
    public double minBase = 0.06, maxBase = 0.6, maxAngle = 25, kfMove = 0.05, kfTurn = 4;
    public float minZncc = 0.80f, minUnique = 0.04f, minStd = 7f;

    public final Tsdf tsdf;
    static final class Frame { final int w, h; final int[] g, rgb; final double e, n, hdg; Frame(Img im, double e, double n, double h) { w = im.w; this.h = im.h; g = im.gray; rgb = im.rgb; this.e = e; this.n = n; hdg = h; } }
    final List<Frame> ring = new ArrayList<Frame>();
    public long frames, depthPx, triedPx, stereoMs;
    double le = Double.NaN, ln, lh;
    public float[] preview = new float[0]; long previewAt;

    public Model3d() { tsdf = new Tsdf((float) voxel, 20000); }

    public synchronized void reset() { tsdf.clear(); ring.clear(); frames = depthPx = triedPx = 0; le = Double.NaN; preview = new float[0]; }

    /** Nový snímek se známou polohou kamery (e, n, kurz); volá Vision, když odometrie / SLAM drží polohu. */
    public synchronized void add(Img im, CamModel cam, double e, double n, double hdg, long tMs) {
        if (!Double.isNaN(le) && Math.hypot(e - le, n - ln) < kfMove && Math.abs(VSlam.wrap180(hdg - lh)) < kfTurn) return;
        le = e; ln = n; lh = hdg; frames++;
        Frame cur = new Frame(im, e, n, hdg);
        // reference: snímky s dostatečnou základnou a podobným pohledem; nejlepší = největší základna do maxBase
        Frame r1 = null, r2 = null; double b1 = 0, b2 = 0;
        for (Frame f : ring) {
            if (f.w != cur.w || f.h != cur.h) continue;
            double b = Math.hypot(f.e - e, f.n - n), a = Math.abs(VSlam.wrap180(f.hdg - hdg));
            if (b < minBase || b > maxBase || a > maxAngle) continue;
            if (b > b1) { r2 = r1; b2 = b1; r1 = f; b1 = b; } else if (b > b2) { r2 = f; b2 = b; }
        }
        if (r1 != null) { long t0 = System.nanoTime(); stereo(cam, cur, r1, r2); stereoMs = (System.nanoTime() - t0) / 1000000; }
        ring.add(cur); if (ring.size() > 12) ring.remove(0);
        if (tMs - previewAt > 1500) { previewAt = tMs; preview = tsdf.surfacePoints(6000, minWeight); }
    }

    private static float bil(int[] g, int w, int h, double x, double y) {
        if (x < 0 || y < 0 || x >= w - 1 || y >= h - 1) return Float.NaN;
        int ix = (int) x, iy = (int) y; double fx = x - ix, fy = y - iy; int o = iy * w + ix;
        return (float) ((g[o] * (1 - fx) + g[o + 1] * fx) * (1 - fy) + (g[o + w] * (1 - fx) + g[o + w + 1] * fx) * fy);
    }

    static final int[] OFF = { -4, -2, 0, 2, 4 };

    /** Hloubka bodů mřížky snímku cur z referencí r1 (+ r2) a slití do TSDF. */
    void stereo(CamModel cam, Frame cur, Frame r1, Frame r2) {
        final int w = cur.w, h = cur.h, np = OFF.length * OFF.length;
        float[] a = new float[np], b = new float[np];
        double iMin = 1.0 / maxM, iMax = 1.0 / minM;
        double[] cost = new double[hyps];
        for (int v = 6; v < h - 6; v += step) for (int u = 6; u < w - 6; u += step) {
            // okolí v aktuálním snímku: textura
            double sa = 0, sa2 = 0; int k = 0;
            for (int dy : OFF) for (int dx : OFF) { float q = cur.g[(v + dy) * w + u + dx]; a[k++] = q; sa += q; sa2 += q * q; }
            double ma = sa / np, va = sa2 / np - ma * ma;
            if (va < minStd * minStd) continue;
            triedPx++;
            double[] wr = cam.worldRay(u, v, cur.e, cur.n, cur.hdg);
            int best = -1; double bc = -2;
            for (int i = 0; i < hyps; i++) {
                double z = 1.0 / (iMin + (iMax - iMin) * i / (hyps - 1.0));
                double E = wr[0] + wr[3] * z, N = wr[1] + wr[4] * z, U = wr[2] + wr[5] * z;
                double c1 = zncc(cam, r1, E, N, U, a, ma, va, b), c = c1;
                if (r2 != null) { double c2 = zncc(cam, r2, E, N, U, a, ma, va, b); c = Double.isNaN(c2) ? c1 : Double.isNaN(c1) ? c2 : (c1 + c2) / 2; }
                cost[i] = Double.isNaN(c) ? -2 : c;
                if (cost[i] > bc) { bc = cost[i]; best = i; }
            }
            if (best < 1 || best > hyps - 2 || bc < minZncc) continue;
            double second = -2; for (int i = 0; i < hyps; i++) if (Math.abs(i - best) > 2 && cost[i] > second) second = cost[i];
            if (bc - second < minUnique) continue;
            double c0 = cost[best - 1], c2 = cost[best + 1], den = c0 - 2 * bc + c2, off = Math.abs(den) > 1e-9 ? 0.5 * (c0 - c2) / den : 0;
            off = Math.max(-0.5, Math.min(0.5, off));
            double z = 1.0 / (iMin + (iMax - iMin) * (best + off) / (hyps - 1.0));
            if (z < minM || z > maxM) continue;
            float E = (float) (wr[0] + wr[3] * z), N = (float) (wr[1] + wr[4] * z), U = (float) (wr[2] + wr[5] * z);
            int rgb = cur.rgb != null ? cur.rgb[v * w + u] & 0xFFFFFF : -1;
            int wt = z < 1.5 ? 2 : 1;
            tsdf.integrate((float) wr[0], (float) wr[1], (float) wr[2], E, N, U, rgb, wt);
            depthPx++;
        }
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
        return String.format(Locale.US, "3D model: %d snímků, hloubka %d / %d bodů, %d bloků%s, stereo %d ms", frames, depthPx, triedPx, tsdf.blockCount(), tsdf.full() ? " (PAMĚŤ PLNÁ)" : "", stereoMs);
    }
}
