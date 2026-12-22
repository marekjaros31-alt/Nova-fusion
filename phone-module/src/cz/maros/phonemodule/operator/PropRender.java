package cz.maros.phonemodule.operator;

import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Path;

/**
 * Kresleni modelu nemovitosti na Canvas: vrcholy se promitnou, trojuhelniky (u rezu orezane rovinou cutZ) se kresli
 * od nejvzdalenejsiho (malirsky algoritmus) – podlahy patra jako prvni –, stinuji se podle Slunce, sklo je pruhledne.
 * Rez: co je nad cutZ (m modelu), se nekresli, steny se zariznou a hrana rezu se obtahne (pudorys).
 */
public final class PropRender {
    private float[] sx = new float[0], sy = new float[0], sz = new float[0];
    private boolean[] ok = new boolean[0];
    private float[] depth = new float[0];
    private int[] order = new int[0], pass = new int[0];
    private float[][] clip = new float[0][];                 // orezane polygony (az 4 body x, y, hloubka) nebo null
    private float[] cutSeg = new float[0];                    // usecky rezu na obrazovce
    private int nSeg;
    private final float[] pt = new float[3];
    public int drawn;
    public boolean cutLines = true;          // tmava hrana rezu (pudorys)
    public int edgeColor = 0;                // != 0: kreslit hrany tvaru (PropModel.edges) touto barvou
    public boolean smooth;                   // vyhlazene okraje ploch (tenky obrys stejnou barvou zakryje spary)

    /** Projekce bodu modelu (x, y, z v m modelu) na obrazovku. */
    public interface ModelProj { boolean proj(double x, double y, double z, float[] out); }

    /**
     * Projekce s orezanim blizkou rovinou (pohled zevnitr): cam = souradnice kamery {vpravo, nahoru, dopredu},
     * screen = promitnuti bodu kamery; trojuhelniky castecne za kamerou se orizi misto vynechani.
     */
    public interface ClipProj extends ModelProj {
        void cam(double x, double y, double z, double[] out);
        void screen(double r, double u, double f, float[] out);
        double near();
    }

    public void draw(Canvas c, Paint p, Path pth, PropModel m, ModelProj pr, double lx, double ly, double lz, double cutZ, float fade, boolean outline) {
        draw(c, p, pth, m, pr, lx, ly, lz, cutZ, Double.NaN, fade, outline);
    }

    /** floorZ = podlahy do teto vysky se kresli prvni (NaN = bez rozliseni). */
    public void draw(Canvas c, Paint p, Path pth, PropModel m, ModelProj pr, double lx, double ly, double lz, double cutZ, double floorZ, float fade, boolean outline) {
        int nv = m.v.length / 3, nt = m.tris();
        if (sx.length < nv) { sx = new float[nv]; sy = new float[nv]; sz = new float[nv]; ok = new boolean[nv]; }
        if (depth.length < nt) { depth = new float[nt]; order = new int[nt]; pass = new int[nt]; clip = new float[nt][]; }
        boolean cut = !Double.isNaN(cutZ);
        for (int i = 0; i < nv; i++) {
            ok[i] = pr.proj(m.v[i * 3], m.v[i * 3 + 1], m.v[i * 3 + 2], pt);
            sx[i] = pt[0]; sy[i] = pt[1]; sz[i] = pt[2];
        }
        int k = 0;
        nSeg = 0;
        for (int t = 0; t < nt; t++) {
            int a = t * 3, o = t * 9;
            clip[t] = null;
            float z0 = Math.min(m.v[o + 2], Math.min(m.v[o + 5], m.v[o + 8])), z1 = Math.max(m.v[o + 2], Math.max(m.v[o + 5], m.v[o + 8]));
            if (cut && z0 > cutZ) continue;
            if (pr instanceof ClipProj && (!ok[a] || !ok[a + 1] || !ok[a + 2])) {   // cast za kamerou: oriznout blizkou rovinou
                float[] poly = nearClip(m.v, o, (ClipProj) pr, cut ? cutZ : Double.NaN);
                if (poly == null) continue;
                clip[t] = poly;
                float dsum = 0; int n = poly.length / 3;
                for (int q = 0; q < n; q++) dsum += poly[q * 3 + 2];
                depth[t] = dsum / n * 3;
            } else if (cut && z1 > cutZ) {                                   // oriznout rovinou z = cutZ
                float[] poly = clipTri(m.v, o, cutZ, pr);
                if (poly == null) continue;
                clip[t] = poly;
                float dsum = 0; int n = poly.length / 3;
                for (int q = 0; q < n; q++) dsum += poly[q * 3 + 2];
                depth[t] = dsum / n * 3;
            } else {
                if (!ok[a] || !ok[a + 1] || !ok[a + 2]) continue;
                depth[t] = sz[a] + sz[a + 1] + sz[a + 2];
            }
            double ux = m.v[o + 3] - m.v[o], uy = m.v[o + 4] - m.v[o + 1], wx = m.v[o + 6] - m.v[o], wy = m.v[o + 7] - m.v[o + 1];
            double nz = ux * wy - uy * wx;
            pass[t] = !Double.isNaN(floorZ) && z1 <= floorZ + 0.3 && z1 - z0 < 0.05 && nz > 0 ? 0 : 1;
            order[k++] = t;
        }
        sort(order, depth, pass, k);
        p.setStyle(Paint.Style.FILL);
        p.setAntiAlias(false);
        int alpha = (int) (255 * Math.max(0, Math.min(1, fade)));
        for (int q = k - 1; q >= 0; q--) {
            int t = order[q], a = t * 3, o = t * 9;
            double ux = m.v[o + 3] - m.v[o], uy = m.v[o + 4] - m.v[o + 1], uz = m.v[o + 5] - m.v[o + 2], wx = m.v[o + 6] - m.v[o], wy = m.v[o + 7] - m.v[o + 1], wz = m.v[o + 8] - m.v[o + 2];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, nl = Math.sqrt(nx * nx + ny * ny + nz * nz);
            double sh = nl < 1e-12 ? 0.8 : 0.62 + 0.45 * Math.abs((nx * lx + ny * ly + nz * lz) / nl);
            int col = Model3D.shade(m.col[t], sh);
            int al = alpha;
            if (m.kind.length > t && m.kind[t] == PropModel.K_GLASS) al = Math.min(al, 0x22);
            p.setColor((col & 0x00FFFFFF) | (al << 24));
            pth.reset();
            float[] cp = clip[t];
            if (cp != null) { pth.moveTo(cp[0], cp[1]); for (int i = 1; i < cp.length / 3; i++) pth.lineTo(cp[i * 3], cp[i * 3 + 1]); }
            else { pth.moveTo(sx[a], sy[a]); pth.lineTo(sx[a + 1], sy[a + 1]); pth.lineTo(sx[a + 2], sy[a + 2]); }
            pth.close();
            if (smooth && al == 255) {
                p.setAntiAlias(true); p.setStyle(Paint.Style.FILL_AND_STROKE); p.setStrokeWidth(0.9f);
                c.drawPath(pth, p);
                p.setStyle(Paint.Style.FILL); p.setAntiAlias(false);
            } else c.drawPath(pth, p);
            if (edgeColor != 0 && cp == null && m.edges != null && m.edges[t] != 0) {
                int fe = m.edges[t];
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.3f); p.setColor(edgeColor);
                if ((fe & 1) != 0) c.drawLine(sx[a], sy[a], sx[a + 1], sy[a + 1], p);
                if ((fe & 2) != 0) c.drawLine(sx[a + 1], sy[a + 1], sx[a + 2], sy[a + 2], p);
                if ((fe & 4) != 0) c.drawLine(sx[a + 2], sy[a + 2], sx[a], sy[a], p);
                p.setStyle(Paint.Style.FILL);
            }
            if (outline && cp == null && pass[t] == 1) { p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(Math.min(al, 0x30) << 24); c.drawPath(pth, p); p.setStyle(Paint.Style.FILL); }
        }
        // hrana rezu: tmava cara (vypada jako pudorys sten)
        if (nSeg > 0 && cutLines) {
            p.setAntiAlias(true);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2.2f); p.setColor(0xE0263238);
            for (int i = 0; i < nSeg; i++) c.drawLine(cutSeg[i * 4], cutSeg[i * 4 + 1], cutSeg[i * 4 + 2], cutSeg[i * 4 + 3], p);
            p.setStyle(Paint.Style.FILL);
        }
        p.setAntiAlias(true);
        drawn = k;
    }

    private final double[] cq = new double[3];

    /** Trojuhelnik orezany blizkou rovinou kamery (a pripadne rezem z <= cut): body {x, y, hloubka}. */
    private float[] nearClip(float[] v, int o, ClipProj pr, double cut) {
        double nr = pr.near();
        double[][] in = new double[3][];
        for (int i = 0; i < 3; i++) {
            double z = v[o + i * 3 + 2];
            if (!Double.isNaN(cut) && z > cut) z = cut;                       // (rez u techto trojuhelniku jen zjednodusene)
            pr.cam(v[o + i * 3], v[o + i * 3 + 1], z, cq);
            in[i] = new double[] { cq[0], cq[1], cq[2] };
        }
        double[][] out = new double[4][];
        int n = 0;
        for (int i = 0; i < 3; i++) {
            double[] a = in[i], b = in[(i + 1) % 3];
            boolean ia = a[2] >= nr, ib = b[2] >= nr;
            if (ia) out[n++] = a;
            if (ia != ib && n < 4) {
                double t = (nr - a[2]) / (b[2] - a[2]);
                out[n++] = new double[] { a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, nr };
            }
        }
        if (n < 3) return null;
        float[] r = new float[n * 3];
        for (int i = 0; i < n; i++) { pr.screen(out[i][0], out[i][1], out[i][2], pt); r[i * 3] = pt[0]; r[i * 3 + 1] = pt[1]; r[i * 3 + 2] = pt[2]; }
        return r;
    }

    /** Trojuhelnik oriznuty na z <= cut: body {x, y, hloubka}… na obrazovce; usecka rezu se ulozi. */
    private float[] clipTri(float[] v, int o, double cut, ModelProj pr) {
        double[][] in = { { v[o], v[o + 1], v[o + 2] }, { v[o + 3], v[o + 4], v[o + 5] }, { v[o + 6], v[o + 7], v[o + 8] } };
        double[][] out = new double[4][];
        int n = 0;
        double[] s0 = null, s1 = null;
        for (int i = 0; i < 3; i++) {
            double[] a = in[i], b = in[(i + 1) % 3];
            boolean ia = a[2] <= cut, ib = b[2] <= cut;
            if (ia) out[n++] = a;
            if (ia != ib) {
                double t = (cut - a[2]) / (b[2] - a[2]);
                double[] x = { a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, cut };
                if (n < 4) out[n++] = x;
                if (s0 == null) s0 = x; else s1 = x;
            }
        }
        if (n < 3) return null;
        float[] r = new float[n * 3];
        for (int i = 0; i < n; i++) { if (!pr.proj(out[i][0], out[i][1], out[i][2], pt)) return null; r[i * 3] = pt[0]; r[i * 3 + 1] = pt[1]; r[i * 3 + 2] = pt[2]; }
        if (s0 != null && s1 != null) {
            float[] q = new float[3];
            if (pr.proj(s0[0], s0[1], s0[2], pt) && pr.proj(s1[0], s1[1], s1[2], q)) {
                if (cutSeg.length < (nSeg + 1) * 4) cutSeg = java.util.Arrays.copyOf(cutSeg, Math.max(64, cutSeg.length * 2));
                cutSeg[nSeg * 4] = pt[0]; cutSeg[nSeg * 4 + 1] = pt[1]; cutSeg[nSeg * 4 + 2] = q[0]; cutSeg[nSeg * 4 + 3] = q[1]; nSeg++;
            }
        }
        return r;
    }

    private long[] sk = new long[0];

    /**
     * Razeni bez objektu: klic = (pruchod, hloubka, index) v jednom long – podlahy (pruchod 0) se kresli prvni,
     * jinak od nejvzdalenejsiho.
     */
    private void sort(int[] idx, float[] key, int[] pass, int n) {
        if (n < 2) return;
        if (sk.length < n) sk = new long[n];
        for (int i = 0; i < n; i++) {
            int t = idx[i];
            int fb = Float.floatToIntBits(key[t]);
            long dk = (fb >= 0 ? fb ^ 0x80000000 : ~fb) & 0xFFFFFFFFL;            // poradi floatu i se zapornymi jako bez znamenka
            sk[i] = ((long) (1 - pass[t]) << 62) | ((dk >>> 10) << 40) | t;       // 22 bitu hloubky, 40 bitu indexu
        }
        java.util.Arrays.sort(sk, 0, n);
        for (int i = 0; i < n; i++) idx[i] = (int) (sk[i] & 0xFFFFFFFFFFL);
    }
}
