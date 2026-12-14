package cz.maros.phonemodule.vision;

import java.util.Random;

/**
 * Tuha transformace v rovine (otoceni + posun) z paru bodu: b = R(phi) * a + t. RANSAC (2 body) + nejmensi ctverce na inlierech.
 */
public final class Rigid2 {
    public double phi, tx, ty;            // phi v radianech, proti smeru hodin
    public int inliers;
    public double rms;
    public boolean[] mask;

    public double[] apply(double x, double y) { double c = Math.cos(phi), s = Math.sin(phi); return new double[] { c * x - s * y + tx, s * x + c * y + ty }; }

    /** Nejmensi ctverce (Kabsch 2D) na vybranych parech. */
    static boolean fit(double[] ax, double[] ay, double[] bx, double[] by, boolean[] use, Rigid2 out) {
        double max = 0, may = 0, mbx = 0, mby = 0; int n = 0;
        for (int i = 0; i < ax.length; i++) if (use == null || use[i]) { max += ax[i]; may += ay[i]; mbx += bx[i]; mby += by[i]; n++; }
        if (n < 2) return false;
        max /= n; may /= n; mbx /= n; mby /= n;
        double sxx = 0, sxy = 0;
        for (int i = 0; i < ax.length; i++) if (use == null || use[i]) {
            double px = ax[i] - max, py = ay[i] - may, qx = bx[i] - mbx, qy = by[i] - mby;
            sxx += px * qx + py * qy; sxy += px * qy - py * qx;
        }
        out.phi = Math.atan2(sxy, sxx);
        double c = Math.cos(out.phi), s = Math.sin(out.phi);
        out.tx = mbx - (c * max - s * may); out.ty = mby - (s * max + c * may);
        return true;
    }

    /** RANSAC: tol = max. odchylka inlieru [m], iters pokusu. Vraci null, kdyz je inlieru mene nez minIn. */
    public static Rigid2 ransac(double[] ax, double[] ay, double[] bx, double[] by, double tol, int iters, int minIn, Random rnd) {
        int n = ax.length;
        if (n < Math.max(2, minIn)) return null;
        Rigid2 best = null, m = new Rigid2();
        boolean[] two = new boolean[n];
        double tol2 = tol * tol;
        for (int it = 0; it < iters; it++) {
            int i = rnd.nextInt(n), j = rnd.nextInt(n);
            if (i == j) continue;
            double da = Math.hypot(ax[i] - ax[j], ay[i] - ay[j]), db = Math.hypot(bx[i] - bx[j], by[i] - by[j]);
            if (da < 0.02 || Math.abs(da - db) > 2 * tol) continue;                // tuha: vzdalenost se nemeni
            java.util.Arrays.fill(two, false); two[i] = true; two[j] = true;
            if (!fit(ax, ay, bx, by, two, m)) continue;
            int cnt = 0; double c = Math.cos(m.phi), s = Math.sin(m.phi);
            for (int k = 0; k < n; k++) { double ex = c * ax[k] - s * ay[k] + m.tx - bx[k], ey = s * ax[k] + c * ay[k] + m.ty - by[k]; if (ex * ex + ey * ey <= tol2) cnt++; }
            if (best == null || cnt > best.inliers) { if (best == null) best = new Rigid2(); best.phi = m.phi; best.tx = m.tx; best.ty = m.ty; best.inliers = cnt; }
        }
        if (best == null || best.inliers < minIn) return null;
        for (int round = 0; round < 2; round++) {                                 // zpresneni na inlierech
            boolean[] in = new boolean[n]; double c = Math.cos(best.phi), s = Math.sin(best.phi); int cnt = 0;
            for (int k = 0; k < n; k++) { double ex = c * ax[k] - s * ay[k] + best.tx - bx[k], ey = s * ax[k] + c * ay[k] + best.ty - by[k]; in[k] = ex * ex + ey * ey <= tol2; if (in[k]) cnt++; }
            if (cnt < minIn) return null;
            fit(ax, ay, bx, by, in, best); best.mask = in; best.inliers = cnt;
        }
        double c = Math.cos(best.phi), s = Math.sin(best.phi), se = 0; int cnt = 0;
        for (int k = 0; k < n; k++) if (best.mask[k]) { double ex = c * ax[k] - s * ay[k] + best.tx - bx[k], ey = s * ax[k] + c * ay[k] + best.ty - by[k]; se += ex * ex + ey * ey; cnt++; }
        best.rms = cnt > 0 ? Math.sqrt(se / cnt) : 0;
        return best;
    }
}
