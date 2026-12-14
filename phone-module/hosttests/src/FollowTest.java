import cz.maros.phonemodule.vision.Avoid;
import cz.maros.phonemodule.vision.Follow;
import java.util.Random;

/** Sledovani cile podvozkem: drzeni odstupu, objizdeni prekazky lidarem, znovunalezeni ztraceneho cile. */
public class FollowTest {
    static boolean fail;
    static void check(boolean ok, String m) { System.out.println((ok ? "ok   " : "FAIL ") + m); if (!ok) fail = true; }

    // prekazky: obdelniky {x0, y0, x1, y1} (x vychod, y sever)
    static double[][] boxes;
    static boolean inBox(double x, double y) { for (double[] b : boxes) if (x >= b[0] && x <= b[2] && y >= b[1] && y <= b[3]) return true; return false; }
    static double clearance(double x, double y) {
        double best = 9;
        for (double[] b : boxes) { double dx = Math.max(Math.max(b[0] - x, 0), x - b[2]), dy = Math.max(Math.max(b[1] - y, 0), y - b[3]); best = Math.min(best, Math.hypot(dx, dy)); }
        return best;
    }
    static boolean lineFree(double ax, double ay, double bx, double by) {
        double L = Math.hypot(bx - ax, by - ay);
        for (double t = 0; t <= L; t += 0.03) if (inBox(ax + (bx - ax) * t / L, ay + (by - ay) * t / L)) return false;
        return true;
    }

    static double[] run(double[][] bx, double[][] tgtPath, double tx0, double ty0, int steps, long seed, double[] teleport) {
        boxes = bx; Random r = new Random(seed);
        Follow f = new Follow(); f.avoid.radius = 0.18; f.start();
        double x = 0, y = 0, th = 0, e = 0, n = 0, h = 0;   // odometrie = skutecnost (s malym sumem)
        double tx = tx0, ty = ty0; int ti = 0;
        float[] lf = new float[360], lr = new float[360];
        double sumErr = 0; int nErr = 0; double minClr = 9; int visible = 0; boolean reacq = false;
        for (int k = 0; k < steps; k++) {
            // cil se pohybuje po trase 0,3 m/s
            if (tgtPath != null && ti < tgtPath.length) { double dx = tgtPath[ti][0] - tx, dy = tgtPath[ti][1] - ty, d = Math.hypot(dx, dy); if (d < 0.05) ti++; else { tx += dx / d * 0.03; ty += dy / d * 0.03; } }
            if (teleport != null && k == (int) teleport[2]) { tx = teleport[0]; ty = teleport[1]; }
            // mereni kamerou: zorne pole +-31 st, do 6 m, primy vyhled
            double hr = Math.toRadians(th), s = Math.sin(hr), c = Math.cos(hr), dE = tx - x, dN = ty - y;
            double F = dE * s + dN * c, R = dE * c - dN * s;
            boolean vis = F > 0.3 && Math.abs(Math.toDegrees(Math.atan2(R, F))) < 31 && Math.hypot(F, R) < 6 && lineFree(x, y, tx, ty);
            double[] meas = vis ? new double[] { F * (1 + r.nextGaussian() * 0.03), -R + r.nextGaussian() * 0.02 } : null;
            if (vis) visible++;
            // lidar
            int ln = 0;
            for (int i = 0; i < 360; i += 2) {
                double a = Math.toRadians(th + i), ddx = Math.sin(a), ddy = Math.cos(a);
                for (double d = 0.05; d < 6; d += 0.02) if (inBox(x + ddx * d, y + ddy * d)) { lf[ln] = (float) (d * Math.cos(Math.toRadians(i))); lr[ln] = (float) (d * Math.sin(Math.toRadians(i))); ln++; break; }
            }
            f.update(k * 100L, meas, new double[] { e, n, h }, lf, lr, ln);
            if (f.state == Follow.FOLLOW && k > 0 && teleport != null && k > teleport[2]) reacq = true;
            // podvozek s IMU: kurz th + hdgErr, vykon pow
            double err = f.hdgErr, v, w;
            if (f.pow == 0 || Math.abs(err) > 20) { v = 0; w = Math.abs(err) < 2 ? 0 : Math.signum(err) * Math.min(90, Math.max(25, Math.abs(err) * 3)); }
            else { v = f.pow * 0.8; w = Math.max(-60, Math.min(60, err * 3)); }
            th += w * 0.1; hr = Math.toRadians(th);
            double nx = x + v * 0.1 * Math.sin(hr), ny = y + v * 0.1 * Math.cos(hr);
            if (clearance(nx, ny) > 0.17) { x = nx; y = ny; }
            e = x; n = y; h = th;
            minClr = Math.min(minClr, clearance(x, y));
            if (vis && k > 50) { sumErr += Math.abs(Math.hypot(tx - x, ty - y) - f.followDist); nErr++; }
        }
        return new double[] { nErr == 0 ? 9 : sumErr / nErr, minClr, reacq ? 1 : 0, f.state, Math.hypot(tx - x, ty - y), f.reacquired };
    }

    public static void main(String[] a) {
        // 1) cil jde rovne, pak zatoci; bez prekazek: drzi odstup 1 m
        double[] r1 = run(new double[0][], new double[][] { { 0, 8 }, { 4, 10 } }, 0, 1.5, 500, 1, null);
        check(r1[0] < 0.5 && r1[4] < 1.6, String.format("drzi odstup od cile: prumerna chyba %.2f m, na konci %.2f m", r1[0], r1[4]));
        // 2) mezi robotem a cilem krabice: objede ji lidarem a nenaboura
        double[] r2 = run(new double[][] { { 0.04, 1.6, 0.6, 2.0 } }, new double[][] { { 0, 6 } }, 0, 3.0, 600, 2, null);
        check(r2[1] > 0.17 && r2[4] < 2.0, String.format("objede prekazku: nejmensi odstup %.2f m, k cili na konci %.2f m", r2[1], r2[4]));
        // 3) cil se presune za robota (mimo zorne pole): hleda a najde ho
        double[] r3 = run(new double[0][], null, 0, 1.5, 400, 3, new double[] { -1.2, -0.8, 100 });
        check(r3[2] == 1 && r3[5] >= 1, String.format("ztraceny cil znovu nalezen (%d x), na konci %.2f m", (int) r3[5], r3[4]));
        // 4) cil zmizi uplne: po otoceni 360 st to vzda
        double[] r4 = run(new double[0][], null, 0, 1.5, 400, 4, new double[] { 50, 50, 60 });
        check(r4[3] == Follow.LOST, "cil neni nikde: po otoceni dokola konci (LOST)");
        // 5) Avoid: volno rovne, zablokovano rovne -> uhne
        Avoid av = new Avoid(); float[] f = { 0.6f, 0.6f, 0.6f }, r = { -0.05f, 0f, 0.05f };
        double ch = av.choose(0, 2, f, r, 3);
        check(!av.blocked && Math.abs(ch) >= 20, String.format("prekazka primo vpredu: uhne o %.0f st", ch));
        if (fail) System.exit(1);
        System.out.println("SLEDOVANI OK");
    }
}
