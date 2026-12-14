package cz.maros.phonemodule;

import java.util.Random;

/**
 * Fuze lidaroveho SLAM s vizualni odometrii: dlouha hladka chodba (30 x 1,6 m), lidar dosah 6 m – konce chodby nevidi,
 * podel chodby lidar nic nerozlisi. Robot jede s rozjezdy a zastavenimi. Bez fuze se poloha podel chodby ztraci,
 * s odometrii z kamery (chyba meritka 5 %, sum) ma drzet.
 */
public class FuseTest {
    static final double L = 30, Wd = 1.6;

    static double ray(double x, double y, double dx, double dy) {
        double best = 1e9;
        double[][] s = { { 0, 0, L, 0 }, { 0, Wd, L, Wd }, { 0, 0, 0, Wd }, { L, 0, L, Wd } };
        for (double[] q : s) {
            double ex = q[2] - q[0], ey = q[3] - q[1], den = dx * ey - dy * ex;
            if (Math.abs(den) < 1e-12) continue;
            double t = ((q[0] - x) * ey - (q[1] - y) * ex) / den, u = ((q[0] - x) * dy - (q[1] - y) * dx) / den;
            if (t > 0 && u >= 0 && u <= 1) best = Math.min(best, t);
        }
        return best;
    }

    /** {chyba na konci, max chyba} podel chodby [m]. */
    static double[] run(boolean fuse, long seed) {
        Random r = new Random(seed);
        SlamCore c = new SlamCore(); c.sigma = 0.20; c.fuse = fuse;
        double x = 1.0, y = 0.8, th = 90;                         // jede na vychod (azimut 90)
        double ox = x, oy = y, maxE = 0, t = 0, gyroSum = 0, lastG = Double.NaN;
        double dt = 0.1;
        int step = 0;
        while (x < L - 2 && step < 3000) {
            step++; t += dt;
            double v = (step / 40) % 3 == 2 ? 0 : 0.15 + 0.35 * Math.abs(Math.sin(t * 0.4));   // rozjezdy a zastaveni
            double w = r.nextGaussian() * 2;
            double px0 = x, py0 = y, th0 = th;
            th += w * dt; double a = Math.toRadians(th);
            x += v * dt * Math.sin(a); y += v * dt * Math.cos(a);
            if (y < 0.4) th += 1; if (y > 1.2) th -= 1;
            int[] mm = new int[360];
            for (int i = 0; i < 360; i++) {
                double b = Math.toRadians(th + i), d = ray(x, y, Math.sin(b), Math.cos(b));
                mm[i] = d > 6 ? 0 : (int) Math.round((d + r.nextGaussian() * 0.015) * 1000);
            }
            gyroSum += (th - th0) * 1.02 + r.nextGaussian() * 0.1;
            double gd = Double.isNaN(lastG) ? Double.NaN : gyroSum - lastG; lastG = gyroSum;
            // odometrie z kamery: posun v souradnicich robota s chybou meritka 5 % a sumem
            double dE = x - px0, dN = y - py0, h0 = Math.toRadians(th0);
            double dF = (dE * Math.sin(h0) + dN * Math.cos(h0)) * 1.05 + r.nextGaussian() * 0.003, dR = (dE * Math.cos(h0) - dN * Math.sin(h0)) + r.nextGaussian() * 0.003;
            double[] odo = { dF, dR, (th - th0) + r.nextGaussian() * 0.2 };
            c.process(mm, Double.NaN, gd, dt, odo);
            double err = Math.abs((c.px + ox) - x);              // SLAM zacina v 0,0 s kurzem 0 -> otoceni o 90 st: x SLAM = y? (kurz startu = 0)
            // SLAM ma pocatek ve startu a kurz startu 0 (sever): pohyb na "sever" v SLAM = vychod ve svete
            err = Math.abs(c.py - (x - ox));
            maxE = Math.max(maxE, err);
        }
        return new double[] { Math.abs(c.py - (x - ox)), maxE, x - ox };
    }

    public static void main(String[] a) {
        boolean fail = false;
        for (long seed = 1; seed <= (a.length > 0 ? Integer.parseInt(a[0]) : 1); seed++) {
            double[] off = run(false, seed), on = run(true, seed);
            System.out.println(String.format("chodba %.0f m: jen lidar konec %.2f m (max %.2f) · lidar + kamera konec %.2f m (max %.2f)", off[2], off[0], off[1], on[0], on[1]));
            if (!(on[1] < 0.5 * off[1] || on[1] < 0.3)) { System.out.println("FAIL fuze nepomohla"); fail = true; }
            if (on[1] > 2.0) { System.out.println("FAIL s fuzi poloha ujela vic nez 2 m"); fail = true; }
        }
        if (fail) System.exit(1);
        System.out.println("FUZE OK");
    }
}
