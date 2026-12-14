package cz.maros.phonemodule;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Simulace lidaroveho SLAM (SlamCore) v dome: 3 mistnosti, dvere, nabytek, chodici clovek.
 * Robot objede stejnou trasu nekolikrat (rucni jizda) – meri se ostrost mapy po 1. a po poslednim kole
 * (kolik bunek steny je dal nez 10 cm od skutecne steny = rozmazani) a chyba polohy.
 * Rezimy: MAP (bez planu), MAP_PRIOR (pevne zdi z planu domu).
 */
public class SlamTest {
    static int[] HIST;
    static final List<double[]> segs = new ArrayList<double[]>();     // skutecne steny + nabytek {ax, ay, bx, by}
    static final List<double[]> plan = new ArrayList<double[]>();     // jen zdi (plan domu)
    static final ThreadLocal<Random> RND = new ThreadLocal<Random>();

    static void wall(double ax, double ay, double bx, double by, boolean inPlan) {
        double[] sg = { ax, ay, bx, by };
        segs.add(sg);
        if (inPlan) plan.add(sg);
    }

    static void box(double x0, double y0, double x1, double y1) {
        wall(x0, y0, x1, y0, false); wall(x1, y0, x1, y1, false); wall(x1, y1, x0, y1, false); wall(x0, y1, x0, y0, false);
    }

    static synchronized void house() {
        if (!segs.isEmpty()) return;
        // obvod 10 x 7 m (x vychod 0..10, y sever 0..7)
        wall(0, 0, 10, 0, true); wall(10, 0, 10, 7, true); wall(10, 7, 0, 7, true); wall(0, 7, 0, 0, true);
        // pricka x = 4 s dvermi y 3..4, pricka x = 7 s dvermi y 1..2, pricka y = 4.5 v prave casti (x 7..10) s dvermi x 8..9
        wall(4, 0, 4, 3, true); wall(4, 4, 4, 7, true);
        wall(7, 0, 7, 1, true); wall(7, 2, 7, 7, true);
        wall(7, 4.5, 8, 4.5, true); wall(9, 4.5, 10, 4.5, true);
        // nabytek (v planu neni)
        box(0.3, 5.5, 2.3, 6.7);      // gauc
        box(2.6, 0.3, 3.7, 1.0);      // skrin
        box(5.0, 5.8, 6.6, 6.6);      // stul
        box(8.2, 5.6, 9.6, 6.7);      // postel
        box(9.3, 0.3, 9.7, 1.6);      // lednice
    }

    static double ray(double x, double y, double dx, double dy, double px, double py) {
        double best = 1e9;
        for (double[] s : segs) best = Math.min(best, hit(x, y, dx, dy, s));
        if (!Double.isNaN(px)) {                                     // clovek = kruh r 0,2 m
            double fx = x - px, fy = y - py, b = fx * dx + fy * dy, c = fx * fx + fy * fy - 0.04, D = b * b - c;
            if (D >= 0) { double t = -b - Math.sqrt(D); if (t > 0) best = Math.min(best, t); }
        }
        return best;
    }

    static double hit(double x, double y, double dx, double dy, double[] s) {
        double ex = s[2] - s[0], ey = s[3] - s[1];
        double den = dx * ey - dy * ex;
        if (Math.abs(den) < 1e-12) return 1e9;
        double t = ((s[0] - x) * ey - (s[1] - y) * ex) / den;
        double u = ((s[0] - x) * dy - (s[1] - y) * dx) / den;
        return t > 0 && u >= 0 && u <= 1 ? t : 1e9;
    }

    /** Sken 360 paprsku: uhel i = 0 vpred, po smeru hodin; azimut th od severu po smeru hodin. */
    static int[] scan(double x, double y, double th, double px, double py) {
        Random rnd = RND.get();
        int[] mm = new int[360];
        double off = rnd.nextDouble() * 0.6 - 0.3;                  // jitter natoceni hlavy lidaru
        for (int i = 0; i < 360; i++) {
            double a = Math.toRadians(th + i + off);
            double d = ray(x, y, Math.sin(a), Math.cos(a), px, py);
            if (d > 8 || rnd.nextDouble() < 0.03) { mm[i] = 0; continue; }       // vypadky
            d += rnd.nextGaussian() * (0.012 + 0.004 * d);                        // sum ~ 1-4 cm
            mm[i] = (int) Math.round(d * 1000);
        }
        return mm;
    }

    static double minDist(double x, double y, List<double[]> ss) {
        double best = 1e9;
        for (double[] s : ss) {
            double ex = s[2] - s[0], ey = s[3] - s[1], L = ex * ex + ey * ey;
            double t = L == 0 ? 0 : Math.max(0, Math.min(1, ((x - s[0]) * ex + (y - s[1]) * ey) / L));
            best = Math.min(best, Math.hypot(x - s[0] - t * ex, y - s[1] - t * ey));
        }
        return best;
    }

    /** {bunky steny celkem, podil bunek dal nez 10 cm od skutecne steny, prumerna tloustka steny [cm]} */
    /** Nejlepsi otoceni + posun souradnic SLAM do skutecnych (Procrustes z dvojic poloh): {cos, sin, tx, ty} */
    static double[] fit(List<double[]> pr) {
        double sx = 0, sy = 0, tx = 0, ty = 0; int n = pr.size();
        for (double[] p : pr) { sx += p[0]; sy += p[1]; tx += p[2]; ty += p[3]; }
        sx /= n; sy /= n; tx /= n; ty /= n;
        double a = 0, b = 0;
        for (double[] p : pr) { double u = p[0] - sx, v = p[1] - sy, U = p[2] - tx, V = p[3] - ty; a += u * U + v * V; b += u * V - v * U; }
        double ang = Math.atan2(b, a), co = Math.cos(ang), si = Math.sin(ang);
        return new double[] { co, si, tx - (co * sx - si * sy), ty - (si * sx + co * sy) };
    }

    static double[] sharp(SlamCore c, double[] T) {
        int n = 0, bad = 0; double sum = 0;
        for (int gy = c.by0; gy <= c.by1; gy++) for (int gx = c.bx0; gx <= c.bx1; gx++) {
            if (c.lo[gy * SlamCore.N + gx] <= 60) continue;
            double sx = (gx - SlamCore.N / 2 + 0.5) * c.res, sy = (gy - SlamCore.N / 2 + 0.5) * c.res;
            double wx = T[0] * sx - T[1] * sy + T[2], wy = T[1] * sx + T[0] * sy + T[3];
            double d = minDist(wx, wy, segs);
            n++; sum += d; if (d > 0.10) { bad++; if (HIST != null) { HIST[Math.min(9, (int) (d / 0.1))]++; int l = c.lo[gy * SlamCore.N + gx]; HIST[10 + Math.min(5, l / 100)]++; } }
        }
        return new double[] { n, n == 0 ? 0 : bad / (double) n, n == 0 ? 0 : sum / n * 100 };
    }

    /** Podil delky skutecnych sten (bez zdi planu, kdyz je plan) pokryty stenou mapy do 10 cm. */
    static double cover(SlamCore c, double[] T, boolean skipPlan) {
        int n = 0, ok = 0;
        for (double[] sg : segs) {
            if (skipPlan && plan.contains(sg)) continue;
            double L = Math.hypot(sg[2] - sg[0], sg[3] - sg[1]);
            for (double t = 0.05; t < L - 0.05; t += 0.05) {
                double wx = sg[0] + (sg[2] - sg[0]) * t / L, wy = sg[1] + (sg[3] - sg[1]) * t / L;
                double u = wx - T[2], v = wy - T[3], sx = T[0] * u + T[1] * v, sy = -T[1] * u + T[0] * v;
                int gx = c.cell(sx), gy = c.cell(sy); boolean f = false;
                for (int dy = -2; dy <= 2 && !f; dy++) for (int dx = -2; dx <= 2; dx++) if (c.lo[(gy + dy) * SlamCore.N + gx + dx] > 60) { f = true; break; }
                n++; if (f) ok++;
            }
        }
        return n == 0 ? 1 : ok / (double) n;
    }

    static NavMap planMap(double ox, double oy) {                     // plan v souradnicich SLAM (start = 0,0)
        NavMap m = new NavMap(230, 170, 0.05, -1.0 - ox, -1.0 - oy);
        for (int j = 0; j < m.h; j++) for (int i = 0; i < m.w; i++) {
            double x = m.cx(i) + ox, y = m.cy(j) + oy;
            if (x > 0 && x < 10 && y > 0 && y < 7) m.c[j * m.w + i] = NavMap.FREE;
        }
        for (double[] s : plan) m.line(s[0] - ox, s[1] - oy, s[2] - ox, s[3] - oy, 0.06, NavMap.WALL, -1);
        return m;
    }

    static String run(String name, int mode, int laps, long seed, double[] out) { return run(name, mode, laps, seed, out, false); }

    static String run(String name, int mode, int laps, long seed, double[] out, boolean old) {
        RND.set(new Random(seed)); Random rnd = RND.get();
        house();
        SlamCore c = new SlamCore();
        // vychozi parametry jako SlamEngine
        c.sigma = 0.20; c.fastTurn = 60;
        if (old) { c.snap = false; c.priorLock = false; }          // stara mapa (pred upravou), pak jednorazove zostreni
        double ox = 2.0, oy = 2.0;                                   // start robota v dome; SLAM ma pocatek ve startu
        if (mode != SlamCore.MAP) { c.setPrior(planMap(ox, oy)); c.homeX = 0; c.homeY = 0; c.mapMode = mode; }
        double[][] wp = { { 2, 2 }, { 3.2, 3.5 }, { 5.5, 3.5 }, { 5.5, 1.5 }, { 8.5, 1.5 }, { 8.5, 3.6 }, { 8.5, 5.2 }, { 8.5, 3.6 }, { 6.0, 3.6 }, { 5.5, 5.0 }, { 3.0, 3.5 }, { 1.5, 4.5 }, { 1.5, 2.0 }, { 2, 2 } };
        double x = 2, y = 2, th = 0, gyroSum = 0, lastGyro = Double.NaN;
        double gScale = 1.04, gBias = 0.4;                           // gyro telefonu: chyba meritka a posun
        double dt = 0.1, v = 0.35, wmax = 50;
        List<double[]> pairs = new ArrayList<double[]>();
        double[] lap1 = null;
        int step = 0;
        for (int lap = 0; lap < laps; lap++) {
            for (int k = 1; k < wp.length; k++) {
                double tx = wp[k][0], ty = wp[k][1];
                for (int guard = 0; guard < 600; guard++) {
                    double dx = tx - x, dy = ty - y, dist = Math.hypot(dx, dy);
                    if (dist < 0.05) break;
                    double want = Math.toDegrees(Math.atan2(dx, dy)), e = SlamCore.angDiff(want, th);
                    double w = Math.max(-wmax, Math.min(wmax, e * 2.5));
                    double sp = Math.abs(e) > 30 ? 0 : Math.min(v, dist);
                    th = SlamCore.wrap(th + w * dt + rnd.nextGaussian() * 0.3);
                    double t = Math.toRadians(th);
                    x += sp * dt * Math.sin(t); y += sp * dt * Math.cos(t);
                    gyroSum += (w * gScale + gBias) * dt + rnd.nextGaussian() * 0.15;
                    double gd = Double.isNaN(lastGyro) ? Double.NaN : gyroSum - lastGyro;
                    lastGyro = gyroSum;
                    double pt = step * 0.05, ppx = 5.5 + 1.2 * Math.sin(pt), ppy = 2.5 + 0.8 * Math.cos(pt * 0.7);   // clovek chodi ve stredni mistnosti
                    int[] mm = scan(x, y, th, ppx, ppy);
                    double comp = SlamCore.wrap(th + 8 + rnd.nextGaussian() * 4);          // kompas: posun 8 st (ruseni) + sum
                    c.process(mm, comp, gd, dt);
                    step++;
                    if (step > 30 && step % 5 == 0) pairs.add(new double[] { c.px, c.py, x, y });
                }
            }
            if (lap == 0) lap1 = sharp(c, mode == SlamCore.MAP ? fit(pairs) : new double[] { 1, 0, ox, oy });
        }
        double[] T = mode == SlamCore.MAP ? fit(pairs) : new double[] { 1, 0, ox, oy };       // s planem: souradnice planu (bez dorovnani)
        double[] fin = sharp(c, T);
        String extra = "";
        if (old) {
            double cov0 = cover(c, T, false);
            int rm = c.sharpen();
            double[] sh = sharp(c, T);
            extra = String.format(java.util.Locale.US, "%n  zostreni: odstraneno %d bunek -> steny %.0f, mimo %.1f %% (bylo %.1f %%), tloustka %.1f cm, pokryti %.0f %% (bylo %.0f %%)", rm, sh[0], sh[1] * 100, fin[1] * 100, sh[2], cover(c, T, false) * 100, cov0 * 100);
            if (out != null) { out[0] = fin[1]; out[1] = sh[1]; out[2] = cov0; out[3] = cover(c, T, false); }
            return name + extra;
        }
        double maxErr = 0, sumErr = 0; int nErr = 0;
        for (double[] q : pairs) {
            double e = Math.hypot(T[0] * q[0] - T[1] * q[1] + T[2] - q[2], T[1] * q[0] + T[0] * q[1] + T[3] - q[3]);
            maxErr = Math.max(maxErr, e); sumErr += e; nErr++;
        }
        double cov = cover(c, T, mode != SlamCore.MAP);
        if (out != null) out[7] = cov;
        double endErr = Math.hypot(T[0] * c.px - T[1] * c.py + T[2] - x, T[1] * c.px + T[0] * c.py + T[3] - y);
        if (out != null) { out[0] = lap1[1]; out[1] = fin[1]; out[2] = fin[2]; out[3] = maxErr; out[4] = endErr; out[5] = lap1[0]; out[6] = fin[0]; }
        return String.format(java.util.Locale.US, "%-10s pokryti %3.0f %%  kolo1: steny %5.0f, mimo %4.1f %%   po %d kolech: steny %5.0f, mimo %4.1f %%, tloustka %.1f cm   poloha: prumer %.3f max %.3f konec %.3f m",
                name, cov * 100, lap1[0], lap1[1] * 100, laps, fin[0], fin[1] * 100, fin[2], sumErr / Math.max(1, nErr), maxErr, endErr);
    }

    public static void main(String[] a) {
        int laps = a.length > 0 ? Integer.parseInt(a[0]) : 6;
        boolean fail = false;
        double[] m = new double[8], p = new double[8];
        final int L = laps;
        {   // robot nestoji na startu (jina mistnost): po neuspesnem hledani u startu ho SLAM najde v cele mape domu
            RND.set(new Random(9)); house();
            SlamCore c = new SlamCore(); c.sigma = 0.20;
            c.setPrior(planMap(2, 2)); c.homeX = 0; c.homeY = 0; c.mapMode = SlamCore.MAP_PRIOR;
            double x = 8.5, y = 2.0, th = 30;                       // skutecne v prave mistnosti, start je v leve
            int k = 0;
            for (; k < 60 && (c.initSearch || c.first); k++) c.process(scan(x, y, th, Double.NaN, Double.NaN), Double.NaN, Double.NaN, 0.1);
            double e = Math.hypot(c.px - (x - 2), c.py - (y - 2));
            boolean ok = !c.initSearch && e < 0.25;
            System.out.println(String.format("%s robot mimo start: nalezen po %d skenech, chyba %.2f m (%s)", ok ? "ok  " : "FAIL", k, e, c.headingInfo));
            if (!ok) fail = true;
        }
        if (a.length > 2) { System.out.println(run("STARA MAPA", SlamCore.MAP, laps, 1, new double[8], true)); return; }
        for (long seed = 1; seed <= (a.length > 1 ? Integer.parseInt(a[1]) : 1); seed++) {
            final long sd = seed; final double[] mm = m, pp = p; final String[] r = new String[2];
            Thread t1 = new Thread(new Runnable() { public void run() { r[0] = SlamTest.run("MAP", SlamCore.MAP, L, sd, mm); } });
            t1.start();
            r[1] = run("MAP_PRIOR", SlamCore.MAP_PRIOR, laps, seed, p);
            try { t1.join(); } catch (InterruptedException e) { }
            System.out.println(r[0]); System.out.println(r[1]);
            if (m[1] > 0.04 || m[3] > 0.15) { System.out.println("FAIL MAP: mapa po kolech rozmazana nebo poloha ujela"); fail = true; }
            if (p[1] > 0.04 || p[3] > 0.15) { System.out.println("FAIL MAP_PRIOR: mapa nad planem rozmazana nebo poloha ujela"); fail = true; }
            if (m[7] < 0.70 || p[7] < 0.45) { System.out.println("FAIL: mapa neuplna (chybi steny / nabytek)"); fail = true; }
            if (m[6] > m[5] * 1.15 || p[6] > p[5] * 1.25) { System.out.println("FAIL MAP: steny s koly porad tloustnou"); fail = true; }
        }
        double[] o = new double[8];
        System.out.println(run("STARA MAPA", SlamCore.MAP, laps, 1, o, true));
        if (o[1] > o[0] * 0.6 || o[3] < o[2] - 0.05) { System.out.println("FAIL zostreni: malo pomohlo nebo smazalo steny"); fail = true; }
        if (fail) System.exit(1);
        System.out.println("SLAM OK");
    }
}
