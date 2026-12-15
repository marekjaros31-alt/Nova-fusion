package cz.maros.phonemodule;

import java.util.Random;

/** Synchronizace: hodiny modulu (nahodne zpozdeni site), tri polohy (SLAM se zpozdenim, odometrie s ujizdenim), narovnani skenu. */
public class SyncTest {
    static boolean fail;
    static void check(boolean ok, String m) { System.out.println((ok ? "ok   " : "FAIL ") + m); if (!ok) fail = true; }

    public static void main(String[] a) {
        Random rnd = new Random(3);
        // 1) hodiny: posun 123456 ms, zpozdeni 3-80 ms (obcas 300), restart modulu
        ClockSync cs = new ClockSync();
        long off = 123456, maxErr = 0;
        for (int k = 0; k < 400; k++) {
            long local = 10000 + k * 100, lat = rnd.nextInt(10) == 0 ? 300 : 3 + rnd.nextInt(78);
            cs.sample(local - off - lat, local);
            if (k > 20) maxErr = Math.max(maxErr, Math.abs(cs.toLocal(1000000) - (1000000 + off)));
        }
        System.out.println("  hodiny: nejvetsi chyba " + maxErr + " ms (zpozdeni site 3-300 ms)");
        check(maxErr <= 20, "synchronizace hodin do 20 ms (pri 0,6 m/s = 1 cm)");
        cs.sample(500 - 3, 50000); check(Math.abs(cs.toLocal(500) - 50000) < 5, "restart modulu: nove hodiny prevzaty");

        // 2) tri polohy: robot jede obloukem 0,5 m/s, 30 st/s; odometrie ujizdi (meritko 1,03, kurz 0,8 st/s); SLAM kazdych 200 ms, zpozdeni 250 ms
        final int N = 4000; final double[] tx = new double[N], ty = new double[N], th = new double[N];   // pravda po 10 ms (mapa, kurz CW)
        final double[] ox = new double[N], oy = new double[N], oth = new double[N];                       // odometrie (x vpred, y vlevo, CCW)
        double x = 1, y = 2, h = 30, oX = 0, oY = 0, oH = 0;
        for (int i = 0; i < N; i++) {
            double t = i * 0.01, v = 0.5, w = 30 * Math.sin(t * 0.4);
            tx[i] = x; ty[i] = y; th[i] = h; ox[i] = oX; oy[i] = oY; oth[i] = oH;
            double hr = Math.toRadians(h); x += v * 0.01 * Math.sin(hr); y += v * 0.01 * Math.cos(hr); h += w * 0.01;
            double vo = v * 1.03, wo = -(w + 0.8);                                               // odometrie: CCW
            double hor = Math.toRadians(oH); oX += vo * 0.01 * Math.cos(hor); oY += vo * 0.01 * Math.sin(hor); oH += wo * 0.01;
        }
        final long T0 = 100000;
        MotionSync.Odo odo = new MotionSync.Odo() {
            long now;
            public double[] at(long t) { int i = (int) ((t - T0) / 10); if (i < 0 || i >= N || t > cur) return null; return new double[] { ox[i], oy[i], oth[i] }; }
            public double[] latest() { int i = (int) ((cur - T0) / 10); if (i < 1) return null; return new double[] { cur, ox[i], oy[i], oth[i], (ox[i] - ox[i - 1]) / 0.01, (oy[i] - oy[i - 1]) / 0.01, (oth[i] - oth[i - 1]) / 0.01 }; }
        };
        MotionSync ms = new MotionSync();
        double sumSync = 0, sumSlam = 0, maxSync = 0; int cnt = 0;
        for (int i = 30; i < N - 1; i++) {
            long now = T0 + i * 10; cur = now - 60;                                                // zprava podvozku zpozdena 60 ms
            if (i % 20 == 0) { int s = i - 25; ms.fix(T0 + s * 10, new double[] { tx[s] + rnd.nextGaussian() * 0.01, ty[s] + rnd.nextGaussian() * 0.01, th[s] + rnd.nextGaussian() * 0.3 }, new double[] { ox[s], oy[s], oth[s] }); }
            if (i > 400 && ms.valid(now)) {
                double[] p = ms.poseAt(now, odo);
                double e = Math.hypot(p[0] - tx[i], p[1] - ty[i]), es = Math.hypot(tx[i - 25] - tx[i], ty[i - 25] - ty[i]);
                sumSync += e; sumSlam += es; maxSync = Math.max(maxSync, e); cnt++;
            }
        }
        System.out.println(String.format("  tri polohy: chyba polohy 'ted' prumer %.3f max %.3f m (jen SLAM se zpozdenim: %.3f m), relokalizaci %d", sumSync / cnt, maxSync, sumSlam / cnt, ms.jumps));
        check(sumSync / cnt < 0.03 && sumSync < sumSlam * 0.3, "poloha ted bez zpozdeni (synchronizovana odometrie)");

        // 3) narovnani skenu: mistnost 4 x 4 m, robot 0,5 m/s a 60 st/s behem otacky 200 ms
        double dF = 0.5 * 0.2, dTh = 60 * 0.2;          // za otacku: 10 cm vpred, 12 st po smeru hodin (prave posun ze zatacky zanedbat)
        int[] raw = new int[360], ideal = new int[360], tmp = new int[360];
        for (int i = 0; i < 360; i++) {
            double fr = (i + 0.5) / 360.0;
            double hdg = dTh * fr, px = 2 + 0, py = 1.5 + dF * fr;                  // robot: start (2, 1,5) kurz 0, jede +y
            raw[i] = ray(px, py, hdg + i);
            ideal[i] = ray(2, 1.5 + dF, dTh + i);
        }
        int[] fixd = raw.clone(); ScanDeskew.apply(fixd, dF, 0, dTh, tmp);
        System.out.println(String.format("  narovnani skenu: chyba bodu bez %.0f mm, s narovnanim %.0f mm", err(raw, ideal), err(fixd, ideal)));
        check(err(fixd, ideal) < 15 && err(raw, ideal) > 40, "narovnany sken sedi na sken z konce otacky");
        int[] still = raw.clone(); check(ScanDeskew.apply(still, 0.001, 0, 0.1, tmp) == 0, "robot stoji: sken beze zmeny");
        if (fail) System.exit(1);
        System.out.println("SYNC OK");
    }
    static long cur;
    /** Paprsek v mistnosti 0..4 x 0..4 m z (x, y) pod uhlem a (po smeru hodin od +y) -> mm. */
    static int ray(double x, double y, double a) {
        double r = Math.toRadians(a), dx = Math.sin(r), dy = Math.cos(r), t = 99;
        if (dx > 1e-9) t = Math.min(t, (4 - x) / dx); if (dx < -1e-9) t = Math.min(t, -x / dx);
        if (dy > 1e-9) t = Math.min(t, (4 - y) / dy); if (dy < -1e-9) t = Math.min(t, -y / dy);
        return (int) Math.round(t * 1000);
    }
    /** Medián rozdilu vzdalenosti v binech, kde oba maji bod. */
    static double err(int[] a, int[] b) {
        java.util.ArrayList<Integer> d = new java.util.ArrayList<Integer>();
        for (int i = 0; i < 360; i++) if (a[i] > 0 && b[i] > 0) d.add(Math.abs(a[i] - b[i]));
        java.util.Collections.sort(d); return d.isEmpty() ? 1e9 : d.get(d.size() / 2);
    }
}
