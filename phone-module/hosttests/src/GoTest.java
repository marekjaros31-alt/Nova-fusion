import cz.maros.phonemodule.vision.GoPoint;
import cz.maros.phonemodule.vision.GeoAr;
import cz.maros.phonemodule.vision.CamModel;
import java.util.Random;

/** Jizda na bod v obraze: kinematicky podvozek, odometrie s driftem, sledovac se sumem / bez odometrie / ztrata vseho. */
public class GoTest {
    static boolean fail;

    static void check(boolean ok, String m) { System.out.println((ok ? "ok   " : "FAIL ") + m); if (!ok) fail = true; }

    /** mode 0 = odometrie + sledovac, 1 = jen odometrie (s driftem), 2 = jen sledovac, 3 = nic (musi zastavit). */
    static double[] sim(int mode, double F0, double L0, long seed) {
        Random r = new Random(seed);
        GoPoint g = new GoPoint();
        double e = 0, n = 0, h = 30;                       // skutecna poloha
        double oe = 0, on = 0, oh = 30;                    // odometrie
        double te = F0 * Math.sin(Math.toRadians(h)) - L0 * Math.cos(Math.toRadians(h)), tn = F0 * Math.cos(Math.toRadians(h)) + L0 * Math.sin(Math.toRadians(h));
        g.start(F0, L0, oe, on, oh, 0);
        long t = 0; int steps = 0;
        while (g.active && steps < 2000) {
            t += 100; steps++;
            double hr = Math.toRadians(h), s = Math.sin(hr), c = Math.cos(hr);
            double dE = te - e, dN = tn - n, F = dE * s + dN * c, L = -(dE * c - dN * s);
            double[] meas = null;
            boolean vis = F > 0.6 && Math.abs(Math.atan2(L, F)) < Math.toRadians(34);       // v zornem poli a ne pod spodnim okrajem
            if ((mode == 0 || mode == 2) && vis) meas = new double[] { F * (1 + r.nextGaussian() * 0.04), L + r.nextGaussian() * 0.03 };
            boolean poseOk = mode == 0 || mode == 1;
            float[] cmd = g.update(t, poseOk, oe, on, oh, meas);
            double v = cmd[1] * 0.8, w = cmd[0] * 90;                                 // m/s, st/s
            double dh = w * 0.1 + r.nextGaussian() * 0.3, ds = v * 0.1;
            h += dh; hr = Math.toRadians(h);
            e += ds * Math.sin(hr); n += ds * Math.cos(hr);
            oh += dh * 1.03; double ohr = Math.toRadians(oh);                          // odometrie: chyba meritka otaceni 3 %
            oe += ds * 1.05 * Math.sin(ohr); on += ds * 1.05 * Math.cos(ohr);         // a posunu 5 %
        }
        return new double[] { Math.hypot(te - e, tn - n), g.reached ? 1 : 0, steps * 0.1, g.fixes };
    }

    public static void main(String[] a) {
        double[][] targets = { { 3, 0 }, { 2.5, 1.5 }, { 4, -2 }, { 1.2, 0.8 } };
        for (double[] tg : targets) {
            double[] r0 = sim(0, tg[0], tg[1], 1), r1 = sim(1, tg[0], tg[1], 2), r2 = sim(2, tg[0], tg[1], 3);
            check(r0[1] == 1 && r0[0] < 0.40, String.format("odometrie+sledovac: cil %.1f/%.1f -> chyba %.2f m, %.1f s, zpresneni %d", tg[0], tg[1], r0[0], r0[2], (int) r0[3]));
            check(r1[1] == 1 && r1[0] < 0.55, String.format("jen odometrie (drift 5 %%): chyba %.2f m", r1[0]));
            check(r2[1] == 1 && r2[0] < 0.95, String.format("jen sledovac (dojede na okraj zorneho pole): chyba %.2f m", r2[0]));
        }
        double[] r3 = sim(3, 3, 0, 4);
        check(r3[1] == 0 && r3[2] < 2, "bez polohy i cile zastavi do 1 s (" + r3[2] + " s)");
        GoPoint g = new GoPoint(); g.start(3, 0, 0, 0, 0, 0);
        float[] c = g.update(100000, true, 0, 0, 0, null);
        check(!g.active && c[0] == 0 && c[1] == 0, "po case zastavi");
        g.start(3, 3, 0, 0, 0, 0); c = g.update(100, true, 0, 0, 0, null);
        check(c[1] == 0 && c[0] < 0, "cil vlevo 45 st: natoci se na miste doleva");
        // GPS body v obraze
        CamModel cam = new CamModel(); cam.pitchDeg = 0; cam.heightM = 0.3; cam.set(320, 240);
        double lat0 = 49.17, lon0 = 16.56;
        double[] n20 = GeoAr.offset(lat0, lon0, 0, 20), e20 = GeoAr.offset(lat0, lon0, 20, 0);
        double[] en = GeoAr.enu(lat0, lon0, n20[0], n20[1]);
        check(Math.abs(en[1] - 20) < 0.05 && Math.abs(en[0]) < 0.01, "GPS: posun a zpet na 5 cm");
        double[] q = GeoAr.place(cam, lat0, lon0, Double.NaN, 0, new GeoAr.Pt("N", n20[0], n20[1], Double.NaN, 0, 0));
        check(q[4] == 1 && Math.abs(q[0] - 160) < 1 && q[1] > 120 && Math.abs(q[2] - 20) < 0.1, String.format("GPS: bod 20 m na sever, kurz 0 -> stred obrazu pod horizontem (%.0f, %.0f)", q[0], q[1]));
        q = GeoAr.place(cam, lat0, lon0, Double.NaN, 90, new GeoAr.Pt("E", e20[0], e20[1], Double.NaN, 0, 0));
        check(q[4] == 1 && Math.abs(q[3]) < 0.5, "GPS: bod na vychod, kurz 90 -> primo vpred");
        q = GeoAr.place(cam, lat0, lon0, Double.NaN, 180, new GeoAr.Pt("N", n20[0], n20[1], Double.NaN, 0, 0));
        check(q[4] == 0 && Math.abs(Math.abs(q[3]) - 180) < 0.5, "GPS: bod za robotem neni v obraze, smer 180");
        if (fail) System.exit(1);
        System.out.println("JIZDA NA BOD OK");
    }
}
