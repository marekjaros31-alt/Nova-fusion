package cz.maros.phonemodule;

import java.util.List;

/** MotionDiag: useky mezi zastavenimi -> duveryhodne / korekce / chyba. */
public class DiagTest {
    static boolean fail;
    static void check(boolean ok, String m) { System.out.println((ok ? "ok   " : "FAIL ") + m); if (!ok) fail = true; }
    static MotionDiag.Item item(MotionDiag d, String k) { for (MotionDiag.Item it : d.items()) if (it.key.equals(k)) return it; return null; }

    // simulovany robot: skutecny pohyb (SLAM) a enkodery s chybou (encScale = enkodery hlasi encScale x skutecnou drahu)
    static long t = 0; static double x, y, th, eL, eR;
    static final double MPE = 5.0, TRACK = 255;   // mm na hranu, rozchod v podvozku [mm]
    static void step(MotionDiag d, double ds, double dth, double encScale, double trackReal, double noise, java.util.Random rnd) {
        // jizda: ds [m] vpred, dth [st] po smeru hodin; skutecne kolo: dL - dR = dth * trackReal
        double dthr = Math.toRadians(dth), dl = ds + dthr * trackReal / 2000.0, dr = ds - dthr * trackReal / 2000.0;
        double k = encScale * (1 + noise * rnd.nextGaussian());
        eL += dl * 1000 / MPE * k; eR += dr * 1000 / MPE * k;
        double h = Math.toRadians(th + dth / 2); x += ds * Math.sin(h); y += ds * Math.cos(h); th += dth;
        t += 250; d.sample(t, true, x, y, ((th % 360) + 360) % 360, true, (int) Math.round(eL), (int) Math.round(eR), MPE, TRACK, 200, 100, 100, th, (int) (t / 150), (int) (t / 150), 0.02, 0, 100, 100);
    }
    static void stop(MotionDiag d) { for (int i = 0; i < 6; i++) { t += 250; d.sample(t, true, x, y, ((th % 360) + 360) % 360, true, (int) Math.round(eL), (int) Math.round(eR), MPE, TRACK, 200, 0, 0, th, (int) (t / 150), (int) (t / 150), 0.02, 0, 100, 100); } }
    static void run(MotionDiag d, double encScale, double trackReal, double noise) {
        java.util.Random rnd = new java.util.Random(7);
        stop(d);
        for (int r = 0; r < 4; r++) {
            for (int i = 0; i < 10; i++) step(d, 0.1, 0, encScale, trackReal, noise, rnd); stop(d);      // 1 m rovne
            for (int i = 0; i < 9; i++) step(d, 0, 20, encScale, trackReal, noise, rnd); stop(d);        // otocka 180 st
            for (int i = 0; i < 10; i++) step(d, -0.1, 0, encScale, trackReal, noise, rnd); stop(d);     // 1 m vzad
        }
    }

    public static void main(String[] a) {
        MotionDiag d = new MotionDiag(); run(d, 1.0, TRACK, 0.003);
        for (MotionDiag.Item it : d.items()) System.out.println("  " + it.name + ": " + MotionDiag.LEVEL[it.level] + " – " + it.text);
        check(item(d, "ppm").level == MotionDiag.OK && item(d, "track").level == MotionDiag.OK && item(d, "sign").level == MotionDiag.OK, "presne mereni: pojezd, otaceni a smer duveryhodne");
        d = new MotionDiag(); t = 0; x = y = th = eL = eR = 0; run(d, 1.06, TRACK * 0.88, 0.003);
        double pp = d.proposed("ppm"), pt = d.proposed("track");
        System.out.println(String.format("  enkodery +6 %%, rozchod skutecny o 12 %% mensi: navrh ppm %.1f, rozchod %.1f", pp, pt));
        check(item(d, "ppm").level == MotionDiag.WARN && Math.abs(pp / 200 - 1.06) < 0.01, "soustavna odchylka pojezdu -> korekce pulzu na metr (+6 %)");
        check(!Double.isNaN(pt) && Math.abs(pt / TRACK - 1.06 * 0.88) < 0.015, "otaceni -> korekce rozchodu (enkodery x skutecny rozchod)");
        d = new MotionDiag(); t = 0; x = y = th = eL = eR = 0; run(d, 1.0, TRACK, 0.35);
        System.out.println("  rozptyl ~11 % na usek: " + item(d, "ppm").text);
        check(item(d, "ppm").level == MotionDiag.WARN && Double.isNaN(d.proposed("ppm")), "velky rozptyl: nedůveryhodne, bez korekce");
        d = new MotionDiag(); t = 0; x = y = th = eL = eR = 0; run(d, -1.0, TRACK, 0.003);
        check(item(d, "sign").level == MotionDiag.BAD, "enkodery pocitaji proti smeru jizdy -> chyba");
        if (fail) System.exit(1);
    }
}
