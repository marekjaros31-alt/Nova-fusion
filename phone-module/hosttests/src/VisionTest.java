import cz.maros.phonemodule.vision.*;
import java.util.*;

public class VisionTest {
    static int fails = 0;
    static void check(boolean c, String m) { System.out.println((c ? "ok   " : "FAIL ") + m); if (!c) fails++; }

    // hodnota textury: bloky 6 cm a 2 cm s nahodnym jasem (hash), na stenach jine meritko
    static int hash(int x, int y, int s) { int h = x * 374761393 + y * 668265263 + s * 982451653; h = (h ^ (h >>> 13)) * 1274126177; return (h ^ (h >>> 16)) & 255; }
    static int tex(double a, double b, int seed) {
        int v1 = hash((int) Math.floor(a / 0.07), (int) Math.floor(b / 0.07), seed), v2 = hash((int) Math.floor(a / 0.025), (int) Math.floor(b / 0.025), seed + 1);
        return (v1 * 3 + v2) / 4;
    }
    static final double ROOM = 3.0;
    /** intenzita paprsku z (e,n,u) smerem d; podlaha u=0, steny E,N = +-ROOM, strop u = 2.4 */
    static int shade(double[] r) {
        double ox = r[0], oy = r[1], oz = r[2], dx = r[3], dy = r[4], dz = r[5], best = 1e9; int val = 128;
        if (dz < -1e-9) { double t = -oz / dz; if (t < best) { best = t; val = tex(ox + t * dx, oy + t * dy, 1); } }
        if (dz > 1e-9) { double t = (2.4 - oz) / dz; if (t < best) { best = t; val = 200; } }
        double[][] walls = { { 1, ROOM }, { 1, -ROOM }, { 0, ROOM }, { 0, -ROOM } };
        for (double[] w : walls) {
            boolean isE = w[0] == 1; double d = isE ? dx : dy, o = isE ? ox : oy;
            if (Math.abs(d) < 1e-9) continue;
            double t = (w[1] - o) / d; if (t <= 0 || t >= best) continue;
            double px = ox + t * dx, py = oy + t * dy, pz = oz + t * dz;
            if (pz < 0 || pz > 2.4) continue;
            best = t; val = tex(isE ? py : px, pz, isE ? 5 : 9);
        }
        return val;
    }
    static Img render(CamModel cam, double e, double n, double h) {
        int w = cam.w, hh = cam.h; int[] g = new int[w * hh], rgb = new int[w * hh];
        for (int y = 0; y < hh; y++) for (int x = 0; x < w; x++) {
            int s = 0;
            for (int k = 0; k < 4; k++) { double[] r = cam.worldRay(x + (k & 1) * 0.5, y + (k >> 1) * 0.5, e, n, h); s += shade(r); }
            g[y * w + x] = s / 4; rgb[y * w + x] = 0xFF000000 | (s / 4) * 0x010101;
        }
        return new Img(w, hh, g, rgb);
    }

    public static void main(String[] a) {
        // kamera: model - projekce a zpetna projekce
        CamModel c = new CamModel(); c.hfovDeg = 70; c.heightM = 0.35; c.pitchDeg = 30; c.set(320, 240);
        double[] g = c.ground(200, 200, 20); double[] px = c.projectBody(g[0], -g[1], c.heightM);
        check(Math.abs(px[0] - 200) < 1e-6 && Math.abs(px[1] - 200) < 1e-6, "kamera: zem -> pixel -> zem");
        double[] pw = c.projectWorld(1.0, 2.0, 0.5, 0.2, 0.1, 30);
        double[] wr = c.worldRay(pw[0], pw[1], 0.2, 0.1, 30);
        double t = (0.5 - wr[2]) / wr[5];
        check(Math.abs(wr[0] + t * wr[3] - 1.0) < 1e-6 && Math.abs(wr[1] + t * wr[4] - 2.0) < 1e-6, "kamera: svet -> pixel -> paprsek");

        // jizda: ctverec 1,6 m kolem stredu mistnosti a zpet na start (2 kola), krok 3 cm / 3 deg
        VSlam vs = new VSlam(); vs.cam.hfovDeg = 70; vs.cam.heightM = 0.35; vs.cam.pitchDeg = 30; vs.cam.update(); vs.imuFuse = false;
        double e = -0.8, n = -0.8, h = 0;
        List<double[]> truth = new ArrayList<double[]>();
        long tm = 0; double maxErr = 0;
        long t0 = System.currentTimeMillis();
        for (int lap = 0; lap < 2; lap++) for (int side = 0; side < 4; side++) {
            for (int k = 0; k < 53; k++) { double r = Math.toRadians(h); e += 0.03 * Math.sin(r); n += 0.03 * Math.cos(r); step(vs, e, n, h, tm += 100, truth); }
            for (int k = 0; k < 30; k++) { h += 3; step(vs, e, n, h, tm += 100, truth); }
        }
        for (int i = 0; i < truth.size(); i++) { double[] q = truth.get(i); VSlam.Pose p = vs.path.get(i); maxErr = Math.max(maxErr, Math.hypot(p.e - (q[0] + 0.8), p.n - (q[1] + 0.8))); }
        VSlam.Pose last = vs.path.get(vs.path.size() - 1); double[] lt = truth.get(truth.size() - 1);
        double endErr = Math.hypot(last.e - (lt[0] + 0.8), last.n - (lt[1] + 0.8)), hErr = Math.abs(VSlam.wrap180(last.hdg - lt[2]));
        System.out.printf(Locale.US, "  %d snimku za %d ms, ujeto %.2f m (skutecne %.2f), konec chyba %.3f m / %.1f deg, max %.3f m, smycky %d, kf %d, 3D bodu %d, %s%n",
                vs.frames, System.currentTimeMillis() - t0, vs.dist, 2 * 4 * 53 * 0.03, endErr, hErr, maxErr, vs.loops, vs.kfs.size(), vs.pts.size(), vs.state);
        check(Math.abs(vs.dist - 2 * 4 * 53 * 0.03) / (2 * 4 * 53 * 0.03) < 0.05, "odometrie: ujeta vzdalenost do 5 %");
        check(endErr < 0.15 && hErr < 4, "SLAM: chyba na konci 2 kol < 15 cm a < 4 deg");
        check(vs.loops >= 1, "SLAM: uzavrena smycka");
        // 3D body maji lezet na stenach mistnosti (|E| nebo |N| ~ 3 m)
        int good = 0; for (VSlam.P3 p : vs.pts) { double ee = p.e - 0.8, nn = p.n - 0.8; if (Math.abs(Math.max(Math.abs(ee), Math.abs(nn)) - ROOM) < 0.25 || Math.abs(p.u) < 0.12) good++; }
        System.out.printf(Locale.US, "  3D body na stenach nebo podlaze: %d / %d%n", good, vs.pts.size());
        check(vs.pts.size() > 50 && good > 0.85 * vs.pts.size(), "3D sken: 85 % bodu na povrchu mistnosti");
        check(vs.ply().startsWith("ply") && vs.trajectoryCsv().split("\n").length == vs.path.size() + 1, "export PLY a trajektorie");

        // relokalizace: vymazat polohu (ztrata) a postavit robota na zname misto
        VSlam.Pose mid = vs.path.get(60); double[] mt = truth.get(60);
        int fixes0 = vs.relocs + vs.loops;
        vs.setPose(mid.e + 1.5, mid.n - 1.0, mid.hdg + 40);
        for (int i = 0; i < 12; i++) step(vs, mt[0], mt[1], mt[2], tm += 100, null);
        check(vs.relocs + vs.loops > fixes0 && Math.hypot(vs.e - (mt[0] + 0.8), vs.n - (mt[1] + 0.8)) < 0.2, "znovunalezeni po prenesu: reloc " + vs.relocs + ", smycky " + vs.loops + ", chyba " + String.format(Locale.US, "%.2f", Math.hypot(vs.e - (mt[0] + 0.8), vs.n - (mt[1] + 0.8))));

        // stani na miste 150 snimku: poloha se nesmi posunout (mrtve pasmo proti driftu)
        { VSlam st = new VSlam(); st.cam.hfovDeg = 70; st.cam.heightM = 0.35; st.cam.pitchDeg = 30; st.cam.update(); st.imuFuse = false;
          Img still = render(st.cam, 0.3, -0.4, 25);
          for (int k = 0; k < 150; k++) st.process(still, k * 100L, null);
          System.out.printf(Locale.US, "  stani 150 snimku: posun %.4f m, kurz %.3f deg, klidnych snimku %d%n", Math.hypot(st.e, st.n), VSlam.wrap180(st.hdg), st.still);
          check(Math.hypot(st.e, st.n) < 0.002 && Math.abs(VSlam.wrap180(st.hdg)) < 0.1, "stani: bez driftu polohy"); }
        // zarovnani mapy do souradnic SLAM modulu: trasa neskoci, tvar zustane
        { VSlam al = new VSlam(); al.path.clear();
          double[][] tr = { { 0, 0, 0 }, { 0, 1, 0 }, { 1, 1, 90 } };
          for (double[] q : tr) { al.setPose(q[0], q[1], q[2]); }
          al.align(10, 20, 180);
          check(Math.abs(al.e - 10) < 1e-9 && Math.abs(al.n - 20) < 1e-9 && Math.abs(al.hdg - 180) < 1e-9, "zarovnani: aktualni poloha = poloha modulu"); }
        // dron: kamera dolu (sklon 90 deg) ve vysce 1,5 m, 2 m rovne, otocka 90 deg, 1 m
        { VSlam dr = new VSlam(); dr.cam.hfovDeg = 60; dr.cam.heightM = 1.5; dr.cam.pitchDeg = 90; dr.cam.update(); dr.imuFuse = false; dr.doSlam = false; dr.do3d = false;
          double de = -1, dn = -1, dh = 0; long tt = 0;
          for (int k = 0; k < 40; k++) { dn += 0.05; dr.process(render(dr.cam, de, dn, dh), tt += 100, null); }
          for (int k = 0; k < 30; k++) { dh += 3; dr.process(render(dr.cam, de, dn, dh), tt += 100, null); }
          for (int k = 0; k < 20; k++) { de += 0.05; dr.process(render(dr.cam, de, dn, dh), tt += 100, null); }
          double err = Math.hypot(dr.e - (de + 1), dr.n - (dn + 1));
          System.out.printf(Locale.US, "  dron (kamera dolu): ujeto %.2f m (skutecne 3,00), chyba konce %.3f m, kurz %.1f%n", dr.dist, err, dr.hdg);
          check(err < 0.1 && Math.abs(VSlam.wrap180(dr.hdg - 90)) < 3, "opticka odometrie dronu (kamera dolu, vyska 1,5 m)"); }
        System.out.println(fails == 0 ? "VISION OK" : "VISION FAIL " + fails);
        if (fails > 0) System.exit(1);
    }
    static void step(VSlam vs, double e, double n, double h, long t, List<double[]> truth) {
        vs.process(render(vs.cam.w > 0 ? vs.cam : vs.cam, e, n, h), t, null);
        if (truth != null) truth.add(new double[] { e, n, h });
    }
}
