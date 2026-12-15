package cz.maros.phonemodule;

import java.util.ArrayList;
import java.util.List;

/**
 * Simulace autonomni jizdy (NavCore + NavPlanner + Coverage) na podvozku s lidarem:
 * 1) jizda po trase s prekazkou, ktera v mape neni (objizdka a navrat na trasu, bocni odchylka),
 * 2) vysavani mistnosti s nabytkem (pokryti plochy),
 * 3) sekani zony (mnohouhelnik) s obvodem.
 * Poloha je presna (testuje se rizeni a planovani, ne SLAM); povely jdou pres control() jako v Navigatoru.
 */
public class NavSimTest {
    static double RES = 0.01;
    static float[] dt;            // vzdalenost ke skutecne prekazce [m]
    static java.util.Random rnd = new java.util.Random(5);
    static int W, H;
    static byte[] world;          // 1 = prekazka (skutecnost)
    static byte[] known;          // 1 = prekazka v mape (bez skryte prekazky)
    static boolean GDBG = false, fail, DBG = System.getProperty("dbg") != null;

    static void check(boolean ok, String m) { System.out.println((ok ? "ok   " : "FAIL ") + m); if (!ok) fail = true; }

    static void rect(byte[] g, double x0, double y0, double x1, double y1) {
        for (int j = (int) (y0 / RES); j < (int) Math.ceil(y1 / RES); j++) for (int i = (int) (x0 / RES); i < (int) Math.ceil(x1 / RES); i++)
            if (i >= 0 && j >= 0 && i < W && j < H) g[j * W + i] = 1;
    }

    static void build() {
        W = (int) (9 / RES); H = (int) (7 / RES);
        world = new byte[W * H];
        rect(world, 0, 0, 9, 0.1); rect(world, 0, 6.9, 9, 7); rect(world, 0, 0, 0.1, 7); rect(world, 8.9, 0, 9, 7);
        rect(world, 5.0, 0, 5.1, 2.5); rect(world, 5.0, 3.5, 5.1, 7);            // pricka s dvermi 1 m
        rect(world, 1.0, 4.8, 2.8, 5.6);                                           // gauc
        rect(world, 3.2, 1.0, 3.9, 1.6);                                           // stolek
        rect(world, 6.5, 5.5, 8.0, 6.9);                                           // postel
        known = world.clone();
        rect(world, 2.2, 2.75, 2.7, 3.25);                                         // krabice na trase (v mape neni)
        dt = dist(world);
    }

    /** Vzdalenostni pole (chamfer) od skutecnych prekazek. */
    static float[] dist(byte[] g) {
        float[] d = new float[W * H]; float big = 1e9f, a = (float) RES, b = (float) (RES * 1.41421);
        for (int i = 0; i < W * H; i++) d[i] = g[i] != 0 ? 0 : big;
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) { int i = y * W + x; float v = d[i];
            if (x > 0) v = Math.min(v, d[i - 1] + a); if (y > 0) { v = Math.min(v, d[i - W] + a); if (x > 0) v = Math.min(v, d[i - W - 1] + b); if (x < W - 1) v = Math.min(v, d[i - W + 1] + b); } d[i] = v; }
        for (int y = H - 1; y >= 0; y--) for (int x = W - 1; x >= 0; x--) { int i = y * W + x; float v = d[i];
            if (x < W - 1) v = Math.min(v, d[i + 1] + a); if (y < H - 1) { v = Math.min(v, d[i + W] + a); if (x < W - 1) v = Math.min(v, d[i + W + 1] + b); if (x > 0) v = Math.min(v, d[i + W - 1] + b); } d[i] = v; }
        return d;
    }

    /** Stena napric mistnosti 6 x 4 m s mezerou gap [m] (stred y = 2), steny 5 cm silne. */
    static void buildGap(double gap) {
        W = (int) Math.round(6 / RES); H = (int) Math.round(4 / RES);
        world = new byte[W * H];
        rect(world, 0, 0, 6, 0.1); rect(world, 0, 3.9, 6, 4); rect(world, 0, 0, 0.1, 4); rect(world, 5.9, 0, 6, 4);
        rect(world, 3.0, 0, 3.05, 2 - gap / 2); rect(world, 3.0, 2 + gap / 2, 3.05, 4);
        known = world.clone();
        dt = dist(world);
    }

    static boolean occ(byte[] g, double x, double y) {
        int i = (int) Math.floor(x / RES + 1e-9), j = (int) Math.floor(y / RES + 1e-9);
        return i < 0 || j < 0 || i >= W || j >= H || g[j * W + i] != 0;
    }

    static double minDist(double x, double y, double r) {
        int i = (int) Math.floor(x / RES), j = (int) Math.floor(y / RES);
        if (i < 0 || j < 0 || i >= W || j >= H) return 0;
        return Math.min(r, dt[j * W + i] + RES * 0.5);          // vzdalenost ke stene (povrch bunky) - stred bunky ~ +pul bunky
    }

    static final NavCore.MapSource MAP = new NavCore.MapSource() {
        public double[] boundsM() { return new double[] { 0, 0, W * RES, H * RES }; }
        public byte[] sample(double x0, double y0, double cs, int w, int h) {
            byte[] g = new byte[w * h];
            for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) {
                double x = x0 + i * cs, y = y0 + j * cs;
                if (x < 0 || y < 0 || x >= W * RES || y >= H * RES) continue;
                byte v = 1;
                for (double b = 0; b < cs - 1e-9 && v == 1; b += RES) for (double a = 0; a < cs - 1e-9; a += RES) if (occ(known, x + a, y + b)) { v = 2; break; }
                g[j * w + i] = v;
            }
            return g;
        }
    };

    /** Sken lidaru ze skutecnosti: body {vpred, vpravo}. */
    static int scan(double x, double y, double th, float[] f, float[] r) {
        int n = 0;
        for (int i = 0; i < 360; i += 2) {
            double a = Math.toRadians(th + i), dx = Math.sin(a), dy = Math.cos(a);
            double d = 0.06;
            while (d < 8) { double s = dt[Math.max(0, Math.min(W * H - 1, (int) Math.floor((y + dy * d) / RES) * W + (int) Math.floor((x + dx * d) / RES)))]; if (s < RES * 0.6) break; d += Math.max(RES * 0.5, s - RES); }   // sphere tracing
            if (d < 8) { d += rnd.nextGaussian() * 0.003; double b = Math.toRadians(i); f[n] = (float) (d * Math.cos(b)); r[n] = (float) (d * Math.sin(b)); n++; }
        }
        return n;
    }

    static final class Run { double x, y, th, minClr = 9, time; boolean[] covered; }

    /** Jizda: 40 ms krok, planovani kazdy 3. krok (jako Navigator), podvozek 0,5 m/s a 120 st/s pri povelu 1, zpozdeni 0,1 s. */
    static boolean CHASSIS;          // smer drzi podvozek (kurz + vykon, regulator jako chassis_heading.h), ne telefon
    static boolean SEG;              // jizda po usecich: NavSeg -> pohyb na pozici v podvozku (model chassis_motion.h)

    /** Model pohybu na pozici v podvozku (chassis_motion.h): otoceni s profilem, jizda s profilem dojezdu, drzeni smeru, plynule navazani. */
    static final class SimMove {
        int st, res, id; double aT, dT, dDone, hT, h0, v, w; double sx, sy;
        double[] state() { return new double[] { st, res, id, aT, 0, dT * 1000, dDone * 1000, v * 1000, w }; }
        void start(double a, double dMm, double vMms, int nid, double hdg, Run R) {
            boolean blend = st == 2 && dMm != 0 && Math.abs(a) <= 15;
            id = nid; res = 0; aT = a; dT = dMm / 1000.0; dDone = 0; hT = hdg + a; h0 = hdg; sx = R.x; sy = R.y; vmax = vMms > 0 ? Math.min(vMms / 1000.0, 0.33) : 0.28;
            if (blend) { st = 2; return; }
            v = 0; st = Math.abs(a) > (dMm != 0 ? 7.5 : 1) ? 1 : dMm != 0 ? 2 : 0;
        }
        double vmax = 0.28;
        /** krok 40 ms: chtena rychlost [m/s] a otaceni [deg/s] */
        double[] step(Run R, double vNow, double wNow) {
            if (st == 0) return new double[] { 0, 0 };
            double e = ((hT - R.th + 540) % 360) - 180;
            if (st == 1) {
                if (Math.abs(e) < 2 + Math.abs(wNow) * 0.08) { if (dT != 0) { st = 2; sx = R.x; sy = R.y; v = 0; } else { st = 0; res = 1; return new double[] { 0, 0 }; } }
                else { double wt = Math.signum(e) * Math.max(8, Math.min(60, Math.sqrt(2 * 90 * Math.abs(e)))); w += Math.max(-120 * 0.04, Math.min(120 * 0.04, wt - w)); return new double[] { 0, w }; }
            }
            double th0 = Math.toRadians(h0);
            dDone = Math.hypot(R.x - sx, R.y - sy) * Math.signum(dT);
            double rem = dT - dDone;
            if (Math.abs(rem) < 0.012 + Math.abs(vNow) * 0.08) { st = 0; res = 1; v = 0; return new double[] { 0, 0 }; }
            double vt = Math.signum(rem) * Math.max(0.03, Math.min(vmax, Math.sqrt(2 * 0.6 * 0.8 * Math.abs(rem))));
            v += Math.max(-0.04 * 1.2, Math.min(0.04 * 0.6, vt - v));
            w = Math.max(-40, Math.min(40, 3 * e)) * Math.min(1, Math.abs(v) / 0.08 + 0.3);
            return new double[] { v, w };
        }
    }

    static int SEGMOVES;
    static Run drive(NavCore c, double x, double y, double th, double maxS, double tool) {
        Run R = new Run(); R.x = x; R.y = y; R.th = th;
        if (tool > 0) R.covered = new boolean[W * H];
        float[] f = new float[400], r = new float[400];
        double v = 0, w = 0; int n = 0;
        long now = 1000;
        final SimMove sm = new SimMove(); final NavSeg seg = new NavSeg(); final Run RR = R; final int[] seq = { 0 };
        NavSeg.Out out = new NavSeg.Out() {
            public int move(double a, double d, double vv) { sm.start(a, d, vv, ++seq[0], RR.th, RR); return seq[0]; }
            public void abort() { sm.st = 0; sm.res = 2; }
        };
        int tail = 0;
        for (int k = 0; k < maxS * 25 && (c.mode != NavCore.IDLE || SEG && sm.st != 0 && c.success && tail++ < 125); k++) {
            now += 40;
            if (k % 3 == 0) { n = scan(R.x, R.y, R.th, f, r); c.step(now, MAP, new double[] { R.x, R.y, R.th }, true, f, r, n); }
            float[] cmd = c.mode != NavCore.IDLE ? c.control(now, R.th, w) : new float[] { 0, 0 };
            double vt = cmd[1] * 0.5, wt = cmd[0] * 120;
            if (SEG) {                                                                     // jizda po usecich
                if (c.mode != NavCore.IDLE) {
                    double e = Double.isNaN(c.hdgDes) ? Double.NaN : ((c.hdgDes - R.th + 540) % 360) - 180;
                    seg.tick(now, R.th, e, c.spdDes, c.stopAhead(R.x, R.y, seg.capM), true, sm.state(), out);
                } else if (!c.success) sm.st = 0;
                double[] o = sm.step(R, v, w); vt = o[0]; wt = o[1];
                SEGMOVES = seg.moves;
            }
            if (!SEG && CHASSIS && !Double.isNaN(c.hdgDes) && c.mode != NavCore.IDLE) {            // podvozek: P + tlumeni z gyra, otaceni na miste nad 20 st
                double e = ((c.hdgDes - R.th + 540) % 360) - 180, pw = c.spdDes / 0.5;
                if (Math.abs(e) > 20 || pw == 0) { vt = 0; wt = Math.abs(e) < 3 ? 0 : Math.signum(e) * Math.min(100, Math.max(35, Math.abs(e) * 3)); }
                else { vt = pw * 0.5; wt = Math.max(-60, Math.min(60, e * 4 - w * 0.1)); }
            }
            v += (vt - v) * 0.4; w += (wt - w) * 0.4;                             // setrvacnost podvozku
            R.th = (R.th + w * 0.04 + 360) % 360;
            double a = Math.toRadians(R.th);
            double nx = R.x + v * 0.04 * Math.sin(a), ny = R.y + v * 0.04 * Math.cos(a);
            if (!occ(world, nx, ny)) { R.x = nx; R.y = ny; }
            R.minClr = Math.min(R.minClr, minDist(R.x, R.y, 0.4));
            if (R.covered != null) {
                int ci = (int) (R.x / RES), cj = (int) (R.y / RES), rad = (int) Math.ceil(tool / 2 / RES);
                for (int dj = -rad; dj <= rad; dj++) for (int di = -rad; di <= rad; di++)
                    if (di * di + dj * dj <= rad * rad && ci + di >= 0 && cj + dj >= 0 && ci + di < W && cj + dj < H) R.covered[(cj + dj) * W + ci + di] = true;
            }
            R.time = (now - 1000) / 1000.0;
            if (GDBG && k % 12 == 0) System.out.println(String.format(java.util.Locale.US, "    g t=%5.1f pos %.3f,%.3f th %3.0f nar %d gap %.3f clr %.3f cmd %.2f,%.2f | %s", R.time, R.x, R.y, R.th, c.narrow, c.nGap, minDist(R.x, R.y, 0.4), c.cmdX, c.cmdY, c.state));
            if (DBG && k % 125 == 0) System.out.println(String.format(java.util.Locale.US, "    t=%5.1f pos %.2f,%.2f th %3.0f rIdx %d/%d det %b rejoin %d xte %.2f path %d cmd %.2f,%.2f | %s %s", R.time, R.x, R.y, R.th, c.rIdx, c.route.size(), c.detour, c.rejoin, c.xte, c.path.size(), c.cmdX, c.cmdY, c.state, c.dbg));
        }
        return R;
    }

    /** Pokryti: podil bunek dosazitelnych stredem nastroje (volno s odstupem >= polomer robota), ktere nastroj prejel. */
    static double coverage(Run R, double radius, double[] poly) {
        int tot = 0, ok = 0;
        for (int j = 0; j < H; j += 3) for (int i = 0; i < W; i += 3) {
            double x = (i + 0.5) * RES, y = (j + 0.5) * RES;
            if (poly != null && !NavMap.inPoly(poly, x, y)) continue;
            if (minDist(x, y, radius + 0.1) < radius + 0.1) continue;               // u sten nastroj nedosahne (stred robota)
            tot++; if (R.covered[j * W + i]) ok++;
        }
        return tot == 0 ? 0 : ok / (double) tot;
    }

    static NavPlanner planner(double radius) {
        double cs = 0.05; int w = (int) (9 / cs) + 2, h = (int) (7 / cs) + 2;
        NavPlanner p = new NavPlanner(MAP.sample(-0.1, -0.1, cs, w, h), -0.1, -0.1, cs, w, h);
        p.radius = radius; p.margin = 0.1;
        return p;
    }

    public static void main(String[] a) {
        build();
        // 1) trasa pres krabici (v mape neni) a dvermi do druhe mistnosti
        NavCore c = new NavCore(); c.radius = 0.20; c.margin = 0.10; c.calibrate = false; c.usePid = false;
        List<double[]> rt = new ArrayList<double[]>();
        rt.add(new double[] { 0.8, 3.0 }); rt.add(new double[] { 4.5, 3.0 }); rt.add(new double[] { 6.5, 3.0 }); rt.add(new double[] { 6.5, 1.0 }); rt.add(new double[] { 8.0, 1.0 });
        c.follow(rt, false);
        Run R = drive(c, 0.8, 2.6, 90, 180, 0);
        System.out.println("  trasa: " + c.state + " / " + c.msg + String.format(" · %.1f s, odstup min %.2f m, objizdky %d, odchylka prumer %.3f max %.3f m", R.time, R.minClr, c.detours, c.xteAvg(), c.xteMax));
        check(c.state.equals("trasa dokončena") && Math.hypot(R.x - 8.0, R.y - 1.0) < 0.35, "trasa dokoncena v cili");
        check(c.detours >= 1, "krabice na trase objeta (" + c.detours + "x)");
        check(c.xteAvg() < 0.08, String.format("drzi caru trasy: prumerna bocni odchylka %.3f m", c.xteAvg()));
        check(R.minClr > 0.15, String.format("bez kolize (nejmensi odstup %.2f m)", R.minClr));

        // 1b) stejna trasa, smer drzi podvozek (kurz + vykon)
        build();
        CHASSIS = true;
        NavCore cc = new NavCore(); cc.radius = 0.20; cc.margin = 0.10; cc.calibrate = false; cc.usePid = false;
        cc.follow(rt, false);
        R = drive(cc, 0.8, 2.6, 90, 180, 0);
        System.out.println("  trasa (smer drzi podvozek): " + cc.state + String.format(" · %.1f s, odstup min %.2f m, odchylka prumer %.3f max %.3f m", R.time, R.minClr, cc.xteAvg(), cc.xteMax));
        check(cc.state.equals("trasa dokončena") && cc.xteAvg() < 0.08 && R.minClr > 0.15, "trasa s rizenim kurzu podvozkem");
        CHASSIS = false;

        // 1c) stejna trasa po usecich (pohyb na pozici v podvozku)
        build();
        SEG = true;
        NavCore cs = new NavCore(); cs.radius = 0.20; cs.margin = 0.10; cs.calibrate = false; cs.usePid = false;
        cs.follow(rt, false);
        R = drive(cs, 0.8, 2.6, 90, 240, 0);
        System.out.println("  trasa (po usecich): " + cs.state + String.format(" · %.1f s, odstup min %.2f m, odchylka prumer %.3f max %.3f m, povelu %d, konec %.3f m od cile", R.time, R.minClr, cs.xteAvg(), cs.xteMax, SEGMOVES, Math.hypot(R.x - 8.0, R.y - 1.0)));
        check(cs.state.equals("trasa dokončena") && cs.xteAvg() < 0.08 && R.minClr > 0.15, "trasa po usecich");
        check(Math.hypot(R.x - 8.0, R.y - 1.0) < 0.06, String.format("po usecich dojede presne do cile (%.3f m)", Math.hypot(R.x - 8.0, R.y - 1.0)));
        // 1d) jizda na bod po usecich: presnost cile
        NavCore cg = new NavCore(); cg.radius = 0.20; cg.margin = 0.10; cg.calibrate = false; cg.usePid = false;
        cg.goTo(7.5, 4.5);
        R = drive(cg, 0.8, 2.6, 200, 240, 0);
        System.out.println("  na bod (po usecich): " + cg.msg + String.format(" · %.1f s, konec %.3f m od cile, odstup min %.2f m, povelu %d", R.time, Math.hypot(R.x - 7.5, R.y - 4.5), R.minClr, SEGMOVES));
        check(cg.success && Math.hypot(R.x - 7.5, R.y - 4.5) < 0.06 && R.minClr > 0.15, "na bod po usecich presne a bez kolize");
        SEG = false;

        // 2) vysavani obou mistnosti (cela mapa), nastroj 0,25 m, pasy po 0,21 m
        NavCore v = new NavCore(); v.radius = 0.17; v.margin = 0.05; v.calibrate = false; v.usePid = false; v.maxFwd = 0.5;
        Coverage cov = new Coverage(); cov.spacing = 0.21;
        long t0 = System.currentTimeMillis();
        List<double[]> cp = cov.plan(planner(v.radius), v.radius, 1.0, 1.0);
        System.out.println(String.format("  plan vysavani: %d pasu, %d useku, smer %.0f st, %.0f m, plocha %.1f m2, %d ms", cov.lanes, cov.segments, cov.angleUsed, cov.length, cov.area, System.currentTimeMillis() - t0));
        check(cp != null && cp.size() > 20, "plan pokryti vytvoren");
        v.follow(cp, false);
        R = drive(v, 1.0, 1.0, 0, 3000, 0.25);
        double pc = coverage(R, v.radius, null);
        System.out.println("  vysavani: " + v.state + " / " + v.msg + String.format(" · %.0f s, pokryti %.1f %%, odstup min %.2f m, odchylka %.3f m", R.time, pc * 100, R.minClr, v.xteAvg()));
        check(v.state.equals("trasa dokončena"), "vysavani dokonceno");
        check(pc > 0.90, String.format("pokryti plochy %.1f %% (> 90 %%)", pc * 100));
        check(R.minClr > 0.10, "vysavani bez kolize");

        // 3) sekani: zona v prave mistnosti (mnohouhelnik), pevny smer pasu 0 st, nastroj 0,30 m
        NavCore m = new NavCore(); m.radius = 0.20; m.margin = 0.05; m.calibrate = false; m.usePid = false; m.maxFwd = 0.5;
        Coverage mc = new Coverage(); mc.spacing = 0.24; mc.angleDeg = 0; mc.zone = new double[] { 5.4, 0.3, 8.6, 0.3, 8.6, 5.0, 5.4, 5.0 };
        cp = mc.plan(planner(m.radius), m.radius, 6.0, 3.0);
        check(cp != null, "plan sekani zony");
        m.follow(cp, false);
        R = drive(m, 6.0, 3.0, 0, 3000, 0.30);
        pc = coverage(R, m.radius, mc.zone);
        if (DBG) for (int j = (int) (5.2 / RES); j >= (int) (0.1 / RES); j -= 8) { StringBuilder b = new StringBuilder("    "); for (int i = (int) (5.2 / RES); i < (int) (8.8 / RES); i += 4) { double x = (i + 0.5) * RES, y = (j + 0.5) * RES; b.append(occ(world, x, y) ? '#' : !NavMap.inPoly(mc.zone, x, y) ? ' ' : R.covered[j * W + i] ? '.' : 'o'); } System.out.println(b); }
        System.out.println("  sekani: " + m.state + String.format(" · %d pasu, %.0f s, pokryti zony %.1f %%, odchylka %.3f m, objizdky %d, uzka %d, zotaveni %d", mc.lanes, R.time, pc * 100, m.xteAvg(), m.detours, m.narrowPassed, m.recoveries));
        check(m.state.equals("trasa dokončena") && pc > 0.90, String.format("sekani zony: pokryti %.1f %%", pc * 100));
        // 4) prujezd mezerou sirky podvozku: robot 350 mm (polomer 0,175), mezery 400 / 370 / 360 / 350 mm, start sikmo a mimo osu
        double[] gaps = { 0.40, 0.37, 0.36, 0.35 };
        for (double gap : gaps) {
            buildGap(gap);
            NavCore g = new NavCore(); g.radius = 0.175; g.margin = 0.10; g.calibrate = false; g.usePid = false;
            CHASSIS = gap == 0.35;                                                           // nejuzsi mezeru i s rizenim kurzu podvozkem
            SEG = gap == 0.37;                                                               // a mezeru 370 mm po usecich
            g.goTo(4.8, 3.0); GDBG = System.getProperty("gdbg") != null && Math.abs(gap * 1000 - Integer.parseInt(System.getProperty("gdbg"))) < 1;
            R = drive(g, 1.0, 0.9, 40, 240, 0);
            double touch = 0.175 - R.minClr;
            System.out.println(String.format("  mezera %.0f mm: %s / %s · %.0f s, nejmensi odstup od steny %.1f mm, uzkych mist projeto %d", gap * 1000, g.state, g.msg, R.time, (R.minClr - 0.175) * 1000, g.narrowPassed));
            boolean through = R.x > 3.3; CHASSIS = false; SEG = false;
            if (gap >= 0.36) check(through && "v cíli".equals(g.state) && R.minClr > 0.175 - 0.002, String.format("mezera %.0f mm projeta bez dotyku", gap * 1000));
            else check(through && R.minClr > 0.175 - 0.006, String.format("mezera %.0f mm (= průměr podvozku): projeto, dotyk nejvýš 5 mm (%.1f mm)", gap * 1000, Math.max(0, touch * 1000)));
        }
        if (fail) System.exit(1);
        System.out.println("NAVIGACE OK");
    }
}
