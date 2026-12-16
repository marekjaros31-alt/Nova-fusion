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
    static byte[] hidden;         // 1 = prekazka, kterou LiDAR nevidi (nizka, sklo) - jen naraz
    static double movX = -9, movY = -9, movR = 0, movVx = 0, movVy = 0;   // pohybliva prekazka (kruh)
    static int contacts;          // pocet kroku v kontaktu (naraz)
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
        dt = dist(world); hidden = null; movR = 0;
    }

    /** Hadovite bludiste (tunely): 7 chodeb 0,8 m siroke, 9 m dlouhe, otocky o 180 st strídave vlevo a vpravo. */
    static void buildMaze() {
        W = (int) (9 / RES); H = (int) (7 / RES);
        world = new byte[W * H];
        rect(world, 0, 0, 9, 0.1); rect(world, 0, 6.9, 9, 7); rect(world, 0, 0, 0.1, 7); rect(world, 8.9, 0, 9, 7);
        for (int k = 1; k <= 7; k++) { double y = 0.1 + k * 0.85 - 0.05; if (y > 6.8) break; if (k % 2 == 1) rect(world, 0.1, y, 8.0, y + 0.05); else rect(world, 1.0, y, 8.9, y + 0.05); }
        known = world.clone(); dt = dist(world); hidden = null; movR = 0;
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
            if (movR > 0) {                                                       // pohyblivy kruh: prusecik paprsku
                double ox = movX - x, oy = movY - y, pr = ox * dx + oy * dy, q = ox * ox + oy * oy - pr * pr;
                if (pr > 0 && q < movR * movR) { double dd = pr - Math.sqrt(movR * movR - q); if (dd > 0.06 && dd < d) d = dd; }
            }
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
        long stuck;
        double[] step(Run R, double vNow, double wNow) {
            if (st == 0) return new double[] { 0, 0 };
            if (st == 2 && Math.abs(v) > 0.05 && Math.abs(vNow) < 0.01) { if (++stuck > 22) { st = 0; res = 3; stuck = 0; return new double[] { 0, 0 }; } } else stuck = 0;   // zablokovano 0,9 s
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

    static int SEGMOVES, lastSends;
    static boolean PATH;             // draha jako CNC: NavPath -> interpolator podvozku (model chassis_interp.h)
    static NavPath LASTNP;
    static double SIMVMAX = 0.6;     // podvozek naplno [m/s]

    /** Model interpolatoru (chassis_interp.h): fronta bloku, plan rychlosti, idealni poloha, Kanayama, naraz. */
    static final class SimIp {
        double[] q = new double[48]; int n, blk, id, res; boolean act; double s, vI, wI, ix, iy, ih, hS; double aLat = 0.9, acc = 0.8, dec = 0.56, wMax = 90, wAcc = 200, wDec = 150;
        double[] vcap = new double[16], vend = new double[16]; long dwellT, bumpT; boolean arm; double lastVr;
        double[] state() { return new double[] { act ? 1 : 0, res, id, blk, n, 0, 0, 0, 0, 0, 0 }; }
        void load(double h0, double[] b, int nb, int nid, Run R, double vNow) {
            boolean moving = act; System.arraycopy(b, 0, q, 0, nb * 3); n = nb; blk = 0; id = nid; res = 0; act = n > 0; s = 0; dwellT = 0; bumpT = 0;
            ix = R.x; iy = R.y; ih = R.th + h0; hS = ih;
            if (!moving) { vI = 0; wI = 0; arm = false; } else vI = Math.min(vI, Math.abs(vNow) + 0.06);
            if (n > 0 && q[0] == 0) vI = 0;
            for (int i = 0; i < n; i++) { double L = q[i * 3], t = q[i * 3 + 1], v = q[i * 3 + 2]; double c = v > 0 ? Math.min(v / 1000, SIMVMAX) : v < 0 ? SIMVMAX * Math.min(-v, 1) : SIMVMAX;
                if (L != 0 && t != 0) c = Math.min(c, Math.sqrt(aLat * Math.abs(L) / 1000 / Math.abs(Math.toRadians(t)))); if (L == 0) c = 0; vcap[i] = c; }
            double vn = 0;
            for (int i = n - 1; i >= 0; i--) { boolean stop = i == n - 1 || q[(i + 1) * 3] == 0; double ve = stop ? 0 : Math.min(vcap[i], Math.min(vcap[i + 1], vn)); vend[i] = ve;
                vn = q[i * 3] == 0 ? 0 : Math.min(vcap[i], Math.sqrt(ve * ve + 2 * dec * Math.abs(q[i * 3]) / 1000)); }
        }
        double[] step(Run R, double vMeas, long now) {
            if (!act) return new double[] { 0, 0 };
            double dt = 0.04;
            double L = q[blk * 3] / 1000, turn = q[blk * 3 + 1];
            if (L == 0 && turn == 0) { if (dwellT == 0) dwellT = now; if (now - dwellT >= q[blk * 3 + 2]) next(); return act ? step(R, vMeas, now) : new double[] { 0, 0 }; }
            if (L == 0) {
                double tg = hS + turn, rem = tg - ih;
                double wt = Math.signum(rem) * Math.min(wMax, Math.sqrt(2 * wDec * Math.abs(rem)));
                wI += Math.max(-wAcc * dt, Math.min(wAcc * dt, wt - wI)); double dh = wI * dt; if (Math.abs(dh) > Math.abs(rem)) dh = rem; ih += dh;
                double er = ((tg - R.th + 540) % 360) - 180;
                if (Math.abs(rem) < 0.05 && Math.abs(er) < 2.5) { next(); return act ? step(R, vMeas, now) : new double[] { 0, 0 }; }
                return new double[] { 0, wI + 3 * (((ih - R.th + 540) % 360) - 180) };
            }
            double Lm = Math.abs(L), rem = Lm - s;
            double vt = Math.min(vcap[blk], Math.sqrt(vend[blk] * vend[blk] + 2 * dec * Math.max(rem, 0)));
            double h = Math.toRadians(ih), along = (ix - R.x) * Math.sin(h) + (iy - R.y) * Math.cos(h);
            if (along > 0.09) vt = Math.min(vt, Math.max(0, vI - 1.0 * dt));
            vI += Math.max(-dec * dt, Math.min(acc * dt, vt - vI)); if (vI < 0) vI = 0;
            double ds = Math.min(vI * dt, Math.max(rem, 0)); s += ds;
            double k = turn / Lm, hm = ih + 0.5 * k * ds;
            ix += ds * Math.sin(Math.toRadians(hm)); iy += ds * Math.cos(Math.toRadians(hm)); ih += k * ds;
            double vr = vI, wr = curv(s + vI * 0.18) * vI;
            if (s >= Lm - 1e-4) {
                if (blk + 1 < n) { next(); return step(R, vMeas, now); }
                double hh = Math.toRadians(ih), ae = (ix - R.x) * Math.sin(hh) + (iy - R.y) * Math.cos(hh);
                if (ae < 0.015 + Math.abs(vMeas) * 0.08 || (Math.abs(vMeas) < 0.01 && ae < 0.045)) { act = false; res = 1; return new double[] { 0, 0 }; }
            }
            double hr = Math.toRadians(R.th), dx = ix - R.x, dy = iy - R.y;
            double ex = dx * Math.sin(hr) + dy * Math.cos(hr), ey = dx * Math.cos(hr) - dy * Math.sin(hr), eh = ((ih - R.th + 540) % 360) - 180;
            double v = vr * Math.cos(Math.toRadians(eh)) + 2.0 * ex;
            double w = wr + (vr * 25 * ey + Math.abs(vr) * 5 * Math.sin(Math.toRadians(eh))) * 57.2958;
            if (vr > 0.12 && Math.abs(vMeas) > 0.7 * vr) arm = true;
            if (arm && vr > 0.12 && Math.abs(vMeas) < 0.35 * lastVr) { if (bumpT == 0) bumpT = now; } else bumpT = 0;
            lastVr = vr;
            if (bumpT != 0 && now - bumpT > 220) { act = false; res = 6; return new double[] { 0, 0 }; }
            if (Math.hypot(dx, dy) > 0.35) { act = false; res = 4; return new double[] { 0, 0 }; }
            return new double[] { Math.max(-SIMVMAX, Math.min(SIMVMAX, v)), Math.max(-135, Math.min(135, w)) };
        }
        double curv(double p) { int i = blk; while (i < n) { double L = Math.abs(q[i * 3]) / 1000; if (L == 0) return 0; if (p <= L) return q[i * 3 + 1] / L; p -= L; i++; } return 0; }
        void next() { blk++; s = 0; hS = ih; dwellT = 0; wI = 0; if (blk >= n) { act = false; res = 1; } }
    }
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
        final SimIp ipm = new SimIp(); final NavPath np = new NavPath(); LASTNP = np; final int[] pseq = { 0 }; final double[] vref = { 0 };
        final NavCore cc = c;
        seg.onBlock = new Runnable() { public void run() { double t = Math.toRadians(RR.th), d = cc.radius + 0.06; cc.addBump(RR.x + d * Math.sin(t), RR.y + d * Math.cos(t), 0); } };
        NavPath.Field fld = new NavPath.Field() { public double clearance(double x, double y) { return cc.clearanceAt(x, y); } public boolean unknown(double x, double y) { return cc.unknownAt(x, y); } };
        NavPath.Out pout = new NavPath.Out() {
            public int path(double h0, double[] b, int nb) { ipm.load(h0, b, nb, ++pseq[0], RR, vref[0]); return pseq[0]; }
            public void abort() { ipm.act = false; ipm.res = 2; }
            public int back(double mm) { ipm.act = false; sm.start(0, mm, 150, ++seq[0], RR.th, RR); return seq[0]; }
        };
        for (int k = 0; k < maxS * 25 && (c.mode != NavCore.IDLE || SEG && sm.st != 0 && c.success && tail++ < 125 || PATH && (ipm.act || sm.st != 0) && c.success && tail++ < 125); k++) {
            now += 40;
            if (k % 3 == 0) { n = scan(R.x, R.y, R.th, f, r); c.step(now, MAP, new double[] { R.x, R.y, R.th }, true, f, r, n); }
            float[] cmd = c.mode != NavCore.IDLE ? c.control(now, R.th, w) : new float[] { 0, 0 };
            double vt = cmd[1] * 0.5, wt = cmd[0] * 120;
            if (PATH) {                                                                    // draha jako CNC
                vref[0] = v;
                if (c.mode != NavCore.IDLE && c.narrow == 0 && !c.recovering()) {
                    final double bx = R.x, by = R.y, bth = R.th; final long tn = now;
                    np.tick(now, R.x, R.y, R.th, 0, c.path, fld, c.radius, 0, c.mode == NavCore.EXPLORE, true, true, c.holding(), ipm.state(), pout,
                            new Runnable() { public void run() { double t = Math.toRadians(bth), d = cc.radius + 0.06; cc.addBump(bx + d * Math.sin(t), by + d * Math.cos(t), tn); } });
                    if (System.getProperty("mdbg") != null && np.spins > 0 && np.sends != lastSends) { lastSends = np.sends; StringBuilder sb = new StringBuilder("    P t=" + String.format(java.util.Locale.US, "%.1f th %.0f path0 %s n%d:", (now - 1000) / 1000.0, R.th, c.path.isEmpty() ? "-" : String.format(java.util.Locale.US, "%.2f,%.2f", c.path.get(0)[0], c.path.get(0)[1]), c.path.size())); for (double[] q : np.poly) sb.append(String.format(java.util.Locale.US, " %.2f,%.2f", q[0], q[1])); if (np.poly.size() > 1) { double mc = 9; double[] p0 = np.poly.get(0), p1 = np.poly.get(1); for (int z = 0; z <= 50; z++) mc = Math.min(mc, c.clearanceAt(p0[0] + (p1[0] - p0[0]) * z / 50, p0[1] + (p1[1] - p0[1]) * z / 50)); sb.append(String.format(java.util.Locale.US, " minclr01 %.3f", mc)); } sb.append(" | b:"); for (int bb = 0; bb < np.nb; bb++) sb.append(String.format(java.util.Locale.US, " [%.0f %.0f]", np.blocks[bb * 3], np.blocks[bb * 3 + 1])); System.out.println(sb); }
                    double[] o = sm.st != 0 ? sm.step(R, v, w) : ipm.step(R, v, now); vt = o[0]; wt = o[1];
                } else if (c.mode != NavCore.IDLE) {                                       // uzke misto / zotaveni: po usecich
                    ipm.act = false;
                    double e = Double.isNaN(c.hdgDes) ? Double.NaN : ((c.hdgDes - R.th + 540) % 360) - 180;
                    seg.tick(now, R.th, e, c.spdDes, c.stopAhead(R.x, R.y, seg.capM), true, sm.state(), out);
                    double[] o = sm.step(R, v, w); vt = o[0]; wt = o[1];
                } else { if (!c.success) { ipm.act = false; sm.st = 0; } double[] o = sm.st != 0 ? sm.step(R, v, w) : ipm.step(R, v, now); vt = o[0]; wt = o[1]; }
            } else if (SEG) {                                                              // jizda po usecich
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
            if (PATH) {                                                                    // telo robota (polomer) narazi do steny / skryte / pohyblive prekazky
                boolean hit = minDist(nx, ny, 0.4) < c.radius - 0.004 && minDist(nx, ny, 0.4) < minDist(R.x, R.y, 0.4);
                if (hidden != null && hitHidden(nx, ny, c.radius)) hit = true;
                if (movR > 0 && Math.hypot(nx - movX, ny - movY) < movR + c.radius && Math.hypot(nx - movX, ny - movY) < Math.hypot(R.x - movX, R.y - movY)) hit = true;
                if (hit && System.getProperty("cdbg") != null) System.out.println(String.format(java.util.Locale.US, "    C t=%.1f pos %.3f,%.3f th %.0f v %.2f w %.0f ip %b blk %d/%d sm %d np %s | %s | %s", (now - 1000) / 1000.0, R.x, R.y, R.th, v, w, ipm.act, ipm.blk, ipm.n, sm.st, NavPath.NAMES[np.state], np.info, c.state));
                if (hit) { v = 0; contacts++; } else { R.x = nx; R.y = ny; }
                if (movR > 0) { movX += movVx * 0.04; movY += movVy * 0.04; if (movY < 0.6 || movY > 5.9) movVy = -movVy; }
            } else if (!occ(world, nx, ny)) { R.x = nx; R.y = ny; }
            R.minClr = Math.min(R.minClr, minDist(R.x, R.y, 0.4));
            if (R.covered != null) {
                int ci = (int) (R.x / RES), cj = (int) (R.y / RES), rad = (int) Math.ceil(tool / 2 / RES);
                for (int dj = -rad; dj <= rad; dj++) for (int di = -rad; di <= rad; di++)
                    if (di * di + dj * dj <= rad * rad && ci + di >= 0 && cj + dj >= 0 && ci + di < W && cj + dj < H) R.covered[(cj + dj) * W + ci + di] = true;
            }
            R.time = (now - 1000) / 1000.0;
            if (PATH && System.getProperty("mdbg") != null && k % 12 == 0) System.out.println(String.format(java.util.Locale.US, "    m t=%5.1f pos %.2f,%.2f th %4.0f v %.2f w %4.0f ip %b blk %d/%d res %d sm %d np %s | %s | %s | clr %.3f nar %d rec %b", R.time, R.x, R.y, R.th, v, w, ipm.act, ipm.blk, ipm.n, ipm.res, sm.st, NavPath.NAMES[np.state], np.info, c.state, minDist(R.x, R.y, 0.4), c.narrow, c.recovering()));
            if (GDBG && k % 12 == 0) System.out.println(String.format(java.util.Locale.US, "    g t=%5.1f pos %.3f,%.3f th %3.0f nar %d gap %.3f clr %.3f cmd %.2f,%.2f | %s", R.time, R.x, R.y, R.th, c.narrow, c.nGap, minDist(R.x, R.y, 0.4), c.cmdX, c.cmdY, c.state));
            if (DBG && k % 125 == 0) System.out.println(String.format(java.util.Locale.US, "    t=%5.1f pos %.2f,%.2f th %3.0f rIdx %d/%d det %b rejoin %d xte %.2f path %d cmd %.2f,%.2f | %s %s", R.time, R.x, R.y, R.th, c.rIdx, c.route.size(), c.detour, c.rejoin, c.xte, c.path.size(), c.cmdX, c.cmdY, c.state, c.dbg));
        }
        return R;
    }

    static boolean hitHidden(double x, double y, double r) {
        for (double a = 0; a < 360; a += 15) { double px = x + r * Math.sin(Math.toRadians(a)), py = y + r * Math.cos(Math.toRadians(a)); if (occ(hidden, px, py)) return true; }
        return false;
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

        // 1e) draha jako CNC (oblouky, nejkratsi s rezervou): stejna trasa a jizda na bod
        build(); PATH = true;
        NavCore cp1 = new NavCore(); cp1.radius = 0.20; cp1.margin = 0.10; cp1.calibrate = false; cp1.usePid = false;
        cp1.goTo(7.5, 4.5);
        contacts = 0; R = drive(cp1, 0.8, 2.6, 200, 240, 0);
        System.out.println("  na bod (draha CNC): " + cp1.msg + String.format(" · %.1f s, konec %.3f m od cile, odstup min %.2f m, oblouku %d, odeslani %d, kontaktu %d, narazu %d", R.time, Math.hypot(R.x - 7.5, R.y - 4.5), R.minClr, LASTNP.arcs, LASTNP.sends, contacts, LASTNP.bumps));
        check(cp1.success && Math.hypot(R.x - 7.5, R.y - 4.5) < 0.06 && R.minClr > 0.19, "na bod drahou CNC presne a bez kolize");
        // 1f) bludiste / tunely 0,8 m: naplno, oblouky v otockach
        buildMaze();
        NavCore cm = new NavCore(); cm.radius = 0.175; cm.margin = 0.10; cm.calibrate = false; cm.usePid = false; cm.maxFwd = 0.6;
        cm.goTo(0.5, 6.45);
        contacts = 0; R = drive(cm, 0.5, 0.47, 90, 400, 0);
        double lenM = 6 * 8.6 + 0.3;
        System.out.println("  bludiste (draha CNC): " + cm.msg + String.format(" · %.0f s (prumer %.2f m/s), odstup min %.3f m, kontaktu %d, narazu %d, konec %.3f m od cile", R.time, lenM / Math.max(1, R.time), R.minClr, contacts, LASTNP.bumps, Math.hypot(R.x - 0.5, R.y - 6.45)));
        check(cm.success && R.minClr > 0.17 && contacts == 0, "bludiste projeto bez dotyku");
        check(lenM / R.time > 0.25, String.format("bludiste rychle (prumer %.2f m/s)", lenM / R.time));
        // 1g) pohybliva prekazka (clovek 0,3 m) prechazi pres trasu
        build(); movX = 4.0; movY = 5.8; movR = 0.15; movVx = 0; movVy = -0.35;
        NavCore cmv = new NavCore(); cmv.radius = 0.20; cmv.margin = 0.10; cmv.calibrate = false; cmv.usePid = false;
        cmv.goTo(7.5, 4.5);
        contacts = 0; R = drive(cmv, 0.8, 2.6, 90, 300, 0);
        System.out.println("  pohybliva prekazka: " + cmv.msg + String.format(" · %.0f s, kontaktu %d, narazu %d, konec %.3f m od cile", R.time, contacts, LASTNP.bumps, Math.hypot(R.x - 7.5, R.y - 4.5)));
        check(cmv.success && Math.hypot(R.x - 7.5, R.y - 4.5) < 0.08, "pohybliva prekazka: dojel do cile");
        movR = 0;
        // 1h) skryta prekazka (LiDAR ji nevidi): naraz, couvnuti, jina cesta
        build(); hidden = new byte[W * H]; rect(hidden, 3.4, 2.3, 3.6, 3.7);   // nizka zabrana pres celou cestu ke dverim
        NavCore ch = new NavCore(); ch.radius = 0.20; ch.margin = 0.10; ch.calibrate = false; ch.usePid = false;
        ch.goTo(7.5, 4.5);
        contacts = 0; R = drive(ch, 0.8, 3.0, 90, 400, 0);
        System.out.println("  skryta prekazka: " + ch.msg + String.format(" · %.0f s, narazu %d, kontaktu %d, konec %.3f m od cile", R.time, LASTNP.bumps, contacts, Math.hypot(R.x - 7.5, R.y - 4.5)));
        check(LASTNP.bumps >= 1 && ch.success && Math.hypot(R.x - 7.5, R.y - 4.5) < 0.08, "skryta prekazka: naraz -> couvnuti -> jinou cestou do cile");
        hidden = null; PATH = false;
        // 1i) bod s vyhledem: chodba do rohu, za rohem nezname -> zastavit v rohu, vydrz, otocka; bez neznama oblouk
        {
            NavPath vp = new NavPath();
            final boolean[] unk = { true };
            NavPath.Field lf = new NavPath.Field() {     // chodba x 0..3 (y 0,6..1,4) a nahoru x 2,6..3,4; mimo = stena
                public double clearance(double x, double y) { double a1 = Math.min(Math.min(y - 0.6, 1.4 - y), x + 1), a2 = Math.min(x - 2.6, 3.4 - x); double c1 = x <= 3.4 && y >= 0.6 && y <= 1.4 ? Math.max(a1, 0) : 0; double c2 = y >= 0.6 && y <= 5 && x >= 2.6 && x <= 3.4 ? Math.max(Math.min(a2, 5 - y), 0) : 0; return Math.max(c1, c2); }
                public boolean unknown(double x, double y) { return unk[0] && y > 1.6; }
            };
            List<double[]> lp = new ArrayList<double[]>(); lp.add(new double[] { 0.3, 1.0 }); lp.add(new double[] { 3.0, 1.0 }); lp.add(new double[] { 3.0, 4.0 });
            vp.build(0.3, 1.0, 90, lp, lf, 0.175, 0, false, true);
            boolean dwell = false; for (int b = 0; b < vp.nb; b++) if (vp.blocks[b * 3] == 0 && vp.blocks[b * 3 + 1] == 0) dwell = true;
            System.out.println("  bod s vyhledem: " + vp.info);
            check(vp.viewpoints == 1 && dwell, "roh do neznama: zastavit v rohu, vydrzet (ostre skeny), pak otocit");
            unk[0] = false; vp.build(0.3, 1.0, 90, lp, lf, 0.175, 0, false, true);
            System.out.println("  roh ve znamem: " + vp.info);
            check(vp.viewpoints == 0 && vp.arcs == 1, "roh ve znamem: plynuly oblouk bez zastaveni");
        }

        // 1j) pas stopy sirky podvozku 300 mm: rozjezd obloukem ze smeru robota, zive body LiDARu, predpoved kolize, sektory 45 st
        {
            NavPath bp = new NavPath();
            NavPath.Field open = new NavPath.Field() { public double clearance(double x, double y) { return Math.max(0, Math.min(Math.min(x + 5, 5 - x), Math.min(y + 5, 5 - y))); } public boolean unknown(double x, double y) { return false; } };
            List<double[]> sp = new ArrayList<double[]>(); sp.add(new double[] { 0, 0 }); sp.add(new double[] { 0, 3 });
            bp.build(0, 0, 90, sp, open, 0.15, 0, false, true);       // robot miri na vychod, cil na sever
            double[] b0 = bp.band.isEmpty() ? new double[4] : bp.band.get(bp.band.size() / 2);
            double bw = Math.hypot(b0[2] - b0[0], b0[3] - b0[1]);
            System.out.println("  rozjezd: " + bp.info + String.format(" · sirka pasu %.0f mm", bw * 1000));
            check(bp.startArcs == 1 && bp.spins == 0 && bp.blocks[1] < -80, "rozjezd obloukem ze smeru robota misto otocky na miste");
            check(Math.abs(bw - 0.30) < 0.005 && bp.threats.isEmpty() && bp.collideS < 0, "pas stopy 300 mm, bez hrozeb ve volnem prostoru");
            // zive body: sloupek 1 m pred robotem v ose -> stopa ho objede (body jeste nejsou v mape)
            final List<double[]> got = new ArrayList<double[]>(); final int[] rp = { 0 };
            NavPath.Out o = new NavPath.Out() { public int path(double h0, double[] b, int n) { got.add(new double[] { n }); return 7; } public void abort() { } public int back(double mm) { return 0; } };
            NavPath lp = new NavPath(); lp.onReplan = new Runnable() { public void run() { rp[0]++; } };
            float[] F = new float[80], Rr = new float[80]; int n = 0;
            for (int k = -2; k <= 2; k++) { F[n] = 1.0f; Rr[n++] = k * 0.03f; }
            lp.live(F, Rr, n, 0, 0, 0, 0.15);
            lp.tick(1000, 0, 0, 0, 0, sp, open, 0.15, 0, false, true, true, false, null, o, null);
            double maxOff = 0; for (double[] q : lp.band) maxOff = Math.max(maxOff, Math.abs((q[0] + q[2]) / 2));
            System.out.println("  zivy sloupek: " + lp.info + String.format(" · vybocen %.0f mm, kolize %.2f m", maxOff * 1000, lp.collideS));
            check(lp.collideS < 0 && maxOff > 0.15 && lp.state == NavPath.STREAM, "zivy sloupek v ose: pas ho objede se zmensenou rezervou");
            // zed z bodu pres celou sirku 0,3 m pred robotem -> stat a pozadat o nove planovani
            n = 0; for (int k = -40; k <= 40; k++) { if (n >= 80) break; F[n] = 0.30f; Rr[n++] = k * 0.03f; }
            lp.live(F, Rr, n, 0, 0, 0, 0.15); lp.reset();
            lp.tick(3000, 0, 0, 0, 0, sp, open, 0.15, 0, false, true, true, false, null, o, null);
            System.out.println("  zed pred robotem: " + lp.info);
            check(lp.state == NavPath.HOLD && rp[0] >= 1 && !lp.threats.isEmpty(), "predpovezena kolize v pasu blizko: stat, hrozba do mapy, nove planovani");
            // sektor 45 st vpravo: bod 0,35 m -> rezerva pasu ~10 cm -> zpomalit
            n = 0; F[n] = (float) (0.35 * 0.7071); Rr[n++] = (float) (0.35 * 0.7071);
            lp.live(F, Rr, n, 0, 0, 0, 0.15);
            check(lp.rsvR < 0.11 && lp.speedF < 0.5 && lp.secL > 8, String.format("bod 45 st vpravo: rezerva %.0f mm -> rychlost %.0f %%", lp.rsvR * 1000, lp.speedF * 100));
        }

        // 1k) RC auto: oblouky jen do nejmensiho polomeru, kdyz se nevejde = otocka (podvozek ji jede popojizdenim), rozjezd obloukem
        {
            NavPath cp = new NavPath(); cp.car = true; cp.rMin = 0.5; cp.rMax = 1.0; cp.startRMax = 0.9; cp.spinDeg = 10;
            NavPath.Field ell = new NavPath.Field() {           // chodba L sirky 1 m: nahoru po x = 0, pak doprava po y = 2
                public double clearance(double x, double y) {
                    double c1 = Math.min(0.5 - Math.abs(x), Math.min(y + 0.5, 2.5 - y)), c2 = Math.min(0.5 - Math.abs(y - 2), Math.min(x + 0.5, 3 - x));
                    return Math.max(0, Math.max(c1, c2)); }
                public boolean unknown(double x, double y) { return false; } };
            List<double[]> sp = new ArrayList<double[]>(); sp.add(new double[] { 0, 0 }); sp.add(new double[] { 0, 2 }); sp.add(new double[] { 2.5, 2 });
            cp.build(0, 0, 0, sp, ell, 0.15, 0, false, true);
            double minR = 99; boolean spin = false;
            for (int i = 0; i < cp.nb; i++) { double L = cp.blocks[i * 3] / 1000, T = cp.blocks[i * 3 + 1]; if (L == 0 && T != 0) spin = true; if (L > 0 && Math.abs(T) > 1) minR = Math.min(minR, L / Math.toRadians(Math.abs(T))); }
            System.out.println("  auto, chodba L: " + cp.info + String.format(" · nejmensi oblouk R %.2f m", minR));
            check(!spin && minR >= 0.5 - 1e-6 && cp.arcs >= 1, "RC auto: roh chodby L objede obloukem R >= nejmensi polomer, bez otocky na miste");
            NavPath wide = new NavPath(); wide.car = true; wide.rMin = 1.2; wide.rMax = 1.5; wide.startRMax = 1.5; wide.spinDeg = 10;
            wide.build(0, 0, 0, sp, ell, 0.15, 0, false, true);
            System.out.println("  auto s polomerem 1,2 m v chodbe 1 m: " + wide.info);
            check(wide.spins == 1 && wide.arcs == 0, "RC auto: oblouk se do chodby nevejde = otocka (v podvozku popojizdenim)");
            NavPath.Field open = new NavPath.Field() { public double clearance(double x, double y) { return Math.max(0, Math.min(Math.min(x + 6, 6 - x), Math.min(y + 6, 6 - y))); } public boolean unknown(double x, double y) { return false; } };
            List<double[]> bk = new ArrayList<double[]>(); bk.add(new double[] { 0, 0 }); bk.add(new double[] { 3, 0.5 });
            cp.build(0, 0, 0, bk, open, 0.15, 0, false, true);
            double r0 = cp.blocks[1] != 0 ? cp.blocks[0] / 1000 / Math.toRadians(Math.abs(cp.blocks[1])) : 0;
            check(cp.startArcs == 1 && cp.spins == 0 && r0 >= 0.5 - 1e-6, String.format("RC auto: rozjezd 80 st obloukem R %.2f m (ne otocka)", r0));
        }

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
