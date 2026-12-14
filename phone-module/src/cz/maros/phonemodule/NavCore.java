package cz.maros.phonemodule;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Jadro autonomni jizdy (ciste Java, testovatelne mimo Android).
 *
 * Globalne: NavPlanner na SLAM mape + cerstve body LiDARu jako prekazky (trasa / pruzkum hranic), preplanovani kazde 2 s.
 * Mistne: DWA (dynamicke okno) - kazda kombinace rychlosti a otaceni se 1,4 s dopredu nasimuluje proti aktualnim
 * bodum LiDARu (a ToF) v celem okoli robota; jede se jen bezkolizni volbou s nejlepsim skore (k bodu trasy, odstup,
 * rychlost). Nezavisly hlidac jeste overi zvoleny povel (0,6 s, s rezervou na nepresnou rychlost). V uzkych prujezdech
 * (dvere) se zpomali. Zotaveni: couvnuti (kdyz je vzadu volno), otoceni, preplanovani; ztrata polohy = stat a pomalu
 * se otacet, dokud SLAM polohu nenajde. Rychlost a otaceni podvozku se kalibruji z pohybu (SLAM).
 */
public class NavCore {

    public interface MapSource {
        double[] boundsM();
        byte[] sample(double x0, double y0, double cs, int w, int h);
    }

    public static final int IDLE = 0, GOTO = 1, EXPLORE = 2;

    // ---- parametry
    public double radius = 0.25, margin = 0.15, maxFwd = 0.35, maxTurn = 0.45, look = 0.40, stopDist = 0.35, goalTol = 0.20, unknownCost = 3;
    public boolean allowUnknown = true;
    public double vCal = 0.5, wCal = 120;      // m/s a st/s pri povelu 1.0 (kalibruje se za jizdy)
    public boolean calibrate = true;
    // ---- rizeni otaceni: kaskadovy PID s gyroskopem (vnejsi smycka kurz -> chtena rychlost, vnitrni rychlost -> povel)
    public boolean usePid = true;
    public double hKp = 2.0;        // [1/s] chtena rychlost otaceni = hKp * chyba kurzu
    public double hAcc = 200;       // [st/s2] dovolene zpomaleni pri dotaceni (profil sqrt(2*a*e) -> dobrzdi presne do cile)
    public double rKp = 0.3;        // P: chyba rychlosti otaceni
    public double rKi = 0.3;        // I [1/s]: dorovna treni, vybitou baterii, zatizeni
    public double rKd = 0.02;       // D [s]: tlumeni podle uhloveho zrychleni z gyra
    public double minTurn = 0.06;   // povel, pod kterym se podvozek neotoci (staticke treni)
    public double hTol = 3;         // [st] tolerance natoceni
    public double slew = 4;         // [1/s] nejvetsi zmena povelu zataceni za sekundu
    public double lag = 0.30;       // [s] zpozdeni podvozku (povel -> skutecne otaceni); kurz se predpovida o lag dopredu

    // ---- stav
    public int mode = IDLE;
    public String state = "stojí", msg = "";
    public double gx, gy;
    public boolean hasGoal;
    public List<double[]> path = new ArrayList<double[]>();
    public List<double[]> frontiers = new ArrayList<double[]>();
    private final List<double[]> blacklist = new ArrayList<double[]>();
    public float cmdX, cmdY;
    public double cmdV, cmdW;                  // m/s, st/s (posledni zvolene)
    public double vDes, wDes;                  // chtena rychlost (m/s) a otaceni (st/s) z planovani
    public boolean hMode;                      // drzeni / natoceni na kurz hTgt
    public double hTgt, hErr, thF, wMeas = Double.NaN, wTgt;
    public double overshoot, overshootMax;     // prestreleni posledniho natoceni a nejvetsi [st] (diagnostika)
    private double hSign, rI, wPrev = Double.NaN, dWf, uPrev;
    private long ctlT, holdSince;
    private int hRev; private double hLastWd;
    private long hStart, stallSince, lagT0;
    private double lagW;
    public boolean autoLag = true;
    public int explored, recoveries;
    public double minClear = 9;                // nejmensi odstup od prekazky (posledni krok)
    private long planFailSince;
    private long planAt, lostSince, stuckSince, recUntil, lastMoveAt;
    private int recKind;                       // 0 nic, 1 couvani, 2 otaceni, 3 hledani polohy
    private double recDir, recX = 1e9, recY;
    private double lastPx = 1e9, lastPy;
    private boolean replanNow;
    // kalibrace
    private double calX = 1e9, calY, calTh;
    private long calT;
    private float calCmdX, calCmdY;

    // ------------------------------------------------------------ prikazy

    public void goTo(double x, double y) {
        gx = x; gy = y; hasGoal = true; mode = GOTO; path.clear(); planAt = 0; planFailSince = 0; recKind = 0; recoveries = 0; lostSince = 0;
        state = "plánuji"; msg = "";
    }

    public void explore() {
        mode = EXPLORE; hasGoal = false; path.clear(); planAt = 0; blacklist.clear(); explored = 0; recKind = 0; recoveries = 0; lostSince = 0;
        state = "hledám neprozkoumané"; msg = "";
    }

    public void stop(String why) {
        mode = IDLE; path.clear(); recKind = 0;
        state = "stojí"; msg = why == null ? "" : why;
        cmdX = cmdY = 0; cmdV = cmdW = 0; vDes = wDes = 0; hMode = false; rI = 0; uPrev = 0;
    }

    private static double angDiff(double a, double b) { return ((a - b + 540) % 360) - 180; }
    private static double cl(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

    // ------------------------------------------------------------ hlavni krok (10 Hz)

    /**
     * pose = {x, y, th}; poseOk = SLAM polohu drzi; obs = body prekazek v souradnicich robota (vpred, vpravo) [m],
     * nObs = pocet. Vraci {x (zataceni), y (plyn)} pro podvozek (-1..1).
     */
    public float[] step(long now, MapSource map, double[] pose, boolean poseOk, float[] obsF, float[] obsR, int nObs) {
        if (mode == IDLE) return out(0, 0);
        double px = pose[0], py = pose[1], th = pose[2];
        calibrateFrom(now, px, py, th);
        // --- zakladni odstup (pro zobrazeni a hlidani)
        minClear = 9;
        for (int i = 0; i < nObs; i++) minClear = Math.min(minClear, Math.hypot(obsF[i], obsR[i]));
        // --- ztrata polohy: stat, pak pomalu otacet (LiDAR uvidi vic a SLAM polohu najde)
        if (!poseOk) {
            if (lostSince == 0) lostSince = now;
            long t = now - lostSince;
            if (t < 1000) { state = "nejistá poloha – stojím"; return out(0, 0); }
            if (t > 12000) { stop("ztratil jsem polohu (SLAM ji 12 s nenašel)"); return out(0, 0); }
            state = "hledám polohu – pomalu se otáčím";
            return rotateSafe(obsF, obsR, nObs, 25) ? out(25 / wCal, 0) : out(0, 0);
        }
        lostSince = 0;
        // --- (pre)planovani
        if (path.isEmpty() || now - planAt > 2000 || replanNow) {
            planAt = now; replanNow = false;
            NavPlanner p = planner(map, px, py, th, obsF, obsR, nObs);
            if (mode == EXPLORE) {
                frontiers = p.frontiers(Math.max(3, (int) Math.round(0.3 / p.cs)));
                double[] ch = new double[2];
                List<double[]> np = p.explore(px, py, blacklist, ch);
                if (np == null) {
                    String r = p.reason;
                    if (!frontiers.isEmpty() && (planFailSince == 0 || now - planFailSince < 8000)) {   // hranice jsou, jen ted nedosazitelne (stojim ve dverich…) – chvili zkouset
                        if (planFailSince == 0) planFailSince = now;
                        state = "hranice teď nedosažitelné, zkouším znovu"; msg = r; path.clear(); return out(0, 0);
                    }
                    planFailSince = 0; stop(r); state = "mapování skončilo"; return out(0, 0);
                }
                planFailSince = 0;
                if (!hasGoal || Math.hypot(ch[0] - gx, ch[1] - gy) > 0.3) { gx = ch[0]; gy = ch[1]; hasGoal = true; explored++; }
                path = np;
            } else {
                List<double[]> np = p.plan(px, py, gx, gy);
                if (np == null) {
                    if (planFailSince == 0) planFailSince = now;
                    if (now - planFailSince > 10000) { stop(p.reason); return out(0, 0); }
                    state = "nelze naplánovat, zkouším znovu"; msg = p.reason; path.clear(); return out(0, 0);
                }
                planFailSince = 0;
                path = np; msg = "";
            }
        }
        // --- cil
        double[] end = path.get(path.size() - 1);
        double dEnd = Math.hypot(end[0] - px, end[1] - py);
        if (dEnd < goalTol) {
            if (mode == EXPLORE) { path.clear(); planAt = 0; hasGoal = false; state = "hranice dosažena, hledám další"; return out(0, 0); }
            double dg = Math.hypot(gx - px, gy - py);
            stop(dg < goalTol + 0.05 ? "cíl dosažen" : String.format(Locale.US, "dojel jsem k nejbližšímu bezpečnému místu (%.1f m od cíle)", dg));
            state = "v cíli";
            return out(0, 0);
        }
        // --- bod trasy pred robotem (dohled roste s rychlosti)
        double lk = cl(look + Math.abs(cmdV) * 0.6, look, look * 2.5);
        double[] tgt = lookahead(px, py, lk, end);
        // cil v souradnicich robota
        double thB = th + (usePid && !Double.isNaN(wMeas) ? wMeas * lag : 0);     // kurz za dobu zpozdeni podvozku
        double t = Math.toRadians(thB), s = Math.sin(t), c = Math.cos(t);
        double dx = tgt[0] - px, dy = tgt[1] - py;
        double tf = dx * s + dy * c, tr = dx * c - dy * s;
        double tBear = Math.toDegrees(Math.atan2(tr, tf));
        // --- probihajici zotaveni
        if (recKind != 0 && now < recUntil) {
            if (recKind == 1) { if (rearClear(obsF, obsR, nObs)) { state = "couvám (zotavení)"; return out(0, -0.12 / vCal); } recKind = 2; recUntil = now + 2500; }
            if (recKind == 2) {
                state = "otáčím se (zotavení)";
                if (Math.abs(tBear) < hTol + 5) { recKind = 0; replanNow = true; }
                else if (rotateSafe(obsF, obsR, nObs, 30)) return turnTo(thB + tBear, th);
                else { recKind = 0; }
            }
        } else if (recKind != 0) { recKind = 0; replanNow = true; }
        // --- DWA
        double[] best = dwa(obsF, obsR, nObs, tf, tr, tBear);
        if (best == null) {
            if (Math.abs(tBear) > 20 && clearance(obsF, obsR, nObs, 0, 0, 0, 0, null) > radius * 0.85) { state = "natáčím se k trase"; return turnTo(thB + tBear, th); }
            return recover(now, "žádná bezpečná trajektorie", obsF, obsR, nObs);
        }
        if (Math.hypot(px - recX, py - recY) > 1.0) { recoveries = 0; recX = px; recY = py; }      // pokrok: pocitadlo zotaveni od nuly
        // --- zaseknuti: jedu, ale nehybu se
        if (Math.hypot(px - lastPx, py - lastPy) > 0.08 || Math.abs(best[0]) < 0.03) { lastPx = px; lastPy = py; lastMoveAt = now; }
        if (now - lastMoveAt > 5000) { lastMoveAt = now; return recover(now, "robot se nehýbe (zaseknutý?)", obsF, obsR, nObs); }
        // --- hlidac (nezavisly): 0,6 s dopredu s rezervou 30 % na rychlost
        double nowClr = clearance(obsF, obsR, nObs, 0, 0, 0, 0, null);
        if (best[0] > 0 && collides(obsF, obsR, nObs, best[0] * 1.3, best[1], 0.6, Math.max(radius * 0.85, Math.min(radius + 0.02, nowClr - 0.015)))) {
            best[0] = 0;
            if (!rotateSafe(obsF, obsR, nObs, Math.abs(best[1]))) best[1] = 0;
            state = "hlídač: zastavení před překážkou";
        } else {
            state = mode == EXPLORE ? "mapuji (hranice " + explored + ")" : "jedu k cíli";
            if (best[2] < 0.15) state += " – úzký průjezd, pomalu";
        }
        cmdV = best[0]; cmdW = best[1];
        return out(best[1] / wCal, best[0] / vCal);
    }

    /** Chtene otaceni (x, podil wCal) a plyn (y, podil vCal); skutecny povel spocita control(). */
    private float[] out(double x, double y) {
        hMode = false;
        wDes = cl(x, -1, 1) * wCal; vDes = cl(y, -1, 1) * vCal;
        if (x == 0 && y == 0) { cmdX = cmdY = 0; rI = 0; uPrev = 0; }
        return new float[] { cmdX, cmdY };
    }

    /** Natoceni na mistě na absolutni kurz (st) – dobrzdi profilem a PID bez prestreleni. */
    private float[] turnTo(double heading, double th) {
        double t = ((heading % 360) + 360) % 360;
        if (!hMode || Math.abs(angDiff(t, hTgt)) > 2) { hSign = Math.signum(angDiff(t, th)); overshoot = 0; thF = th; hRev = 0; hLastWd = 0; hStart = 0; }
        hMode = true; hTgt = t; vDes = 0; wDes = 0;
        return new float[] { cmdX, cmdY };
    }

    /** Pomocna: kurz SLAM posunuty o otoceni z gyra od okamziku skenu (odstrani zpozdeni SLAM). */
    public static double fuseHeading(double slamTh, double yawAtScan, double yawNow, double gyroScale, double gyroBias, double secSinceScan) {
        if (gyroScale == 0 || Double.isNaN(yawAtScan) || Double.isNaN(yawNow)) return slamTh;
        double d = ((yawNow - yawAtScan) - gyroBias * secSinceScan) * gyroScale;
        return ((slamTh + d) % 360 + 360) % 360;
    }

    /**
     * Rizeni (casteji nez step, typicky 25 Hz): th = kurz (nejlepe fuseHeading), w = rychlost otaceni z gyra [st/s ve smyslu kurzu]
     * nebo NaN. Vraci {zataceni, plyn} pro podvozek.
     */
    public float[] control(long now, double th, double w) {
        double dt = ctlT == 0 ? 0.04 : cl((now - ctlT) / 1000.0, 0.005, 0.3);
        ctlT = now; thF = th; wMeas = w;
        boolean gyro = !Double.isNaN(w);
        if (mode == IDLE || (!hMode && wDes == 0 && vDes == 0)) { rI = 0; uPrev = 0; wPrev = w; cmdX = cmdY = 0; return new float[] { 0, 0 }; }
        double y = vDes / vCal, wd = wDes;
        if (hMode) {
            double e = angDiff(hTgt, th);
            hErr = e;
            double wNow = gyro ? w : wTgt;                                   // bez gyra: odhad z posledniho chteneho otaceni
            double ep = angDiff(hTgt, th + wNow * lag);                     // chyba za dobu zpozdeni: brzdi se driv
            if (Math.abs(ep) < hTol * 2) rI *= 0.5;
            if (hSign != 0 && e * hSign < 0) { overshoot = Math.max(overshoot, Math.abs(e)); overshootMax = Math.max(overshootMax, overshoot); }
            double tol = hTol * (1 + 0.75 * Math.min(4, hRev));                // kmitani kolem cile (podvozek neumi tak maly krok): tolerance roste
            if (hStart == 0) hStart = now;
            if (now - hStart > 8000 || (Math.abs(e) < 2 * tol && gyro && Math.abs(w) < 2 && now - hStart > 1500 && Math.abs(uPrev) >= minTurn && stallSince > 0 && now - stallSince > 1500)) {
                hMode = false; holdSince = 0; rI = 0; uPrev = 0; wPrev = w; cmdX = 0; cmdY = (float) cl(y, -1, 1);   // dal to nejde / zaseknute: staci
                return new float[] { cmdX, cmdY };
            }
            boolean calm = Math.abs(e) < tol && (!gyro || Math.abs(w) < 5) && Math.abs(uPrev) < Math.max(minTurn, 0.05);
            if (!calm) holdSince = 0; else if (holdSince == 0) holdSince = now;
            if (calm && now - holdSince >= lag * 1000) {                      // klidne po celou dobu zpozdeni -> hotovo
                hMode = false; holdSince = 0; wDes = 0; rI = 0; uPrev = 0; wPrev = w; cmdX = 0; cmdY = (float) cl(y, -1, 1);
                return new float[] { cmdX, cmdY };
            }
            if (!usePid) wd = Math.signum(e) * 30;
            else {
                double a = Math.abs(ep), lim = maxTurn * wCal;
                double gs = Math.min(1, 0.35 / lag);                            // vetsi zpozdeni = mekci regulace (stabilita)
                wd = Math.abs(e) < tol && Math.abs(ep) < tol ? 0 : Math.signum(ep) * Math.min(Math.min(lim, hKp * gs * a), Math.sqrt(2 * hAcc * gs * a));
            }
        }
        wTgt = wd;
        if (hMode && wd != 0) { if (hLastWd != 0 && Math.signum(wd) != Math.signum(hLastWd)) { hRev++; minTurn = Math.max(0.02, minTurn - 0.005); } hLastWd = wd; }
        double u;
        if (!usePid || !gyro) { u = wd / wCal; rI = 0; }
        else {
            double er = wd - w;
            if (Double.isNaN(wPrev)) wPrev = w;
            double acc = (w - wPrev) / dt; wPrev = w;
            dWf += (acc - dWf) * 0.4;
            rI = cl(rI + rKi * er * dt, -0.3 * wCal, 0.3 * wCal);
            if (Math.abs(wd) < 1) rI *= 0.7;
            double gs = Math.min(1, 0.35 / lag);
            u = (wd + rKp * gs * er + rI * gs - rKd * dWf) / wCal;
            if (Math.abs(wd) > 4 && Math.abs(u) < minTurn && u * wd > 0) u = Math.signum(wd) * minTurn;
            if (wd == 0 && Math.abs(u) < minTurn) u = 0;                     // v cili: necukat pod prahem treni
            // uceni prahu treni: povel na prahu, a gyro nic -> prah nahoru; kmitani -> dolu
            if (Math.abs(wd) > 4 && Math.abs(w) < 1.5 && Math.abs(u) >= minTurn - 1e-6) {
                if (stallSince == 0) stallSince = now;
                else if (now - stallSince > 400) { minTurn = Math.min(0.35, minTurn + 0.01); stallSince = now; }
            } else stallSince = 0;
            // kalibrace otaceni z gyra (otaceni na miste, ustalene)
            if (calibrate && Math.abs(u) > 0.2 && Math.abs(y) < 0.05 && Math.abs(dWf) < 40 && w * u > 0) {
                double k = w / u; if (k > 20 && k < 600) wCal = cl(wCal * 0.98 + k * 0.02, 20, 360);
            }
        }
        // uceni zpozdeni: od rozjezdu otaceni (povel skokem z nuly) do okamziku, kdy gyro ukaze polovinu chtene rychlosti
        if (gyro && autoLag) {
            if (lagT0 == 0 && Math.abs(uPrev) < 0.03 && Math.abs(u) > 0.15 && Math.abs(w) < 3 && Math.abs(y) < 0.05) { lagT0 = now; lagW = 0.5 * Math.abs(u) * wCal; }
            else if (lagT0 != 0) {
                if (Math.abs(u) < 0.08 || Math.abs(y) >= 0.05 || now - lagT0 > 1500) lagT0 = 0;
                else if (Math.abs(w) >= lagW && w * u > 0) { double m = (now - lagT0) / 1000.0 + 0.05; lag = cl(lag * 0.7 + m * 0.3, 0.08, 0.8); lagT0 = 0; }
            }
        }
        double du = slew * dt;
        u = cl(cl(u, uPrev - du, uPrev + du), -1, 1); uPrev = u;
        cmdX = (float) u; cmdY = (float) cl(y, -1, 1);
        return new float[] { cmdX, cmdY };
    }

    private double[] lookahead(double px, double py, double lk, double[] end) {
        // nejblizsi usek trasy, pak dal po trase o lk
        int bi = 0; double bd = 1e9, bt = 0;
        for (int i = 1; i < path.size(); i++) {
            double[] a = path.get(i - 1), b = path.get(i);
            double vx = b[0] - a[0], vy = b[1] - a[1], L2 = vx * vx + vy * vy;
            double u = L2 < 1e-9 ? 0 : cl(((px - a[0]) * vx + (py - a[1]) * vy) / L2, 0, 1);
            double d = Math.hypot(a[0] + vx * u - px, a[1] + vy * u - py);
            if (d < bd) { bd = d; bi = i; bt = u; }
        }
        if (path.size() < 2) return end;
        double rem = lk;
        double[] a = path.get(bi - 1), b = path.get(bi);
        double x = a[0] + (b[0] - a[0]) * bt, y = a[1] + (b[1] - a[1]) * bt;
        for (int i = bi; i < path.size(); i++) {
            double[] q = path.get(i);
            double L = Math.hypot(q[0] - x, q[1] - y);
            if (L >= rem) return new double[] { x + (q[0] - x) * rem / L, y + (q[1] - y) * rem / L };
            rem -= L; x = q[0]; y = q[1];
        }
        return end;
    }

    // ------------------------------------------------------------ DWA

    /** Odstup trajektorie (v [m/s], w [st/s], T [s]) od prekazek; < 0 = kolize (vzdalenost < r). */
    private double clearance(float[] f, float[] r, int n, double v, double w, double T, double rr, double[] endOut) {
        double x = 0, y = 0, a = 0, dt = 0.1, minD = 9;
        int steps = (int) Math.ceil(T / dt);
        for (int k = 0; k <= steps; k++) {
            if (k > 0) { a += Math.toRadians(w) * dt; x += v * Math.cos(a) * dt; y += v * Math.sin(a) * dt; }
            for (int i = 0; i < n; i++) {
                double ddx = f[i] - x, ddy = r[i] - y;
                if (Math.abs(ddx) > minD || Math.abs(ddy) > minD) continue;
                double d = Math.sqrt(ddx * ddx + ddy * ddy);
                if (d < minD) { minD = d; if (minD < rr) return -1; }
            }
        }
        if (endOut != null) { endOut[0] = x; endOut[1] = y; endOut[2] = Math.toDegrees(a); }
        return minD;
    }

    private boolean collides(float[] f, float[] r, int n, double v, double w, double T, double rr) { return clearance(f, r, n, v, w, T, rr, null) < 0; }

    /** Otoceni na miste je bezpecne (nic uvnitr kruhu robota + rezerva). */
    private boolean rotateSafe(float[] f, float[] r, int n, double w) {
        for (int i = 0; i < n; i++) if (Math.hypot(f[i], r[i]) < radius * 0.85) return false;   // kruhovy robot: otoceni nic nezmeni, jen pojistka
        return true;
    }

    private boolean rearClear(float[] f, float[] r, int n) {
        for (int i = 0; i < n; i++) if (f[i] < 0 && f[i] > -(radius + 0.3) && Math.abs(r[i]) < radius + 0.05) return false;
        return true;
    }

    /** {v, w, odstup} nejlepsi bezkolizni volby, nebo null. */
    private double[] dwa(float[] f, float[] r, int n, double tf, double tr, double tBear) {
        double vmax = maxFwd * vCal, wmax = maxTurn * wCal;
        double tDist = Math.hypot(tf, tr);
        // prah kolize: radius + 3 cm; kdyz uz je robot bliz (dvere, roh), staci se dal nepriblizovat - pevna pojistka 85 % radiusu
        double now0 = clearance(f, r, n, 0, 0, 0, 0, null);
        double thr = Math.max(radius * 0.85, Math.min(radius + 0.03, now0 - 0.01));
        double bestS = -1e9;
        double[] best = null, end = new double[3];
        int NV = 6, NW = 13;
        for (int iv = 0; iv <= NV; iv++) {
            double v = vmax * iv / NV;
            for (int iw = 0; iw < NW; iw++) {
                double w = -wmax + 2 * wmax * iw / (NW - 1);
                double T = 1.4;
                // kolize s rezervou na nepresnou kalibraci rychlosti (+30 %)
                double clr = clearance(f, r, n, v * 1.3, w, T, thr, end);
                if (clr < 0) continue;
                clearance(f, r, n, v, w, T, 0, end);
                // vzdalenost konce k bodu trasy a natoceni k nemu
                double ex = tf - end[0], ey = tr - end[1];
                double dEnd = Math.hypot(ex, ey);
                double headErr = Math.abs(angDiff(Math.toDegrees(Math.atan2(tr - end[1], tf - end[0])), end[2]));
                if (dEnd < 0.05) headErr = 0;
                double free = Math.min(clr - radius, 0.6);
                // v uzkem miste pomalu (rychlost nad povoleny strop je zakazana)
                double vCap = vmax * cl((clr - radius) / 0.35, 0.25, 1.0);
                if (v > vCap + 1e-6) continue;
                double sc = -2.0 * dEnd - 0.012 * headErr + 1.2 * free + 0.4 * v / Math.max(0.05, vmax);
                if (tDist < 0.5) sc -= 0.8 * v;                    // u cile zpomalit
                if (Math.abs(tBear) > 60 && v > 0) sc -= 1.5 * v;   // nejdriv se natocit
                if (sc > bestS) { bestS = sc; best = new double[] { v, w, clr - radius }; }
            }
        }
        return best;
    }

    private float[] recover(long now, String why, float[] f, float[] r, int n) {
        recoveries++;
        replanNow = true;
        if (recoveries > 6) {
            if (mode == EXPLORE) { blacklist.add(new double[] { gx, gy }); hasGoal = false; path.clear(); recoveries = 0; state = "hranice nedosažitelná, zkouším jinou"; return out(0, 0); }
            stop("cesta neprůjezdná (" + why + ")");
            return out(0, 0);
        }
        recKind = rearClear(f, r, n) ? 1 : 2;
        recUntil = now + (recKind == 1 ? 1500 : 3000);
        state = "zotavení: " + why;
        return out(0, 0);
    }

    // ------------------------------------------------------------ planovani

    private NavPlanner planner(MapSource map, double px, double py, double th, float[] f, float[] r, int n) {
        double tx = mode == GOTO ? gx : px, ty = mode == GOTO ? gy : py;
        double[] b = map.boundsM();
        double x0 = Math.min(px, tx), y0 = Math.min(py, ty), x1 = Math.max(px, tx), y1 = Math.max(py, ty);
        if (b != null) { x0 = Math.min(x0, b[0]); y0 = Math.min(y0, b[1]); x1 = Math.max(x1, b[2]); y1 = Math.max(y1, b[3]); }
        x0 -= 2; y0 -= 2; x1 += 2; y1 += 2;
        double cs = 0.10;
        while ((x1 - x0) / cs * (y1 - y0) / cs > 400000) cs *= 1.5;
        int w = (int) Math.ceil((x1 - x0) / cs), h = (int) Math.ceil((y1 - y0) / cs);
        byte[] g = map.sample(x0, y0, cs, w, h);
        // cerstve prekazky z LiDARu (jeste nemusi byt v mape)
        double t = Math.toRadians(th), s = Math.sin(t), c = Math.cos(t);
        for (int i = 0; i < n; i++) {
            double wx = px + f[i] * s + r[i] * c, wy = py + f[i] * c - r[i] * s;
            int ix = (int) Math.floor((wx - x0) / cs), iy = (int) Math.floor((wy - y0) / cs);
            if (ix >= 0 && iy >= 0 && ix < w && iy < h) g[iy * w + ix] = 2;
        }
        NavPlanner p = new NavPlanner(g, x0, y0, cs, w, h);
        p.radius = radius; p.margin = margin; p.unknownCost = unknownCost; p.allowUnknown = allowUnknown;
        return p;
    }

    // ------------------------------------------------------------ kalibrace rychlosti a otaceni

    private void calibrateFrom(long now, double px, double py, double th) {
        if (!calibrate) return;
        if (calX > 1e8 || Math.abs(calCmdX - cmdX) > 0.05 || Math.abs(calCmdY - cmdY) > 0.05) { calX = px; calY = py; calTh = th; calT = now; calCmdX = cmdX; calCmdY = cmdY; return; }
        double dt = (now - calT) / 1000.0;
        if (dt < 1.0) return;
        double t = Math.toRadians(calTh);
        double fwd = (px - calX) * Math.sin(t) + (py - calY) * Math.cos(t);
        double rot = angDiff(th, calTh);
        if (Math.abs(cmdY) > 0.15 && Math.abs(cmdX) < 0.1) { double v = fwd / dt / cmdY; if (v > 0.05 && v < 3) vCal = cl(vCal * 0.8 + v * 0.2, 0.1, 2); }
        if (!usePid && Math.abs(cmdX) > 0.15 && Math.abs(cmdY) < 0.05) { double w = rot / dt / cmdX; if (w > 10 && w < 600) wCal = cl(wCal * 0.8 + w * 0.2, 20, 360); }
        calX = px; calY = py; calTh = th; calT = now;
    }
}
