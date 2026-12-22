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

    public static final int IDLE = 0, GOTO = 1, EXPLORE = 2, FOLLOW = 3;

    // ---- jizda po trase (FOLLOW): robot drzi caru trasy (ne jen body), bocni odchylka, objizdka a navrat na trasu
    public final List<double[]> route = new ArrayList<double[]>();     // zhustena trasa (po followStep m)
    public boolean routeLoop, detour;
    public int rIdx, rejoin = -1, laps, detours;
    public double xte, xteMax, xteSum, routeHdgErr, routeLen;          // bocni odchylka [m], odchylka kurzu od smeru trasy [st]
    private int xteN;
    public double followStep = 0.15, rejoinTol = 0.35, offRouteM = 0.9;

    // ---- parametry
    // ---- vystup pro podvozek s vlastnim drzenim smeru (IMU): chteny kurz (souradnice SLAM) a rychlost [m/s]
    public double hdgDes = Double.NaN, spdDes;
    private double thStep; private boolean hdgSet;
    public double sideTol = 0.005, narrowTol = 0.07, narrowSpeed = 0.07;   // bocni rezerva [m]; uzke misto = vule < narrowTol; rychlost v nem [m/s]
    /** Pod dohledem (obsluha u robota): mensi rezerva od prekazek, vic pokusu o zotaveni, delsi cekani na plan - nekonci hned. */
    public boolean supervised = true;
    private long failMs() { return supervised ? 30000 : 10000; }
    private int maxRec() { return supervised ? 15 : 6; }
    public double radius = 0.15, margin = 0.12, maxFwd = 0.35, maxTurn = 0.45, look = 0.40, stopDist = 0.35, goalTol = 0.20, unknownCost = 3;
    public boolean allowUnknown = true;
    public double vCal = 0.5, wCal = 120;      // m/s a st/s pri povelu 1.0 (kalibruje se za jizdy)
    /** Rychlost autonomie 0,1-3 (10-300 %, nad 1 = overdrive): podvozek dostane vykon x ovd (povel "k"), navigace pocita s rychlosti vCal x ovd. */
    public double ovd = 1.0;
    public double vce() { return vCal * ovd; }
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

    /** Jizda po trase (body v m SLAM): drzi caru, mezi body nezastavuje, prekazku objede a vrati se na trasu; loop = dokola. */
    public void follow(List<double[]> pts, boolean loop) {
        route.clear(); routeLen = 0;
        for (int i = 0; i < pts.size(); i++) {
            double[] b = pts.get(i);
            if (i == 0) { route.add(new double[] { b[0], b[1] }); continue; }
            double[] a = pts.get(i - 1); double L = Math.hypot(b[0] - a[0], b[1] - a[1]); routeLen += L;
            int n = Math.max(1, (int) Math.ceil(L / followStep));
            for (int k = 1; k <= n; k++) route.add(new double[] { a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n });
        }
        if (route.size() < 2) { if (route.size() == 1) goTo(route.get(0)[0], route.get(0)[1]); return; }
        routeLoop = loop; rIdx = 0; rejoin = -1; detour = false; laps = 0; detours = 0; xte = 0; xteMax = 0; xteSum = 0; xteN = 0; routeHdgErr = 0;
        double[] e = route.get(route.size() - 1); gx = e[0]; gy = e[1]; hasGoal = true;
        mode = FOLLOW; path.clear(); planAt = 0; planFailSince = 0; recKind = 0; recoveries = 0; lostSince = 0; started = false; fwX = 1e9; fwTries = 0; skips = 0;
        state = "jedu na začátek trasy"; msg = "";
    }

    public String dbg = "";
    private boolean started;                     // robot uz je na trase (pred tim se k ni dojizdi)
    // ---- prujezd uzkym mistem (vule do narrowTol): zastavit pred vjezdem, natocit do osy, projet stredem podle lidaru
    public int narrow;                           // 0 ne, 1 k vjezdu, 2 natoceni, 3 prujezd
    public double nEx, nEy, nXx, nXy, nHdg, nGap = Double.NaN;
    private long nT;
    public int narrowPassed; private int nRe, nTight, nS; private boolean nFixed;
    private double nE0x, nE0y, nH0, nLen; private final double[][] nSam = new double[10][];
    private long zeroSince;
    private double fwX = 1e9, fwY; private long fwT; private int fwIdx, fwTries, skips;

    public double progress() { return route.size() < 2 ? 0 : Math.min(1, rIdx / (double) (route.size() - 1)); }
    public double xteAvg() { return xteN == 0 ? 0 : xteSum / xteN; }

    /** Postup po trase: nejblizsi bod jen kousek dopredu (soubezne pasy pokryti 20 cm vedle se nepreskoci). */
    private void followProgress(double px, double py, double th) {
        int n = route.size();
        if (detour && rejoin >= 0) {                     // objizdka konci, jakmile je robot zpet na care trasy za prekazkou
            for (int k = -3; k <= 12; k++) {
                int j = rejoin + k; if (j < 0) continue; if (j >= n) { if (!routeLoop) break; j %= n; }
                if (Math.hypot(route.get(j)[0] - px, route.get(j)[1] - py) < rejoinTol * 0.8) { detour = false; rIdx = j; started = true; replanNow = true; break; }
            }
        }
        int lo = Math.max(0, rIdx - 1), hi = Math.min(n - 1, rIdx + (int) Math.ceil((started ? 1.0 : offRouteM + 0.5) / followStep));
        int bi = rIdx; double bd = 1e9;
        for (int i = lo; i <= hi; i++) { double d = Math.hypot(route.get(i)[0] - px, route.get(i)[1] - py); if (d < bd) { bd = d; bi = i; } }
        if (bd < offRouteM && bi > rIdx) rIdx = bi;
        // bocni odchylka od useku kolem postupu a smer trasy
        double best = 1e9, dir = 0;
        for (int i = Math.max(1, rIdx - 1); i <= Math.min(n - 1, rIdx + 2); i++) {
            double[] a = route.get(i - 1), b = route.get(i);
            double vx = b[0] - a[0], vy = b[1] - a[1], L2 = vx * vx + vy * vy;
            double u = L2 < 1e-9 ? 0 : cl(((px - a[0]) * vx + (py - a[1]) * vy) / L2, 0, 1);
            double d = Math.hypot(a[0] + vx * u - px, a[1] + vy * u - py);
            if (d < best) { best = d; dir = Math.toDegrees(Math.atan2(vx, vy)); }
        }
        xte = best;
        routeHdgErr = angDiff(th, dir);
        if (started && !detour) { xteSum += xte; xteN++; xteMax = Math.max(xteMax, xte); }
        if (!started && xte < rejoinTol) started = true;
    }

    /** Bod trasy lk metru pred projekci robota na trasu (pure pursuit); pri hlidce se trasa toci dokola. */
    private double[] followLookahead(double px, double py, double lk) {
        int n = route.size();
        int i = Math.max(1, Math.min(n - 1, rIdx + 1));
        double[] a = route.get(i - 1), b = route.get(i);
        double vx = b[0] - a[0], vy = b[1] - a[1], L2 = vx * vx + vy * vy;
        double u = L2 < 1e-9 ? 0 : cl(((px - a[0]) * vx + (py - a[1]) * vy) / L2, 0, 1);
        double x = a[0] + vx * u, y = a[1] + vy * u, rem = lk;
        for (int k = 0; k < n * 2; k++) {
            int j = i + k;
            if (j >= n) { if (!routeLoop) return route.get(n - 1); j %= n; }
            double[] q = route.get(j);
            double L = Math.hypot(q[0] - x, q[1] - y);
            if (L >= rem) return new double[] { x + (q[0] - x) * rem / L, y + (q[1] - y) * rem / L };
            rem -= L; x = q[0]; y = q[1];
            // ostra zatacka (> 50 st, konec pasu pokryti): dohled konci v rohu -> robot dojede az do rohu, otoci se na miste
            if (cornerAt(j) && Math.hypot(q[0] - px, q[1] - py) > 0.06) return q;
        }
        return route.get(n - 1);
    }

    /**
     * Draha [m] po planu od robota k nejblizsimu mistu, kde ma podvozek zastavit: ostry roh (zmena smeru > 40 st na useku >= 0,15 m,
     * aby schody mrizky A* nebyly rohy) nebo cil / konec trasy. Nejvys cap (dal se usek obnovi z polohy SLAM). Pro jizdu po usecich.
     */
    public double stopAhead(double px, double py, double cap) {
        List<double[]> L = path; int n = L.size();
        if (n < 2) return hasGoal && mode != FOLLOW ? Math.min(cap, Math.hypot(gx - px, gy - py)) : cap;
        int bi = 0; double bd = 1e9;
        for (int i = 0; i < n; i++) { double d = Math.hypot(L.get(i)[0] - px, L.get(i)[1] - py); if (d < bd) { bd = d; bi = i; } }
        double acc = 0, accM = 0, x = px, y = py, mx = px, my = py, prevH = Double.NaN;
        for (int j = bi + 1; j < n; j++) {
            double[] q = L.get(j);
            acc += Math.hypot(q[0] - x, q[1] - y); x = q[0]; y = q[1];
            if (acc >= cap) return cap;
            if (Math.hypot(x - mx, y - my) >= 0.15) {                 // milnik: smer useku
                double h = Math.toDegrees(Math.atan2(x - mx, y - my));
                if (!Double.isNaN(prevH) && Math.abs(angDiff(h, prevH)) > 40) return accM;   // roh = zacatek tohoto useku
                prevH = h; mx = x; my = y; accM = acc;
            }
        }
        boolean endStop = mode != FOLLOW || detour ? true : !routeLoop && Math.hypot(x - route.get(route.size() - 1)[0], y - route.get(route.size() - 1)[1]) < 0.05;
        if (mode == FOLLOW && detour) endStop = false;                 // konec objizdky = navrat na trasu, jet dal
        return endStop ? acc : cap;
    }

    /** Je v bode trasy j ostra zatacka (smer se meni o vic nez 50 st)? */
    private boolean cornerAt(int j) {
        int n = route.size();
        if (j <= 0 || j >= n - 1) return false;
        double[] a = route.get(j - 1), b = route.get(j), c = route.get(j + 1);
        double h1 = Math.toDegrees(Math.atan2(b[0] - a[0], b[1] - a[1])), h2 = Math.toDegrees(Math.atan2(c[0] - b[0], c[1] - b[1]));
        return Math.abs(angDiff(h2, h1)) > 50;
    }

    /** Planovani jizdy po trase: okno trasy pred robotem, nebo objizdka (A*) k bodu trasy za prekazkou. Vraci false = stop. */
    private boolean planFollow(long now, NavPlanner p, double px, double py) {
        int n = route.size();
        if (detour) {
            double[] rj = route.get(rejoin);
            if (Math.hypot(rj[0] - px, rj[1] - py) < rejoinTol) { detour = false; rIdx = rejoin; started = true; }
        }
        if (!detour) {
            if (!started) { rejoin = rIdx; }                                          // jeste neni na trase: dojet na jeji zacatek (A*)
            else {
                // zablokovana trasa 2 m pred robotem (prekazka z LiDARu nebo mapy)?
                int ahead = (int) Math.ceil(2.0 / followStep), blocked = -1;
                for (int k = 1; k <= ahead; k++) {
                    int j = rIdx + k; if (j >= n) { if (!routeLoop) break; j %= n; }
                    double[] q = route.get(j);
                    if (p.clearance(q[0], q[1]) + p.slack() < radius - 0.01) { blocked = j; break; }       // opravdu neprujezdne (mrizka se lisi o pul bunky)
                }
                if (blocked < 0) { path = window(); return true; }
                // prvni bod za prekazkou, kde je zase volno (3 body po sobe)
                int ok = 0, rj = -1;
                for (int k = 1; k < n; k++) {
                    int j = blocked + k; if (j >= n) { if (!routeLoop) break; j %= n; }
                    double[] q = route.get(j);
                    if (p.clearance(q[0], q[1]) >= radius + margin) { if (++ok >= 4) { rj = j; break; } } else ok = 0;
                }
                if (rj < 0) {
                    if (planFailSince == 0) planFailSince = now;
                    if (now - planFailSince > failMs()) { stop("zbytek trasy je za překážkou – neprůjezdné"); return false; }
                    state = "trasa zablokovaná, čekám"; path = window(); return true;
                }
                rejoin = rj; detours++;
            }
            detour = true;
        }
        double[] rj = route.get(rejoin);
        List<double[]> np = p.plan(px, py, rj[0], rj[1]);
        if (np == null) {
            if (planFailSince == 0) planFailSince = now;
            if (now - planFailSince > failMs()) { stop("objížďka nejde naplánovat: " + p.reason); return false; }
            state = "objížďku nelze naplánovat, zkouším znovu"; msg = p.reason; path.clear(); return true;
        }
        planFailSince = 0;
        path = np;
        return true;
    }

    /** Okno trasy od postupu ~6 m dopredu (zobrazeni). */
    private List<double[]> window() {
        List<double[]> w = new ArrayList<double[]>();
        int n = route.size(), m = (int) Math.ceil(6.0 / followStep);
        for (int k = -1; k <= m; k++) { int j = rIdx + k; if (j < 0) continue; if (j >= n) { if (!routeLoop) break; j %= n; } w.add(route.get(j)); }
        if (w.size() < 2) w.add(route.get(n - 1));
        return w;
    }

    public void explore() {
        mode = EXPLORE; hasGoal = false; path.clear(); planAt = 0; blacklist.clear(); explored = 0; recKind = 0; recoveries = 0; lostSince = 0;
        state = "hledám neprozkoumané"; msg = "";
    }

    /** Mista narazu {x, y, cas ms}: v planu jako prekazka 2 min. */
    public final List<double[]> bumps = new ArrayList<double[]>();
    private long nowMs;
    public void addBump(double x, double y, long now) { bumps.add(new double[] { x, y, now }); replanNow = true; path.clear(); }
    public void replan() { replanNow = true; }
    /** Navigace chce stat (ceka na uvolneni, nema plan, hlidac zastavil, hleda polohu). */
    public boolean holding() { return path.isEmpty() || state.startsWith("trasa zablokovaná") || state.startsWith("hlídač") || state.startsWith("nejistá") || state.startsWith("hledám polohu") || state.startsWith("nelze naplánovat") || state.startsWith("objížďku nelze"); }
    /** Bezi zotaveni (couvani / otaceni) - ridi ho kurz a rychlost, ne draha. */
    public boolean recovering() { return recKind != 0; }
    /** Odstup od nejblizsi prekazky [m] v poslednim planu (vcetne cerstvych prekazek z LiDARu a narazu). */
    public double clearanceAt(double x, double y) { NavPlanner p = lastP; if (p == null) return 9; int a = p.cx(x), b = p.cy(y); return p.in(a, b) ? p.clearance(x, y) + p.slack() : 0; }
    /** Je misto v poslednim planu nezname? */
    public boolean unknownAt(double x, double y) { NavPlanner p = lastP; if (p == null) return false; int a = p.cx(x), b = p.cy(y); return p.in(a, b) && p.cat(a, b) == 0; }

    /** Posledni zastaveni bylo dosazeni cile / konec trasy (podvozek smi dojet posledni usek presne do cile). */
    public boolean success;

    public void stop(String why) {
        success = why != null && (why.startsWith("cíl dosažen") || why.startsWith("trasa dokončena") || why.startsWith("dojel jsem"));
        mode = IDLE; path.clear(); recKind = 0; narrow = 0;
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
        nowMs = now;
        if (mode == IDLE) { hdgDes = Double.NaN; return out(0, 0); }
        double px = pose[0], py = pose[1], th = pose[2];
        thStep = th; hdgSet = false;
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
            lastP = p;
            if (mode == FOLLOW) {
                followProgress(px, py, th);
                if (!planFollow(now, p, px, py)) return out(0, 0);
            } else if (mode == EXPLORE) {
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
                    if (now - planFailSince > failMs()) { stop(p.reason); return out(0, 0); }
                    state = "nelze naplánovat, zkouším znovu"; msg = p.reason; path.clear(); return out(0, 0);
                }
                planFailSince = 0;
                path = np; msg = "";
            }
        }
        if (mode == FOLLOW) {
            if (path.isEmpty()) return out(0, 0);
            followProgress(px, py, th);
            // pojistka: robot se 12 s nepohnul (objizdka vede do mista, kam hlidac nepusti) -> navrat na trasu dal, po 3 pokusech stop
            if (Math.hypot(px - fwX, py - fwY) > 0.15 || rIdx != fwIdx) { fwX = px; fwY = py; fwIdx = rIdx; fwT = now; }
            else if (now - fwT > 12000) {
                fwT = now;
                if (++fwTries > 8) { stop("trasa: robot nemůže dál (zablokováno)"); return out(0, 0); }
                int n0 = route.size(), sk = (int) Math.ceil(0.6 * fwTries / followStep);
                rejoin = routeLoop ? (Math.max(rIdx, rejoin) + sk) % n0 : Math.min(n0 - 1, Math.max(rIdx, rejoin) + sk);
                detour = true; replanNow = true; detours++;
            }
            int n = route.size();
            if (detour) {
                double[] rj = route.get(rejoin);
                if (Math.hypot(rj[0] - px, rj[1] - py) < rejoinTol) { detour = false; rIdx = rejoin; started = true; path = window(); }
            }
            if (!detour && rIdx >= n - 2) {
                double[] e = route.get(n - 1);
                if (Math.hypot(e[0] - px, e[1] - py) < goalTol) {
                    if (routeLoop) { rIdx = 0; laps++; }
                    else { stop(String.format(Locale.US, "trasa dokončena (odchylka průměr %.2f m, max %.2f m, objížďky %d)", xteAvg(), xteMax, detours)); state = "trasa dokončena"; return out(0, 0); }
                }
            }
        }
        // --- cil
        double[] end = path.get(path.size() - 1);
        double dEnd = Math.hypot(end[0] - px, end[1] - py);
        if (dEnd < goalTol && mode != FOLLOW) {
            if (mode == EXPLORE) { path.clear(); planAt = 0; hasGoal = false; state = "hranice dosažena, hledám další"; return out(0, 0); }
            double dg = Math.hypot(gx - px, gy - py);
            stop(dg < goalTol + 0.05 ? "cíl dosažen" : String.format(Locale.US, "dojel jsem k nejbližšímu bezpečnému místu (%.1f m od cíle)", dg));
            state = "v cíli";
            return out(0, 0);
        }
        // --- bod trasy pred robotem (dohled roste s rychlosti)
        double lk = cl(look + Math.abs(cmdV) * 0.6, look, look * 2.5);
        double[] tgt;
        if (mode == FOLLOW && !detour && started) {
            if (xte > 0.15) lk = Math.max(0.3, lk * cl(1 - xte, 0.5, 1));          // mimo caru: kratsi dohled = rychlejsi navrat na trasu
            tgt = followLookahead(px, py, lk);
        } else tgt = lookahead(px, py, lk, end);
        // dohled nesmi rezat roh: rovna cara k bodu musi byt pruchozi, jinak bod blize (az 10 cm)
        if (lastP != null) for (int it = 0; it < 4 && !lineOk(lastP, px, py, tgt[0], tgt[1]); it++) {
            lk *= 0.5; if (lk < 0.1) break;
            tgt = mode == FOLLOW && !detour && started ? followLookahead(px, py, lk) : lookahead(px, py, lk, end);
        }
        // cil v souradnicich robota
        double thB = th + (usePid && !Double.isNaN(wMeas) ? wMeas * lag : 0);     // kurz za dobu zpozdeni podvozku
        double t = Math.toRadians(thB), s = Math.sin(t), c = Math.cos(t);
        double dx = tgt[0] - px, dy = tgt[1] - py;
        double tf = dx * s + dy * c, tr = dx * c - dy * s;
        double tBear = Math.toDegrees(Math.atan2(tr, tf));
        // --- probihajici zotaveni
        if (recKind != 0 && now < recUntil) {
            if (recKind == 1) { if (rearClear(obsF, obsR, nObs)) { state = "couvám (zotavení)"; return out(0, -0.12 / vce()); } recKind = 2; recUntil = now + 2500; }
            if (recKind == 2) {
                state = "otáčím se (zotavení)";
                if (Math.abs(tBear) < hTol + 5) { recKind = 0; replanNow = true; }
                else if (rotateSafe(obsF, obsR, nObs, 30)) return turnTo(thB + tBear, th);
                else { recKind = 0; }
            }
        } else if (recKind != 0) { recKind = 0; replanNow = true; }
        // --- uzke misto na trase pred robotem
        if (narrow == 0 && recKind == 0) detectNarrow(now, px, py);
        if (narrow != 0) { float[] o = narrowStep(now, px, py, th, obsF, obsR, nObs); if (o != null) return o; }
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
        if (Math.abs(best[0]) < 0.01 && Math.abs(best[1]) < 1) { if (zeroSince == 0) zeroSince = now; else if (now - zeroSince > 3000) { zeroSince = 0; return recover(now, "stojím před překážkou", obsF, obsR, nObs); } }
        else zeroSince = 0;
        // --- hlidac (nezavisly): 0,6 s dopredu s rezervou 30 % na rychlost
        double nowClr = clearance(obsF, obsR, nObs, 0, 0, 0, 0, null);
        if (best[0] > 0 && collides(obsF, obsR, nObs, best[0] * 1.3, best[1], 0.6, Math.max(radius * 0.85, Math.min(radius + 0.02, nowClr - 0.015)))) {
            best[0] = 0;
            if (!rotateSafe(obsF, obsR, nObs, Math.abs(best[1]))) best[1] = 0;
            state = "hlídač: zastavení před překážkou";
        } else {
            state = mode == EXPLORE ? "mapuji (hranice " + explored + ")" : mode == FOLLOW ? (detour ? "objíždím překážku, vrátím se na trasu" : !started ? "jedu na začátek trasy"
                    : String.format(Locale.US, "jedu po trase %.0f %% · odchylka %.2f m", progress() * 100, xte)) : "jedu k cíli";
            if (best[2] < 0.15) state += " – úzký průjezd, pomalu";
        }
        cmdV = best[0]; cmdW = best[1];
        // chteny kurz pro podvozek: primo na bod trasy, kdyz to DWA dovoli (stejny smer otaceni), jinak smer volby DWA
        double turnDWA = best[1] * 0.8;
        hdgDes = ((thB + (Math.signum(tBear) == Math.signum(turnDWA) || Math.abs(tBear) < 3 ? (Math.abs(tBear) <= Math.abs(turnDWA) + 6 ? tBear : turnDWA) : turnDWA)) % 360 + 360) % 360;
        hdgSet = true;
        return out(best[1] / wCal, best[0] / vce());
    }

    /** Chtene otaceni (x, podil wCal) a plyn (y, podil vCal); skutecny povel spocita control(). */
    private float[] out(double x, double y) {
        hMode = false;
        if (!hdgSet) hdgDes = ((thStep + cl(x * wCal * 0.8, -60, 60)) % 360 + 360) % 360;    // kurz ~0,8 s dopredu z chteneho otaceni
        spdDes = cl(y, -1, 1) * vce(); hdgSet = false;
        wDes = cl(x, -1, 1) * wCal; vDes = cl(y, -1, 1) * vce();
        if (x == 0 && y == 0) { cmdX = cmdY = 0; rI = 0; uPrev = 0; }
        return new float[] { cmdX, cmdY };
    }

    /** Natoceni na mistě na absolutni kurz (st) – dobrzdi profilem a PID bez prestreleni. */
    private float[] turnTo(double heading, double th) {
        double t = ((heading % 360) + 360) % 360;
        if (!hMode || Math.abs(angDiff(t, hTgt)) > 2) { hSign = Math.signum(angDiff(t, th)); overshoot = 0; thF = th; hRev = 0; hLastWd = 0; hStart = 0; }
        hMode = true; hTgt = t; vDes = 0; wDes = 0;
        hdgDes = t; spdDes = 0;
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
        double y = vDes / vce(), wd = wDes;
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

    // ------------------------------------------------------------ uzke misto

    private NavPlanner lastP;

    /** Na naplanovane ceste do 1,6 m pred robotem uzke misto (vule < narrowTol)? -> vjezd, vyjezd, osa. */
    private void detectNarrow(long now, double px, double py) {
        NavPlanner p = lastP;
        if (p == null || path.size() < 2) return;
        List<double[]> pts = new ArrayList<double[]>();
        double acc = 0; double[] prev = new double[] { px, py };
        int i0 = 1;
        for (int i = 1; i < path.size() && acc < 2.6; i++) {          // zhustit cestu po 5 cm od robota
            double[] b = path.get(i); double L = Math.hypot(b[0] - prev[0], b[1] - prev[1]); int n = Math.max(1, (int) Math.ceil(L / 0.05));
            for (int k = 1; k <= n; k++) pts.add(new double[] { prev[0] + (b[0] - prev[0]) * k / n, prev[1] + (b[1] - prev[1]) * k / n, acc + L * k / n });
            acc += L; prev = b;
        }
        int e = -1, x = -1;
        double lim = 2 * (radius + narrowTol);
        for (int i = 0; i < pts.size(); i++) {
            double[] a = pts.get(Math.max(0, i - 2)), b = pts.get(Math.min(pts.size() - 1, i + 2));
            double wdt = width(p, pts.get(i)[0], pts.get(i)[1], Math.atan2(b[0] - a[0], b[1] - a[1]));
            if (e < 0) { if (wdt < lim && pts.get(i)[2] < 1.6) { e = i; nGap = wdt; } }
            else if (wdt >= lim + 0.04) { x = i; break; }
        }
        if (e < 0) return;
        if (x < 0) x = pts.size() - 1;
        if (pts.get(e)[2] < 0.25 && narrowPassed > 0 && now - nT < 3000) return;     // prave vyjel / stoji ve vjezdu: neopakovat
        double[] E = pts.get(e), X = pts.get(Math.max(e + 1, x));
        nHdg = Math.toDegrees(Math.atan2(X[0] - E[0], X[1] - E[1]));
        if (Math.hypot(X[0] - E[0], X[1] - E[1]) < 0.08) {             // kratke misto (dvere ve stene): osa = smer cesty kolem
            double[] a = pts.get(Math.max(0, e - 6)), b = pts.get(Math.min(pts.size() - 1, x + 6));
            nHdg = Math.toDegrees(Math.atan2(b[0] - a[0], b[1] - a[1]));
        }
        nEx = E[0]; nEy = E[1]; nXx = X[0]; nXy = X[1];
        narrow = 1; nT = now; nRe = 0; nTight = 0; nS = 0; nFixed = false;
        nE0x = nEx; nE0y = nEy; nH0 = nHdg; nLen = Math.max(0.05, Math.hypot(nXx - nEx, nXy - nEy));
    }

    private boolean lineOk(NavPlanner p, double ax, double ay, double bx, double by) {
        double L = Math.hypot(bx - ax, by - ay); int n = Math.max(1, (int) Math.ceil(L / 0.03));
        for (int k = 1; k <= n; k++) { double x = ax + (bx - ax) * k / n, y = ay + (by - ay) * k / n; if (p.clearance(x, y) + p.slack() < radius - 0.01) return false; }
        return true;
    }

    /** Sirka volna kolmo ke smeru (rad, azimut) v bode: k prekazce vlevo + vpravo (do 0,6 m na stranu). */
    private static double width(NavPlanner p, double x, double y, double dir) {
        double nx = Math.cos(dir), ny = -Math.sin(dir), w = 0;                 // normala doprava
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            double d = 0;
            for (; d < 0.6; d += 0.02) { int cx = p.cx(x + sgn * nx * d), cy = p.cy(y + sgn * ny * d); if (!p.in(cx, cy) || p.cat(cx, cy) == 2) break; }
            w += d;
        }
        return w;
    }

    /**
     * Zpresneni osy pruchodu z lidaru: pro natoceni osy +-25 st a posun napric steny hleda nejuzsi prurez (stena kolmo na osu).
     * Vraci {sirka, stred (vpravo +) vuci ose, posun podel osy} a upravi nHdg; null = nedost bodu.
     */
    private double[] refineAxis(double px, double py, double th, float[] f, float[] r, int n) {
        double t0 = Math.toRadians(th), st = Math.sin(t0), ct = Math.cos(t0);
        int m = 0;
        double[] wx = new double[n], wy = new double[n];
        for (int i = 0; i < n; i++) {
            double x = px + f[i] * st + r[i] * ct, y = py + f[i] * ct - r[i] * st;
            if (Math.hypot(x - nE0x, y - nE0y) > 0.7) continue;
            wx[m] = x; wy[m] = y; m++;
        }
        if (m < 6) return null;
        double bestW = 9, bestPsi = nH0, bestC = 0, bestS = 0;
        for (double dpsi = -89; dpsi <= 90; dpsi += 1) {                 // osa kdekoli (+-90 st od smeru cesty): nejuzsi prurez = stena kolmo
            double psi = Math.toRadians(nH0 + dpsi), ax = Math.sin(psi), ay = Math.cos(psi);
            for (double sOff = -0.15; sOff <= 0.15 + 1e-9; sOff += 0.025) {
                double lf = -9, rf = 9; int nl = 0, nr = 0;
                for (int i = 0; i < m; i++) {
                    double al = (wx[i] - nE0x) * ax + (wy[i] - nE0y) * ay - sOff, lt = -(wx[i] - nE0x) * ay + (wy[i] - nE0y) * ax;
                    if (Math.abs(al) > 0.025 || Math.abs(lt) > 0.5) continue;
                    if (lt >= 0) { if (lt < rf) rf = lt; nr++; } else { if (lt > lf) lf = lt; nl++; }
                }
                if (nl < 1 || nr < 1) continue;
                double w = rf - lf;
                if (w < 0.15) continue;
                // v ose pruchodu musi byt volno (30 cm pred i za prurezem), jinak je to plocha steny, ne pruchod
                double half = w / 2 - 0.01, cc = (rf + lf) / 2; boolean blocked = false;
                for (int i = 0; i < m && !blocked; i++) {
                    double al = (wx[i] - nE0x) * ax + (wy[i] - nE0y) * ay - sOff, lt = -(wx[i] - nE0x) * ay + (wy[i] - nE0y) * ax;
                    if (Math.abs(al) < 0.30 && Math.abs(lt - cc) < half) blocked = true;
                }
                if (blocked) continue;
                if (w < bestW - 1e-4) { bestW = w; bestPsi = nH0 + dpsi; bestC = (rf + lf) / 2; bestS = sOff; }
            }
        }
        if (bestW > 2 * (radius + narrowTol) + 0.08) return null;           // nic uzkeho (lidar nevidi steny pruchodu)
        double hr = Math.toRadians(bestPsi), ax = Math.sin(hr), ay = Math.cos(hr);
        return new double[] { bestW, bestPsi, nE0x - ay * bestC + ax * bestS, nE0y + ax * bestC + ay * bestS };   // sirka, osa, stred nejuzsiho prurezu
    }

    /** Median ulozenych mereni osy -> pevna osa pruchodu. */
    private void applyAxis() {
        if (nS == 0) return;
        double[] w = new double[nS], ps = new double[nS], xs = new double[nS], ys = new double[nS];
        for (int i = 0; i < nS; i++) { w[i] = nSam[i][0]; ps[i] = angDiff(nSam[i][1], nH0); xs[i] = nSam[i][2]; ys[i] = nSam[i][3]; }
        java.util.Arrays.sort(w); java.util.Arrays.sort(ps); java.util.Arrays.sort(xs); java.util.Arrays.sort(ys);
        nHdg = ((nH0 + ps[nS / 2]) % 360 + 360) % 360; nEx = xs[nS / 2]; nEy = ys[nS / 2]; nGap = w[nS / 2];
        double hr = Math.toRadians(nHdg); nXx = nEx + Math.sin(hr) * nLen; nXy = nEy + Math.cos(hr) * nLen;
    }

    /** null = pokracovat beznou jizdou. */
    private float[] narrowStep(long now, double px, double py, double th, float[] f, float[] r, int n) {
        if (now - nT > 30000) { narrow = 0; return recover(now, "úzké místo se nepodařilo projet", f, r, n); }
        // pred vjezdem z lidaru zpresnit osu a stred (stena kolmo k ose), pak uz jen merit
        if (narrow == 1 && !nFixed && Math.hypot(px - nE0x, py - nE0y) < 1.1) {
            double[] rf = refineAxis(px, py, th, f, r, n);
            if (rf != null && nS < nSam.length) { nSam[nS++] = rf; applyAxis(); }
            if (nS >= nSam.length) {
                nFixed = true;
                if (nGap < 2 * radius - 0.004) { narrow = 0; stop(String.format(Locale.US, "průjezd je užší než robot (%.0f mm < %.0f mm) – nevjedu", nGap * 1000, 2 * radius * 1000)); return out(0, 0); }
            }
        }
        double hr = Math.toRadians(nHdg), ax = Math.sin(hr), ay = Math.cos(hr);
        double along = (px - nEx) * ax + (py - nEy) * ay, lat = -(px - nEx) * ay + (py - nEy) * ax;   // lat + = vlevo od osy
        double lenX = (nXx - nEx) * ax + (nXy - nEy) * ay;
        double pre = 0.55;
        if (narrow == 1) {                                         // k bodu v ose pred vjezdem
            double tx = nEx - ax * pre, ty = nEy - ay * pre, d = Math.hypot(tx - px, ty - py);
            if (d < 0.10 || (along > -pre - 0.05 && along < -0.15 && Math.abs(lat) < 0.04)) narrow = 2;
            else {
                state = String.format(Locale.US, "úzké místo: najíždím před vjezd (%.2f m)", d);
                double t = Math.toRadians(th), s = Math.sin(t), c = Math.cos(t), dx = tx - px, dy = ty - py;
                double tf = dx * s + dy * c, tr = dx * c - dy * s, b = Math.toDegrees(Math.atan2(tr, tf));
                if (Math.abs(b) > 25) return turnTo(th + b, th);
                double[] best = dwa(f, r, n, tf, tr, b);
                if (best == null) { narrow = 0; return null; }
                cmdV = Math.min(best[0], Math.max(0.06, d * 0.8)); cmdW = best[1];
                return out(cmdW / wCal, cmdV / vce());
            }
        }
        // cilovy kurz: osa + navrat na ni (pure pursuit, dohled 0,2 m)
        double aim = nHdg + Math.toDegrees(Math.atan2(lat, 0.20));             // vlevo od osy -> zatocit doprava (kurz +)
        if (narrow == 2) {
            nFixed = true;
            double e = angDiff(aim, th);
            state = String.format(Locale.US, "úzké místo: natáčím do osy (%+.0f°)", e);
            if (Math.abs(e) > 3) return turnTo(aim, th);
            narrow = 3;
        }
        // uvnitr: stred z lidaru (steny pruchodu v pasu kolem robota)
        if (along > -0.20 && along < lenX + 0.05) {
            double t0 = Math.toRadians(th), st = Math.sin(t0), ct = Math.cos(t0);
            double lf = -9, rg = 9; int nl = 0, nr = 0;
            double a0 = Math.min(0, lenX) - 0.03, a1 = Math.max(0, lenX) + 0.03;
            for (int i = 0; i < n; i++) {
                double wx = px + f[i] * st + r[i] * ct, wy = py + f[i] * ct - r[i] * st;
                double al = (wx - nEx) * ax + (wy - nEy) * ay, lt = -(wx - nEx) * ay + (wy - nEy) * ax;
                if (al < a0 || al > a1 || Math.abs(lt) > 0.5) continue;
                if (lt >= 0) { rg = Math.min(rg, lt); nr++; } else { lf = Math.max(lf, lt); nl++; }
            }
            if (nl >= 1 && nr >= 1) { nGap = rg - lf; double c = (rg + lf) / 2; aim = nHdg + Math.toDegrees(Math.atan2(lat - c, 0.20)); }
        }
        // celni prekazka v ose (pruchod se zuzuje / neco v nem stoji)
        double front = 9;
        for (int i = 0; i < n; i++) { double fw = f[i], lt = r[i]; if (fw > 0 && Math.abs(lt) < radius * 0.75) front = Math.min(front, fw); }
        if (front < radius + 0.03) { narrow = 0; return recover(now, "v úzkém místě je překážka", f, r, n); }
        if (along > lenX + 0.25) { narrow = 0; narrowPassed++; nT = now; replanNow = true; state = "úzké místo projeto"; return null; }
        double vv = narrowSpeed;
        if (!Double.isNaN(nGap) && nGap < 2 * radius + 0.012) vv *= 0.6;           // skoro nulova vule: jeste pomaleji
        double wd = cl(angDiff(aim, th) * 3.0, -20, 20);
        state = String.format(Locale.US, "úzké místo: projíždím středem (vůle %s)", Double.isNaN(nGap) ? "?" : String.format(Locale.US, "%.0f mm", Math.max(0, (nGap - 2 * radius) * 1000)));
        cmdV = vv; cmdW = wd;
        hdgDes = ((aim % 360) + 360) % 360; hdgSet = true;
        return out(wd / wCal, vv / vce());
    }

    // ------------------------------------------------------------ DWA

    /** Odstup trajektorie (v [m/s], w [st/s], T [s]) od prekazek; < 0 = kolize (vzdalenost < r). */
    private double clearance(float[] f, float[] r, int n, double v, double w, double T, double rr, double[] endOut) {
        double x = 0, y = 0, a = 0, dt = 0.1, minD = 9;
        double rs = Math.min(rr, radius + sideTol);               // do strany staci mensi rezerva (pruchod sirky podvozku), vpredu plna
        int steps = (int) Math.ceil(T / dt);
        for (int k = 0; k <= steps; k++) {
            if (k > 0) { a += Math.toRadians(w) * dt; x += v * Math.cos(a) * dt; y += v * Math.sin(a) * dt; }
            double ca = Math.cos(a), sa = Math.sin(a);
            for (int i = 0; i < n; i++) {
                double ddx = f[i] - x, ddy = r[i] - y;
                if (Math.abs(ddx) > minD + 0.05 || Math.abs(ddy) > minD + 0.05) continue;
                double d = Math.sqrt(ddx * ddx + ddy * ddy);
                if (d < rr) {
                    double fw = ddx * ca + ddy * sa, lat = -ddx * sa + ddy * ca;
                    // kruhovy robot zabira pas +-radius; pri jizde vpred resime cely zabrany pas i prekazky nabihajici
                    // zesikma (45 st) - proto |lat| < radius + rezerva a fw az mirne za nos, ne jen uzky stred (0,9 radius).
                    boolean front = v > 0 ? fw > -radius * 0.5 && Math.abs(lat) < radius + 0.03 : v < 0 ? fw < radius * 0.5 && Math.abs(lat) < radius + 0.03 : false;
                    if (front || d < rs) return -1;
                }
                if (d < minD) minD = d;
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
        double vmax = maxFwd * vce(), wmax = maxTurn * wCal;
        double tDist = Math.hypot(tf, tr);
        // prah kolize: radius + 3 cm; kdyz uz je robot bliz (dvere, roh), staci se dal nepriblizovat - pevna pojistka 85 % radiusu
        double now0 = clearance(f, r, n, 0, 0, 0, 0, null);
        double thr = Math.max(radius * 0.85, Math.min(radius + 0.03, now0 - 0.01));
        double bestS = -1e9;
        double[] best = null, end = new double[3];
        int NV = 6, NW = 25;                                     // jemne zataceni: presne drzeni cary trasy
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
                // strop rychlosti podle vule: pri male vuli pomalu, ale drive naber plnou rychlost (jen v tesnu se plizi)
                double vCap = vmax * cl((clr - radius) / 0.30, 0.45, 1.0);
                if (v > vCap + 1e-6) continue;
                double sc = -2.0 * dEnd - 0.012 * headErr + 1.2 * free + 0.55 * v / Math.max(0.05, vmax);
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
        if (recoveries > maxRec() && mode == FOLLOW && route.size() > 2 && ++skips <= 5) {      // trasa: zaseknute misto preskocit (0,6 m dal), ne koncit celou ulohu
            recoveries = 0; int n0 = route.size(), sk = (int) Math.ceil(0.6 / followStep);
            rejoin = routeLoop ? (Math.max(rIdx, rejoin) + sk) % n0 : Math.min(n0 - 1, Math.max(rIdx, rejoin) + sk);
            detour = true; detours++; narrow = 0;
        }
        if (recoveries > maxRec()) {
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

    /** Planovac nad mapou (bez cerstvych bodu LiDARu) – pro plan pokryti. */
    public NavPlanner mapPlanner(MapSource map, double px, double py) { int m = mode; mode = IDLE; NavPlanner p = planner(map, px, py, 0, new float[0], new float[0], 0); mode = m; return p; }

    private NavPlanner planner(MapSource map, double px, double py, double th, float[] f, float[] r, int n) {
        double tx = mode == GOTO || mode == FOLLOW ? gx : px, ty = mode == GOTO || mode == FOLLOW ? gy : py;
        double[] b = map.boundsM();
        double x0 = Math.min(px, tx), y0 = Math.min(py, ty), x1 = Math.max(px, tx), y1 = Math.max(py, ty);
        if (b != null) { x0 = Math.min(x0, b[0]); y0 = Math.min(y0, b[1]); x1 = Math.max(x1, b[2]); y1 = Math.max(y1, b[3]); }
        if (mode == FOLLOW) for (double[] q : route) { x0 = Math.min(x0, q[0]); y0 = Math.min(y0, q[1]); x1 = Math.max(x1, q[0]); y1 = Math.max(y1, q[1]); }
        x0 -= 2; y0 -= 2; x1 += 2; y1 += 2;
        double cs = 0.05;                                              // 5 cm: prujezd sirky podvozku (350 mm) musi byt v mrizce videt
        while ((x1 - x0) / cs * (y1 - y0) / cs > 400000) cs *= 1.5;
        x0 = Math.floor(x0 / cs) * cs; y0 = Math.floor(y0 / cs) * cs;      // spolecny rastr: plan pokryti i kontrola blokace vidi stejne bunky
        int w = (int) Math.ceil((x1 - x0) / cs), h = (int) Math.ceil((y1 - y0) / cs);
        byte[] g = map.sample(x0, y0, cs, w, h);
        // cerstve prekazky z LiDARu (jeste nemusi byt v mape)
        double t = Math.toRadians(th), s = Math.sin(t), c = Math.cos(t);
        for (int i = 0; i < n; i++) {
            double wx = px + f[i] * s + r[i] * c, wy = py + f[i] * c - r[i] * s;
            int ix = (int) Math.floor((wx - x0) / cs), iy = (int) Math.floor((wy - y0) / cs);
            if (ix >= 0 && iy >= 0 && ix < w && iy < h) g[iy * w + ix] = 2;
        }
        // naraz (podvozek zastavil o neviditelnou prekazku - nizka, sklo, cerna): kruh 12 cm na 2 min, trasa se mu vyhne
        for (int k = bumps.size() - 1; k >= 0; k--) {
            double[] bq = bumps.get(k);
            if (nowMs - bq[2] > 120000) { bumps.remove(k); continue; }
            int bi = (int) Math.floor((bq[0] - x0) / cs), bj = (int) Math.floor((bq[1] - y0) / cs), br = (int) Math.ceil(0.15 / cs);
            for (int dj = -br; dj <= br; dj++) for (int di = -br; di <= br; di++)
                if (di * di + dj * dj <= br * br && bi + di >= 0 && bj + dj >= 0 && bi + di < w && bj + dj < h) g[(bj + dj) * w + bi + di] = 2;
        }
        NavPlanner p = new NavPlanner(g, x0, y0, cs, w, h);
        p.radius = radius; p.margin = supervised ? Math.min(margin, 0.08) : margin; p.unknownCost = unknownCost; p.allowUnknown = allowUnknown;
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
        if (Math.abs(cmdY) > 0.15 && Math.abs(cmdX) < 0.1) { double v = fwd / dt / cmdY; if (v > 0.05 && v < 3 * Math.max(1, ovd)) vCal = cl(vCal * 0.8 + v / Math.max(0.1, ovd) * 0.2, 0.1, 2); }
        if (!usePid && Math.abs(cmdX) > 0.15 && Math.abs(cmdY) < 0.05) { double w = rot / dt / cmdX; if (w > 10 && w < 600) wCal = cl(wCal * 0.8 + w * 0.2, 20, 360); }
        calX = px; calY = py; calTh = th; calT = now;
    }
}
