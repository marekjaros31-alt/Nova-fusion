package cz.maros.phonemodule;

/**
 * Fúze polohy robota / RC auta: GPS RTK + optický tok PMW3901 (posun nad zemí) + lidar SLAM (posun v mapě) + kurz IMU.
 *
 * - RTK fix (q 4): poloha = RTK; zároveň se porovná ujetá dráha z RTK s drahou z optického toku → měřítko toku se samo
 *   kalibruje (jen při jízdě rovně a dostatečném posunu, klouzavě). Rozdíl obou se hlásí jako kontrola (m/100 m).
 * - Bez RTK (klasická GPS, Xiaomi lidar): měřítko toku se kalibruje z posunu v lidarové SLAM mapě (rovná jízda, ≥ 4 m, slaběji).
 * - Bez fixu (float, obyčejné GPS, výpadek): poloha = poslední dobrá poloha + posun z optického toku (nebo ze SLAM, když tok
 *   nemá kvalitu) ve světových souřadnicích podle kurzu; nejistota roste s ujetou drahou (1 % toku, 0,5 % SLAM). Obyčejné GPS
 *   se přimíchá jen slabě (váha podle přesností), aby se dlouhý výpadek neutekl.
 * - Návrat fixu: oprava se rozloží plynule (5 s), žádný skok polohy.
 * PMW3901 neměří výšku: měřítko = výška čočky nad zemí (nastavení) × úhel na jeden count (42° / 35 px ≈ 0,0209 rad), dolaďuje kalibrace.
 * Souřadnice: místní metry východ / sever od prvního fixu. Čistá Java (host test FlowFusionTest).
 */
public final class FlowFusion {
    // nastavení
    public double height = 0.08;               // výška čočky PMW3901 nad zemí [m]
    public double radPerCount = 0.7330 / 35 / 8; // 42° FOV / 35 px, výstup v 1/8 px (výchozí, kalibrace upraví scale)
    public double scale = 1.0;                  // kalibrace (RTK)
    public int rot = 0; public boolean mirror;  // montáž senzoru: otočení po 90°, zrcadlení
    public int minQ = 30;                       // nejnižší kvalita (SQUAL) PMW3901
    // stav
    public double e, n, sigma = 99;             // poloha [m], 1σ odhad [m]
    public int src;                             // 0 nic, 1 RTK fix, 2 tok, 3 SLAM, 4 GPS
    public boolean have; double lat0 = Double.NaN, lon0;
    double fixE, fixN; long fixMs; boolean fixLive;
    double corrE, corrN; long corrMs;          // plynulé dorovnání po návratu fixu
    // kalibrace
    double calFlow, calRtk, calE0, calN0, calHdg0 = Double.NaN; public int calN; public double calLast = Double.NaN, checkPct = Double.NaN;
    double slamX = Double.NaN, slamY, slamTh; long flowMs, slamMs;
    public double travelSinceFix;

    public double[] ll(double lat, double lon) {
        if (Double.isNaN(lat0)) { lat0 = lat; lon0 = lon; }
        return new double[] { (lon - lon0) * 111320.0 * Math.cos(Math.toRadians(lat0)), (lat - lat0) * 111320.0 };
    }
    public double lat() { return lat0 + n / 111320.0; }
    public double lon() { return lon0 + e / (111320.0 * Math.cos(Math.toRadians(lat0))); }

    /** GPS: q = 4 RTK fix, 5 float, 1–2 obyčejné; acc = přesnost [m]. */
    public void onGps(double lat, double lon, int q, double acc, long now) {
        double[] p = ll(lat, lon);
        if (q == 4) {
            if (have && !fixLive && src != 1) {                           // návrat fixu po výpadku: rozdíl rozložit
                corrE = p[0] - e; corrN = p[1] - n; corrMs = now;
            }
            boolean was = fixLive;
            fixE = p[0]; fixN = p[1]; fixMs = now; fixLive = true; travelSinceFix = 0;
            if (was) calibrate(p[0], p[1]); else resetCal();
            if (corrMs == 0 || now - corrMs > 5000) { e = p[0]; n = p[1]; corrMs = 0; }
            else { double k = 1 - (now - corrMs) / 5000.0; e = p[0] - corrE * k; n = p[1] - corrN * k; }
            sigma = Math.max(0.02, acc > 0 ? acc : 0.02); src = 1; have = true;
            return;
        }
        if (fixLive && now - fixMs > 600) fixLive = false;
        if (!have) { e = p[0]; n = p[1]; sigma = acc > 0 ? acc : 5; src = 4; have = true; return; }
        if (!fixLive && acc > 0) {                                        // slabé přimíchání obyčejné GPS do odhadu
            double w = sigma * sigma / (sigma * sigma + acc * acc) * 0.05;
            e += (p[0] - e) * w; n += (p[1] - n) * w;
            sigma = Math.sqrt(1 / (1 / (sigma * sigma) + 0.05 / (acc * acc)));
        }
    }
    /** PMW3901: dx, dy county za interval (osy senzoru), squal kvalita, kurz robota [° od severu] z IMU. */
    public void onFlow(int dx, int dy, int squal, double hdg, long now) {
        flowMs = now;
        if (squal < minQ || Double.isNaN(hdg)) return;
        double k = height * radPerCount * scale, x = dx * k, y = dy * k;
        double r = mirror ? -y : y, f = x;                                 // výchozí: X senzoru = vpřed, Y = vpravo
        for (int i = ((rot / 90) % 4 + 4) % 4; i > 0; i--) { double t = r; r = -f; f = t; }
        double h = Math.toRadians(hdg), de = f * Math.sin(h) + r * Math.cos(h), dn = f * Math.cos(h) - r * Math.sin(h), d = Math.hypot(de, dn);
        calFlowTot += d; calFlow += d; if (Double.isNaN(calHdg0)) calHdg0 = hdg; else if (Math.abs(wrap(hdg - calHdg0)) > 12) resetCal();   // kalibrace jen rovně
        if (!have) return;
        e += de; n += dn;                                                  // mezi fixy i při výpadku: posun z toku
        if (fixFresh(now)) return;
        travelSinceFix += d; sigma += d * 0.01; src = 2; flowGood = now;
    }
    /** Lidar SLAM: poloha v mapě (x, y [m], kurz [°]) + offset kurzu mapa → sever [°]; použije se jen bez fixu a bez kvalitního toku. */
    public void onSlam(double x, double y, double th, double mapToNorth, boolean ok, long now) {
        boolean flowOk = now - flowGood < 500;
        if (!ok) { slamX = Double.NaN; return; }
        if (!Double.isNaN(slamX) && !fixFresh(now)) {                      // bez RTK: měřítko toku z lidaru (rovná jízda, ≥ 4 m)
            double d = Math.hypot(x - slamX, y - slamY);
            if (d < 2) { slamCal += d; if (Double.isNaN(slamCalHdg)) slamCalHdg = th; else if (Math.abs(wrap(th - slamCalHdg)) > 12) { slamCal = 0; slamCalFlow = calFlowTot; slamCalHdg = Double.NaN; } }
            if (slamCal >= 4) {
                double fl = calFlowTot - slamCalFlow;
                if (fl > 1) { double ratio = slamCal / fl; checkPct = (fl - slamCal) / slamCal * 100; if (ratio > 0.5 && ratio < 2) { scale *= 1 + (ratio - 1) * 0.3; calN++; calLast = ratio; calSlam++; } }
                slamCal = 0; slamCalFlow = calFlowTot; slamCalHdg = Double.NaN;
            }
        }
        if (!Double.isNaN(slamX) && have && !fixFresh(now) && !flowOk) {
            double dx = x - slamX, dy = y - slamY, r = Math.toRadians(mapToNorth);
            double de = dx * Math.cos(r) + dy * Math.sin(r), dn = -dx * Math.sin(r) + dy * Math.cos(r), d = Math.hypot(de, dn);
            if (d < 2) { e += de; n += dn; travelSinceFix += d; sigma += d * 0.005; src = 3; }
        }
        slamX = x; slamY = y; slamTh = th; slamMs = now;
    }
    long flowGood; double calFlowTot, slamCal, slamCalFlow, slamCalHdg = Double.NaN; public int calSlam;
    boolean fixFresh(long now) { return fixLive && now - fixMs < 600; }
    void resetCal() { calFlow = 0; calRtk = 0; calE0 = fixE; calN0 = fixN; calHdg0 = Double.NaN; }
    /** Kalibrace měřítka toku z RTK (každých ≥ 5 m rovné jízdy). */
    void calibrate(double pe, double pn) {
        calRtk = Math.hypot(pe - calE0, pn - calN0);
        if (calRtk >= 5 && calFlow > 1) {
            double ratio = calRtk / calFlow;                               // > 1 = tok měří málo
            checkPct = (calFlow - calRtk) / calRtk * 100;
            if (ratio > 0.5 && ratio < 2) { scale *= 1 + (ratio - 1) * 0.5; calN++; calLast = ratio; }
            calFlow = 0; calE0 = pe; calN0 = pn; calHdg0 = Double.NaN; calRtk = 0;
        }
    }
    public String srcName() { return src == 1 ? "RTK fix" : src == 2 ? "optický tok (výpadek fixu)" : src == 3 ? "lidar SLAM (výpadek fixu)" : src == 4 ? "GPS" : "–"; }
    static double wrap(double a) { a %= 360; if (a > 180) a -= 360; if (a < -180) a += 360; return a; }
}
