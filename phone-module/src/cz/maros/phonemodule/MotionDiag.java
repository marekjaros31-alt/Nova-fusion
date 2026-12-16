package cz.maros.phonemodule;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Automaticke vyhodnoceni mereni pohybu: soulad enkoderu, IMU a SLAM -> duveryhodne / nejiste / chybne, navrh korekce.
 *
 * Porovnava se vzdy usek MEZI DVEMA ZASTAVENIMI robota (stoji aspon 0,9 s a SLAM ma platnou polohu): v klidu nehraje roli
 * zpozdeni SLAM ani site, takze pomer drah / uhlu je ciste mereni.
 *  - rovny usek (SLAM otoceni < 8 st, draha >= 0,25 m): draha z enkoderu / draha SLAM -> pulzy na metr
 *  - otocka (SLAM >= 45 st, posun < 0,2 m): uhel z enkoderu (rozchod kol) / uhel SLAM -> rozchod; uhel IMU / uhel SLAM -> gyro
 *  - kurz IMU proti SLAM v kazdem zastaveni -> drift [st/min]
 *  - smer pocitani enkoderu (jednokanalove: smer z povelu) proti skutecnemu pohybu
 * Rozptyl vysledku rozhoduje o duveryhodnosti: soustavna odchylka s malym rozptylem = korekce, velky rozptyl = nespolehlive mereni.
 */
public final class MotionDiag {
    public static final int NA = 0, OK = 1, WARN = 2, BAD = 3;
    public static final String[] LEVEL = { "málo dat", "důvěryhodné", "nejisté", "chyba" };

    public static final class Item {
        public String key, name, text = ""; public int level = NA, n;
        public double factor = Double.NaN;      // navrzena korekce (nasobek) - jen kdyz je mereni duveryhodne
        public String fix = "";                 // co se opravi (ppm / track)
    }

    static final class Snap { long t; double x, y, th, imu; int eL, eR; double mpe, track; }

    // ---- prubezny stav
    private long stillSince = -1; private int lastL = Integer.MIN_VALUE, lastR;
    private double slamU = Double.NaN, imuU = Double.NaN, lastSlamTh = Double.NaN, lastImu = Double.NaN;
    private Snap cur, start;
    private boolean moved;
    public int segments;

    // ---- vysledky (poslednich 15)
    private final List<Double> dist = new ArrayList<Double>(), turn = new ArrayList<Double>(), gyro = new ArrayList<Double>();
    private final List<double[]> drift = new ArrayList<double[]>();          // [t ms, kurz IMU - kurz SLAM]
    public int signBad, signOk;
    // ---- data a SLAM
    private final List<int[]> acc = new ArrayList<int[]>();                  // [t/100, scans, accepted]
    private long lidarAge = 99999, chassisAge = 99999; private double innov; private int jumps; private boolean encOk, imuOk;
    public double ppm, track;                                                  // aktualni hodnoty v podvozku (pro korekci)
    public volatile boolean car;                                               // RC auto: otaceni z rejdu (rozchod a K-otocky se nehodnoti)

    public synchronized void reset() {
        dist.clear(); turn.clear(); gyro.clear(); drift.clear(); acc.clear(); signBad = signOk = 0; segments = 0; start = null; cur = null; stillSince = -1;
    }
    public synchronized void resetKey(String k) {
        if ("ppm".equals(k)) dist.clear(); else if ("track".equals(k)) turn.clear(); else if ("gyro".equals(k)) gyro.clear(); else if ("drift".equals(k)) drift.clear(); else if ("sign".equals(k)) signBad = signOk = 0;
    }

    static double angDiff(double a, double b) { return ((a - b + 540) % 360 + 360) % 360 - 180; }

    /**
     * Vzorek (~4 Hz). slamOk = platna poloha SLAM (x, y [m], th [st po smeru hodin]). Enkodery: hrany L/P (se znamenkem), mm na hranu,
     * rozchod [mm], rychlost [mm/s]; imuHdg [st] nebo NaN. scans/accepted = citace SLAM, innov = prumerny rozdil odometrie a SLAM [m].
     */
    public synchronized void sample(long t, boolean slamOk, double sx, double sy, double sth, boolean chOk, int eL, int eR, double mmPerEdge, double trackMm,
                                    double ppmNow, int vL, int vR, double imuHdg, int scans, int accepted, double innovAvg, int jmp, long lidarAgeMs, long chassisAgeMs) {
        lidarAge = lidarAgeMs; chassisAge = chassisAgeMs; innov = innovAvg; jumps = jmp; encOk = chOk && mmPerEdge > 0; imuOk = !Double.isNaN(imuHdg);
        if (chOk) { ppm = ppmNow; track = trackMm; }
        acc.add(new int[] { (int) (t / 100), scans, accepted }); while (acc.size() > 2 && (t / 100 - acc.get(0)[0]) > 300) acc.remove(0);
        // rozbaleny kurz (otocka o 360 st je 360, ne 0)
        if (slamOk) { if (Double.isNaN(lastSlamTh)) slamU = sth; else slamU += angDiff(sth, lastSlamTh); lastSlamTh = sth; }
        if (imuOk) { if (Double.isNaN(lastImu)) imuU = imuHdg; else imuU += angDiff(imuHdg, lastImu); lastImu = imuHdg; } else lastImu = Double.NaN;
        if (!encOk) { stillSince = -1; return; }
        boolean moving = Math.abs(vL) > 5 || Math.abs(vR) > 5 || (lastL != Integer.MIN_VALUE && (eL != lastL || eR != lastR));
        lastL = eL; lastR = eR;
        if (moving) { stillSince = -1; if (cur != null && start == null) start = cur; moved = true; return; }
        if (stillSince < 0) stillSince = t;
        if (t - stillSince < 900 || !slamOk) return;
        Snap s = new Snap(); s.t = t; s.x = sx; s.y = sy; s.th = slamU; s.imu = imuOk ? imuU : Double.NaN; s.eL = eL; s.eR = eR; s.mpe = mmPerEdge; s.track = trackMm;
        if (start != null && moved) { evaluate(start, s); start = null; }
        moved = false; cur = s;
        if (imuOk) { drift.add(new double[] { t, imuU - slamU }); while (drift.size() > 40) drift.remove(0); }
    }

    private static void push(List<Double> l, double v) { l.add(v); while (l.size() > 15) l.remove(0); }

    private void evaluate(Snap a, Snap b) {
        double dx = b.x - a.x, dy = b.y - a.y, dS = Math.hypot(dx, dy), dTh = b.th - a.th;
        double mpe = (a.mpe + b.mpe) / 2 / 1000.0, dL = (b.eL - a.eL) * mpe, dR = (b.eR - a.eR) * mpe, tr = (a.track + b.track) / 2 / 1000.0;
        double encD = (dL + dR) / 2, encTh = tr > 0 ? Math.toDegrees((dL - dR) / tr) : Double.NaN;
        segments++;
        if (Math.abs(dTh) < 8 && dS >= 0.25) {                            // rovny usek
            double h = Math.toRadians(a.th), proj = dx * Math.sin(h) + dy * Math.cos(h);
            if (Math.abs(encD) > 0.05 && Math.abs(proj) > 0.15) { if (Math.signum(encD) == Math.signum(proj)) signOk++; else signBad++; }
            if (Math.abs(encD) > 0.05) push(dist, Math.abs(encD) / dS);
        } else if (Math.abs(dTh) >= 45 && dS < 0.20) {                    // otocka na miste
            if (!Double.isNaN(encTh) && Math.abs(encTh) > 5) push(turn, Math.abs(encTh) / Math.abs(dTh));
            if (!Double.isNaN(a.imu) && !Double.isNaN(b.imu)) push(gyro, Math.abs(b.imu - a.imu) / Math.abs(dTh));
        }
    }

    static double median(List<Double> l) { double[] v = new double[l.size()]; for (int i = 0; i < v.length; i++) v[i] = l.get(i); Arrays.sort(v); int n = v.length; return n == 0 ? Double.NaN : n % 2 == 1 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2; }
    static double mad(List<Double> l, double m) { List<Double> d = new ArrayList<Double>(); for (double v : l) d.add(Math.abs(v - m)); return median(d); }

    private static Item ratio(String key, String name, List<Double> l, String how, String fixWhat, String bad) {
        Item it = new Item(); it.key = key; it.name = name; it.n = l.size();
        if (l.size() < 3) { it.level = NA; it.text = "měření " + l.size() + "/3 – " + how; return it; }
        double m = median(l), sp = mad(l, m) / m;
        if (sp > 0.05) { it.level = WARN; it.text = String.format(Locale.US, "NEdůvěryhodné: rozptyl ±%.1f %% z %d měření (prokluz, nerovná podlaha, nejistý SLAM) – nekorigovat", sp * 100, l.size()); return it; }
        double e = (m - 1) * 100;
        if (Math.abs(e) <= 2) { it.level = OK; it.text = String.format(Locale.US, "souhlasí: odchylka %+.1f %%, rozptyl ±%.1f %% (%d měření)", e, sp * 100, l.size()); return it; }
        if (Math.abs(e) <= 20) { it.level = WARN; it.factor = m; it.fix = fixWhat; it.text = String.format(Locale.US, "soustavná odchylka %+.1f %% (rozptyl ±%.1f %%, %d měření) – doporučená korekce", e, sp * 100, l.size()); return it; }
        it.level = BAD; it.text = String.format(Locale.US, "CHYBA: odchylka %+.0f %% – %s", e, bad); return it;
    }

    /** Vyhodnoceni vsech mereni (poradi = poradi v panelu). */
    public synchronized List<Item> items() {
        List<Item> r = new ArrayList<Item>();
        Item d = new Item(); d.key = "data"; d.name = "Data senzorů";
        if (lidarAge > 3000) { d.level = BAD; d.text = "LiDAR neposílá skeny"; }
        else if (chassisAge > 3000) { d.level = BAD; d.text = "podvozek neposílá stav (UDP 4212)"; }
        else if (!encOk) { d.level = WARN; d.text = "podvozek nehlásí enkodéry – odometrie nejde vyhodnotit"; }
        else { d.level = lidarAge > 800 || chassisAge > 800 ? WARN : OK; d.text = String.format(Locale.US, "LiDAR %d ms, podvozek %d ms%s", lidarAge, chassisAge, imuOk ? ", IMU ok" : ", bez IMU"); }
        r.add(d);
        Item s = new Item(); s.key = "slam"; s.name = "SLAM – přijaté skeny";
        if (acc.size() >= 2) {
            int[] a = acc.get(0), b = acc.get(acc.size() - 1); int sc = b[1] - a[1], ac = b[2] - a[2];
            if (sc < 5) { s.level = NA; s.text = "málo skenů"; }
            else { double pct = ac * 100.0 / sc; s.n = sc; s.level = pct >= 85 ? OK : pct >= 60 ? WARN : BAD;
                s.text = String.format(Locale.US, "%.0f %% skenů přijato (posledních 30 s)%s", pct, pct < 60 ? " – poloha nespolehlivá (rychlé otáčení, prázdný prostor, zrcadla?)" : ""); }
        } else { s.level = NA; s.text = "SLAM neběží"; }
        r.add(s);
        Item c = new Item(); c.key = "sync"; c.name = "Soulad odometrie se SLAM";
        if (Double.isNaN(innov) || innov <= 0) { c.level = NA; c.text = "zatím bez dat (jízda s podvozkem a SLAM)"; }
        else { c.level = innov < 0.04 ? OK : innov < 0.12 ? WARN : BAD; c.text = String.format(Locale.US, "průměrný rozdíl %.0f mm na sken, skoků %d%s", innov * 1000, jumps, innov >= 0.12 ? " – odometrie a SLAM se rozcházejí (kalibrace kol, prokluz, chybná mapa)" : ""); }
        r.add(c);
        Item g = new Item(); g.key = "sign"; g.name = "Směr počítání enkodérů"; g.n = signOk + signBad;
        if (g.n < 2) { g.level = NA; g.text = "měření " + g.n + "/2 – jeď rovně vpřed a vzad a zastav"; }
        else if (signBad == 0) { g.level = OK; g.text = "enkodéry počítají ve směru jízdy (" + signOk + "×)"; }
        else { g.level = signBad * 2 >= g.n ? BAD : WARN; g.text = "počítání proti směru pohybu " + signBad + "× z " + g.n + " – prohozené motory / směr povelu, nebo prokluz"; }
        r.add(g);
        r.add(ratio("ppm", "Pojezd – enkodéry proti SLAM", dist, "jeď rovně aspoň 0,3 m a zastav (stůj 1 s)", "ppm", "zkontroluj průměr kola, počet zubů clony a jestli enkodér nevynechává / nepočítá dvakrát"));
        if (car) { Item ct = new Item(); ct.key = "track"; ct.name = "Otáčení – RC auto"; ct.level = NA; ct.text = "auto se otáčí rejdem: rozvor kalibruj kruhem (Kalibrace… → 2/2 kruh)"; r.add(ct); }
        else r.add(ratio("track", "Otáčení – enkodéry proti SLAM (rozchod)", turn, "otoč se na místě aspoň o 45° a zastav (po korekci pojezdu)", "track", "zkontroluj rozchod kol, prokluz při otáčení"));
        Item gy = ratio("gyro", "Otáčení – IMU gyro proti SLAM", gyro, "otoč se na místě aspoň o 45° a zastav", "", "IMU otáčení neodpovídá – kalibrace gyra (panel IMU) nebo zrcadlení os");
        if (!imuOk && gy.level == NA) gy.text = "podvozek nehlásí IMU";
        if (gy.level == WARN && !Double.isNaN(gy.factor)) { gy.factor = Double.NaN; gy.fix = ""; gy.text += " (oprav kalibrací gyra v panelu IMU)"; }
        r.add(gy);
        Item h = new Item(); h.key = "drift"; h.name = "Kurz IMU – drift proti SLAM"; h.n = drift.size();
        if (drift.size() < 2 || drift.get(drift.size() - 1)[0] - drift.get(0)[0] < 60000) { h.level = NA; h.text = imuOk ? "sleduji (potřeba ≥ 1 min se zastaveními)" : "podvozek nehlásí IMU"; }
        else {
            double[] a = drift.get(0), b = drift.get(drift.size() - 1); double rate = (b[1] - a[1]) / ((b[0] - a[0]) / 60000.0);
            h.level = Math.abs(rate) < 1 ? OK : Math.abs(rate) < 5 ? WARN : BAD;
            h.text = String.format(Locale.US, "%+.1f °/min%s", rate, Math.abs(rate) >= 1 ? " – IMU ujíždí, SLAM kurz opravuje (" + (Math.abs(rate) >= 5 ? "rekalibruj gyro, rušení magnetometru?" : "drobný drift") + ")" : "");
        }
        r.add(h);
        return r;
    }

    /** Navrzena nova hodnota pro korekci: ppm nebo track (NaN = nic). */
    public synchronized double proposed(String key) {
        for (Item it : items()) if (it.key.equals(key) && !Double.isNaN(it.factor)) {
            if ("ppm".equals(key) && ppm > 0) return ppm * it.factor;
            if ("track".equals(key) && track > 0) return track * it.factor;
        }
        return Double.NaN;
    }
}
