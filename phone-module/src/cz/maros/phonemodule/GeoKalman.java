package cz.maros.phonemodule;

/**
 * Kalmanuv filtr polohy GPS s fuzi senzoru (modul i telefon operatora).
 *
 * Stav v mistni rovine (m): vychod, sever, rychlost vychod, rychlost sever; vyska zvlast (vyska, stoupani).
 * - Mereni polohy vazena podle presnosti fixu, poctu satelitu a zdroje (GPS / sit), po vypadku signalu
 *   jsou prvni fixy nedueryhodne.
 * - Mereni rychlosti z Dopplera GPS (presnejsi nez rozdil poloh) – i "stojim" (rychlost ~0), coz brani
 *   falesnemu posunu stojiciho prijimace.
 * - Klid z IMU (akcelerometr bez chveni, gyro bez otaceni): nulova rychlost a velmi male procesni sumy,
 *   poloha se jen zpresnuje prumerovanim.
 * - Hradlo (Mahalanobis): odskoky (odrazy, ztrata satelitu) se zahodi; kdyz nova poloha drzi
 *   konzistentne nekolik fixu, filtr se na ni presune (skutecny presun, ne odskok).
 * - Bez fixu: odhad pokracuje s tlumenou rychlosti (zadny ujizdejici "dead reckoning"), nejistota roste.
 * - get(now): stav predpovezeny na okamzik vykresleni – plynuly pohyb mezi fixy.
 *
 * Ciste Java (Android 2.3+), vlaknove bezpecne.
 */
public class GeoKalman {

    private static final double R_EARTH = 6378137.0, D2R = Math.PI / 180;
    private static final double GATE = 16.0;           // chi2, 2 stupne volnosti (~99,97 %)
    private static final double GATE_STILL = 9.2;      // v klidu prisnejsi (~99 %)

    private boolean init;
    private double lat0, lon0, mLon;                   // pocatek mistni roviny a metru na stupen delky
    private final double[] x = new double[4];          // e, n, ve, vn
    private final double[][] P = new double[4][4];
    private long t;                                    // cas stavu (uptime ms)

    // vyska
    private double alt = Double.NaN, vz, a00, a01, a11;
    private int altRef = -1;                           // 0 = nad elipsoidem, 1 = nadmorska (MSL)

    // kvalita
    private long lastFix, lastGood, stillAt;
    private boolean still;
    private int rej, warm, dopStill, dopMove;          // dopMove: kolik fixu po sobe jasny pohyb (Doppler)                   // dopStill: kolik fixu po sobe hlasi Doppler ~0 m/s
    private double rejE = Double.NaN, rejN;
    private double accMed = 10;                        // pomalu se menici typicka presnost
    public volatile int accepted, rejected, resets;
    public volatile String state = "init";             // init, gps, still, coast, lost

    /** Klid podle IMU (vola se prubezne, platnost 2 s). */
    public synchronized void setStill(boolean s, long now) {
        still = s;
        stillAt = now;
    }

    private boolean isStill(long now) { return still && now - stillAt < 2000; }

    public synchronized boolean ready() { return init; }

    /**
     * Novy fix. acc = presnost (m, 68 %), &lt;= 0 neznama; speed m/s a bearing st (NaN = neni);
     * sats = pouzite satelity (-1 nezname); gps = zdroj GPS (jinak sit); altM = vyska (NaN) a jeji reference.
     * Vraci true, kdyz byl fix prijat.
     */
    public synchronized boolean update(long now, double lat, double lon, double acc, double speed, double bearing,
                                       int sats, boolean gps, double altM, boolean altMsl, double vAcc) {
        if (Double.isNaN(lat) || Double.isNaN(lon) || Math.abs(lat) > 89.9) return false;
        if (acc <= 0 || Double.isNaN(acc)) acc = gps ? 15 : 60;
        boolean gap = lastFix > 0 && now - lastFix > 5000;
        lastFix = now;
        if (gap) warm = 2;                             // po vypadku jsou prvni fixy casto spatne
        boolean rtk = acc < 0.5;                        // RTK fix/float: centimetry – neprumerovat pryc
        double sig = Math.max(rtk ? 0.01 : 1.5, acc * 0.8);   // presnost Androidu je 68% polomer -> sigma osy
        if (!gps) sig *= 1.5;
        if (sats >= 0 && sats < 4) sig *= 3;
        else if (sats >= 0 && sats < 6) sig *= 1.4;
        if (acc > 3 * accMed && acc > 10) sig *= 2;     // skok presnosti nahoru = podezrely fix
        if (rtk) warm = 0;
        if (warm > 0) { sig *= 2; warm--; }
        if (gps && sats != 0) accMed += (Math.min(acc, 200) - accMed) * 0.1;

        if (!init || now - lastGood > 120000) { reset(now, lat, lon, sig, altM, altMsl, vAcc, acc); return true; }
        if (gps && !Double.isNaN(speed)) { dopStill = speed < 0.3 ? dopStill + 1 : 0; dopMove = speed > 0.8 ? dopMove + 1 : 0; }
        predict(now);
        boolean st = isStill(now);
        double[] z = en(lat, lon);
        double R = sig * sig;
        // inovace a Mahalanobis
        double y0 = z[0] - x[0], y1 = z[1] - x[1];
        double s00 = P[0][0] + R, s01 = P[0][1], s11 = P[1][1] + R;
        double det = s00 * s11 - s01 * s01;
        double d2 = (y0 * y0 * s11 - 2 * y0 * y1 * s01 + y1 * y1 * s00) / det;
        double gate = st ? GATE_STILL : GATE;
        if (d2 > gate) {
            rejected++;
            // konzistentni presun (vice fixu za sebou blizko sebe, daleko od odhadu) = skutecny posun
            if (!Double.isNaN(rejE) && Math.hypot(z[0] - rejE, z[1] - rejN) < 3 * sig + 5) rej++; else rej = 1;
            rejE = z[0]; rejN = z[1];
            boolean longGap = now - lastGood > 15000;
            if (rej >= (st ? 6 : 4) || (longGap && rej >= 2)) {
                reset(now, lat, lon, sig, altM, altMsl, vAcc, acc);
                resets++;
                return true;
            }
            state = "gps";
            return false;
        }
        rej = 0; rejE = Double.NaN;
        // soft: velka (ale prijata) odchylka -> zvetsit R, at jeden fix nevytrhne odhad
        if (d2 > 6) { double f = d2 / 6; R *= f; s00 = P[0][0] + R; s11 = P[1][1] + R; det = s00 * s11 - s01 * s01; }
        updPos(y0, y1, s00, s01, s11, det);
        accepted++;
        lastGood = now;
        // rychlost z Dopplera
        if (gps && !Double.isNaN(speed) && speed >= 0) {
            if (speed > 0.8 && !Double.isNaN(bearing)) {
                double sv = 0.3 + 0.06 * speed;
                updVel(speed * Math.sin(bearing * D2R), speed * Math.cos(bearing * D2R), sv * sv);
            } else if (speed < 0.4) {
                double sv = dopStill >= 3 ? 0.12 : 0.35;
                updVel(0, 0, sv * sv);                  // prijimac stoji: nepohybovat bodem
            }
        }
        if (st) zupt();
        // vyska
        if (!Double.isNaN(altM)) altUpdate(altM, altMsl, Double.isNaN(vAcc) || vAcc <= 0 ? Math.max(3, acc * 1.5) : vAcc);
        state = st ? "still" : "gps";
        return true;
    }

    private void reset(long now, double lat, double lon, double sig, double altM, boolean altMsl, double vAcc, double acc) {
        lat0 = lat; lon0 = lon; mLon = R_EARTH * D2R * Math.cos(lat * D2R);
        x[0] = x[1] = x[2] = x[3] = 0;
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) P[i][j] = 0;
        P[0][0] = P[1][1] = sig * sig; P[2][2] = P[3][3] = 4;
        t = now; init = true; lastGood = now; rej = 0; rejE = Double.NaN;
        alt = Double.NaN; altRef = -1;
        if (!Double.isNaN(altM)) altUpdate(altM, altMsl, Double.isNaN(vAcc) || vAcc <= 0 ? Math.max(3, acc * 1.5) : vAcc);
        state = "gps";
    }

    private double[] en(double lat, double lon) {
        double dl = lon - lon0;
        if (dl > 180) dl -= 360; else if (dl < -180) dl += 360;
        return new double[] { dl * mLon, (lat - lat0) * R_EARTH * D2R };
    }

    /** Predikce stavu na cas now (meni stav). */
    private void predict(long now) {
        double dt = (now - t) / 1000.0;
        if (dt <= 0) return;
        if (dt > 60) dt = 60;
        t = now;
        boolean st = isStill(now);
        long since = now - lastGood;
        // tlumeni rychlosti: bez fixu rychlost slabne (zadne ujizdeni), v klidu hned nula
        double tau = st ? 0.3 : since > 2500 ? coastTau() : 30;
        double a = Math.exp(-dt / tau);
        boolean ds = dopStill >= 3 && !(still && now - stillAt < 2000) && since < 2500;   // stoji podle Dopplera (bez IMU)
        double q = st ? 0.03 : ds ? 0.05 : 1.2;         // m/s^2 nahodne zrychleni
        double q2 = q * q;
        // F = [1 0 g 0; 0 1 0 g; 0 0 a 0; 0 0 0 a], g = tau(1-a) (integral tlumene rychlosti)
        double g = tau * (1 - a);
        x[0] += g * x[2]; x[1] += g * x[3]; x[2] *= a; x[3] *= a;
        for (int ax = 0; ax < 2; ax++) {
            int p = ax, v = ax + 2;
            double pp = P[p][p], pv = P[p][v], vv = P[v][v];
            P[p][p] = pp + 2 * g * pv + g * g * vv + q2 * dt * dt * dt / 3;
            P[p][v] = P[v][p] = a * (pv + g * vv) + q2 * dt * dt / 2;
            P[v][v] = a * a * vv + q2 * dt;
        }
        // krizove cleny os (e-n) jen tlumit
        double cpn = P[0][1], cpv = P[0][3], cvp = P[2][1], cvv = P[2][3];
        P[0][1] = P[1][0] = cpn + g * (cpv + cvp) + g * g * cvv;
        P[0][3] = P[3][0] = a * (cpv + g * cvv);
        P[2][1] = P[1][2] = a * (cvp + g * cvv);
        P[2][3] = P[3][2] = a * a * cvv;
        if (!Double.isNaN(alt)) {
            double av = st ? 0 : Math.exp(-dt / (since > 2500 ? 3 : 20));
            double ga = since > 2500 ? 3 * (1 - av) : dt;
            alt += ga * vz; vz *= av;
            double qa = st ? 0.01 : 0.25;
            double n00 = a00 + 2 * ga * a01 + ga * ga * a11 + qa * dt * dt * dt / 3, n01 = av * (a01 + ga * a11) + qa * dt * dt / 2, n11 = av * av * a11 + qa * dt;
            a00 = n00; a01 = n01; a11 = n11;
        }
        if (since > 30000) state = "lost"; else if (since > 3000) state = "coast"; else if (st) state = "still";
    }

    /** Bez fixu: rychlost slabne za ~6 s pri jistem pohybu (Doppler), jinak za ~3 s. */
    private double coastTau() { return dopMove >= 3 ? 6 : 3; }

    /** Mereni polohy (H = [I 0]). */
    private void updPos(double y0, double y1, double s00, double s01, double s11, double det) {
        double i00 = s11 / det, i01 = -s01 / det, i11 = s00 / det;
        double[][] K = new double[4][2];
        for (int r = 0; r < 4; r++) {
            K[r][0] = P[r][0] * i00 + P[r][1] * i01;
            K[r][1] = P[r][0] * i01 + P[r][1] * i11;
        }
        for (int r = 0; r < 4; r++) x[r] += K[r][0] * y0 + K[r][1] * y1;
        double[][] n = new double[4][4];
        for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) n[r][c] = P[r][c] - K[r][0] * P[0][c] - K[r][1] * P[1][c];
        sym(n);
    }

    /** Mereni rychlosti (H = [0 I]). */
    private void updVel(double ve, double vn, double R) {
        double y0 = ve - x[2], y1 = vn - x[3];
        double s00 = P[2][2] + R, s01 = P[2][3], s11 = P[3][3] + R, det = s00 * s11 - s01 * s01;
        if (det <= 0) return;
        double i00 = s11 / det, i01 = -s01 / det, i11 = s00 / det;
        double[][] K = new double[4][2];
        for (int r = 0; r < 4; r++) {
            K[r][0] = P[r][2] * i00 + P[r][3] * i01;
            K[r][1] = P[r][2] * i01 + P[r][3] * i11;
        }
        for (int r = 0; r < 4; r++) x[r] += K[r][0] * y0 + K[r][1] * y1;
        double[][] n = new double[4][4];
        for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) n[r][c] = P[r][c] - K[r][0] * P[2][c] - K[r][1] * P[3][c];
        sym(n);
    }

    /** Klid z IMU: nulova rychlost. */
    private void zupt() { updVel(0, 0, 0.05 * 0.05); }

    private void sym(double[][] n) {
        for (int r = 0; r < 4; r++) for (int c = r; c < 4; c++) { double v = (n[r][c] + n[c][r]) / 2; P[r][c] = P[c][r] = v; }
        for (int i = 0; i < 4; i++) if (P[i][i] < 1e-6) P[i][i] = 1e-6;
    }

    private void altUpdate(double h, boolean msl, double sig) {
        int ref = msl ? 1 : 0;
        if (Double.isNaN(alt) || ref != altRef) { alt = h; vz = 0; a00 = sig * sig; a01 = 0; a11 = 1; altRef = ref; return; }
        double R = sig * sig, y = h - alt, s = a00 + R;
        if (y * y / s > GATE / 2 && y * y > 400) return;    // odskok vysky (> 20 m a mimo hradlo)
        double k0 = a00 / s, k1 = a01 / s;
        alt += k0 * y; vz += k1 * y;
        double n00 = a00 - k0 * a00, n01 = a01 - k0 * a01, n11 = a11 - k1 * a01;
        a00 = n00; a01 = n01; a11 = Math.max(1e-4, n11);
    }

    /**
     * Odhad na cas now (stav se nemeni): {lat, lon, presnost m (68 %), ve, vn, rychlost m/s,
     * kurz st (NaN pod 0,7 m/s), vyska (NaN), stari posledniho prijateho fixu s, vyska je MSL (1/0)}.
     * null = jeste neni zadny fix.
     */
    public synchronized double[] get(long now) {
        if (!init) return null;
        double dt = Math.max(0, Math.min(3, (now - t) / 1000.0));
        boolean st = isStill(now);
        long since = now - lastGood;
        double tau = st ? 0.3 : since > 2500 ? coastTau() : 30, a = Math.exp(-dt / tau), g = tau * (1 - a);
        double e = x[0] + g * x[2], n = x[1] + g * x[3], ve = x[2] * a, vn = x[3] * a;
        double var = (P[0][0] + P[1][1]) / 2;   // presnost posledniho odhadu polohy
        double sp = Math.hypot(ve, vn);
        double h = Double.NaN;
        if (!Double.isNaN(alt)) h = alt + (st ? 0 : Math.min(dt, 3) * vz);
        return new double[] {
            lat0 + n / (R_EARTH * D2R), lon0 + e / mLon, Math.sqrt(var) * 1.5,
            ve, vn, sp, sp > 0.7 ? (Math.atan2(ve, vn) / D2R + 360) % 360 : Double.NaN, h, since / 1000.0, altRef == 1 ? 1 : 0 };
    }

    /** Kratky popis stavu pro GUI. */
    public synchronized String describe() {
        return state + " · přijato " + accepted + " · zahozeno " + rejected + (resets > 0 ? " · přesunů " + resets : "");
    }

    /** Detektor klidu z akcelerometru (a volitelne gyra): rozptyl velikosti zrychleni za ~1 s. */
    public static class StillDetector {
        private double mean = 9.81, var = 1;
        private long tA;
        private double gyro = 0;
        private long gyroAt;

        public synchronized void acc(float ax, float ay, float az, long now) {
            double m = Math.sqrt(ax * ax + ay * ay + az * az);
            double dt = tA == 0 ? 0.02 : Math.max(0.001, Math.min(0.5, (now - tA) / 1000.0));
            tA = now;
            double al = Math.min(1, dt / 0.8);
            double d = m - mean;
            mean += al * d;
            var += al * (d * d - var);
        }

        /** Velikost uhlove rychlosti rad/s. */
        public synchronized void gyro(float gx, float gy, float gz, long now) {
            double w = Math.sqrt(gx * gx + gy * gy + gz * gz);
            double dt = gyroAt == 0 ? 0.02 : Math.max(0.001, Math.min(0.5, (now - gyroAt) / 1000.0));
            gyroAt = now;
            gyro += Math.min(1, dt / 0.5) * (w - gyro);
        }

        /** Klid: chveni pod ~0,12 m/s^2 a (je-li gyro) otaceni pod ~3 st/s; null = bez dat. */
        public synchronized Boolean still(long now) {
            if (tA == 0 || now - tA > 1500) return null;
            boolean g = gyroAt == 0 || now - gyroAt > 1500 || gyro < 0.05;
            return Math.sqrt(var) < 0.12 && g;
        }
    }
}
