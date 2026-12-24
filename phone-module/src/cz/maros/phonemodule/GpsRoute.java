package cz.maros.phonemodule;

import java.util.List;

/**
 * Jízda po trase jen podle zeměpisné polohy (bez SLAM): RTK / fúze RTK + optický tok PMW3901, kurz z IMU podvozku.
 * Pro RC auto bez lidaru, robot s jedním D800 (svislý / příčný / otočný paprsek, mapování bez SLAM) a venkovní měření.
 *
 * Kurz IMU podvozku nemusí mířit na sever (gyro): odchylka „sever − IMU“ se změří na začátku krátkou rovnou jízdou
 * (zaměření kurzu) a pak se průběžně dolaďuje z kurzu nad zemí při rovné jízdě. Bez IMU řídí podle kurzu nad zemí z polohy.
 * Sledování: nejbližší místo na trase (jen dopředu), cíl před sebou (pure pursuit), zpomalení v zatáčkách a před cílem.
 * Čistá Java bez Androidu (host test GpsRouteTest).
 */
public final class GpsRoute {
    public static final int ALIGN = 0, FOLLOW = 1, DONE = 2, FAIL = 3;
    /** Výstup kroku: 0 stát, 1 kurz (hdg v souřadnicích IMU podvozku + výkon), 2 joystick (turn, fwd -1..1). */
    public int out; public double hdg, power, turn, fwd;
    public int state = ALIGN; public String msg = "zaměřuji kurz – rovně 2 m";

    // nastavení
    public double vmax = 0.6, look = 1.2, goalTol = 0.4, offTol = 3.0, maxSigma = 1.5, alignM = 1.8;
    // trasa v místních metrech (východ, sever) od prvního bodu
    final double[] e, n, cum; final double lat0, lon0, kx; final int[] markAt; public int marksPassed;
    // stav
    public double off = Double.NaN;            // sever − IMU [°]
    /** Boční posun cíle od trasy [m] (+ vpravo) – objíždění překážky (Bypass). */
    public double shift;
    /** Ujetá dráha po zemi [m] (z polohy). */
    public double travel;
    double lastPe = Double.NaN, lastPn;
    public double along, xtrack, remain, speed; int seg;
    double ae = Double.NaN, an, ah, lastE = Double.NaN, lastN; long lastT, farSince, waitSince;
    double cogE = Double.NaN, cogN, cogH = Double.NaN; long cogT;

    public GpsRoute(List<double[]> ll, List<Boolean> marks) {
        int m = ll.size(); e = new double[m]; n = new double[m]; cum = new double[m];
        lat0 = ll.get(0)[0]; lon0 = ll.get(0)[1]; kx = 111320.0 * Math.cos(Math.toRadians(lat0));
        int mk = 0; for (int i = 0; i < m; i++) if (marks != null && i < marks.size() && marks.get(i)) mk++;
        markAt = new int[mk]; mk = 0;
        for (int i = 0; i < m; i++) {
            e[i] = (ll.get(i)[1] - lon0) * kx; n[i] = (ll.get(i)[0] - lat0) * 111320.0;
            cum[i] = i == 0 ? 0 : cum[i - 1] + Math.hypot(e[i] - e[i - 1], n[i] - n[i - 1]);
            if (marks != null && i < marks.size() && marks.get(i)) markAt[mk++] = i;
        }
    }
    public double length() { return cum[cum.length - 1]; }
    /** Index bodu trasy nejblíže poloze (navázání), -1 = dál než maxM. */
    public int nearest(double lat, double lon, double maxM) {
        double pe = (lon - lon0) * kx, pn = (lat - lat0) * 111320.0, best = maxM; int bi = -1;
        for (int i = 0; i < e.length; i++) { double d = Math.hypot(e[i] - pe, n[i] - pn); if (d < best) { best = d; bi = i; } }
        return bi;
    }
    /** Odchylka IMU od severu je už známá (fúze ji zaměřila z RTK): rovnou sledovat trasu. */
    public void preset(double offDeg) { off = wrap360(offDeg); state = FOLLOW; msg = "kurz IMU převzat z fúze"; }
    public void startAt(int i) { seg = Math.max(0, Math.min(e.length - 2, i)); along = cum[seg]; }

    /**
     * Jeden krok (5–25 Hz). lat/lon/sigma = poloha (fúze), imu = kurz IMU podvozku [°] (NaN = není), now [ms].
     * Vrací out (0 stát, 1 kurz, 2 joystick).
     */
    public int step(double lat, double lon, double sigma, double imu, long now) {
        out = 0; power = turn = fwd = 0;
        if (state == DONE || state == FAIL) return out;
        if (Double.isNaN(lat) || Double.isNaN(sigma) || sigma > maxSigma) {
            if (waitSince == 0) waitSince = now;
            msg = Double.isNaN(lat) ? "čekám na polohu (RTK / fúze)" : String.format(java.util.Locale.US, "čekám na přesnou polohu (±%.1f m)", sigma);
            if (now - waitSince > 60000) { state = FAIL; msg = "poloha nepřesná přes minutu – stojím"; }
            lastE = Double.NaN; return out;
        }
        waitSince = 0;
        double pe = (lon - lon0) * kx, pn = (lat - lat0) * 111320.0;
        // rychlost a kurz nad zemí (z posunu ≥ 0,4 m)
        if (!Double.isNaN(lastE) && now > lastT) { double d = Math.hypot(pe - lastE, pn - lastN); speed += (d / ((now - lastT) / 1000.0) - speed) * 0.3; if (d < 2) travel += d; }
        lastE = pe; lastN = pn; lastT = now;
        if (Double.isNaN(cogE)) { cogE = pe; cogN = pn; cogT = now; }
        else if (Math.hypot(pe - cogE, pn - cogN) >= Math.max(0.4, 2 * sigma)) {
            double h = Math.toDegrees(Math.atan2(pe - cogE, pn - cogN));
            if (!Double.isNaN(imu) && !Double.isNaN(off) && now - cogT < 3000 && Math.abs(wrap(ah - h)) < 12) off = wrap360(off + 0.15 * wrap(h - imu - off));   // doladění při rovné jízdě
            cogH = h; cogE = pe; cogN = pn; cogT = now;
        }
        if (state == ALIGN) {
            if (Double.isNaN(ae)) { ae = pe; an = pn; ah = imu; }
            double d = Math.hypot(pe - ae, pn - an);
            if (Double.isNaN(imu)) { if (d >= alignM) { state = FOLLOW; } else { out = 2; fwd = 0.35; msg = "zaměřuji kurz z polohy"; return out; } }
            else if (d >= alignM) { off = wrap360(Math.toDegrees(Math.atan2(pe - ae, pn - an)) - imu); state = FOLLOW; }
            else { if (d > 6) { state = FAIL; msg = "zaměření kurzu: poloha skáče"; return out; } out = 1; hdg = ah; power = 0.35; msg = String.format(java.util.Locale.US, "zaměřuji kurz – rovně %.1f / %.1f m", d, alignM); return out; }
        }
        // nejbližší místo na trase (jen dopředu, okno 30 m)
        double best = Double.MAX_VALUE; int bs = seg; double bt = 0;
        for (int i = seg; i < e.length - 1 && cum[i] <= along + 30; i++) {
            double dx = e[i + 1] - e[i], dy = n[i + 1] - n[i], L2 = dx * dx + dy * dy, t = L2 < 1e-9 ? 0 : ((pe - e[i]) * dx + (pn - n[i]) * dy) / L2;
            t = Math.max(0, Math.min(1, t)); double qx = e[i] + t * dx, qy = n[i] + t * dy, d = Math.hypot(pe - qx, pn - qy);
            if (d < best - 1e-6) { best = d; bs = i; bt = t; }
        }
        seg = bs; double sl = cum[bs + 1] - cum[bs]; along = Math.max(along, cum[bs] + bt * sl); remain = length() - along;
        { double dx = e[bs + 1] - e[bs], dy = n[bs + 1] - n[bs]; xtrack = sl < 1e-6 ? best : ((pe - e[bs]) * dy - (pn - n[bs]) * dx) / sl; }
        while (marksPassed < markAt.length && cum[markAt[marksPassed]] <= along) marksPassed++;
        if (Math.hypot(pe - e[e.length - 1], pn - n[n.length - 1]) < Math.max(goalTol, 1.5 * sigma) && remain < 2) { state = DONE; msg = "trasa dokončena"; return out; }
        lastPe = pe; lastPn = pn;
        if (best > offTol + Math.abs(shift)) { if (farSince == 0) farSince = now; else if (now - farSince > 6000) { state = FAIL; msg = String.format(java.util.Locale.US, "mimo trasu %.1f m – stojím", best); return out; } }
        else farSince = 0;
        // cíl před sebou
        double la = Math.max(look, 1.5 * speed) + Math.min(best, 2);
        double[] a = shifted(along + la, shift); double brg = Math.toDegrees(Math.atan2(a[0] - pe, a[1] - pn));
        // zpomalení: ostrost zatáčky v příštích 3 m a vzdálenost do cíle
        double[] b = at(along + 3), c0 = at(along);
        double t1 = Math.toDegrees(Math.atan2(b[0] - c0[0], b[1] - c0[1])), sharp = Math.abs(wrap(t1 - brg));
        double v = vmax * Math.max(0.35, 1 - sharp / 90) ; v = Math.min(v, Math.max(0.15, remain * 0.6));
        double cur = !Double.isNaN(imu) && !Double.isNaN(off) ? wrap360(imu + off) : cogH;
        double err = Double.isNaN(cur) ? 0 : wrap(brg - cur);
        if (Math.abs(err) > 60) v = Math.min(v, 0.15);
        ah = brg;
        if (!Double.isNaN(imu) && !Double.isNaN(off)) { out = 1; hdg = wrap360(brg - off); power = v / Math.max(0.1, vmax); }
        else { out = 2; fwd = v / Math.max(0.1, vmax); turn = Math.max(-1, Math.min(1, err / 45)); }
        msg = String.format(java.util.Locale.US, "jedu po trase %.0f / %.0f m, odchylka %.2f m", along, length(), xtrack);
        return out;
    }
    /** Bod trasy ve vzdálenosti s posunutý o sh metrů kolmo vpravo (+) / vlevo (−). */
    double[] shifted(double s, double sh) {
        double[] p = at(s); if (Math.abs(sh) < 1e-6) return p;
        double[] q = at(s + 0.5), r = at(s - 0.5); double dx = q[0] - r[0], dy = q[1] - r[1], L = Math.hypot(dx, dy);
        if (L < 1e-6) return p;
        return new double[] { p[0] + sh * dy / L, p[1] - sh * dx / L };
    }
    /** Směr k cíli pro boční posun sh od severu [°] z poslední polohy (pro kontrolu volna lidarem), NaN = neznámý. */
    public double aimBearing(double sh) {
        if (Double.isNaN(lastPe)) return Double.NaN;
        double la = Math.max(look, 1.5 * speed) + Math.min(Math.abs(xtrack - sh), 2);
        double[] a = shifted(along + la, sh); return Math.toDegrees(Math.atan2(a[0] - lastPe, a[1] - lastPn));
    }
    /** Je místo posunuté o sh vedle trasy (u robota) – pro kontrolu hranice oblasti: {lat, lon}. */
    public double[] shiftedLatLon(double sh) { double[] p = shifted(along + 1.0, sh); return new double[] { lat0 + p[1] / 111320.0, lon0 + p[0] / kx }; }
    double[] at(double s) {
        s = Math.max(0, Math.min(length(), s)); int i = 0; while (i < cum.length - 2 && cum[i + 1] < s) i++;
        double L = cum[i + 1] - cum[i], t = L < 1e-9 ? 0 : (s - cum[i]) / L;
        return new double[] { e[i] + t * (e[i + 1] - e[i]), n[i] + t * (n[i + 1] - n[i]) };
    }
    static double wrap(double a) { a = (a + 540) % 360; if (a < 0) a += 360; return a - 180; }
    static double wrap360(double a) { a %= 360; return a < 0 ? a + 360 : a; }
}
