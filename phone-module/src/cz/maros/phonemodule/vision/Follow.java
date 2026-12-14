package cz.maros.phonemodule.vision;

/**
 * Sledovani objektu (barva / sablona) podvozkem: drzi odstup od cile, vyhyba se prekazkam podle lidaru a ztraceny cil
 * hleda znovu: 1) chvili ceka (zakryti), 2) dojede na posledni znamou polohu cile (odometrie), 3) otaci se na stranu,
 * kde cil zmizel, az 360 st, 4) vzda to. Vystup: zmena kurzu [st, + vpravo] a vykon 0..1 pro podvozek s IMU
 * (nebo x, y pro joystick).
 */
public final class Follow {
    public double followDist = 1.0, tol = 0.15, maxPow = 0.55, minPow = 0.15, searchPow = 0.30, searchStep = 35;
    public long waitMs = 700, gotoMs = 8000;
    public final Avoid avoid = new Avoid();

    public static final int IDLE = 0, FOLLOW = 1, WAIT = 2, GOTO_LAST = 3, SEARCH = 4, LOST = 5;
    public int state = IDLE;
    public String msg = "";
    public double hdgErr, pow, dist = Double.NaN, bearing;
    public int reacquired;
    private double le = Double.NaN, ln, lastBear;   // posledni znama poloha cile (svet odometrie) a smer, kde zmizel
    private long lostAt; private double searched, lastH = Double.NaN;

    public void start() { state = FOLLOW; msg = "sleduji"; le = Double.NaN; reacquired = 0; }
    public void stop(String why) { state = IDLE; msg = why; pow = 0; hdgErr = 0; }
    public boolean active() { return state != IDLE && state != LOST; }

    static double wrap180(double a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }

    /**
     * meas = cil v souradnicich robota {vpred F, vlevo L} nebo null (neni videt); pose = odometrie {e, n, hdg} nebo null;
     * lidar = body {f[], r[]} s poctem n (null = bez lidaru).
     */
    public void update(long now, double[] meas, double[] pose, float[] lf, float[] lr, int ln0) {
        if (state == IDLE || state == LOST) { pow = 0; return; }
        boolean lidar = lf != null && ln0 > 0;
        if (meas != null) {
            if (state != FOLLOW) { reacquired++; state = FOLLOW; }
            dist = Math.hypot(meas[0], meas[1]);
            bearing = Math.toDegrees(Math.atan2(-meas[1], meas[0]));            // + = vpravo
            lastBear = bearing;
            if (pose != null) { double h = Math.toRadians(pose[2]), s = Math.sin(h), c = Math.cos(h); le = pose[0] + meas[0] * s - meas[1] * c; this.ln = pose[1] + meas[0] * c + meas[1] * s; }
            double e = dist - followDist;
            double want = bearing, p;
            if (Math.abs(e) < tol) p = 0;                                          // v odstupu: jen natacet za cilem
            else if (e > 0) p = Math.min(maxPow, minPow + (maxPow - minPow) * Math.min(1, e / 0.5));
            else p = 0;                                                            // moc blizko: stat (necouvat naslepo)
            if (Math.abs(bearing) > 30) p = 0;                                     // nejdriv natocit
            if (lidar && p > 0) {
                want = avoid.choose(bearing, dist, lf, lr, ln0);
                if (avoid.blocked) { p = 0; msg = "překážka – čekám / natáčím"; }
                else { if (avoid.front < followDist * 0.6) p = Math.min(p, minPow); msg = Math.abs(wrap180(want - bearing)) > 3 ? String.format(java.util.Locale.US, "objíždím překážku (%+.0f°)", want - bearing) : "sleduji"; }
            } else msg = p == 0 && Math.abs(e) < tol ? "v odstupu" : "sleduji";
            hdgErr = want; pow = p; lostAt = 0;
            return;
        }
        // cil neni videt
        if (lostAt == 0) { lostAt = now; state = WAIT; msg = "cíl zmizel – chvíli čekám"; }
        pow = 0; hdgErr = 0;
        long t = now - lostAt;
        if (state == WAIT) {
            if (t < waitMs) return;
            state = pose != null && !Double.isNaN(le) ? GOTO_LAST : SEARCH; searched = 0; lastH = Double.NaN;
        }
        if (state == GOTO_LAST) {
            double h = Math.toRadians(pose[2]), s = Math.sin(h), c = Math.cos(h), dE = le - pose[0], dN = this.ln - pose[1];
            double F = dE * s + dN * c, R = dE * c - dN * s, d = Math.hypot(F, R), b = Math.toDegrees(Math.atan2(R, F));
            if (d < followDist * 0.8 || t > gotoMs) { state = SEARCH; searched = 0; lastH = Double.NaN; }
            else {
                double want = b, p = Math.abs(b) > 30 ? 0 : Math.min(maxPow * 0.7, minPow + 0.2 * d);
                if (lidar && p > 0) { want = avoid.choose(b, d, lf, lr, ln0); if (avoid.blocked) { state = SEARCH; searched = 0; lastH = Double.NaN; } }
                if (state == GOTO_LAST) { hdgErr = want; pow = p; msg = String.format(java.util.Locale.US, "jedu na poslední místo cíle (%.1f m)", d); return; }
            }
        }
        if (state == SEARCH) {                                                     // otacet na stranu, kde cil zmizel, az 360 st
            if (pose != null) { if (!Double.isNaN(lastH)) searched += Math.abs(wrap180(pose[2] - lastH)); lastH = pose[2]; }
            else searched += 4;                                                    // bez odometrie odhad ~ po snimcich
            if (searched >= 360) { state = LOST; msg = "cíl nenalezen (otočil jsem se dokola)"; pow = 0; hdgErr = 0; return; }
            hdgErr = (lastBear >= 0 ? 1 : -1) * searchStep; pow = 0;
            msg = String.format(java.util.Locale.US, "hledám cíl – otáčím se %s (%.0f°)", lastBear >= 0 ? "doprava" : "doleva", searched);
        }
    }
}
