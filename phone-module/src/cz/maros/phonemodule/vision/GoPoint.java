package cz.maros.phonemodule.vision;

/**
 * Jizda na bod klepnuty v obraze kamery (bez lidaroveho SLAM modulu).
 *
 * Cil je bod na zemi; drzi se ve svetovych souradnicich vizualni odometrie (E, N) a kdyz ho sledovac sablony
 * v obraze vidi, jeho poloha se z mereni zpresnuje (odometrie ujizdi, sledovac ne). Bez odometrie se jede
 * jen podle sledovace (relativni cil z kazdeho snimku). Vystup = joystick {x zataceni vpravo +, y plyn vpred +}.
 *
 * Bezpecnost: vypnuti po dosazeni cile, po case, po ujeti vic nez maxDistM, pri ztrate polohy i cile,
 * kdyz chybi snimky (aktivita posila 0) a pri kazdem zasahu rucniho rizeni (aktivita vola stop).
 */
public final class GoPoint {
    public double maxSpeed = 0.45, minSpeed = 0.20, turnPow = 0.38, arriveM = 0.30, maxDistM = 12, steerPerDeg = 1 / 40.0, turnInPlaceDeg = 30;
    public long timeoutMs = 90000;

    public boolean active, reached;
    public String state = "";
    public double te, tn;                 // cil ve svetovych souradnicich odometrie
    public double dist = Double.NaN, err = Double.NaN;     // vzdalenost [m] a odchylka smeru [st] (+ = cil vpravo)
    public int fixes;                     // kolikrat sledovac cil zpresnil
    public double hdgErr, pow;            // pro podvozek s IMU: zmena kurzu [st, + vpravo] a vykon 0..1 (0 = natocit na miste)
    private double se, sn;                // start
    private long t0;
    private int lost;
    private double lastF = Double.NaN, lastL;      // posledni relativni cil (pro jizdu jen se sledovacem)

    static double clamp(double v, double a, double b) { return v < a ? a : v > b ? b : v; }

    /** Start: cil {vpred F, vlevo L} [m] od robota v okamziku klepnuti, poloha robota z odometrie. */
    public void start(double F, double L, double e, double n, double hdgDeg, long now) {
        double h = Math.toRadians(hdgDeg), s = Math.sin(h), c = Math.cos(h);
        te = e + F * s - L * c; tn = n + F * c + L * s;
        se = e; sn = n; t0 = now; lost = 0; fixes = 0; reached = false; active = true;
        lastF = F; lastL = L; dist = Math.hypot(F, L); err = Math.toDegrees(Math.atan2(-L, F));
        state = String.format(java.util.Locale.US, "jedu na bod %.1f m", dist);
    }

    public void stop(String why) { active = false; state = why; }

    /**
     * Krok rizeni. poseOk = odometrie sleduje (e, n, hdg platne); meas = cil zmereny sledovacem {F, L} v souradnicich robota nebo null.
     * Vraci {x, y} pro /api/drive.
     */
    public float[] update(long now, boolean poseOk, double e, double n, double hdgDeg, double[] meas) {
        if (!active) return new float[] { 0, 0 };
        if (now - t0 > timeoutMs) { stop("jízda na bod: vypršel čas"); return new float[] { 0, 0 }; }
        double h = Math.toRadians(hdgDeg), s = Math.sin(h), c = Math.cos(h);
        double F, L;
        if (poseOk) {
            if (meas != null) {                                   // sledovac vidi cil: zpresnit svetovou polohu cile (ne skoky)
                double we = e + meas[0] * s - meas[1] * c, wn = n + meas[0] * c + meas[1] * s;
                double dE = we - te, dN = wn - tn, d0 = Math.hypot(te - e, tn - n);
                if (Math.hypot(dE, dN) < Math.max(0.6, 0.35 * d0)) { te += 0.4 * dE; tn += 0.4 * dN; fixes++; }
            }
            double dE = te - e, dN = tn - n;
            F = dE * s + dN * c; L = -(dE * c - dN * s);
            lost = 0;
            if (Math.hypot(e - se, n - sn) > maxDistM) { stop("jízda na bod: ujeto přes " + (int) maxDistM + " m – zastaveno"); return new float[] { 0, 0 }; }
        } else if (meas != null) {                                // jen sledovac
            F = meas[0]; L = meas[1]; lost = 0;
        } else {                                                  // nevim kde jsem ani kde je cil
            if (!Double.isNaN(lastF) && lastF < 0.9 && Math.abs(lastL) < 0.35) {   // cil zmizel pod spodnim okrajem obrazu tesne pred robotem
                reached = true; stop(String.format(java.util.Locale.US, "u cíle (%.1f m, dál ho kamera nevidí)", lastF)); return new float[] { 0, 0 };
            }
            if (++lost > 8) { stop("jízda na bod: ztratil jsem polohu i cíl – zastaveno"); }
            else state = "čekám na polohu / cíl…";
            return new float[] { 0, 0 };
        }
        lastF = F; lastL = L;
        dist = Math.hypot(F, L);
        err = Math.toDegrees(Math.atan2(-L, F));
        if (dist < arriveM) { reached = true; stop(String.format(java.util.Locale.US, "cíl dosažen (%.2f m)", dist)); return new float[] { 0, 0 }; }
        float x, y;
        hdgErr = err;
        if (Math.abs(err) > turnInPlaceDeg) {                     // natocit na miste
            x = (float) (Math.signum(err) * turnPow); y = 0; pow = 0;
            state = String.format(java.util.Locale.US, "natáčím (%+.0f°), cíl %.1f m", err, dist);
        } else {
            double v = minSpeed + (maxSpeed - minSpeed) * Math.min(1, dist / 1.5);
            v *= 1 - Math.abs(err) / (turnInPlaceDeg * 2);
            y = (float) v; pow = v;
            x = (float) clamp(err * steerPerDeg, -0.6, 0.6);
            state = String.format(java.util.Locale.US, "jedu: %.1f m, odchylka %+.0f°%s", dist, err, meas != null ? " · cíl vidím" : "");
        }
        return new float[] { x, y };
    }
}
