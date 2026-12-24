package cz.maros.phonemodule;

/**
 * Záchranná brzda vpředu z ToF (volitelná, hlavně RC auto): hlídá kolizní kurz podle rychlosti.
 * Brzdná vzdálenost = rezerva + rychlost × reakce + rychlost² / (2 × zpomalení). Když je překážka blíž, povel vpřed
 * se stáhne na nulu – u jakékoli jízdy (ruční, trasa, SLAM). Před ní zpomaluje. Couvání a otáčení na místě nechá.
 * Čistá Java (host test TofGuardTest).
 */
public final class TofGuard {
    public boolean enabled = true;
    public double margin = 0.3, react = 0.3, decel = 2.0, minSpeed = 0.3;
    public String state = ""; public double stopM = Double.NaN, distM = Double.NaN, scale = 1;

    /** Brzdná vzdálenost [m] při rychlosti v [m/s]. */
    public double stopDist(double v) { v = Math.max(0, v); return margin + v * react + v * v / (2 * Math.max(0.2, decel)); }

    /**
     * Povolený podíl povelu vpřed. dist = ToF vpředu [m] (NaN = ToF neměří / starý údaj → bez omezení),
     * v = rychlost vpřed [m/s] (NaN = neznámá → bere se vCmd), vCmd = rychlost, kterou povel chce [m/s].
     */
    public double gate(double dist, double v, double vCmd, boolean forward) {
        distM = dist;
        if (!enabled || Double.isNaN(dist) || !forward) { scale = 1; state = enabled ? (Double.isNaN(dist) ? "ToF neměří" : "") : "vypnuto"; stopM = Double.NaN; return 1; }
        double vc = Double.isNaN(vCmd) ? 0 : vCmd;                              // skutečná rychlost + co stihne přidat během reakce
        double vv = Math.max(minSpeed, Double.isNaN(v) ? vc : Math.max(v, Math.min(vc, v + 0.6)));
        double s = stopDist(vv); stopM = s;
        if (dist <= s) { scale = 0; state = String.format(java.util.Locale.US, "ToF STOP: překážka %.2f m (brzdná %.2f m)", dist, s); return 0; }
        double band = 0.4 + 0.5 * vv;
        if (dist < s + band) { scale = Math.max(0.15, (dist - s) / band); state = String.format(java.util.Locale.US, "ToF: zpomaluji, překážka %.1f m", dist); return scale; }
        scale = 1; state = ""; return 1;
    }
}
