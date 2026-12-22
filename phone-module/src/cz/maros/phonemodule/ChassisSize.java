package cz.maros.phonemodule;

/**
 * Rozměr podvozku -> poloměr pro navigaci (NavCore počítá s kruhem). Diferenciální robot se otáčí na místě, takže kruh musí pokrýt
 * celý obrys (polovina úhlopříčky). RC auto se na místě neotáčí: stačí pás šířky auta a část délky (přední a zadní převis v oblouku),
 * 0,5 · √((0,75·L)² + W²). Bez Androidu (host test ChassisSizeTest).
 */
public final class ChassisSize {
    private ChassisSize() {}
    public static double radius(double len, double wid, boolean car) {
        if (!(len > 0.05) || !(wid > 0.05)) return Double.NaN;
        double r = car ? 0.5 * Math.hypot(0.75 * len, wid) : 0.5 * Math.hypot(len, wid);
        return Math.max(0.1, Math.min(1.0, r));
    }
    /** Nejužší průjezd, kterým navigace pojede (poloměr + rezerva na obě strany) [m]. */
    public static double gap(double radius, double margin) { return 2 * (radius + margin * 0.5); }
}
