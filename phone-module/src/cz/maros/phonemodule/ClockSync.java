package cz.maros.phonemodule;

/**
 * Synchronizace hodin vzdaleneho modulu (podvozek, LiDAR Bridge) s telefonem bez dotazovani: kazda zprava nese cas odesilatele,
 * rozdil (cas prijeti - cas odeslani) = posun hodin + zpozdeni site. Nejmensi rozdil za poslednich 8 s = posun + nejkratsi zpozdeni
 * (par ms) - filtr nejrychlejsi zpravy. Restart modulu (skok > 5 s) okno vynuluje. Casy v ms (uptime telefonu, millis() ESP).
 */
public final class ClockSync {
    private final long[] wT = new long[48], wD = new long[48];
    private int n, i;
    private long off; private boolean have; private long lastAt; private long lastD;
    public long windowMs = 8000;

    public synchronized void sample(long remoteMs, long localMs) {
        long d = localMs - remoteMs;
        if (have && Math.abs(d - off) > 5000) { n = 0; i = 0; have = false; }     // restart modulu / preteceni millis()
        wT[i] = localMs; wD[i] = d; i = (i + 1) % wT.length; if (n < wT.length) n++;
        long best = Long.MAX_VALUE;
        for (int k = 0; k < n; k++) if (localMs - wT[k] <= windowMs && wD[k] < best) best = wD[k];
        off = best; have = true; lastAt = localMs; lastD = d;
    }
    public synchronized boolean valid(long now) { return have && now - lastAt < 3000; }
    /** Cas vzdaleneho modulu -> cas telefonu. */
    public synchronized long toLocal(long remoteMs) { return remoteMs + off; }
    /** Zpozdeni posledni zpravy nad nejrychlejsi [ms] (kvalita spojeni). */
    public synchronized long jitter() { return have ? lastD - off : -1; }
}
