package cz.maros.phonemodule.vision;

/**
 * Vyhybani prekazkam podle lidaru (VFH-lite): z chteneho smeru vybere nejblizsi volny smer, kde podvozek (polomer + rezerva)
 * projede pas do vzdalenosti look. Body lidaru v souradnicich robota {vpred, vpravo} [m].
 */
public final class Avoid {
    public double radius = 0.18, margin = 0.06, look = 1.2, maxDev = 100, step = 5;
    public double chosen, free, front;            // zvoleny smer [st, + vpravo], volna delka ve smeru, nejblizsi prekazka vpredu [m]
    public boolean blocked;

    /** Volna delka pasu sirky 2*(radius+margin) ve smeru a [st] (do look). */
    public double freeAlong(double a, float[] f, float[] r, int n, double lk) {
        double c = Math.cos(Math.toRadians(a)), s = Math.sin(Math.toRadians(a)), w = radius + margin, best = lk;
        for (int i = 0; i < n; i++) {
            double al = f[i] * c + r[i] * s, lt = -f[i] * s + r[i] * c;
            if (al <= 0 || Math.abs(lt) > w) continue;
            double d = al - Math.sqrt(Math.max(0, w * w - lt * lt));            // kdy se kruh robota dotkne bodu
            if (d < best) best = Math.max(0, d);
        }
        return best;
    }

    /** want = chteny smer [st, + vpravo], dist = vzdalenost k cili [m]. Vraci zvoleny smer; blocked = nikam (stat / otocit). */
    public double choose(double want, double dist, float[] f, float[] r, int n) {
        double lk = Math.max(0.35, Math.min(look, dist));
        front = freeAlong(0, f, r, n, 3);
        blocked = false;
        double fw = freeAlong(want, f, r, n, lk);
        if (fw >= lk - 1e-6) { chosen = want; free = fw; return want; }
        double bestA = want, bestScore = -1e9, bestFree = fw;
        for (double d = step; d <= maxDev; d += step) {
            for (int sg = -1; sg <= 1; sg += 2) {
                double a = want + sg * d;
                double fr = freeAlong(a, f, r, n, lk);
                double sc = fr / lk * 2 - d / 90.0;                               // dlouhe volno, co nejmene od cile
                if (fr >= Math.min(lk, 0.45) && sc > bestScore) { bestScore = sc; bestA = a; bestFree = fr; }
            }
            if (bestScore > 1.5) break;                                            // nejblizsi plne volny smer
        }
        if (bestScore < -1e8) { blocked = true; chosen = want; free = fw; return want; }
        chosen = bestA; free = bestFree;
        return bestA;
    }
}
