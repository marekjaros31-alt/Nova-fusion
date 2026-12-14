package cz.maros.phonemodule;

/**
 * Sledovani trasy: kde na trase jsem, kolik zbyva, dalsi pokyn, odchylka od trasy a cilovy bod pred sebou
 * (pure pursuit). Pouziva navigace na mape, autopilot simulace a do budoucna podvozek / letovy kontroler.
 * Ciste Java, bez Androidu.
 */
public class RouteFollower {

    public static final class State {
        /** Ujeto po trase od startu [m], zbyva do cile [m]. */
        public double along, remain;
        /** Kolmá odchylka od trasy [m] (kladne vpravo od smeru trasy). */
        public double xtrack;
        /** Index dalsiho pokynu v plan.steps (nebo -1) a vzdalenost k nemu [m]. */
        public int step = -1;
        public double toStep;
        /** Smer trasy v miste [st] a smer k cilovemu bodu pred sebou [st]. */
        public double routeBrg, aimBrg;
        /** Cilovy bod pred sebou: lat, lon, vyska nad terenem (NaN = po zemi). */
        public double aimLat, aimLon, aimAlt;
        /** Ocekavany cas do cile [s]. */
        public double eta;
        /** Mimo trasu (uz nekolik sekund daleko), v cili. */
        public boolean off, done;
    }

    public final RoutePlan plan;
    private double along = -1;
    private long farSince;
    private final State st = new State();

    public RouteFollower(RoutePlan p) { plan = p; }

    /** Tolerance odchylky, nad kterou je "mimo trasu" [m]. */
    public double offTol() { return plan.mode == RoutePlan.AIR ? 60 : "foot".equals(plan.profile) ? 25 : 40; }

    /**
     * Aktualizace z polohy. speed [m/s] (pro ETA), lookahead [m] = jak daleko pred sebou je cilovy bod.
     * now [ms] (pro "mimo trasu" s prodlevou).
     */
    public State update(double lat, double lon, double speed, double lookahead, long now) {
        State s = st;
        RoutePlan p = plan;
        int n = p.gLat.length;
        if (n < 2) { s.done = true; return s; }
        double ml = 111320 * Math.cos(Math.toRadians(lat));
        // hledat pobliz minule polohy (trasa se muze krizit); kdyz nic blizko, cela trasa
        double best = Double.MAX_VALUE, bAt = 0, bX = 0;
        int bSeg = 0;
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i + 1 < n; i++) {
                if (pass == 0 && along >= 0 && (p.gCum[i + 1] < along - 60 || p.gCum[i] > along + Math.max(300, speed * 20))) continue;
                double ax = (p.gLon[i] - lon) * ml, ay = (p.gLat[i] - lat) * 111320, bx = (p.gLon[i + 1] - lon) * ml, by = (p.gLat[i + 1] - lat) * 111320;
                double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
                double t = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, -(ax * dx + ay * dy) / l2));
                double px = ax + t * dx, py = ay + t * dy, d2 = px * px + py * py;
                if (d2 < best) {
                    best = d2; bSeg = i; bAt = p.gCum[i] + t * (p.gCum[i + 1] - p.gCum[i]);
                    double l = Math.sqrt(l2);
                    bX = l < 1e-6 ? 0 : (dx * (-ay - t * dy) - dy * (-ax - t * dx)) / l;   // znamenko: vpravo kladne
                    bX = -bX;
                }
            }
            if (pass == 0 && along >= 0 && Math.sqrt(best) < offTol() * 1.5) break;
            if (pass == 0 && along < 0) break;
            if (pass == 0) best = Double.MAX_VALUE;
        }
        double dOff = Math.sqrt(best);
        // nejit dozadu o vic nez sum (trasa tam a zpet)
        if (along >= 0 && bAt < along - 30 && dOff < offTol()) bAt = Math.max(bAt, along - 30);
        along = bAt;
        s.along = bAt;
        s.remain = Math.max(0, p.dist - bAt);
        s.xtrack = dOff * Math.signum(bX == 0 ? 1 : bX);
        s.routeBrg = RoutePlan.bearing(p.gLat[bSeg], p.gLon[bSeg], p.gLat[bSeg + 1], p.gLon[bSeg + 1]);
        // cilovy bod pred sebou (pure pursuit): kdyz jsem daleko od trasy, nejdriv na ni
        double la = Math.max(lookahead, 1);
        double[] a = p.at(Math.min(p.dist, bAt + Math.max(0, la - Math.min(dOff, la) * 0.7)));
        s.aimLat = a[0]; s.aimLon = a[1]; s.aimAlt = a[2];
        s.aimBrg = RoutePlan.bearing(lat, lon, a[0], a[1]);
        // dalsi pokyn
        s.step = -1; s.toStep = 0;
        for (int i = 0; i < p.steps.size(); i++) {
            RoutePlan.Step q = p.steps.get(i);
            if (q.at > bAt + 3 || (i == p.steps.size() - 1 && q.at >= bAt - 3)) { s.step = i; s.toStep = Math.max(0, q.at - bAt); break; }
        }
        // ETA: aktualni rychlost, jinak planovana
        double planV = p.dur > 1 ? p.dist / p.dur : p.cruise;
        double v = speed > 0.5 ? 0.5 * speed + 0.5 * planV : planV;
        s.eta = s.remain / Math.max(0.3, v);
        // mimo trasu az po 4 s (sum GPS), v cili
        if (dOff > offTol()) { if (farSince == 0) farSince = now; } else farSince = 0;
        s.off = farSince != 0 && now - farSince > 4000;
        s.done = s.remain < (p.mode == RoutePlan.AIR ? 8 : 15) && dOff < offTol();
        return s;
    }

    /** Novy start (napr. po prepoctu trasy). */
    public void reset() { along = -1; farSince = 0; }

    /** Text vzdalenosti pro pokyn ("za 200 m"). */
    public static String distText(double m) {
        if (m >= 1000) return String.format(java.util.Locale.US, "%.1f km", m / 1000).replace('.', ',');
        if (m >= 100) return Math.round(m / 50) * 50 + " m";
        return Math.max(5, Math.round(m / 5) * 5) + " m";
    }
}
