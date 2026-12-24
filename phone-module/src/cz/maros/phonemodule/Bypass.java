package cz.maros.phonemodule;

/**
 * Objíždění překážky při jízdě po trase bez SLAM (posun cíle bokem od trasy: GpsRoute.shift, + vpravo).
 *
 * Postup: překážka vpředu → počkat (může jít o člověka) → couvnout pro místo → natočit se do strany, dokud není volno
 * (strana s volnem podle lidaru, jinak výchozí; ne za hranici oblasti) → ujet kus rovně stranou → jet souběžně s trasou
 * v dosaženém odsazení → po minutí překážky (passM bez překážky) se plynule vracet na trasu. Když se na první straně
 * nedostane dál (do maxDev), zkusí druhou; jinak zastaví. Čistá Java (host test BypassTest).
 */
public final class Bypass {
    public static final int IDLE = 0, WAIT = 1, OUT = 2, HOLD = 3, BACK = 4, FAIL = 5, BACKOFF = 6, SIDE = 7;
    public interface Probe {
        /** Je volno směrem k cíli s bočním posunem sh? null = neví (jen ToF / neznámý kurz). */
        Boolean free(double sh);
        /** Je místo s posunem sh uvnitř hranice oblasti? */
        boolean fenceOk(double sh);
    }
    public boolean enabled = true;
    public double maxDev = 3, step = 0.5, passM = 2.0, backRate = 0.35, backoffM = 0.5, sideM = 0.7;
    public long waitMs = 2000, backoffMs = 2500, turnMs = 6000, extraTurnMs = 1500, stallMs = 1500;
    /** Výstup: shift = posun cíle; reverse = couvat; turn = natáčet se na místě do strany (side); straight = jet rovně v aktuálním kurzu. */
    public double shift; public boolean reverse, turn, straight; public int state = IDLE, side; public String msg = "";
    private long since, clearSince, stallT; private double holdAlong, backAlong, sideT0, stallTravel; private int tried;

    public void reset() { shift = 0; state = IDLE; side = 0; tried = 0; msg = ""; reverse = turn = straight = false; }

    public double step(boolean blocked, double along, long now, Probe p, int prefSide) { return step(blocked ? 0 : 99, 1, along, 0, 0, now, p, prefSide); }

    /**
     * front = volno vpředu [m], stopAt = mez blokování [m], along = ujetá délka trasy, xtrack = odsazení od trasy [m, + vpravo],
     * travel = ujetá dráha po zemi [m] (kumulativně), now [ms].
     */
    public double step(double front, double stopAt, double along, double xtrack, double travel, long now, Probe p, int prefSide) {
        boolean blocked = front < stopAt; reverse = turn = straight = false;
        // zaseknutí: má jet (objíždí stranou / drží odsazení), ale neujel ani 5 cm za stallMs → bere se jako překážka (úzký ToF nevidí roh)
        if (state == SIDE || state == HOLD || state == BACK) {
            if (travel - stallTravel > 0.05) { stallTravel = travel; stallT = now; }
            else if (now - stallT > stallMs) { blocked = true; stallT = now; stallTravel = travel; }
        } else { stallTravel = travel; stallT = now; }
        if (!enabled) { shift = 0; state = blocked ? WAIT : IDLE; msg = blocked ? "překážka – čekám (objíždění vypnuto)" : ""; return 0; }
        switch (state) {
            case IDLE:
                if (blocked) { state = WAIT; since = now; msg = "překážka – čekám"; }
                break;
            case WAIT:
                if (!blocked) { state = shift == 0 ? IDLE : BACK; backAlong = along; msg = ""; break; }
                if (now - since < waitMs) { msg = String.format(java.util.Locale.US, "překážka – čekám %.0f s", (waitMs - (now - since)) / 1000.0); break; }
                side = choose(p, prefSide); tried = 1; state = BACKOFF; since = now;
                // fall through
            case BACKOFF:
                if (state == BACKOFF) {
                    if (front < stopAt + backoffM && now - since < backoffMs) { reverse = true; msg = "couvám – dělám si místo"; break; }
                    state = OUT; since = now; clearSince = 0;
                }
                // fall through
            case OUT: {                                                                // natáčení do strany, dokud není volno
                if (!p.fenceOk(side * Math.max(step, Math.abs(xtrack) + step))) { if (!other(p, now)) break; }
                if (blocked) clearSince = 0; else if (clearSince == 0) clearSince = now;
                long need = p.free(shift) == null ? 250 + extraTurnMs : 250;           // bez lidaru natočit o kus víc (šířka podvozku)
                if (!blocked && now - clearSince >= need) { state = SIDE; sideT0 = travel; msg = side > 0 ? "objíždím vpravo" : "objíždím vlevo"; straight = true; break; }
                if (now - since > turnMs) { if (!other(p, now)) break; }
                turn = true; msg = side > 0 ? "objíždím vpravo – natáčím se" : "objíždím vlevo – natáčím se";
                break;
            }
            case SIDE:                                                                 // kus rovně stranou
                if (blocked) { state = OUT; since = now; clearSince = 0; break; }
                if (travel - sideT0 < sideM) { straight = true; break; }
                {
                    double dev = side * xtrack;                                       // jak daleko jsem na zvolené straně
                    if (dev > maxDev + 0.3) { if (!other(p, now)) break; }
                    shift = side * Math.max(step, Math.min(maxDev, dev + 0.2));
                    state = HOLD; holdAlong = along;
                    msg = String.format(java.util.Locale.US, "objíždím %s (%.1f m od trasy)", side > 0 ? "vpravo" : "vlevo", Math.abs(shift));
                }
                break;
            case HOLD:
                if (blocked) {                                                         // další kus překážky: zase natočit a stranou
                    if (side * xtrack > maxDev) { if (!other(p, now)) break; }
                    state = OUT; since = now; clearSince = 0; break;
                }
                if (along - holdAlong >= passM) {
                    Boolean f = p.free(shift - side * step);
                    if (f == null || f) { state = BACK; backAlong = along; msg = "vracím se na trasu"; }
                }
                break;
            case BACK: {
                if (blocked) { side = shift > 0 ? 1 : shift < 0 ? -1 : (side == 0 ? 1 : side); state = OUT; since = now; clearSince = 0; holdAlong = along; break; }
                double d = Math.max(0, along - backAlong); backAlong = along;
                double ns = Math.abs(shift) <= backRate * d ? 0 : shift - Math.signum(shift) * backRate * d;
                Boolean f = p.free(ns);
                if (f != null && !f) { holdAlong = along; state = HOLD; break; }           // bokem ještě překážka – držet odsazení
                shift = ns;
                if (shift == 0) { state = IDLE; tried = 0; msg = ""; } else msg = String.format(java.util.Locale.US, "vracím se na trasu (%.1f m)", Math.abs(shift));
                break;
            }
            case FAIL:
                if (!blocked) { Boolean f = p.free(shift); if (f == null || f) { state = shift == 0 ? IDLE : HOLD; holdAlong = along; msg = "překážka zmizela – pokračuji"; } }
                break;
        }
        return shift;
    }
    /** Zkusit druhou stranu (jen jednou); vrací false a přejde do FAIL, když už to nejde. */
    private boolean other(Probe p, long now) {
        if (tried < 2) { tried = 2; side = -side; state = OUT; since = now; clearSince = 0; shift = 0; msg = "tudy to nejde – zkouším druhou stranu"; return true; }
        state = FAIL; msg = "překážku nejde objet (do " + String.format(java.util.Locale.US, "%.1f", maxDev) + " m od trasy) – stojím"; return false;
    }
    int choose(Probe p, int pref) {
        int s0 = pref == 0 ? 1 : pref;
        if (!p.fenceOk(s0 * step)) s0 = -s0;
        for (double k = step; k <= maxDev + 1e-9; k += step) {                         // strana s menším potřebným posunem (lidar)
            Boolean a = p.free(s0 * k), b = p.free(-s0 * k);
            if (a == null || b == null) return s0;
            if (a && p.fenceOk(s0 * k)) return s0;
            if (b && p.fenceOk(-s0 * k)) return -s0;
        }
        return s0;
    }
}
