package cz.maros.phonemodule;

/**
 * Jizda po usecich pres "pohyb na pozici" podvozku (chassis_motion.h): navigace (NavCore) planuje, objizdi a hlida prekazky,
 * NavSeg z jejiho chteneho kurzu, rychlosti a drahy do nejblizsiho rohu / cile dela povely "otoc o uhel / ujed vzdalenost".
 * Podvozek je dojede sam (profil rozjezdu a dojezdu, rychlostni regulace kol, vypnuti v toleranci, hlidani zablokovani).
 *
 * Faze: NATOCENI (velka odchylka kurzu: otoceni na miste, pomalu kvuli LiDAR SLAM) -> JIZDA (povel se kazdych ~0,35 s obnovi z polohy
 * SLAM: zbyvajici draha a mala oprava smeru, podvozek plynule navaze) -> DOJEZD (draha do rohu / cile se zkracuje, podvozek zpomali
 * a zastavi presne) -> RELOKALIZACE (SLAM nema jistou polohu: stat, ostre skeny v klidu, pak pokracovat). ZABLOKOVANO: motory odpocivaji.
 */
public final class NavSeg {
    public static final int IDLE = 0, ALIGN = 1, DRIVE = 2, RELOC = 3, BLOCKED = 4;
    public static final String[] NAMES = { "stojí", "natáčí se", "jede", "relokalizace", "zablokováno" };

    /** Vystup do podvozku. move vraci id povelu. */
    public interface Out { int move(double aDeg, double dMm, double vMms); void abort(); }

    public double alignDeg = 25;       // nad: nejdriv otocit na miste
    public double tolDeg = 4;          // natoceni hotovo
    public long resendMs = 350;        // obnoveni useku za jizdy
    public double capM = 2.0;          // nejdelsi usek (pak se obnovi z polohy SLAM)
    public double relocMaxS = 12;      // tak dlouho cekat na polohu, pak hlasit

    public int state = IDLE;
    public String info = "";
    public int lastId = -1, blocks, moves;
    /** Zablokovani (naraz): zapsat prekazku pred robotem do planu (volitelne). */
    public Runnable onBlock;
    public double lastA, lastD, lastV, alignTarget = Double.NaN;
    private long lastSent, blockedUntil, relocSince;

    public void reset() { state = IDLE; lastId = -1; info = ""; alignTarget = Double.NaN; }

    static double angDiff(double a, double b) { return ((a - b + 540) % 360 + 360) % 360 - 180; }

    /**
     * Jeden krok rizeni.
     * @param h aktualni kurz podvozku [deg] (pro hlidani zmeny chteneho smeru behem natoceni)
     * @param e chtena zmena kurzu [deg, + po smeru hodin] = chteny kurz - aktualni kurz podvozku (zpozdeni SLAM uz odecteno)
     * @param spd chtena rychlost [m/s] (0 = stat / jen natocit)
     * @param dStop draha k mistu zastaveni [m] (roh, cil); NaN = neznama (pouzije se capM)
     * @param mv stav pohybu z podvozku {stav, vysledek, id, ...} nebo null
     * @return true = rizeni prevzato (neposilat jiny povel)
     */
    public boolean tick(long now, double h, double e, double spd, double dStop, boolean poseOk, double[] mv, Out out) {
        boolean busy = mv != null && (int) mv[2] == lastId && mv[0] != 0;
        if (mv != null && (int) mv[2] == lastId && mv[0] == 0 && (int) mv[1] == 3 && state != BLOCKED && state != IDLE) {
            state = BLOCKED; blockedUntil = now + 1800; blocks++;
            if (onBlock != null) onBlock.run();
            lastId = out.move(0, -200, 150);                                   // couvnout 20 cm, pak nova trasa
        }
        if (state == BLOCKED) {
            if (now < blockedUntil) { info = "kolo zablokované – motory odpočívají, pak zkusím znovu"; return true; }
            state = IDLE;
        }
        if (!poseOk) {
            if (state != RELOC) { if (busy || state == DRIVE || state == ALIGN) out.abort(); state = RELOC; relocSince = now; }
            long s = (now - relocSince) / 1000;
            info = s < relocMaxS ? "nejistá poloha – stojím, SLAM se zorientuje z ostrých skenů (" + s + " s)" : "poloha se nenašla – popojeď ručně nebo zkontroluj LiDAR";
            return true;
        }
        if (state == RELOC) state = IDLE;
        if (Double.isNaN(e)) { if (state == DRIVE || state == ALIGN) out.abort(); state = IDLE; info = ""; return false; }
        double ae = Math.abs(e);
        if (ae > alignDeg || (spd <= 0.005 && ae > tolDeg)) {               // NATOCENI na miste
            boolean redo = state != ALIGN || Double.isNaN(alignTarget);
            if (state == ALIGN && !busy && now - lastSent > 700) redo = true;                         // dotoceno, ale odchylka trva (nebo povel ztracen)
            if (state == ALIGN && Math.abs(angDiff(h + e, alignTarget)) > 10) redo = true;         // navigace chce jiny smer
            if (redo) { send(out, now, e, 0, 0); state = ALIGN; alignTarget = h + e; }
            info = String.format(java.util.Locale.US, "natáčím se o %.0f°", e);
            return true;
        }
        if (spd < -0.005) {                                                 // couvani (zotaveni navigace)
            if (state != DRIVE || now - lastSent >= resendMs) { send(out, now, 0, -150, -spd * 1000); state = DRIVE; }
            info = "couvám"; return true;
        }
        if (spd <= 0.005) { if (state == DRIVE && busy) out.abort(); state = IDLE; info = "stojím"; return true; }
        double d = Double.isNaN(dStop) ? capM : Math.max(0.0, Math.min(capM, dStop));
        if (d < 0.015) {                                                    // v rohu / cili: nic neposilat, podvozek uz stoji
            info = "u bodu zastavení";
            return true;
        }
        if (state != DRIVE || now - lastSent >= resendMs || (!busy && now - lastSent > 250)) {
            send(out, now, e, d * 1000, spd * 1000);
            state = DRIVE;
        }
        info = String.format(java.util.Locale.US, "jedu úsek %.2f m, %.2f m/s", d, spd);
        return true;
    }

    private void send(Out out, long now, double a, double dMm, double v) {
        lastId = out.move(a, dMm, v); lastA = a; lastD = dMm; lastV = v; lastSent = now; moves++;
    }
}
