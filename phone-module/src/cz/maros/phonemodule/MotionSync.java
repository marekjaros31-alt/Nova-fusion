package cz.maros.phonemodule;

/**
 * Tri polohy robota v jednom case (synchronizovane hodiny):
 *  - skutecna: SLAM (sken porovnany s mapou) - presna, ale stara o zpozdeni skenu a vypoctu,
 *  - aktualni: odometrie podvozku (enkodery + IMU) ted - bez zpozdeni, ale pomalu ujizdi,
 *  - pozadovana: idealni poloha interpolatoru podvozku na draze.
 * Vazba mapa <- odometrie (otoceni + posun) se uci z kazdeho prijateho skenu: odometrie V CASE SKENU vs. SLAM. Poloha "ted" =
 * vazba(odometrie ted, dopoctena o rychlost do okamziku dotazu) -> navigace i rizeni pracuji bez zpozdeni; pri vypadku spojeni
 * odometrie dal dopocitava. Oprava ze SLAM se rozklada plynule (zadny skok drahy), velky rozdil 2x po sobe = relokalizace (skok).
 *
 * Souradnice: mapa/SLAM - x, y [m], kurz po smeru hodin od osy y. Odometrie podvozku (chassis_drive.h Odom): x dopredu pri vynulovani,
 * y doleva, kurz proti smeru hodin [deg] -> prevadi se na X = -y, Y = x, kurz = -th.
 */
public final class MotionSync {
    public interface Odo { double[] at(long t); double[] latest(); }

    private double a = 0, tx = 0, ty = 0; private boolean have; private int jumpN; private long lastFix;
    public double innov, innovTh;          // posledni rozdil SLAM vs. odometrie (pred opravou) [m, deg]
    public double innovAvg;                // klouzavy prumer [m]
    public int fixes, jumps;
    public double gain = 0.6;              // podil opravy na jeden sken (plynule rozlozeni, odometrie ujizdi do dalsiho skenu)

    static double angDiff(double x, double y) { return ((x - y + 540) % 360 + 360) % 360 - 180; }

    /** Odometrie {x m, y m, th deg CCW} -> {X, Y, kurz CW}. */
    static double[] conv(double[] o) { return new double[] { -o[1], o[0], -o[2] }; }

    /** Vazba mapa <- odometrie na bod. */
    public double[] toMap(double[] oc) {
        double r = Math.toRadians(a), c = Math.cos(r), s = Math.sin(r);
        return new double[] { tx + oc[0] * c + oc[1] * s, ty - oc[0] * s + oc[1] * c, ((oc[2] + a) % 360 + 360) % 360 };
    }

    /** Prijaty sken SLAM v case tScan (cas telefonu, synchronizovany): slam = {x, y, kurz}; odo = odometrie v case skenu (surova). */
    public synchronized void fix(long tScan, double[] slam, double[] odo) {
        if (odo == null) return;
        double[] oc = conv(odo);
        double an = angDiff(slam[2], oc[2]);
        if (!have) { a = an; setT(slam, oc); have = true; lastFix = tScan; fixes++; return; }
        double[] pm = toMap(oc);
        innov = Math.hypot(slam[0] - pm[0], slam[1] - pm[1]); innovTh = angDiff(slam[2], pm[2]);
        innovAvg = innovAvg * 0.9 + innov * 0.1;
        if (innov > 0.5 || Math.abs(innovTh) > 20) {                    // velky rozdil: az kdyz se 2x potvrdi (relokalizace SLAM / skok odometrie)
            if (++jumpN >= 2) { a = an; setT(slam, oc); jumpN = 0; jumps++; }
            lastFix = tScan; return;
        }
        jumpN = 0;
        a = ((a + gain * angDiff(an, a)) % 360 + 360) % 360;
        double r = Math.toRadians(a), c = Math.cos(r), s = Math.sin(r);
        double ntx = slam[0] - (oc[0] * c + oc[1] * s), nty = slam[1] - (-oc[0] * s + oc[1] * c);
        tx += gain * (ntx - tx); ty += gain * (nty - ty);
        lastFix = tScan; fixes++;
    }
    private void setT(double[] slam, double[] oc) {
        double r = Math.toRadians(a), c = Math.cos(r), s = Math.sin(r);
        tx = slam[0] - (oc[0] * c + oc[1] * s); ty = slam[1] - (-oc[0] * s + oc[1] * c);
    }

    /** Je vazba pouzitelna (SLAM ji opravil v poslednich 3 s)? */
    public synchronized boolean valid(long now) { return have && now - lastFix < 3000; }

    /**
     * Poloha v mape v case t (typicky ted): odometrie v t (historie; novejsi nez posledni zprava = dopocet rychlosti, nejvys 0,5 s).
     * {x, y, kurz} nebo null.
     */
    public synchronized double[] poseAt(long t, Odo o) {
        if (!have) return null;
        double[] p = o.at(t);
        if (p == null) {
            double[] l = o.latest();                                     // {t, x, y, th, vx, vy, w}
            if (l == null) return null;
            double dt = Math.max(0, Math.min(0.5, (t - (long) l[0]) / 1000.0));
            p = new double[] { l[1] + l[4] * dt, l[2] + l[5] * dt, l[3] + l[6] * dt };
        }
        return toMap(conv(p));
    }
    public synchronized void reset() { have = false; jumpN = 0; }
}
