package cz.maros.phonemodule;

import java.util.ArrayList;
import java.util.List;

/**
 * Draha pro interpolator podvozku (chassis_interp.h), jako u CNC: z planu navigace (A*) udela nejkratsi drahu s rezervou od prekazek
 * a zaobli rohy oblouky (co nejvetsi polomer, ktery mista dovoli) -> bloky primka / oblouk / otocka na miste / vydrz.
 *
 *  - zkracovani: z kazdeho bodu primo k nejvzdalenejsimu bodu planu, na ktery je volno s odstupem polomer + rezerva
 *    (kde rezerva nejde - uzky prujezd -, aspon polomer + 1 cm); vysledek = nejkratsi cesta koridorem s odstupem
 *  - roh: oblouk s polomerem do rMax, tecny se vejdou do useku a oblouk ma odstup; ostry roh (> 110 st) nebo maly polomer = otocka na miste
 *  - bod s vyhledem: roh, za kterym je nezname (pruzkum, novy kus mapy): robot zastavi primo v rohu (nejlepsi vyhled do nove chodby),
 *    vydrzi (ostre skeny v klidu - SLAM napoji mapu a opravi polohu) a pak se otoci a pokracuje
 *  - rychlost: naplno (podvozek planuje zrychleni, oblouky a dojezd sam), jen pres nezname pomaleji
 *
 * Proud: navigace posila drahu z aktualni polohy SLAM kazdych ~0,4 s; podvozek plynule navaze (zbytek fronty nahradi).
 * Naraz / zablokovani: couvnout, misto narazu do planu jako prekazka, nova trasa.
 */
public final class NavPath {
    public interface Field { double clearance(double x, double y); boolean unknown(double x, double y); }
    public interface Out { int path(double h0, double[] blocks, int n); void abort(); int back(double mm); }

    public double margin = 0.10;      // rezerva nad polomer robota [m]
    public double rMax = 0.9, rMin = 0.12;
    public double horizon = 3.0;      // delka drahy posilana dopredu [m]
    public double sharpDeg = 110;     // ostrejsi roh = otocka na miste
    public double spinDeg = 35;       // pocatecni odchylka kurzu nad = nejdriv otocit na miste
    public long dwellMs = 700;        // vydrz v bode vyhledu
    public double unknownSlow = 0.5;  // podil rychlosti pres nezname
    public long resendMs = 400;

    // ---- vysledek posledniho vypoctu (zobrazeni, testy)
    public final List<double[]> poly = new ArrayList<double[]>();   // zkraceny lomeny tah
    public double[] blocks = new double[48]; public int nb; final int[] kind = new int[16];   // 0 jizda, 1 otocka, 2 vydrz
    private final int[] sentKind = new int[16]; private int sentN; public double h0; public int viewpoints, arcs, spins;
    public String info = "";

    static double angDiff(double a, double b) { return ((a - b + 540) % 360 + 360) % 360 - 180; }
    static double bearing(double ax, double ay, double bx, double by) { return Math.toDegrees(Math.atan2(bx - ax, by - ay)); }

    private static boolean segOk(Field f, double ax, double ay, double bx, double by, double need) {
        double L = Math.hypot(bx - ax, by - ay); int n = Math.max(1, (int) Math.ceil(L / 0.03));
        for (int k = 0; k <= n; k++) { double x = ax + (bx - ax) * k / n, y = ay + (by - ay) * k / n; if (f.clearance(x, y) < need) return false; }
        return true;
    }

    /**
     * Spocita bloky z polohy robota (px, py, kurz th po smeru hodin) po planu path. vmax [mm/s] (0 = podvozku vlastni).
     * explore = pruzkum (roh do neznama = bod s vyhledem). Vraci pocet bloku (0 = neni kam jet).
     */
    public int build(double px, double py, double th, List<double[]> path, Field f, double radius, double vmax, boolean explore, boolean goalEnd) {
        poly.clear(); nb = 0; viewpoints = arcs = spins = 0; h0 = 0;
        if (path == null || path.size() < 2) return 0;
        // body planu pred robotem: nejblizsi USEK planu (plan je ridky - lomove body; nejblizsi bod muze byt za stenou v jine chodbe)
        int bi = 0; double bd = 1e9;
        for (int i = 0; i + 1 < path.size(); i++) {
            double[] a = path.get(i), b = path.get(i + 1);
            double vx = b[0] - a[0], vy = b[1] - a[1], L2 = vx * vx + vy * vy;
            double u = L2 < 1e-12 ? 0 : Math.max(0, Math.min(1, ((px - a[0]) * vx + (py - a[1]) * vy) / L2));
            double d = Math.hypot(a[0] + vx * u - px, a[1] + vy * u - py);
            if (d < bd - 1e-6) { bd = d; bi = i; }
        }
        List<double[]> pts = new ArrayList<double[]>();
        pts.add(new double[] { px, py });
        double acc = 0, lx = px, ly = py;
        for (int i = bi + 1; i < path.size(); i++) {
            double[] q = path.get(i); acc += Math.hypot(q[0] - lx, q[1] - ly); lx = q[0]; ly = q[1];
            pts.add(q);
            if (acc > horizon + 1.5) { goalEnd = false; break; }
        }
        if (pts.size() < 2) return 0;
        // zkracovani s odstupem (string pulling)
        double need = radius + margin, needMin = radius + 0.01;
        poly.add(pts.get(0));
        int i = 0;
        while (i < pts.size() - 1) {
            int best = i + 1;
            for (int j = pts.size() - 1; j > i + 1; j--) {
                double[] a = pts.get(i), b = pts.get(j);
                if (segOk(f, a[0], a[1], b[0], b[1], Math.min(need, Math.max(needMin, minClear(f, pts, i, j) - 0.005)))) { best = j; break; }
            }
            poly.add(pts.get(best)); i = best;
        }
        // usek kratsi nez 2 cm vynechat
        for (int k = poly.size() - 2; k >= 1; k--) if (Math.hypot(poly.get(k)[0] - poly.get(k - 1)[0], poly.get(k)[1] - poly.get(k - 1)[1]) < 0.02) poly.remove(k);
        if (poly.size() < 2) return 0;
        // bloky
        double hIn = bearing(poly.get(0)[0], poly.get(0)[1], poly.get(1)[0], poly.get(1)[1]);
        double e0 = angDiff(hIn, th);
        double sd = f.clearance(px, py) < radius + 0.15 ? 8 : spinDeg;   // u steny se nejdriv natocit (rozjezd sikmo by ji skrabl)
        if (Math.abs(e0) > sd) { add(0, e0, 0); spins++; h0 = 0; } else h0 = e0;
        double sx = poly.get(0)[0], sy = poly.get(0)[1];        // zacatek zbyvajici casti useku
        double total = 0;
        for (int k = 1; k < poly.size(); k++) {
            double[] a = poly.get(k - 1), b = poly.get(k);
            double hSeg = bearing(a[0], a[1], b[0], b[1]);
            boolean last = k == poly.size() - 1;
            double t = 0, r = 0, phi = 0; boolean sharp = false, view = false;
            if (!last) {
                double[] c = poly.get(k + 1);
                double hNext = bearing(b[0], b[1], c[0], c[1]);
                phi = angDiff(hNext, hSeg);
                if (Math.abs(phi) > 3) {
                    double lin = Math.hypot(b[0] - sx, b[1] - sy), lout = Math.hypot(c[0] - b[0], c[1] - b[1]) * (k + 1 == poly.size() - 1 ? 1.0 : 0.5);
                    double tanH = Math.tan(Math.toRadians(Math.abs(phi)) / 2);
                    r = Math.min(rMax, Math.min(lin, lout) / tanH);
                    while (r >= rMin && !arcOk(f, b, hSeg, phi, r, radius + margin * 0.8)) r *= 0.7;   // oblouk: rezerva i na odchylku sledovani (rychly oblouk vnitrek zkrati)
                    t = r * tanH;
                    sharp = Math.abs(phi) > sharpDeg || r < rMin;
                    // bod s vyhledem: za rohem je nezname (pruzkum / nova cast mapy)
                    view = Math.abs(phi) > 45 && (explore || unknownAhead(f, b, hNext, 1.5));
                    if (view) sharp = true;
                }
            }
            double lineEnd = sharp || last || Math.abs(phi) <= 3 ? 0 : t;
            double L = Math.hypot(b[0] - sx, b[1] - sy) - lineEnd;
            double v = vmax;
            if (f.unknown((sx + b[0]) / 2, (sy + b[1]) / 2)) v = vmax > 0 ? vmax * unknownSlow : -unknownSlow;  // zaporne = podil vlastni rychlosti podvozku
            if (L > 0.005) { add(L * 1000, 0, v); total += L; }
            if (last) break;
            if (Math.abs(phi) <= 3) { sx = sx + (b[0] - sx); sy = b[1]; continue; }
            if (sharp) {
                if (view) { add(0, 0, dwellMs); viewpoints++; }
                add(0, phi, 0); spins++;
                sx = b[0]; sy = b[1];
                if (view) break;                                    // za bodem vyhledu az po novem planu (mapa za rohem)
            } else {
                double len = r * Math.toRadians(Math.abs(phi));
                add(len * 1000, phi, v); arcs++; total += len;
                double hNext = hSeg + phi, tr = Math.toRadians(hNext);
                sx = b[0] + t * Math.sin(tr); sy = b[1] + t * Math.cos(tr);
            }
            if (total > horizon || nb >= 15) break;
        }
        info = String.format(java.util.Locale.US, "%d bloků, %.1f m, oblouky %d, otočky %d%s", nb, total, arcs, spins, viewpoints > 0 ? ", bod výhledu" : "");
        return nb;
    }

    private void add(double len, double turn, double v) {
        if (nb >= 16) return;
        kind[nb] = len == 0 ? (turn == 0 ? 2 : 1) : 0;
        blocks[nb * 3] = len; blocks[nb * 3 + 1] = turn; blocks[nb * 3 + 2] = v; nb++;   // v < 0: podil nejvyssi rychlosti podvozku
    }

    private static double minClear(Field f, List<double[]> pts, int i, int j) {
        double m = 9;
        for (int k = i; k <= j; k++) m = Math.min(m, f.clearance(pts.get(k)[0], pts.get(k)[1]));
        return m;
    }

    /** Oblouk polomeru r v rohu b (prichozi smer hIn, zmena phi) ma odstup aspon need? */
    private static boolean arcOk(Field f, double[] b, double hIn, double phi, double r, double need) {
        double t = r * Math.tan(Math.toRadians(Math.abs(phi)) / 2), hi = Math.toRadians(hIn);
        double tx = b[0] - t * Math.sin(hi), ty = b[1] - t * Math.cos(hi);          // tecny bod na prichozim useku
        double side = phi > 0 ? 1 : -1;                                               // + po smeru hodin = stred vpravo
        double cx = tx + side * r * Math.cos(hi), cy = ty - side * r * Math.sin(hi);
        int n = Math.max(3, (int) Math.ceil(r * Math.toRadians(Math.abs(phi)) / 0.04));
        for (int k = 0; k <= n; k++) {
            double a = hi + Math.toRadians(phi) * k / n;
            double x = cx - side * r * Math.cos(a), y = cy + side * r * Math.sin(a);
            if (f.clearance(x, y) < need) return false;
        }
        return true;
    }

    private static boolean unknownAhead(Field f, double[] b, double h, double dist) {
        double hr = Math.toRadians(h); int unk = 0, n = 0;
        for (double d = 0.3; d <= dist; d += 0.15) { n++; if (f.unknown(b[0] + d * Math.sin(hr), b[1] + d * Math.cos(hr))) unk++; }
        return n > 0 && unk * 3 >= n;
    }

    // ------------------------------------------------------------ proud do podvozku

    public static final int IDLE = 0, STREAM = 1, HOLD = 2, BACKOFF = 3, RELOC = 4;
    public static final String[] NAMES = { "stojí", "jede po dráze", "čeká", "couvá po nárazu", "relokalizace" };
    public int state = IDLE, lastId = -1, bumps, sends;
    private long lastSent, backoffUntil, relocSince; private double pathHash;

    public void reset() { state = IDLE; lastId = -1; }

    /**
     * Krok rizeni. ip = stav interpolatoru z podvozku {bezi, vysledek, id, ...} nebo null. onBump(x, y) = zapsat prekazku.
     * Vraci true = rizeni prevzato.
     */
    public boolean tick(long now, double px, double py, double th, double dTh, List<double[]> path, Field f, double radius, double vmax,
                        boolean explore, boolean goalEnd, boolean poseOk, boolean wantStop, double[] ip, Out out, Runnable onBump) {
        int res = ip == null ? 0 : (int) ip[1];
        boolean mine = ip != null && (int) ip[2] == lastId;
        if (state == STREAM && mine && ip[0] == 0 && (res == 6 || res == 3 || res == 4)) {        // naraz / zablokovano / odchylka
            bumps++;
            if (res != 4 && onBump != null) onBump.run();
            out.back(-200);                                       // couvnout 20 cm
            state = BACKOFF; backoffUntil = now + 1600;
            info = res == 6 ? "náraz – couvám a hledám jinou cestu" : res == 3 ? "kolo zablokované – couvám" : "velká odchylka od dráhy – plánuji znovu";
            return true;
        }
        if (state == BACKOFF) { if (now < backoffUntil) return true; state = IDLE; }
        if (!poseOk) {
            if (state != RELOC) { out.abort(); state = RELOC; relocSince = now; }
            info = "nejistá poloha – stojím, SLAM se zorientuje z ostrých skenů (" + (now - relocSince) / 1000 + " s)";
            return true;
        }
        if (wantStop) {                                           // navigace chce stat (prekazka tesne pred robotem, cekani)
            if (state == STREAM) out.abort();
            state = HOLD; info = "čekám (překážka / plán)"; return true;
        }
        if (state == RELOC || state == HOLD) state = IDLE;
        boolean due = state != STREAM || now - lastSent >= resendMs || (ip != null && mine && ip[0] == 0 && now - lastSent > 200);
        // otocku na miste a vydrz v bode vyhledu nechat dobehnout (nova draha by je prerusila)
        if (due && state == STREAM && mine && ip[0] != 0) { int cb = (int) ip[3]; if (cb >= 0 && cb < sentN && sentKind[cb] != 0) due = false; }
        if (!due) return true;
        int n = build(px, py, th + dTh, path, f, radius, vmax, explore, goalEnd);
        if (n == 0) { if (state == STREAM) out.abort(); state = IDLE; info = "není kam jet"; return false; }
        lastId = out.path(h0, blocks, nb); lastSent = now; sends++; state = STREAM;
        System.arraycopy(kind, 0, sentKind, 0, nb); sentN = nb;
        return true;
    }
}
