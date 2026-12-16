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
    public double startArcMax = 100;  // pocatecni odchylka do teto meze = rozjezd obloukem ze smeru robota (misto otocky na miste), je-li volno
    public double startRMax = 0.6;    // nejvetsi polomer rozjezdoveho oblouku [m]
    public double startSlow = 0.6;    // podil rychlosti na rozjezdovem oblouku
    public double liveRange = 2.5;    // zive body LiDARu do teto vzdalenosti vstupuji do planovani pasu [m]
    public double liveMarginFrac = 0.5;   // od zivych bodu staci zmensena rezerva (podil margin) - za jizdy se jen koriguje, mapa drzi plnou rezervu
    public boolean car;               // RC auto (profil RC car): oblouky jen do nejmensiho polomeru (rMin), body vyhledu bez otocky na miste
    public double guardStop = 0.40;   // predpovezena kolize v pasu blize nez [m] = stat a planovat jinou cestu

    // ---- vysledek posledniho vypoctu (zobrazeni, testy)
    public final List<double[]> poly = new ArrayList<double[]>();   // zkraceny lomeny tah
    public double[] blocks = new double[48]; public int nb; final int[] kind = new int[16];   // 0 jizda, 1 otocka, 2 vydrz
    private final int[] sentKind = new int[16]; private int sentN; public double h0; public int viewpoints, arcs, spins;
    public String info = "";
    public int startArcs;

    // ---- zive body LiDARu (svet) a strazce pasu (sirka podvozku)
    private float[] lx = new float[0], ly = new float[0]; private int ln;
    private static final double GCS = 0.05, GCAP = 0.8;
    private float[] lg = new float[0]; private double gx0, gy0; private int gw;
    public double secF = 9, secL = 9, secR = 9;       // nejblizsi bod [m]: vpred +-20 st, vlevo / vpravo 25..65 st (hlavne 45 st)
    public double rsvF = 9, rsvL = 9, rsvR = 9;       // rezerva od okraje pasu [m] (vpred od cela, do stran pri jizde rovne)
    public double speedF = 1;                         // podil rychlosti od strazce (zuzena rezerva = pomaleji)
    public final List<double[]> band = new ArrayList<double[]>();      // pas planovane stopy: [levy x, y, pravy x, y] po 10 cm
    public final List<double[]> threats = new ArrayList<double[]>();   // predpovezene hrozby v pasu: [x, y, uroven 1 tesne / 2 kolize, s]
    public double collideS = -1, minReserve = 9;      // vzdalenost po draze k prvni predpovezene kolizi [m] (-1 = zadna), nejmensi rezerva pasu
    public Runnable onReplan;                         // pozadavek na nove planovani (hrozba v pasu)
    private long lastReplanReq;

    /**
     * Zive body LiDARu v souradnicich robota (f vpred, r vpravo [m]) a poloha robota -> svet. Body pred robotem (+-110 st) do liveRange
     * se v planovani pasu berou jako prekazky se zmensenou rezervou; sektory vpred a 45 st vlevo / vpravo davaji rezervu a rychlost.
     */
    public void live(float[] f, float[] r, int n, double px, double py, double thDeg, double halfW) {
        if (lx.length < n) { lx = new float[n]; ly = new float[n]; }
        double t = Math.toRadians(thDeg), st = Math.sin(t), ct = Math.cos(t);
        secF = secL = secR = 9; ln = 0;
        for (int i = 0; i < n; i++) {
            double fw = f[i], rt = r[i], dd = Math.hypot(fw, rt);
            if (dd < 0.05 || dd > liveRange) continue;
            double a = Math.toDegrees(Math.atan2(rt, fw));
            if (Math.abs(a) > 110) continue;
            lx[ln] = (float) (px + fw * st + rt * ct); ly[ln] = (float) (py + fw * ct - rt * st); ln++;
            if (Math.abs(a) <= 20) secF = Math.min(secF, dd);
            else if (a >= -65 && a <= -25) secL = Math.min(secL, dd);
            else if (a >= 25 && a <= 65) secR = Math.min(secR, dd);
        }
        rsvF = secF - halfW; rsvL = secL * 0.7071 - halfW; rsvR = secR * 0.7071 - halfW;
        // mrizka vzdalenosti k zivym bodum kolem robota (5 cm, do 0,8 m): dotaz pole je pak O(1) i na starem telefonu
        gx0 = px - liveRange - 0.1; gy0 = py - liveRange - 0.1; gw = (int) Math.ceil((2 * liveRange + 0.2) / GCS);
        if (lg.length < gw * gw) lg = new float[gw * gw];
        java.util.Arrays.fill(lg, 0, gw * gw, (float) GCAP);
        int rc = (int) Math.ceil(GCAP / GCS);
        for (int i = 0; i < ln; i++) {
            int cx = (int) Math.floor((lx[i] - gx0) / GCS), cy = (int) Math.floor((ly[i] - gy0) / GCS);
            for (int b = Math.max(0, cy - rc); b <= Math.min(gw - 1, cy + rc); b++) {
                double dy = gy0 + (b + 0.5) * GCS - ly[i];
                for (int a = Math.max(0, cx - rc); a <= Math.min(gw - 1, cx + rc); a++) {
                    double dx = gx0 + (a + 0.5) * GCS - lx[i], q = Math.sqrt(dx * dx + dy * dy);
                    if (q < lg[b * gw + a]) lg[b * gw + a] = (float) q;
                }
            }
        }
        double m = Math.min(Math.min(rsvL, rsvR), rsvF - 0.25);
        speedF = Math.max(0.35, Math.min(1.0, m / 0.25));
    }
    public void clearLive() { ln = 0; secF = secL = secR = 9; rsvF = rsvL = rsvR = 9; speedF = 1; }
    public int liveCount() { return ln; }

    /** Pole pro planovani pasu: mapa + zive body (zmensena rezerva = body se "odsunou" o bonus). */
    private Field withLive(final Field f) {
        if (ln == 0) return f;
        final float[] G = lg; final double X0 = gx0, Y0 = gy0; final int W = gw; final double bonus = margin * liveMarginFrac;
        return new Field() {
            public double clearance(double x, double y) {
                double c = f.clearance(x, y); if (c <= 0) return c;
                int a = (int) Math.floor((x - X0) / GCS), b = (int) Math.floor((y - Y0) / GCS);
                if (a < 0 || b < 0 || a >= W || b >= W) return c;
                double q = G[b * W + a]; if (q >= GCAP - 1e-6) return c;
                return Math.min(c, Math.max(0, q - 0.03) + bonus);         // 3 cm = pul bunky (bod kdekoli v bunce)
            }
            public boolean unknown(double x, double y) { return f.unknown(x, y); }
        };
    }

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
        h0 = 0;
        if (Math.abs(e0) > sd) {
            // rozjezd ze smeru robota: oblouk, ktery stopu (pas sirky podvozku) navaze na plan - jen kdyz je v pasu volno (mapa + LiDAR)
            double[] sa = Math.abs(e0) <= startArcMax && f.clearance(px, py) >= radius + 0.06 ? startArc(f, px, py, th, poly.get(1), radius) : null;
            if (sa != null) { add(sa[0] * 1000, sa[1], -startSlow); arcs++; startArcs++; poly.set(0, new double[] { sa[2], sa[3] }); }
            else { add(0, e0, 0); spins++; }
        } else h0 = e0;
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
                    if (view && !car) sharp = true;                        // auto se na miste neotoci: vyhled jen zastavenim pred obloukem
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
                if (view) { add(0, 0, dwellMs); viewpoints++; }
                double len = r * Math.toRadians(Math.abs(phi));
                add(len * 1000, phi, v); arcs++; total += len;
                double hNext = hSeg + phi, tr = Math.toRadians(hNext);
                sx = b[0] + t * Math.sin(tr); sy = b[1] + t * Math.cos(tr);
            }
            if (total > horizon || nb >= 15) break;
        }
        info = String.format(java.util.Locale.US, "%d bloků, %.1f m, oblouky %d, otočky %d%s", nb, total, arcs, spins, viewpoints > 0 ? ", bod výhledu" : "");
        trace(px, py, th + h0, f, radius);
        return nb;
    }

    /** Rozjezdovy oblouk z polohy a kurzu robota na smer k bodu tg: {delka m, zmena kurzu, konec x, y} nebo null (neni volno). */
    private double[] startArc(Field f, double px, double py, double th, double[] tg, double radius) {
        for (double r = startRMax; r >= rMin; r *= 0.75) {
            double phi = angDiff(bearing(px, py, tg[0], tg[1]), th), ex = px, ey = py;
            for (int it = 0; it < 4; it++) {
                double t = r * Math.tan(Math.toRadians(Math.abs(phi)) / 2), h1 = Math.toRadians(th), h2 = Math.toRadians(th + phi);
                ex = px + t * Math.sin(h1) + t * Math.sin(h2); ey = py + t * Math.cos(h1) + t * Math.cos(h2);
                phi = angDiff(bearing(ex, ey, tg[0], tg[1]), th);
            }
            if (Math.abs(phi) > startArcMax || Math.abs(phi) < 1) continue;
            double t = r * Math.tan(Math.toRadians(Math.abs(phi)) / 2), h1 = Math.toRadians(th), h2 = Math.toRadians(th + phi);
            ex = px + t * Math.sin(h1) + t * Math.sin(h2); ey = py + t * Math.cos(h1) + t * Math.cos(h2);
            if (Math.hypot(tg[0] - ex, tg[1] - ey) < 0.10 || Math.abs(angDiff(bearing(ex, ey, tg[0], tg[1]), th + phi)) > 4) continue;
            double[] b = { px + t * Math.sin(h1), py + t * Math.cos(h1) };
            if (arcOk(f, b, th, phi, r, radius + margin * liveMarginFrac)) return new double[] { r * Math.toRadians(Math.abs(phi)), phi, ex, ey };
        }
        return null;
    }

    /** Stopa podle bloku (jak ji pojede interpolator): pas sirky podvozku a predpovezene hrozby (rezerva pasu od mapy a zivych bodu). */
    private void trace(double px, double py, double th, Field f, double radius) {
        band.clear(); threats.clear(); collideS = -1; minReserve = 9;
        double x = px, y = py, h = th, s = 0, nextBand = 0, lastThr = -1;
        for (int b = 0; b < nb; b++) {
            double L = blocks[b * 3] / 1000.0, turn = blocks[b * 3 + 1];
            if (L <= 0) { h += turn; continue; }
            int n = Math.max(1, (int) Math.ceil(L / 0.05));
            for (int k = 0; k < n; k++) {
                double ds = L / n, hm = Math.toRadians(h + turn * (k + 0.5) / n);
                x += ds * Math.sin(hm); y += ds * Math.cos(hm); s += ds;
                double hr = Math.toRadians(h + turn * (k + 1.0) / n), cr = Math.cos(hr), sr = Math.sin(hr);
                if (s >= nextBand) { band.add(new double[] { x - radius * cr, y + radius * sr, x + radius * cr, y - radius * sr }); nextBand = s + 0.10; }
                double res = f.clearance(x, y) - radius;
                if (res < minReserve) minReserve = res;
                int lvl = res < -0.02 ? 2 : res < margin * liveMarginFrac ? 1 : 0;
                if (lvl == 2 && collideS < 0) collideS = s;
                if (lvl > 0 && s - lastThr >= 0.10 && threats.size() < 40) { threats.add(new double[] { x, y, lvl, s }); lastThr = s; }
            }
            h += turn;
        }
    }

    public int detours;

    /** Lokalni objizdka hrozby v pasu: bocni bod vedle prvni predpovezene kolize. true = nova stopa bez kolize (bloky prepsany). */
    private boolean detour(double px, double py, double th, Field g, double radius, double vmax, boolean explore, boolean goalEnd) {
        if (threats.isEmpty() || poly.size() < 2) return false;
        double[] hit = null; for (double[] q : threats) if (q[2] >= 2) { hit = q; break; }
        if (hit == null) return false;
        double cs = hit[3];
        // smer stopy v miste hrozby a zbytek lomeneho tahu za hrozbou
        List<double[]> rest = new ArrayList<double[]>(); double acc = 0, hx = 0, hy = 1;
        for (int k = 1; k < poly.size(); k++) {
            double[] a = poly.get(k - 1), b = poly.get(k); double L = Math.hypot(b[0] - a[0], b[1] - a[1]);
            if (acc + L >= cs && hx == 0 && hy == 1) { hx = (b[0] - a[0]) / Math.max(1e-6, L); hy = (b[1] - a[1]) / Math.max(1e-6, L); }
            acc += L;
            if (acc > cs + 0.35) rest.add(b);
        }
        if (rest.isEmpty()) return false;                                   // hrozba az u cile: nic k objeti
        List<double[]> keepPoly = new ArrayList<double[]>(poly); double[] keepB = blocks.clone(); int keepN = nb; int[] keepK = kind.clone();
        List<double[]> keepBand = new ArrayList<double[]>(band), keepThr = new ArrayList<double[]>(threats); double keepC = collideS, keepH0 = h0; String keepI = info;
        int keepSpins = spins; List<double[]> fb = null; double fbSide = 0, fbOff = 0;
        double sideFirst = rsvR >= rsvL ? 1 : -1;                           // vic mista vpravo -> nejdriv vpravo
        for (double off = 0.20; off <= 0.80; off += 0.10) {
            for (int sd = 0; sd < 2; sd++) {
                double side = sd == 0 ? sideFirst : -sideFirst;
                double wx = hit[0] + side * off * hy, wy = hit[1] - side * off * hx;   // vpravo od smeru stopy = (hy, -hx)
                if (g.clearance(wx, wy) < radius + margin * liveMarginFrac) continue;
                List<double[]> p2 = new ArrayList<double[]>(); p2.add(new double[] { px, py }); p2.add(new double[] { wx, wy }); p2.addAll(rest);
                build(px, py, th, p2, g, radius, vmax, explore, goalEnd);
                if (nb > 0 && collideS < 0) {
                    if (spins == keepSpins) { info += String.format(java.util.Locale.US, " · objížďka %s %.0f cm", side > 0 ? "vpravo" : "vlevo", off * 100); return true; }   // plynule, bez otocky
                    if (fb == null) { fb = p2; fbSide = side; fbOff = off; }
                }
            }
        }
        if (fb != null) {                                                    // jen s otockou na miste: aspon tak (lepsi nez stat)
            build(px, py, th, fb, g, radius, vmax, explore, goalEnd);
            info += String.format(java.util.Locale.US, " · objížďka %s %.0f cm (s natočením)", fbSide > 0 ? "vpravo" : "vlevo", fbOff * 100); return true;
        }
        poly.clear(); poly.addAll(keepPoly); System.arraycopy(keepB, 0, blocks, 0, keepB.length); nb = keepN; System.arraycopy(keepK, 0, kind, 0, keepK.length);
        band.clear(); band.addAll(keepBand); threats.clear(); threats.addAll(keepThr); collideS = keepC; h0 = keepH0; info = keepI;
        return false;
    }

    /** Rychlost bloku jizdy podle strazce pasu (zuzena rezerva, kolize dal po draze): v > 0 mm/s, v < 0 podil, 0 = naplno. */
    private void capSpeed(double frac) {
        if (frac >= 0.999) return;
        for (int b = 0; b < nb; b++) {
            if (kind[b] != 0) continue;
            double v = blocks[b * 3 + 2];
            blocks[b * 3 + 2] = v > 0 ? v * frac : v < 0 ? -Math.min(-v, frac) : -frac;
        }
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
        Field g = withLive(f);
        int n = build(px, py, th + dTh, path, g, radius, vmax, explore, goalEnd);
        if (n == 0) { if (state == STREAM) out.abort(); state = IDLE; info = "není kam jet"; return false; }
        // korekce stopy za jizdy: hrozba v pasu -> obejit bocnim bodem u hrozby (strana s vetsi rezervou v pohledu 45 st), hned, bez cekani na plan
        if (collideS >= 0 && detour(px, py, th + dTh, g, radius, vmax, explore, goalEnd)) detours++;
        // strazce pasu: predpovezena kolize ve stope -> blizko stat, dal zpomalit; vzdy nove planovani z aktualnich dat
        if (collideS >= 0 && onReplan != null && now - lastReplanReq > 1500) { lastReplanReq = now; onReplan.run(); }
        if (collideS >= 0 && collideS < guardStop) {
            if (state == STREAM) out.abort();
            state = HOLD; info = String.format(java.util.Locale.US, "hrozí kolize v pásu za %.2f m – stojím, plánuji jinou cestu", collideS); return true;
        }
        double fr = speedF;
        if (collideS >= 0) fr = Math.min(fr, Math.max(0.3, collideS / 1.5));
        capSpeed(fr);
        if (fr < 0.999) info += String.format(java.util.Locale.US, " · zpomaleno na %.0f %% (rezerva %s)", fr * 100, collideS >= 0 ? String.format(java.util.Locale.US, "kolize za %.1f m", collideS) : String.format(java.util.Locale.US, "L %.0f / P %.0f mm", rsvL * 1000, rsvR * 1000));
        lastId = out.path(h0, blocks, nb); lastSent = now; sends++; state = STREAM;
        System.arraycopy(kind, 0, sentKind, 0, nb); sentN = nb;
        return true;
    }
}
