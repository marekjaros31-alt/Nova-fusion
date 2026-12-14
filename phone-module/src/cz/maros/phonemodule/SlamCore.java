package cz.maros.phonemodule;

import java.util.ArrayList;
import java.util.List;

/**
 * Jadro 2D SLAM (ciste Java, testovatelne mimo Android).
 *
 * Vstupy kazdeho skenu: 360 vzdalenosti LiDARu (uhel 0 = vpred, po smeru hodin), kompas (azimut, NaN = neni),
 * zmena kurzu z gyroskopu od minuleho skenu (stupne, smysl kurzu; NaN = neni) a cas od minuleho skenu.
 *
 * - Fuze kurzu: gyroskop = rychla zmena (meritko/smysl a posun v klidu se kalibruji samy podle porovnani skenu),
 *   kompas = jen slaby a hlidany vztazny bod (uvnitr budov rusi kov a elektrika: vzdaleny udaj se zahodi,
 *   jeho trvaly posun se odhaduje).
 * - Porovnani skenu s mapou: pole pravdepodobnosti (vzdalenost k nejblizsi stene -> exp(-d^2/2s^2)) v okne kolem odhadu,
 *   hrube prohledani + jemne dopresneni s interpolaci (pod velikost bunky).
 * - Ztrata polohy: po 5 spatnych skenech siroke hledani (relokalizace); mezitim poloha z gyroskopu a posledniho pohybu.
 * - Mapa: mrizka obsazenosti (log-odds) N x N; zapis jen pri dobre shode, ne pri rychlem otaceni.
 */
public class SlamCore {

    public static final int N = 1024;
    public static final short LMAX = 600, LMIN = -300;

    public float res = 0.05f;
    public final short[] lo = new short[N * N];

    // ---- parametry
    public double compassW = 0.004;           // penalizace odchylky od kompasu na stupen (k shode 0..1)
    public double thRange = 8, tRange = 0.30, thStep = 2, tStep = 0.05;
    public double acceptMin = 0.30;           // nejmensi shoda (0..1) pro prijeti skenu
    public double sigma = 0.20;               // sirka pole pravdepodobnosti [m] (siroka = odolne vuci sumu LiDARu)
    public boolean autoSigma = false, useWeights = false;   // simulace: pevna sirsi sigma vychazi robustneji
    public double gyroPriorW = 0, jumpW = 0, goodFactor = 0;
    public int minMm = 150, maxMm = 8000;
    public double insMove = 0.05, insTurn = 2;
    public int occ = 85, free = 40;
    public double fastTurn = 60;              // st/s: pri rychlejsim otaceni se do mapy nezapisuje

    // ---- stav
    public double px, py, pth;                // poloha [m], azimut [st]
    public double vx, vy, vth;                // posun a otoceni za posledni sken
    public boolean first = true;
    private double insX = 1e9, insY, insTh;
    public int bx0 = N, by0 = N, bx1 = -1, by1 = -1;
    public final List<float[]> traj = new ArrayList<float[]>();
    public long scans, accepted, rejected, inserted, relocs;
    public int lost;                          // pocet spatnych skenu za sebou
    public double lastScore, avgScore, distM;
    public double hdgDelta = Double.NaN;      // SLAM - kompas
    public int mapSeq;
    public float[] lastPts = new float[0];
    public String headingInfo = "";

    // ---- fuze kurzu
    public double gyroScale = 0;              // 0 = zatim nekalibrovano; jinak nasobitel (vcetne smyslu)
    public double gyroBias = 0;               // st/s (v jednotkach vstupu)
    private double gS1, gS2;
    private int gN;
    public double compOff = Double.NaN;       // kompas - SLAM (trvaly posun / ruseni)
    public boolean compassUsed;

    // ---- pracovni pole
    private float[] fx = new float[360], fy = new float[360], fw8 = new float[360];   // body a jejich vaha (vzdalene = sumivejsi)
    private double predX, predY, predTh;          // odhad z pohybu (pro penalizaci skoku)
    private boolean gyroPrior;
    private float[] field = new float[0];
    private int fx0, fy0, fw, fh;
    private final float[] lut = new float[512];
    private double lutSigma = -1, lutRes = -1;

    public int cell(double m) { return N / 2 + (int) Math.floor(m / res); }

    static double wrap(double a) { a %= 360; return a < 0 ? a + 360 : a; }

    static double angDiff(double a, double b) { return ((a - b + 540) % 360) - 180; }

    public void reset() {
        java.util.Arrays.fill(lo, (short) 0);
        px = py = pth = vx = vy = vth = 0;
        insX = 1e9;
        first = true;
        traj.clear();
        bx0 = by0 = N; bx1 = by1 = -1;
        scans = accepted = rejected = inserted = relocs = 0;
        lost = 0;
        lastScore = avgScore = distM = 0;
        gyroScale = 0; gyroBias = 0; gS1 = gS2 = 0; gN = 0;
        compOff = Double.NaN;
        lastPts = new float[0];
        mapSeq++;
    }

    // ------------------------------------------------------------ zpracovani skenu

    /** Vraci true, kdyz byl sken prijat. */
    public boolean process(int[] mm, double compass, double gyroDelta, double dt) {
        int n = points(mm);
        scans++;
        if (n < 30) { rejected++; lost++; return false; }
        if (first) {
            pth = Double.isNaN(compass) ? 0 : compass;
            if (!Double.isNaN(compass)) compOff = 0;
            first = false;
            insert(n, px, py, pth);
            accepted++;
            traj.add(new float[] { 0, 0 });
            setPts(n);
            return true;
        }
        // --- predikce kurzu: gyroskop (kalibrovany), jinak posledni otaceni
        double rate = Double.NaN, dth;
        boolean gyro = !Double.isNaN(gyroDelta) && dt > 0 && dt < 2;
        if (gyro) rate = gyroDelta / dt;
        if (gyro && gyroScale != 0) dth = (gyroDelta - gyroBias * dt) * gyroScale;
        else dth = vth * 0.7;                     // bez gyra: posledni otaceni
        double ex = px + vx * 0.8, ey = py + vy * 0.8, eth = wrap(pth + dth);
        // --- kompas jen kdyz sedi (uvnitr ruseni): vztazny bod = kompas - jeho odhadnuty posun
        double prior = Double.NaN;
        compassUsed = false;
        if (!Double.isNaN(compass)) {
            double c = Double.isNaN(compOff) ? compass : wrap(compass - compOff);
            double gate = gyroScale != 0 ? 15 : 30;
            if (Math.abs(angDiff(c, eth)) < gate || gyroScale == 0 && lost > 0) { prior = c; compassUsed = true; }
            if (gyroScale == 0 && !Double.isNaN(prior)) eth = c;        // bez gyra: kompas jako odhad
        }
        // --- okno hledani
        boolean reloc = lost >= 5;
        double thR, tR, ts, ths;
        if (reloc) { thR = gyroScale != 0 ? 15 : 45; tR = 1.0; ts = 0.10; ths = 3; }
        else { thR = gyroScale != 0 ? Math.max(2, thRange * 0.4) : thRange; tR = tRange; ts = tStep; ths = gyroScale != 0 ? Math.max(0.5, thStep / 2) : thStep; }
        predX = ex; predY = ey; predTh = eth; gyroPrior = gyro && gyroScale != 0 && !reloc;
        buildField(n, ex, ey, tR);
        double[] best = coarse(n, ex, ey, eth, thR, ths, tR, ts, prior);
        best = refine(n, best[0], best[1], best[2], ts / 2, ths / 2, prior);
        double score = best[3];
        lastScore = score;
        boolean young = accepted < 5;
        boolean ok = score >= acceptMin * (reloc ? 1.15 : 1) || young;
        if (ok) {
            double ox = px, oy = py, oth = pth;
            px = best[0]; py = best[1]; pth = wrap(best[2]);
            double dSlam = angDiff(pth, oth);
            vx = px - ox; vy = py - oy; vth = dSlam;
            if (Math.hypot(vx, vy) > 0.4) vx = vy = 0;
            distM += Math.hypot(px - ox, py - oy);
            if (reloc) relocs++;
            lost = 0;
            accepted++;
            avgScore = avgScore == 0 ? score : avgScore * 0.95 + score * 0.05;
            // --- sum LiDARu z odchylek bodu od sten -> sirka pole pravdepodobnosti (adaptivne)
            if (autoSigma && !young) {
                double med = residual(n);
                if (med > 0) sigma = Math.max(0.05, Math.min(0.25, sigma * 0.95 + 1.6 * med * 0.05));
            }
            // --- kalibrace gyroskopu (smysl/meritko) a posunu v klidu
            if (gyro) {
                if (Math.abs(gyroDelta) > 0.7 && Math.abs(dSlam) > 0.5) {
                    gS1 += dSlam * gyroDelta; gS2 += gyroDelta * gyroDelta; gN++;
                    if (gN >= 6) {
                        double k = gS1 / gS2;
                        if (Math.abs(k) > 0.6 && Math.abs(k) < 1.6) gyroScale = k;
                    }
                }
                if (Math.abs(dSlam) < 0.15 && Math.hypot(vx, vy) < 0.01) gyroBias = gyroBias * 0.9 + rate * 0.1;
            }
            // --- posun kompasu (pomalu)
            if (!Double.isNaN(compass)) {
                double d = angDiff(compass, pth);
                compOff = Double.isNaN(compOff) ? d : wrap(compOff + 0.05 * angDiff(d, compOff));
                if (compOff > 180) compOff -= 360;
                hdgDelta = angDiff(pth, compass);
            }
            // --- zapis do mapy: dobra shoda a ne pri rychlem otaceni
            boolean fast = gyro && gyroScale != 0 && Math.abs(rate * gyroScale) > fastTurn;
            boolean good = score >= Math.max(acceptMin, avgScore * goodFactor);       // do mapy jen skeny se shodou blizko prumeru
            if (!fast && (good || young)
                    && (Math.hypot(px - insX, py - insY) > insMove || Math.abs(angDiff(pth, insTh)) > insTurn || accepted % 10 == 0)) insert(n, px, py, pth);
            float[] last = traj.get(traj.size() - 1);
            if (Math.hypot(px - last[0], py - last[1]) > 0.1) { traj.add(new float[] { (float) px, (float) py }); if (traj.size() > 5000) traj.remove(0); }
        } else {
            rejected++;
            lost++;
            // poloha z odhadu (gyroskop + tlumeny posledni pohyb), mapa se nemeni
            px = ex - vx * 0.3; py = ey - vy * 0.3; pth = eth;
            vx *= 0.5; vy *= 0.5; vth *= 0.5;
        }
        headingInfo = gyroScale != 0 ? String.format(java.util.Locale.US, "gyroskop (×%.2f, posun %.2f°/s)%s", gyroScale, gyroBias, compassUsed ? " + kompas" : "")
                : compassUsed ? "kompas (gyroskop se kalibruje)" : "jen skeny";
        setPts(n);
        return ok;
    }

    /** Body skenu v souradnicich robota; zahodi osamele odlesky (spicky). */
    private int points(int[] mm) {
        int n = 0;
        for (int i = 0; i < 360; i++) {
            int v = mm[i];
            if (v < minMm || v > maxMm) continue;
            int a = mm[(i + 359) % 360], b = mm[(i + 1) % 360];
            if (Math.abs(v - a) > 300 && Math.abs(v - b) > 300) continue;      // osamely bod = sum / hrana
            double t = Math.toRadians(i);
            fx[n] = (float) (v / 1000.0 * Math.cos(t));
            fy[n] = (float) (v / 1000.0 * Math.sin(t));
            double rr = v / 4000.0;
            fw8[n] = useWeights ? (float) (1.0 / (1.0 + rr * rr)) : 1f;
            n++;
        }
        return n;
    }

    private void setPts(int n) {
        float[] pts = new float[Math.min(n, 180) * 2];
        int step = Math.max(1, n / 180), k = 0;
        double t = Math.toRadians(pth), s = Math.sin(t), c = Math.cos(t);
        for (int i = 0; i < n && k + 1 < pts.length; i += step) {
            pts[k++] = (float) (px + fx[i] * s + fy[i] * c);
            pts[k++] = (float) (py + fx[i] * c - fy[i] * s);
        }
        lastPts = pts;
    }

    // ------------------------------------------------------------ pole pravdepodobnosti

    private void buildField(int n, double ex, double ey, double tR) {
        double maxR = 0;
        for (int i = 0; i < n; i++) maxR = Math.max(maxR, Math.hypot(fx[i], fy[i]));
        double half = Math.min(maxR + tR + 0.4, 14);
        int x0 = Math.max(1, cell(ex - half)), y0 = Math.max(1, cell(ey - half));
        int x1 = Math.min(N - 2, cell(ex + half)), y1 = Math.min(N - 2, cell(ey + half));
        fx0 = x0; fy0 = y0; fw = Math.max(1, x1 - x0 + 1); fh = Math.max(1, y1 - y0 + 1);
        int m = fw * fh;
        if (field.length < m) field = new float[m];
        float big = 1e6f;
        for (int y = 0; y < fh; y++) {
            int o = (y0 + y) * N + x0, f = y * fw;
            for (int x = 0; x < fw; x++) field[f + x] = lo[o + x] > 60 ? 0 : big;
        }
        float a = 1f, b = 1.41421f;
        for (int y = 0; y < fh; y++) for (int x = 0; x < fw; x++) {
            int i = y * fw + x;
            float v = field[i];
            if (x > 0) v = Math.min(v, field[i - 1] + a);
            if (y > 0) { v = Math.min(v, field[i - fw] + a); if (x > 0) v = Math.min(v, field[i - fw - 1] + b); if (x < fw - 1) v = Math.min(v, field[i - fw + 1] + b); }
            field[i] = v;
        }
        for (int y = fh - 1; y >= 0; y--) for (int x = fw - 1; x >= 0; x--) {
            int i = y * fw + x;
            float v = field[i];
            if (x < fw - 1) v = Math.min(v, field[i + 1] + a);
            if (y < fh - 1) { v = Math.min(v, field[i + fw] + a); if (x < fw - 1) v = Math.min(v, field[i + fw + 1] + b); if (x > 0) v = Math.min(v, field[i + fw - 1] + b); }
            field[i] = v;
        }
        if (lutSigma != sigma || lutRes != res) {
            for (int i = 0; i < lut.length; i++) { double d = i / 8.0 * res; lut[i] = (float) Math.exp(-d * d / (2 * sigma * sigma)); }
            lutSigma = sigma; lutRes = res;
        }
        for (int i = 0; i < m; i++) { float d = field[i] * 8; field[i] = d >= lut.length ? 0 : lut[(int) d]; }
    }

    /** Median vzdalenosti bodu skenu od nejblizsi steny [m] (z pole: L = exp(-d^2/2s^2) -> d). */
    private double residual(int n) {
        double t = Math.toRadians(pth), s = Math.sin(t), c = Math.cos(t);
        double cx = N / 2.0 + px / res, cy = N / 2.0 + py / res;
        float[] d = new float[n];
        int k = 0;
        for (int i = 0; i < n; i++) {
            if (fw8[i] < 0.5) continue;                                   // jen blizsi body
            double L = fieldAt(cx + (fx[i] * s + fy[i] * c) / res, cy + (fx[i] * c - fy[i] * s) / res);
            if (L < 0.01) continue;                                       // mimo znamou stenu (nove misto)
            d[k++] = (float) (sigma * Math.sqrt(-2 * Math.log(L)));
        }
        if (k < 20) return -1;
        java.util.Arrays.sort(d, 0, k);
        return d[k / 2];
    }

    /** Hodnota pole v bunkach (vzhledem k cele mape), bilinearne. */
    private float fieldAt(double gx, double gy) {
        double x = gx - fx0 - 0.5, y = gy - fy0 - 0.5;
        int ix = (int) Math.floor(x), iy = (int) Math.floor(y);
        if (ix < 0 || iy < 0 || ix >= fw - 1 || iy >= fh - 1) return 0;
        double ax = x - ix, ay = y - iy;
        int o = iy * fw + ix;
        return (float) ((field[o] * (1 - ax) + field[o + 1] * ax) * (1 - ay) + (field[o + fw] * (1 - ax) + field[o + fw + 1] * ax) * ay);
    }

    private double score(int n, double x, double y, double th, int stride) {
        double t = Math.toRadians(th), s = Math.sin(t), c = Math.cos(t);
        double cx = N / 2.0 + x / res, cy = N / 2.0 + y / res, sum = 0, wsum = 0;
        for (int i = 0; i < n; i += stride) {
            sum += fw8[i] * fieldAt(cx + (fx[i] * s + fy[i] * c) / res, cy + (fx[i] * c - fy[i] * s) / res);
            wsum += fw8[i];
        }
        return wsum == 0 ? 0 : sum / wsum;
    }

    private double penalty(double th, double prior) {
        double p = 0;
        if (!Double.isNaN(prior)) p += Math.abs(angDiff(th, prior)) * (gyroScale != 0 ? compassW * 0.3 : compassW);
        if (gyroPrior) p += Math.abs(angDiff(th, predTh)) * gyroPriorW;      // kalibrovany gyroskop: slabe drzeni kurzu
        return Math.min(0.5, p);
    }

    /** Penalizace skoku polohy proti odhadu z pohybu (soumerne chodby, opakujici se vzory). */
    private double jump(double x, double y) { return Math.min(0.1, Math.hypot(x - predX, y - predY) * jumpW); }

    private double[] coarse(int n, double ex, double ey, double eth, double thR, double ths, double tR, double ts, double prior) {
        double best = -1, bx = ex, by = ey, bth = eth;
        int steps = (int) Math.round(tR / ts);
        int stride = n > 180 ? 2 : 1;
        for (double d = -thR; d <= thR + 1e-9; d += ths) {
            double th = wrap(eth + d), pen = penalty(th, prior);
            for (int ix = -steps; ix <= steps; ix++) for (int iy = -steps; iy <= steps; iy++) {
                double x = ex + ix * ts, y = ey + iy * ts;
                double sc = score(n, x, y, th, stride) - pen - jump(x, y);
                if (sc > best) { best = sc; bx = x; by = y; bth = th; }
            }
        }
        return new double[] { bx, by, bth, best };
    }

    /** Dopresneni: krok po bodech v x, y, kurzu, s pulenim kroku (az 5 mm / 0,1 st). */
    private double[] refine(int n, double x, double y, double th, double ts, double ths, double prior) {
        double best = score(n, x, y, th, 1) - penalty(th, prior) - jump(x, y);
        while (ts > 0.004 || ths > 0.09) {
            boolean imp = false;
            double[][] c = { { ts, 0, 0 }, { -ts, 0, 0 }, { 0, ts, 0 }, { 0, -ts, 0 }, { 0, 0, ths }, { 0, 0, -ths } };
            for (double[] d : c) {
                double s = score(n, x + d[0], y + d[1], th + d[2], 1) - penalty(th + d[2], prior) - jump(x + d[0], y + d[1]);
                if (s > best + 1e-6) { best = s; x += d[0]; y += d[1]; th += d[2]; imp = true; }
            }
            if (!imp) { ts /= 2; ths /= 2; }
        }
        return new double[] { x, y, th, score(n, x, y, th, 1) };
    }

    // ------------------------------------------------------------ mapa

    private void insert(int n, double x, double y, double th) {
        double t = Math.toRadians(th), s = Math.sin(t), c = Math.cos(t);
        int x0 = cell(x), y0 = cell(y);
        for (int i = 0; i < n; i++) {
            int x1 = cell(x + fx[i] * s + fy[i] * c), y1 = cell(y + fx[i] * c - fy[i] * s);
            if (x1 < 1 || y1 < 1 || x1 >= N - 1 || y1 >= N - 1) continue;
            int ddx = Math.abs(x1 - x0), ddy = -Math.abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, err = ddx + ddy;
            int cx = x0, cy = y0;
            while (cx != x1 || cy != y1) {
                if (cx > 0 && cy > 0 && cx < N - 1 && cy < N - 1) {
                    int o = cy * N + cx;
                    int v = lo[o] - free;
                    lo[o] = (short) (v < LMIN ? LMIN : v);
                    grow(cx, cy);
                }
                int e2 = 2 * err;
                if (e2 >= ddy) { err += ddy; cx += sx; }
                if (e2 <= ddx) { err += ddx; cy += sy; }
            }
            int o = y1 * N + x1;
            int v = lo[o] + occ;
            lo[o] = (short) (v > LMAX ? LMAX : v);
            grow(x1, y1);
        }
        insX = x; insY = y; insTh = th;
        inserted++;
        mapSeq++;
    }

    private void grow(int x, int y) {
        if (x < bx0) bx0 = x;
        if (x > bx1) bx1 = x;
        if (y < by0) by0 = y;
        if (y > by1) by1 = y;
    }

    // ------------------------------------------------------------ pro navigaci

    public double[] boundsM() {
        if (bx1 < bx0) return null;
        return new double[] { (bx0 - N / 2) * res, (by0 - N / 2) * res, (bx1 + 1 - N / 2) * res, (by1 + 1 - N / 2) * res };
    }

    /** Planovaci mrizka: 0 = neznamo, 1 = volno, 2 = prekazka. */
    public byte[] sample(double x0, double y0, double cs, int w, int h) {
        byte[] g = new byte[w * h];
        int k = Math.max(1, (int) Math.round(cs / res));
        for (int j = 0; j < h; j++) {
            for (int i = 0; i < w; i++) {
                int sx = cell(x0 + i * cs), sy = cell(y0 + j * cs);
                byte v = 0;
                for (int b = 0; b < k && v != 2; b++) {
                    int yy = sy + b;
                    if (yy < 0 || yy >= N) continue;
                    for (int a = 0; a < k; a++) {
                        int xx = sx + a;
                        if (xx < 0 || xx >= N) continue;
                        int l = lo[yy * N + xx];
                        if (l > 100) { v = 2; break; }
                        if (l < -20) v = 1;
                    }
                }
                g[j * w + i] = v;
            }
        }
        return g;
    }
}
