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
 * - Pripravena mapa (prior, z rezu modelu domu nebo vycistena drivejsi mapa): steny jsou soucasti pole pravdepodobnosti
 *   od prvniho skenu, volno/steny/zakazane zony (geofence) jdou do planovaci mrizky. Rezimy: MAP (klasicky SLAM),
 *   LOC (jen lokalizace v pripravene mape, mapa se nemeni), MAP_PRIOR (mapovani nad pripravenou mapou).
 * - Start: zadana poloha (stred mistnosti) + globalni hledani kurzu 360 st a polohy +-0,6 m v pripravene mape.
 * - Klicovani skenu: prubezne (puvodni), automaticke klice (posun / otoceni) nebo rucni (klic na pokyn);
 *   klice si pamatuji body skenu, takze se mapa da z vybranych klicu znovu sestavit (smazani spatneho klice).
 */
public class SlamCore {

    public static final int N = 1024;
    public static final short LMAX = 600, LMIN = -300;

    public float res = 0.05f;
    public final short[] lo = new short[N * N];

    // ---- parametry
    public double compassW = 0.004;           // penalizace odchylky od kompasu na stupen (k shode 0..1)
    public double thRange = 14, tRange = 0.30, thStep = 2, tStep = 0.05;   // dosah pro skenmatching [m]: vyuzije dToF D800 (25 m); LDS stejne dal nez ~8 m nevidi
    public double acceptMin = 0.30;           // nejmensi shoda (0..1) pro prijeti skenu
    public double sigma = 0.20;               // sirka pole pravdepodobnosti [m] (siroka = odolne vuci sumu LiDARu)
    public boolean autoSigma = false, useWeights = false;   // simulace: pevna sirsi sigma vychazi robustneji
    public double gyroPriorW = 0, jumpW = 0, goodFactor = 0;
    // ---- ostrost mapy pri opakovanych prujezdech
    public boolean snap = true;               // zasah do 10 cm od overene steny posili tu stenu (nevznikne druha vedle)
    public int snapStrong = 250;              // overena stena: log-odds >= 250 (asi 3 zasahy)
    public boolean priorLock = true;          // s planem domu: zdi z planu jsou pevne, lidar je neprepisuje ani nezdvojuje
    public double priorLockM = 0.15;          // zasahy blize nez 15 cm od zdi planu patri te zdi
    private byte[] priorNear;                 // N*N: 1 = do priorLockM od zdi planu
    public int minMm = 150, maxMm = 8000;
    public double insMove = 0.05, insTurn = 2;
    public int occ = 85, free = 40;
    public double fastTurn = 60;              // st/s: pri rychlejsim otaceni se do mapy nezapisuje

    // ---- pripravena mapa, rezimy, klice
    public static final int MAP = 0, LOC = 1, MAP_PRIOR = 2;
    public static final int KEY_CONT = 0, KEY_AUTO = 1, KEY_MANUAL = 2;
    public int mapMode = MAP, keyMode = KEY_CONT;
    public double keyMove = 0.30, keyTurn = 15;           // automaticky klic: posun [m] nebo otoceni [st]
    public volatile boolean keyReq;                       // rucni klic: vlozit pri pristim dobrem skenu
    public byte[] prior;                                  // N*N: NavMap.UNKNOWN / FREE / WALL; null = bez pripravene mapy
    public byte[] fence;                                  // N*N: 1 = zakazana zona
    public int pbx0 = N, pby0 = N, pbx1 = -1, pby1 = -1;  // rozsah pripravene mapy (bunky)
    public double homeX, homeY;                           // startovni bod (Domu)
    public boolean initSearch;                            // ceka se na globalni nalezeni polohy v pripravene mape
    public boolean initAmbig;                             // nalezena mista jsou podobna (soumerna mistnost)
    public int initTries;
    public double initHalf = 180;                         // pul-rozsah hledani kurzu pri startu [st] (znamy smer startu: 30)
    public double initRange = 0.6;
    public double initMin = 0.55;                         // start: nejmensi shoda (spatna mistnost casto da 0,4-0,5)                        // pul-rozsah hledani polohy pri startu [m]
    public boolean regionSearch;                          // hledani robota v mistnosti / cele mape
    public double[] searchPoly;                           // mnohouhelnik mistnosti v m SLAM, null = cela znama mapa
    public int regionTries;
    public double regionScore;
    public static final class Key { public int id; public double x, y, th, score; public float[] fx, fy; }
    public final List<Key> keys = new ArrayList<Key>();
    private int keySeq;
    public int maxKeys = 1500;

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

    /** Jiny zdroj otaceni (gyro telefonu <-> IMU LiDAR Bridge): meritko a posun gyra se nauci znovu. */
    public void resetGyroCal() { gyroScale = 0; gyroBias = 0; gS1 = gS2 = 0; gN = 0; }

    public void reset() {
        java.util.Arrays.fill(lo, (short) 0);
        keys.clear(); keyReq = false;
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
        if (prior != null) setPose(homeX, homeY, 0, true);          // s pripravenou mapou: znovu najit polohu kolem startu
    }

    // ------------------------------------------------------------ pripravena mapa a start

    public boolean hasPrior() { return prior != null; }

    /** Nahraje pripravenou mapu (v souradnicich SLAM: x vychod, y sever, m). Steny a zony se prevzorkuji do mrizky N x N. */
    public void setPrior(NavMap m) {
        if (m == null) { prior = null; fence = null; priorNear = null; pbx0 = pby0 = N; pbx1 = pby1 = -1; mapSeq++; return; }
        byte[] p = new byte[N * N], f = new byte[N * N];
        int x0 = Math.max(0, cell(m.x0)), y0 = Math.max(0, cell(m.y0));
        int x1 = Math.min(N - 1, cell(m.x0 + m.w * m.res)), y1 = Math.min(N - 1, cell(m.y0 + m.h * m.res));
        int bx0 = N, by0 = N, bx1 = -1, by1 = -1;
        for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) {
            double wx = (x - N / 2 + 0.5) * res, wy = (y - N / 2 + 0.5) * res;
            byte v = m.at(wx, wy);
            if (v == NavMap.UNKNOWN) continue;
            if (v == NavMap.FENCE) { f[y * N + x] = 1; p[y * N + x] = NavMap.FREE; }
            else p[y * N + x] = v;
            if (x < bx0) bx0 = x; if (x > bx1) bx1 = x; if (y < by0) by0 = y; if (y > by1) by1 = y;
        }
        // tenke steny z jineho rozliseni: stena v NavMap se nesmi mezi bunkami ztratit
        if (m.res > res * 1.01) {
            for (int j = 0; j < m.h; j++) for (int i = 0; i < m.w; i++) if (m.c[j * m.w + i] == NavMap.WALL) {
                int gx = cell(m.cx(i)), gy = cell(m.cy(j));
                if (gx > 0 && gy > 0 && gx < N && gy < N) p[gy * N + gx] = NavMap.WALL;
            }
        }
        prior = p; fence = f;
        priorNear = near(p, (int) Math.ceil(priorLockM / res));
        pbx0 = bx0; pby0 = by0; pbx1 = bx1; pby1 = by1;
        mapSeq++;
    }

    /** Maska bunek do r bunek od zdi planu (ctvercove okoli, staci pro zamek). */
    private static byte[] near(byte[] p, int r) {
        byte[] row = new byte[N * N], out = new byte[N * N];
        for (int y = 0; y < N; y++) {
            int last = -100000;
            for (int x = 0; x < N; x++) { if (p[y * N + x] == NavMap.WALL) last = x; if (x - last <= r) row[y * N + x] = 1; }
            last = 100000;
            for (int x = N - 1; x >= 0; x--) { if (p[y * N + x] == NavMap.WALL) last = x; if (last - x <= r) row[y * N + x] = 1; }
        }
        for (int x = 0; x < N; x++) {
            int last = -100000;
            for (int y = 0; y < N; y++) { if (row[y * N + x] != 0) last = y; if (y - last <= r) out[y * N + x] = 1; }
            last = 100000;
            for (int y = N - 1; y >= 0; y--) { if (row[y * N + x] != 0) last = y; if (last - y <= r) out[y * N + x] = 1; }
        }
        return out;
    }

    /** Zadana poloha (start ve stredu mistnosti). search = najit kurz (360 st) a upresnit polohu podle pripravene mapy. */
    public void setPose(double x, double y, double th, boolean search) { setPose(x, y, th, search, 180); }

    /** Rucni synchronizace polohy: robot je priblizne tady (half st, range m), dopresni se podle mapy. */
    public void setPose(double x, double y, double th, boolean search, double halfRange, double range) {
        setPose(x, y, th, search, halfRange);
        initRange = Math.max(0.1, Math.min(1.5, range));
        if (search) initSearch = true;                     // i bez pripravene mapy (naucena mapa)
    }

    /** Najit robota v mistnosti (mnohouhelnik v m SLAM) nebo v cele znamé mape (null): vsechny kurzy, volna mista. */
    public void findIn(double[] poly) {
        searchPoly = poly; regionSearch = true; regionTries = 0; initSearch = true; initAmbig = false;
        first = false; lost = 0; vx = vy = vth = 0;
    }

    /** halfRange: jak presne je zadany kurz (180 = neznamy, 30 = z kompasu podvozku / zadany smer). */
    public void setPose(double x, double y, double th, boolean search, double halfRange) {
        initHalf = Math.max(3, Math.min(180, halfRange));
        initRange = 0.6;
        regionSearch = false;
        initAmbig = false;
        px = x; py = y; pth = wrap(th);
        vx = vy = vth = 0;
        insX = 1e9;
        first = false;
        lost = 0;
        initSearch = search && prior != null;
        initTries = 0;
        traj.clear();
        traj.add(new float[] { (float) x, (float) y });
    }

    /** Je bod v zakazane zone (geofence)? */
    public boolean inFence(double x, double y) {
        if (fence == null) return false;
        int cx = cell(x), cy = cell(y);
        return cx >= 0 && cy >= 0 && cx < N && cy < N && fence[cy * N + cx] != 0;
    }

    /** Bunky zakazanych zon do vzdalenosti r [m] kolem robota jako body prekazek v souradnicich robota (vpred, vpravo). */
    public int fencePoints(double x, double y, double th, double r, float[] of, float[] or, int from, int max) {
        if (fence == null) return from;
        int n = from, k = Math.max(1, (int) Math.round(0.10 / res));
        int cx0 = cell(x - r), cx1 = cell(x + r), cy0 = cell(y - r), cy1 = cell(y + r);
        double t = Math.toRadians(th), s = Math.sin(t), c = Math.cos(t);
        for (int gy = Math.max(0, cy0); gy <= Math.min(N - 1, cy1); gy += k)
            for (int gx = Math.max(0, cx0); gx <= Math.min(N - 1, cx1); gx += k) {
                if (fence[gy * N + gx] == 0 || n >= max) continue;
                double wx = (gx - N / 2 + 0.5) * res - x, wy = (gy - N / 2 + 0.5) * res - y;
                if (wx * wx + wy * wy > r * r) continue;
                of[n] = (float) (wx * s + wy * c); or[n] = (float) (wx * c - wy * s); n++;
            }
        return n;
    }

    /** Rucni klic: pri pristim dobrem skenu vlozit do mapy. */
    public void requestKey() { keyReq = true; }

    /** Smaze klic a mapu znovu sestavi ze zbylych klicu. */
    public boolean deleteKey(int id) {
        for (int i = 0; i < keys.size(); i++) if (keys.get(i).id == id) { keys.remove(i); rebuild(); return true; }
        return false;
    }

    /** Mapa znovu ze vsech ulozenych klicu (po smazani spatnych). */
    public void rebuild() {
        java.util.Arrays.fill(lo, (short) 0);
        bx0 = by0 = N; bx1 = by1 = -1;
        for (Key k : keys) insertPts(k.fx, k.fy, k.fx.length, k.x, k.y, k.th);
        mapSeq++;
    }

    /**
     * Zostreni uz rozmazane mapy (jednorazove): slaba stena vedle silnejsi (dvojita / tlusta stena z driv) zmizi,
     * osamele slabe body (chodici lide, odlesky) taky, zasahy u zdi planu (zamek) se smazou. Vraci pocet odstranenych bunek.
     */
    public int sharpen() {
        int removed = 0;
        if (bx1 < bx0) return 0;
        boolean lock = priorLock && priorNear != null;
        short[] src = lo.clone();
        int R = 3;
        for (int y = Math.max(R + 1, by0); y <= Math.min(N - R - 2, by1); y++) for (int x = Math.max(R + 1, bx0); x <= Math.min(N - R - 2, bx1); x++) {
            int o = y * N + x, v = src[o];
            if (v <= 60) continue;
            if (lock && priorNear[o] != 0) { lo[o] = 0; removed++; continue; }
            // smer steny z okoli 7x7 (hlavni osa bunek steny); u rohu a samostatnych bodu se nic nemaze
            double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0; int n = 0;
            for (int dy = -R; dy <= R; dy++) for (int dx = -R; dx <= R; dx++) {
                if (src[(y + dy) * N + x + dx] <= 60) continue;
                n++; sx += dx; sy += dy; sxx += dx * dx; syy += dy * dy; sxy += dx * dy;
            }
            if (n <= 1) { lo[o] = 0; removed++; continue; }        // osamely bod (clovek, odlesk)
            if (n < 6) continue;
            double mx = sx / n, my = sy / n, a = sxx / n - mx * mx, b = syy / n - my * my, c = sxy / n - mx * my;
            double tr = a + b, det = a * b - c * c, disc = Math.sqrt(Math.max(0, tr * tr / 4 - det));
            double l1 = tr / 2 + disc, l2 = tr / 2 - disc;
            if (l1 < 3 * Math.max(l2, 0.05)) continue;              // roh / krizeni: nesahat
            double tx = Math.abs(c) > 1e-9 ? l1 - b : 1, ty = Math.abs(c) > 1e-9 ? c : 0;   // vlastni vektor hlavni osy
            if (Math.abs(c) <= 1e-9 && b > a) { tx = 0; ty = 1; }
            double tl = Math.hypot(tx, ty); tx /= tl; ty /= tl;
            double nx = -ty, ny = tx;                               // normala = napric stenou
            // profil napric: sila bunky = soucet s sousedy podel steny; nechat jen nejsilnejsi
            double mine = strength(src, x, y, tx, ty), best = mine;
            for (int k = -R; k <= R; k++) {
                if (k == 0) continue;
                int xx = x + (int) Math.round(nx * k), yy = y + (int) Math.round(ny * k);
                if (src[yy * N + xx] <= 60) continue;
                best = Math.max(best, strength(src, xx, yy, tx, ty));
            }
            if (mine < best * 0.999) { lo[o] = 0; removed++; }
        }
        if (removed > 0) mapSeq++;
        return removed;
    }

    private static double strength(short[] src, int x, int y, double tx, double ty) {
        double s = 0;
        for (int k = -1; k <= 1; k++) {
            int xx = x + (int) Math.round(tx * k), yy = y + (int) Math.round(ty * k);
            int v = src[yy * N + xx];
            if (v > 0) s += v;
        }
        return s + 0.001 * (x * 7 + y * 13 % 5);                    // drobny rozdil: ze dvou stejne silnych zustane jedna
    }

    /** Klic jako text: "id,x,y,th,shoda|fx,fy,fx,fy…" (body v mm v souradnicich robota). */
    public static String keyString(Key k) {
        StringBuilder b = new StringBuilder(k.fx.length * 10 + 40);
        b.append(k.id).append(',').append(Math.round(k.x * 1000) / 1000.0).append(',').append(Math.round(k.y * 1000) / 1000.0).append(',')
                .append(Math.round(k.th * 100) / 100.0).append(',').append(Math.round(k.score * 1000) / 1000.0).append('|');
        for (int i = 0; i < k.fx.length; i++) { if (i > 0) b.append(','); b.append(Math.round(k.fx[i] * 1000)).append(',').append(Math.round(k.fy[i] * 1000)); }
        return b.toString();
    }

    public static Key parseKey(String s) {
        int bar = s.indexOf('|');
        String[] h = s.substring(0, bar).split(",");
        Key k = new Key();
        k.id = Integer.parseInt(h[0]); k.x = Double.parseDouble(h[1]); k.y = Double.parseDouble(h[2]); k.th = Double.parseDouble(h[3]); k.score = Double.parseDouble(h[4]);
        String body = s.substring(bar + 1);
        String[] v = body.length() == 0 ? new String[0] : body.split(",");
        int n = v.length / 2;
        k.fx = new float[n]; k.fy = new float[n];
        for (int i = 0; i < n; i++) { k.fx[i] = Integer.parseInt(v[i * 2]) / 1000f; k.fy[i] = Integer.parseInt(v[i * 2 + 1]) / 1000f; }
        return k;
    }

    /** Obnovi klice (nacteni verze mapy) a mapu z nich; grid = naucena mapa ulozena vedle (prubezne mapovani bez klicu). */
    public void restore(List<Key> ks, NavMap grid) {
        keys.clear(); keys.addAll(ks);
        keySeq = 0; for (Key k : ks) keySeq = Math.max(keySeq, k.id);
        rebuild();
        if (grid != null) for (int j = 0; j < grid.h; j++) for (int i = 0; i < grid.w; i++) {
            byte v = grid.c[j * grid.w + i];
            if (v != NavMap.WALL && v != NavMap.FREE) continue;
            int gx = cell(grid.cx(i)), gy = cell(grid.cy(j));
            if (gx < 1 || gy < 1 || gx >= N - 1 || gy >= N - 1 || lo[gy * N + gx] != 0) continue;
            lo[gy * N + gx] = (short) (v == NavMap.WALL ? 300 : -150);
            grow(gx, gy);
        }
        mapSeq++;
    }

    private void addKey(int n, double score) {
        Key k = new Key();
        k.id = ++keySeq; k.x = px; k.y = py; k.th = pth; k.score = score;
        k.fx = new float[n]; k.fy = new float[n];
        System.arraycopy(fx, 0, k.fx, 0, n); System.arraycopy(fy, 0, k.fy, 0, n);
        keys.add(k);
        if (keys.size() > maxKeys) keys.remove(0);
    }

    // ------------------------------------------------------------ zpracovani skenu

    // ---- fuze s vizualni odometrii (kamera): pohyb mezi skeny jako odhad misto "jako minule"
    public boolean fuse = true;
    public double fuseJumpW = 0.6;            // penalizace odchylky od odhadu z odometrie [shoda / m] (chodba: lidar podel ni nic nerozlisi)
    public long fused;                        // kolik skenu melo odometrii

    /** Vraci true, kdyz byl sken prijat. */
    public boolean process(int[] mm, double compass, double gyroDelta, double dt) { return process(mm, compass, gyroDelta, dt, null); }

    /** odo = pohyb robota od minuleho skenu z vizualni odometrie {vpred m, vpravo m, otoceni st (+ po smeru hodin)} nebo null. */
    public boolean process(int[] mm, double compass, double gyroDelta, double dt, double[] odo) {
        if (!fuse) odo = null;
        int n = points(mm);
        scans++;
        if (n < 30) { rejected++; lost++; return false; }
        if (regionSearch) return regionStep(n, compass);
        if (first && prior != null) setPose(homeX, homeY, Double.isNaN(compass) ? 0 : compass, true);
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
        if (odo != null) {                                   // pohyb z kamery: posun v souradnicich robota, otoceni z gyra (kdyz je kalibrovane) nebo z kamery
            if (!(gyro && gyroScale != 0)) eth = wrap(pth + odo[2]);
            double tm = Math.toRadians(pth + angDiff(eth, pth) / 2), sm = Math.sin(tm), cm = Math.cos(tm);
            ex = px + odo[0] * sm + odo[1] * cm; ey = py + odo[0] * cm - odo[1] * sm;
            fused++;
        }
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
        if (initSearch) {                                   // start v pripravene mape: kurz neznamy, poloha +-0,6 m
            ex = px; ey = py; eth = pth; prior = Double.NaN; thR = initHalf; ths = initHalf > 60 ? 3 : initHalf > 15 ? 2 : 1; tR = initRange; ts = initRange > 0.3 ? 0.10 : 0.05; reloc = false;
        } else if (reloc) { thR = gyroScale != 0 ? 15 : 45; tR = 1.0; ts = 0.10; ths = 3; }
        else { thR = gyroScale != 0 ? Math.max(2, thRange * 0.4) : thRange; tR = tRange; ts = tStep; ths = gyroScale != 0 ? Math.max(0.5, thStep / 2) : thStep; }
        predX = ex; predY = ey; predTh = eth; gyroPrior = gyro && gyroScale != 0 && !reloc;
        double jw0 = jumpW;
        if (odo != null && !initSearch && !reloc) jumpW = Math.max(jumpW, fuseJumpW);     // drzet se odhadu z kamery tam, kde lidar nerozlisi
        buildField(n, ex, ey, tR);
        double[] best = coarse(n, ex, ey, eth, thR, ths, tR, ts, prior);
        best = refine(n, best[0], best[1], best[2], ts / 2, ths / 2, prior);
        jumpW = jw0;
        double score = best[3];
        lastScore = score;
        boolean young = accepted < 5 && this.prior == null;          // s pripravenou mapou se nic neprijima "na duveru"
        boolean ok = score >= (initSearch ? Math.max(acceptMin * 1.15, initMin) : acceptMin * (reloc ? 1.15 : 1)) || young;
        if (initSearch && ok) {                            // kontrola proti mape: spatna mistnost podobneho tvaru
            lastCheck = check(n, best[0], best[1], best[2]);
            if (lastCheck[0] < checkIn || lastCheck[1] > checkViol) ok = false;
        }
        if (initSearch && ok) {                            // nejednoznacnost (soumerne mistnosti): druhe nejlepsi misto jinde
            double alt = altBest(n, ex, ey, eth, thR, ths, tR, ts, best[0], best[1], best[2]);
            initAmbig = alt > score * 0.93;
            if (initAmbig && !Double.isNaN(compass) && initHalf > 40) { pth = compass; initHalf = 35; }   // kompas rozhodne: dal hledat jen kolem nej
            if (initAmbig) ok = false;
        }
        if (initSearch) {
            if (ok) { initSearch = false; vx = vy = vth = 0; px = best[0]; py = best[1]; pth = wrap(best[2]); }
            else {
                initTries++; rejected++; lost++; setPts(n);
                if (initTries >= 12 && this.prior != null && !initAmbig) {          // u startu robot neni: hledat v cele pripravene mape (vsechny smery)
                    findIn(null); headingInfo = "u startu robot není – hledám ho v celé mapě domu"; return false;
                } headingInfo = !initAmbig && score >= Math.max(acceptMin * 1.15, initMin) ? String.format(java.util.Locale.US, "u startu robot není (sedí jen %.0f %% bodů, %.0f %% paprsků skrz zeď) – vyber místnost, kde stojí", lastCheck[0] * 100, lastCheck[1] * 100) : initAmbig ? "poloha nejednoznačná (podobná místa) – zadej směr startu nebo popojeď" : "hledám polohu v připravené mapě (" + initTries + ")"; return false;
            }
        }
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
            if ((mapMode != LOC || keyReq) && !fast && (good || young)) {
                double mv = Math.hypot(px - insX, py - insY), tn = Math.abs(angDiff(pth, insTh));
                boolean doIns;
                if (keyReq) doIns = true;                                  // jednorazovy sken na pokyn (i pri lokalizaci)
                else if (mapMode == LOC) doIns = false;
                else if (keyMode == KEY_MANUAL) doIns = keys.isEmpty() && this.prior == null;
                else if (keyMode == KEY_AUTO) doIns = mv > keyMove || tn > keyTurn || keys.isEmpty();
                else doIns = mv > insMove || tn > insTurn || accepted % 10 == 0;
                if (doIns) {
                    insert(n, px, py, pth);
                    if (keyMode != KEY_CONT || keyReq) { addKey(n, score); keyReq = false; }
                }
            }
            float[] last = traj.get(traj.size() - 1);
            if (Math.hypot(px - last[0], py - last[1]) > 0.1) { traj.add(new float[] { (float) px, (float) py }); if (traj.size() > 5000) traj.remove(0); }
        } else {
            rejected++;
            lost++;
            // poloha z odhadu (gyroskop + kamera / tlumeny posledni pohyb), mapa se nemeni
            if (odo != null) { px = ex; py = ey; } else { px = ex - vx * 0.3; py = ey - vy * 0.3; }
            pth = eth;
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
        int step = Math.max(1, (n + 179) / 180), k = 0;           // celý sken (dřív n / 180 useklo konec skenu, když bodů bylo 181-359)
        double t = Math.toRadians(pth), s = Math.sin(t), c = Math.cos(t);
        for (int i = 0; i < n && k + 1 < pts.length; i += step) {
            pts[k++] = (float) (px + fx[i] * s + fy[i] * c);
            pts[k++] = (float) (py + fx[i] * c - fy[i] * s);
        }
        lastPts = pts;
    }

    // ------------------------------------------------------------ hledani robota v mistnosti / cele mape

    /**
     * Globalni hledani: kandidati = volna mista (pripravena mapa nebo naucena) v mistnosti / mape po kroku 0,15-0,3 m,
     * kurzy po 5-6 st; 10 nejlepsich se dopresni, vyhraje nejlepsi, kdyz neni jine podobne dobre misto (nejednoznacnost).
     */
    private boolean regionStep(int n, double compass) {
        double[] bb;
        if (searchPoly != null && searchPoly.length >= 6) {
            bb = new double[] { 1e9, 1e9, -1e9, -1e9 };
            for (int i = 0; i + 1 < searchPoly.length; i += 2) { bb[0] = Math.min(bb[0], searchPoly[i]); bb[1] = Math.min(bb[1], searchPoly[i + 1]); bb[2] = Math.max(bb[2], searchPoly[i]); bb[3] = Math.max(bb[3], searchPoly[i + 1]); }
        } else bb = boundsM();
        regionTries++;
        rejected++; lost++;
        if (bb == null) { headingInfo = "není mapa, ve které hledat"; setPts(n); return false; }
        double maxR = 0;
        for (int i = 0; i < n; i++) maxR = Math.max(maxR, Math.hypot(fx[i], fy[i]));
        maxR = Math.min(maxR, 9);
        buildFieldRect(bb[0] - maxR - 0.3, bb[1] - maxR - 0.3, bb[2] + maxR + 0.3, bb[3] + maxR + 0.3);
        double area = (bb[2] - bb[0]) * (bb[3] - bb[1]);
        double step = Math.max(0.15, Math.sqrt(area / 1500)), as = area > 40 ? 6 : 5;
        int stride = Math.max(1, n / 60);
        gyroPrior = false;
        final int K = 10;
        double[][] top = new double[K][];
        for (double y = bb[1] + step / 2; y < bb[3]; y += step)
            for (double x = bb[0] + step / 2; x < bb[2]; x += step) {
                if (searchPoly != null && searchPoly.length >= 6 && !NavMap.inPoly(searchPoly, x, y)) continue;
                if (!freeAt(x, y)) continue;
                for (double th = 0; th < 360; th += as) {
                    double sc = score(n, x, y, th, stride);
                    // nejhorsi z top K nahradit (a nedrzet dva temer stejne kandidaty)
                    int worst = -1, near = -1;
                    for (int k = 0; k < K; k++) {
                        if (top[k] == null) { if (worst < 0 || top[worst] != null) worst = k; continue; }
                        if (Math.hypot(top[k][0] - x, top[k][1] - y) < 0.35 && Math.abs(angDiff(top[k][2], th)) < 15) near = k;
                        if (worst < 0 || top[worst] != null && top[k][3] < top[worst][3]) worst = k;
                    }
                    if (near >= 0) { if (sc > top[near][3]) top[near] = new double[] { x, y, th, sc }; continue; }
                    if (top[worst] == null || sc > top[worst][3]) top[worst] = new double[] { x, y, th, sc };
                }
            }
        double[] best = null, second = null;
        for (int k = 0; k < K; k++) {
            if (top[k] == null) continue;
            predX = top[k][0]; predY = top[k][1]; predTh = top[k][2];
            double[] r = refine(n, top[k][0], top[k][1], top[k][2], step / 2, as / 2, Double.NaN);
            double[] ck = check(n, r[0], r[1], r[2]);
            r[3] = r[3] * (0.5 + 0.5 * ck[0]) * (1 - ck[1]);          // poradi: shoda x presne body x bez paprsku skrz zed
            if (ck[0] < regionIn || ck[1] > checkViol) r[3] *= 0.5;
            if (best == null || r[3] > best[3]) { if (best != null && far(best, r)) second = best; best = r; }
            else if (far(best, r) && (second == null || r[3] > second[3])) second = r;
        }
        if (best == null) { headingInfo = "v zadané oblasti není volné místo"; setPts(n); return false; }
        regionScore = best[3];
        lastScore = best[3];
        boolean amb = second != null && second[3] > best[3] * 0.93;
        if (amb && !Double.isNaN(compass) && Math.abs(angDiff(compass, best[2])) > 35 && Math.abs(angDiff(compass, second[2])) <= 35) { double[] t = best; best = second; second = t; amb = false; }
        else if (amb && !Double.isNaN(compass) && Math.abs(angDiff(compass, best[2])) <= 35 && Math.abs(angDiff(compass, second[2])) > 35) amb = false;
        initAmbig = amb;
        lastCheck = check(n, best[0], best[1], best[2]);
        if (best[3] < acceptMin * 1.15 || amb || lastCheck[0] < regionIn || lastCheck[1] > checkViol) {
            headingInfo = amb ? String.format(java.util.Locale.US, "robot nalezen na 2 podobných místech (shoda %.2f / %.2f) – otoč ho nebo zadej polohu ručně", best[3], second[3])
                    : String.format(java.util.Locale.US, "robota jsem v oblasti nenašel (nejlepší shoda %.2f) – zkus jinou místnost nebo ruční polohu", best[3]);
            setPts(n);
            return false;
        }
        px = best[0]; py = best[1]; pth = wrap(best[2]);
        regionSearch = false; initSearch = false; lost = 0; vx = vy = vth = 0; insX = 1e9;
        rejected--; lost = 0; accepted++;
        traj.add(new float[] { (float) px, (float) py });
        headingInfo = String.format(java.util.Locale.US, "robot nalezen (shoda %.2f)", best[3]);
        setPts(n);
        return true;
    }

    private boolean wallCell(int gx, int gy) {
        if (gx < 0 || gy < 0 || gx >= N || gy >= N) return false;
        int o = gy * N + gx;
        return lo[o] > 60 || prior != null && prior[o] == NavMap.WALL;
    }

    /**
     * Kontrola nalezene polohy proti mape: {podil bodu do 0,12 m od steny, podil paprsku, ktere by prosly stenou}.
     * Spatna mistnost podobneho tvaru ma malo presnych bodu nebo paprsky "skrz zdi".
     */
    public double[] check(int n, double x, double y, double th) {
        double t = Math.toRadians(th), s = Math.sin(t), c = Math.cos(t);
        int in = 0, viol = 0, m = 0, r = (int) Math.ceil(0.12 / res);
        int step = Math.max(1, n / 90);
        for (int i = 0; i < n; i += step) {
            double wx = x + fx[i] * s + fy[i] * c, wy = y + fx[i] * c - fy[i] * s;
            int ex = cell(wx), ey = cell(wy);
            m++;
            boolean near = false;
            for (int dy = -r; dy <= r && !near; dy++) for (int dx = -r; dx <= r; dx++) if (wallCell(ex + dx, ey + dy)) { near = true; break; }
            if (near) in++;
            double L = Math.hypot(wx - x, wy - y);
            int k = (int) (L / res) - 4;                                  // paprsek bez poslednich 20 cm
            boolean hit = false;
            for (int q = 2; q < k; q++) {
                double f = q * res / L;
                int gx = cell(x + (wx - x) * f), gy = cell(y + (wy - y) * f);
                if (wallCell(gx, gy) && (prior == null || prior[gy * N + gx] == NavMap.WALL)) { hit = true; break; }
            }
            if (hit) viol++;
        }
        return m == 0 ? new double[] { 0, 1 } : new double[] { in / (double) m, viol / (double) m };
    }

    public double checkIn = 0.75, checkViol = 0.12;          // start u zadaneho bodu: aspon 75 % bodu na stene, nejvys 12 % paprsku skrz zed
    public double regionIn = 0.60;                           // mistnost vybrana uzivatelem: staci 60 % (nabytek mimo model)
    public double[] lastCheck = { 0, 0 };

    private static boolean far(double[] a, double[] b) { return Math.hypot(a[0] - b[0], a[1] - b[1]) > 0.5 || Math.abs(angDiff(a[2], b[2])) > 25; }

    /** Muze tu robot stat? (volno v pripravene nebo naucene mape, ne stena / zakaz) */
    private boolean freeAt(double x, double y) {
        int cx = cell(x), cy = cell(y);
        if (cx < 1 || cy < 1 || cx >= N - 1 || cy >= N - 1) return false;
        int o = cy * N + cx;
        if (lo[o] > 60) return false;
        if (prior != null) { if (prior[o] == NavMap.WALL || fence[o] != 0) return false; if (prior[o] == NavMap.FREE) return true; }
        return lo[o] < -20;
    }

    // ------------------------------------------------------------ pole pravdepodobnosti

    /** Pole pravdepodobnosti pro obdelnik v m (globalni hledani). */
    private void buildFieldRect(double x0m, double y0m, double x1m, double y1m) {
        double cxm = (x0m + x1m) / 2, cym = (y0m + y1m) / 2;
        fieldRect = new double[] { x0m, y0m, x1m, y1m };
        buildField(0, cxm, cym, 0);
        fieldRect = null;
    }

    private double[] fieldRect;

    private void buildField(int n, double ex, double ey, double tR) {
        double maxR = 0;
        for (int i = 0; i < n; i++) maxR = Math.max(maxR, Math.hypot(fx[i], fy[i]));
        double half = Math.min(maxR + tR + 0.4, 14);
        int x0 = Math.max(1, cell(ex - half)), y0 = Math.max(1, cell(ey - half));
        int x1 = Math.min(N - 2, cell(ex + half)), y1 = Math.min(N - 2, cell(ey + half));
        if (fieldRect != null) { x0 = Math.max(1, cell(fieldRect[0])); y0 = Math.max(1, cell(fieldRect[1])); x1 = Math.min(N - 2, cell(fieldRect[2])); y1 = Math.min(N - 2, cell(fieldRect[3])); }
        fx0 = x0; fy0 = y0; fw = Math.max(1, x1 - x0 + 1); fh = Math.max(1, y1 - y0 + 1);
        int m = fw * fh;
        if (field.length < m) field = new float[m];
        float big = 1e6f;
        for (int y = 0; y < fh; y++) {
            int o = (y0 + y) * N + x0, f = y * fw;
            if (prior != null) for (int x = 0; x < fw; x++) field[f + x] = lo[o + x] > 60 || prior[o + x] == NavMap.WALL ? 0 : big;
            else for (int x = 0; x < fw; x++) field[f + x] = lo[o + x] > 60 ? 0 : big;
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

    /** Nejlepsi shoda mimo okoli nalezeneho mista (> 0,5 m nebo > 25 st) – test nejednoznacnosti pri startu. */
    private double altBest(int n, double ex, double ey, double eth, double thR, double ths, double tR, double ts, double bx, double by, double bth) {
        double best = -1;
        int steps = (int) Math.round(tR / ts), stride = n > 180 ? 2 : 1;
        for (double d = -thR; d <= thR + 1e-9; d += ths) {
            double th = wrap(eth + d);
            boolean farTh = Math.abs(angDiff(th, bth)) > 25;
            for (int ix = -steps; ix <= steps; ix++) for (int iy = -steps; iy <= steps; iy++) {
                double x = ex + ix * ts, y = ey + iy * ts;
                if (!farTh && Math.hypot(x - bx, y - by) < 0.5) continue;
                double sc = score(n, x, y, th, stride);
                if (sc > best) best = sc;
            }
        }
        return best;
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

    private void insert(int n, double x, double y, double th) { insertPts(fx, fy, n, x, y, th); }

    private void insertPts(float[] fx, float[] fy, int n, double x, double y, double th) {
        double t = Math.toRadians(th), s = Math.sin(t), c = Math.cos(t);
        int x0 = cell(x), y0 = cell(y);
        boolean lock = priorLock && priorNear != null;
        for (int i = 0; i < n; i++) {
            int x1 = cell(x + fx[i] * s + fy[i] * c), y1 = cell(y + fx[i] * c - fy[i] * s);
            if (x1 < 1 || y1 < 1 || x1 >= N - 1 || y1 >= N - 1) continue;
            int len = Math.max(Math.abs(x1 - x0), Math.abs(y1 - y0)), q = 0;
            int ddx = Math.abs(x1 - x0), ddy = -Math.abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, err = ddx + ddy;
            int cx = x0, cy = y0;
            while (cx != x1 || cy != y1) {
                if (cx > 0 && cy > 0 && cx < N - 1 && cy < N - 1) {
                    int o = cy * N + cx;
                    // konec paprsku: overenou stenu tesne pred zasahem nemazat (zasah o bunku za ni je sum, ne posun steny)
                    if (!(snap && len - q <= 2 && lo[o] >= snapStrong) && !(lock && priorNear[o] != 0)) {          // u zdi planu nic nemenit (zed je pevna)
                        int v = lo[o] - free;
                        lo[o] = (short) (v < LMIN ? LMIN : v);
                        grow(cx, cy);
                    }
                }
                q++;
                int e2 = 2 * err;
                if (e2 >= ddy) { err += ddy; cx += sx; }
                if (e2 <= ddx) { err += ddx; cy += sy; }
            }
            int o = y1 * N + x1;
            if (lock && priorNear[o] != 0) continue;                 // patri zdi z planu: ta je pevna
            if (snap && lo[o] < snapStrong && len > 0) {             // overena stena do 2 bunek ve smeru paprsku: posilit ji (ne zdvojit)
                int bo = -1, bv = snapStrong - 1;
                double ux = (x1 - x0) / (double) len, uy = (y1 - y0) / (double) len;
                for (int k = -2; k <= 2; k++) {                      // jen podel paprsku: podel steny se body neslucuji
                    if (k == 0) continue;
                    int xx = x1 + (int) Math.round(ux * k), yy = y1 + (int) Math.round(uy * k);
                    if (xx < 1 || yy < 1 || xx >= N - 1 || yy >= N - 1) continue;
                    int oo = yy * N + xx;
                    if (lo[oo] > bv) { bv = lo[oo]; bo = oo; }
                }
                if (bo >= 0) o = bo;
            }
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
        int a0 = Math.min(bx0, pbx0), b0 = Math.min(by0, pby0), a1 = Math.max(bx1, pbx1), b1 = Math.max(by1, pby1);
        if (a1 < a0) return null;
        return new double[] { (a0 - N / 2) * res, (b0 - N / 2) * res, (a1 + 1 - N / 2) * res, (b1 + 1 - N / 2) * res };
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
                        int o = yy * N + xx, l = lo[o];
                        if (l > 100) { v = 2; break; }
                        if (prior != null) {
                            if (prior[o] == NavMap.WALL || fence[o] != 0) { v = 2; break; }
                            if (prior[o] == NavMap.FREE && l <= 100) v = 1;
                        }
                        if (l < -20) v = 1;
                    }
                }
                g[j * w + i] = v;
            }
        }
        return g;
    }
}
