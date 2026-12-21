package cz.maros.phonemodule;

import java.util.ArrayList;
import java.util.List;

/**
 * Nový 2D SLAM pro D800 (STL-27L) v plném rozlišení, strukturovaný jako SLAM v ROS2, s přepínáním režimů:
 *
 *  - HECTOR        – scan-to-map Gauss-Newtonem na occupancy gridu (interpolovaná pravděpodobnost + gradient),
 *                    bez pose-graphu a bez uzavírání smyček (jako hector_slam). Nejlehčí, chce přesný lidar – D800 ano.
 *  - SLAM_TOOLBOX  – korelační scan-matcher (CSM) jako front-end, klíčové snímky v pose-graphu s odometrickými
 *                    hranami, uzavírání smyček porovnáním nového snímku se staršími blízkými snímky (CSM) a
 *                    optimalizace grafu Gauss-Newtonem v SE(2); mapa se přepočítá z opravených pozic (jako slam_toolbox).
 *  - CARTOGRAPHER  – lokální submapy, vkládání CSM, uzavírání smyček přes submapy metodou branch-and-bound a
 *                    stejná optimalizace grafu (jako Google Cartographer, zjednodušeně).
 *
 * Sdílené jádro (grid, CSM, pose-graph) je společné; režim mění jen tok. Čistá Java (host test D800SlamTest).
 * Vstup: jedna otáčka v plném rozlišení – úhly [deg, 0 = vpřed, po směru hodin] a vzdálenosti [m].
 */
public class D800Slam {
    public enum Mode { HECTOR, SLAM_TOOLBOX, CARTOGRAPHER }
    public volatile Mode mode = Mode.SLAM_TOOLBOX;

    // ---- parametry
    public double res = 0.03;                 // velikost buňky [m]
    public int N = 2048;                       // strana gridu [buňky] (2048*0,03 ≈ 61 m)
    public double pHit = 0.7, pMiss = 0.4;     // log-odds update
    public double maxRange = 20.0;             // body dál se berou jen jako "volno" po rozsah
    public double kfDist = 0.3, kfAng = 15;    // nový klíčový snímek po [m] / [deg]
    public double loopRadius = 1.2;            // smyčka jen při skutečném návratu do [m] od starší pózy (ne jen blízký protějšek)
    public int loopMinGap = 15;                // a aspoň tolik snímků zpět (ne sousední)
    public double loopAccept = 0.60;           // nejmenší skóre shody pro přijetí smyčky (0..1)

    // ---- stav
    public double x, y, th;                    // poloha [m], kurz [rad] (0 = osa x vpřed)
    private Grid map;                           // běžná mapa (HECTOR) / přepočítaná z grafu (ostatní)
    private boolean first = true;
    public long scans = 0, keyframes = 0, loops = 0;

    private final List<Node> graph = new ArrayList<Node>();        // klíčové snímky (pose-graph)
    private final List<Edge> edges = new ArrayList<Edge>();
    private final List<Submap> submaps = new ArrayList<Submap>();  // Cartographer

    public D800Slam() { reset(); }
    public synchronized void reset() {
        map = new Grid(N, res); x = y = th = 0; first = true; scans = keyframes = loops = 0;
        graph.clear(); edges.clear(); submaps.clear();
    }

    // ------------------------------------------------------------ occupancy grid (log-odds)
    static final class Grid {
        final int n; final double res; final float[] lo;        // log-odds, 0 = neznámo
        Grid(int n, double res) { this.n = n; this.res = res; lo = new float[n * n]; }
        int cx(double wx) { return (int) Math.floor(wx / res) + n / 2; }
        int cy(double wy) { return (int) Math.floor(wy / res) + n / 2; }
        boolean in(int cx, int cy) { return cx >= 0 && cy >= 0 && cx < n && cy < n; }
        /** Pravděpodobnost obsazení 0..1 (0,5 = neznámo). */
        float prob(int cx, int cy) { if (!in(cx, cy)) return 0.5f; float l = lo[cy * n + cx]; return (float) (1.0 - 1.0 / (1.0 + Math.exp(l))); }
        void bump(int cx, int cy, double d) { if (!in(cx, cy)) return; int i = cy * n + cx; double v = lo[i] + d; if (v > 8) v = 8; if (v < -8) v = -8; lo[i] = (float) v; }
        /** Bilineární pravděpodobnost ve světových souřadnicích + gradient [dP/dx, dP/dy] (pro Hector). */
        void probGrad(double wx, double wy, double[] out) {
            double gx = wx / res + n / 2.0 - 0.5, gy = wy / res + n / 2.0 - 0.5;
            int x0 = (int) Math.floor(gx), y0 = (int) Math.floor(gy);
            double fx = gx - x0, fy = gy - y0;
            float p00 = probC(x0, y0), p10 = probC(x0 + 1, y0), p01 = probC(x0, y0 + 1), p11 = probC(x0 + 1, y0 + 1);
            double top = p00 * (1 - fx) + p10 * fx, bot = p01 * (1 - fx) + p11 * fx;
            out[0] = top * (1 - fy) + bot * fy;                                   // P
            out[1] = ((p10 - p00) * (1 - fy) + (p11 - p01) * fy) / res;           // dP/dx
            out[2] = (bot - top) / res;                                           // dP/dy
        }
        float probC(int cx, int cy) { if (!in(cx, cy)) return 0.5f; float l = lo[cy * n + cx]; return (float) (1.0 - 1.0 / (1.0 + Math.exp(l))); }
    }

    /** Vloží otáčku do gridu z pozice (px,py,pth): paprsky volno, konec obsazeno. */
    private void insert(Grid g, double px, double py, double pth, float[] ang, float[] dist, int n) {
        double lh = Math.log(pHit / (1 - pHit)), lm = Math.log(pMiss / (1 - pMiss));
        int c0x = g.cx(px), c0y = g.cy(py);
        for (int i = 0; i < n; i++) {
            double d = dist[i]; if (d <= 0) continue;
            boolean hit = d <= maxRange;
            double dd = hit ? d : maxRange;
            double a = Math.toRadians(ang[i]);                                    // 0 = vpřed, po směru hodin
            double wx = px + dd * Math.cos(pth - a), wy = py + dd * Math.sin(pth - a);
            int c1x = g.cx(wx), c1y = g.cy(wy);
            ray(g, c0x, c0y, c1x, c1y, lm);                                       // volno podél
            if (hit) g.bump(c1x, c1y, lh);                                        // obsazeno na konci
        }
    }
    private void ray(Grid g, int x0, int y0, int x1, int y1, double lm) {
        int dx = Math.abs(x1 - x0), dy = Math.abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, err = dx - dy;
        int cx = x0, cy = y0, guard = 0;
        while ((cx != x1 || cy != y1) && guard++ < 4096) { g.bump(cx, cy, lm * 0.5); int e2 = 2 * err; if (e2 > -dy) { err -= dy; cx += sx; } if (e2 < dx) { err += dx; cy += sy; } }
    }

    // ------------------------------------------------------------ bodové mračno -> souřadnice senzoru
    /** Předpočítá body otáčky do lokálních (x vpřed, y vlevo) [m] pro matching; vrací počet. */
    private int toLocal(float[] ang, float[] dist, int n, double[] lx, double[] ly) {
        int m = 0;
        for (int i = 0; i < n; i++) {
            double d = dist[i]; if (d <= 0.05 || d > maxRange) continue;
            double a = Math.toRadians(ang[i]);
            lx[m] = d * Math.cos(a); ly[m] = -d * Math.sin(a);                     // po směru hodin -> y vlevo = -sin
            m++;
        }
        return m;
    }

    // ------------------------------------------------------------ korelační scan-matcher (CSM, multi-rozlišení)
    /** Hledá pózu maximalizující součet pravděpodobnosti obsazení v bodech. Vrací skóre 0..1 (průměr P), out = {x,y,th}. */
    private double csm(Grid g, double[] lx, double[] ly, int m, double px, double py, double pth,
                       double linWin, double linStep, double angWin, double angStep, double[] out) {
        return csm(g, lx, ly, m, px, py, pth, linWin, linStep, angWin, angStep, 0, 0, out);
    }
    /**
     * Korelační scan-matcher s měkkým priorem: skóre = součet obsazenosti − pw·posun² − paw·otočení² od (px,py,pth).
     * Prior drží odhad u predikce z odometrie (jinak CSM "klouže" podél stěny rovnoběžné s jízdou – aperturní problém).
     * Pro hledání smyček se pw=paw=0 (hledáme i daleko). Vrací průměrné skóre obsazenosti 0..1 nejlepší pózy.
     */
    private double csm(Grid g, double[] lx, double[] ly, int m, double px, double py, double pth,
                       double linWin, double linStep, double angWin, double angStep, double pw, double paw, double[] out) {
        double bestJ = -1e18, bestOcc = 0; double bx = px, by = py, bth = pth;
        for (double dth = -angWin; dth <= angWin + 1e-9; dth += angStep) {
            double c = Math.cos(pth + dth), s = Math.sin(pth + dth);
            for (double dx = -linWin; dx <= linWin + 1e-9; dx += linStep) {
                for (double dy = -linWin; dy <= linWin + 1e-9; dy += linStep) {
                    double ox = px + dx, oy = py + dy, sum = 0;
                    for (int i = 0; i < m; i++) {
                        double wx = ox + lx[i] * c - ly[i] * s, wy = oy + lx[i] * s + ly[i] * c;
                        sum += g.probC(g.cx(wx), g.cy(wy));
                    }
                    double j = sum - pw * (dx * dx + dy * dy) - paw * dth * dth;
                    if (j > bestJ) { bestJ = j; bestOcc = sum; bx = ox; by = oy; bth = pth + dth; }
                }
            }
        }
        out[0] = bx; out[1] = by; out[2] = bth;
        return m > 0 ? bestOcc / m : 0;
    }
    /** Průměrná pravděpodobnost obsazení v bodech otáčky z dané pózy (0..1): míra shody skenu s mapou. */
    private double scoreAt(Grid g, double[] lx, double[] ly, int m, double px, double py, double pth) {
        double c = Math.cos(pth), s = Math.sin(pth), sum = 0;
        for (int i = 0; i < m; i++) { double wx = px + lx[i] * c - ly[i] * s, wy = py + lx[i] * s + ly[i] * c; sum += g.probC(g.cx(wx), g.cy(wy)); }
        return m > 0 ? sum / m : 0;
    }

    // ------------------------------------------------------------ Hector: Gauss-Newton scan-to-map
    private void hectorMatch(Grid g, double[] lx, double[] ly, int m, double[] pose) {
        double[] pg = new double[3];
        for (int iter = 0; iter < 6; iter++) {
            double c = Math.cos(pose[2]), s = Math.sin(pose[2]);
            double h00 = 0, h01 = 0, h02 = 0, h11 = 0, h12 = 0, h22 = 0, g0 = 0, g1 = 0, g2 = 0;
            for (int i = 0; i < m; i++) {
                double wx = pose[0] + lx[i] * c - ly[i] * s, wy = pose[1] + lx[i] * s + ly[i] * c;
                g.probGrad(wx, wy, pg);
                double e = 1.0 - pg[0];                                            // chceme obsazeno (P=1)
                double dPx = pg[1], dPy = pg[2];
                double dRot = dPx * (-lx[i] * s - ly[i] * c) + dPy * (lx[i] * c - ly[i] * s);   // dP/dθ
                double j0 = dPx, j1 = dPy, j2 = dRot;
                h00 += j0 * j0; h01 += j0 * j1; h02 += j0 * j2; h11 += j1 * j1; h12 += j1 * j2; h22 += j2 * j2;
                g0 += j0 * e; g1 += j1 * e; g2 += j2 * e;
            }
            double[] d = solve3(h00, h01, h02, h11, h12, h22, g0, g1, g2);
            if (d == null) break;
            pose[0] += d[0]; pose[1] += d[1]; pose[2] += d[2];
            if (Math.abs(d[0]) + Math.abs(d[1]) + Math.abs(d[2]) < 1e-4) break;
        }
    }
    /** Řeší symetrickou 3x3 soustavu (H + tlumení) d = g. */
    private double[] solve3(double a, double b, double c, double d, double e, double f, double g0, double g1, double g2) {
        double lam = 1e-3 * (a + d + f) + 1e-9;
        a += lam; d += lam; f += lam;
        double m00 = a, m01 = b, m02 = c, m11 = d, m12 = e, m22 = f;
        double det = m00 * (m11 * m22 - m12 * m12) - m01 * (m01 * m22 - m12 * m02) + m02 * (m01 * m12 - m11 * m02);
        if (Math.abs(det) < 1e-12) return null;
        double i00 = (m11 * m22 - m12 * m12) / det, i01 = (m02 * m12 - m01 * m22) / det, i02 = (m01 * m12 - m02 * m11) / det;
        double i11 = (m00 * m22 - m02 * m02) / det, i12 = (m02 * m01 - m00 * m12) / det, i22 = (m00 * m11 - m01 * m01) / det;
        return new double[] { i00 * g0 + i01 * g1 + i02 * g2, i01 * g0 + i11 * g1 + i12 * g2, i02 * g0 + i12 * g1 + i22 * g2 };
    }

    // ------------------------------------------------------------ pose-graph (SE(2)) + optimalizace
    static final class Node { double x, y, th; float[] ang, dist; int n; Node(double x, double y, double th, float[] a, float[] d, int n) { this.x = x; this.y = y; this.th = th; ang = a; dist = d; this.n = n; } }
    static final class Edge { int a, b; double dx, dy, dth; double w; Edge(int a, int b, double dx, double dy, double dth, double w) { this.a = a; this.b = b; this.dx = dx; this.dy = dy; this.dth = dth; this.w = w; } }

    static double wrap(double a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }

    /** Relativní póza b vůči a (v rámu a). */
    static double[] rel(Node a, Node b) {
        double c = Math.cos(a.th), s = Math.sin(a.th), dx = b.x - a.x, dy = b.y - a.y;
        return new double[] { c * dx + s * dy, -s * dx + c * dy, wrap(b.th - a.th) };
    }

    /** Gauss-Newton optimalizace pose-graphu (uzel 0 fixní). Husté normální rovnice (desítky uzlů). */
    private void optimize(int iters) {
        int nn = graph.size(); if (nn < 3) return;
        int dim = nn * 3;
        for (int it = 0; it < iters; it++) {
            double[][] H = new double[dim][dim]; double[] bb = new double[dim];
            for (Edge e : edges) {
                Node na = graph.get(e.a), nb = graph.get(e.b);
                double[] r = rel(na, nb);
                double ex = r[0] - e.dx, ey = r[1] - e.dy, eth = wrap(r[2] - e.dth);
                double c = Math.cos(na.th), s = Math.sin(na.th);
                double ddx = nb.x - na.x, ddy = nb.y - na.y;
                // Jakobián vůči a (x,y,th) a b (x,y,th)
                double[][] Ja = { { -c, -s, -s * ddx + c * ddy }, { s, -c, -c * ddx - s * ddy }, { 0, 0, -1 } };
                double[][] Jb = { { c, s, 0 }, { -s, c, 0 }, { 0, 0, 1 } };
                double[] err = { ex, ey, eth };
                int ia = e.a * 3, ib = e.b * 3;
                acc(H, bb, Ja, Ja, err, e.w, ia, ia); acc(H, bb, Jb, Jb, err, e.w, ib, ib);
                acc(H, bb, Ja, Jb, err, e.w, ia, ib); acc(H, bb, Jb, Ja, err, e.w, ib, ia);
            }
            for (int k = 0; k < 3; k++) { H[k][k] += 1e6; }                        // fix uzlu 0
            for (int k = 0; k < dim; k++) H[k][k] += 1e-6;
            double[] dx = solveDense(H, bb);
            if (dx == null) return;
            double norm = 0;
            for (int i = 0; i < nn; i++) { Node nd = graph.get(i); nd.x -= dx[i * 3]; nd.y -= dx[i * 3 + 1]; nd.th = wrap(nd.th - dx[i * 3 + 2]); norm += Math.abs(dx[i * 3]) + Math.abs(dx[i * 3 + 1]); }
            if (norm < 1e-4) break;
        }
    }
    /** Součet vážených čtverců reziduí hran (konzistence grafu). */
    private double edgeCost() {
        double cst = 0;
        for (Edge e : edges) { double[] r = rel(graph.get(e.a), graph.get(e.b)); double ex = r[0] - e.dx, ey = r[1] - e.dy, et = wrap(r[2] - e.dth); cst += e.w * (ex * ex + ey * ey + et * et); }
        return cst;
    }
    /** Optimalizace s pojistkou: když by zvětšila chybu grafu (špatná smyčková vazba), vrátí pózy zpět. */
    private void optimizeGuarded(int iters) {
        int nn = graph.size(); if (nn < 3) return;
        double[] save = new double[nn * 3];
        for (int i = 0; i < nn; i++) { Node nd = graph.get(i); save[i * 3] = nd.x; save[i * 3 + 1] = nd.y; save[i * 3 + 2] = nd.th; }
        double c0 = edgeCost();
        optimize(iters);
        if (edgeCost() > c0 + 1e-9) for (int i = 0; i < nn; i++) { Node nd = graph.get(i); nd.x = save[i * 3]; nd.y = save[i * 3 + 1]; nd.th = save[i * 3 + 2]; }
    }
    private void acc(double[][] H, double[] bb, double[][] Ji, double[][] Jj, double[] err, double w, int oi, int oj) {
        for (int r = 0; r < 3; r++) for (int cc = 0; cc < 3; cc++) {
            double v = 0; for (int k = 0; k < 3; k++) v += Ji[k][r] * Jj[k][cc];
            H[oi + r][oj + cc] += w * v;
        }
        if (oi == oj) for (int r = 0; r < 3; r++) { double v = 0; for (int k = 0; k < 3; k++) v += Ji[k][r] * err[k]; bb[oi + r] += w * v; }
    }
    /** Gaussova eliminace husté SPD soustavy. */
    private double[] solveDense(double[][] A, double[] b) {
        int n = b.length; double[][] M = new double[n][n + 1];
        for (int i = 0; i < n; i++) { System.arraycopy(A[i], 0, M[i], 0, n); M[i][n] = b[i]; }
        for (int col = 0; col < n; col++) {
            int piv = col; for (int r = col + 1; r < n; r++) if (Math.abs(M[r][col]) > Math.abs(M[piv][col])) piv = r;
            if (Math.abs(M[piv][col]) < 1e-12) return null;
            double[] t = M[col]; M[col] = M[piv]; M[piv] = t;
            for (int r = 0; r < n; r++) { if (r == col) continue; double f = M[r][col] / M[col][col]; for (int c = col; c <= n; c++) M[r][c] -= f * M[col][c]; }
        }
        double[] xo = new double[n]; for (int i = 0; i < n; i++) xo[i] = M[i][n] / M[i][i]; return xo;
    }

    // ------------------------------------------------------------ Cartographer: submapy + branch-and-bound
    static final class Submap { Grid g; double ox, oy, oth; int node0; int scans; Submap(int n, double res) { g = new Grid(n, res); } }

    /** Branch-and-bound skóre shody mračna vůči submapě kolem priorní pózy (hrubé -> jemné). */
    private double bnb(Grid g, double[] lx, double[] ly, int m, double px, double py, double pth, double[] out) {
        // praktická náhrada plného BnB: hrubě-jemné korelační prohledání vč. plného úhlového rozsahu
        csm(g, lx, ly, m, px, py, pth, 0, 0.1, Math.PI, Math.toRadians(4), 0, 0, out);           // plný úhlový sweep
        csm(g, lx, ly, m, out[0], out[1], out[2], 0.8, 0.1, Math.toRadians(8), Math.toRadians(1), 0, 0, out);
        csm(g, lx, ly, m, out[0], out[1], out[2], 0.12, 0.03, Math.toRadians(2), Math.toRadians(0.5), 0, 0, out);
        return csm(g, lx, ly, m, out[0], out[1], out[2], 0.03, 0.01, Math.toRadians(1), Math.toRadians(0.3), 0, 0, out);
    }

    // ------------------------------------------------------------ hlavní vstup
    private final double[] lx = new double[D800Link.MAXPTS], ly = new double[D800Link.MAXPTS];
    private double lastKfX, lastKfY, lastKfTh;

    /** Bez odometrie (jen scan-matching s priorem poslední pózy). */
    public void process(float[] ang, float[] dist, int n, double dt) { process(ang, dist, n, 0, 0, 0, dt); }

    /**
     * Jedna otáčka + odometrie podvozku od minulé otáčky (robotí rám: vpřed [m], vlevo [m], otočení [deg]).
     * Jako ROS2 SLAM: odometrie dá predikci pózy, scan-matching ji dopřesní (malé okno = bez aliasingu v symetrii).
     */
    public synchronized void process(float[] ang, float[] dist, int n, double odF, double odL, double odDthDeg, double dt) {
        int m = toLocal(ang, dist, n, lx, ly);
        if (m < 20) return;
        scans++;
        if (first) {
            first = false; x = y = th = 0;
            insert(map, x, y, th, ang, dist, n);
            if (mode != Mode.HECTOR) addKeyframe(ang, dist, n);
            return;
        }
        // predikce z odometrie (robotí rám -> svět)
        double c0 = Math.cos(th), s0 = Math.sin(th);
        double predX = x + odF * c0 - odL * s0, predY = y + odF * s0 + odL * c0, predTh = th + Math.toRadians(odDthDeg);
        boolean haveOdom = Math.abs(odF) + Math.abs(odL) + Math.abs(odDthDeg) > 1e-9;
        double lin = haveOdom ? 0.12 : 0.30, linS = haveOdom ? 0.02 : 0.06, aw = Math.toRadians(haveOdom ? 4 : 12), as = Math.toRadians(haveOdom ? 0.5 : 2);
        double[] pose = { predX, predY, predTh };
        double pw = 2.0 * m, paw = 8.0 * m;                                                      // měkký prior z odometrie
        if (mode == Mode.HECTOR) {
            csm(map, lx, ly, m, predX, predY, predTh, lin, linS, aw, as, pw, paw, pose);         // robustní korelační srovnání s priorem
            csm(map, lx, ly, m, pose[0], pose[1], pose[2], 0.03, 0.01, Math.toRadians(1), Math.toRadians(0.3), pw, paw, pose);
            double sc = scoreAt(map, lx, ly, m, pose[0], pose[1], pose[2]);                      // GN doladění jen když zlepší a je malé (nesmí uškodit)
            double[] gp = { pose[0], pose[1], pose[2] }; hectorMatch(map, lx, ly, m, gp);
            boolean small = Math.hypot(gp[0] - pose[0], gp[1] - pose[1]) < 0.04 && Math.abs(Math.toDegrees(wrap(gp[2] - pose[2]))) < 1.5;
            if (small && scoreAt(map, lx, ly, m, gp[0], gp[1], gp[2]) > sc) { pose[0] = gp[0]; pose[1] = gp[1]; pose[2] = gp[2]; }
            x = pose[0]; y = pose[1]; th = pose[2];
            insert(map, x, y, th, ang, dist, n);
            return;
        }
        // SLAM_TOOLBOX / CARTOGRAPHER: CSM front-end kolem predikce s priorem
        csm(map, lx, ly, m, predX, predY, predTh, lin, linS, aw, as, pw, paw, pose);
        csm(map, lx, ly, m, pose[0], pose[1], pose[2], 0.03, 0.01, Math.toRadians(1), Math.toRadians(0.3), pw, paw, pose);
        x = pose[0]; y = pose[1]; th = pose[2];
        insert(map, x, y, th, ang, dist, n);
        double moved = Math.hypot(x - lastKfX, y - lastKfY), turned = Math.abs(Math.toDegrees(wrap(th - lastKfTh)));
        if (moved >= kfDist || turned >= kfAng) {
            addKeyframe(ang, dist, n);
            boolean closed = (mode == Mode.CARTOGRAPHER) ? loopCartographer() : loopToolbox();
            if (closed) { optimizeGuarded(25); rebuildMap(); x = graph.get(graph.size() - 1).x; y = graph.get(graph.size() - 1).y; th = graph.get(graph.size() - 1).th; }
        }
    }

    private void addKeyframe(float[] ang, float[] dist, int n) {
        int idx = graph.size();
        Node nd = new Node(x, y, th, ang.clone(), dist.clone(), n);
        graph.add(nd); keyframes++;
        if (idx > 0) { double[] r = rel(graph.get(idx - 1), nd); edges.add(new Edge(idx - 1, idx, r[0], r[1], r[2], 1.0)); }
        lastKfX = x; lastKfY = y; lastKfTh = th;
    }

    /** slam_toolbox: nový snímek proti lokální mapě kolem starších blízkých snímků (CSM). */
    private boolean loopToolbox() {
        int cur = graph.size() - 1; Node nc = graph.get(cur);
        double[] clx = new double[D800Link.MAXPTS], cly = new double[D800Link.MAXPTS];
        int m = toLocal(nc.ang, nc.dist, nc.n, clx, cly);
        int bestJ = -1; double bestSc = loopAccept + 0.05; double[] bestOut = new double[3];     // jen jedna nejlepší smyčka na snímek (jako slam_toolbox)
        for (int j = 0; j < cur - loopMinGap; j++) {
            Node nj = graph.get(j);
            if (Math.hypot(nc.x - nj.x, nc.y - nj.y) > loopRadius) continue;
            Grid local = localMap(j, 2.5);                                        // mapa v rámu snímku j
            double[] pr = rel(nj, nc), out = new double[3];                       // prior = současná póza v rámu j
            csm(local, clx, cly, m, pr[0], pr[1], pr[2], 0, 0.06, Math.PI, Math.toRadians(4), 0, 0, out);            // plný úhlový sweep (návrat i pod 90°)
            csm(local, clx, cly, m, out[0], out[1], out[2], 0.4, 0.06, Math.toRadians(8), Math.toRadians(1), 0, 0, out);
            double sc = csm(local, clx, cly, m, out[0], out[1], out[2], 0.1, 0.02, Math.toRadians(2), Math.toRadians(0.5), 0, 0, out);
            if (sc > bestSc) { bestSc = sc; bestJ = j; bestOut[0] = out[0]; bestOut[1] = out[1]; bestOut[2] = out[2]; }
        }
        if (bestJ >= 0) { edges.add(new Edge(bestJ, cur, bestOut[0], bestOut[1], bestOut[2], 3.0)); loops++; return true; }
        return false;
    }

    /** Cartographer: nový snímek proti dřívějším submapám (branch-and-bound). */
    private boolean loopCartographer() {
        int cur = graph.size() - 1; Node nc = graph.get(cur);
        double[] clx = new double[D800Link.MAXPTS], cly = new double[D800Link.MAXPTS];
        int m = toLocal(nc.ang, nc.dist, nc.n, clx, cly);
        boolean any = false;
        // submapy ~ každých 20 snímků; porovnáme proti dřívějším (kromě poslední)
        int S = 20;
        for (int base = 0; base + S <= cur - loopMinGap; base += S) {
            int ref = base + S / 2; Node nj = graph.get(ref);
            if (Math.hypot(nc.x - nj.x, nc.y - nj.y) > loopRadius) continue;
            Grid local = submapAround(base, S);                                   // submapa v rámu ref
            double[] pr = rel(nj, nc), out = new double[3];                       // prior = současná póza v rámu ref
            double sc = bnb(local, clx, cly, m, pr[0], pr[1], pr[2], out);
            if (sc >= loopAccept) { edges.add(new Edge(ref, cur, out[0], out[1], out[2], 2.0)); loops++; any = true; }
        }
        return any;
    }

    /** Malá mapa z okolních snímků kolem uzlu j (poloměr r m). */
    private Grid localMap(int j, double r) {
        int nn = Math.max(64, (int) (2 * r / res) + 8); Grid g = new Grid(nn, res);
        for (int k = Math.max(0, j - 5); k <= Math.min(graph.size() - 1, j + 5); k++) {
            Node nd = graph.get(k);
            insertInto(g, nd, graph.get(j));
        }
        return g;
    }
    private Grid submapAround(int base, int S) {
        Grid g = new Grid(256, res); Node ref = graph.get(base + S / 2);
        for (int k = base; k < base + S && k < graph.size(); k++) insertInto(g, graph.get(k), ref);
        return g;
    }
    /** Vloží snímek uzlu nd do gridu g vztaženého k referenci ref (lokální souřadnice). */
    private void insertInto(Grid g, Node nd, Node ref) {
        double[] r = rel(ref, nd);
        insert(g, r[0], r[1], r[2], nd.ang, nd.dist, nd.n);
    }

    /** Přepočítá běžnou mapu z (opravených) pozic klíčových snímků. */
    private void rebuildMap() {
        Grid g = new Grid(N, res);
        for (Node nd : graph) insert(g, nd.x, nd.y, nd.th, nd.ang, nd.dist, nd.n);
        map = g;
    }

    // ---- testovací přístup k pose-graphu (deterministický test optimalizace smyčky)
    public void dbgReset() { graph.clear(); edges.clear(); }
    public void dbgAddNode(double nx, double ny, double nth) { graph.add(new Node(nx, ny, nth, null, null, 0)); }
    public void dbgAddEdge(int a, int b, double dx, double dy, double dth, double w) { edges.add(new Edge(a, b, dx, dy, dth, w)); }
    public void dbgOptimize(int it) { optimize(it); }
    public double[] dbgNode(int i) { Node nd = graph.get(i); return new double[] { nd.x, nd.y, nd.th }; }

    // ---- výstup
    public synchronized double[] pose() { return new double[] { x, y, th }; }
    public synchronized int keyframeCount() { return graph.size(); }
    public Grid mapGrid() { return map; }
}
