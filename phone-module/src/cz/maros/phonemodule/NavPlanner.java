package cz.maros.phonemodule;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Planovani bezpecne trasy na SLAM mape (ciste Java, testovatelne mimo Android).
 * Mrizka: 0 = neznamo, 1 = volno, 2 = prekazka. Prekazky se nafouknou o polomer robota (sem robot nesmi),
 * dalsi bezpecnostni pas zvysuje cenu (trasa drzi odstup od sten), neznamo je pruchozi s vyssi cenou
 * (cil mimo mapu / za hranici prozkoumaneho). A* / Dijkstra po 8 smerech, pak zkraceni trasy po primkach.
 */
public class NavPlanner {

    public final double x0, y0, cs;      // levy dolni roh [m], velikost bunky [m]
    public final int w, h;
    private final byte[] g;
    private final float[] dist;          // vzdalenost k nejblizsi prekazce [m]
    public double radius = 0.25, margin = 0.15, unknownCost = 3;
    public boolean allowUnknown = true;
    public String reason = "";

    public NavPlanner(byte[] grid, double x0, double y0, double cs, int w, int h) {
        this.g = grid; this.x0 = x0; this.y0 = y0; this.cs = cs; this.w = w; this.h = h;
        dist = distanceField();
    }

    // ------------------------------------------------------------ vzdalenost od prekazek (chamfer 3-4)

    private float[] distanceField() {
        int n = w * h;
        float[] d = new float[n];
        float big = 1e9f;
        for (int i = 0; i < n; i++) d[i] = g[i] == 2 ? 0 : big;
        float a = 1f, b = 1.41421f;
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
            int i = y * w + x;
            float v = d[i];
            if (x > 0) v = Math.min(v, d[i - 1] + a);
            if (y > 0) {
                v = Math.min(v, d[i - w] + a);
                if (x > 0) v = Math.min(v, d[i - w - 1] + b);
                if (x < w - 1) v = Math.min(v, d[i - w + 1] + b);
            }
            d[i] = v;
        }
        for (int y = h - 1; y >= 0; y--) for (int x = w - 1; x >= 0; x--) {
            int i = y * w + x;
            float v = d[i];
            if (x < w - 1) v = Math.min(v, d[i + 1] + a);
            if (y < h - 1) {
                v = Math.min(v, d[i + w] + a);
                if (x < w - 1) v = Math.min(v, d[i + w + 1] + b);
                if (x > 0) v = Math.min(v, d[i + w - 1] + b);
            }
            d[i] = v;
        }
        for (int i = 0; i < n; i++) d[i] = d[i] >= big / 2 ? 1e6f : d[i] * (float) cs;
        return d;
    }

    public int cx(double x) { return (int) Math.floor((x - x0) / cs); }
    public int cy(double y) { return (int) Math.floor((y - y0) / cs); }
    public double wx(int c) { return x0 + (c + 0.5) * cs; }
    public double wy(int c) { return y0 + (c + 0.5) * cs; }
    public boolean in(int x, int y) { return x >= 0 && y >= 0 && x < w && y < h; }
    public float clearance(double x, double y) { int a = cx(x), b = cy(y); return in(a, b) ? dist[b * w + a] : 0; }
    public byte cat(int x, int y) { return g[y * w + x]; }

    /** Tolerance mrizky: bunka prekazky muze byt zabrana jen zcasti, skutecne volno je az o pul bunky vetsi (pruchod sirky podvozku). */
    public double slack() { return cs * 0.5; }

    private boolean passable(int i) {
        if (g[i] == 2 || dist[i] + slack() < radius) return false;
        return allowUnknown || g[i] == 1;
    }

    /** Cena vstupu do bunky (bez delky kroku). */
    private float cost(int i) {
        float c = 1;
        if (g[i] == 0) c += (float) (unknownCost - 1);
        float dd = dist[i] - (float) radius;
        if (dd < margin * 2) c += 4f * (1f - dd / (float) (margin * 2));   // blizko steny drazsi
        return c;
    }

    // ------------------------------------------------------------ hledani

    private float[] gs;
    private int[] parent;

    /** Dijkstra / A* ze startu; goal < 0 = bez cile (vsechny dosazitelne bunky do maxCost). */
    private boolean search(int start, int goal, float maxCost) {
        int n = w * h;
        gs = new float[n];
        parent = new int[n];
        Arrays.fill(gs, Float.MAX_VALUE);
        Arrays.fill(parent, -1);
        int gx = goal >= 0 ? goal % w : 0, gy = goal >= 0 ? goal / w : 0;
        Heap open = new Heap(4096);
        gs[start] = 0;
        open.push(start, 0);
        int[] dx = { 1, -1, 0, 0, 1, 1, -1, -1 }, dy = { 0, 0, 1, -1, 1, -1, 1, -1 };
        float[] len = { 1, 1, 1, 1, 1.41421f, 1.41421f, 1.41421f, 1.41421f };
        while (open.size > 0) {
            int cur = open.pop();
            if (cur == goal) return true;
            float gc = gs[cur];
            if (gc > maxCost) break;
            int x = cur % w, y = cur / w;
            for (int k = 0; k < 8; k++) {
                int nx = x + dx[k], ny = y + dy[k];
                if (!in(nx, ny)) continue;
                int ni = ny * w + nx;
                if (!passable(ni) && ni != goal) continue;
                if (k >= 4 && (!passable(y * w + nx) || !passable(ny * w + x))) continue;   // nerezat rohy
                float ng = gc + len[k] * cost(ni);
                if (ng < gs[ni]) {
                    gs[ni] = ng;
                    parent[ni] = cur;
                    float hh = 0;
                    if (goal >= 0) { int ax = Math.abs(nx - gx), ay = Math.abs(ny - gy); hh = Math.max(ax, ay) + 0.41421f * Math.min(ax, ay); }
                    open.push(ni, ng + hh);
                }
            }
        }
        return goal < 0;
    }

    /** Nejblizsi pruchozi bunka (BFS do r m), nebo -1. */
    private int nearestFree(int x, int y, double r) {
        int rr = (int) Math.ceil(r / cs), best = -1;
        double bd = 1e9;
        for (int j = -rr; j <= rr; j++) for (int i = -rr; i <= rr; i++) {
            int nx = x + i, ny = y + j;
            if (!in(nx, ny)) continue;
            int k = ny * w + nx;
            if (!passable(k)) continue;
            double dd = Math.hypot(i, j);
            if (dd < bd) { bd = dd; best = k; }
        }
        return best;
    }

    private List<double[]> extract(int start, int goal) {
        List<int[]> cells = new ArrayList<int[]>();
        for (int c = goal; c >= 0; c = parent[c]) { cells.add(0, new int[] { c % w, c / w }); if (c == start) break; }
        // zkraceni: z kazdeho bodu co nejdal po primce, ktera vede jen pruchozimi bunkami se stejnou nebo mensi cenou
        List<double[]> out = new ArrayList<double[]>();
        int i = 0;
        out.add(new double[] { wx(cells.get(0)[0]), wy(cells.get(0)[1]) });
        while (i < cells.size() - 1) {
            int j = cells.size() - 1;
            while (j > i + 1 && !line(cells.get(i), cells.get(j))) j--;
            out.add(new double[] { wx(cells.get(j)[0]), wy(cells.get(j)[1]) });
            i = j;
        }
        return out;
    }

    /** Primka a -> b vede jen bezpecnymi bunkami (s odstupem radius + margin/2, neznamo jen kdyz je povoleno). */
    private boolean line(int[] a, int[] b) {
        int x0 = a[0], y0 = a[1], x1 = b[0], y1 = b[1];
        int dx = Math.abs(x1 - x0), dy = -Math.abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, err = dx + dy;
        while (true) {
            int k = y0 * w + x0;
            if (!passable(k) || dist[k] < radius + margin * 0.5) {
                if (!(x0 == a[0] && y0 == a[1])) return false;
            }
            if (x0 == x1 && y0 == y1) return true;
            int e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += sx; }
            if (e2 <= dx) { err += dx; y0 += sy; }
        }
    }

    /** Start robota muze byt v nafouknute zone (u steny): povolit vyjet. */
    private int startCell(double sx, double sy) {
        int a = cx(sx), b = cy(sy);
        if (!in(a, b)) return -1;
        int k = b * w + a;
        if (passable(k)) return k;
        int f = nearestFree(a, b, 0.6);
        return f;
    }

    /** Trasa ze (sx, sy) do (tx, ty) [m]; null = neexistuje (duvod v reason). */
    public List<double[]> plan(double sx, double sy, double tx, double ty) {
        int s = startCell(sx, sy);
        if (s < 0) { reason = "robot je mimo plánovací oblast nebo v překážce"; return null; }
        int a = cx(tx), b = cy(ty);
        if (!in(a, b)) { reason = "cíl je mimo plánovací oblast"; return null; }
        int t = b * w + a;
        if (!passable(t)) {
            t = nearestFree(a, b, 1.0);
            if (t < 0) { reason = "cíl je v překážce (do 1 m není bezpečné místo)"; return null; }
        }
        if (!search(s, t, Float.MAX_VALUE)) {
            // cil je v uzavrenem miste (napr. neprozkoumany vnitrek nabytku, za stenou): nejblizsi dosazitelne misto do 2 m
            search(s, -1, Float.MAX_VALUE);
            int best = -1;
            double bd = 1e9;
            for (int i = 0; i < w * h; i++) {
                if (gs[i] == Float.MAX_VALUE) continue;
                double d = Math.hypot(i % w - a, i / w - b) * cs + (g[i] == 0 ? 0.3 : 0);   // radeji zname volno
                if (d < bd) { bd = d; best = i; }
            }
            if (best < 0 || bd > 2.0) { reason = "k cíli nevede bezpečná cesta"; return null; }
            t = best;
        }
        List<double[]> p = extract(s, t);
        p.set(0, new double[] { sx, sy });
        reason = "";
        return p;
    }

    // ------------------------------------------------------------ pruzkum (hranice prozkoumaneho)

    /** Hranice: volne pruchozi bunky sousedici s neznamem, shluky >= minCells. {x, y, velikost[m]} */
    public List<double[]> frontiers(int minCells) {
        boolean[] fr = new boolean[w * h], seen = new boolean[w * h];
        for (int y = 1; y < h - 1; y++) for (int x = 1; x < w - 1; x++) {
            int i = y * w + x;
            if (g[i] != 1 || dist[i] < radius) continue;
            if (g[i - 1] == 0 || g[i + 1] == 0 || g[i - w] == 0 || g[i + w] == 0) fr[i] = true;
        }
        List<double[]> out = new ArrayList<double[]>();
        int[] q = new int[w * h];
        for (int i = 0; i < fr.length; i++) {
            if (!fr[i] || seen[i]) continue;
            int qh = 0, qt = 0;
            q[qt++] = i; seen[i] = true;
            double sx = 0, sy = 0;
            while (qh < qt) {
                int c = q[qh++];
                sx += c % w; sy += c / w;
                int x = c % w, y = c / w;
                for (int j = -1; j <= 1; j++) for (int k = -1; k <= 1; k++) {
                    int nx = x + k, ny = y + j;
                    if (!in(nx, ny)) continue;
                    int ni = ny * w + nx;
                    if (fr[ni] && !seen[ni]) { seen[ni] = true; q[qt++] = ni; }
                }
            }
            if (qt < minCells) continue;
            // bod shluku nejblize tezisti
            double mx = sx / qt, my = sy / qt, bd = 1e9;
            int best = q[0];
            for (int z = 0; z < qt; z++) { double dd = Math.hypot(q[z] % w - mx, q[z] / w - my); if (dd < bd) { bd = dd; best = q[z]; } }
            out.add(new double[] { wx(best % w), wy(best / w), qt * cs });
        }
        return out;
    }

    /**
     * Nejlepsi hranice k pruzkumu: nejlevnejsi cesta (jen prozkoumanym volnem) minus zisk podle velikosti shluku.
     * blacklist = body, ktere uz selhaly (do 0,6 m se preskoci). Vraci trasu nebo null (vse prozkoumano / nedosazitelne).
     */
    public List<double[]> explore(double sx, double sy, List<double[]> blacklist, double[] chosen) {
        int s = startCell(sx, sy);
        if (s < 0) { reason = "robot je mimo plánovací oblast nebo v překážce"; return null; }
        List<double[]> fs = frontiers(Math.max(3, (int) Math.round(0.3 / cs)));
        if (fs.isEmpty()) { reason = "mapování hotové – žádná neprozkoumaná hranice"; return null; }
        boolean au = allowUnknown;
        allowUnknown = false;                       // k hranici jen po znamem volnu
        search(s, -1, Float.MAX_VALUE);
        allowUnknown = au;
        int best = -1;
        double bestScore = 1e18;
        for (double[] f : fs) {
            boolean bad = false;
            for (double[] b : blacklist) if (Math.hypot(b[0] - f[0], b[1] - f[1]) < 0.6) bad = true;
            if (bad) continue;
            int c = cy(f[1]) * w + cx(f[0]);
            if (gs[c] == Float.MAX_VALUE) continue;
            double score = gs[c] * cs - 2.0 * Math.min(f[2], 3);   // cesta [m] - zisk
            if (Math.hypot(f[0] - sx, f[1] - sy) < 0.4) score += 5;   // pod robotem nema smysl
            if (score < bestScore) { bestScore = score; best = c; chosen[0] = f[0]; chosen[1] = f[1]; }
        }
        if (best < 0) { reason = "zbývající hranice jsou nedosažitelné"; return null; }
        List<double[]> p = extract(s, best);
        p.set(0, new double[] { sx, sy });
        reason = "";
        return p;
    }

    // ------------------------------------------------------------ halda

    static final class Heap {
        int[] id; float[] pr; int size;
        Heap(int cap) { id = new int[cap]; pr = new float[cap]; }
        void push(int i, float p) {
            if (size == id.length) { id = Arrays.copyOf(id, size * 2); pr = Arrays.copyOf(pr, size * 2); }
            int k = size++;
            while (k > 0) { int par = (k - 1) >> 1; if (pr[par] <= p) break; id[k] = id[par]; pr[k] = pr[par]; k = par; }
            id[k] = i; pr[k] = p;
        }
        int pop() {
            int top = id[0];
            size--;
            int li = id[size]; float lp = pr[size];
            int k = 0;
            while (true) {
                int c = 2 * k + 1;
                if (c >= size) break;
                if (c + 1 < size && pr[c + 1] < pr[c]) c++;
                if (pr[c] >= lp) break;
                id[k] = id[c]; pr[k] = pr[c]; k = c;
            }
            id[k] = li; pr[k] = lp;
            return top;
        }
    }
}
