package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.PriorityQueue;

/**
 * Silniční síť pro honičku: lomené čáry silnic (e, n v metrech) → uzly (spojené na 0,6 m, křižovatky OSM sdílejí body)
 * a hrany s délkou. Hledání cesty A*, nejbližší uzel přes mřížku 25 m. Jen pro auta (bez pěšin), druh 0–5.
 */
final class RoadGraph {
    double[] e = new double[256], n = new double[256]; int nn;
    int[][] adj = new int[256][]; int[] deg = new int[256];
    final HashMap<Long, Integer> key = new HashMap<Long, Integer>();
    final HashMap<Long, int[]> grid = new HashMap<Long, int[]>();
    static final double GRID = 25;

    int node(double x, double y) {
        long k = (Math.round(x / 0.6) << 32) ^ (Math.round(y / 0.6) & 0xFFFFFFFFL);
        Integer i = key.get(k); if (i != null) return i;
        if (nn == e.length) { int m = nn * 2; e = Arrays.copyOf(e, m); n = Arrays.copyOf(n, m); adj = Arrays.copyOf(adj, m); deg = Arrays.copyOf(deg, m); }
        e[nn] = x; n[nn] = y; adj[nn] = new int[4]; deg[nn] = 0; key.put(k, nn);
        long g = cell(x, y); int[] l = grid.get(g); l = l == null ? new int[] { nn } : append(l, nn); grid.put(g, l);
        return nn++;
    }
    static int[] append(int[] a, int v) { int[] b = Arrays.copyOf(a, a.length + 1); b[a.length] = v; return b; }
    static long cell(double x, double y) { return ((long) Math.floor(x / GRID) << 32) ^ ((long) Math.floor(y / GRID) & 0xFFFFFFFFL); }
    void link(int a, int b) {
        if (a == b) return;
        for (int i = 0; i < deg[a]; i++) if (adj[a][i] == b) return;
        if (deg[a] == adj[a].length) adj[a] = Arrays.copyOf(adj[a], deg[a] * 2); adj[a][deg[a]++] = b;
        if (deg[b] == adj[b].length) adj[b] = Arrays.copyOf(adj[b], deg[b] * 2); adj[b][deg[b]++] = a;
    }
    /** Přidá silnici; dlouhé úseky rozdělí po ≤ 20 m (ať jsou uzly i uprostřed dlouhé rovinky). */
    void addRoad(double[] xs, double[] ys) {
        int prev = -1;
        for (int i = 0; i < xs.length; i++) {
            if (i > 0) {
                double dx = xs[i] - xs[i - 1], dy = ys[i] - ys[i - 1]; int k = (int) Math.floor(Math.hypot(dx, dy) / 20);
                for (int j = 1; j <= k; j++) { int m = node(xs[i - 1] + dx * j / (k + 1), ys[i - 1] + dy * j / (k + 1)); link(prev, m); prev = m; }
            }
            int c = node(xs[i], ys[i]); if (prev >= 0) link(prev, c); prev = c;
        }
    }
    /** Nejbližší uzel do vzdálenosti maxD (nebo −1). */
    int nearest(double x, double y, double maxD) {
        int best = -1; double bd = maxD * maxD; int r = (int) Math.ceil(maxD / GRID);
        long cx = (long) Math.floor(x / GRID), cy = (long) Math.floor(y / GRID);
        for (long i = cx - r; i <= cx + r; i++) for (long j = cy - r; j <= cy + r; j++) {
            int[] l = grid.get((i << 32) ^ (j & 0xFFFFFFFFL)); if (l == null) continue;
            for (int k : l) { double d = (e[k] - x) * (e[k] - x) + (n[k] - y) * (n[k] - y); if (d < bd) { bd = d; best = k; } }
        }
        return best;
    }
    /** Vzdálenost bodu k nejbližšímu úseku silnice (pro testy a rozhodování „jsem na silnici“). */
    double distToRoad(double x, double y, double maxD) {
        double bd = maxD; int r = (int) Math.ceil(maxD / GRID) + 1;
        long cx = (long) Math.floor(x / GRID), cy = (long) Math.floor(y / GRID);
        for (long i = cx - r; i <= cx + r; i++) for (long j = cy - r; j <= cy + r; j++) {
            int[] l = grid.get((i << 32) ^ (j & 0xFFFFFFFFL)); if (l == null) continue;
            for (int a : l) for (int t = 0; t < deg[a]; t++) { int b = adj[a][t]; bd = Math.min(bd, seg(x, y, e[a], n[a], e[b], n[b])); }
        }
        return bd;
    }
    static double seg(double px, double py, double ax, double ay, double bx, double by) {
        double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy, k = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / l2));
        return Math.hypot(ax + dx * k - px, ay + dy * k - py);
    }
    /** A* mezi uzly; vrací posloupnost uzlů (od s do t) nebo null. Prohledá nejvýš maxNodes uzlů. */
    int[] path(int s, int t, int maxNodes) {
        if (s < 0 || t < 0) return null;
        if (s == t) return new int[] { s };
        double[] g = new double[nn]; Arrays.fill(g, Double.MAX_VALUE); int[] prev = new int[nn]; Arrays.fill(prev, -1);
        g[s] = 0;
        PriorityQueue<double[]> q = new PriorityQueue<double[]>(64, new java.util.Comparator<double[]>() { public int compare(double[] a, double[] b) { return Double.compare(a[0], b[0]); } });
        q.add(new double[] { Math.hypot(e[s] - e[t], n[s] - n[t]), s }); int seen = 0;
        while (!q.isEmpty() && seen < maxNodes) {
            double[] c = q.poll(); int u = (int) c[1];
            if (u == t) break;
            if (c[0] - Math.hypot(e[u] - e[t], n[u] - n[t]) > g[u] + 1e-6) continue;   // zastaralý záznam
            seen++;
            for (int i = 0; i < deg[u]; i++) {
                int v = adj[u][i]; double ng = g[u] + Math.hypot(e[u] - e[v], n[u] - n[v]);
                if (ng < g[v]) { g[v] = ng; prev[v] = u; q.add(new double[] { ng + Math.hypot(e[v] - e[t], n[v] - n[t]), v }); }
            }
        }
        if (prev[t] < 0) return null;
        ArrayList<Integer> l = new ArrayList<Integer>(); for (int v = t; v >= 0; v = prev[v]) { l.add(v); if (v == s) break; }
        int[] r = new int[l.size()]; for (int i = 0; i < r.length; i++) r[i] = l.get(r.length - 1 - i);
        return r[0] == s ? r : null;
    }
}
