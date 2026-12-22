package cz.maros.phonemodule.operator;

/**
 * Chuze po modelu (pohled chodce): vyska nohou podle ploch pod nim – podlahy, schody, mezipodesty, terasa, venku
 * teren –, steny a stropy jako prekazky valce chodce (polomer R, od vysky kroku po hlavu). Schod do STEP se
 * vystoupa, dolu se sestoupi nejvys o DROP. Dvere (IFC IfcDoor, u GLB/OBJ tenke desky do 7 cm) se projdou.
 * Trojuhelniky jsou v mrizce bunek 0,5 m (rychle dotazy).
 */
final class Walk {
    static boolean DEBUG;
    static final double CELL = 0.5, R = 0.2, STEP = 0.4, HEAD = 1.75, DROP = 1.3, OUT = 40;

    private final PropModel m;
    private final Props.Prop p;
    private final double x0, y0;
    private final int gw, gh;
    private final int[][] cells;
    private final float[] nzn;            // |nz| normaly (0 = svisla, 1 = vodorovna)
    private final float[] tz0, tz1;
    private final boolean[] pass;          // pruchozi (dvere, tenke desky)
    double terrain;                        // vyska terenu venku (NaN = urci se pri prvnim vychodu)

    Walk(Props.Prop p) {
        this.p = p;
        m = p.model;
        int nt = m.tris();
        x0 = m.minX - 1; y0 = m.minY - 1;
        gw = (int) Math.ceil((m.maxX - m.minX + 2) / CELL); gh = (int) Math.ceil((m.maxY - m.minY + 2) / CELL);
        nzn = new float[nt]; tz0 = new float[nt]; tz1 = new float[nt]; pass = new boolean[nt];
        int[] cnt = new int[gw * gh];
        float[] v = m.v;
        for (int t = 0; t < nt; t++) {
            int o = t * 9;
            double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, nl = Math.sqrt(nx * nx + ny * ny + nz * nz);
            nzn[t] = nl < 1e-12 ? 0 : (float) Math.abs(nz / nl);
            tz0[t] = Math.min(v[o + 2], Math.min(v[o + 5], v[o + 8])); tz1[t] = Math.max(v[o + 2], Math.max(v[o + 5], v[o + 8]));
            pass[t] = m.kind.length > t && m.kind[t] == PropModel.K_DOOR;
        }
        boolean anyDoor = false;
        for (boolean b : pass) anyDoor |= b;
        if (!anyDoor) thinPanels();
        for (int pass2 = 0; pass2 < 2; pass2++) {
            for (int t = 0; t < nt; t++) {
                int o = t * 9;
                int ix0 = cx(Math.min(v[o], Math.min(v[o + 3], v[o + 6])) - R), ix1 = cx(Math.max(v[o], Math.max(v[o + 3], v[o + 6])) + R);
                int iy0 = cy(Math.min(v[o + 1], Math.min(v[o + 4], v[o + 7])) - R), iy1 = cy(Math.max(v[o + 1], Math.max(v[o + 4], v[o + 7])) + R);
                for (int iy = iy0; iy <= iy1; iy++) for (int ix = ix0; ix <= ix1; ix++) {
                    int c = iy * gw + ix;
                    if (pass2 == 0) cnt[c]++; else cellsTmp[c][fill[c]++] = t;
                }
            }
            if (pass2 == 0) { cellsTmp = new int[gw * gh][]; fill = new int[gw * gh]; for (int c = 0; c < cnt.length; c++) cellsTmp[c] = new int[cnt[c]]; }
        }
        cells = cellsTmp; cellsTmp = null; fill = null;
        terrain = Double.NaN;
        for (PropModel.Storey s : m.storeys) { String n = s.name.toUpperCase(java.util.Locale.ROOT).replace(" ", ""); if (n.startsWith("1.NP") || n.equals("PŘÍZEMÍ") || n.equals("PRIZEMI")) terrain = s.z; }
        if (!Double.isNaN(p.groundZ)) terrain = p.groundZ;
        findExits();
        if (Double.isNaN(terrain) && !exits.isEmpty()) terrain = exits.get(0)[2];
    }

    /** Vychody z domu {x, y, z}: dvere ven (pruchod obvodem bez steny, uvnitr strop, venku nebe, sirka aspon 0,6 m). */
    final java.util.ArrayList<double[]> exits = new java.util.ArrayList<double[]>();

    private void findExits() {
        double[] f = p.foot;
        if (f == null || f.length < 6) return;
        int n = f.length / 2;
        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) { mx += f[i * 2]; my += f[i * 2 + 1]; }
        mx /= n; my /= n;
        for (PropModel.Storey st : m.storeys) {
            double z = st.z;
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                double ax = f[i * 2], ay = f[i * 2 + 1], bx = f[j * 2], by = f[j * 2 + 1], el = Math.hypot(bx - ax, by - ay);
                if (el < 0.3) continue;
                double nx = (by - ay) / el, ny = -(bx - ax) / el;                     // normala hrany ven
                if (nx * (ax - mx) + ny * (ay - my) < 0) { nx = -nx; ny = -ny; }
                int run = 0; double sx = 0, sy = 0;
                for (double t = 0.1; t <= el - 0.1 + 1e-9; t += 0.1) {
                    double px = ax + (bx - ax) * t / el, py = ay + (by - ay) * t / el;
                    boolean ok = false;
                    double ix = px - nx * 0.6, iy = py - ny * 0.6, g = ground1(ix, iy, z + 0.2);
                    if (!Double.isNaN(g) && Math.abs(g - z) <= 0.25 && covered(ix, iy, z) && !covered(px + nx * 0.6, py + ny * 0.6, z)) {
                        ok = true;
                        for (double r = -0.6; r <= 0.6 && ok; r += 0.05) if (wall(px + nx * r, py + ny * r, z)) ok = false;
                    }
                    if (ok) { run++; sx += px; sy += py; }
                    if ((!ok || t + 0.1 > el - 0.1 + 1e-9) && run > 0) {
                        if (run >= 6) exits.add(new double[] { sx / run + nx * 0.6, sy / run + ny * 0.6, z });
                        run = 0; sx = sy = 0;
                    }
                }
            }
        }
        if (DEBUG) for (double[] e : exits) System.out.printf(java.util.Locale.US, "vychod %.2f,%.2f z %.2f%n", e[0], e[1], e[2]);
    }

    /** Vyska terenu venku v (x, y): podle vychodu z domu (svah mezi nimi), jinak patro „1.NP“, jinak NaN. */
    double terrainAt(double x, double y) {
        if (exits.isEmpty()) return terrain;
        double sw = 0, sz = 0;
        for (double[] e : exits) {
            double dd = (x - e[0]) * (x - e[0]) + (y - e[1]) * (y - e[1]);
            if (dd < 1e-4) return e[2];
            double w = 1 / (dd * dd);
            sw += w; sz += w * e[2];
        }
        return sz / sw;
    }

    /** Je nad bodem strop (vodorovna plocha vys nez 1,9 m nad z)? */
    boolean covered(double x, double y, double z) {
        if (!inBox(x, y)) return false;
        for (int t : cells[cy(y) * gw + cx(x)]) {
            if (nzn[t] < 0.6 || tz1[t] < z + 1.9) continue;
            double q = zAt(m.v, t * 9, x, y);
            if (!Double.isNaN(q) && q > z + 1.9) return true;
        }
        return false;
    }

    private int[][] cellsTmp;
    private int[] fill;

    private int cx(double x) { return Math.max(0, Math.min(gw - 1, (int) ((x - x0) / CELL))); }
    private int cy(double y) { return Math.max(0, Math.min(gh - 1, (int) ((y - y0) / CELL))); }

    private boolean inBox(double x, double y) { return x >= m.minX && x <= m.maxX && y >= m.minY && y <= m.maxY; }

    /** GLB/OBJ bez druhu ploch: tenke svisle desky (dvere, prosklene dvere) do 7 cm se daji projit. */
    private void thinPanels() {
        int nt = m.tris();
        float[] v = m.v;
        double[] nx = new double[nt], ny = new double[nt], dd = new double[nt];
        java.util.HashMap<Long, java.util.ArrayList<Integer>> dir = new java.util.HashMap<Long, java.util.ArrayList<Integer>>();
        for (int t = 0; t < nt; t++) {
            if (nzn[t] > 0.1) continue;
            int o = t * 9;
            double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
            double a = uy * wz - uz * wy, b = uz * wx - ux * wz, l = Math.hypot(a, b);
            if (l < 1e-9) continue;
            nx[t] = a / l; ny[t] = b / l; dd[t] = nx[t] * v[o] + ny[t] * v[o + 1];
            double qa = nx[t], qb = ny[t];
            if (qa < -1e-6 || Math.abs(qa) <= 1e-6 && qb < 0) { qa = -qa; qb = -qb; }
            long k = Math.round(Math.atan2(qb, qa) * 30);
            java.util.ArrayList<Integer> li = dir.get(k);
            if (li == null) dir.put(k, li = new java.util.ArrayList<Integer>());
            li.add(t);
        }
        for (java.util.ArrayList<Integer> li : dir.values())
            for (int i = 0; i < li.size(); i++)
                for (int j = i + 1; j < li.size(); j++) {
                    int a = li.get(i), b = li.get(j);
                    if (nx[a] * nx[b] + ny[a] * ny[b] > -0.95) continue;               // protilehle strany desky
                    double gap = Math.abs(dd[a] + dd[b]);                              // (normaly opacne: d_b = -d)
                    if (gap < 0.005 || gap > 0.07) continue;
                    if (tz1[a] < tz0[b] || tz1[b] < tz0[a]) continue;
                    if (tz1[a] - tz0[a] < 1.5 && tz1[b] - tz0[b] < 1.5) continue;    // jen vysoke desky (dvere)
                    if (!boxOverlap(a, b)) continue;
                    pass[a] = true; pass[b] = true;
                }
    }

    private boolean boxOverlap(int a, int b) {
        float[] v = m.v;
        int oa = a * 9, ob = b * 9;
        double ax0 = Math.min(v[oa], Math.min(v[oa + 3], v[oa + 6])), ax1 = Math.max(v[oa], Math.max(v[oa + 3], v[oa + 6]));
        double ay0 = Math.min(v[oa + 1], Math.min(v[oa + 4], v[oa + 7])), ay1 = Math.max(v[oa + 1], Math.max(v[oa + 4], v[oa + 7]));
        double bx0 = Math.min(v[ob], Math.min(v[ob + 3], v[ob + 6])), bx1 = Math.max(v[ob], Math.max(v[ob + 3], v[ob + 6]));
        double by0 = Math.min(v[ob + 1], Math.min(v[ob + 4], v[ob + 7])), by1 = Math.max(v[ob + 1], Math.max(v[ob + 4], v[ob + 7]));
        return ax0 <= bx1 + 0.08 && bx0 <= ax1 + 0.08 && ay0 <= by1 + 0.08 && by0 <= ay1 + 0.08;
    }

    /** Vyska plochy pod chodcem v (x, y): nejvyssi pochozi plocha do feet + STEP (pod chodidlem do 15 cm); NaN = neni kam slapnout. */
    double ground(double x, double y, double feet) {
        double g = ground1(x, y, feet);
        if (!Double.isNaN(g)) return g;
        double best = Double.NaN;
        for (int k = 0; k < 8; k++) {                                          // mezera mezi podlahou a schodem
            double a = k * Math.PI / 4, q = ground1(x + Math.cos(a) * 0.15, y + Math.sin(a) * 0.15, feet);
            if (!Double.isNaN(q) && (Double.isNaN(best) || q > best)) best = q;
        }
        return best;
    }

    private double ground1(double x, double y, double feet) {
        double best = Double.NEGATIVE_INFINITY;
        if (inBox(x, y)) {
            int[] li = cells[cy(y) * gw + cx(x)];
            float[] v = m.v;
            for (int t : li) {
                if (nzn[t] < 0.6 || tz0[t] > feet + STEP) continue;
                if (m.kind.length > t && m.kind[t] == PropModel.K_ROOF) continue;
                int o = t * 9;
                double z = zAt(v, o, x, y);
                if (Double.isNaN(z) || z > feet + STEP || z <= best) continue;
                best = z;
            }
        }
        boolean outside = !p.inside(x, y);
        if (best == Double.NEGATIVE_INFINITY) {
            if (!outside) return Double.NaN;                                   // dira v podlaze (schodiste) uvnitr
            if (Math.hypot(x - (m.minX + m.maxX) / 2, y - (m.minY + m.maxY) / 2) > OUT) return Double.NaN;
            double tr = terrainAt(x, y);
            if (Double.isNaN(tr)) tr = feet;
            if (tr > feet + STEP) return Double.NaN;
            best = tr;
        } else if (outside) { double tr = terrainAt(x, y); if (!Double.isNaN(tr) && tr <= feet + STEP && tr > best) best = tr; }
        if (best < feet - DROP) return Double.NaN;
        return best;
    }

    /** Nejvyšší pochozí plocha MODELU do feet + STEP (bez terénu venku); NaN = žádná. */
    double surface(double x, double y, double feet) {
        if (!inBox(x, y)) return Double.NaN;
        double best = Double.NaN;
        float[] v = m.v;
        for (int t : cells[cy(y) * gw + cx(x)]) {
            if (nzn[t] < 0.6 || tz0[t] > feet + STEP) continue;
            if (m.kind.length > t && m.kind[t] == PropModel.K_ROOF) continue;
            double z = zAt(v, t * 9, x, y);
            if (Double.isNaN(z) || z > feet + STEP || z < feet - DROP) continue;
            if (Double.isNaN(best) || z > best) best = z;
        }
        return best;
    }

    /** Je nad bodem strop tohoto patra (vodorovná plocha z+1,9 až z+3,5 m)? Střecha vysoko nad domem / přesah se nepočítá. */
    boolean ceiling(double x, double y, double z) {
        if (!inBox(x, y)) return false;
        for (int t : cells[cy(y) * gw + cx(x)]) {
            if (nzn[t] < 0.6 || tz1[t] < z + 1.9 || tz0[t] > z + 3.5) continue;
            double q = zAt(m.v, t * 9, x, y);
            if (!Double.isNaN(q) && q > z + 1.9 && q < z + 3.5) return true;
        }
        return false;
    }

    /** Díra v podlaze uvnitř (schodiště): podlaha je kolem na obou protilehlých stranách (venku pod přesahem střechy jen na jedné). */
    boolean hole(double x, double y, double feet) {
        boolean xp = !Double.isNaN(surface(x + 1.2, y, feet)), xm = !Double.isNaN(surface(x - 1.2, y, feet));
        boolean yp = !Double.isNaN(surface(x, y + 1.2, feet)), ym = !Double.isNaN(surface(x, y - 1.2, feet));
        return covered(x, y, feet) && (xp && xm || yp && ym);
    }

    /** Venkovní dveře z modelu: uvnitř strop patra, venku 1,5 m od dveří ne -> východ (venku 1,5 m od dveří, výška prahu). */
    void doorExits(PropDoors pd) {
        if (pd == null) return;
        for (PropDoors.Door d : pd.doors) {
            double cx = (d.fx0 + d.fx1) / 2, cy = (d.fy0 + d.fy1) / 2, nx = d.alongX ? 0 : 1, ny = d.alongX ? 1 : 0, z = d.z0;
            for (int sgn = -1; sgn <= 1; sgn += 2) {
                double ox = cx + nx * 1.5 * sgn, oy = cy + ny * 1.5 * sgn, ix = cx - nx * 0.8 * sgn, iy = cy - ny * 0.8 * sgn;
                double px = cx + nx * 0.6 * sgn, py = cy + ny * 0.6 * sgn;          // balkon / terasa hned za dveřmi = ne vstup ze země
                if (!ceiling(ox, oy, z) && ceiling(ix, iy, z) && Double.isNaN(surface(ox, oy, z + 0.05)) && Double.isNaN(surface(px, py, z + 0.05))) {
                    double g = surface(ix, iy, z + 0.2);
                    exits.add(new double[] { cx + nx * 0.1 * sgn, cy + ny * 0.1 * sgn, Double.isNaN(g) ? z : g, nx * sgn, ny * sgn, d.width() / 2 + 0.3 });   // práh (svah až k němu), půlšířka rampy
                    doorExit = true;
                }
            }
        }
    }

    private boolean doorExit;      // jsou venkovní dveře z modelu (pak se svahy berou jen od nich, ne z obálky)

    static final double RAMP = 8;   // svah k prahu venkovních dveří [m] (dům ve svahu na rovném terénu simulace)

    /** Terén venku u domu: terén simulace dem, který do RAMP m plynule stoupá (klesá) k prahu nejbližších venkovních dveří. */
    double rampAt(double x, double y, double dem) {
        double sw = 0, sf = 0;
        for (double[] e : exits) {
            if (doorExit && e.length <= 4) continue;
            double d = Math.hypot(x - e[0], y - e[1]);
            if (d >= RAMP) continue;
            if (e.length > 4 && (x - e[0]) * e[3] + (y - e[1]) * e[4] < -0.3) continue;   // svah jen na straně dveří (ven)
            double wgt = 1 / (d * d + 0.01);                                     // nejbližší dveře převládají (vrata garáže vedle vstupu o patro výš)
            sw += wgt; sf += wgt * (e[2] - dem) * (1 - d / RAMP);
        }
        return sw == 0 ? dem : dem + sf / sw;                                    // spojité: na okraji svahu příspěvek klesne na 0
    }

    /** Narazi chodec stojici na g v (x, y) do steny, stropu nebo nabytku? */
    boolean wall(double x, double y, double g) {
        double b0 = g + STEP, b1 = g + HEAD;
        int ix0 = cx(x - R), ix1 = cx(x + R), iy0 = cy(y - R), iy1 = cy(y + R);
        float[] v = m.v;
        for (int iy = iy0; iy <= iy1; iy++)
            for (int ix = ix0; ix <= ix1; ix++) {
                int[] li = cells[iy * gw + ix];
                for (int t : li) {
                    if (pass[t] || tz1[t] <= b0 || tz0[t] >= b1) continue;
                    int o = t * 9;
                    if (nzn[t] >= 0.6) {                                          // strop / deska stolu nad krokem
                        double z = zAt(v, o, x, y);
                        if (!Double.isNaN(z) && z > b0 && z < b1) return true;
                        continue;
                    }
                    if (dist(v, o, x, y) < R) return true;
                }
            }
        return false;
    }

    /** Nova vyska nohou po kroku do (x, y), NaN = nejde. */
    double stand(double x, double y, double feet) {
        double g = ground(x, y, feet);
        if (Double.isNaN(g) || wall(x, y, g)) return Double.NaN;
        return g;
    }


    private static double zAt(float[] v, int o, double x, double y) {
        double ax = v[o], ay = v[o + 1], bx = v[o + 3], by = v[o + 4], cx = v[o + 6], cy = v[o + 7];
        double den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
        if (Math.abs(den) < 1e-12) return Double.NaN;
        double l1 = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / den, l2 = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / den, l3 = 1 - l1 - l2;
        if (l1 < -1e-4 || l2 < -1e-4 || l3 < -1e-4) return Double.NaN;
        return l1 * v[o + 2] + l2 * v[o + 5] + l3 * v[o + 8];
    }

    /** Vzdalenost bodu od pudorysu trojuhelniku (0 = uvnitr). */
    private static double dist(float[] v, int o, double x, double y) {
        double ax = v[o], ay = v[o + 1], bx = v[o + 3], by = v[o + 4], cx = v[o + 6], cy = v[o + 7];
        double d1 = (x - bx) * (ay - by) - (ax - bx) * (y - by), d2 = (x - cx) * (by - cy) - (bx - cx) * (y - cy), d3 = (x - ax) * (cy - ay) - (cx - ax) * (y - ay);
        boolean neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
        if (!(neg && pos) && Math.abs((bx - ax) * (cy - ay) - (cx - ax) * (by - ay)) > 1e-9) return 0;
        return Math.min(Transit.segDist(x, y, ax, ay, bx, by), Math.min(Transit.segDist(x, y, bx, by, cx, cy), Transit.segDist(x, y, cx, cy, ax, ay)));
    }
}
