package cz.maros.phonemodule.operator;

import android.content.Context;
import android.content.SharedPreferences;

import java.util.ArrayList;
import java.util.List;

/**
 * Otevírací dveře modelu nemovitosti. Plochy druhu K_DOOR se seskupí na jednotlivé dveře (dotýkající se trojúhelníky),
 * každé dveře mají pant na levém / pravém konci, směr otvírání a úhel. Kreslí se model s křídly otočenými kolem
 * pantu ({@link #apply}); zavřené i pootevřené křídlo je překážka ({@link #blocks}). Stav se ukládá u nemovitosti.
 * Souřadnice: metry modelu (x, y, z nahoru).
 */
public final class PropDoors {
    public static final class Door {
        public int id;
        public double x0, y0, z0, x1, y1, z1;      // obálka zavřeného křídla
        public double fx0, fy0, fz0, fx1, fy1, fz1; // obálka celých dveří (s obložkou)
        public boolean leafOnly;                    // otáčí se jen křídlo (obložka zůstává)
        public boolean alongX;                      // dlouhá osa dveří podél x (jinak y)
        public boolean set;                         // pant zadán
        public int hingeEnd;                        // 0 = pant na začátku dlouhé osy (min), 1 = na konci (max)
        public int swing = 1;                       // +1 / -1: na kterou stranu od roviny dveří se křídlo otvírá
        public double openDeg = 90;                 // nastavený úhel otevření
        public double angle;                        // aktuální úhel (0 = zavřeno)
        public double width() { return alongX ? x1 - x0 : y1 - y0; }
        public double thick() { return alongX ? y1 - y0 : x1 - x0; }
        public double cx() { return (x0 + x1) / 2; }
        public double cy() { return (y0 + y1) / 2; }
        /** Pant {x, y} (konec dlouhé osy, uprostřed tloušťky). */
        public double[] hinge() { return alongX ? new double[] { hingeEnd == 0 ? x0 : x1, cy() } : new double[] { cx(), hingeEnd == 0 ? y0 : y1 }; }
        /** Otočení křídla [rad], kladně proti směru hodin. */
        public double rot() {
            double[] h = hinge();
            double fx = cx() - h[0], fy = cy() - h[1];                          // pant -> volný konec
            double sx = alongX ? 0 : swing, sy = alongX ? swing : 0;           // normála strany otvírání
            double cr = fx * sy - fy * sx;
            return Math.toRadians(angle) * (cr >= 0 ? 1 : -1);
        }
    }

    public final List<Door> doors = new ArrayList<Door>();
    public int version;                              // mění se se stavem (překreslit model)

    /** Najde dveře v modelu (shluky trojúhelníků K_DOOR rozumné velikosti). */
    public static PropDoors find(PropModel m) {
        PropDoors pd = new PropDoors();
        if (m == null || m.kind == null) return pd;
        int nt = m.tris();
        List<Integer> ti = new ArrayList<Integer>();
        for (int t = 0; t < nt && t < m.kind.length; t++) if (m.kind[t] == PropModel.K_DOOR) ti.add(t);
        int n = ti.size();
        if (n == 0 || n > 60000) return pd;
        float[][] bb = new float[n][6];
        for (int i = 0; i < n; i++) {
            int o = ti.get(i) * 9; float[] b = bb[i];
            b[0] = b[1] = b[2] = Float.MAX_VALUE; b[3] = b[4] = b[5] = -Float.MAX_VALUE;
            for (int k = 0; k < 3; k++) for (int a = 0; a < 3; a++) { float v = m.v[o + k * 3 + a]; b[a] = Math.min(b[a], v); b[3 + a] = Math.max(b[3 + a], v); }
        }
        // sjednocení dotýkajících se trojúhelníků (mřížka 0,5 m urychlí hledání sousedů)
        int[] par = new int[n]; for (int i = 0; i < n; i++) par[i] = i;
        java.util.HashMap<Long, List<Integer>> cells = new java.util.HashMap<Long, List<Integer>>();
        final double CS = 0.5, TOL = 0.03;
        for (int i = 0; i < n; i++) {
            int cx0 = (int) Math.floor((bb[i][0] - TOL) / CS), cx1 = (int) Math.floor((bb[i][3] + TOL) / CS);
            int cy0 = (int) Math.floor((bb[i][1] - TOL) / CS), cy1 = (int) Math.floor((bb[i][4] + TOL) / CS);
            for (int x = cx0; x <= cx1; x++) for (int y = cy0; y <= cy1; y++) {
                long key = ((long) x << 32) ^ (y & 0xFFFFFFFFL);
                List<Integer> l = cells.get(key);
                if (l == null) { l = new ArrayList<Integer>(); cells.put(key, l); }
                for (int j : l) if (touch(bb[i], bb[j], TOL)) union(par, i, j);
                l.add(i);
            }
        }
        java.util.HashMap<Integer, List<Integer>> grp = new java.util.LinkedHashMap<Integer, List<Integer>>();
        for (int i = 0; i < n; i++) { int r = root(par, i); List<Integer> l = grp.get(r); if (l == null) { l = new ArrayList<Integer>(); grp.put(r, l); } l.add(i); }
        int id = 0;
        for (List<Integer> g : grp.values()) {
            double[] b = env(bb, g);
            double wx = b[3] - b[0], wy = b[4] - b[1], h = b[5] - b[2];
            double w = Math.max(wx, wy), th = Math.min(wx, wy);
            if (h < 1.4 || h > 3.4 || w < 0.45 || w > 2.8 || th > 0.8) continue;       // dveře (i s obložkou přes celou zeď), ne cokoli dalšího
            boolean alongX = wx >= wy;
            double[] leaf = leaf(m, ti, bb, g, b, alongX);                          // křídlo uvnitř obložky (ArchiCAD / IFC)
            Door d = new Door(); d.id = id++;
            double[] q = leaf != null ? leaf : b;
            d.x0 = q[0]; d.y0 = q[1]; d.z0 = q[2]; d.x1 = q[3]; d.y1 = q[4]; d.z1 = q[5]; d.alongX = alongX; d.leafOnly = leaf != null;
            d.fx0 = b[0]; d.fy0 = b[1]; d.fz0 = b[2]; d.fx1 = b[3]; d.fy1 = b[4]; d.fz1 = b[5];
            pd.doors.add(d);
        }
        return pd;
    }
    private static double[] env(float[][] bb, List<Integer> g) {
        double[] b = { 1e9, 1e9, 1e9, -1e9, -1e9, -1e9 };
        for (int i : g) for (int a = 0; a < 3; a++) { b[a] = Math.min(b[a], bb[i][a]); b[3 + a] = Math.max(b[3 + a], bb[i][3 + a]); }
        return b;
    }
    /**
     * Křídlo ve shluku dveří: části spojené sdílenými vrcholy; křídlo = tenká (do 12 cm), vysoká (70 % výšky dveří) a široká
     * (35 % šířky) deska ve směru dveří + co v ní leží (kliky, prosklení). null = shluk je celý křídlo (jednoduchá deska GLB).
     */
    private static double[] leaf(PropModel m, List<Integer> ti, float[][] bb, List<Integer> g, double[] b, boolean alongX) {
        double W = alongX ? b[3] - b[0] : b[4] - b[1], T = alongX ? b[4] - b[1] : b[3] - b[0], Hh = b[5] - b[2];
        if (T <= 0.14) return null;                                                // už tenké: celé je to křídlo
        int n = g.size(); int[] par = new int[n]; for (int i = 0; i < n; i++) par[i] = i;
        java.util.HashMap<Long, Integer> vx = new java.util.HashMap<Long, Integer>();
        for (int i = 0; i < n; i++) {
            int o = ti.get(g.get(i)) * 9;
            for (int k = 0; k < 3; k++) {
                long key = (Math.round(m.v[o + k * 3] * 1000.0) * 73856093L) ^ (Math.round(m.v[o + k * 3 + 1] * 1000.0) * 19349663L) ^ (Math.round(m.v[o + k * 3 + 2] * 1000.0) * 83492791L);
                Integer p = vx.get(key); if (p == null) vx.put(key, i); else union(par, i, p);
            }
        }
        java.util.HashMap<Integer, List<Integer>> parts = new java.util.HashMap<Integer, List<Integer>>();
        for (int i = 0; i < n; i++) { int r = root(par, i); List<Integer> l = parts.get(r); if (l == null) { l = new ArrayList<Integer>(); parts.put(r, l); } l.add(g.get(i)); }
        double[] lf = null;
        for (List<Integer> p : parts.values()) {
            double[] e = env(bb, p);
            double pw = alongX ? e[3] - e[0] : e[4] - e[1], pt = alongX ? e[4] - e[1] : e[3] - e[0], ph = e[5] - e[2];
            if (pt <= 0.12 && ph >= 0.7 * Hh && pw >= 0.35 * W && pw <= W + 0.01) {
                if (lf == null) lf = e.clone(); else for (int a = 0; a < 3; a++) { lf[a] = Math.min(lf[a], e[a]); lf[3 + a] = Math.max(lf[3 + a], e[3 + a]); }
            }
        }
        return lf;
    }
    private static boolean touch(float[] a, float[] b, double t) {
        return a[0] <= b[3] + t && b[0] <= a[3] + t && a[1] <= b[4] + t && b[1] <= a[4] + t && a[2] <= b[5] + t && b[2] <= a[5] + t;
    }
    private static int root(int[] p, int i) { while (p[i] != i) { p[i] = p[p[i]]; i = p[i]; } return i; }
    private static void union(int[] p, int a, int b) { a = root(p, a); b = root(p, b); if (a != b) p[a] = b; }

    /** Dveře, do jejichž obálky (s rezervou) padne bod. */
    public Door at(double x, double y, double z, double margin) {
        for (Door d : doors) if (x >= d.x0 - margin && x <= d.x1 + margin && y >= d.y0 - margin && y <= d.y1 + margin && z >= d.z0 - margin && z <= d.z1 + margin) return d;
        return null;
    }

    /** Dveře, k jejichž křídlu patří trojúhelník s těžištěm (x, y, z): u dveří s obložkou jen uvnitř obálky křídla (kliky přesahují o 10 cm). */
    private Door leafAt(double x, double y, double z) {
        for (Door d : doors) {
            if (!d.leafOnly) { if (x >= d.x0 - 0.06 && x <= d.x1 + 0.06 && y >= d.y0 - 0.06 && y <= d.y1 + 0.06 && z >= d.z0 - 0.06 && z <= d.z1 + 0.06) return d; continue; }
            double ma = 0.001, mt = 0.10;                                       // podél: přesně (zárubeň je hned vedle), napříč: kliky
            double mx = d.alongX ? ma : mt, my = d.alongX ? mt : ma;
            if (x >= d.x0 - mx && x <= d.x1 + mx && y >= d.y0 - my && y <= d.y1 + my && z >= d.z0 - 0.001 && z <= d.z1 + 0.001) return d;
        }
        return null;
    }

    /** Model s křídly otočenými kolem pantů; null = všechny dveře zavřené (kreslí se původní). */
    public PropModel apply(PropModel src) {
        if (src == null) return null;
        boolean any = false; for (Door d : doors) if (Math.abs(d.angle) > 0.5) any = true;
        if (!any) return null;
        PropModel m = src.copyGeometry();
        int nt = m.tris();
        for (int t = 0; t < nt && t < m.kind.length; t++) {
            if (m.kind[t] != PropModel.K_DOOR) continue;
            int o = t * 9;
            double gx = (m.v[o] + m.v[o + 3] + m.v[o + 6]) / 3, gy = (m.v[o + 1] + m.v[o + 4] + m.v[o + 7]) / 3, gz = (m.v[o + 2] + m.v[o + 5] + m.v[o + 8]) / 3;
            Door d = leafAt(gx, gy, gz);
            if (d == null || Math.abs(d.angle) < 0.5) continue;
            double[] h = d.hinge(); double r = d.rot(), c = Math.cos(r), s = Math.sin(r);
            for (int k = 0; k < 3; k++) {
                double x = m.v[o + k * 3] - h[0], y = m.v[o + k * 3 + 1] - h[1];
                m.v[o + k * 3] = (float) (h[0] + x * c - y * s); m.v[o + k * 3 + 1] = (float) (h[1] + x * s + y * c);
            }
        }
        if (m.edges != null) m.featureEdges();
        return m;
    }

    /** Je bod (x, y) ve výšce z v křídle dveří (v aktuální poloze)? Křídlo = obdélník šířka × tloušťka (min 8 cm) od pantu. */
    public boolean blocks(double x, double y, double z, double margin) {
        for (Door d : doors) {
            if (z < d.z0 - 0.3 || z > d.z1) continue;
            double[] h = d.hinge();
            double ang = (d.alongX ? 0 : Math.PI / 2) + (d.hingeEnd == 0 ? 0 : Math.PI) + d.rot();
            double ux = Math.cos(ang), uy = Math.sin(ang), dx = x - h[0], dy = y - h[1];
            double along = dx * ux + dy * uy, across = -dx * uy + dy * ux, t = Math.max(0.08, d.thick()) / 2 + margin;
            if (along >= -margin && along <= d.width() + margin && Math.abs(across) <= t) return true;
        }
        return false;
    }

    /** Průsečík paprsku (počátek o, směr v, souřadnice modelu) s obálkou dveří: nejbližší dveře nebo null. */
    public Door hit(double[] o, double[] v, double maxT, double[] tOut) {
        Door best = null; double bt = maxT;
        for (Door d : doors) {
            double[] lo = { Math.min(d.x0, d.fx0) - 0.04, Math.min(d.y0, d.fy0) - 0.04, d.z0 }, hi = { Math.max(d.x1, d.fx1) + 0.04, Math.max(d.y1, d.fy1) + 0.04, d.z1 };
            if (Math.abs(d.angle) > 0.5) {                                     // otevřené: obálka křídla v nové poloze
                double[] h = d.hinge(); double ang = (d.alongX ? 0 : Math.PI / 2) + (d.hingeEnd == 0 ? 0 : Math.PI) + d.rot();
                double ex = h[0] + Math.cos(ang) * d.width(), ey = h[1] + Math.sin(ang) * d.width();
                lo = new double[] { Math.min(h[0], ex) - 0.06, Math.min(h[1], ey) - 0.06, d.z0 }; hi = new double[] { Math.max(h[0], ex) + 0.06, Math.max(h[1], ey) + 0.06, d.z1 };
            }
            double t0 = 0, t1 = bt; boolean ok = true;
            for (int a = 0; a < 3 && ok; a++) {
                if (Math.abs(v[a]) < 1e-9) { if (o[a] < lo[a] || o[a] > hi[a]) ok = false; continue; }
                double ta = (lo[a] - o[a]) / v[a], tb = (hi[a] - o[a]) / v[a];
                if (ta > tb) { double q = ta; ta = tb; tb = q; }
                t0 = Math.max(t0, ta); t1 = Math.min(t1, tb); if (t0 > t1) ok = false;
            }
            if (ok && t0 < bt) { bt = t0; best = d; }
        }
        if (tOut != null) tOut[0] = bt;
        return best;
    }

    // ------------------------------------------------------------ stav (u nemovitosti)
    /** Stav: "id,pant zadán,konec pantu,strana,nastavený úhel,úhel;..." (jednoduchý text, bez JSON). */
    public void load(Context c, String propId) {
        String st = c.getSharedPreferences("maros_doors", 0).getString(propId, "");
        for (String it : st.split(";")) {
            String[] f = it.split(","); if (f.length < 6) continue;
            try {
                int id = Integer.parseInt(f[0]); if (id < 0 || id >= doors.size()) continue;
                Door d = doors.get(id);
                d.set = "1".equals(f[1]); d.hingeEnd = Integer.parseInt(f[2]) == 1 ? 1 : 0; d.swing = Integer.parseInt(f[3]) >= 0 ? 1 : -1;
                d.openDeg = Double.parseDouble(f[4]); d.angle = Double.parseDouble(f[5]);
            } catch (Exception ignored) { }
        }
        version++;
    }
    public void save(Context c, String propId) {
        StringBuilder b = new StringBuilder();
        for (Door d : doors) if (d.set || Math.abs(d.angle) > 0.5)
            b.append(d.id).append(',').append(d.set ? 1 : 0).append(',').append(d.hingeEnd).append(',').append(d.swing).append(',')
             .append(String.format(java.util.Locale.US, "%.1f,%.1f;", d.openDeg, d.angle));
        c.getSharedPreferences("maros_doors", 0).edit().putString(propId, b.toString()).apply();
        version++;
    }

    /** Nastavení podle toho, odkud se díváš (ex, ey = poloha diváka v m modelu): pravé = pant vpravo, křídlo od sebe. */
    public static void configure(Door d, boolean right, boolean awayFromViewer, double ex, double ey) {
        double nx = d.alongX ? 0 : 1, ny = d.alongX ? 1 : 0;                   // normála roviny dveří
        double side = (ex - d.cx()) * nx + (ey - d.cy()) * ny;                  // divák na kladné / záporné straně
        double vs = side >= 0 ? 1 : -1;
        // směr "vpravo" z pohledu diváka: divák kouká proti normále (vs * n), vpravo = otočení pohledu o -90°
        double lx = -vs * nx, ly = -vs * ny;                                     // směr pohledu
        double rx = ly, ry = -lx;                                                // vpravo
        double axis = d.alongX ? rx : ry;                                        // vpravo podél dlouhé osy (+ = k max)
        boolean hingeMax = (axis > 0) == right;
        d.hingeEnd = hingeMax ? 1 : 0;
        d.swing = (int) (awayFromViewer ? -vs : vs);
        d.set = true;
    }
}
