package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Nemovitosti operatora: 3D model (PropModel), umisteni na Zemi (stred pudorysu lat/lon, natoceni, vyska podlahy
 * 1. patra nad terenem), body zajmu v mistnostech a navazani na SLAM robota. Ulozeno ve files/props/<id>/
 * (meta.json + model.bin). Souradnice modelu: x vychod, y sever pri natoceni 0, z nahoru, metry.
 */
public final class Props {
    public static final class Poi {
        public String name = "", type = "bod";
        public int storey;
        public double x, y;
    }

    public static final class Prop {
        public String id = "", name = "", address = "", file = "";
        public double lat = Double.NaN, lon = Double.NaN, yaw, alt, groundZ = Double.NaN;   // groundZ: vyska modelu v urovni terenu (vychozi 1. NP)
        public final List<Poi> pois = new ArrayList<Poi>();
        // SLAM robota -> model: model = R(rot) * slam + (ox, oy), patro
        public double slamOx, slamOy, slamRot; public int slamStorey = -1; public boolean slamSet;
        public PropModel model, lod, inner;        // plny, zjednoduseny (mapa) a rozdeleny (interier)
        // otevírací dveře: stav + modely s otočenými křídly (null = zavřeno, kreslí se původní)
        public PropDoors doors; public PropModel dModel, dLod, dInner; private int dVer = -1;
        public PropDoors doors(android.content.Context c) {
            if (doors == null && model != null) { doors = PropDoors.find(model); if (c != null) doors.load(c, id); }
            return doors;
        }
        /** Po změně dveří přepočítat kreslené modely. */
        public void doorsChanged() {
            if (doors == null || dVer == doors.version) return;
            dVer = doors.version; dModel = doors.apply(model); dLod = doors.apply(lod); dInner = doors.apply(inner);
        }
        public PropModel rModel() { return dModel != null ? dModel : model; }
        public PropModel rLod() { return dLod != null ? dLod : lod; }
        public PropModel rInner() { return dInner != null ? dInner : inner; }
        public double[] foot = new double[0];       // obrys v m modelu
        File dir;

        public boolean placed() { return !Double.isNaN(lat); }

        /** Vyska modelu (z), ktera lezi na terenu: 1. NP / podlaha 0, jinak nejnizsi bod. */
        public double zGround() {
            if (!Double.isNaN(groundZ)) return groundZ;
            if (model != null) for (PropModel.Storey s : model.storeys) { String n = s.name.toUpperCase(Locale.ROOT).replace(" ", ""); if (n.startsWith("1.NP") || n.equals("PRIZEMI") || n.equals("PŘÍZEMÍ") || n.equals("GROUND")) return s.z; }
            return 0;
        }

        /** Model -> svet {vychod, sever} v m vuci (lat, lon) budovy. */
        public double[] toEN(double x, double y) {
            double a = Math.toRadians(yaw), c = Math.cos(a), s = Math.sin(a);
            return new double[] { x * c + y * s, -x * s + y * c };
        }

        public double[] fromEN(double e, double n) {
            double a = Math.toRadians(yaw), c = Math.cos(a), s = Math.sin(a);
            return new double[] { e * c - n * s, e * s + n * c };
        }

        /** Model -> {lat, lon}. */
        public double[] toLL(double x, double y) {
            double[] en = toEN(x, y);
            return new double[] { lat + en[1] / 111320.0, lon + en[0] / (111320.0 * Math.cos(Math.toRadians(lat))) };
        }

        public double[] fromLL(double la, double lo) {
            return fromEN((lo - lon) * 111320.0 * Math.cos(Math.toRadians(lat)), (la - lat) * 111320.0);
        }

        public double[] slamToModel(double sx, double sy) {
            double a = Math.toRadians(slamRot), c = Math.cos(a), s = Math.sin(a);
            return new double[] { sx * c - sy * s + slamOx, sx * s + sy * c + slamOy };
        }

        public double[] modelToSlam(double x, double y) {
            double a = Math.toRadians(slamRot), c = Math.cos(a), s = Math.sin(a), dx = x - slamOx, dy = y - slamOy;
            return new double[] { dx * c + dy * s, -dx * s + dy * c };
        }

        public boolean inside(double x, double y) { return inPoly(foot, x, y); }

        public int storeyAt(double z) {
            int k = 0;
            if (model == null) return 0;
            for (int i = 0; i < model.storeys.size(); i++) if (model.storeys.get(i).z <= z + 0.3) k = i;
            return k;
        }

        public PropModel.Room roomAt(double x, double y, int storey) {
            if (model == null) return null;
            for (PropModel.Room r : model.rooms) if ((storey < 0 || r.storey == storey) && r.contains(x, y)) return r;
            return null;
        }

        // mrizky prekazek po patrech (navigace, simulace)
        private final java.util.Map<Integer, Object[]> grids = new java.util.HashMap<Integer, Object[]>();

        /** {boolean[] mrizka, double[] meta} pro patro. */
        public Object[] grid(int storey) { return grid(storey, false); }

        /** drone: schodiste neni prekazka. */
        public synchronized Object[] grid(int storey, boolean drone) {
            int key = storey * 2 + (drone ? 1 : 0);
            Object[] g = grids.get(key);
            if (g == null && model != null) {
                double z = model.storeys.isEmpty() ? model.minZ : model.storeys.get(Math.max(0, Math.min(model.storeys.size() - 1, storey))).z;
                double[] meta = new double[5];
                boolean[] b = model.obstacles(z, 0.1, meta, drone);
                g = new Object[] { b, meta };
                grids.put(key, g);
            }
            return g;
        }

        public boolean blocked(int storey, double x, double y) { return blocked(storey, x, y, false); }

        public boolean blocked(int storey, double x, double y, boolean drone) {
            if (doors != null && !doors.doors.isEmpty() && model != null) {
                double fz = model.storeys.isEmpty() ? model.minZ : model.storeys.get(Math.max(0, Math.min(model.storeys.size() - 1, storey))).z;
                if (doors.blocks(x, y, fz + 0.5, 0.02)) return true;
            }
            Object[] g = grid(storey, drone);
            if (g == null) return false;
            boolean[] b = (boolean[]) g[0]; double[] m = (double[]) g[1];
            int ix = (int) ((x - m[2]) / m[4]), iy = (int) ((y - m[3]) / m[4]);
            if (ix < 0 || iy < 0 || ix >= (int) m[0] || iy >= (int) m[1]) return false;
            return b[iy * (int) m[0] + ix];
        }
    }

    static boolean inPoly(double[] p, double x, double y) {
        boolean in = false;
        int n = p.length / 2;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            double xi = p[i * 2], yi = p[i * 2 + 1], xj = p[j * 2], yj = p[j * 2 + 1];
            if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) in = !in;
        }
        return in;
    }

    private final File root;
    private final List<Prop> list = new ArrayList<Prop>();
    public volatile int version;

    public volatile boolean loaded;

    /** Modely se nactou na pozadi (velke skeny se zjednodusuji). */
    public Props(File filesDir) {
        root = new File(filesDir, "props"); root.mkdirs();
        Thread t = new Thread("props-load") { public void run() { load(); loaded = true; version++; } };
        t.setPriority(Thread.MIN_PRIORITY);
        t.start();
    }

    public synchronized List<Prop> all() { return new ArrayList<Prop>(list); }

    public synchronized Prop get(String id) { for (Prop p : list) if (p.id.equals(id)) return p; return null; }

    private void load() {
        File[] ds = root.listFiles();
        if (ds == null) return;
        java.util.Arrays.sort(ds);
        for (File d : ds) {
            if (!d.isDirectory()) continue;
            try {
                byte[] mjb; FileInputStream mi = new FileInputStream(new File(d, "meta.json")); try { mjb = PropModel.readAll(mi, 1 << 20); } finally { mi.close(); }
                Prop p = fromJson(new JSONObject(new String(mjb, "UTF-8")));
                p.dir = d;
                File mb = new File(d, "model.bin");
                if (mb.exists()) {
                    DataInputStream in = new DataInputStream(new BufferedInputStream(new FileInputStream(mb), 65536));
                    try { setModel(p, PropModel.read(in)); } finally { in.close(); }
                }
                synchronized (this) { list.add(p); }
                version++;
            } catch (Throwable ignored) { }
        }
    }

    static void setModel(Prop p, PropModel m) {
        m.removeTerrain();                                                 // terén / pozemek exportovaný s domem pryč (dům stojí na terénu simulace)
        m.classifyOpenings();                                              // starší uložený model bez označených oken / dveří: podle tvaru a barvy
        if (m.fixWinding()) {                                              // obracene plochy (export GLB/OBJ): automaticka patra spocitat znovu
            boolean auto = !m.storeys.isEmpty();
            for (PropModel.Storey s : m.storeys) if (!s.name.matches("\\d+\\. podlaží")) auto = false;
            if (auto) m.storeys.clear();
        }
        if (m.storeys.isEmpty()) {                                         // GLB / OBJ / STL: patra z vodorovnych podlah
            double[] f = m.floors();
            for (int i = 0; i < f.length; i++) { PropModel.Storey s = new PropModel.Storey(); s.name = (i + 1) + ". podlaží"; s.z = f[i]; m.storeys.add(s); }
        }
        p.model = m;
        p.lod = m.simplify(1800);
        p.inner = m.subdivide(1.2, Math.max(m.tris() * 3, 30000));
        p.foot = m.footprint();
    }

    /** Nova nemovitost z nacteneho modelu (vola se na pozadi). */
    public Prop add(String name, String file, PropModel m) throws Exception {
        Prop p = new Prop();
        p.id = Long.toString(System.currentTimeMillis(), 36);
        p.name = name.length() > 0 ? name : m.title.length() > 0 ? m.title : file;
        p.address = m.address;
        p.file = file;
        setModel(p, m);
        p.dir = new File(root, p.id);
        p.dir.mkdirs();
        saveModel(p);
        save(p);
        synchronized (this) { list.add(p); }
        version++;
        return p;
    }

    /** Model nahradit (novy soubor, umisteni a body zustanou). */
    public void replaceModel(Prop p, String file, PropModel m) throws Exception {
        setModel(p, m);
        p.file = file;
        synchronized (p) { p.grids.clear(); }
        saveModel(p);
        save(p);
        version++;
    }

    private static void saveModel(Prop p) throws Exception {
        File f = new File(p.dir, "model.bin"), t = new File(p.dir, "model.tmp");
        DataOutputStream o = new DataOutputStream(new BufferedOutputStream(new FileOutputStream(t), 65536));
        try { p.model.write(o); } finally { o.close(); }
        t.renameTo(f);
    }

    public void save(Prop p) {
        try {
            FileOutputStream o = new FileOutputStream(new File(p.dir, "meta.json"));
            o.write(toJson(p).toString().getBytes("UTF-8"));
            o.close();
        } catch (Exception ignored) { }
        version++;
    }

    /** Nastavení pro záznamy o smazání (synchronizace mezi telefony). */
    public static volatile PhoneSync.Prefs syncPrefs;
    public synchronized void remove(Prop p) {
        list.remove(p);
        File[] fs = p.dir.listFiles();
        PhoneSync.Prefs sp = syncPrefs;
        if (fs != null) for (File f : fs) { if (sp != null) PhoneSync.markGone(sp, "f:int:props/" + p.dir.getName() + "/" + f.getName()); f.delete(); }
        p.dir.delete();
        version++;
    }

    static JSONObject toJson(Prop p) {
        JSONObject o = new JSONObject();
        try {
            o.put("id", p.id); o.put("name", p.name); o.put("address", p.address); o.put("file", p.file);
            if (p.placed()) { o.put("lat", p.lat); o.put("lon", p.lon); }
            o.put("yaw", p.yaw); o.put("alt", p.alt);
            if (!Double.isNaN(p.groundZ)) o.put("groundZ", p.groundZ);
            JSONArray a = new JSONArray();
            for (Poi q : p.pois) { JSONObject j = new JSONObject(); j.put("name", q.name); j.put("type", q.type); j.put("storey", q.storey); j.put("x", q.x); j.put("y", q.y); a.put(j); }
            o.put("pois", a);
            if (p.slamSet) { JSONObject s = new JSONObject(); s.put("ox", p.slamOx); s.put("oy", p.slamOy); s.put("rot", p.slamRot); s.put("storey", p.slamStorey); o.put("slam", s); }
        } catch (Exception ignored) { }
        return o;
    }

    static Prop fromJson(JSONObject o) {
        Prop p = new Prop();
        p.id = o.optString("id"); p.name = o.optString("name"); p.address = o.optString("address", ""); p.file = o.optString("file", "");
        if (o.has("lat")) { p.lat = o.optDouble("lat"); p.lon = o.optDouble("lon"); }
        p.yaw = o.optDouble("yaw", 0); p.alt = o.optDouble("alt", 0);
        if (o.has("groundZ")) p.groundZ = o.optDouble("groundZ");
        JSONArray a = o.optJSONArray("pois");
        for (int i = 0; a != null && i < a.length(); i++) {
            JSONObject j = a.optJSONObject(i);
            if (j == null) continue;
            Poi q = new Poi(); q.name = j.optString("name"); q.type = j.optString("type", "bod"); q.storey = j.optInt("storey", 0); q.x = j.optDouble("x", 0); q.y = j.optDouble("y", 0);
            p.pois.add(q);
        }
        JSONObject s = o.optJSONObject("slam");
        if (s != null) { p.slamSet = true; p.slamOx = s.optDouble("ox", 0); p.slamOy = s.optDouble("oy", 0); p.slamRot = s.optDouble("rot", 0); p.slamStorey = s.optInt("storey", -1); }
        return p;
    }

    // ------------------------------------------------------------ zarovnani na budovu z mapy

    /**
     * Natoceni, ktere srovna obrys modelu s obrysem budovy (body {e,n} v m vuci stredu): obe obalky se otoci tak,
     * aby jejich nejmensi opsany obdelnik byl rovnobezny s osami; vrati {natoceni [st], posun e, posun n} nebo null.
     */
    public static double[] align(double[] modelFoot, double[] bldEN) {
        if (modelFoot.length < 6 || bldEN.length < 6) return null;
        double[] a = mar(modelFoot), b = mar(bldEN);
        double best = Double.NaN, bestErr = Double.MAX_VALUE;
        for (int k = 0; k < 4; k++) {                                     // 4 mozne orientace obdelniku
            double rot = b[0] - a[0] + k * 90;
            double w = k % 2 == 0 ? a[1] : a[2], h = k % 2 == 0 ? a[2] : a[1];
            double err = Math.abs(w - b[1]) + Math.abs(h - b[2]) + (k >= 2 ? 0.01 : 0);
            if (err < bestErr) { bestErr = err; best = rot; }
        }
        double yaw = ((-best) % 360 + 360) % 360;                       // toEN otaci po smeru hodin
        double rr = Math.toRadians(yaw), c = Math.cos(rr), sn = Math.sin(rr);
        double ex = a[3] * c + a[4] * sn, ny = -a[3] * sn + a[4] * c;    // stred obdelniku modelu po otoceni
        return new double[] { yaw, b[3] - ex, b[4] - ny };
    }

    /** Nejmensi opsany obdelnik konvexniho obrysu: {uhel hrany [st], sirka, vyska, stred x, stred y}. */
    static double[] mar(double[] p) {
        int n = p.length / 2;
        double best = Double.MAX_VALUE; double[] out = null;
        for (int i = 0; i < n; i++) {
            int j = (i + 1) % n;
            double ang = Math.atan2(p[j * 2 + 1] - p[i * 2 + 1], p[j * 2] - p[i * 2]), c = Math.cos(-ang), s = Math.sin(-ang);
            double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18;
            for (int k = 0; k < n; k++) { double x = p[k * 2] * c - p[k * 2 + 1] * s, y = p[k * 2] * s + p[k * 2 + 1] * c; x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
            double ar = (x1 - x0) * (y1 - y0);
            if (ar < best) {
                best = ar;
                double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, cb = Math.cos(ang), sb = Math.sin(ang);
                out = new double[] { Math.toDegrees(ang), x1 - x0, y1 - y0, cx * cb - cy * sb, cx * sb + cy * cb };
            }
        }
        return out;
    }

    // ------------------------------------------------------------ navigace uvnitr (A* na mrizce patra)

    /**
     * Cesta v patre od (x0,y0) k (x1,y1) v m modelu: A* po 10 cm s odsazenim od prekazek o polomer robota.
     * Vraci body {x, y, …} (zjednodusene na zlomy) nebo null.
     */
    public static double[] path(Prop p, int storey, double x0, double y0, double x1, double y1, double radius) { return path(p, storey, x0, y0, x1, y1, radius, false); }

    public static double[] path(Prop p, int storey, double x0, double y0, double x1, double y1, double radius, boolean drone) {
        Object[] g = p.grid(storey, drone);
        if (g == null) return null;
        boolean[] b = (boolean[]) g[0]; double[] m = (double[]) g[1];
        int w = (int) m[0], h = (int) m[1];
        double res = m[4];
        int inf = (int) Math.ceil(radius / res);
        boolean[] blk = new boolean[w * h];
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) if (b[y * w + x])
            for (int dy = -inf; dy <= inf; dy++) for (int dx = -inf; dx <= inf; dx++) {
                int X = x + dx, Y = y + dy;
                if (X >= 0 && Y >= 0 && X < w && Y < h && dx * dx + dy * dy <= inf * inf) blk[Y * w + X] = true;
            }
        int sx = (int) ((x0 - m[2]) / res), sy = (int) ((y0 - m[3]) / res), tx = (int) ((x1 - m[2]) / res), ty = (int) ((y1 - m[3]) / res);
        if (sx < 0 || sy < 0 || sx >= w || sy >= h || tx < 0 || ty < 0 || tx >= w || ty >= h) return null;
        int s0 = free(blk, w, h, sx, sy), t0 = free(blk, w, h, tx, ty);
        if (s0 < 0 || t0 < 0) return null;
        float[] cost = new float[w * h];
        java.util.Arrays.fill(cost, Float.MAX_VALUE);
        int[] from = new int[w * h];
        java.util.PriorityQueue<long[]> q = new java.util.PriorityQueue<long[]>(64, new java.util.Comparator<long[]>() { public int compare(long[] a, long[] c) { return a[0] < c[0] ? -1 : a[0] > c[0] ? 1 : 0; } });
        cost[s0] = 0; from[s0] = -1;
        q.add(new long[] { 0, s0 });
        int tX = t0 % w, tY = t0 / w;
        int[] dxs = { 1, -1, 0, 0, 1, 1, -1, -1 }, dys = { 0, 0, 1, -1, 1, -1, 1, -1 };
        boolean found = false;
        while (!q.isEmpty()) {
            long[] c = q.poll();
            int k = (int) c[1];
            if (k == t0) { found = true; break; }
            int x = k % w, y = k / w;
            for (int d = 0; d < 8; d++) {
                int X = x + dxs[d], Y = y + dys[d];
                if (X < 0 || Y < 0 || X >= w || Y >= h) continue;
                int kk = Y * w + X;
                if (blk[kk]) continue;
                if (d >= 4 && (blk[y * w + X] || blk[Y * w + x])) continue;      // ne pres roh
                float nc = cost[k] + (d >= 4 ? 1.4142f : 1f);
                if (nc < cost[kk]) { cost[kk] = nc; from[kk] = k; q.add(new long[] { (long) ((nc + Math.hypot(X - tX, Y - tY)) * 1000), kk }); }
            }
        }
        if (!found) return null;
        List<int[]> cells = new ArrayList<int[]>();
        for (int k = t0; k != -1; k = from[k]) cells.add(0, new int[] { k % w, k / w });
        // zjednoduseni: vynechat body, kdyz primka mezi nimi vede volnem
        List<int[]> simp = new ArrayList<int[]>();
        int i = 0;
        simp.add(cells.get(0));
        while (i < cells.size() - 1) {
            int j = cells.size() - 1;
            while (j > i + 1 && !los(blk, w, cells.get(i), cells.get(j))) j--;
            simp.add(cells.get(j));
            i = j;
        }
        double[] out = new double[simp.size() * 2 + 2];
        for (int k = 0; k < simp.size(); k++) { out[k * 2] = m[2] + (simp.get(k)[0] + 0.5) * res; out[k * 2 + 1] = m[3] + (simp.get(k)[1] + 0.5) * res; }
        out[out.length - 2] = x1; out[out.length - 1] = y1;
        return out;
    }

    private static int free(boolean[] blk, int w, int h, int x, int y) {
        for (int r = 0; r < 15; r++) for (int dy = -r; dy <= r; dy++) for (int dx = -r; dx <= r; dx++) {
            int X = x + dx, Y = y + dy;
            if (X >= 0 && Y >= 0 && X < w && Y < h && !blk[Y * w + X]) return Y * w + X;
        }
        return -1;
    }

    private static boolean los(boolean[] blk, int w, int[] a, int[] b) {
        int n = Math.max(Math.abs(b[0] - a[0]), Math.abs(b[1] - a[1]));
        for (int i = 0; i <= n; i++) {
            int x = a[0] + (int) Math.round((b[0] - a[0]) * (double) i / Math.max(1, n)), y = a[1] + (int) Math.round((b[1] - a[1]) * (double) i / Math.max(1, n));
            if (blk[y * w + x]) return false;
        }
        return true;
    }
}
