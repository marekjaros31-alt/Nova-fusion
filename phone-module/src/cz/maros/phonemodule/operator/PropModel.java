package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;

/**
 * 3D model nemovitosti z hotoveho souboru: glTF 2.0 (.glb, .gltf s vlozenymi daty), Wavefront OBJ (+ MTL, i v ZIPu
 * s texturami), STL (binarni i textove). Vysledek: trojuhelniky v metrech, osa Z nahoru, pocatek = stred pudorysu
 * a nejnizsi bod, barva kazdeho trojuhelniku (barva materialu, s texturou prumer textury v tezisti UV).
 * Pro kresleni na Canvasu se model zjednodusi (shlukovani vrcholu do mrizky) na zadany pocet trojuhelniku.
 * Ciste Java (testy na PC); textury dekoduje volajici (Tex).
 */
public final class PropModel {
    /** Dekoder textury: obrazek -> pole ARGB (w*h) nebo null. */
    public interface Tex { int[] decode(byte[] img, int[] wh); }

    public float[] v = new float[0];       // x, y, z po trojuhelnicich (9 cisel na trojuhelnik)
    public int[] col = new int[0];          // barva trojuhelniku
    public byte[] kind = new byte[0];       // K_* (dvere se v navigaci projdou, sklo je pruhledne)
    public byte[] edges;
    public int[] group;                     // volitelne: cislo plochy pro hrany (postava po castech, teren jako celek)                    // hrany tvaru (bit 0 = hrana v0-v1, 1 = v1-v2, 2 = v2-v0): obrys nebo zlom > 25 st

    /** Spocita hrany tvaru (kreslene cary: rohy sten, okraje desek) – ne uhlopricky ploch. */
    public void featureEdges() {
        int n = tris();
        java.util.HashMap<String, int[]> map = new java.util.HashMap<String, int[]>();
        float[] nrm = new float[n * 3];
        for (int t = 0; t < n; t++) {
            int o = t * 9;
            double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, l = Math.sqrt(nx * nx + ny * ny + nz * nz);
            if (l > 0) { nrm[t * 3] = (float) (nx / l); nrm[t * 3 + 1] = (float) (ny / l); nrm[t * 3 + 2] = (float) (nz / l); }
            for (int e = 0; e < 3; e++) {
                String k = ekey(o + e * 3, o + ((e + 1) % 3) * 3);
                int[] a = map.get(k);
                if (a == null) map.put(k, new int[] { t * 3 + e, -1, 1 }); else { a[2]++; if (a[1] < 0) a[1] = t * 3 + e; }
            }
        }
        edges = new byte[n];
        for (int[] a : map.values()) {
            boolean feat;
            if (a[2] != 2 || a[1] < 0) feat = true;
            else {
                int t1 = a[0] / 3, t2 = a[1] / 3;
                double dot = nrm[t1 * 3] * nrm[t2 * 3] + nrm[t1 * 3 + 1] * nrm[t2 * 3 + 1] + nrm[t1 * 3 + 2] * nrm[t2 * 3 + 2];
                feat = Math.abs(dot) < 0.906;                                   // > 25 st (oboustranne)
            }
            if (!feat) continue;
            edges[a[0] / 3] |= 1 << (a[0] % 3);
            if (a[1] >= 0) edges[a[1] / 3] |= 1 << (a[1] % 3);
        }
    }

    private String ekey(int i, int j) {
        long a = Math.round(v[i] * 1000), b = Math.round(v[i + 1] * 1000), c = Math.round(v[i + 2] * 1000);
        long d = Math.round(v[j] * 1000), e = Math.round(v[j + 1] * 1000), f = Math.round(v[j + 2] * 1000);
        boolean sw = a > d || a == d && (b > e || b == e && c > f);
        return sw ? d + "," + e + "," + f + ";" + a + "," + b + "," + c : a + "," + b + "," + c + ";" + d + "," + e + "," + f;
    }
    public static final byte K_SOLID = 0, K_DOOR = 1, K_GLASS = 2, K_STAIR = 3, K_ROOF = 4;
    /** Patro z IFC: nazev a vyska podlahy [m] v souradnicich modelu. */
    public static final class Storey { public String name = ""; public double z; }
    /** Mistnost z IFC (IfcSpace): cislo, nazev, patro, pudorys a vyska. */
    public static final class Room {
        public String number = "", name = "";
        public int storey = -1;
        public double z0, z1, area, cx, cy;
        public double[] x = new double[0], y = new double[0];
        public boolean contains(double px, double py) {
            boolean in = false;
            for (int i = 0, j = x.length - 1; i < x.length; j = i++) if ((y[i] > py) != (y[j] > py) && px < (x[j] - x[i]) * (py - y[i]) / (y[j] - y[i]) + x[i]) in = !in;
            return in;
        }
    }
    public final List<Storey> storeys = new ArrayList<Storey>();
    public final List<Room> rooms = new ArrayList<Room>();
    public String address = "", title = "";
    public float minX, minY, minZ, maxX, maxY, maxZ;
    public String info = "";

    public int tris() { return col.length; }

    /**
     * Model bez označených oken a dveří (starší uložený model.bin, export bez názvů): rozpoznat je podle tvaru a barvy.
     * Samostatná tenká svislá deska (do 9 cm): světle modrá = sklo; jinak vysoká 1,7–2,7 m a široká 0,55–2,8 m = dveře.
     * Vrací true, když něco označil.
     */
    public boolean classifyOpenings() {
        int n = tris(); if (n == 0) return false;
        if (kind.length != n) kind = java.util.Arrays.copyOf(kind, n);
        for (byte k : kind) if (k == K_GLASS || k == K_DOOR) return false;          // už označené (IFC, názvy v GLB)
        int[] par = new int[n]; for (int i = 0; i < n; i++) par[i] = i;
        java.util.HashMap<Long, Integer> vx = new java.util.HashMap<Long, Integer>();
        for (int t = 0; t < n; t++) for (int k = 0; k < 3; k++) {
            int o = t * 9 + k * 3;
            long key = (Math.round(v[o] * 1000.0) * 73856093L) ^ (Math.round(v[o + 1] * 1000.0) * 19349663L) ^ (Math.round(v[o + 2] * 1000.0) * 83492791L) ^ (col[t] * 2654435761L);   // jen stejná barva (sklo vedle dveří zvlášť)
            Integer p = vx.get(key);
            if (p == null) vx.put(key, t); else { int a = t, b = p; while (par[a] != a) a = par[a] = par[par[a]]; while (par[b] != b) b = par[b] = par[par[b]]; if (a != b) par[a] = b; }
        }
        java.util.HashMap<Integer, double[]> cs = new java.util.HashMap<Integer, double[]>();   // x0 y0 z0 x1 y1 z1 r g b počet
        int[] ro = new int[n];
        for (int t = 0; t < n; t++) {
            int r = t; while (par[r] != r) r = par[r]; ro[t] = r;
            double[] c = cs.get(r); if (c == null) { c = new double[] { 1e9, 1e9, 1e9, -1e9, -1e9, -1e9, 0, 0, 0, 0 }; cs.put(r, c); }
            for (int k = 0; k < 3; k++) for (int a = 0; a < 3; a++) { double q = v[t * 9 + k * 3 + a]; c[a] = Math.min(c[a], q); c[3 + a] = Math.max(c[3 + a], q); }
            c[6] += (col[t] >> 16) & 255; c[7] += (col[t] >> 8) & 255; c[8] += col[t] & 255; c[9]++;
        }
        java.util.HashMap<Integer, Byte> kk = new java.util.HashMap<Integer, Byte>();
        for (java.util.Map.Entry<Integer, double[]> e : cs.entrySet()) {
            double[] c = e.getValue();
            double wx = c[3] - c[0], wy = c[4] - c[1], h = c[5] - c[2], th = Math.min(wx, wy), w = Math.max(wx, wy);
            if (th > 0.09 || h < 0.25 || w < 0.2) continue;                          // jen tenké svislé desky
            double r = c[6] / c[9], g = c[7] / c[9], b = c[8] / c[9];
            if (b >= 170 && b - r >= 40 && b >= g) kk.put(e.getKey(), K_GLASS);
            else if (h >= 1.7 && h <= 2.7 && w >= 0.55 && w <= 2.8) kk.put(e.getKey(), K_DOOR);
        }
        if (kk.isEmpty()) return false;
        for (int t = 0; t < n; t++) { Byte k = kk.get(ro[t]); if (k != null && kind[t] == K_SOLID) kind[t] = k; }
        return true;
    }

    /**
     * Odstraní terén (pozemek, mesh terénu exportovaný s domem): souvislá, převážně vodorovná plocha u úrovně země,
     * která přesahuje zdi domu aspoň na dvou stranách o víc než 1 m (nebo má 1,8× větší půdorys), a tenké (do 10 cm)
     * zpevněné plochy u země se středem mimo půdorys (chodník, cesta, parkování). Základová deska,
     * terasa ani střecha se neodstraní. Vrací počet odstraněných trojúhelníků.
     */
    public int removeTerrain() {
        int n = tris(); if (n < 4) return 0;
        // zdi: svislé plochy vysoké aspoň 1,8 m
        double wx0 = 1e9, wy0 = 1e9, wx1 = -1e9, wy1 = -1e9, wz0 = 1e9; int nw = 0;
        double[] nz = new double[n], ar = new double[n];
        for (int t = 0; t < n; t++) {
            int o = t * 9;
            double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], qx = v[o + 6] - v[o], qy = v[o + 7] - v[o + 1], qz = v[o + 8] - v[o + 2];
            double cx = uy * qz - uz * qy, cy = uz * qx - ux * qz, cz = ux * qy - uy * qx, l = Math.sqrt(cx * cx + cy * cy + cz * cz);
            ar[t] = l / 2; nz[t] = l < 1e-12 ? 0 : Math.abs(cz) / l;
            double z0 = Math.min(v[o + 2], Math.min(v[o + 5], v[o + 8])), z1 = Math.max(v[o + 2], Math.max(v[o + 5], v[o + 8]));
            if (nz[t] < 0.2 && z1 - z0 >= 1.8 && (kind.length <= t || kind[t] == K_SOLID)) {
                for (int k = 0; k < 3; k++) { wx0 = Math.min(wx0, v[o + k * 3]); wx1 = Math.max(wx1, v[o + k * 3]); wy0 = Math.min(wy0, v[o + k * 3 + 1]); wy1 = Math.max(wy1, v[o + k * 3 + 1]); }
                wz0 = Math.min(wz0, z0); nw++;
            }
        }
        if (nw < 4 || wx1 - wx0 < 2 || wy1 - wy0 < 2) return 0;
        // souvislé části (sdílené vrcholy, zaokrouhleno na 2 mm)
        int[] par = new int[n]; for (int i = 0; i < n; i++) par[i] = i;
        java.util.HashMap<Long, Integer> vx = new java.util.HashMap<Long, Integer>();
        for (int t = 0; t < n; t++) for (int k = 0; k < 3; k++) {
            int o = t * 9 + k * 3;
            long key = (Math.round(v[o] * 500.0) * 73856093L) ^ (Math.round(v[o + 1] * 500.0) * 19349663L) ^ (Math.round(v[o + 2] * 500.0) * 83492791L) ^ (col[t] * 2654435761L);   // jen stejná barva (zídka vedle chodníku zvlášť)
            Integer p = vx.get(key);
            if (p == null) vx.put(key, t); else { int a = t, b = p; while (par[a] != a) a = par[a] = par[par[a]]; while (par[b] != b) b = par[b] = par[par[b]]; if (a != b) par[a] = b; }
        }
        java.util.HashMap<Integer, double[]> cs = new java.util.HashMap<Integer, double[]>();   // x0 y0 z0 x1 y1 plocha vodorovná-plocha
        int[] rootOf = new int[n];
        for (int t = 0; t < n; t++) {
            int r = t; while (par[r] != r) r = par[r]; rootOf[t] = r;
            double[] c = cs.get(r); if (c == null) { c = new double[] { 1e9, 1e9, 1e9, -1e9, -1e9, 0, 0, 0, -1e9 }; cs.put(r, c); }
            int o = t * 9;
            for (int k = 0; k < 3; k++) { c[0] = Math.min(c[0], v[o + k * 3]); c[1] = Math.min(c[1], v[o + k * 3 + 1]); c[2] = Math.min(c[2], v[o + k * 3 + 2]); c[3] = Math.max(c[3], v[o + k * 3]); c[4] = Math.max(c[4], v[o + k * 3 + 1]); c[8] = Math.max(c[8], v[o + k * 3 + 2]); }
            c[5] += ar[t]; if (nz[t] > 0.5) c[6] += ar[t];
            if (kind.length > t && kind[t] != K_SOLID) c[7] = 1;                  // obsahuje dveře / sklo / schody / střechu – není to terén
        }
        java.util.HashSet<Integer> terr = new java.util.HashSet<Integer>();
        double wa = (wx1 - wx0) * (wy1 - wy0);
        for (java.util.Map.Entry<Integer, double[]> e : cs.entrySet()) {
            double[] c = e.getValue();
            if (c[7] != 0 || c[5] <= 0 || c[6] / c[5] < 0.6 || c[2] > wz0 + 0.6) continue;
            int sides = (c[0] < wx0 - 1.0 ? 1 : 0) + (c[3] > wx1 + 1.0 ? 1 : 0) + (c[1] < wy0 - 1.0 ? 1 : 0) + (c[4] > wy1 + 1.0 ? 1 : 0);
            double mx = (c[0] + c[3]) / 2, my = (c[1] + c[4]) / 2;
            boolean paving = c[8] - c[2] <= 0.10 && c[8] <= wz0 + 0.4 && !covered(mx, my, c[8] + 1.0, nz);   // chodník, zpevněná plocha, cesta, parkování: nad ní není dům
            if (sides >= 2 || (c[3] - c[0]) * (c[4] - c[1]) > 1.8 * wa || paving) terr.add(e.getKey());
        }
        if (terr.isEmpty()) return 0;
        int keep = 0; for (int t = 0; t < n; t++) if (!terr.contains(rootOf[t])) keep++;
        float[] nv = new float[keep * 9]; int[] nc = new int[keep]; byte[] nk = new byte[keep]; int j = 0;
        for (int t = 0; t < n; t++) {
            if (terr.contains(rootOf[t])) continue;
            System.arraycopy(v, t * 9, nv, j * 9, 9); nc[j] = col[t]; nk[j] = kind.length > t ? kind[t] : K_SOLID; j++;
        }
        v = nv; col = nc; kind = nk; group = null;
        if (edges != null) featureEdges();
        bounds();
        return n - keep;
    }

    /** Je nad bodem (x, y) výš než zMin nějaká vodorovná / šikmá plocha (strop, podlaha patra, střecha)? = bod je pod domem. */
    private boolean covered(double x, double y, double zMin, double[] nz) {
        for (int t = 0; t < tris(); t++) {
            if (nz[t] < 0.3) continue;
            int o = t * 9;
            if (Math.min(v[o + 2], Math.min(v[o + 5], v[o + 8])) < zMin) continue;
            double ax = v[o], ay = v[o + 1], bx = v[o + 3], by = v[o + 4], cx = v[o + 6], cy = v[o + 7];
            double d1 = (x - bx) * (ay - by) - (ax - bx) * (y - by), d2 = (x - cx) * (by - cy) - (bx - cx) * (y - cy), d3 = (x - ax) * (cy - ay) - (cx - ax) * (y - ay);
            boolean neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
            if (!(neg && pos)) return true;
        }
        return false;
    }

    /** Kopie geometrie (vlastní pole vrcholů – otevřené dveře), patra, místnosti a meze sdílené. */
    public PropModel copyGeometry() {
        PropModel m = new PropModel();
        m.v = v.clone(); m.col = col; m.kind = kind; m.edges = edges == null ? null : edges.clone(); m.group = group;
        m.storeys.addAll(storeys); m.rooms.addAll(rooms); m.address = address; m.title = title; m.info = info;
        m.minX = minX; m.minY = minY; m.minZ = minZ; m.maxX = maxX; m.maxY = maxY; m.maxZ = maxZ;
        return m;
    }

    // ------------------------------------------------------------ nacteni

    /** Podle pripony; zip = OBJ/GLTF s texturami uvnitr. unit: delka jednotky v m (0 = odhad z rozmeru). */
    public static PropModel load(String name, byte[] data, Tex tex, double unit, boolean yUp) throws Exception {
        String n = name.toLowerCase(Locale.ROOT);
        Raw r;
        if (n.endsWith(".zip")) r = zip(data, tex, yUp);
        else if (n.endsWith(".glb") || isGlb(data)) r = glb(data, tex);
        else if (n.endsWith(".gltf")) r = gltf(new String(data, "UTF-8"), null, "", null, tex);
        else if (n.endsWith(".stl")) r = stl(data);
        else if (n.endsWith(".ifc")) r = Ifc.parse(new String(data, "ISO-8859-1"));
        else if (n.endsWith(".obj")) r = obj(new String(data, "UTF-8"), null, null, tex);
        else throw new Exception("Nepodporovaný formát (IFC, GLB, glTF, OBJ, STL, ZIP)");
        if (r.yUp == null) r.yUp = yUp;
        return r.finish(unit);
    }

    static boolean isGlb(byte[] d) { return d.length > 12 && d[0] == 'g' && d[1] == 'l' && d[2] == 'T' && d[3] == 'F'; }

    /** Surova data pred prevodem jednotek a os. */
    static final class Raw {
        final List<float[]> tri = new ArrayList<float[]>();
        final List<Integer> col = new ArrayList<Integer>();
        final List<Byte> kind = new ArrayList<Byte>();
        final List<Storey> storeys = new ArrayList<Storey>();
        final List<Room> rooms = new ArrayList<Room>();
        String address = "", title = "";
        Boolean yUp;
        String fmt = "";
        double unitHint;                                       // jednotka ze souboru (IFC), 0 = nevi
        void add(float[] a, float[] b, float[] c, int color) { add(a, b, c, color, K_SOLID); }
        void add(float[] a, float[] b, float[] c, int color, byte k) {
            tri.add(new float[] { a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2] });
            col.add(color); kind.add(k);
        }

        PropModel finish(double unit) throws Exception {
            if (tri.isEmpty()) throw new Exception("Soubor neobsahuje žádné plochy");
            PropModel m = new PropModel();
            int n = tri.size();
            m.v = new float[n * 9]; m.col = new int[n]; m.kind = new byte[n];
            float x0 = Float.MAX_VALUE, y0 = x0, z0 = x0, x1 = -x0, y1 = -x0, z1 = -x0;
            for (int i = 0; i < n; i++) {
                float[] t = tri.get(i);
                for (int k = 0; k < 3; k++) {
                    float x = t[k * 3], y = t[k * 3 + 1], z = t[k * 3 + 2];
                    float X = x, Y = yUp ? -z : y, Z = yUp ? y : z;           // Y nahoru -> Z nahoru (pravotocive)
                    m.v[i * 9 + k * 3] = X; m.v[i * 9 + k * 3 + 1] = Y; m.v[i * 9 + k * 3 + 2] = Z;
                    x0 = Math.min(x0, X); x1 = Math.max(x1, X); y0 = Math.min(y0, Y); y1 = Math.max(y1, Y); z0 = Math.min(z0, Z); z1 = Math.max(z1, Z);
                }
                m.col[i] = col.get(i); m.kind[i] = kind.get(i);
            }
            double ext = Math.max(x1 - x0, Math.max(y1 - y0, z1 - z0));
            if (unit <= 0 && unitHint > 0) unit = unitHint;
            double s = unit > 0 ? unit : ext > 2000 ? 0.001 : ext > 300 ? 0.01 : 1;   // mm / cm / m podle velikosti domu
            float cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
            for (int i = 0; i < m.v.length; i += 3) {
                m.v[i] = (float) ((m.v[i] - cx) * s); m.v[i + 1] = (float) ((m.v[i + 1] - cy) * s); m.v[i + 2] = (float) ((m.v[i + 2] - z0) * s);
            }
            m.bounds();
            for (Storey st : storeys) { st.z = (st.z - z0) * s; m.storeys.add(st); }    // vysky v souradnicich modelu (IFC uz v Z nahoru)
            for (Room rm : rooms) {
                for (int i = 0; i < rm.x.length; i++) { rm.x[i] = (rm.x[i] - cx) * s; rm.y[i] = (rm.y[i] - cy) * s; }
                rm.z0 = (rm.z0 - z0) * s; rm.z1 = (rm.z1 - z0) * s; rm.cx = (rm.cx - cx) * s; rm.cy = (rm.cy - cy) * s;
                m.rooms.add(rm);
            }
            m.address = address; m.title = title;
            m.info = String.format(Locale.US, "%s · %d trojúhelníků · %.1f × %.1f × %.1f m%s", fmt, n, m.maxX - m.minX, m.maxY - m.minY, m.maxZ - m.minZ,
                    unit > 0 ? "" : s == 1 ? " (jednotky: m)" : s == 0.01 ? " (jednotky: cm)" : " (jednotky: mm)");
            return m;
        }
    }

    void bounds() {
        minX = minY = minZ = Float.MAX_VALUE; maxX = maxY = maxZ = -Float.MAX_VALUE;
        for (int i = 0; i < v.length; i += 3) {
            minX = Math.min(minX, v[i]); maxX = Math.max(maxX, v[i]); minY = Math.min(minY, v[i + 1]); maxY = Math.max(maxY, v[i + 1]);
            minZ = Math.min(minZ, v[i + 2]); maxZ = Math.max(maxZ, v[i + 2]);
        }
    }

    // ------------------------------------------------------------ STL

    static Raw stl(byte[] d) throws Exception {
        Raw r = new Raw(); r.fmt = "STL"; r.yUp = false;
        String head = new String(d, 0, Math.min(d.length, 256), "US-ASCII");
        boolean ascii = head.trim().startsWith("solid") && new String(d, 0, Math.min(d.length, 2048), "US-ASCII").contains("facet");
        int gray = 0xFFBDBDBD;
        if (ascii) {
            List<float[]> p = new ArrayList<float[]>();
            for (String l : new String(d, "US-ASCII").split("\n")) {
                l = l.trim();
                if (l.startsWith("vertex")) { String[] f = l.split("\\s+"); p.add(new float[] { Float.parseFloat(f[1]), Float.parseFloat(f[2]), Float.parseFloat(f[3]) }); }
                if (l.startsWith("endfacet") && p.size() >= 3) { r.add(p.get(0), p.get(1), p.get(2), gray); p.clear(); }
            }
        } else {
            ByteBuffer b = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN);
            int n = b.getInt(80);
            if (84 + (long) n * 50 > d.length) throw new Exception("STL je poškozený");
            for (int i = 0; i < n; i++) {
                int o = 84 + i * 50 + 12;
                float[][] q = new float[3][];
                for (int k = 0; k < 3; k++) q[k] = new float[] { b.getFloat(o + k * 12), b.getFloat(o + k * 12 + 4), b.getFloat(o + k * 12 + 8) };
                int a = b.getShort(84 + i * 50 + 48) & 0xFFFF, c = gray;
                if ((a & 0x8000) != 0) c = 0xFF000000 | ((a & 31) << 19) | (((a >> 5) & 31) << 11) | (((a >> 10) & 31) << 3);   // barva VisCAM
                r.add(q[0], q[1], q[2], c);
            }
        }
        return r;
    }

    // ------------------------------------------------------------ OBJ

    static Raw obj(String text, Map<String, byte[]> files, String base, Tex tex) throws Exception {
        Raw r = new Raw(); r.fmt = "OBJ";
        List<float[]> vs = new ArrayList<float[]>(), vt = new ArrayList<float[]>();
        Map<String, Mat> mats = new HashMap<String, Mat>();
        Mat cur = new Mat();
        for (String l0 : text.split("\n")) {
            String l = l0.trim();
            if (l.length() < 2 || l.charAt(0) == '#') continue;
            String[] f = l.split("\\s+");
            if (f[0].equals("v") && f.length >= 4) vs.add(new float[] { Float.parseFloat(f[1]), Float.parseFloat(f[2]), Float.parseFloat(f[3]) });
            else if (f[0].equals("vt") && f.length >= 3) vt.add(new float[] { Float.parseFloat(f[1]), Float.parseFloat(f[2]) });
            else if (f[0].equals("mtllib") && files != null) {
                byte[] m = find(files, base, l.substring(7).trim());
                if (m != null) mtl(new String(m, "UTF-8"), mats, files, base, tex);
            } else if (f[0].equals("usemtl")) { Mat m = mats.get(l.substring(6).trim()); if (m == null) { m = new Mat(); m.name = l.substring(6).trim(); mats.put(m.name, m); } cur = m; }
            else if (f[0].equals("f") && f.length >= 4) {
                int n = f.length - 1;
                int[] vi = new int[n], ti = new int[n];
                for (int i = 0; i < n; i++) {
                    String[] p = f[i + 1].split("/");
                    int a = Integer.parseInt(p[0]); vi[i] = a < 0 ? vs.size() + a : a - 1;
                    ti[i] = p.length > 1 && p[1].length() > 0 ? (Integer.parseInt(p[1]) < 0 ? vt.size() + Integer.parseInt(p[1]) : Integer.parseInt(p[1]) - 1) : -1;
                }
                for (int i = 1; i + 1 < n; i++) {                        // vejir
                    int color = cur.color;
                    if (cur.px != null && ti[0] >= 0 && ti[i] >= 0 && ti[i + 1] >= 0 && ti[i + 1] < vt.size()) {
                        float u = (vt.get(ti[0])[0] + vt.get(ti[i])[0] + vt.get(ti[i + 1])[0]) / 3, w = (vt.get(ti[0])[1] + vt.get(ti[i])[1] + vt.get(ti[i + 1])[1]) / 3;
                        color = cur.sample(u, 1 - w);
                    }
                    r.add(vs.get(vi[0]), vs.get(vi[i]), vs.get(vi[i + 1]), color, cur.kind());
                }
            }
        }
        return r;
    }

    static final class Mat {
        int color = 0xFFBDBDBD;
        int[] px; int w, h;
        String name = ""; float alpha = 1f; boolean transmit;
        /** Druh plochy podle materialu: sklo (pruhledny / jmeno okna, skla), dvere (jmeno), jinak pevna. */
        byte kind() {
            String n = name.toLowerCase(Locale.ROOT);
            boolean frame = n.contains("frame") || n.contains("ram") || n.contains("rám") || n.contains("zarub") || n.contains("zárub") || n.contains("parapet") || n.contains("sill");
            boolean door = n.contains("door") || n.contains("dver") || n.contains("dveř") || n.contains("dvír") || n.contains("dvir") || n.contains("tür") || n.contains("tuer");
            boolean glass = n.contains("glass") || n.contains("glas") || n.contains("sklo") || n.contains("sklen") || n.contains("window") || n.contains("okno") || n.contains("okna")
                || n.contains("glazing") || n.contains("vitr");
            if (door && !frame) return K_DOOR;
            if (!frame && (glass || alpha < 0.9f || transmit)) return K_GLASS;
            return K_SOLID;
        }
        int sample(float u, float v) {
            if (px == null) return color;
            u -= Math.floor(u); v -= Math.floor(v);
            int x = Math.min(w - 1, (int) (u * w)), y = Math.min(h - 1, (int) (v * h));
            int c = px[y * w + x];
            return 0xFF000000 | mul(c, color);
        }
    }

    static int mul(int a, int b) {
        int r = ((a >> 16) & 255) * ((b >> 16) & 255) / 255, g = ((a >> 8) & 255) * ((b >> 8) & 255) / 255, bl = (a & 255) * (b & 255) / 255;
        return (r << 16) | (g << 8) | bl;
    }

    static void mtl(String text, Map<String, Mat> mats, Map<String, byte[]> files, String base, Tex tex) {
        Mat m = null;
        for (String l0 : text.split("\n")) {
            String l = l0.trim();
            String[] f = l.split("\\s+");
            if (f[0].equals("newmtl")) { m = new Mat(); m.name = l.substring(6).trim(); mats.put(m.name, m); }
            else if (m != null && f[0].equals("d") && f.length >= 2) { try { m.alpha = Float.parseFloat(f[1]); } catch (Exception ignored) { } }
            else if (m != null && f[0].equals("Tr") && f.length >= 2) { try { m.alpha = 1f - Float.parseFloat(f[1]); } catch (Exception ignored) { } }
            else if (m != null && f[0].equals("Kd") && f.length >= 4) m.color = rgb(Float.parseFloat(f[1]), Float.parseFloat(f[2]), Float.parseFloat(f[3]));
            else if (m != null && f[0].equals("map_Kd") && tex != null) {
                byte[] img = find(files, base, f[f.length - 1]);
                if (img != null) { int[] wh = new int[2]; m.px = tex.decode(img, wh); m.w = wh[0]; m.h = wh[1]; if (m.px != null && m.color == 0xFFBDBDBD) m.color = 0xFFFFFFFF; }
            }
        }
    }

    static int rgb(double r, double g, double b) {
        return 0xFF000000 | ((int) Math.round(Math.max(0, Math.min(1, r)) * 255) << 16) | ((int) Math.round(Math.max(0, Math.min(1, g)) * 255) << 8) | (int) Math.round(Math.max(0, Math.min(1, b)) * 255);
    }

    static byte[] find(Map<String, byte[]> files, String base, String rel) {
        if (files == null) return null;
        rel = rel.replace('\\', '/');
        byte[] b = files.get((base + rel).toLowerCase(Locale.ROOT));
        if (b != null) return b;
        String nm = rel.substring(rel.lastIndexOf('/') + 1).toLowerCase(Locale.ROOT);
        for (Map.Entry<String, byte[]> e : files.entrySet()) if (e.getKey().endsWith("/" + nm) || e.getKey().equals(nm)) return e.getValue();
        return null;
    }

    // ------------------------------------------------------------ ZIP

    static Raw zip(byte[] data, Tex tex, boolean yUp) throws Exception {
        Map<String, byte[]> files = new HashMap<String, byte[]>();
        ZipInputStream z = new ZipInputStream(new java.io.ByteArrayInputStream(data));
        ZipEntry e;
        long total = 0;
        while ((e = z.getNextEntry()) != null) {
            if (e.isDirectory()) continue;
            byte[] b = readAll(z, 400L << 20);
            total += b.length;
            if (total > 600L << 20) throw new Exception("ZIP je příliš velký");
            files.put(e.getName().replace('\\', '/').toLowerCase(Locale.ROOT), b);
        }
        for (String ext : new String[] { ".glb", ".gltf", ".obj", ".stl" })
            for (Map.Entry<String, byte[]> f : files.entrySet()) {
                if (!f.getKey().endsWith(ext)) continue;
                String base = f.getKey().substring(0, f.getKey().lastIndexOf('/') + 1);
                if (ext.equals(".glb")) return glb(f.getValue(), tex);
                if (ext.equals(".gltf")) return gltf(new String(f.getValue(), "UTF-8"), files, base, tex);
                if (ext.equals(".obj")) return obj(new String(f.getValue(), "UTF-8"), files, base, tex);
                return stl(f.getValue());
            }
        throw new Exception("V ZIPu není model (GLB, glTF, OBJ, STL)");
    }

    public static byte[] readAll(InputStream in, long max) throws Exception {
        ByteArrayOutputStream o = new ByteArrayOutputStream();
        byte[] b = new byte[65536];
        int n;
        while ((n = in.read(b)) > 0) { o.write(b, 0, n); if (o.size() > max) throw new Exception("Soubor je příliš velký"); }
        return o.toByteArray();
    }

    // ------------------------------------------------------------ glTF 2.0

    static Raw glb(byte[] d, Tex tex) throws Exception {
        ByteBuffer b = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN);
        if (!isGlb(d)) throw new Exception("Není GLB");
        int len = Math.min(d.length, b.getInt(8)), o = 12;
        String json = null; byte[] bin = null;
        while (o + 8 <= len) {
            int cl = b.getInt(o), ct = b.getInt(o + 4);
            if (ct == 0x4E4F534A) json = new String(d, o + 8, cl, "UTF-8");
            else if (ct == 0x004E4942) { bin = new byte[cl]; System.arraycopy(d, o + 8, bin, 0, cl); }
            o += 8 + cl;
        }
        if (json == null) throw new Exception("GLB bez JSON");
        Raw r = gltf(json, null, bin, tex);
        r.fmt = "GLB";
        return r;
    }

    static Raw gltf(String json, Map<String, byte[]> files, byte[] glbBin, Tex tex) throws Exception { return gltf(json, files, "", glbBin, tex); }

    static Raw gltf(String json, Map<String, byte[]> files, String base, Tex tex) throws Exception { return gltf(json, files, base, null, tex); }

    static Raw gltf(String json, Map<String, byte[]> files, String base, byte[] glbBin, Tex tex) throws Exception {
        Raw r = new Raw(); r.fmt = "glTF"; r.yUp = true;                  // glTF je vzdy Y nahoru, metry
        JSONObject g = new JSONObject(json);
        JSONArray ext = g.optJSONArray("extensionsRequired");
        for (int i = 0; ext != null && i < ext.length(); i++) {
            String e = ext.optString(i);
            if (e.contains("draco") || e.contains("meshopt")) throw new Exception("Komprimovaný glTF (" + e + ") není podporovaný – exportuj bez komprese");
        }
        JSONArray bufs = g.optJSONArray("buffers");
        byte[][] buf = new byte[bufs == null ? 0 : bufs.length()][];
        for (int i = 0; i < buf.length; i++) {
            JSONObject bo = bufs.getJSONObject(i);
            String uri = bo.optString("uri", "");
            if (uri.length() == 0) buf[i] = glbBin;
            else if (uri.startsWith("data:")) buf[i] = b64(uri.substring(uri.indexOf(',') + 1));
            else buf[i] = find(files, base, java.net.URLDecoder.decode(uri, "UTF-8"));
            if (buf[i] == null) throw new Exception("Chybí data modelu: " + (uri.length() > 0 ? uri : "BIN"));
        }
        JSONArray acc = g.optJSONArray("accessors"), views = g.optJSONArray("bufferViews"), meshes = g.optJSONArray("meshes"), nodes = g.optJSONArray("nodes");
        JSONArray mats = g.optJSONArray("materials"), texs = g.optJSONArray("textures"), imgs = g.optJSONArray("images");
        if (meshes == null) throw new Exception("glTF bez sítí");
        // materialy: barva a textura
        Mat[] mt = new Mat[mats == null ? 0 : mats.length()];
        Map<Integer, Mat> imgCache = new HashMap<Integer, Mat>();
        for (int i = 0; i < mt.length; i++) {
            mt[i] = new Mat();
            JSONObject mj = mats.getJSONObject(i);
            mt[i].name = mj.optString("name", "");
            JSONObject mext = mj.optJSONObject("extensions");
            if (mext != null && mext.optJSONObject("KHR_materials_transmission") != null && mext.optJSONObject("KHR_materials_transmission").optDouble("transmissionFactor", 0) > 0.3) mt[i].transmit = true;
            JSONObject pbr = mj.optJSONObject("pbrMetallicRoughness");
            if (pbr == null) continue;
            JSONArray f = pbr.optJSONArray("baseColorFactor");
            if (f != null && "BLEND".equals(mj.optString("alphaMode"))) mt[i].alpha = (float) f.optDouble(3, 1);
            if (f != null) mt[i].color = rgb(f.optDouble(0, 1), f.optDouble(1, 1), f.optDouble(2, 1));
            else mt[i].color = 0xFFFFFFFF;
            JSONObject bt = pbr.optJSONObject("baseColorTexture");
            if (bt != null && tex != null && texs != null && imgs != null) {
                int src = texs.getJSONObject(bt.optInt("index")).optInt("source", -1);
                if (src >= 0) {
                    Mat im = imgCache.get(src);
                    if (im == null) {
                        im = new Mat();
                        JSONObject io = imgs.getJSONObject(src);
                        byte[] data = null;
                        if (io.has("bufferView")) data = view(buf, views.getJSONObject(io.getInt("bufferView")));
                        else if (io.optString("uri").startsWith("data:")) data = b64(io.optString("uri").substring(io.optString("uri").indexOf(',') + 1));
                        else if (io.has("uri")) data = find(files, base, java.net.URLDecoder.decode(io.optString("uri"), "UTF-8"));
                        if (data != null) { int[] wh = new int[2]; im.px = tex.decode(data, wh); im.w = wh[0]; im.h = wh[1]; }
                        imgCache.put(src, im);
                    }
                    mt[i].px = im.px; mt[i].w = im.w; mt[i].h = im.h;
                }
            }
        }
        // sceny: uzly s transformaci (matice nebo TRS), rekurzivne
        List<Integer> roots = new ArrayList<Integer>();
        JSONArray scenes = g.optJSONArray("scenes");
        if (scenes != null && scenes.length() > 0) {
            JSONArray rn = scenes.getJSONObject(g.optInt("scene", 0)).optJSONArray("nodes");
            for (int i = 0; rn != null && i < rn.length(); i++) roots.add(rn.getInt(i));
        } else if (nodes != null) for (int i = 0; i < nodes.length(); i++) roots.add(i);
        if (nodes == null || roots.isEmpty()) { for (int i = 0; i < meshes.length(); i++) mesh(r, meshes.getJSONObject(i), ident(), acc, views, buf, mt, meshes.getJSONObject(i).optString("name", "")); }
        else for (int ri : roots) node(r, nodes, ri, ident(), meshes, acc, views, buf, mt, 0);
        return r;
    }

    private static void node(Raw r, JSONArray nodes, int i, double[] parent, JSONArray meshes, JSONArray acc, JSONArray views, byte[][] buf, Mat[] mt, int depth) throws Exception {
        if (depth > 64) return;
        JSONObject n = nodes.getJSONObject(i);
        double[] m = mulM(parent, local(n));
        if (n.has("mesh")) { JSONObject me = meshes.getJSONObject(n.getInt("mesh")); mesh(r, me, m, acc, views, buf, mt, n.optString("name", "") + " " + me.optString("name", "")); }
        JSONArray ch = n.optJSONArray("children");
        for (int k = 0; ch != null && k < ch.length(); k++) node(r, nodes, ch.getInt(k), m, meshes, acc, views, buf, mt, depth + 1);
    }

    /** Druh podle názvu uzlu / sítě (export z IFC: IfcDoor_…, IfcWindow_…; ruční: dvere, sklo, teren…): NAME_* */
    static final int NAME_NONE = 0, NAME_DOOR = 1, NAME_WINDOW = 2, NAME_TERRAIN = 3;
    static int nameKind(String name) {
        String n = name.toLowerCase(Locale.ROOT);
        if (n.contains("ifcsite") || n.contains("ifcgeographic") || n.contains("teren") || n.contains("terén") || n.contains("terrain") || n.contains("zpevn")
            || n.contains("komunikac") || n.contains("parkov") || n.contains("chodník") || n.contains("chodnik") || n.contains("silnic") || n.contains("pozemek")
            || n.contains("trávník") || n.contains("travnik") || n.contains("zahrad")) return NAME_TERRAIN;
        if (n.contains("ifcdoor") || n.contains("dveř") || n.contains("dver") || n.contains("door") || n.contains("vrata")) return NAME_DOOR;
        if (n.contains("ifcwindow") || n.contains("okno") || n.contains("okna") || n.contains("window") || n.contains("světlík") || n.contains("svetlik") || n.contains("sklo")) return NAME_WINDOW;
        return NAME_NONE;
    }

    private static void mesh(Raw r, JSONObject mesh, double[] m, JSONArray acc, JSONArray views, byte[][] buf, Mat[] mt, String ctxName) throws Exception {
        int nk = nameKind(ctxName);
        if (nk == NAME_TERRAIN) return;                                     // terén / zpevněné plochy z exportu: dům stojí na terénu simulace
        JSONArray prims = mesh.optJSONArray("primitives");
        for (int p = 0; prims != null && p < prims.length(); p++) {
            JSONObject pr = prims.getJSONObject(p);
            int mode = pr.optInt("mode", 4);
            if (mode != 4 && mode != 5 && mode != 6) continue;              // jen plochy
            JSONObject at = pr.getJSONObject("attributes");
            if (!at.has("POSITION")) continue;
            float[] pos = floats(acc.getJSONObject(at.getInt("POSITION")), views, buf, 3);
            float[] uv = at.has("TEXCOORD_0") ? floats(acc.getJSONObject(at.getInt("TEXCOORD_0")), views, buf, 2) : null;
            float[] vc = at.has("COLOR_0") ? floats(acc.getJSONObject(at.getInt("COLOR_0")), views, buf, -1) : null;
            int vcN = at.has("COLOR_0") ? ("VEC4".equals(acc.getJSONObject(at.getInt("COLOR_0")).optString("type")) ? 4 : 3) : 0;
            int nv = pos.length / 3;
            int[] idx;
            if (pr.has("indices")) idx = ints(acc.getJSONObject(pr.getInt("indices")), views, buf);
            else { idx = new int[nv]; for (int i = 0; i < nv; i++) idx[i] = i; }
            if (mode == 5 || mode == 6) {                                     // pas / vejir -> trojuhelniky
                List<Integer> t = new ArrayList<Integer>();
                for (int i = 2; i < idx.length; i++) {
                    if (mode == 5) { if (i % 2 == 0) { t.add(idx[i - 2]); t.add(idx[i - 1]); } else { t.add(idx[i - 1]); t.add(idx[i - 2]); } t.add(idx[i]); }
                    else { t.add(idx[0]); t.add(idx[i - 1]); t.add(idx[i]); }
                }
                idx = new int[t.size()]; for (int i = 0; i < idx.length; i++) idx[i] = t.get(i);
            }
            Mat mat = pr.has("material") && pr.getInt("material") < mt.length ? mt[pr.getInt("material")] : new Mat();
            float[][] q = new float[3][3];
            for (int i = 0; i + 2 < idx.length; i += 3) {
                for (int k = 0; k < 3; k++) {
                    int a = idx[i + k];
                    if (a < 0 || a >= nv) { a = 0; }
                    double x = pos[a * 3], y = pos[a * 3 + 1], z = pos[a * 3 + 2];
                    q[k] = new float[] { (float) (m[0] * x + m[4] * y + m[8] * z + m[12]), (float) (m[1] * x + m[5] * y + m[9] * z + m[13]), (float) (m[2] * x + m[6] * y + m[10] * z + m[14]) };
                }
                int color = mat.color;
                int a = idx[i], b = idx[i + 1], c = idx[i + 2];
                if (uv != null && mat.px != null && a < nv && b < nv && c < nv) color = mat.sample((uv[a * 2] + uv[b * 2] + uv[c * 2]) / 3, (uv[a * 2 + 1] + uv[b * 2 + 1] + uv[c * 2 + 1]) / 3);
                else if (vc != null && a < nv && b < nv && c < nv) color = 0xFF000000 | mul(rgb((vc[a * vcN] + vc[b * vcN] + vc[c * vcN]) / 3, (vc[a * vcN + 1] + vc[b * vcN + 1] + vc[c * vcN + 1]) / 3, (vc[a * vcN + 2] + vc[b * vcN + 2] + vc[c * vcN + 2]) / 3), color);
                byte kk = mat.kind();
                if (nk == NAME_DOOR && kk != K_GLASS) kk = K_DOOR;                  // IfcDoor_… (materiál bez jména)
                else if (nk == NAME_WINDOW) kk = (kk == K_GLASS || mat.alpha < 0.9f || nameKind(mat.name) == NAME_WINDOW) ? K_GLASS : K_SOLID;   // okno: sklo ano, rám ne
                if (det(m) < 0) r.add(q[0], q[2], q[1], color, kk); else r.add(q[0], q[1], q[2], color, kk);
            }
        }
    }

    private static double det(double[] m) { return m[0] * (m[5] * m[10] - m[9] * m[6]) - m[4] * (m[1] * m[10] - m[9] * m[2]) + m[8] * (m[1] * m[6] - m[5] * m[2]); }

    static double[] ident() { return new double[] { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 }; }

    /** Matice uzlu (sloupcove jako glTF). */
    static double[] local(JSONObject n) {
        JSONArray mm = n.optJSONArray("matrix");
        if (mm != null && mm.length() == 16) { double[] m = new double[16]; for (int i = 0; i < 16; i++) m[i] = mm.optDouble(i); return m; }
        JSONArray t = n.optJSONArray("translation"), rq = n.optJSONArray("rotation"), s = n.optJSONArray("scale");
        double tx = t != null ? t.optDouble(0) : 0, ty = t != null ? t.optDouble(1) : 0, tz = t != null ? t.optDouble(2) : 0;
        double qx = rq != null ? rq.optDouble(0) : 0, qy = rq != null ? rq.optDouble(1) : 0, qz = rq != null ? rq.optDouble(2) : 0, qw = rq != null ? rq.optDouble(3) : 1;
        double sx = s != null ? s.optDouble(0) : 1, sy = s != null ? s.optDouble(1) : 1, sz = s != null ? s.optDouble(2) : 1;
        double[] m = {
                (1 - 2 * (qy * qy + qz * qz)) * sx, (2 * (qx * qy + qz * qw)) * sx, (2 * (qx * qz - qy * qw)) * sx, 0,
                (2 * (qx * qy - qz * qw)) * sy, (1 - 2 * (qx * qx + qz * qz)) * sy, (2 * (qy * qz + qx * qw)) * sy, 0,
                (2 * (qx * qz + qy * qw)) * sz, (2 * (qy * qz - qx * qw)) * sz, (1 - 2 * (qx * qx + qy * qy)) * sz, 0,
                tx, ty, tz, 1 };
        return m;
    }

    static double[] mulM(double[] a, double[] b) {
        double[] o = new double[16];
        for (int c = 0; c < 4; c++) for (int r = 0; r < 4; r++) { double s = 0; for (int k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k]; o[c * 4 + r] = s; }
        return o;
    }

    private static byte[] view(byte[][] buf, JSONObject bv) {
        byte[] b = buf[bv.optInt("buffer")];
        int off = bv.optInt("byteOffset", 0), len = bv.optInt("byteLength");
        byte[] o = new byte[len];
        System.arraycopy(b, off, o, 0, len);
        return o;
    }

    private static int compSize(int ct) { return ct == 5126 || ct == 5125 ? 4 : ct == 5123 || ct == 5122 ? 2 : 1; }

    private static int compCount(String type) {
        return "SCALAR".equals(type) ? 1 : "VEC2".equals(type) ? 2 : "VEC3".equals(type) ? 3 : "VEC4".equals(type) ? 4 : "MAT4".equals(type) ? 16 : 1;
    }

    /** Akcesor -> float[] (normalizovane celociselne slozky do 0..1). want = pocet slozek (-1 = podle typu). */
    private static float[] floats(JSONObject a, JSONArray views, byte[][] buf, int want) throws Exception {
        int cnt = a.getInt("count"), ct = a.getInt("componentType"), nc = compCount(a.optString("type"));
        float[] out = new float[cnt * nc];
        if (!a.has("bufferView")) return out;
        JSONObject bv = views.getJSONObject(a.getInt("bufferView"));
        ByteBuffer b = ByteBuffer.wrap(buf[bv.optInt("buffer")]).order(ByteOrder.LITTLE_ENDIAN);
        int base = bv.optInt("byteOffset", 0) + a.optInt("byteOffset", 0), cs = compSize(ct), stride = bv.optInt("byteStride", 0);
        if (stride == 0) stride = cs * nc;
        boolean norm = a.optBoolean("normalized", false);
        for (int i = 0; i < cnt; i++) for (int k = 0; k < nc; k++) {
            int o = base + i * stride + k * cs;
            float v;
            switch (ct) {
                case 5126: v = b.getFloat(o); break;
                case 5123: v = b.getShort(o) & 0xFFFF; if (norm) v /= 65535f; break;
                case 5122: v = b.getShort(o); if (norm) v = Math.max(-1, v / 32767f); break;
                case 5121: v = b.get(o) & 0xFF; if (norm) v /= 255f; break;
                case 5120: v = b.get(o); if (norm) v = Math.max(-1, v / 127f); break;
                default: v = b.getInt(o);
            }
            out[i * nc + k] = v;
        }
        return out;
    }

    private static int[] ints(JSONObject a, JSONArray views, byte[][] buf) throws Exception {
        int cnt = a.getInt("count"), ct = a.getInt("componentType");
        JSONObject bv = views.getJSONObject(a.getInt("bufferView"));
        ByteBuffer b = ByteBuffer.wrap(buf[bv.optInt("buffer")]).order(ByteOrder.LITTLE_ENDIAN);
        int base = bv.optInt("byteOffset", 0) + a.optInt("byteOffset", 0), cs = compSize(ct);
        int[] out = new int[cnt];
        for (int i = 0; i < cnt; i++) {
            int o = base + i * cs;
            out[i] = ct == 5125 ? b.getInt(o) : ct == 5123 ? b.getShort(o) & 0xFFFF : b.get(o) & 0xFF;
        }
        return out;
    }

    static byte[] b64(String s) {
        String A = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        ByteArrayOutputStream o = new ByteArrayOutputStream();
        int acc = 0, bits = 0;
        for (int i = 0; i < s.length(); i++) {
            int v = A.indexOf(s.charAt(i));
            if (v < 0) continue;
            acc = (acc << 6) | v; bits += 6;
            if (bits >= 8) { bits -= 8; o.write((acc >> bits) & 255); }
        }
        return o.toByteArray();
    }

    // ------------------------------------------------------------ zjednoduseni, patra, pudorys

    /** Zjednodusena kopie: shlukovani vrcholu do krychli (velikost se hleda, aby trojuhelniku bylo nejvys max). */
    public PropModel simplify(int max) {
        if (tris() <= max) return this;
        double ext = Math.max(maxX - minX, Math.max(maxY - minY, maxZ - minZ));
        double lo = ext / 4000, hi = ext / 4;
        PropModel best = null;
        for (int it = 0; it < 14; it++) {
            double cell = Math.sqrt(lo * hi);
            PropModel m = cluster(cell);
            if (m.tris() > max) lo = cell; else { best = m; hi = cell; }
        }
        if (best == null) best = cluster(hi);
        best.info = info;
        return best;
    }

    private PropModel cluster(double cell) {
        Map<Long, float[]> rep = new HashMap<Long, float[]>();
        Map<Long, int[]> cnt = new HashMap<Long, int[]>();
        int n = tris();
        long[] key = new long[n * 3];
        for (int i = 0; i < n * 3; i++) {
            float x = v[i * 3], y = v[i * 3 + 1], z = v[i * 3 + 2];
            long k = (((long) Math.floor((x - minX) / cell)) & 0x1FFFFF) << 42 | (((long) Math.floor((y - minY) / cell)) & 0x1FFFFF) << 21 | (((long) Math.floor((z - minZ) / cell)) & 0x1FFFFF);
            key[i] = k;
            float[] s = rep.get(k);
            if (s == null) { s = new float[3]; rep.put(k, s); cnt.put(k, new int[1]); }
            s[0] += x; s[1] += y; s[2] += z; cnt.get(k)[0]++;
        }
        for (Map.Entry<Long, float[]> e : rep.entrySet()) { int c = cnt.get(e.getKey())[0]; float[] s = e.getValue(); s[0] /= c; s[1] /= c; s[2] /= c; }
        List<float[]> tv = new ArrayList<float[]>();
        List<Integer> tc = new ArrayList<Integer>();
        List<Byte> tk = new ArrayList<Byte>();
        java.util.HashSet<String> seen = new java.util.HashSet<String>();
        for (int i = 0; i < n; i++) {
            long a = key[i * 3], b = key[i * 3 + 1], c = key[i * 3 + 2];
            if (a == b || b == c || a == c) continue;
            long lo2 = Math.min(a, Math.min(b, c)), hi2 = Math.max(a, Math.max(b, c)), mid = a + b + c - lo2 - hi2;
            if (!seen.add(lo2 + ":" + mid + ":" + hi2 + ":" + (crossZ(a, b, c, rep) > 0))) continue;
            float[] A = rep.get(a), B = rep.get(b), C = rep.get(c);
            tv.add(new float[] { A[0], A[1], A[2], B[0], B[1], B[2], C[0], C[1], C[2] });
            tc.add(col[i]); tk.add(kind.length > i ? kind[i] : K_SOLID);
        }
        PropModel m = new PropModel();
        m.v = new float[tv.size() * 9]; m.col = new int[tv.size()]; m.kind = new byte[tv.size()];
        for (int i = 0; i < tv.size(); i++) { System.arraycopy(tv.get(i), 0, m.v, i * 9, 9); m.col[i] = tc.get(i); m.kind[i] = tk.get(i); }
        m.bounds();
        m.storeys.addAll(storeys); m.rooms.addAll(rooms); m.address = address; m.title = title;
        return m;
    }

    private static double crossZ(long a, long b, long c, Map<Long, float[]> rep) {
        float[] A = rep.get(a), B = rep.get(b), C = rep.get(c);
        double ux = B[0] - A[0], uy = B[1] - A[1], uz = B[2] - A[2], wx = C[0] - A[0], wy = C[1] - A[1], wz = C[2] - A[2];
        return (uy * wz - uz * wy) * 0.31 + (uz * wx - ux * wz) * 0.57 + (ux * wy - uy * wx);    // znamenko normaly (libovolny smer)
    }

    /** Kopie s trojuhelniky rozdelenymi tak, aby zadna hrana nebyla delsi nez maxEdge (lepsi poradi kresleni). */
    public PropModel subdivide(double maxEdge, int maxTris) {
        List<float[]> out = new ArrayList<float[]>();
        List<Integer> oc = new ArrayList<Integer>();
        List<Byte> ok = new ArrayList<Byte>();
        java.util.ArrayList<float[]> st = new java.util.ArrayList<float[]>();
        java.util.ArrayList<Integer> sf = new java.util.ArrayList<Integer>();
        List<Byte> oe = new ArrayList<Byte>();
        if (edges == null) featureEdges();
        for (int i = 0; i < tris(); i++) {
            st.add(java.util.Arrays.copyOfRange(v, i * 9, i * 9 + 9)); sf.add((int) edges[i]);
            while (!st.isEmpty()) {
                float[] t = st.remove(st.size() - 1);
                int fl = sf.remove(sf.size() - 1);
                double l0 = d2(t, 0, 1), l1 = d2(t, 1, 2), l2 = d2(t, 2, 0), mx = Math.max(l0, Math.max(l1, l2));
                if (mx <= maxEdge * maxEdge || out.size() + st.size() > maxTris) { out.add(t); oc.add(col[i]); ok.add(kind.length > i ? kind[i] : K_SOLID); oe.add((byte) fl); continue; }
                int a = mx == l0 ? 0 : mx == l1 ? 1 : 2, b = (a + 1) % 3, c = (a + 2) % 3;
                int fa = (fl >> a) & 1, fb = (fl >> b) & 1, fc = (fl >> c) & 1;
                float[] mid = { (t[a * 3] + t[b * 3]) / 2, (t[a * 3 + 1] + t[b * 3 + 1]) / 2, (t[a * 3 + 2] + t[b * 3 + 2]) / 2 };
                // (A, M, C): hrany A-M (cast a), M-C (nova), C-A (c)
                st.add(new float[] { t[a * 3], t[a * 3 + 1], t[a * 3 + 2], mid[0], mid[1], mid[2], t[c * 3], t[c * 3 + 1], t[c * 3 + 2] }); sf.add(fa | (fc << 2));
                // (M, B, C): hrany M-B (cast a), B-C (b), C-M (nova)
                st.add(new float[] { mid[0], mid[1], mid[2], t[b * 3], t[b * 3 + 1], t[b * 3 + 2], t[c * 3], t[c * 3 + 1], t[c * 3 + 2] }); sf.add(fa | (fb << 1));
            }
        }
        PropModel m = new PropModel();
        m.v = new float[out.size() * 9]; m.col = new int[out.size()]; m.kind = new byte[out.size()]; m.edges = new byte[out.size()];
        for (int i = 0; i < out.size(); i++) { System.arraycopy(out.get(i), 0, m.v, i * 9, 9); m.col[i] = oc.get(i); m.kind[i] = ok.get(i); m.edges[i] = oe.get(i); }
        m.bounds();
        m.storeys.addAll(storeys); m.rooms.addAll(rooms); m.info = info; m.address = address; m.title = title;
        return m;
    }

    private static double d2(float[] t, int a, int b) { double x = t[a * 3] - t[b * 3], y = t[a * 3 + 1] - t[b * 3 + 1], z = t[a * 3 + 2] - t[b * 3 + 2]; return x * x + y * y + z * z; }

    /**
     * Otoceni ploch: nektere exporty (GLB/OBJ) maji trojuhelniky obracene (normaly dovnitr – podlaha "kouka" dolu).
     * Kdyz je objem uzavreneho modelu zaporny, prohodi se poradi vrcholu. Vraci true, kdyz se otacelo.
     */
    public boolean fixWinding() {
        double vol = 0;
        for (int t = 0; t < tris(); t++) {
            int o = t * 9;
            vol += v[o] * ((double) v[o + 4] * v[o + 8] - (double) v[o + 5] * v[o + 7]) - v[o + 1] * ((double) v[o + 3] * v[o + 8] - (double) v[o + 5] * v[o + 6])
                    + v[o + 2] * ((double) v[o + 3] * v[o + 7] - (double) v[o + 4] * v[o + 6]);
        }
        if (vol >= 0) return false;
        for (int t = 0; t < tris(); t++) {
            int o = t * 9;
            for (int k = 0; k < 3; k++) { float q = v[o + 3 + k]; v[o + 3 + k] = v[o + 6 + k]; v[o + 6 + k] = q; }
        }
        edges = null;
        return true;
    }

    /**
     * Patra: vysky [m], kde lezi nejvetsi plocha vodorovnych podlah (normala nahoru), oddelene aspon 2 m; nejnizsi vzdy.
     */
    public double[] floors() {
        if (!storeys.isEmpty()) { double[] r = new double[storeys.size()]; for (int i = 0; i < r.length; i++) r[i] = storeys.get(i).z; return r; }
        int bins = (int) Math.ceil((maxZ - minZ) / 0.05) + 1;
        double[] area = new double[bins];
        for (int i = 0; i < tris(); i++) {
            int o = i * 9;
            double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, a = Math.sqrt(nx * nx + ny * ny + nz * nz) / 2;
            if (a < 1e-6 || Math.abs(nz) / (2 * a) < 0.95) continue;              // jen vodorovne (obe strany: podlaha i strop)
            if (nz < 0) continue;                                                  // podlaha = normala nahoru
            double z = (v[o + 2] + v[o + 5] + v[o + 8]) / 3;
            area[Math.max(0, Math.min(bins - 1, (int) ((z - minZ) / 0.05)))] += a;
        }
        double fp = (maxX - minX) * (maxY - minY);
        List<double[]> peaks = new ArrayList<double[]>();
        for (int i = 0; i < bins; i++) {
            double s = area[i] + (i > 0 ? area[i - 1] : 0) + (i + 1 < bins ? area[i + 1] : 0);
            if (s > fp * 0.12) peaks.add(new double[] { minZ + i * 0.05, s });
        }
        java.util.Collections.sort(peaks, new java.util.Comparator<double[]>() { public int compare(double[] a, double[] b) { return Double.compare(b[1], a[1]); } });
        List<Double> out = new ArrayList<Double>();
        out.add((double) minZ);
        for (double[] p : peaks) {
            if (p[0] > maxZ - 1.5) continue;                                       // strecha neni patro
            boolean near = false;
            for (double f : out) if (Math.abs(f - p[0]) < 2.0) near = true;
            if (!near) out.add(p[0]);
        }
        // kazde patro posunout na horni povrch desky (podlaha nad nosnou deskou do 0,5 m)
        for (int k = 0; k < out.size(); k++) {
            double z = out.get(k), best = z;
            int b0 = (int) ((z - minZ) / 0.05);
            for (int i = b0 + 1; i < bins && i <= b0 + 10; i++) {
                double s = area[i] + (i > 0 ? area[i - 1] : 0) + (i + 1 < bins ? area[i + 1] : 0);
                if (s > fp * 0.3) best = minZ + i * 0.05;
            }
            out.set(k, best);
        }
        java.util.Collections.sort(out);
        double[] r = new double[out.size()];
        for (int i = 0; i < r.length; i++) r[i] = Math.round(out.get(i) * 100) / 100.0;
        return r;
    }

    /** Obrys pudorysu (konvexni obal) {x0, y0, x1, y1, …}. */
    public double[] footprint() {
        int n = v.length / 3;
        List<double[]> p = new ArrayList<double[]>();
        java.util.HashSet<Long> seen = new java.util.HashSet<Long>();
        for (int i = 0; i < n; i++) {
            long k = Math.round(v[i * 3] * 10) * 1000003L + Math.round(v[i * 3 + 1] * 10);
            if (seen.add(k)) p.add(new double[] { v[i * 3], v[i * 3 + 1] });
        }
        java.util.Collections.sort(p, new java.util.Comparator<double[]>() { public int compare(double[] a, double[] b) { return a[0] != b[0] ? Double.compare(a[0], b[0]) : Double.compare(a[1], b[1]); } });
        if (p.size() < 3) return new double[0];
        double[][] h = new double[p.size() * 2][];
        int k = 0;
        for (int i = 0; i < p.size(); i++) { while (k >= 2 && cr(h[k - 2], h[k - 1], p.get(i)) <= 0) k--; h[k++] = p.get(i); }
        for (int i = p.size() - 2, t = k + 1; i >= 0; i--) { while (k >= t && cr(h[k - 2], h[k - 1], p.get(i)) <= 0) k--; h[k++] = p.get(i); }
        double[] o = new double[(k - 1) * 2];
        for (int i = 0; i < k - 1; i++) { o[i * 2] = h[i][0]; o[i * 2 + 1] = h[i][1]; }
        return o;
    }

    private static double cr(double[] o, double[] a, double[] b) { return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]); }

    /**
     * Mrizka prekazek patra (pro navigaci uvnitr): bunka res m je prekazka, kdyz pres ni vede strmy trojuhelnik (stena,
     * nabytek) ve vysce floor+0,15 az floor+1,6 m. Vraci {w, h, x0, y0, res} a bity v grid (1 = prekazka).
     */
    public boolean[] obstacles(double floor, double res, double[] meta) { return obstacles(floor, res, meta, false); }

    /** skipStairs: schodiste neni prekazka (dron leti nad nim). */
    public boolean[] obstacles(double floor, double res, double[] meta, boolean skipStairs) {
        double x0 = minX - 1, y0 = minY - 1;
        int w = (int) Math.ceil((maxX - minX + 2) / res), h = (int) Math.ceil((maxY - minY + 2) / res);
        boolean[] g = new boolean[w * h];
        double z0 = floor + 0.15, z1 = floor + 1.6;
        for (int i = 0; i < tris(); i++) {
            if (kind.length > i && (kind[i] == K_DOOR || skipStairs && kind[i] == K_STAIR)) continue;   // dvere se projdou
            int o = i * 9;
            double tz0 = Math.min(v[o + 2], Math.min(v[o + 5], v[o + 8])), tz1 = Math.max(v[o + 2], Math.max(v[o + 5], v[o + 8]));
            if (tz1 < z0 || tz0 > z1) continue;
            double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, a = Math.sqrt(nx * nx + ny * ny + nz * nz);
            if (a < 1e-9) continue;
            boolean flat = Math.abs(nz) / a > 0.8;
            if (flat && (tz0 < floor + 0.25)) continue;                             // podlaha / koberec
            // rasterizace trojuhelniku do mrizky (pres obdelnik a test bodu)
            double bx0 = Math.min(v[o], Math.min(v[o + 3], v[o + 6])), bx1 = Math.max(v[o], Math.max(v[o + 3], v[o + 6]));
            double by0 = Math.min(v[o + 1], Math.min(v[o + 4], v[o + 7])), by1 = Math.max(v[o + 1], Math.max(v[o + 4], v[o + 7]));
            int ix0 = (int) ((bx0 - x0) / res), ix1 = (int) ((bx1 - x0) / res), iy0 = (int) ((by0 - y0) / res), iy1 = (int) ((by1 - y0) / res);
            for (int iy = Math.max(0, iy0); iy <= Math.min(h - 1, iy1); iy++)
                for (int ix = Math.max(0, ix0); ix <= Math.min(w - 1, ix1); ix++) {
                    if (ix1 - ix0 <= 1 || iy1 - iy0 <= 1) { g[iy * w + ix] = true; continue; }     // tenka stena: cely obdelnik
                    double px = x0 + (ix + 0.5) * res, py = y0 + (iy + 0.5) * res;
                    if (inTri(px, py, v[o], v[o + 1], v[o + 3], v[o + 4], v[o + 6], v[o + 7], res)) g[iy * w + ix] = true;
                }
        }
        meta[0] = w; meta[1] = h; meta[2] = x0; meta[3] = y0; meta[4] = res;
        return g;
    }

    /**
     * Vodorovny rez patrem pro SLAM / navigaci (pripravena mapa): steny = strme plochy, ktere protinaji pas
     * floor + cut +- 0,08 m (vyska LiDARu nad podlahou), dvere se vynechaji (otevrene pruchody); volno = podlahy patra
     * (vodorovne plochy s normalou nahoru do 0,15 m od urovne patra) a mistnosti patra (IFC). Vysledek v m modelu.
     */
    public cz.maros.phonemodule.NavMap slice(double floor, double cut, double res, int storeyIdx) {
        double x0 = minX - 0.5, y0 = minY - 0.5;
        int w = (int) Math.ceil((maxX - minX + 1) / res), h = (int) Math.ceil((maxY - minY + 1) / res);
        cz.maros.phonemodule.NavMap m = new cz.maros.phonemodule.NavMap(w, h, res, x0, y0);
        double z0 = floor + cut - 0.08, z1 = floor + cut + 0.08;
        // 1) volno: podlahy
        for (int i = 0; i < tris(); i++) {
            int o = i * 9;
            double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, a = Math.sqrt(nx * nx + ny * ny + nz * nz);
            if (a < 1e-9 || nz / a < 0.95) continue;
            double tz = (v[o + 2] + v[o + 5] + v[o + 8]) / 3;
            if (tz < floor - 0.10 || tz > floor + 0.15) continue;
            rasterTri(m, o, cz.maros.phonemodule.NavMap.FREE, false);
        }
        for (Room r : rooms) {
            if (storeyIdx >= 0 && r.storey != storeyIdx || r.x.length < 3) continue;
            double[] p = new double[r.x.length * 2];
            for (int k = 0; k < r.x.length; k++) { p[k * 2] = r.x[k]; p[k * 2 + 1] = r.y[k]; }
            int i0 = Math.max(0, m.ix(min(r.x))), i1 = Math.min(w - 1, m.ix(max(r.x))), j0 = Math.max(0, m.iy(min(r.y))), j1 = Math.min(h - 1, m.iy(max(r.y)));
            for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++) if (cz.maros.phonemodule.NavMap.inPoly(p, m.cx(i), m.cy(j))) m.c[j * w + i] = cz.maros.phonemodule.NavMap.FREE;
        }
        // 2) steny v pasu rezu (bez dveri)
        for (int i = 0; i < tris(); i++) {
            if (kind.length > i && kind[i] == K_DOOR) continue;
            int o = i * 9;
            double tz0 = Math.min(v[o + 2], Math.min(v[o + 5], v[o + 8])), tz1 = Math.max(v[o + 2], Math.max(v[o + 5], v[o + 8]));
            if (tz1 < z0 || tz0 > z1) continue;
            double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, a = Math.sqrt(nx * nx + ny * ny + nz * nz);
            if (a < 1e-9 || Math.abs(nz) / a > 0.8) continue;                      // vodorovne plochy nejsou stena
            rasterTri(m, o, cz.maros.phonemodule.NavMap.WALL, true);
        }
        return m;
    }

    private static double min(double[] a) { double r = 1e18; for (double q : a) r = Math.min(r, q); return r; }
    private static double max(double[] a) { double r = -1e18; for (double q : a) r = Math.max(r, q); return r; }

    private void rasterTri(cz.maros.phonemodule.NavMap m, int o, byte val, boolean thin) {
        double res = m.res;
        double bx0 = Math.min(v[o], Math.min(v[o + 3], v[o + 6])), bx1 = Math.max(v[o], Math.max(v[o + 3], v[o + 6]));
        double by0 = Math.min(v[o + 1], Math.min(v[o + 4], v[o + 7])), by1 = Math.max(v[o + 1], Math.max(v[o + 4], v[o + 7]));
        int ix0 = m.ix(bx0), ix1 = m.ix(bx1), iy0 = m.iy(by0), iy1 = m.iy(by1);
        for (int iy = Math.max(0, iy0); iy <= Math.min(m.h - 1, iy1); iy++)
            for (int ix = Math.max(0, ix0); ix <= Math.min(m.w - 1, ix1); ix++) {
                if (thin && (ix1 - ix0 <= 1 || iy1 - iy0 <= 1)) { m.c[iy * m.w + ix] = val; continue; }
                double px = m.cx(ix), py = m.cy(iy);
                if (thin ? inTri(px, py, v[o], v[o + 1], v[o + 3], v[o + 4], v[o + 6], v[o + 7], res) : inTriStrict(px, py, v[o], v[o + 1], v[o + 3], v[o + 4], v[o + 6], v[o + 7]))
                    m.c[iy * m.w + ix] = val;
            }
    }

    private static boolean inTriStrict(double px, double py, double ax, double ay, double bx, double by, double cx, double cy) {
        double d1 = (px - bx) * (ay - by) - (ax - bx) * (py - by), d2 = (px - cx) * (by - cy) - (bx - cx) * (py - cy), d3 = (px - ax) * (cy - ay) - (cx - ax) * (py - ay);
        boolean neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
        return !(neg && pos);
    }

    private static boolean inTri(double px, double py, double ax, double ay, double bx, double by, double cx, double cy, double tol) {
        double d1 = (px - bx) * (ay - by) - (ax - bx) * (py - by), d2 = (px - cx) * (by - cy) - (bx - cx) * (py - cy), d3 = (px - ax) * (cy - ay) - (cx - ax) * (py - ay);
        boolean neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
        if (!(neg && pos)) return true;
        // tenky trojuhelnik (svisla stena v pudorysu): blizko nektere hrany
        return Transit.segDist(px, py, ax, ay, bx, by) < tol * 0.7 || Transit.segDist(px, py, bx, by, cx, cy) < tol * 0.7 || Transit.segDist(px, py, cx, cy, ax, ay) < tol * 0.7;
    }

    // ------------------------------------------------------------ binarni mezipamet

    public void write(DataOutputStream o) throws Exception {
        o.writeInt(0x50524D32); o.writeUTF(info); o.writeUTF(address); o.writeUTF(title); o.writeInt(tris());
        for (float f : v) o.writeFloat(f);
        for (int c : col) o.writeInt(c);
        o.write(kind.length == tris() ? kind : new byte[tris()]);
        o.writeInt(storeys.size());
        for (Storey st : storeys) { o.writeUTF(st.name); o.writeDouble(st.z); }
        o.writeInt(rooms.size());
        for (Room r : rooms) {
            o.writeUTF(r.number); o.writeUTF(r.name); o.writeInt(r.storey); o.writeDouble(r.z0); o.writeDouble(r.z1); o.writeDouble(r.area);
            o.writeDouble(r.cx); o.writeDouble(r.cy); o.writeInt(r.x.length);
            for (int i = 0; i < r.x.length; i++) { o.writeDouble(r.x[i]); o.writeDouble(r.y[i]); }
        }
    }

    public static PropModel read(DataInputStream in) throws Exception {
        if (in.readInt() != 0x50524D32) throw new Exception("format");
        PropModel m = new PropModel();
        m.info = in.readUTF(); m.address = in.readUTF(); m.title = in.readUTF();
        int n = in.readInt();
        m.v = new float[n * 9]; m.col = new int[n]; m.kind = new byte[n];
        for (int i = 0; i < m.v.length; i++) m.v[i] = in.readFloat();
        for (int i = 0; i < n; i++) m.col[i] = in.readInt();
        in.readFully(m.kind);
        int ns = in.readInt();
        for (int i = 0; i < ns; i++) { Storey st = new Storey(); st.name = in.readUTF(); st.z = in.readDouble(); m.storeys.add(st); }
        int nr = in.readInt();
        for (int i = 0; i < nr; i++) {
            Room r = new Room();
            r.number = in.readUTF(); r.name = in.readUTF(); r.storey = in.readInt(); r.z0 = in.readDouble(); r.z1 = in.readDouble(); r.area = in.readDouble();
            r.cx = in.readDouble(); r.cy = in.readDouble();
            int k = in.readInt(); r.x = new double[k]; r.y = new double[k];
            for (int j = 0; j < k; j++) { r.x[j] = in.readDouble(); r.y[j] = in.readDouble(); }
            m.rooms.add(r);
        }
        m.bounds();
        return m;
    }
}
