package cz.maros.phonemodule.operator;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;

/**
 * 3D model Brna z magistrátu („Terén a budovy ke stažení“, KAM): čtverce 1×1 km jako ZIP s OBJ a global.fwt.
 * Osy OBJ: x = východ (EPSG:5514), y = výška Bpv, z = jih (české X); global.fwt = posun t do S-JTSK.
 * Čistá Java (bez Androidu) – převod S-JTSK → WGS84 (Křovák + Helmert, stejně jako Windows aplikace), čtení a mezipaměť.
 */
public final class BrnoData {
    private BrnoData() { }

    public static final String GRID = "https://gis.brno.cz/ags1/rest/services/Hosted/KAM_Index_Grid/FeatureServer/0/query";
    public static final String DOWNLOAD = "https://webmaps.kambrno.cz/Teren_A_Budovy_Ke_Stazeni/download.php";

    // ------------------------------------------------------------------ Křovák (EPSG:5514) + Helmert Bessel → WGS84 (EPSG:1623)
    static final double A = 6377397.155, F = 1 / 299.1528128, E2 = F * (2 - F), E = Math.sqrt(E2);
    static final double PHI_C = Math.toRadians(49.5), LAM0 = Math.toRadians(24 + 50 / 60.0), ALPHA_C = Math.toRadians(30 + 17 / 60.0 + 17.3031 / 3600);
    static final double PHI_P = Math.toRadians(78.5), K_P = 0.9999;
    static final double B = Math.sqrt(1 + E2 * Math.pow(Math.cos(PHI_C), 4) / (1 - E2));
    static final double GAMMA0 = Math.asin(Math.sin(PHI_C) / B);
    static final double T0 = Math.tan(Math.PI / 4 + GAMMA0 / 2) * Math.pow((1 + E * Math.sin(PHI_C)) / (1 - E * Math.sin(PHI_C)), E * B / 2) / Math.pow(Math.tan(Math.PI / 4 + PHI_C / 2), B);
    static final double N = Math.sin(PHI_P);
    static final double R0 = K_P * (A * Math.sqrt(1 - E2) / (1 - E2 * Math.sin(PHI_C) * Math.sin(PHI_C))) / Math.tan(PHI_P);
    static final double TX = 572.213, TY = 85.334, TZ = 461.94;
    static final double RX = Math.toRadians(4.9732 / 3600), RY = Math.toRadians(1.529 / 3600), RZ = Math.toRadians(5.2484 / 3600), DS = 3.5378e-6;
    static final double WA = 6378137.0, WF = 1 / 298.257223563;

    /** České S-JTSK (X jih, Y západ, kladné metry) → {lat, lon} WGS84 ve stupních (přesnost řádově 1 m). */
    public static double[] sjtskToWgs(double xSouth, double yWest) {
        double X = Math.max(Math.abs(xSouth), Math.abs(yWest)), Y = Math.min(Math.abs(xSouth), Math.abs(yWest));
        double r = Math.hypot(X, Y), theta = Math.atan2(Y, X), D = theta / N;
        double T = 2 * (Math.atan(Math.pow(R0 / r, 1 / N) * Math.tan(Math.PI / 4 + PHI_P / 2)) - Math.PI / 4);
        double U = Math.asin(Math.cos(ALPHA_C) * Math.sin(T) - Math.sin(ALPHA_C) * Math.cos(T) * Math.cos(D));
        double V = Math.asin(Math.cos(T) * Math.sin(D) / Math.cos(U));
        double lam = LAM0 - V / B, phi = U;
        for (int i = 0; i < 8; i++)
            phi = 2 * (Math.atan(Math.pow(T0, -1 / B) * Math.pow(Math.tan(U / 2 + Math.PI / 4), 1 / B) * Math.pow((1 + E * Math.sin(phi)) / (1 - E * Math.sin(phi)), E / 2)) - Math.PI / 4);
        double[] xe = ecef(phi, lam, A, F);
        double xs = TX + (1 + DS) * (xe[0] - RZ * xe[1] + RY * xe[2]);
        double ys = TY + (1 + DS) * (RZ * xe[0] + xe[1] - RX * xe[2]);
        double zs = TZ + (1 + DS) * (-RY * xe[0] + RX * xe[1] + xe[2]);
        double e2 = WF * (2 - WF), l2 = Math.atan2(ys, xs), p = Math.hypot(xs, ys), p2 = Math.atan2(zs, p * (1 - e2));
        for (int i = 0; i < 6; i++) { double nn = WA / Math.sqrt(1 - e2 * Math.sin(p2) * Math.sin(p2)); p2 = Math.atan2(zs + e2 * nn * Math.sin(p2), p); }
        return new double[] { Math.toDegrees(p2), Math.toDegrees(l2) };
    }

    static double[] ecef(double phi, double lam, double a, double f) {
        double e2 = f * (2 - f), n = a / Math.sqrt(1 - e2 * Math.sin(phi) * Math.sin(phi));
        return new double[] { n * Math.cos(phi) * Math.cos(lam), n * Math.cos(phi) * Math.sin(lam), n * (1 - e2) * Math.sin(phi) };
    }

    // ------------------------------------------------------------------ model čtverce
    /** Budovy čtverce v S-JTSK: počátek (východ, jih, výška) + float posuny; trojúhelníky; skupina (budova) trojúhelníku. */
    public static final class Model {
        public double e0, s0, h0;                 // počátek: východ EPSG:5514 (záporný), jih (české X), výška Bpv
        public float[] v; public int nv;          // (de, ds, dh) na vrchol
        public int[] tri; public int nt;          // 3 indexy na trojúhelník
        public int[] grp;                         // skupina (OBJ g/o) na trojúhelník
        public float[] ter; public int nter;      // vzorky terénu (de, ds, dh) – srovnání výšek s DEM simulace
        public int objFiles, skipped;
    }

    /** Přečte ZIP čtverce (i vnořené ZIPy). Terén a základové desky se nekreslí, terén jen jako vzorky výšek. */
    public static Model readZip(InputStream in) throws IOException {
        Map<String, byte[]> files = new HashMap<String, byte[]>();
        collect(new ZipInputStream(new BufferedInputStream(in, 1 << 16)), files, 0);
        Model m = new Model(); m.v = new float[3 * 65536]; m.tri = new int[3 * 65536]; m.grp = new int[65536]; m.ter = new float[3 * 512];
        boolean haveOrigin = false; int gid = 0;
        for (Map.Entry<String, byte[]> en : files.entrySet()) {
            String low = en.getKey().toLowerCase(java.util.Locale.ROOT);
            if (!low.endsWith(".obj")) continue;
            String folder = low.contains("/") ? low.substring(0, low.lastIndexOf('/') + 1) : "";
            byte[] fw = files.get(folder + "global.fwt");
            if (fw == null) { m.skipped++; continue; }                       // bez posunu nevíme, kde leží
            double[] t = parseFwt(fw);
            if (t == null) { m.skipped++; continue; }
            String shortName = low.substring(folder.length());
            boolean terrain = shortName.contains("terrain") || shortName.contains("teren");
            if (shortName.contains("zakladova")) { m.skipped++; continue; }
            if (!haveOrigin) { m.e0 = Math.round(t[0]); m.h0 = Math.round(t[1]); m.s0 = Math.round(t[2]); haveOrigin = true; }
            gid = parseObj(en.getValue(), t, m, terrain, gid);
            m.objFiles++;
        }
        return m;
    }

    private static void collect(ZipInputStream z, Map<String, byte[]> out, int depth) throws IOException {
        ZipEntry e;
        while ((e = z.getNextEntry()) != null) {
            if (e.isDirectory()) continue;
            String name = e.getName(), low = name.toLowerCase(java.util.Locale.ROOT);
            if (low.endsWith(".obj") || low.endsWith("global.fwt")) out.put(name.replace('\\', '/').toLowerCase(java.util.Locale.ROOT), readAll(z, 400L << 20));
            else if (low.endsWith(".zip") && depth < 2) collect(new ZipInputStream(new java.io.ByteArrayInputStream(readAll(z, 400L << 20))), out, depth + 1);
        }
    }

    static byte[] readAll(InputStream in, long max) throws IOException {
        ByteArrayOutputStream b = new ByteArrayOutputStream(1 << 16); byte[] buf = new byte[1 << 16]; int r; long n = 0;
        while ((r = in.read(buf)) > 0) { n += r; if (n > max) throw new IOException("soubor v ZIPu je příliš velký"); b.write(buf, 0, r); }
        return b.toByteArray();
    }

    /** global.fwt: 3 řádky „a b c t“ → posun (x, výška, z). */
    public static double[] parseFwt(byte[] raw) {
        String[] rows = ascii(raw, 0, raw.length).split("\\r?\\n");
        double[] t = new double[3]; int k = 0;
        for (String r : rows) {
            String[] p = r.trim().split("\\s+");
            if (p.length < 4) continue;
            try { t[k++] = Double.parseDouble(p[3]); } catch (NumberFormatException ex) { return null; }
            if (k == 3) return t;
        }
        return null;
    }

    /** Rychlé čtení OBJ (v, f, g/o; n-úhelníky vějířem; záporné indexy). Vrací další volné číslo skupiny. */
    static int parseObj(byte[] b, double[] t, Model m, boolean terrain, int gid) {
        int base = terrain ? -1 : m.nv;                                           // terén: vrcholy jen jako vzorky
        int fileV = 0, next = gid, curG = next++;
        float[] tv = terrain ? new float[3 * 4096] : null; int tn = 0;
        int[] face = new int[64]; int[][] tmpT = { new int[192] };
        int i = 0, n = b.length;
        double de = t[0] - m.e0, dh = t[1] - m.h0, ds = t[2] - m.s0;
        while (i < n) {
            int ls = i; while (i < n && b[i] != '\n') i++;
            int le = i; i++;
            if (le - ls < 2) continue;
            byte c0 = b[ls], c1 = b[ls + 1];
            if (c0 == 'v' && c1 == ' ') {
                int[] pos = { ls + 2 };
                double x = num(b, pos, le), y = num(b, pos, le), z = num(b, pos, le);
                fileV++;
                if (terrain) {
                    if (tn == tv.length / 3) tv = java.util.Arrays.copyOf(tv, tv.length * 2);
                    tv[3 * tn] = (float) (x + de); tv[3 * tn + 1] = (float) (z + ds); tv[3 * tn + 2] = (float) (y + dh); tn++;
                } else {
                    if (m.nv == m.v.length / 3) m.v = java.util.Arrays.copyOf(m.v, m.v.length * 2);
                    m.v[3 * m.nv] = (float) (x + de); m.v[3 * m.nv + 1] = (float) (z + ds); m.v[3 * m.nv + 2] = (float) (y + dh); m.nv++;
                }
            } else if ((c0 == 'g' || c0 == 'o') && c1 == ' ') {
                curG = next++;                                                 // nová budova / objekt
            } else if (c0 == 'f' && c1 == ' ' && !terrain) {
                int k = 0, p = ls + 2;
                while (p < le) {
                    if (k == face.length) face = java.util.Arrays.copyOf(face, face.length * 2);   // dřív se plocha nad 64 vrcholů ořízla
                    while (p < le && (b[p] == ' ' || b[p] == '\t' || b[p] == '\r')) p++;
                    if (p >= le) break;
                    boolean neg = b[p] == '-'; if (neg) p++;
                    int v = 0; boolean dig = false;
                    while (p < le && b[p] >= '0' && b[p] <= '9') { v = v * 10 + (b[p] - '0'); p++; dig = true; }
                    while (p < le && b[p] != ' ' && b[p] != '\t' && b[p] != '\r') p++;   // /vt/vn
                    if (!dig) continue;
                    int idx = neg ? fileV - v : v - 1;
                    face[k++] = idx;
                }
                boolean okF = k >= 3;
                for (int q = 0; q < k && okF; q++) if (face[q] < 0 || face[q] >= fileV) okF = false;
                if (!okF) continue;
                int nt0 = k == 3 ? 0 : earClip(face, k, m.v, base, tmpT);
                if (k == 3 || nt0 <= 0) {                                       // trojúhelník nebo nejde ořezat: vějíř
                    for (int q = 1; q + 1 < k; q++) addTri(m, base + face[0], base + face[q], base + face[q + 1], curG);
                } else for (int q = 0; q < nt0; q++) addTri(m, base + tmpT[0][3 * q], base + tmpT[0][3 * q + 1], base + tmpT[0][3 * q + 2], curG);
            }
        }
        if (terrain && tn > 0) {                                                  // řídký vzorek terénu (max 512 bodů)
            int step = Math.max(1, tn / 512);
            for (int k = 0; k < tn && m.nter < 512; k += step) { m.ter[3 * m.nter] = tv[3 * k]; m.ter[3 * m.nter + 1] = tv[3 * k + 1]; m.ter[3 * m.nter + 2] = tv[3 * k + 2]; m.nter++; }
        }
        return next;
    }

    static void addTri(Model m, int a, int b, int c, int g) {
        if (m.nt == m.tri.length / 3) { m.tri = java.util.Arrays.copyOf(m.tri, m.tri.length * 2); m.grp = java.util.Arrays.copyOf(m.grp, m.grp.length * 2); }
        m.tri[3 * m.nt] = a; m.tri[3 * m.nt + 1] = b; m.tri[3 * m.nt + 2] = c; m.grp[m.nt] = g; m.nt++;
    }

    /** Ořezávání uší (nekonvexní střechy a půdorysy): průmět do roviny podle Newellovy normály. Vrací počet trojúhelníků (indexy plochy do out[0]) nebo −1. */
    static int earClip(int[] f, int k, float[] v, int base, int[][] out) {
        double nx = 0, ny = 0, nz = 0;
        for (int i = 0; i < k; i++) {
            int a = 3 * (base + f[i]), b = 3 * (base + f[(i + 1) % k]);
            nx += (v[a + 1] - v[b + 1]) * (v[a + 2] + v[b + 2]); ny += (v[a + 2] - v[b + 2]) * (v[a] + v[b]); nz += (v[a] - v[b]) * (v[a + 1] + v[b + 1]);
        }
        double ax = Math.abs(nx), ay = Math.abs(ny), az = Math.abs(nz);
        if (ax + ay + az < 1e-9) return -1;
        int i0 = ax >= ay && ax >= az ? 1 : ay >= az ? 2 : 0, i1 = ax >= ay && ax >= az ? 2 : ay >= az ? 0 : 1;   // osy průmětu
        double sgn = (ax >= ay && ax >= az ? nx : ay >= az ? ny : nz) > 0 ? 1 : -1;
        double[] px = new double[k], py = new double[k];
        for (int i = 0; i < k; i++) { int a = 3 * (base + f[i]); px[i] = v[a + i0]; py[i] = v[a + i1] * sgn; }
        int[] ring = new int[k]; for (int i = 0; i < k; i++) ring[i] = i;
        int n = k, nt = 0, guard = 0;
        if (out[0].length < 3 * (k - 2)) out[0] = new int[3 * (k - 2)];
        int i = 0;
        while (n > 3 && guard < 4 * k * k) {
            guard++;
            int ia = ring[(i + n - 1) % n], ib = ring[i % n], ic = ring[(i + 1) % n];
            double cr = (px[ib] - px[ia]) * (py[ic] - py[ia]) - (py[ib] - py[ia]) * (px[ic] - px[ia]);
            boolean ear = cr > 1e-12;
            for (int q = 0; ear && q < n; q++) {
                int p = ring[q]; if (p == ia || p == ib || p == ic) continue;
                if (inTri(px[p], py[p], px[ia], py[ia], px[ib], py[ib], px[ic], py[ic])) ear = false;
            }
            if (ear) {
                out[0][3 * nt] = f[ia]; out[0][3 * nt + 1] = f[ib]; out[0][3 * nt + 2] = f[ic]; nt++;
                for (int q = i % n; q < n - 1; q++) ring[q] = ring[q + 1];
                n--; i = Math.max(0, (i % (n + 1)) - 1);
            } else i = (i + 1) % n;
        }
        if (n != 3) return -1;
        out[0][3 * nt] = f[ring[0]]; out[0][3 * nt + 1] = f[ring[1]]; out[0][3 * nt + 2] = f[ring[2]]; nt++;
        return nt;
    }

    static boolean inTri(double x, double y, double ax, double ay, double bx, double by, double cx, double cy) {
        double d1 = (x - bx) * (ay - by) - (ax - bx) * (y - by), d2 = (x - cx) * (by - cy) - (bx - cx) * (y - cy), d3 = (x - ax) * (cy - ay) - (cx - ax) * (y - ay);
        boolean neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
        return !(neg && pos);
    }

    private static double num(byte[] b, int[] pos, int end) {
        int p = pos[0];
        while (p < end && (b[p] == ' ' || b[p] == '\t')) p++;
        int s = p; while (p < end && b[p] != ' ' && b[p] != '\t' && b[p] != '\r') p++;
        pos[0] = p;
        if (p == s) return Double.NaN;
        // rychlé čtení „-123.456“ (s exponentem přes Double.parseDouble)
        boolean neg = false; int q = s; if (b[q] == '-') { neg = true; q++; } else if (b[q] == '+') q++;
        long ip = 0; double fr = 0, sc = 1; boolean ok = false;
        while (q < p && b[q] >= '0' && b[q] <= '9') { ip = ip * 10 + (b[q] - '0'); q++; ok = true; }
        if (q < p && b[q] == '.') { q++; while (q < p && b[q] >= '0' && b[q] <= '9') { sc *= 0.1; fr += (b[q] - '0') * sc; q++; ok = true; } }
        if (q != p) { try { return Double.parseDouble(ascii(b, s, p - s)); } catch (NumberFormatException e) { return Double.NaN; } }
        if (!ok) return Double.NaN;
        double r = ip + fr; return neg ? -r : r;
    }

    static String ascii(byte[] b, int off, int len) { char[] c = new char[len]; for (int i = 0; i < len; i++) c[i] = (char) (b[off + i] & 0x7F); return new String(c); }

    // ------------------------------------------------------------------ mezipaměť (rychlé načtení bez ZIPu a OBJ)
    static final int MAGIC = 0x424E3031;     // "BN01"

    public static void save(Model m, File f) throws IOException {
        File tmp = new File(f.getPath() + ".tmp");
        DataOutputStream o = new DataOutputStream(new java.io.BufferedOutputStream(new FileOutputStream(tmp), 1 << 16));
        try {
            o.writeInt(MAGIC); o.writeDouble(m.e0); o.writeDouble(m.s0); o.writeDouble(m.h0);
            o.writeInt(m.nv); for (int i = 0; i < 3 * m.nv; i++) o.writeFloat(m.v[i]);
            o.writeInt(m.nt); for (int i = 0; i < 3 * m.nt; i++) o.writeInt(m.tri[i]); for (int i = 0; i < m.nt; i++) o.writeInt(m.grp[i]);
            o.writeInt(m.nter); for (int i = 0; i < 3 * m.nter; i++) o.writeFloat(m.ter[i]);
        } finally { o.close(); }
        if (!tmp.renameTo(f)) { f.delete(); if (!tmp.renameTo(f)) throw new IOException("nelze uložit " + f.getName()); }
    }

    public static Model load(File f) throws IOException {
        DataInputStream in = new DataInputStream(new BufferedInputStream(new FileInputStream(f), 1 << 16));
        try {
            if (in.readInt() != MAGIC) throw new IOException("jiný formát");
            Model m = new Model(); m.e0 = in.readDouble(); m.s0 = in.readDouble(); m.h0 = in.readDouble();
            m.nv = in.readInt(); if (m.nv < 0 || m.nv > 20000000) throw new IOException("vadná data");
            m.v = new float[3 * m.nv]; for (int i = 0; i < m.v.length; i++) m.v[i] = in.readFloat();
            m.nt = in.readInt(); if (m.nt < 0 || m.nt > 20000000) throw new IOException("vadná data");
            m.tri = new int[3 * m.nt]; for (int i = 0; i < m.tri.length; i++) { int v = in.readInt(); if (v < 0 || v >= m.nv) throw new IOException("vadný index"); m.tri[i] = v; }
            m.grp = new int[m.nt]; for (int i = 0; i < m.nt; i++) m.grp[i] = in.readInt();
            m.nter = in.readInt(); if (m.nter < 0 || m.nter > 100000) throw new IOException("vadná data");
            m.ter = new float[3 * m.nter]; for (int i = 0; i < m.ter.length; i++) m.ter[i] = in.readFloat();
            return m;
        } finally { in.close(); }
    }

    // ------------------------------------------------------------------ index čtverců (ArcGIS)
    /** Čtverec: název (Grid_Cell_NNN) a obdélník lat/lon. */
    public static final class Cell { public String name; public double la0, lo0, la1, lo1; }

    public static String gridQuery(double s, double w, double n, double e) {
        try {
            return GRID + "?f=json&where=1%3D1&geometry=" + w + "%2C" + s + "%2C" + e + "%2C" + n
                    + "&geometryType=esriGeometryEnvelope&inSR=4326&spatialRel=esriSpatialRelIntersects&outFields=" + java.net.URLEncoder.encode("objectid,code,root_folder_name", "UTF-8")
                    + "&returnGeometry=true&outSR=4326";
        } catch (java.io.UnsupportedEncodingException ex) { throw new RuntimeException(ex); }
    }

    /** Odpověď ArcGIS (features: attributes.root_folder_name, geometry.rings) → čtverce. */
    public static List<Cell> parseGrid(org.json.JSONObject o) throws org.json.JSONException {
        if (o.has("error")) throw new org.json.JSONException("služba Brno: " + o.getJSONObject("error").optString("message", "chyba"));
        List<Cell> out = new ArrayList<Cell>();
        org.json.JSONArray fs = o.optJSONArray("features");
        for (int i = 0; fs != null && i < fs.length(); i++) {
            org.json.JSONObject f = fs.optJSONObject(i); if (f == null) continue;
            org.json.JSONObject at = f.optJSONObject("attributes"); if (at == null) continue;
            String name = at.optString("root_folder_name", ""); if (name.length() == 0 || "null".equals(name)) continue;
            Cell c = new Cell(); c.name = name.replaceAll("[^A-Za-z0-9_]", "");
            c.la0 = c.lo0 = Double.POSITIVE_INFINITY; c.la1 = c.lo1 = Double.NEGATIVE_INFINITY;
            org.json.JSONObject g = f.optJSONObject("geometry");
            org.json.JSONArray rings = g != null ? g.optJSONArray("rings") : null;
            for (int r = 0; rings != null && r < rings.length(); r++) {
                org.json.JSONArray ring = rings.optJSONArray(r);
                for (int k = 0; ring != null && k < ring.length(); k++) {
                    org.json.JSONArray p = ring.optJSONArray(k); if (p == null || p.length() < 2) continue;
                    double lo = p.optDouble(0), la = p.optDouble(1);
                    c.la0 = Math.min(c.la0, la); c.la1 = Math.max(c.la1, la); c.lo0 = Math.min(c.lo0, lo); c.lo1 = Math.max(c.lo1, lo);
                }
            }
            if (c.name.length() > 0 && c.la1 >= c.la0) out.add(c);
        }
        return out;
    }

    public static byte[] postBody(String cell) {
        try { return ("format=dataset_obj&gridCells=" + java.net.URLEncoder.encode(cell, "UTF-8")).getBytes("UTF-8"); }
        catch (java.io.UnsupportedEncodingException e) { throw new RuntimeException(e); }
    }
}
