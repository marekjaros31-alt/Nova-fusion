package cz.maros.phonemodule.ar;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.zip.GZIPInputStream;
import org.json.JSONArray;
import org.json.JSONObject;

/**
 * Formáty gaussian splatů bez převodu:
 *  - .spz (Niantic / Scaniverse / Spark / World Labs) verze 1–3 (gzip),
 *  - glTF / GLB s KHR_gaussian_splatting (nekomprimované atributy i KHR_gaussian_splatting_compression_spz_2),
 *  - 3D Tiles (Cesium, tileset.json i Cesium ion asset) se splatovými dlaždicemi – výběr úrovně detailu podle rozpočtu.
 * Výstup je {@link Raw}: polohy, měřítka (lineární), rotace (w x y z), barva RGBA.
 */
public final class SplatFormats {
    private SplatFormats() { }

    /** Splaty v paměti (rostoucí pole). */
    public static final class Raw {
        public int n; public float[] p = new float[3 * 1024], s = new float[3 * 1024], q = new float[4 * 1024]; public int[] c = new int[1024];
        void add(float x, float y, float z, float sx, float sy, float sz, float qw, float qx, float qy, float qz, int rgba) {
            if (n == c.length) { int m = n * 2; p = java.util.Arrays.copyOf(p, 3 * m); s = java.util.Arrays.copyOf(s, 3 * m); q = java.util.Arrays.copyOf(q, 4 * m); c = java.util.Arrays.copyOf(c, m); }
            p[3 * n] = x; p[3 * n + 1] = y; p[3 * n + 2] = z; s[3 * n] = sx; s[3 * n + 1] = sy; s[3 * n + 2] = sz;
            q[4 * n] = qw; q[4 * n + 1] = qx; q[4 * n + 2] = qy; q[4 * n + 3] = qz; c[n] = rgba; n++;
        }
    }

    /** Afinní transformace: p' = R·(M·p − o), kvaterniony a měřítka podle lineární části. */
    static final class Xf {
        final double[] m;            // 4×4 po sloupcích (glTF / 3D Tiles)
        double[] o = { 0, 0, 0 }; double[] r = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };   // počátek a výsledná rotace (řádky)
        double sc = 1; double qw = 1, qx, qy, qz;                                // lineární část = sc · rotace(q)
        Xf(double[] m) { this.m = m; }
        void finish() {
            double[] l = new double[9];                                          // L = r · M3
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) { double a = 0; for (int k = 0; k < 3; k++) a += r[3 * i + k] * m[4 * j + k]; l[3 * i + j] = a; }
            double det = l[0] * (l[4] * l[8] - l[5] * l[7]) - l[1] * (l[3] * l[8] - l[5] * l[6]) + l[2] * (l[3] * l[7] - l[4] * l[6]);
            sc = Math.cbrt(Math.abs(det)); if (sc < 1e-12) sc = 1;
            for (int i = 0; i < 9; i++) l[i] /= sc;
            double t = l[0] + l[4] + l[8];
            if (t > 0) { double w = Math.sqrt(1 + t) * 2; qw = w / 4; qx = (l[7] - l[5]) / w; qy = (l[2] - l[6]) / w; qz = (l[3] - l[1]) / w; }
            else if (l[0] > l[4] && l[0] > l[8]) { double w = Math.sqrt(1 + l[0] - l[4] - l[8]) * 2; qw = (l[7] - l[5]) / w; qx = w / 4; qy = (l[1] + l[3]) / w; qz = (l[2] + l[6]) / w; }
            else if (l[4] > l[8]) { double w = Math.sqrt(1 + l[4] - l[0] - l[8]) * 2; qw = (l[2] - l[6]) / w; qx = (l[1] + l[3]) / w; qy = w / 4; qz = (l[5] + l[7]) / w; }
            else { double w = Math.sqrt(1 + l[8] - l[0] - l[4]) * 2; qw = (l[3] - l[1]) / w; qx = (l[2] + l[6]) / w; qy = (l[5] + l[7]) / w; qz = w / 4; }
        }
        void add(Raw out, double x, double y, double z, float sx, float sy, float sz, float w, float a, float b, float c, int rgba) {
            double X = m[0] * x + m[4] * y + m[8] * z + m[12] - o[0], Y = m[1] * x + m[5] * y + m[9] * z + m[13] - o[1], Z = m[2] * x + m[6] * y + m[10] * z + m[14] - o[2];
            float px = (float) (r[0] * X + r[1] * Y + r[2] * Z), py = (float) (r[3] * X + r[4] * Y + r[5] * Z), pz = (float) (r[6] * X + r[7] * Y + r[8] * Z);
            float nw = (float) (qw * w - qx * a - qy * b - qz * c), nx = (float) (qw * a + qx * w + qy * c - qz * b),
                  ny = (float) (qw * b - qx * c + qy * w + qz * a), nz = (float) (qw * c + qx * b - qy * a + qz * w);
            float k = (float) sc; out.add(px, py, pz, sx * k, sy * k, sz * k, nw, nx, ny, nz, rgba);
        }
    }
    static double[] ident() { return new double[] { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 }; }
    static double[] mul(double[] a, double[] b) {
        double[] r = new double[16];
        for (int c = 0; c < 4; c++) for (int rr = 0; rr < 4; rr++) { double v = 0; for (int k = 0; k < 4; k++) v += a[k * 4 + rr] * b[c * 4 + k]; r[c * 4 + rr] = v; }
        return r;
    }

    /** Rovnoměrný výběr: z celkem total vezme zhruba keep (stav v acc[0]). */
    static boolean pick(long[] acc, long total, long keep) {
        if (keep >= total) return true;
        acc[0] += keep; if (acc[0] >= total) { acc[0] -= total; return true; } return false;
    }

    // ------------------------------------------------------------ SPZ
    static final int SPZ_MAGIC = 0x5053474e;
    static final float SH_C0 = 0.28209479177387814f;

    static InputStream spzStream(byte[] b, int off, int len) throws IOException {
        if (len >= 2 && (b[off] & 255) == 0x1f && (b[off + 1] & 255) == 0x8b) return new GZIPInputStream(new ByteArrayInputStream(b, off, len), 1 << 16);
        return new ByteArrayInputStream(b, off, len);
    }
    /** Počet splatů z hlavičky (jen 16 B rozbalení). */
    public static int spzCount(byte[] b, int off, int len) throws IOException {
        DataInputStream in = new DataInputStream(spzStream(b, off, len)); byte[] h = new byte[16]; in.readFully(h); in.close();
        ByteBuffer bb = ByteBuffer.wrap(h).order(ByteOrder.LITTLE_ENDIAN);
        if (bb.getInt(0) != SPZ_MAGIC) throw new IOException("není SPZ");
        return bb.getInt(8);
    }
    /** Dekóduje SPZ v1–v3 a vybraných keep splatů pošle přes xf (nebo přímo). */
    public static void readSpz(byte[] b, int off, int len, long keep, Xf xf, Raw out) throws IOException {
        DataInputStream in = new DataInputStream(spzStream(b, off, len));
        try {
            byte[] h = new byte[16]; in.readFully(h);
            ByteBuffer hb = ByteBuffer.wrap(h).order(ByteOrder.LITTLE_ENDIAN);
            if (hb.getInt(0) != SPZ_MAGIC) throw new IOException("soubor není SPZ (chybí NGSP)");
            int ver = hb.getInt(4), n = hb.getInt(8), frac = h[13] & 255;
            if (ver >= 4) throw new IOException("SPZ verze " + ver + " (zstd) zatím neumím – verze 1–3 ano");
            if (ver < 1) throw new IOException("neznámá verze SPZ " + ver);
            if (n <= 0) throw new IOException("SPZ je prázdné");
            byte[] pos = new byte[n * (ver == 1 ? 6 : 9)]; in.readFully(pos);
            byte[] al = new byte[n]; in.readFully(al);
            byte[] col = new byte[n * 3]; in.readFully(col);
            byte[] scl = new byte[n * 3]; in.readFully(scl);
            byte[] rot = new byte[n * (ver >= 3 ? 4 : 3)]; in.readFully(rot);
            float fx = 1f / (1 << frac), cs = SH_C0 / 0.15f; long[] acc = { 0 };
            float[] qq = new float[4];
            for (int i = 0; i < n; i++) {
                if (!pick(acc, n, keep)) continue;
                float x, y, z;
                if (ver == 1) { x = h2f(pos, 6 * i); y = h2f(pos, 6 * i + 2); z = h2f(pos, 6 * i + 4); }
                else { int o = 9 * i; x = i24(pos, o) * fx; y = i24(pos, o + 3) * fx; z = i24(pos, o + 6) * fx; }
                int r = c255(((col[3 * i] & 255) / 255f - 0.5f) * cs + 0.5f), g = c255(((col[3 * i + 1] & 255) / 255f - 0.5f) * cs + 0.5f), bl = c255(((col[3 * i + 2] & 255) / 255f - 0.5f) * cs + 0.5f);
                int rgba = r | g << 8 | bl << 16 | (al[i] & 255) << 24;
                float sx = (float) Math.exp((scl[3 * i] & 255) / 16f - 10), sy = (float) Math.exp((scl[3 * i + 1] & 255) / 16f - 10), sz = (float) Math.exp((scl[3 * i + 2] & 255) / 16f - 10);
                if (ver >= 3) {                                                  // „smallest three“: 2 bity index největší složky, 3 × (9 bitů + znaménko)
                    int o = 4 * i; long comb = (rot[o] & 255L) | (rot[o + 1] & 255L) << 8 | (rot[o + 2] & 255L) << 16 | (rot[o + 3] & 255L) << 24;
                    int largest = (int) (comb >>> 30); float ss = 0;
                    for (int k = 3; k >= 0; k--) {
                        if (k == largest) continue;
                        int mag = (int) (comb & 511), neg = (int) ((comb >>> 9) & 1); comb >>>= 10;
                        float v = 0.70710678f * mag / 511f; qq[k] = neg == 1 ? -v : v; ss += qq[k] * qq[k];
                    }
                    qq[largest] = (float) Math.sqrt(Math.max(0, 1 - ss));
                } else {
                    int o = 3 * i; qq[0] = (rot[o] & 255) / 127.5f - 1; qq[1] = (rot[o + 1] & 255) / 127.5f - 1; qq[2] = (rot[o + 2] & 255) / 127.5f - 1;
                    qq[3] = (float) Math.sqrt(Math.max(0, 1 - qq[0] * qq[0] - qq[1] * qq[1] - qq[2] * qq[2]));
                }
                // qq = (x, y, z, w)
                if (xf != null) xf.add(out, x, y, z, sx, sy, sz, qq[3], qq[0], qq[1], qq[2], rgba);
                else out.add(x, y, z, sx, sy, sz, qq[3], qq[0], qq[1], qq[2], rgba);
            }
        } finally { in.close(); }
    }
    static int i24(byte[] b, int o) { return ((b[o + 2] << 24) | ((b[o + 1] & 255) << 16) | ((b[o] & 255) << 8)) >> 8; }
    static float h2f(byte[] b, int o) { return halfToFloat((b[o] & 255) | (b[o + 1] & 255) << 8); }
    static float halfToFloat(int hh) {
        int s = (hh >>> 15) & 1, e = (hh >>> 10) & 31, m = hh & 1023; float v;
        if (e == 0) v = m / 1024f / 16384f; else if (e == 31) v = m == 0 ? Float.POSITIVE_INFINITY : Float.NaN; else v = (float) Math.pow(2, e - 15) * (1 + m / 1024f);
        return s == 1 ? -v : v;
    }
    static int c255(float v) { int i = (int) (v * 255f + 0.5f); return i < 0 ? 0 : i > 255 ? 255 : i; }

    // ------------------------------------------------------------ glTF / GLB
    /** Načtený glTF: JSON + binární buffery. */
    static final class Gltf {
        JSONObject j; byte[][] buf;
        boolean isSplat() {
            JSONArray meshes = j.optJSONArray("meshes"); if (meshes == null) return false;
            for (int i = 0; i < meshes.length(); i++) { JSONArray ps = meshes.optJSONObject(i).optJSONArray("primitives"); if (ps == null) continue;
                for (int k = 0; k < ps.length(); k++) if (splatExt(ps.optJSONObject(k)) != null) return true; }
            return false;
        }
    }
    static JSONObject splatExt(JSONObject prim) {
        JSONObject e = prim.optJSONObject("extensions"); if (e == null) return null;
        JSONObject s = e.optJSONObject("KHR_gaussian_splatting"); if (s != null) return s;
        return e.optJSONObject("KHR_spz_gaussian_splats_compression");          // starší koncept (CesiumJS 1.13x)
    }
    /** Načte GLB nebo .gltf (buffery data: nebo relativní přes loader). */
    static Gltf parseGltf(byte[] d, String baseUrl, Fetcher f) throws Exception {
        Gltf g = new Gltf(); byte[] bin = null;
        if (d.length >= 12 && d[0] == 'g' && d[1] == 'l' && d[2] == 'T' && d[3] == 'F') {
            ByteBuffer bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN); int len = Math.min(d.length, bb.getInt(8)), o = 12;
            while (o + 8 <= len) {
                int cl = bb.getInt(o), ct = bb.getInt(o + 4);
                if (ct == 0x4E4F534A) g.j = new JSONObject(new String(d, o + 8, cl, "UTF-8"));
                else if (ct == 0x004E4942) bin = java.util.Arrays.copyOfRange(d, o + 8, o + 8 + cl);
                o += 8 + cl;
            }
            if (g.j == null) throw new Exception("GLB bez JSON");
        } else g.j = new JSONObject(new String(d, "UTF-8"));
        JSONArray bufs = g.j.optJSONArray("buffers"); g.buf = new byte[bufs == null ? 0 : bufs.length()][];
        for (int i = 0; i < g.buf.length; i++) {
            String uri = bufs.optJSONObject(i).optString("uri", "");
            if (uri.length() == 0) g.buf[i] = bin;
            else if (uri.startsWith("data:")) g.buf[i] = android64(uri.substring(uri.indexOf(',') + 1));
            else if (f != null && baseUrl != null) g.buf[i] = f.get(resolve(baseUrl, uri));
            else throw new Exception("glTF odkazuje na externí soubor " + uri);
        }
        return g;
    }
    static byte[] android64(String s) {
        try { return (byte[]) Class.forName("android.util.Base64").getMethod("decode", String.class, int.class).invoke(null, s, 0); }
        catch (Throwable t) { return java.util.Base64.getMimeDecoder().decode(s); }   // testy na PC
    }

    /** Pohled na bufferView. */
    static ByteBuffer view(Gltf g, int bv, int[] offLen) {
        JSONObject v = g.j.optJSONArray("bufferViews").optJSONObject(bv);
        byte[] b = g.buf[v.optInt("buffer", 0)]; int off = v.optInt("byteOffset", 0), len = v.optInt("byteLength", b.length - off);
        if (offLen != null) { offLen[0] = off; offLen[1] = len; offLen[2] = v.optInt("byteStride", 0); }
        return ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN);
    }
    static byte[] viewBytes(Gltf g, int bv, int[] offLen) {
        JSONObject v = g.j.optJSONArray("bufferViews").optJSONObject(bv);
        byte[] b = g.buf[v.optInt("buffer", 0)]; offLen[0] = v.optInt("byteOffset", 0); offLen[1] = v.optInt("byteLength", b.length - offLen[0]);
        return b;
    }
    /** Čtečka accessoru (float hodnoty, normalizované celé typy). */
    static final class Acc {
        ByteBuffer bb; int base, stride, comps, ct, count; boolean norm;
        Acc(Gltf g, int idx) {
            JSONObject a = g.j.optJSONArray("accessors").optJSONObject(idx);
            String t = a.optString("type", "SCALAR"); comps = t.equals("VEC2") ? 2 : t.equals("VEC3") ? 3 : t.equals("VEC4") ? 4 : 1;
            ct = a.optInt("componentType", 5126); count = a.optInt("count", 0); norm = a.optBoolean("normalized", false);
            int[] ol = new int[3]; bb = view(g, a.optInt("bufferView", 0), ol);
            base = ol[0] + a.optInt("byteOffset", 0);
            int cs = ct == 5126 || ct == 5125 ? 4 : ct == 5123 || ct == 5122 ? 2 : 1;
            stride = ol[2] > 0 ? ol[2] : cs * comps;
        }
        float get(int i, int k) {
            int o = base + i * stride;
            switch (ct) {
                case 5126: return bb.getFloat(o + 4 * k);
                case 5121: { int v = bb.get(o + k) & 255; return norm ? v / 255f : v; }
                case 5123: { int v = bb.getShort(o + 2 * k) & 0xFFFF; return norm ? v / 65535f : v; }
                case 5120: { int v = bb.get(o + k); return norm ? Math.max(-1f, v / 127f) : v; }
                case 5122: { int v = bb.getShort(o + 2 * k); return norm ? Math.max(-1f, v / 32767f) : v; }
                default: return bb.getInt(o + 4 * k);
            }
        }
    }

    /** Matice uzlu glTF (matrix nebo TRS). */
    static double[] nodeMatrix(JSONObject n) {
        JSONArray m = n.optJSONArray("matrix");
        if (m != null && m.length() == 16) { double[] r = new double[16]; for (int i = 0; i < 16; i++) r[i] = m.optDouble(i, 0); return r; }
        double[] t = { 0, 0, 0 }, s = { 1, 1, 1 }, q = { 0, 0, 0, 1 };
        JSONArray a = n.optJSONArray("translation"); if (a != null) for (int i = 0; i < 3; i++) t[i] = a.optDouble(i, 0);
        a = n.optJSONArray("scale"); if (a != null) for (int i = 0; i < 3; i++) s[i] = a.optDouble(i, 1);
        a = n.optJSONArray("rotation"); if (a != null) for (int i = 0; i < 4; i++) q[i] = a.optDouble(i, i == 3 ? 1 : 0);
        double x = q[0], y = q[1], z = q[2], w = q[3];
        double[] r = { 1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w), 0,
                       2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w), 0,
                       2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y), 0, t[0], t[1], t[2], 1 };
        for (int i = 0; i < 3; i++) { r[i] *= s[0]; r[4 + i] *= s[1]; r[8 + i] *= s[2]; }
        return r;
    }

    /** Splatová primitiva s jejich maticí ve světě glTF. */
    static final class Prim { JSONObject p; double[] m; Prim(JSONObject p, double[] m) { this.p = p; this.m = m; } }
    static ArrayList<Prim> splatPrims(Gltf g, double[] root) {
        ArrayList<Prim> out = new ArrayList<Prim>();
        JSONArray nodes = g.j.optJSONArray("nodes"), meshes = g.j.optJSONArray("meshes"); if (meshes == null) return out;
        JSONArray scenes = g.j.optJSONArray("scenes");
        ArrayList<Integer> roots = new ArrayList<Integer>();
        if (scenes != null && scenes.length() > 0) { JSONArray rn = scenes.optJSONObject(g.j.optInt("scene", 0)).optJSONArray("nodes"); if (rn != null) for (int i = 0; i < rn.length(); i++) roots.add(rn.optInt(i)); }
        if (roots.isEmpty() || nodes == null) {                                 // bez scény: všechny sítě v počátku
            for (int i = 0; i < meshes.length(); i++) addMesh(meshes.optJSONObject(i), root, out); return out;
        }
        for (int r : roots) walk(g, nodes, r, root, out, 0);
        return out;
    }
    static void walk(Gltf g, JSONArray nodes, int ni, double[] parent, ArrayList<Prim> out, int depth) {
        if (depth > 64) return; JSONObject n = nodes.optJSONObject(ni); if (n == null) return;
        double[] m = mul(parent, nodeMatrix(n));
        if (n.has("mesh")) addMesh(g.j.optJSONArray("meshes").optJSONObject(n.optInt("mesh")), m, out);
        JSONArray ch = n.optJSONArray("children"); if (ch != null) for (int i = 0; i < ch.length(); i++) walk(g, nodes, ch.optInt(i), m, out, depth + 1);
    }
    static void addMesh(JSONObject mesh, double[] m, ArrayList<Prim> out) {
        JSONArray ps = mesh == null ? null : mesh.optJSONArray("primitives"); if (ps == null) return;
        for (int k = 0; k < ps.length(); k++) if (splatExt(ps.optJSONObject(k)) != null) out.add(new Prim(ps.optJSONObject(k), m));
    }
    static int spzView(JSONObject prim) {
        JSONObject s = splatExt(prim); if (s == null) return -1;
        JSONObject e = s.optJSONObject("extensions");
        JSONObject z = e != null ? e.optJSONObject("KHR_gaussian_splatting_compression_spz_2") : null;
        if (z == null && e != null) z = e.optJSONObject("KHR_gaussian_splatting_compression_spz");
        if (z != null) return z.optInt("bufferView", -1);
        if (s.has("bufferView")) return s.optInt("bufferView", -1);               // KHR_spz_gaussian_splats_compression
        return -1;
    }
    /** Počet splatů v glTF. */
    static long countSplats(Gltf g) throws IOException {
        long t = 0;
        for (Prim pr : splatPrims(g, ident())) {
            int bv = spzView(pr.p);
            if (bv >= 0) { int[] ol = new int[2]; byte[] b = viewBytes(g, bv, ol); t += spzCount(b, ol[0], ol[1]); }
            else { JSONObject at = pr.p.optJSONObject("attributes"); if (at != null && at.has("POSITION")) t += new Acc(g, at.optInt("POSITION")).count; }
        }
        return t;
    }
    /** Dekóduje všechna splatová primitiva; base = transformace celého glTF (např. dlaždice), ratio = podíl splatů. */
    static void readGltfSplats(Gltf g, double[] base, double[] origin, double[] rot, double ratio, Raw out) throws IOException {
        for (Prim pr : splatPrims(g, base)) {
            Xf xf = new Xf(pr.m); if (origin != null) xf.o = origin; if (rot != null) xf.r = rot; xf.finish();
            int bv = spzView(pr.p);
            if (bv >= 0) {
                int[] ol = new int[2]; byte[] b = viewBytes(g, bv, ol); int n = spzCount(b, ol[0], ol[1]);
                readSpz(b, ol[0], ol[1], Math.max(1, Math.round(n * ratio)), xf, out);
                continue;
            }
            JSONObject at = pr.p.optJSONObject("attributes"); if (at == null || !at.has("POSITION")) continue;
            Acc P = new Acc(g, at.optInt("POSITION"));
            Acc C = at.has("COLOR_0") ? new Acc(g, at.optInt("COLOR_0")) : null;
            Acc S = acc(g, at, "KHR_gaussian_splatting:SCALE", "_SCALE"), R = acc(g, at, "KHR_gaussian_splatting:ROTATION", "_ROTATION");
            Acc O = acc(g, at, "KHR_gaussian_splatting:OPACITY", "_OPACITY"), D = acc(g, at, "KHR_gaussian_splatting:SH_DEGREE_0_COEF_0", "_SH_DEGREE_0_COEF_0");
            int n = P.count; long[] a = { 0 }; long keep = Math.max(1, Math.round(n * ratio));
            for (int i = 0; i < n; i++) {
                if (!pick(a, n, keep)) continue;
                float r = 0.7f, gg = 0.7f, bl = 0.7f, al = 1;
                if (D != null) { r = 0.5f + SH_C0 * D.get(i, 0); gg = 0.5f + SH_C0 * D.get(i, 1); bl = 0.5f + SH_C0 * D.get(i, 2); }
                else if (C != null) { r = C.get(i, 0); gg = C.get(i, 1); bl = C.get(i, 2); }
                if (O != null) al = O.get(i, 0); else if (C != null && C.comps == 4) al = C.get(i, 3);
                float sx = 0.01f, sy = 0.01f, sz = 0.01f; if (S != null) { sx = S.get(i, 0); sy = S.get(i, 1); sz = S.get(i, 2); }
                float qx = 0, qy = 0, qz = 0, qw = 1; if (R != null) { qx = R.get(i, 0); qy = R.get(i, 1); qz = R.get(i, 2); qw = R.get(i, 3); }
                float ql = (float) Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw); if (ql > 0) { qx /= ql; qy /= ql; qz /= ql; qw /= ql; }
                xf.add(out, P.get(i, 0), P.get(i, 1), P.get(i, 2), sx, sy, sz, qw, qx, qy, qz, c255(r) | c255(gg) << 8 | c255(bl) << 16 | c255(al) << 24);
            }
        }
    }
    static Acc acc(Gltf g, JSONObject at, String a, String b) { return at.has(a) ? new Acc(g, at.optInt(a)) : at.has(b) ? new Acc(g, at.optInt(b)) : null; }

    // ------------------------------------------------------------ 3D Tiles (Cesium)
    public interface Fetcher { byte[] get(String url) throws Exception; }
    public interface Progress { void msg(String s); }

    static String resolve(String base, String rel) throws Exception {
        String q = null; int qi = base.indexOf('?'); if (qi > 0) q = base.substring(qi + 1);
        String u = new URL(new URL(base), rel).toString();
        if (q != null && u.indexOf('?') < 0 && u.startsWith("http")) u = u + "?" + q;    // ion / podepsané adresy: parametry dědí i dlaždice
        return u;
    }

    static final class TNode {
        JSONObject j; double[] world; String base; boolean add; double ge; TNode parent; String content; ArrayList<TNode> kids;
    }
    static final double[] YUP_TO_ZUP = { 1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1 };   // glTF y-nahoru → 3D Tiles z-nahoru

    static TNode node(JSONObject j, double[] parentWorld, String base, boolean parentAdd, TNode parent) {
        TNode t = new TNode(); t.j = j; t.base = base; t.parent = parent;
        JSONArray tr = j.optJSONArray("transform"); double[] m = ident();
        if (tr != null && tr.length() == 16) for (int i = 0; i < 16; i++) m[i] = tr.optDouble(i, m[i]);
        t.world = mul(parentWorld, m);
        String rf = j.optString("refine", ""); t.add = rf.length() == 0 ? parentAdd : rf.equalsIgnoreCase("ADD");
        t.ge = j.optDouble("geometricError", 0);
        JSONObject c = j.optJSONObject("content");
        if (c == null) { JSONArray cs = j.optJSONArray("contents"); if (cs != null && cs.length() > 0) c = cs.optJSONObject(0); }
        if (c != null) { String u = c.optString("uri", c.optString("url", "")); if (u.length() > 0) t.content = u; }
        return t;
    }
    /** Děti uzlu; obsah .json = vnořený tileset (jeho kořen je jediné dítě). */
    static ArrayList<TNode> kids(TNode t, Fetcher f) throws Exception {
        if (t.kids != null) return t.kids;
        ArrayList<TNode> k = new ArrayList<TNode>();
        if (t.content != null && t.content.toLowerCase(java.util.Locale.ROOT).split("\\?")[0].endsWith(".json")) {
            String u = resolve(t.base, t.content);
            JSONObject ts = new JSONObject(new String(f.get(u), "UTF-8"));
            TNode r = node(ts.getJSONObject("root"), t.world, u, t.add, t); k.add(r);
            t.content = null;
        }
        JSONArray ch = t.j.optJSONArray("children");
        if (ch != null) for (int i = 0; i < ch.length(); i++) k.add(node(ch.getJSONObject(i), t.world, t.base, t.add, t));
        t.kids = k; return k;
    }
    static boolean isJson(String c) { return c != null && c.toLowerCase(java.util.Locale.ROOT).split("\\?")[0].endsWith(".json"); }

    /** Střed kořene ve světových (často ECEF) souřadnicích. */
    static double[] center(TNode t) {
        JSONObject bv = t.j.optJSONObject("boundingVolume");
        if (bv != null && bv.optJSONArray("region") != null) {
            JSONArray r = bv.optJSONArray("region"); double lon = (r.optDouble(0) + r.optDouble(2)) / 2, lat = (r.optDouble(1) + r.optDouble(3)) / 2, hh = (r.optDouble(4) + r.optDouble(5)) / 2;
            return ecef(lat, lon, hh);
        }
        double[] c = { 0, 0, 0 };
        if (bv != null && bv.optJSONArray("box") != null) { JSONArray b = bv.optJSONArray("box"); c = new double[] { b.optDouble(0), b.optDouble(1), b.optDouble(2) }; }
        else if (bv != null && bv.optJSONArray("sphere") != null) { JSONArray b = bv.optJSONArray("sphere"); c = new double[] { b.optDouble(0), b.optDouble(1), b.optDouble(2) }; }
        double[] m = t.world;
        return new double[] { m[0] * c[0] + m[4] * c[1] + m[8] * c[2] + m[12], m[1] * c[0] + m[5] * c[1] + m[9] * c[2] + m[13], m[2] * c[0] + m[6] * c[1] + m[10] * c[2] + m[14] };
    }
    static double[] ecef(double lat, double lon, double h) {
        double a = 6378137.0, e2 = 6.69437999014e-3, s = Math.sin(lat), N = a / Math.sqrt(1 - e2 * s * s);
        return new double[] { (N + h) * Math.cos(lat) * Math.cos(lon), (N + h) * Math.cos(lat) * Math.sin(lon), (N * (1 - e2) + h) * s };
    }
    /** Rotace ECEF → ENU (východ, sever, nahoru) v bodě p; u malých souřadnic (bez georeference) identita. */
    static double[] enu(double[] p) {
        double r = Math.sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
        if (r < 6.0e6) return new double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
        double lon = Math.atan2(p[1], p[0]), lat = Math.atan2(p[2], Math.sqrt(p[0] * p[0] + p[1] * p[1]) * (1 - 6.69437999014e-3));
        double sl = Math.sin(lon), cl = Math.cos(lon), sp = Math.sin(lat), cp = Math.cos(lat);
        return new double[] { -sl, cl, 0, -sp * cl, -sp * sl, cp, cp * cl, cp * sl, sp };
    }

    /**
     * Načte splatový tileset: zjemňuje uzly s největší geometrickou chybou, dokud počet dlaždic nepřekročí maxTiles,
     * pak stáhne obsah a rovnoměrně vybere nejvýš maxSplats splatů. Výsledek v metrech, osa z nahoru (ENU).
     */
    public static Raw loadTileset(String url, Fetcher f, int maxTiles, int maxSplats, Progress pg) throws Exception {
        pg.msg("tileset.json…");
        JSONObject ts = new JSONObject(new String(f.get(url), "UTF-8"));
        JSONObject root = ts.optJSONObject("root"); if (root == null) throw new Exception("tileset.json bez root");
        boolean add = root.optString("refine", "REPLACE").equalsIgnoreCase("ADD");
        TNode r = node(root, ident(), url, add, null);
        ArrayList<TNode> front = new ArrayList<TNode>(), kept = new ArrayList<TNode>(); front.add(r);
        int jsonLoads = 0;
        while (true) {
            TNode best = null;
            for (TNode t : front) { JSONArray ch = t.j.optJSONArray("children"); if ((ch != null && ch.length() > 0 || isJson(t.content)) && (best == null || t.ge > best.ge)) best = t; }
            if (best == null) break;
            boolean ext = isJson(best.content);
            ArrayList<TNode> k = kids(best, f); if (ext && ++jsonLoads % 5 == 0) pg.msg("procházím strom dlaždic… " + jsonLoads);
            int contentNow = count(front) + count(kept), kc = count(k);
            int after = contentNow + kc - (best.add || best.content == null ? 0 : 1);
            if (after > maxTiles && contentNow > 0) break;
            front.remove(best);
            if (best.add && best.content != null) kept.add(best);
            front.addAll(k);
        }
        for (int guard = 0; guard < 10000; guard++) {                           // nerozbalené vnořené tilesety: aspoň jejich kořen (bez děr)
            TNode jn = null; for (TNode t : front) if (isJson(t.content)) { jn = t; break; }
            if (jn == null) break;
            front.remove(jn); front.addAll(kids(jn, f));
        }
        ArrayList<TNode> sel = new ArrayList<TNode>(kept); for (TNode t : front) if (t.content != null) sel.add(t);
        if (sel.isEmpty()) throw new Exception("tileset nemá žádný obsah");
        double[] origin = center(r), rot = enu(origin);
        Gltf[] gs = new Gltf[sel.size()]; long total = 0;
        for (int i = 0; i < sel.size(); i++) {
            pg.msg("stahuji dlaždice " + (i + 1) + " / " + sel.size());
            TNode t = sel.get(i); String u = resolve(t.base, t.content);
            byte[] d = f.get(u);
            if (d.length >= 4 && d[0] == 'b' && d[1] == '3' && d[2] == 'd' && d[3] == 'm') throw new Exception("dlaždice jsou .b3dm (síť), ne splaty");
            gs[i] = parseGltf(d, u, f); total += countSplats(gs[i]);
        }
        if (total == 0) throw new Exception("v dlaždicích nejsou gaussian splaty (KHR_gaussian_splatting)");
        double ratio = Math.min(1, maxSplats / (double) total);
        Raw out = new Raw();
        for (int i = 0; i < gs.length; i++) {
            pg.msg("dekóduji " + (i + 1) + " / " + gs.length);
            readGltfSplats(gs[i], mul(sel.get(i).world, YUP_TO_ZUP), origin, rot, ratio, out); gs[i] = null;
        }
        return out;
    }
    static int count(ArrayList<TNode> l) { int c = 0; for (TNode t : l) if (t.content != null) c++; return c; }   // vnořený tileset = aspoň 1 dlaždice

    /** Cesium ion: adresa tilesetu a dočasný token pro asset. Vrací { url, accessToken }. */
    public static String[] ionEndpoint(int asset, String token) throws Exception {
        byte[] b = httpGet("https://api.cesium.com/v1/assets/" + asset + "/endpoint?access_token=" + java.net.URLEncoder.encode(token, "UTF-8"), null);
        JSONObject j = new JSONObject(new String(b, "UTF-8"));
        if (!"3DTILES".equals(j.optString("type"))) throw new Exception("asset " + asset + " není 3D Tiles (" + j.optString("type") + ")");
        if (j.has("externalType")) throw new Exception("asset " + asset + " je externí (" + j.optString("externalType") + ") – tady jen splatové tilesety");
        return new String[] { j.getString("url"), j.optString("accessToken", "") };
    }

    /** HTTP GET s přesměrováním a volitelným Bearer tokenem. */
    public static byte[] httpGet(String url, String bearer) throws Exception {
        String u = url;
        for (int hop = 0; hop < 6; hop++) {
            HttpURLConnection c = (HttpURLConnection) new URL(u).openConnection();
            c.setConnectTimeout(15000); c.setReadTimeout(60000); c.setInstanceFollowRedirects(false);
            if (bearer != null && bearer.length() > 0 && hop == 0) c.setRequestProperty("Authorization", "Bearer " + bearer);
            int code = c.getResponseCode();
            if (code >= 300 && code < 400 && c.getHeaderField("Location") != null) { u = new URL(new URL(u), c.getHeaderField("Location")).toString(); c.disconnect(); continue; }
            if (code == 401 || code == 403) throw new Exception("přístup odepřen (HTTP " + code + ") – zkontroluj token");
            if (code != 200) throw new Exception("HTTP " + code + " " + u.substring(u.lastIndexOf('/') + 1));
            InputStream in = c.getInputStream(); ByteArrayOutputStream o = new ByteArrayOutputStream(); byte[] b = new byte[1 << 16]; int r;
            while ((r = in.read(b)) > 0) o.write(b, 0, r); in.close(); c.disconnect(); return o.toByteArray();
        }
        throw new Exception("příliš mnoho přesměrování");
    }

    /** Fetcher s diskovou mezipamětí (dlaždice se stahují jen jednou). */
    public static Fetcher cached(final File dir, final String bearer) {
        dir.mkdirs();
        return new Fetcher() { public byte[] get(String url) throws Exception {
            String key = url.split("\\?")[0]; File f = new File(dir, Integer.toHexString(key.hashCode()) + "_" + Math.abs((long) key.length() * 31 + key.lastIndexOf('/')) + ".bin");
            if (f.isFile() && f.length() > 0) { byte[] b = new byte[(int) f.length()]; DataInputStream in = new DataInputStream(new FileInputStream(f)); in.readFully(b); in.close(); return b; }
            byte[] b = httpGet(url, bearer);
            File p = new File(f.getPath() + ".part"); FileOutputStream o = new FileOutputStream(p); o.write(b); o.close(); p.renameTo(f);
            return b;
        } };
    }

    /** Samostatný soubor .glb/.gltf se splaty → Raw (osa y nahoru jako v glTF). */
    public static Raw readSplatGltf(byte[] d, String baseUrl, Fetcher f, int maxSplats) throws Exception {
        Gltf g = parseGltf(d, baseUrl, f); long n = countSplats(g);
        if (n == 0) throw new Exception("glTF neobsahuje gaussian splaty");
        Raw out = new Raw(); readGltfSplats(g, ident(), null, null, Math.min(1, maxSplats / (double) n), out); return out;
    }
    /** Je to glTF/GLB se splaty? (rychlá kontrola JSON části) */
    public static boolean isSplatGltf(byte[] d) {
        try { return parseGltfJsonOnly(d).contains("KHR_gaussian_splatting") || parseGltfJsonOnly(d).contains("KHR_spz_gaussian_splats"); } catch (Throwable t) { return false; }
    }
    static String parseGltfJsonOnly(byte[] d) throws Exception {
        if (d.length >= 20 && d[0] == 'g' && d[1] == 'l' && d[2] == 'T' && d[3] == 'F') { int cl = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN).getInt(12); return new String(d, 20, Math.min(cl, d.length - 20), "UTF-8"); }
        return new String(d, 0, Math.min(d.length, 1 << 20), "UTF-8");
    }
    /** Samostatný .spz → Raw. */
    public static Raw readSpzFile(byte[] d, int maxSplats) throws IOException {
        int n = spzCount(d, 0, d.length); Raw out = new Raw(); readSpz(d, 0, d.length, Math.min(n, maxSplats), null, out); return out;
    }
}
