package cz.maros.phonemodule.operator;

import java.io.BufferedOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.List;
import java.util.Locale;

/**
 * Mračno bodů → uzavřená trojúhelníková síť s barvami (čistá Java, testuje se na PC):
 *  - body do mřížky krychlí (obsazenost + barva), rozmazání 3 × 3 × 3, izoplocha metodou „surface nets“
 *    (vrchol v každé krychli, kterou plocha protíná, čtyřúhelník přes každou protnutou hranu – bez tabulek, hladké);
 *  - barva vrcholu = průměr barev bodů v okolních krychlích (barevné body → „textura“ v barvách vrcholů);
 *  - export do otevřených formátů: GLB (glTF 2.0, COLOR_0 – otevře Windows, Blender, prohlížeče i správce modelů MAROS),
 *    PLY (binární, barvy vrcholů – MeshLab, CloudCompare) a OBJ (v x y z r g b).
 * Souřadnice: x východ, y sever, z nahoru [m], počátek uprostřed půdorysu na spodku (GLB převádí na osu Y nahoru).
 */
public final class CloudMesh {
    public float[] v = new float[0]; public int[] col = new int[0]; public int nv;
    public int[] tri = new int[0]; public int nt;
    public double ox, oy, oz;                    // posun počátku vůči souřadnicím mračna (georeference)
    public double voxel;

    int addV(float x, float y, float z, int c) {
        if (nv * 3 + 3 > v.length) { v = java.util.Arrays.copyOf(v, Math.max(3 * 65536, v.length * 2)); col = java.util.Arrays.copyOf(col, v.length / 3); }
        v[3 * nv] = x; v[3 * nv + 1] = y; v[3 * nv + 2] = z; col[nv] = c; return nv++;
    }
    void addT(int a, int b, int c) {
        if (a == b || b == c || a == c) return;
        if (nt * 3 + 3 > tri.length) tri = java.util.Arrays.copyOf(tri, Math.max(3 * 65536, tri.length * 2));
        tri[3 * nt] = a; tri[3 * nt + 1] = b; tri[3 * nt + 2] = c; nt++;
    }

    /** Hrana mřížky (velikost krychle) podle hustoty bodů: detail 0 hrubý, 1 střední, 2 jemný; omezeno počtem krychlí. */
    public static double voxelFor(List<PointCloud> cl, int detail, long maxCells) {
        double sp = 0; long n = 0; double[] b = bounds(cl);
        for (PointCloud q : cl) { sp += q.spacing() * q.alive(); n += q.alive(); }
        sp = n > 0 ? sp / n : 0.05;
        double vx = sp * (detail == 0 ? 4.0 : detail == 1 ? 2.6 : 1.7);
        double vol = (b[3] - b[0] + 1e-6) * (b[4] - b[1] + 1e-6) * (b[5] - b[2] + 1e-6);
        while ((vol / (vx * vx * vx)) > maxCells) vx *= 1.15;
        return Math.max(vx, 1e-4);
    }
    static double[] bounds(List<PointCloud> cl) {
        double[] b = { 1e300, 1e300, 1e300, -1e300, -1e300, -1e300 }; double[] w = new double[3];
        PointCloud a = cl.get(0);
        for (PointCloud q : cl) for (int i = 0; i < q.n; i++) {
            if (q.del[i] != 0) continue; q.world(i, a.ox, a.oy, a.oz, w);
            for (int k = 0; k < 3; k++) { if (w[k] < b[k]) b[k] = w[k]; if (w[k] > b[k + 3]) b[k + 3] = w[k]; }
        }
        return b;
    }

    public static CloudMesh build(List<PointCloud> cl, double vx, PointCloud.Progress pr) throws IOException {
        PointCloud a = cl.get(0); double[] w = new double[3];
        double[] b = bounds(cl);
        if (b[0] > b[3]) throw new IOException("mračno je prázdné");
        int pad = 2;
        int nx = (int) Math.ceil((b[3] - b[0]) / vx) + 2 * pad + 1, ny = (int) Math.ceil((b[4] - b[1]) / vx) + 2 * pad + 1, nz = (int) Math.ceil((b[5] - b[2]) / vx) + 2 * pad + 1;
        long cells = (long) nx * ny * nz;
        if (cells > 60000000L) throw new IOException("mřížka je moc velká – zvol hrubší detail");
        int N = (int) cells, sx = 1, sy = nx, sz = nx * ny;
        double x0 = b[0] - pad * vx, y0 = b[1] - pad * vx, z0 = b[2] - pad * vx;
        byte[] occ = new byte[N];
        ColorHash ch = new ColorHash(1 << 16);
        long tot = 0; for (PointCloud q : cl) tot += q.alive(); long done = 0;
        for (PointCloud q : cl) for (int i = 0; i < q.n; i++) {
            if (q.del[i] != 0) continue;
            q.world(i, a.ox, a.oy, a.oz, w);
            int ix = (int) ((w[0] - x0) / vx), iy = (int) ((w[1] - y0) / vx), iz = (int) ((w[2] - z0) / vx);
            int c = ix * sx + iy * sy + iz * sz;
            if ((occ[c] & 0xFF) < 255) occ[c]++;
            ch.add(c, q.c != null ? q.c[i] : ramp((float) ((w[2] - b[2]) / Math.max(1e-6, b[5] - b[2]))));
            if ((++done & 0x3FFFF) == 0 && pr != null && !pr.step("Body do mřížky", 0.3 * done / tot)) throw new IOException("zrušeno");
        }
        // obsazenost 0/1 → rozmazání 3 × 3 × 3 (oddělitelně), hodnoty 0..255
        byte[] f = new byte[N], t = new byte[N];
        for (int i = 0; i < N; i++) f[i] = (byte) (occ[i] != 0 ? 255 : 0);
        blur(f, t, nx, ny, nz, sx); blur(t, f, nx, ny, nz, sy); blur(f, t, nx, ny, nz, sz);    // výsledek v t
        occ = null; f = null;
        final int iso = 40;                                                    // ~ 1/6 plné hustoty: plocha těsně nad body
        if (pr != null && !pr.step("Plocha (surface nets)", 0.45)) throw new IOException("zrušeno");
        CloudMesh m = new CloudMesh(); m.voxel = vx;
        // počátek modelu: střed půdorysu, spodek
        double cx = (b[0] + b[3]) / 2, cy = (b[1] + b[4]) / 2, cz = b[2];
        m.ox = a.ox + cx; m.oy = a.oy + cy; m.oz = a.oz + cz;
        int[] vid = new int[N]; java.util.Arrays.fill(vid, -1);
        int[][] E = { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 }, { 0, 2 }, { 1, 3 }, { 4, 6 }, { 5, 7 }, { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 } };
        int[] cv = new int[8];
        for (int k = 0; k < nz - 1; k++) {
            if ((k & 7) == 0 && pr != null && !pr.step("Plocha (surface nets)", 0.45 + 0.4 * k / nz)) throw new IOException("zrušeno");
            for (int j = 0; j < ny - 1; j++) for (int i = 0; i < nx - 1; i++) {
                int c0 = i + j * sy + k * sz, mask = 0;
                for (int q = 0; q < 8; q++) { int c = c0 + ((q & 1) != 0 ? sx : 0) + ((q & 2) != 0 ? sy : 0) + ((q & 4) != 0 ? sz : 0); cv[q] = t[c] & 0xFF; if (cv[q] >= iso) mask |= 1 << q; }
                if (mask == 0 || mask == 255) continue;
                double px = 0, py = 0, pz = 0; int ne = 0;
                for (int[] ed : E) {
                    int p0 = ed[0], p1 = ed[1]; boolean in0 = cv[p0] >= iso, in1 = cv[p1] >= iso;
                    if (in0 == in1) continue;
                    double tt = (iso - cv[p0]) / (double) (cv[p1] - cv[p0]);
                    px += ((p0 & 1) + tt * ((p1 & 1) - (p0 & 1))); py += (((p0 >> 1) & 1) + tt * (((p1 >> 1) & 1) - ((p0 >> 1) & 1))); pz += (((p0 >> 2) & 1) + tt * (((p1 >> 2) & 1) - ((p0 >> 2) & 1)));
                    ne++;
                }
                px /= ne; py /= ne; pz /= ne;
                double X = x0 + (i + 0.5 + px) * vx, Y = y0 + (j + 0.5 + py) * vx, Z = z0 + (k + 0.5 + pz) * vx;   // středy krychlí obsazenosti jsou v (i + 0,5) · vx
                vid[c0] = m.addV((float) (X - cx), (float) (Y - cy), (float) (Z - cz), ch.near(i, j, k, sx, sy, sz, nx, ny, nz));
            }
        }
        // čtyřúhelníky přes protnuté hrany mřížky: hrana mezi body (i,j,k) a sousedem ve směru d, okolní 4 krychle
        for (int k = 1; k < nz - 1; k++) for (int j = 1; j < ny - 1; j++) for (int i = 1; i < nx - 1; i++) {
            int c = i + j * sy + k * sz; boolean in = (t[c] & 0xFF) >= iso;
            if (i + 1 < nx) { boolean in2 = (t[c + sx] & 0xFF) >= iso; if (in != in2) quad(m, vid, c, c - sy, c - sy - sz, c - sz, in); }
            if (j + 1 < ny) { boolean in2 = (t[c + sy] & 0xFF) >= iso; if (in != in2) quad(m, vid, c, c - sz, c - sx - sz, c - sx, in); }
            if (k + 1 < nz) { boolean in2 = (t[c + sz] & 0xFF) >= iso; if (in != in2) quad(m, vid, c, c - sx, c - sx - sy, c - sy, in); }
        }
        if (m.nt == 0) throw new IOException("z mračna nevznikla žádná plocha – zkus hrubší detail");
        return m;
    }
    static void quad(CloudMesh m, int[] vid, int a, int b, int c, int d, boolean flip) {
        int va = vid[a], vb = vid[b], vc = vid[c], vd = vid[d];
        if (va < 0 || vb < 0 || vc < 0 || vd < 0) return;
        if (flip) { m.addT(va, vb, vc); m.addT(va, vc, vd); } else { m.addT(va, vc, vb); m.addT(va, vd, vc); }
    }
    /** Box 3 v jedné ose (krok st), byty 0..255. */
    static void blur(byte[] src, byte[] dst, int nx, int ny, int nz, int st) {
        int N = src.length;
        for (int i = 0; i < N; i++) {
            int s = src[i] & 0xFF, n = 1;
            if (i - st >= 0) { s += src[i - st] & 0xFF; n++; }
            if (i + st < N) { s += src[i + st] & 0xFF; n++; }
            dst[i] = (byte) (s / 3);
        }
    }
    /** Průměrné barvy bodů v obsazených krychlích (otevřené adresování podle indexu krychle). */
    static final class ColorHash {
        int[] key, r, g, b, n; int size, mask;
        ColorHash(int cap) { alloc(cap); }
        void alloc(int cap) { key = new int[cap]; java.util.Arrays.fill(key, -1); r = new int[cap]; g = new int[cap]; b = new int[cap]; n = new int[cap]; mask = cap - 1; size = 0; }
        int slot(int k) { int h = (k * 0x9E3779B1) & mask; while (key[h] != -1 && key[h] != k) h = (h + 1) & mask; return h; }
        void add(int k, int c) {
            if (size * 2 > key.length) grow();
            int h = slot(k); if (key[h] == -1) { key[h] = k; size++; }
            r[h] += (c >> 16) & 255; g[h] += (c >> 8) & 255; b[h] += c & 255; n[h]++;
        }
        void grow() {
            int[] ok = key, or = r, og = g, ob = b, on = n; alloc(key.length * 2);
            for (int i = 0; i < ok.length; i++) if (ok[i] != -1) { int h = slot(ok[i]); key[h] = ok[i]; r[h] = or[i]; g[h] = og[i]; b[h] = ob[i]; n[h] = on[i]; size++; }
        }
        /** Barva z krychlí 3 × 3 × 3 kolem (i, j, k) – přesah o jednu kvůli rozmazání. */
        int near(int i, int j, int k, int sx, int sy, int sz, int nx, int ny, int nz) {
            long R = 0, G = 0, B = 0, Nn = 0;
            for (int dk = -1; dk <= 2; dk++) for (int dj = -1; dj <= 2; dj++) for (int di = -1; di <= 2; di++) {
                int x = i + di, y = j + dj, z = k + dk; if (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) continue;
                int c = x * sx + y * sy + z * sz, h = (c * 0x9E3779B1) & mask;
                while (key[h] != -1) { if (key[h] == c) { R += r[h]; G += g[h]; B += b[h]; Nn += n[h]; break; } h = (h + 1) & mask; }
            }
            if (Nn == 0) return 0xFFB0B0B0;
            return 0xFF000000 | (int) (R / Nn) << 16 | (int) (G / Nn) << 8 | (int) (B / Nn);
        }
    }

    // ---------------------------------------------------------------- export
    /** GLB (glTF 2.0): pozice (Y nahoru), barvy vrcholů COLOR_0, indexy uint32. */
    public void writeGlb(File f, String name) throws IOException {
        int vb = nv * 12, cb = nv * 12, ib = nt * 12;
        float mnx = Float.MAX_VALUE, mny = Float.MAX_VALUE, mnz = Float.MAX_VALUE, mxx = -Float.MAX_VALUE, mxy = -Float.MAX_VALUE, mxz = -Float.MAX_VALUE;
        ByteBuffer bin = ByteBuffer.allocate(vb + cb + ib).order(ByteOrder.LITTLE_ENDIAN);
        for (int i = 0; i < nv; i++) {
            float X = v[3 * i], Y = v[3 * i + 2], Z = -v[3 * i + 1];               // glTF: y nahoru, −z sever
            bin.putFloat(X).putFloat(Y).putFloat(Z);
            mnx = Math.min(mnx, X); mny = Math.min(mny, Y); mnz = Math.min(mnz, Z); mxx = Math.max(mxx, X); mxy = Math.max(mxy, Y); mxz = Math.max(mxz, Z);
        }
        for (int i = 0; i < nv; i++) { int c = col[i]; bin.putFloat(srgb2lin(((c >> 16) & 255) / 255f)).putFloat(srgb2lin(((c >> 8) & 255) / 255f)).putFloat(srgb2lin((c & 255) / 255f)); }
        for (int i = 0; i < nt * 3; i++) bin.putInt(tri[i]);
        String json = String.format(Locale.US,
            "{\"asset\":{\"version\":\"2.0\",\"generator\":\"MAROS mračno → síť\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0,\"name\":\"%s\"}],"
            + "\"meshes\":[{\"name\":\"%s\",\"primitives\":[{\"attributes\":{\"POSITION\":0,\"COLOR_0\":1},\"indices\":2,\"material\":0}]}],"
            + "\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,1,1,1],\"metallicFactor\":0,\"roughnessFactor\":0.9},\"doubleSided\":true}],"
            + "\"buffers\":[{\"byteLength\":%d}],\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":%d,\"target\":34962},{\"buffer\":0,\"byteOffset\":%d,\"byteLength\":%d,\"target\":34962},{\"buffer\":0,\"byteOffset\":%d,\"byteLength\":%d,\"target\":34963}],"
            + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":%d,\"type\":\"VEC3\",\"min\":[%f,%f,%f],\"max\":[%f,%f,%f]},{\"bufferView\":1,\"componentType\":5126,\"count\":%d,\"type\":\"VEC3\"},{\"bufferView\":2,\"componentType\":5125,\"count\":%d,\"type\":\"SCALAR\"}],"
            + "\"extras\":{\"maros_origin\":[%.3f,%.3f,%.3f],\"voxel_m\":%.4f}}",
            esc(name), esc(name), vb + cb + ib, vb, vb, cb, vb + cb, ib, nv, mnx, mny, mnz, mxx, mxy, mxz, nv, nt * 3, ox, oy, oz, voxel);
        byte[] js = json.getBytes("UTF-8"); int jl = (js.length + 3) & ~3;
        OutputStream o = new BufferedOutputStream(new FileOutputStream(f), 1 << 16);
        try {
            ByteBuffer h = ByteBuffer.allocate(20).order(ByteOrder.LITTLE_ENDIAN);
            h.putInt(0x46546C67).putInt(2).putInt(12 + 8 + jl + 8 + bin.capacity()).putInt(jl).putInt(0x4E4F534A);
            o.write(h.array()); o.write(js); for (int i = js.length; i < jl; i++) o.write(' ');
            ByteBuffer h2 = ByteBuffer.allocate(8).order(ByteOrder.LITTLE_ENDIAN); h2.putInt(bin.capacity()).putInt(0x004E4942);
            o.write(h2.array()); o.write(bin.array());
        } finally { o.close(); }
    }
    static int ramp(float t) {
        t = Math.max(0, Math.min(1, t)); float r, g, b;
        if (t < 0.25f) { r = 0; g = t * 4; b = 1; } else if (t < 0.5f) { r = 0; g = 1; b = 1 - (t - 0.25f) * 4; } else if (t < 0.75f) { r = (t - 0.5f) * 4; g = 1; b = 0; } else { r = 1; g = 1 - (t - 0.75f) * 4; b = 0; }
        return 0xFF000000 | (int) (r * 255) << 16 | (int) (g * 255) << 8 | (int) (b * 255);
    }
    static float srgb2lin(float c) { return c <= 0.04045f ? c / 12.92f : (float) Math.pow((c + 0.055) / 1.055, 2.4); }
    static String esc(String s) { return s.replace("\\", "\\\\").replace("\"", "\\\""); }
    /** PLY binární: vrcholy s barvou, trojúhelníky. */
    public void writePly(File f) throws IOException {
        OutputStream o = new BufferedOutputStream(new FileOutputStream(f), 1 << 16);
        try {
            String h = String.format(Locale.US, "ply\nformat binary_little_endian 1.0\ncomment MAROS sit z mracna, pocatek %.3f %.3f %.3f, krychle %.4f m\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement face %d\nproperty list uchar int vertex_indices\nend_header\n", ox, oy, oz, voxel, nv, nt);
            o.write(h.getBytes("US-ASCII"));
            ByteBuffer b = ByteBuffer.allocate(15).order(ByteOrder.LITTLE_ENDIAN);
            for (int i = 0; i < nv; i++) { b.clear(); b.putFloat(v[3 * i]).putFloat(v[3 * i + 1]).putFloat(v[3 * i + 2]).put((byte) (col[i] >> 16)).put((byte) (col[i] >> 8)).put((byte) col[i]); o.write(b.array(), 0, 15); }
            ByteBuffer t = ByteBuffer.allocate(13).order(ByteOrder.LITTLE_ENDIAN);
            for (int i = 0; i < nt; i++) { t.clear(); t.put((byte) 3).putInt(tri[3 * i]).putInt(tri[3 * i + 1]).putInt(tri[3 * i + 2]); o.write(t.array(), 0, 13); }
        } finally { o.close(); }
    }
    /** OBJ s barvami vrcholů (rozšíření „v x y z r g b“ – MeshLab, Blender, CloudCompare). */
    public void writeObj(File f) throws IOException {
        java.io.Writer w = new java.io.BufferedWriter(new java.io.OutputStreamWriter(new FileOutputStream(f), "UTF-8"), 1 << 16);
        try {
            w.write(String.format(Locale.US, "# MAROS sit z mracna bodu, pocatek %.3f %.3f %.3f (x vychod, y sever, z nahoru)\n", ox, oy, oz));
            for (int i = 0; i < nv; i++) w.write(String.format(Locale.US, "v %.4f %.4f %.4f %.3f %.3f %.3f\n", v[3 * i], v[3 * i + 1], v[3 * i + 2], ((col[i] >> 16) & 255) / 255.0, ((col[i] >> 8) & 255) / 255.0, (col[i] & 255) / 255.0));
            for (int i = 0; i < nt; i++) w.write("f " + (tri[3 * i] + 1) + " " + (tri[3 * i + 1] + 1) + " " + (tri[3 * i + 2] + 1) + "\n");
        } finally { w.close(); }
    }
}
