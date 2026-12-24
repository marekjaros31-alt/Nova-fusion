package cz.maros.phonemodule.vision;

import java.io.ByteArrayOutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.HashMap;
import java.util.Map;

/**
 * TSDF objem (vzdálenost od povrchu) a síť Surface Nets - převzato z projektu VoxelMap 1.7 (TsdfVolume.kt, MapExporter.kt, MeshTools.kt),
 * přepsáno do Javy pro panel Vize. Prostor je rozdělený na bloky 8×8×8 kostek; bloky vznikají jen u pozorovaných povrchů.
 * Kostka nese průměrnou vzdálenost od povrchu (kladná = před povrchem, záporná = za ním), váhu a barvu z kamery.
 * Souřadnice: x = východ, y = sever, z = nahoru [m] (jako SLAM MAROS); export glTF převádí na Y nahoru (x, z, -y).
 * Jedno vlákno (Model3d).
 */
public final class Tsdf {
    public static final int B = 8, B3 = B * B * B, MAX_WEIGHT = 64;

    /** Trojúhelníková síť: pozice / normály xyz, barvy rgba, indexy trojúhelníků. */
    public static final class Mesh {
        public final float[] pos, nrm; public final byte[] col; public final int nv; public final int[] idx; public final int ni;
        Mesh(float[] p, float[] n, byte[] c, int nv, int[] idx, int ni) { pos = p; nrm = n; col = c; this.nv = nv; this.idx = idx; this.ni = ni; }
        public int triangles() { return ni / 3; }
    }

    static final class Block { final float[] t = new float[B3]; final byte[] w = new byte[B3], r = new byte[B3], g = new byte[B3], b = new byte[B3]; }

    public final float vs; public final float trunc; public final int maxBlocks;
    private final HashMap<Long, Block> blocks = new HashMap<Long, Block>();
    private long cKey = Long.MIN_VALUE; private Block cBlk;
    public long integrated;

    public Tsdf(float voxel, int maxBlocks) { vs = voxel; trunc = voxel * 3f; this.maxBlocks = maxBlocks; }

    public int blockCount() { return blocks.size(); }
    public boolean full() { return blocks.size() >= maxBlocks; }
    public void clear() { blocks.clear(); cKey = Long.MIN_VALUE; cBlk = null; integrated = 0; }

    static int fdiv(int a, int b) { int q = a / b; return (a % b != 0 && (a < 0) != (b < 0)) ? q - 1 : q; }
    static long pack(int x, int y, int z) { return ((long) (x & 0x1FFFFF) << 42) | ((long) (y & 0x1FFFFF) << 21) | (long) (z & 0x1FFFFF); }
    static int ux(long k) { return (int) (k << 1 >> 43); }
    static int uy(long k) { return (int) (k << 22 >> 43); }
    static int uz(long k) { return (int) (k << 43 >> 43); }

    private Block block(int bx, int by, int bz, boolean create) {
        long k = pack(bx, by, bz);
        if (k == cKey && cBlk != null) return cBlk;
        Block b = blocks.get(k);
        if (b == null) { if (!create || blocks.size() >= maxBlocks) return null; b = new Block(); blocks.put(k, b); }
        cKey = k; cBlk = b; return b;
    }

    /** Volný prostor: paprsek z kamery o k povrchu p (bez pásu ±2·trunc u povrchu). Kostky, které tvrdí povrch tam, kde je vidět skrz,
     *  ztrácejí váhu – chybné body (odlesky, špatná hloubka) z modelu postupně zmizí. Nové bloky nevytváří. */
    public int carve(float ox, float oy, float oz, float px, float py, float pz) {
        float dx = px - ox, dy = py - oy, dz = pz - oz, len = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
        float end = len - 2 * trunc; if (end <= vs) return 0;
        float ux = dx / len, uy = dy / len, uz = dz / len; int hit = 0; long lastKey = Long.MIN_VALUE; int lastLi = -1;
        for (float s = vs; s < end; s += vs) {
            float sx = ox + ux * s, sy = oy + uy * s, sz = oz + uz * s;
            int ix = (int) Math.floor(sx / vs), iy = (int) Math.floor(sy / vs), iz = (int) Math.floor(sz / vs);
            int bx = fdiv(ix, B), by = fdiv(iy, B), bz = fdiv(iz, B);
            Block bl = block(bx, by, bz, false);
            if (bl == null) continue;
            int li = (ix - bx * B) + B * ((iy - by * B) + B * (iz - bz * B));
            long k = pack(bx, by, bz); if (k == lastKey && li == lastLi) continue; lastKey = k; lastLi = li;
            int w = bl.w[li];
            if (w > 0 && w <= 3 && bl.t[li] < 0.5f) {             // slabě potvrzený povrch, ale paprsek tudy prošel (silné stěny zůstávají)
                w -= 1; bl.w[li] = (byte) w; if (w == 0) bl.t[li] = 1f; else bl.t[li] = Math.min(1f, bl.t[li] + 0.25f);
                hit++;
            }
        }
        return hit;
    }

    /** Jedno měření: kamera v o, povrch v p, barva 0xRRGGBB (-1 = bez barvy), váha 1-3. */
    public void integrate(float ox, float oy, float oz, float px, float py, float pz, int rgb, int weight) {
        float dx = px - ox, dy = py - oy, dz = pz - oz, len = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (len < 1e-3f) return;
        float ux = dx / len, uy = dy / len, uz = dz / len, t = trunc;
        int cr = (rgb >> 16) & 255, cg = (rgb >> 8) & 255, cb = rgb & 255;
        integrated++;
        for (float s = -t; s <= t + 1e-6f; s += vs) {
            float sx = px + ux * s, sy = py + uy * s, sz = pz + uz * s;
            int ix = (int) Math.floor(sx / vs), iy = (int) Math.floor(sy / vs), iz = (int) Math.floor(sz / vs);
            int bx = fdiv(ix, B), by = fdiv(iy, B), bz = fdiv(iz, B);
            Block bl = block(bx, by, bz, true);
            if (bl == null) continue;
            int li = (ix - bx * B) + B * ((iy - by * B) + B * (iz - bz * B));
            float sdf = Math.max(-1f, Math.min(1f, -s / t));
            int w = bl.w[li];
            bl.t[li] = (bl.t[li] * w + sdf * weight) / (w + weight);
            if (rgb >= 0 && Math.abs(s) <= vs * 1.5f) {
                int r0 = bl.r[li] & 255, g0 = bl.g[li] & 255, b0 = bl.b[li] & 255;
                if (r0 == 0 && g0 == 0 && b0 == 0) { bl.r[li] = (byte) cr; bl.g[li] = (byte) cg; bl.b[li] = (byte) cb; }
                else { bl.r[li] = (byte) (r0 + (cr - r0) * 3 / 10); bl.g[li] = (byte) (g0 + (cg - g0) * 3 / 10); bl.b[li] = (byte) (b0 + (cb - b0) * 3 / 10); }
            }
            if (w < MAX_WEIGHT) bl.w[li] = (byte) Math.min(w + weight, MAX_WEIGHT);
        }
    }

    private float sample(int ix, int iy, int iz, int[] rgbOut, int ri, int minW) {
        int bx = fdiv(ix, B), by = fdiv(iy, B), bz = fdiv(iz, B);
        Block bl = block(bx, by, bz, false);
        if (bl == null) return Float.NaN;
        int li = (ix - bx * B) + B * ((iy - by * B) + B * (iz - bz * B));
        if (bl.w[li] < minW) return Float.NaN;
        if (rgbOut != null) rgbOut[ri] = ((bl.r[li] & 255) << 16) | ((bl.g[li] & 255) << 8) | (bl.b[li] & 255);
        return bl.t[li];
    }

    /** Náhled: středy kostek u povrchu (|tsdf| < 0,4, aspoň minW měření): {x, y, z, rgb} × n. */
    public float[] surfacePoints(int maxPoints, int minW) {
        int total = 0;
        for (Block bl : blocks.values()) for (int i = 0; i < B3; i++) if (bl.w[i] >= minW && Math.abs(bl.t[i]) < 0.4f) total++;
        int stride = total > maxPoints ? (total + maxPoints - 1) / maxPoints : 1, n = (total + stride - 1) / stride, o = 0, seen = 0;
        float[] out = new float[n * 4];
        for (Map.Entry<Long, Block> en : blocks.entrySet()) {
            long k = en.getKey(); Block bl = en.getValue(); int bx = ux(k) * B, by = uy(k) * B, bz = uz(k) * B;
            for (int i = 0; i < B3; i++) {
                if (bl.w[i] < minW || Math.abs(bl.t[i]) >= 0.4f) continue;
                if (seen++ % stride != 0 || o + 4 > out.length) continue;
                out[o++] = (bx + i % B + 0.5f) * vs; out[o++] = (by + (i / B) % B + 0.5f) * vs; out[o++] = (bz + i / (B * B) + 0.5f) * vs;
                int r = bl.r[i] & 255, g = bl.g[i] & 255, b = bl.b[i] & 255;
                out[o++] = Float.intBitsToFloat(r == 0 && g == 0 && b == 0 ? 0x999999 : (r << 16) | (g << 8) | b);
            }
        }
        return o == out.length ? out : java.util.Arrays.copyOf(out, o);
    }

    /** Surface Nets: vrchol na buňku 2×2×2 se změnou znaménka, čtverec přes každou hranu, která povrch protíná. minW = min. počet měření. */
    public Mesh extract(int minW) {
        HashMap<Long, Integer> cell = new HashMap<Long, Integer>();
        FL pos = new FL(), nrm = new FL(); BL col = new BL(); IL idx = new IL();
        float[] v = new float[8]; int[] c = new int[8];
        for (Long key : blocks.keySet()) {
            int bx = ux(key), by = uy(key), bz = uz(key);
            for (int lz = 0; lz < B; lz++) for (int ly = 0; ly < B; ly++) for (int lx = 0; lx < B; lx++) {
                int x = bx * B + lx, y = by * B + ly, z = bz * B + lz; boolean ok = true, neg = false, po = false;
                for (int i = 0; i < 8; i++) {
                    float val = sample(x + (i & 1), y + ((i >> 1) & 1), z + ((i >> 2) & 1), c, i, minW);
                    if (Float.isNaN(val) || val >= 0.99f || val <= -0.99f) { ok = false; break; }
                    v[i] = val; if (val < 0) neg = true; else po = true;
                }
                if (!ok || !neg || !po) continue;
                float sx = 0, sy = 0, sz = 0; int n = 0;
                for (int i = 0; i < 8; i++) for (int bit = 1; bit <= 4; bit <<= 1) {
                    if ((i & bit) != 0) continue;
                    int j = i | bit; float a = v[i], b = v[j];
                    if ((a < 0) == (b < 0)) continue;
                    float t = a / (a - b);
                    float ax = i & 1, ay = (i >> 1) & 1, az = (i >> 2) & 1, jx = j & 1, jy = (j >> 1) & 1, jz = (j >> 2) & 1;
                    sx += ax + (jx - ax) * t; sy += ay + (jy - ay) * t; sz += az + (jz - az) * t; n++;
                }
                pos.add((x + 0.5f + sx / n) * vs); pos.add((y + 0.5f + sy / n) * vs); pos.add((z + 0.5f + sz / n) * vs);
                float gx = (v[1] + v[3] + v[5] + v[7]) - (v[0] + v[2] + v[4] + v[6]), gy = (v[2] + v[3] + v[6] + v[7]) - (v[0] + v[1] + v[4] + v[5]),
                      gz = (v[4] + v[5] + v[6] + v[7]) - (v[0] + v[1] + v[2] + v[3]), gl = (float) Math.sqrt(gx * gx + gy * gy + gz * gz);
                if (gl > 1e-6f) { gx /= gl; gy /= gl; gz /= gl; } else { gx = 0; gy = 0; gz = 1; }
                nrm.add(gx); nrm.add(gy); nrm.add(gz);
                int rr = 0, gg = 0, bb = 0, nc = 0;
                for (int i = 0; i < 8; i++) if (c[i] != 0) { rr += (c[i] >> 16) & 255; gg += (c[i] >> 8) & 255; bb += c[i] & 255; nc++; }
                if (nc == 0) { rr = gg = bb = 153; nc = 1; }
                col.add((byte) (rr / nc)); col.add((byte) (gg / nc)); col.add((byte) (bb / nc)); col.add((byte) 255);
                cell.put(pack(x, y, z), pos.n / 3 - 1);
            }
        }
        float[] p = pos.a, nn = nrm.a;
        for (Map.Entry<Long, Integer> en : cell.entrySet()) {
            long k = en.getKey(); int x = ux(k), y = uy(k), z = uz(k);
            float v0 = sample(x, y, z, null, 0, minW);
            if (Float.isNaN(v0)) continue;
            for (int axis = 0; axis < 3; axis++) {
                float v1 = axis == 0 ? sample(x + 1, y, z, null, 0, minW) : axis == 1 ? sample(x, y + 1, z, null, 0, minW) : sample(x, y, z + 1, null, 0, minW);
                if (Float.isNaN(v1) || (v0 < 0) == (v1 < 0)) continue;
                Integer i1, i2, i3; int i0 = en.getValue();
                if (axis == 0) { i1 = cell.get(pack(x, y - 1, z)); i2 = cell.get(pack(x, y - 1, z - 1)); i3 = cell.get(pack(x, y, z - 1)); }
                else if (axis == 1) { i1 = cell.get(pack(x, y, z - 1)); i2 = cell.get(pack(x - 1, y, z - 1)); i3 = cell.get(pack(x - 1, y, z)); }
                else { i1 = cell.get(pack(x - 1, y, z)); i2 = cell.get(pack(x - 1, y - 1, z)); i3 = cell.get(pack(x, y - 1, z)); }
                if (i1 == null || i2 == null || i3 == null) continue;
                tri(p, nn, idx, i0, i1, i2); tri(p, nn, idx, i0, i2, i3);
            }
        }
        return new Mesh(pos.a, nrm.a, col.a, pos.n / 3, idx.a, idx.n);
    }

    private static void tri(float[] p, float[] nn, IL idx, int a, int b, int c) {
        float e1x = p[b * 3] - p[a * 3], e1y = p[b * 3 + 1] - p[a * 3 + 1], e1z = p[b * 3 + 2] - p[a * 3 + 2];
        float e2x = p[c * 3] - p[a * 3], e2y = p[c * 3 + 1] - p[a * 3 + 1], e2z = p[c * 3 + 2] - p[a * 3 + 2];
        float fx = e1y * e2z - e1z * e2y, fy = e1z * e2x - e1x * e2z, fz = e1x * e2y - e1y * e2x;
        float ax = nn[a * 3] + nn[b * 3] + nn[c * 3], ay = nn[a * 3 + 1] + nn[b * 3 + 1] + nn[c * 3 + 1], az = nn[a * 3 + 2] + nn[b * 3 + 2] + nn[c * 3 + 2];
        if (fx * ax + fy * ay + fz * az >= 0) { idx.add(a); idx.add(b); idx.add(c); } else { idx.add(a); idx.add(c); idx.add(b); }
    }

    /** Odstraní malé souvislé kusy sítě (odletky z chybné hloubky): méně než minTri trojúhelníků. */
    public static Mesh dropSmall(Mesh m, int minTri) {
        int nt = m.ni / 3; int[] par = new int[m.nv]; for (int i = 0; i < m.nv; i++) par[i] = i;
        for (int t = 0; t < nt; t++) { union(par, m.idx[t * 3], m.idx[t * 3 + 1]); union(par, m.idx[t * 3], m.idx[t * 3 + 2]); }
        int[] cnt = new int[m.nv]; for (int t = 0; t < nt; t++) cnt[find(par, m.idx[t * 3])]++;
        IL keep = new IL(); for (int t = 0; t < nt; t++) if (cnt[find(par, m.idx[t * 3])] >= minTri) { keep.add(m.idx[t * 3]); keep.add(m.idx[t * 3 + 1]); keep.add(m.idx[t * 3 + 2]); }
        return new Mesh(m.pos, m.nrm, m.col, m.nv, keep.a, keep.n);
    }
    private static int find(int[] p, int a) { while (p[a] != a) { p[a] = p[p[a]]; a = p[a]; } return a; }
    private static void union(int[] p, int a, int b) { a = find(p, a); b = find(p, b); if (a != b) p[a] = b; }

    /** Taubinovo vyhlazení (bez smrštění), jako MeshTools.smooth ve VoxelMap. */
    public static Mesh smooth(Mesh m, int iter) {
        int n = m.nv; float[] p = java.util.Arrays.copyOf(m.pos, n * 3), acc = new float[n * 3]; int[] deg = new int[n];
        for (int it = 0; it < iter * 2; it++) {
            float lam = (it & 1) == 0 ? 0.5f : -0.53f;
            java.util.Arrays.fill(acc, 0); java.util.Arrays.fill(deg, 0);
            for (int t = 0; t + 2 < m.ni; t += 3) for (int e = 0; e < 3; e++) {
                int a = m.idx[t + e], b = m.idx[t + (e + 1) % 3];
                for (int k = 0; k < 3; k++) { acc[a * 3 + k] += p[b * 3 + k]; acc[b * 3 + k] += p[a * 3 + k]; }
                deg[a]++; deg[b]++;
            }
            for (int i = 0; i < n; i++) if (deg[i] > 0) for (int k = 0; k < 3; k++) p[i * 3 + k] += lam * (acc[i * 3 + k] / deg[i] - p[i * 3 + k]);
        }
        return new Mesh(p, m.nrm, m.col, n, m.idx, m.ni);
    }

    /** glTF 2.0 binární (GLB), barevná síť; souřadnice převedené na Y nahoru: (x, z, -y). Používá jen vrcholy trojúhelníků. */
    public static byte[] glb(Mesh m) {
        int[] remap = new int[m.nv]; java.util.Arrays.fill(remap, -1); int n = 0;
        for (int i = 0; i < m.ni; i++) if (remap[m.idx[i]] < 0) remap[m.idx[i]] = n++;
        int mi = m.ni, posB = n * 12, nrmB = n * 12, colB = n * 4, idxB = mi * 4, binLen = posB + nrmB + colB + idxB;
        ByteBuffer bin = ByteBuffer.allocate(binLen).order(ByteOrder.LITTLE_ENDIAN);
        float[] mn = { Float.MAX_VALUE, Float.MAX_VALUE, Float.MAX_VALUE }, mx = { -Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE };
        float[] P = new float[n * 3], N = new float[n * 3]; byte[] C = new byte[n * 4];
        for (int i = 0; i < m.nv; i++) {
            int j = remap[i]; if (j < 0) continue;
            P[j * 3] = m.pos[i * 3]; P[j * 3 + 1] = m.pos[i * 3 + 2]; P[j * 3 + 2] = -m.pos[i * 3 + 1];
            N[j * 3] = m.nrm[i * 3]; N[j * 3 + 1] = m.nrm[i * 3 + 2]; N[j * 3 + 2] = -m.nrm[i * 3 + 1];
            System.arraycopy(m.col, i * 4, C, j * 4, 4);
        }
        for (int i = 0; i < n * 3; i++) { bin.putFloat(P[i]); int a = i % 3; if (P[i] < mn[a]) mn[a] = P[i]; if (P[i] > mx[a]) mx[a] = P[i]; }
        for (int i = 0; i < n * 3; i++) bin.putFloat(N[i]);
        bin.put(C, 0, n * 4);
        for (int i = 0; i < mi; i++) bin.putInt(remap[m.idx[i]]);
        if (n == 0) { mn = new float[3]; mx = new float[3]; }
        String json = "{\"asset\":{\"version\":\"2.0\",\"generator\":\"MAROS Vize (TSDF z VoxelMap)\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0,\"name\":\"MAROS Vize\"}],"
            + "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1,\"COLOR_0\":2},\"indices\":3,\"material\":0,\"mode\":4}]}],"
            + "\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,1,1,1],\"metallicFactor\":0,\"roughnessFactor\":1},\"doubleSided\":true}],"
            + "\"buffers\":[{\"byteLength\":" + binLen + "}],\"bufferViews\":["
            + "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":" + posB + ",\"target\":34962},"
            + "{\"buffer\":0,\"byteOffset\":" + posB + ",\"byteLength\":" + nrmB + ",\"target\":34962},"
            + "{\"buffer\":0,\"byteOffset\":" + (posB + nrmB) + ",\"byteLength\":" + colB + ",\"target\":34962},"
            + "{\"buffer\":0,\"byteOffset\":" + (posB + nrmB + colB) + ",\"byteLength\":" + idxB + ",\"target\":34963}],\"accessors\":["
            + "{\"bufferView\":0,\"componentType\":5126,\"count\":" + n + ",\"type\":\"VEC3\",\"min\":[" + mn[0] + "," + mn[1] + "," + mn[2] + "],\"max\":[" + mx[0] + "," + mx[1] + "," + mx[2] + "]},"
            + "{\"bufferView\":1,\"componentType\":5126,\"count\":" + n + ",\"type\":\"VEC3\"},"
            + "{\"bufferView\":2,\"componentType\":5121,\"normalized\":true,\"count\":" + n + ",\"type\":\"VEC4\"},"
            + "{\"bufferView\":3,\"componentType\":5125,\"count\":" + mi + ",\"type\":\"SCALAR\"}]}";
        byte[] js;
        try { js = json.getBytes("UTF-8"); } catch (java.io.UnsupportedEncodingException e) { js = json.getBytes(); }
        int pad = (4 - js.length % 4) % 4; byte[] jp = java.util.Arrays.copyOf(js, js.length + pad); for (int i = js.length; i < jp.length; i++) jp[i] = ' ';
        ByteBuffer o = ByteBuffer.allocate(12 + 8 + jp.length + 8 + binLen).order(ByteOrder.LITTLE_ENDIAN);
        o.putInt(0x46546C67).putInt(2).putInt(12 + 8 + jp.length + 8 + binLen).putInt(jp.length).putInt(0x4E4F534A).put(jp).putInt(binLen).putInt(0x004E4942).put(bin.array());
        return o.array();
    }

    /** PLY binární síť s normálami a barvami (MeshLab, CloudCompare, Blender); souřadnice x = východ, y = sever, z = nahoru. */
    public static byte[] ply(Mesh m) {
        int nt = m.ni / 3;
        String head = "ply\nformat binary_little_endian 1.0\ncomment MAROS Vize: TSDF z obrazu kamery (x vychod, y sever, z nahoru)\nelement vertex " + m.nv
            + "\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n"
            + "element face " + nt + "\nproperty list uchar int vertex_indices\nend_header\n";
        ByteArrayOutputStream bo = new ByteArrayOutputStream();
        try { bo.write(head.getBytes("US-ASCII")); } catch (java.io.IOException e) { return new byte[0]; }
        ByteBuffer b = ByteBuffer.allocate(m.nv * 27 + nt * 13).order(ByteOrder.LITTLE_ENDIAN);
        for (int i = 0; i < m.nv; i++) {
            for (int k = 0; k < 3; k++) b.putFloat(m.pos[i * 3 + k]);
            for (int k = 0; k < 3; k++) b.putFloat(m.nrm[i * 3 + k]);
            b.put(m.col[i * 4]).put(m.col[i * 4 + 1]).put(m.col[i * 4 + 2]);
        }
        for (int t = 0; t < nt; t++) { b.put((byte) 3); b.putInt(m.idx[t * 3]); b.putInt(m.idx[t * 3 + 1]); b.putInt(m.idx[t * 3 + 2]); }
        bo.write(b.array(), 0, b.position());
        return bo.toByteArray();
    }

    /** Uzavře díry: každá okrajová smyčka s nejvýš maxEdges hranami se zaplní vějířem ze středu (barva a normála = průměr okraje).
     *  Vnější okraj skenu bývá dlouhý, takže zůstane otevřený. Vrací {mesh, počet uzavřených děr} přes holesFilled. */
    public static int holesFilled;
    public static Mesh fillHoles(Mesh m, int maxEdges) {
        holesFilled = 0;
        // seřazené pole orientovaných hran místo HashMap<Long> (klíč a<<32|b má u sousedních vrcholů skoro stejný hash → kolize)
        int nt = m.ni / 3 * 3; long[] dir = new long[nt]; int nd = 0;
        for (int t = 0; t + 2 < m.ni; t += 3) for (int e = 0; e < 3; e++) { int a = m.idx[t + e], b = m.idx[t + (e + 1) % 3]; dir[nd++] = ((long) a << 32) | (b & 0xFFFFFFFFL); }
        java.util.Arrays.sort(dir, 0, nd);
        // okrajová hrana a→b = opačná b→a v síti není; z každého vrcholu nejvýš jedna (jinak je okraj nejednoznačný)
        int[] next = new int[m.nv]; java.util.Arrays.fill(next, -1); boolean[] bad = new boolean[m.nv];
        for (int i = 0; i < nd; i++) {
            long k = dir[i]; if (i > 0 && dir[i - 1] == k) continue;
            int a = (int) (k >> 32), b = (int) k;
            if (java.util.Arrays.binarySearch(dir, 0, nd, ((long) b << 32) | (a & 0xFFFFFFFFL)) >= 0) continue;
            if (next[a] >= 0) bad[a] = true; else next[a] = b;
        }
        FL pos = new FL(), nrm = new FL(); BL col = new BL(); IL idx = new IL();
        for (int i = 0; i < m.nv * 3; i++) { pos.add(m.pos[i]); nrm.add(m.nrm[i]); }
        for (int i = 0; i < m.nv * 4; i++) col.add(m.col[i]);
        for (int i = 0; i < m.ni; i++) idx.add(m.idx[i]);
        boolean[] used = new boolean[m.nv]; int nv = m.nv; int[] loop = new int[maxEdges + 1];
        for (int s0 = 0; s0 < m.nv; s0++) {
            if (next[s0] < 0 || used[s0]) continue;
            int n = 0, v = s0; boolean ok = true;
            while (true) {
                if (bad[v] || next[v] < 0 || n > maxEdges) { ok = false; break; }
                loop[n++] = v; v = next[v];
                if (v == s0) break;
                if (used[v]) { ok = false; break; }
                used[v] = true;
            }
            used[s0] = true;
            if (!ok || n < 3 || n > maxEdges) { for (int i = 0; i < n; i++) used[loop[i]] = true; continue; }
            float cx = 0, cy = 0, cz = 0, nx = 0, ny = 0, nz = 0; int r = 0, g = 0, bb = 0;
            for (int i = 0; i < n; i++) { int q = loop[i]; cx += m.pos[q * 3]; cy += m.pos[q * 3 + 1]; cz += m.pos[q * 3 + 2];
                nx += m.nrm[q * 3]; ny += m.nrm[q * 3 + 1]; nz += m.nrm[q * 3 + 2]; r += m.col[q * 4] & 255; g += m.col[q * 4 + 1] & 255; bb += m.col[q * 4 + 2] & 255; }
            float nl = (float) Math.sqrt(nx * nx + ny * ny + nz * nz); if (nl < 1e-6f) { nl = 1; nz = 1; }
            pos.add(cx / n); pos.add(cy / n); pos.add(cz / n); nrm.add(nx / nl); nrm.add(ny / nl); nrm.add(nz / nl);
            col.add((byte) (r / n)); col.add((byte) (g / n)); col.add((byte) (bb / n)); col.add((byte) 255);
            int c = nv++;
            for (int i = 0; i < n; i++) { int a = loop[i], b = loop[(i + 1) % n]; idx.add(b); idx.add(a); idx.add(c); }   // opačný směr než okrajová hrana = stejná orientace
            holesFilled++;
        }
        return new Mesh(pos.a, nrm.a, col.a, nv, idx.a, idx.n);
    }

    /** Ponechá trojúhelníky, jejichž všechny vrcholy mají výšku (z, nahoru) v rozsahu z0..z1. */
    public static Mesh cropZ(Mesh m, float z0, float z1) {
        IL keep = new IL();
        for (int t = 0; t + 2 < m.ni; t += 3) {
            boolean in = true;
            for (int e = 0; e < 3; e++) { float z = m.pos[m.idx[t + e] * 3 + 2]; if (z < z0 || z > z1) { in = false; break; } }
            if (in) { keep.add(m.idx[t]); keep.add(m.idx[t + 1]); keep.add(m.idx[t + 2]); }
        }
        return new Mesh(m.pos, m.nrm, m.col, m.nv, keep.a, keep.n);
    }

    /** Výška (z) nejnižšího a nejvyššího použitého vrcholu. */
    public static float[] zRange(Mesh m) {
        float a = Float.MAX_VALUE, b = -Float.MAX_VALUE;
        for (int i = 0; i < m.ni; i++) { float z = m.pos[m.idx[i] * 3 + 2]; if (z < a) a = z; if (z > b) b = z; }
        return m.ni == 0 ? new float[] { 0, 0 } : new float[] { a, b };
    }

    /** Načte PLY uložené funkcí {@link #ply} (binární, x y z nx ny nz r g b, trojúhelníky); null = jiný formát. */
    public static Mesh readPly(byte[] d) {
        try {
            int he = -1; for (int i = 0; i + 10 < d.length && i < 4096; i++) if (d[i] == 'e' && new String(d, i, 11, "US-ASCII").equals("end_header\n")) { he = i + 11; break; }
            if (he < 0) return null;
            String head = new String(d, 0, he, "US-ASCII");
            if (!head.contains("binary_little_endian") || !head.contains("property uchar red")) return null;
            int nv = Integer.parseInt(head.split("element vertex ")[1].split("\n")[0].trim()), nf = Integer.parseInt(head.split("element face ")[1].split("\n")[0].trim());
            ByteBuffer b = ByteBuffer.wrap(d, he, d.length - he).order(ByteOrder.LITTLE_ENDIAN);
            float[] p = new float[nv * 3], n = new float[nv * 3]; byte[] c = new byte[nv * 4];
            for (int i = 0; i < nv; i++) {
                for (int k = 0; k < 3; k++) p[i * 3 + k] = b.getFloat();
                for (int k = 0; k < 3; k++) n[i * 3 + k] = b.getFloat();
                c[i * 4] = b.get(); c[i * 4 + 1] = b.get(); c[i * 4 + 2] = b.get(); c[i * 4 + 3] = (byte) 255;
            }
            int[] idx = new int[nf * 3]; int k = 0;
            for (int t = 0; t < nf; t++) { int cnt = b.get() & 255; for (int q = 0; q < cnt; q++) { int v = b.getInt(); if (q < 3) idx[k++] = v; } if (cnt < 3) k -= Math.min(cnt, 3); }
            return new Mesh(p, n, c, nv, idx, k);
        } catch (Throwable e) { return null; }
    }

    // ---- kolekce bez boxingu
    static final class FL { float[] a = new float[1 << 14]; int n; void add(float v) { if (n == a.length) a = java.util.Arrays.copyOf(a, n * 2); a[n++] = v; } }
    static final class IL { int[] a = new int[1 << 14]; int n; void add(int v) { if (n == a.length) a = java.util.Arrays.copyOf(a, n * 2); a[n++] = v; } }
    static final class BL { byte[] a = new byte[1 << 14]; int n; void add(byte v) { if (n == a.length) a = java.util.Arrays.copyOf(a, n * 2); a[n++] = v; } }
}
