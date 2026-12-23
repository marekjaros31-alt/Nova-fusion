package cz.maros.phonemodule.ar;

import java.util.Random;

/**
 * Síťová mapa pro let dronem: trojúhelníky v metrech (x = východ, y = sever, z = nahoru) s barvou ARGB,
 * volitelně závodní brány. Vestavěná mapa „MAROS FPV park“ se generuje tady (bez stahování).
 */
final class MeshMap {
    float[] v = new float[0]; int[] col = new int[0]; int nt;            // 9 čísel a 1 barva na trojúhelník
    float[] gates = new float[0]; int ng;                                // brána: střed x y z, směr průletu nx ny, půlšířka, půlvýška
    float spawnX, spawnY, spawnZ, spawnYaw; boolean hasSpawn;            // start (yaw: úhel od východu proti směru hodin, °)

    void tri(float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz, int c) {
        if ((nt + 1) * 9 > v.length) { v = java.util.Arrays.copyOf(v, Math.max(900, v.length * 2)); col = java.util.Arrays.copyOf(col, v.length / 9); }
        int o = nt * 9; v[o] = ax; v[o + 1] = ay; v[o + 2] = az; v[o + 3] = bx; v[o + 4] = by; v[o + 5] = bz; v[o + 6] = cx; v[o + 7] = cy; v[o + 8] = cz;
        col[nt++] = c;
    }
    void quad(float[] a, float[] b, float[] c, float[] d, int col) { tri(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], col); tri(a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2], col); }
    /** Kvádr x0..x1, y0..y1, z0..z1; boky lehce tmavší než střecha. */
    void box(float x0, float y0, float z0, float x1, float y1, float z1, int c) {
        float[] p000 = { x0, y0, z0 }, p100 = { x1, y0, z0 }, p110 = { x1, y1, z0 }, p010 = { x0, y1, z0 };
        float[] p001 = { x0, y0, z1 }, p101 = { x1, y0, z1 }, p111 = { x1, y1, z1 }, p011 = { x0, y1, z1 };
        int side = shade(c, 0.88f);
        quad(p001, p101, p111, p011, c); quad(p000, p010, p110, p100, shade(c, 0.6f));
        quad(p000, p100, p101, p001, side); quad(p100, p110, p111, p101, side); quad(p110, p010, p011, p111, side); quad(p010, p000, p001, p011, side);
    }
    /** Kvádr natočený o úhel a (rad) kolem svislé osy se středem (cx, cy). */
    void boxRot(float cx, float cy, float hx, float hy, float z0, float z1, float a, int c) {
        float ca = (float) Math.cos(a), sa = (float) Math.sin(a);
        float[][] b = new float[8][];
        for (int i = 0; i < 8; i++) { float lx = (i & 1) == 0 ? -hx : hx, ly = (i & 2) == 0 ? -hy : hy, z = (i & 4) == 0 ? z0 : z1; b[i] = new float[] { cx + lx * ca - ly * sa, cy + lx * sa + ly * ca, z }; }
        int side = shade(c, 0.88f);
        quad(b[4], b[5], b[7], b[6], c); quad(b[0], b[2], b[3], b[1], shade(c, 0.6f));
        quad(b[0], b[1], b[5], b[4], side); quad(b[1], b[3], b[7], b[5], side); quad(b[3], b[2], b[6], b[7], side); quad(b[2], b[0], b[4], b[6], side);
    }
    void pyramid(float cx, float cy, float z0, float r, float h, int c) {
        float[] t = { cx, cy, z0 + h }, a = { cx - r, cy - r, z0 }, b = { cx + r, cy - r, z0 }, cc = { cx + r, cy + r, z0 }, d = { cx - r, cy + r, z0 };
        tri(a[0], a[1], a[2], b[0], b[1], b[2], t[0], t[1], t[2], c); tri(b[0], b[1], b[2], cc[0], cc[1], cc[2], t[0], t[1], t[2], shade(c, 0.85f));
        tri(cc[0], cc[1], cc[2], d[0], d[1], d[2], t[0], t[1], t[2], shade(c, 0.75f)); tri(d[0], d[1], d[2], a[0], a[1], a[2], t[0], t[1], t[2], shade(c, 0.9f));
    }
    static int shade(int c, float k) { return 0xFF000000 | Math.min(255, (int) (((c >> 16) & 255) * k)) << 16 | Math.min(255, (int) (((c >> 8) & 255) * k)) << 8 | Math.min(255, (int) ((c & 255) * k)); }

    /** Závodní brána: rám 4 trámy, otvor 2w × 2h, střed ve výšce zc, průlet ve směru a (rad). */
    void gate(float cx, float cy, float zc, float a, float w, float h, int c) {
        float t = 0.22f, nx = (float) Math.cos(a), ny = (float) Math.sin(a), px = -ny, py = nx;   // p = do strany
        boxRot(cx + px * (w + t / 2), cy + py * (w + t / 2), t / 2, t / 2, 0, zc + h + t, a, c);      // sloupky od země
        boxRot(cx - px * (w + t / 2), cy - py * (w + t / 2), t / 2, t / 2, 0, zc + h + t, a, c);
        boxRot(cx, cy, t / 2, w + t, zc + h, zc + h + t, a, shade(c, 1.1f));                            // horní trám
        boxRot(cx, cy, t / 2, w + t, zc - h - t, zc - h, a, shade(c, 1.1f));                            // spodní trám
        if (ng * 8 + 8 > gates.length) gates = java.util.Arrays.copyOf(gates, Math.max(64, gates.length * 2));
        int o = ng * 8; gates[o] = cx; gates[o + 1] = cy; gates[o + 2] = zc; gates[o + 3] = nx; gates[o + 4] = ny; gates[o + 5] = w; gates[o + 6] = h; ng++;
    }

    /** MAROS FPV park (společný se simulací – operator.FpvPark): 12 bran, bando, power loop, dive věž, rybník, stromy. */
    static MeshMap park() {
        cz.maros.phonemodule.operator.FpvPark p = cz.maros.phonemodule.operator.FpvPark.build();
        MeshMap m = new MeshMap();
        m.v = java.util.Arrays.copyOf(p.v, p.nt * 9); m.col = java.util.Arrays.copyOf(p.col, p.nt); m.nt = p.nt;
        for (int g = 0; g < p.ng; g++) {
            float[] q = java.util.Arrays.copyOfRange(p.gate, g * 8, g * 8 + 8);
            if (Math.abs(q[5]) > 0.5f) continue;                             // vodorovná (dive) brána – tady jen jako překážka
            if (m.ng * 8 + 8 > m.gates.length) m.gates = java.util.Arrays.copyOf(m.gates, Math.max(64, m.gates.length * 2));
            int o = m.ng * 8; m.gates[o] = q[0]; m.gates[o + 1] = q[1]; m.gates[o + 2] = q[2]; m.gates[o + 3] = q[3]; m.gates[o + 4] = q[4]; m.gates[o + 5] = q[6]; m.gates[o + 6] = q[7]; m.ng++;
        }
        m.spawnX = p.spawnX; m.spawnY = p.spawnY; m.spawnZ = p.spawnZ + 0.3f; m.spawnYaw = 90 - p.spawnYaw; m.hasSpawn = true;
        return m;
    }
}
