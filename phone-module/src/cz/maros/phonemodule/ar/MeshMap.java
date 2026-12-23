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

    /** MAROS FPV park: tráva 160 × 160 m, okruh 8 bran, bando (3 patra bez stěn), budovy, stromy, kontejnery. */
    static MeshMap park() {
        MeshMap m = new MeshMap(); Random r = new Random(7);
        int g1 = 0xFF4CAF50, g2 = 0xFF43A047;
        for (int i = -8; i < 8; i++) for (int j = -8; j < 8; j++) {
            float x0 = i * 10, y0 = j * 10; int c = ((i + j) & 1) == 0 ? g1 : g2;
            m.quad(new float[] { x0, y0, 0 }, new float[] { x0 + 10, y0, 0 }, new float[] { x0 + 10, y0 + 10, 0 }, new float[] { x0, y0 + 10, 0 }, c);
        }
        m.box(-80, -3, 0, 80, 3, 0.03f, 0xFF616161);                       // silnice
        m.box(-3, -80, 0, 3, 80, 0.03f, 0xFF616161);
        // okruh bran (elipsa 32 × 20 m, proti směru hodin)
        int[] gc = { 0xFFFF6D00, 0xFF2979FF };
        for (int k = 0; k < 8; k++) {
            double t = Math.PI * 2 * k / 8 + 0.3;
            float x = (float) (32 * Math.cos(t)), y = (float) (20 * Math.sin(t)) + 25;
            float a = (float) Math.atan2(20 * Math.cos(t), -32 * Math.sin(t));
            m.gate(x, y, k == 4 ? 4.5f : 1.6f, a, 1.2f, 1.0f, gc[k & 1]);   // brána 5 nahoře na lešení
            if (k == 4) m.box(x - 1.6f, y - 1.6f, 0, x + 1.6f, y + 1.6f, 0.2f, 0xFF795548);
        }
        // bando: 3 patra, sloupy, stropy s otvorem
        float bx = -30, by = -28, w = 14, d = 9, fh = 3.6f;
        for (int fl = 0; fl < 3; fl++) {
            float z = fl * fh;
            for (int ix = 0; ix <= 2; ix++) for (int iy = 0; iy <= 1; iy++) { float x = bx + ix * w / 2, y = by + iy * d; m.box(x - 0.3f, y - 0.3f, z, x + 0.3f, y + 0.3f, z + fh, 0xFF9E9E9E); }
            float zs = z + fh;
            m.box(bx - 0.4f, by - 0.4f, zs, bx + w * 0.45f, by + d + 0.4f, zs + 0.3f, 0xFFBDBDBD);       // strop s otvorem uprostřed
            m.box(bx + w * 0.75f, by - 0.4f, zs, bx + w + 0.4f, by + d + 0.4f, zs + 0.3f, 0xFFBDBDBD);
            if (fl == 1) m.box(bx + w * 0.45f, by - 0.3f, z, bx + w * 0.75f, by + 0.3f, z + fh * 0.6f, 0xFF8D6E63);   // zbytek zdi
        }
        // budovy po obvodu
        int[] pal = { 0xFFB0BEC5, 0xFFD7CCC8, 0xFFFFCC80, 0xFF90A4AE, 0xFFEF9A9A, 0xFFCFD8DC };
        for (int k = 0; k < 16; k++) {
            double a = Math.PI * 2 * k / 16 + r.nextFloat() * 0.2;
            float rad = 58 + r.nextFloat() * 14, x = (float) (rad * Math.cos(a)), y = (float) (rad * Math.sin(a));
            float sx = 5 + r.nextFloat() * 6, sy = 5 + r.nextFloat() * 6, h = 6 + r.nextFloat() * (k % 4 == 0 ? 34 : 14);
            int c = pal[r.nextInt(pal.length)];
            m.box(x - sx, y - sy, 0, x + sx, y + sy, h, c);
            m.box(x - sx * 0.3f, y - sy * 0.3f, h, x + sx * 0.3f, y + sy * 0.3f, h + 1.5f, shade(c, 0.8f));
        }
        // stromy
        for (int k = 0; k < 40; k++) {
            float x = (r.nextFloat() - 0.5f) * 140, y = (r.nextFloat() - 0.5f) * 140;
            if (Math.abs(x) < 5 || Math.abs(y) < 5 || (Math.abs(x) < 40 && Math.abs(y - 25) < 26) || (x > -36 && x < -12 && y > -34 && y < -14)) continue;
            float hh = 3 + r.nextFloat() * 4;
            m.box(x - 0.25f, y - 0.25f, 0, x + 0.25f, y + 0.25f, hh * 0.4f, 0xFF6D4C41);
            m.pyramid(x, y, hh * 0.3f, 1.4f + r.nextFloat(), hh, 0xFF2E7D32);
        }
        // kontejnery a překážky
        for (int k = 0; k < 6; k++) { float x = 10 + k * 3.2f, y = -12; m.box(x, y, 0, x + 2.4f, y + 6, 2.6f, k % 2 == 0 ? 0xFFC62828 : 0xFF1565C0); }
        m.box(8, -14, 2.6f, 20, -10, 5.2f, 0xFF2E7D32);
        // start za branou 0
        float g0x = m.gates[0], g0y = m.gates[1]; float nx = m.gates[3], ny = m.gates[4];
        m.spawnX = g0x - nx * 8; m.spawnY = g0y - ny * 8; m.spawnZ = 0.4f; m.spawnYaw = (float) Math.toDegrees(Math.atan2(ny, nx)); m.hasSpawn = true;
        m.box(m.spawnX - 1, m.spawnY - 1, 0, m.spawnX + 1, m.spawnY + 1, 0.12f, 0xFFFFEB3B);
        return m;
    }
}
