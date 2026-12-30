package cz.maros.phonemodule.operator;

import java.util.Random;

/**
 * MAROS FPV park – vestavěná závodní a freestylová mapa (bez stahování), 200 × 200 m, x = východ, y = sever, z = nahoru [m].
 * Trojúhelníky s barvou, pevné kvádry pro srážky a podlahy (střechy, patra banda, lešení), závodní brány (i vodorovná
 * „dive“ brána shora) a start. Používá ji simulace (vložení do mapy, závod na čas) i 3D památky (let v mapě).
 *  - okruh 12 bran: start/cíl pod šachovnicovým obloukem, slalom vlajek, dvojitá „ladder“ brána, dive brána z věže,
 *    průlet bandem, power loop (oblouk 14 m), průlet mezi kontejnery, brána nad rybníkem;
 *  - bando (4 patra, okna, díry ve stropech, schodiště, zdi s grafity), lešení, rampy, kontejnery, stany diváků,
 *    stožáry světel, sítě, kužely, listnáče a jehličnany, cesty, parkoviště, rybník.
 */
public final class FpvPark {
    public float[] v = new float[0]; public int[] col = new int[0]; public int nt;      // 9 čísel a barva na trojúhelník
    public float[] box = new float[0]; public int nb;                                   // pevné kvádry: cx cy hx hy z0 z1 úhel
    public float[] gate = new float[0]; public int ng;                                  // brána: cx cy cz  nx ny nz  půlšířka půlvýška
    public float spawnX, spawnY, spawnZ, spawnYaw;                                      // yaw: kompas, ° (0 = sever)
    public static final float HALF = 100;

    void tri(float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz, int c) {
        if ((nt + 1) * 9 > v.length) { v = java.util.Arrays.copyOf(v, Math.max(9000, v.length * 2)); col = java.util.Arrays.copyOf(col, v.length / 9); }
        int o = nt * 9; v[o] = ax; v[o + 1] = ay; v[o + 2] = az; v[o + 3] = bx; v[o + 4] = by; v[o + 5] = bz; v[o + 6] = cx; v[o + 7] = cy; v[o + 8] = cz;
        col[nt++] = c;
    }
    void quad(float[] a, float[] b, float[] c, float[] d, int cl) { tri(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], cl); tri(a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2], cl); }
    static int shade(int c, float k) { return 0xFF000000 | Math.min(255, (int) (((c >> 16) & 255) * k)) << 16 | Math.min(255, (int) (((c >> 8) & 255) * k)) << 8 | Math.min(255, (int) ((c & 255) * k)); }
    void solid(float cx, float cy, float hx, float hy, float z0, float z1, float a) {
        if (nb * 7 + 7 > box.length) box = java.util.Arrays.copyOf(box, Math.max(700, box.length * 2));
        int o = nb * 7; box[o] = cx; box[o + 1] = cy; box[o + 2] = hx; box[o + 3] = hy; box[o + 4] = z0; box[o + 5] = z1; box[o + 6] = a; nb++;
    }
    /** Kvádr natočený o úhel a (rad, od východu proti směru hodin) se středem (cx, cy); solid = srážky / podlaha. */
    void boxR(float cx, float cy, float hx, float hy, float z0, float z1, float a, int c, boolean sol) {
        float ca = (float) Math.cos(a), sa = (float) Math.sin(a);
        float[][] b = new float[8][];
        for (int i = 0; i < 8; i++) { float lx = (i & 1) == 0 ? -hx : hx, ly = (i & 2) == 0 ? -hy : hy, z = (i & 4) == 0 ? z0 : z1; b[i] = new float[] { cx + lx * ca - ly * sa, cy + lx * sa + ly * ca, z }; }
        quad(b[4], b[5], b[7], b[6], c);
        if (z0 > 0.05f) quad(b[0], b[2], b[3], b[1], shade(c, 0.55f));
        quad(b[0], b[1], b[5], b[4], shade(c, 0.86f)); quad(b[1], b[3], b[7], b[5], shade(c, 0.74f)); quad(b[3], b[2], b[6], b[7], shade(c, 0.92f)); quad(b[2], b[0], b[4], b[6], shade(c, 0.8f));
        if (sol) solid(cx, cy, hx, hy, z0, z1, a);
    }
    void box(float x0, float y0, float z0, float x1, float y1, float z1, int c) { boxR((x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2, z0, z1, 0, c, true); }
    void flat(float x0, float y0, float x1, float y1, float z, int c) { quad(new float[] { x0, y0, z }, new float[] { x1, y0, z }, new float[] { x1, y1, z }, new float[] { x0, y1, z }, c); }
    void cone(float cx, float cy, float z0, float r, float h, int k, float rot, int c) {
        for (int i = 0; i < k; i++) {
            double a1 = rot + i * 2 * Math.PI / k, a2 = a1 + 2 * Math.PI / k;
            float f = 0.7f + 0.3f * (float) Math.cos(a1 - 0.8);
            tri(cx + r * (float) Math.cos(a1), cy + r * (float) Math.sin(a1), z0, cx + r * (float) Math.cos(a2), cy + r * (float) Math.sin(a2), z0, cx, cy, z0 + h, shade(c, f));
        }
    }
    /** Koruna listnáče: dvojitý jehlan se šestiúhelníkem. */
    void blob(float cx, float cy, float zb, float zr, float zt, float r, float rot, int c) {
        for (int i = 0; i < 6; i++) {
            double a1 = rot + i * Math.PI / 3, a2 = a1 + Math.PI / 3; float f = 0.72f + 0.3f * (float) Math.cos(a1 - 0.8);
            float x1 = cx + r * (float) Math.cos(a1), y1 = cy + r * (float) Math.sin(a1), x2 = cx + r * (float) Math.cos(a2), y2 = cy + r * (float) Math.sin(a2);
            tri(x1, y1, zr, x2, y2, zr, cx, cy, zt, shade(c, f)); tri(x2, y2, zr, x1, y1, zr, cx, cy, zb, shade(c, f * 0.7f));
        }
    }
    /** Svislá brána: otvor 2w × 2h se středem ve výšce zc, průlet ve směru a (rad); pruhy v barvě c a bílé. */
    void gate(float cx, float cy, float zc, float a, float w, float h, int c, boolean legs) {
        float t = 0.24f, nx = (float) Math.cos(a), ny = (float) Math.sin(a), px = -ny, py = nx;
        float zb = legs ? 0 : zc - h - t;
        for (int s = -1; s <= 1; s += 2) {
            float sx = cx + px * s * (w + t / 2), sy = cy + py * s * (w + t / 2);
            int seg = 4; float z0 = zb, zt = zc + h + t;
            for (int k = 0; k < seg; k++) boxR(sx, sy, t / 2, t / 2, z0 + (zt - z0) * k / seg, z0 + (zt - z0) * (k + 1) / seg, a, (k & 1) == 0 ? c : 0xFFF5F5F5, true);
        }
        for (int k = 0; k < 4; k++) {                                         // horní a spodní trám, pruhované
            float off = -w - t + (2 * w + 2 * t) * (k + 0.5f) / 4, hw = (w + t) / 4;
            boxR(cx + px * off, cy + py * off, t / 2, hw, zc + h, zc + h + t, a, (k & 1) == 0 ? shade(c, 1.12f) : 0xFFFFFFFF, true);
            boxR(cx + px * off, cy + py * off, t / 2, hw, zc - h - t, zc - h, a, (k & 1) == 1 ? shade(c, 1.12f) : 0xFFFFFFFF, true);
        }
        addGate(cx, cy, zc, nx, ny, 0, w, h);
    }
    /** Vodorovná brána (dive): rám v rovině země ve výšce z, průlet shora dolů. */
    void diveGate(float cx, float cy, float z, float w, int c) {
        float t = 0.24f;
        boxR(cx, cy + w + t / 2, w + t, t / 2, z - t, z, 0, c, true); boxR(cx, cy - w - t / 2, w + t, t / 2, z - t, z, 0, c, true);
        boxR(cx + w + t / 2, cy, t / 2, w, z - t, z, 0, 0xFFFFFFFF, true); boxR(cx - w - t / 2, cy, t / 2, w, z - t, z, 0, 0xFFFFFFFF, true);
        addGate(cx, cy, z - t / 2, 0, 0, -1, w, w);
    }
    void addGate(float cx, float cy, float cz, float nx, float ny, float nz, float w, float h) {
        if (ng * 8 + 8 > gate.length) gate = java.util.Arrays.copyOf(gate, Math.max(128, gate.length * 2));
        int o = ng * 8; gate[o] = cx; gate[o + 1] = cy; gate[o + 2] = cz; gate[o + 3] = nx; gate[o + 4] = ny; gate[o + 5] = nz; gate[o + 6] = w; gate[o + 7] = h; ng++;
    }
    void flag(float x, float y, float h, int c, float a) {
        boxR(x, y, 0.04f, 0.04f, 0, h, 0, 0xFF424242, true);
        float dx = (float) Math.cos(a) * 0.9f, dy = (float) Math.sin(a) * 0.9f;
        tri(x, y, h, x + dx, y + dy, h - 0.8f, x, y, h - 1.9f, c); tri(x, y, h, x, y, h - 1.9f, x + dx, y + dy, h - 0.8f, shade(c, 0.8f));
    }
    void tree(Random r, float x, float y) {
        float hh = 5 + r.nextFloat() * 9; boolean con = r.nextFloat() < 0.4f; float rot = r.nextFloat() * 3;
        boxR(x, y, 0.18f, 0.18f, 0, hh * (con ? 0.25f : 0.45f), rot, 0xFF5D4037, true);
        if (con) { cone(x, y, hh * 0.2f, hh * 0.22f, hh * 0.55f, 7, rot, 0xFF1B5E20); cone(x, y, hh * 0.5f, hh * 0.15f, hh * 0.5f, 7, rot, 0xFF2E7D32); }
        else blob(x, y, hh * 0.38f, hh * 0.62f, hh, 1.6f + hh * 0.18f, rot, r.nextBoolean() ? 0xFF388E3C : 0xFF558B2F);
        solid(x, y, 0.9f, 0.9f, hh * 0.45f, hh, 0);
    }

    /** Brany halove trati: vychod, sever, vyska stredu, smer pruletu [st. kompasu]. Sedm ctvercovych bran; 4 a 5 jsou nad sebou (Split-S). */
    static final float[][] HALL_G = { { -3, -9, 2.2f, 90 }, { 8, -8.5f, 3.4f, 65 }, { 11, 2, 1.6f, 350 }, { 2, 9.5f, 4.7f, 270 }, { 2, 9.5f, 1.5f, 90 }, { 0, 0.5f, 2.2f, 262 }, { -11.5f, -1, 3.0f, 190 } };
    /** Halova zavodni trat (inspirace vyzkumnou trati v Curychu: 7 ctvercovych bran v prostoru asi 30 x 30 x 8 m, vlastni rozvrzeni). */
    public static FpvPark hall() {
        FpvPark m = new FpvPark(); int[] gc = { 0xFFE53935, 0xFF1E88E5, 0xFFFFB300, 0xFF43A047, 0xFF43A047, 0xFF8E24AA, 0xFF00ACC1 };
        for (int i = -9; i < 9; i++) for (int j = -9; j < 9; j++) m.flat(i * 2, j * 2, i * 2 + 2, j * 2 + 2, 0.01f, ((i + j) & 1) == 0 ? 0xFF3A4148 : 0xFF343A41);
        for (int s = -1; s <= 1; s += 2) {                                                                  // steny s okny a barevnym pruhem, horni vazniky
            m.box(-18.3f, s > 0 ? 18 : -18.3f, 0, 18.3f, s > 0 ? 18.3f : -18, 8, 0xFF90A4AE); m.box(s > 0 ? 18 : -18.3f, -18, 0, s > 0 ? 18.3f : -18, 18, 8, 0xFF9FB0BA);
            for (int k = -4; k <= 4; k++) { m.boxR(k * 4, s * 17.97f, 1.4f, 0.02f, 5, 7, 0, 0xFFE1F5FE, false); m.boxR(s * 17.97f, k * 4, 0.02f, 1.4f, 5, 7, 0, 0xFFE1F5FE, false); }
            m.boxR(0, s * 17.96f, 18, 0.02f, 2.2f, 2.8f, 0, 0xFFFF6D00, false); m.boxR(s * 17.96f, 0, 0.02f, 18, 2.2f, 2.8f, 0, 0xFFFF6D00, false);
        }
        for (int k = -2; k <= 2; k++) { m.boxR(k * 8, 0, 0.12f, 18, 8, 8.3f, 0, 0xFFCFD8DC, true); for (int q = -1; q <= 1; q++) m.boxR(k * 8, q * 10, 0.6f, 0.25f, 7.8f, 8, 0, 0xFFFFFDE7, false); }
        for (int g = 0; g < HALL_G.length; g++) { float[] q = HALL_G[g]; m.gate(q[0], q[1], q[2], (float) Math.toRadians(90 - q[3]), 0.75f, 0.75f, gc[g], g != 4 && g != 3); }
        for (int s = -1; s <= 1; s += 2) m.box(2 - 0.12f, 9.5f + s * 1.0f - 0.08f, 0, 2 + 0.12f, 9.5f + s * 1.0f + 0.08f, 5.7f, 0xFFECEFF1);     // stojiny dvojite brany
        for (int k = 0; k < 3; k++) { m.box(-11.6f - k * 1.4f, -9.6f, 0, -10.6f - k * 1.4f, -8.4f, 0.35f, 0xFF455A64); }                       // startovni podia
        for (int k = 0; k < 3; k++) m.box(-14 + 0.0f, 14.2f + k * 1.0f, 0, 14, 15.2f + k * 1.0f, 0.5f + k * 0.5f, k % 2 == 0 ? 0xFF1565C0 : 0xFF1976D2);     // tribuna
        m.spawnX = -11.1f; m.spawnY = -9; m.spawnZ = 0.35f; m.spawnYaw = 90; return m;
    }

    public static FpvPark build() {
        FpvPark m = new FpvPark(); Random r = new Random(7);
        // ---- zem: tráva v odstínech, cesty, parkoviště, rybník
        for (int i = -10; i < 10; i++) for (int j = -10; j < 10; j++) {
            float x0 = i * 10, y0 = j * 10; int c = shade(((i * 7 + j * 13) & 3) == 0 ? 0xFF4E9A3E : ((i + j) & 1) == 0 ? 0xFF4CAF50 : 0xFF46A047, 0.92f + r.nextFloat() * 0.12f);
            m.flat(x0, y0, x0 + 10, y0 + 10, 0, c);
        }
        m.flat(-100, -4, 100, 4, 0.03f, 0xFF5F6368); m.flat(-4, -100, 4, 100, 0.03f, 0xFF5F6368);                 // silnice
        for (int k = -9; k < 10; k++) { m.flat(k * 10 - 1.5f, -0.12f, k * 10 + 1.5f, 0.12f, 0.04f, 0xFFF5F5F5); m.flat(-0.12f, k * 10 - 1.5f, 0.12f, k * 10 + 1.5f, 0.04f, 0xFFF5F5F5); }
        m.flat(45, -52, 76, -30, 0.03f, 0xFF707070);                                                        // parkoviště
        for (int k = 0; k < 8; k++) m.flat(47 + k * 4, -44.2f, 47.2f + k * 4, -38, 0.04f, 0xFFEEEEEE);
        int[] car = { 0xFFD32F2F, 0xFF1976D2, 0xFFFAFAFA, 0xFF212121, 0xFFFBC02D };
        for (int k = 0; k < 6; k++) { float x = 49 + k * 4 + (k > 2 ? 4 : 0); m.box(x - 0.9f, -43.5f, 0, x + 0.9f, -39, 1.0f, car[k % 5]); m.box(x - 0.8f, -42.5f, 1.0f, x + 0.8f, -40.2f, 1.45f, 0xFF90A4AE); }
        // rybník (nízko, modrý) s břehem
        for (int k = 0; k < 16; k++) {
            double a1 = k * Math.PI / 8, a2 = a1 + Math.PI / 8;
            m.tri(60, 55, 0.02f, 60 + 16 * (float) Math.cos(a1), 55 + 11 * (float) Math.sin(a1), 0.02f, 60 + 16 * (float) Math.cos(a2), 55 + 11 * (float) Math.sin(a2), 0.02f, 0xFF4FA3D9);
        }
        // hliněná dráha kolem okruhu
        int dirt = 0xFFA1887F;
        // ---- okruh 12 bran
        int[] gc = { 0xFFFF6D00, 0xFF2979FF, 0xFFFFD600, 0xFFE91E63 };
        // 0 start/cíl
        m.gate(0, 20, 1.8f, 0, 1.4f, 1.1f, gc[0], true);
        for (int k = 0; k < 10; k++) m.boxR(0, 14.6f + k * 1.2f, 0.12f, 0.6f, 4.2f, 4.5f, 0, (k & 1) == 0 ? 0xFF111111 : 0xFFFFFFFF, true);   // šachovnicový oblouk
        m.boxR(0, 14, 0.15f, 0.15f, 0, 4.5f, 0, 0xFF333333, true); m.boxR(0, 26, 0.15f, 0.15f, 0, 4.5f, 0, 0xFF333333, true);
        m.flat(-6, 14, -2, 26, 0.05f, 0xFF212121);                                                             // startovní plocha
        for (int k = 0; k < 4; k++) m.flat(-5.5f, 15 + k * 2.8f, -2.5f, 16.5f + k * 2.8f, 0.07f, 0xFFFFEB3B);
        // 1 slalom vlajek na východ
        for (int k = 0; k < 6; k++) m.flag(14 + k * 6, 20 + ((k & 1) == 0 ? 3 : -3), 3.2f, (k & 1) == 0 ? 0xFFFF1744 : 0xFF2979FF, (float) Math.PI);
        // 1 brána za slalomem
        m.gate(52, 20, 1.6f, 0, 1.3f, 1.0f, gc[1], true);
        // 2 ladder: dvě brány nad sebou (prolétá se horní)
        m.gate(68, 26, 1.6f, (float) Math.PI / 2, 1.3f, 1.0f, gc[2], true);
        m.ng--;                                                              // spodní patro je jen překážka – průlet horní
        m.gate(68, 26, 4.4f, (float) Math.PI / 2, 1.3f, 1.0f, gc[2], false);
        // 3 věž s dive bránou: lešení 9 m, průlet shora dolů
        float tx = 60, ty = 40;
        for (int k = 0; k < 4; k++) { float sx = tx + ((k & 1) == 0 ? -2.2f : 2.2f), sy = ty + ((k & 2) == 0 ? -2.2f : 2.2f); m.boxR(sx, sy, 0.12f, 0.12f, 0, 9, 0, 0xFF9E9E9E, true); }
        for (int z = 2; z <= 8; z += 3) { m.boxR(tx, ty - 2.2f, 2.3f, 0.06f, z, z + 0.12f, 0, 0xFFBDBDBD, true); m.boxR(tx, ty + 2.2f, 2.3f, 0.06f, z, z + 0.12f, 0, 0xFFBDBDBD, true); }
        m.diveGate(tx, ty, 9.2f, 1.6f, gc[3]);
        // 4 brána nad rybníkem
        m.gate(40, 62, 2.2f, (float) Math.PI, 1.4f, 1.1f, gc[0], true);
        // 5 power loop: oblouk 14 m (dvě věže a trám), průlet pod ním a pak smyčka
        float px0 = 12, py0 = 66;
        m.box(px0 - 9, py0 - 0.6f, 0, px0 - 7.8f, py0 + 0.6f, 14, 0xFF607D8B); m.box(px0 + 7.8f, py0 - 0.6f, 0, px0 + 9, py0 + 0.6f, 14, 0xFF607D8B);
        m.box(px0 - 9, py0 - 0.6f, 13, px0 + 9, py0 + 0.6f, 14.2f, 0xFFFF6D00);
        m.addGate(px0, py0, 6.5f, -1, 0, 0, 7.8f, 6.4f);
        // 6 bando: 4 patra, okna, díry ve stropech, schodiště, grafity
        float bx = -42, by = 48, bw = 18, bd = 11, fh = 3.5f;
        for (int fl = 0; fl < 4; fl++) {
            float z = fl * fh;
            for (int ix = 0; ix <= 3; ix++) for (int iy = 0; iy <= 1; iy++) { float x = bx + ix * bw / 3, y = by + iy * bd; m.box(x - 0.3f, y - 0.3f, z, x + 0.3f, y + 0.3f, z + fh, 0xFF9E9E9E); }
            float zs = z + fh;
            if (fl < 3) { m.box(bx - 0.4f, by - 0.4f, zs - 0.3f, bx + bw * 0.42f, by + bd + 0.4f, zs, 0xFFBDBDBD); m.box(bx + bw * 0.68f, by - 0.4f, zs - 0.3f, bx + bw + 0.4f, by + bd + 0.4f, zs, 0xFFBDBDBD); }
            else m.box(bx - 0.4f, by - 0.4f, zs - 0.3f, bx + bw + 0.4f, by + bd + 0.4f, zs, 0xFFB0B0B0);
            // zadní zeď s okny (pásy), boční zdi napůl
            m.box(bx, by + bd - 0.15f, z, bx + bw, by + bd + 0.15f, z + 0.9f, 0xFF8D8D8D);
            m.box(bx, by + bd - 0.15f, z + 2.4f, bx + bw, by + bd + 0.15f, z + fh - 0.3f, 0xFF8D8D8D);
            for (int w = 0; w < 4; w++) m.box(bx + w * bw / 3 - 0.5f, by + bd - 0.15f, z + 0.9f, bx + w * bw / 3 + 0.5f, by + bd + 0.15f, z + 2.4f, 0xFF8D8D8D);
            m.box(bx - 0.15f, by, z, bx + 0.15f, by + bd * 0.55f, z + fh - 0.3f, fl % 2 == 0 ? 0xFF7E57C2 : 0xFF8D8D8D);
            m.box(bx + bw - 0.15f, by + bd * 0.45f, z, bx + bw + 0.15f, by + bd, z + fh - 0.3f, fl % 2 == 1 ? 0xFF26A69A : 0xFF8D8D8D);
            for (int s = 0; s < 6; s++) m.box(bx + bw * 0.45f + s * 0.45f, by + 1, z + s * fh / 6, bx + bw * 0.45f + s * 0.45f + 0.45f, by + 2.4f, z + (s + 1) * fh / 6, 0xFFA0A0A0);   // schody
        }
        m.flat(bx + 0.2f, by + 0.2f, bx + bw - 0.2f, by + bd - 0.2f, 0.05f, 0xFF8A8A8A);
        m.addGate(bx + bw * 0.55f, by - 0.5f, 5.25f, 0, 1, 0, 2.2f, 1.4f);                      // 6: průlet bandem (1. patro, zepředu)
        m.addGate(bx - 0.5f, by + bd * 0.75f, 5.25f, -1, 0, 0, 2.0f, 1.3f);                      // 7: ven bokem
        // 8 kontejnery: průlet mezerou
        for (int k = 0; k < 4; k++) {
            float y = -18 - k * 2.6f; int c = k % 2 == 0 ? 0xFFC62828 : 0xFF1565C0;
            m.box(-60, y, 0, -54, y + 2.4f, 2.6f, c); m.box(-50, y, 0, -44, y + 2.4f, 2.6f, shade(c, 0.9f));
            if (k < 2) m.box(-60, y, 2.6f, -54, y + 2.4f, 5.2f, 0xFF2E7D32);
        }
        m.addGate(-52, -18, 1.5f, 0, -1, 0, 1.8f, 1.4f);
        // 9 rampy a skok (freestyle)
        for (int k = 0; k < 3; k++) {
            float x = -30 + k * 9, y = -50;
            float[] a = { x - 2, y, 0 }, b = { x + 2, y, 0 }, c = { x + 2, y + 6, 2.2f + k }, d = { x - 2, y + 6, 2.2f + k };
            m.quad(a, b, c, d, 0xFF8D6E63); m.box(x - 2, y + 6, 0, x + 2, y + 6.4f, 2.2f + k, 0xFF6D4C41);
        }
        m.gate(-12, -38, 2.0f, (float) Math.PI / 2, 1.4f, 1.1f, gc[1], true);
        // 10 brána u parkoviště, 11 poslední před cílem
        m.gate(40, -22, 1.7f, (float) Math.PI / 2, 1.3f, 1.0f, gc[2], true);
        m.gate(-16, 20, 1.6f, 0, 1.3f, 1.0f, gc[3], true);                    // 11: poslední před cílem
        // ---- stany diváků, stožáry světel, sítě, kužely
        for (int k = 0; k < 4; k++) {
            float x = -26 + k * 7, y = 8; int c = k % 2 == 0 ? 0xFFFFFFFF : 0xFFE53935;
            for (int s = 0; s < 4; s++) m.boxR(x + ((s & 1) == 0 ? -2 : 2), y + ((s & 2) == 0 ? -2 : 2), 0.05f, 0.05f, 0, 2.3f, 0, 0xFF9E9E9E, true);
            m.cone(x, y, 2.3f, 3.0f, 1.2f, 4, (float) Math.PI / 4, c);
            m.box(x - 2.5f, y - 4.2f, 0, x + 2.5f, y - 3.6f, 0.8f, 0xFF795548);   // lavice
        }
        for (int k = 0; k < 6; k++) {
            double a = k * Math.PI / 3 + 0.4; float x = (float) (84 * Math.cos(a)), y = (float) (84 * Math.sin(a));
            m.boxR(x, y, 0.18f, 0.18f, 0, 16, 0, 0xFF757575, true); m.box(x - 1.2f, y - 0.3f, 16, x + 1.2f, y + 0.3f, 16.8f, 0xFFFFF59D);
        }
        for (int k = 0; k < 10; k++) { m.boxR(-8 + k * 2.2f, 3.2f, 1.1f, 0.03f, 0, 1.8f, 0, 0x99263238, true); }   // síť u startu
        for (int k = 0; k < 24; k++) { float x = 8 + k * 2.5f, y = k % 2 == 0 ? 4.6f : -4.6f; m.cone(x, y, 0.04f, 0.18f, 0.5f, 5, 0, 0xFFFF6D00); }
        // ---- budovy po obvodu (okna jako pásy)
        int[] pal = { 0xFFB0BEC5, 0xFFD7CCC8, 0xFFFFCC80, 0xFF90A4AE, 0xFFEF9A9A, 0xFFCFD8DC };
        for (int k = 0; k < 18; k++) {
            double a = Math.PI * 2 * k / 18 + r.nextFloat() * 0.15;
            float rad = 93 + r.nextFloat() * 4, x = (float) (rad * Math.cos(a)), y = (float) (rad * Math.sin(a));
            if (Math.abs(x) < 9 || Math.abs(y) < 9) continue;
            float sx = 4 + r.nextFloat() * 4, sy = 4 + r.nextFloat() * 4, h = 6 + r.nextFloat() * (k % 5 == 0 ? 30 : 12);
            int c = pal[r.nextInt(pal.length)];
            m.box(x - sx, y - sy, 0, x + sx, y + sy, h, c);
            for (float z = 2.2f; z < h - 1; z += 3) m.boxR(x, y, sx + 0.05f, sy + 0.05f, z, z + 1.1f, 0, 0xFF37474F, false);
            m.box(x - sx * 0.3f, y - sy * 0.3f, h, x + sx * 0.3f, y + sy * 0.3f, h + 1.5f, shade(c, 0.8f));
        }
        // ---- stromy (mimo trať, cesty a stavby)
        for (int k = 0; k < 140; k++) {
            float x = (r.nextFloat() - 0.5f) * 180, y = (r.nextFloat() - 0.5f) * 180;
            if (Math.abs(x) < 7 || Math.abs(y) < 7 || Math.hypot(x - 60, y - 55) < 19 || x > 42 && x < 79 && y > -55 && y < -27 || Math.hypot(x - 60, y - 40) < 6 || Math.hypot(x, y) > 82) continue;
            boolean nearTrack = false; for (int g = 0; g < m.ng; g++) if (Math.hypot(x - m.gate[g * 8], y - m.gate[g * 8 + 1]) < 12) nearTrack = true;
            if (nearTrack || x > bx - 4 && x < bx + bw + 4 && y > by - 4 && y < by + bd + 4 || x > -64 && x < -40 && y > -32 && y < -14 || x > -36 && x < -6 && y > -54 && y < -40 || x > -30 && x < 2 && y > 2 && y < 12 || Math.hypot(x - px0, y - py0) < 11) continue;
            m.tree(r, x, y);
        }
        // start: na startovní ploše, čelem k bráně 0 (směr východ = 90° kompasu)
        m.spawnX = -4; m.spawnY = 20; m.spawnZ = 0.1f; m.spawnYaw = 90;
        return m;
    }
}
