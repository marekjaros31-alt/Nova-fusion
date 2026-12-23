package cz.maros.phonemodule.ar;

/**
 * Modely pro honičku (místní souřadnice: x dopředu, y doleva, z nahoru, metry), barva na vrchol ARGB.
 * Alfa kanál barvy je příznak světla: 255 = běžný povrch, 1 / 2 = modrý maják (střídavě), 3 = stále svítí,
 * 4 = bílý / červený záblesk; u paprsku a stínu nese alfa intenzitu.
 */
final class Vehicles {
    /** Seznam vrcholů: poloha, normála, barva. */
    static final class VL {
        float[] p = new float[3 * 256], n = new float[3 * 256]; int[] c = new int[256]; int nv;
        void v(float x, float y, float z, float nx, float ny, float nz, int col) {
            if (nv == c.length) { p = java.util.Arrays.copyOf(p, p.length * 2); n = java.util.Arrays.copyOf(n, n.length * 2); c = java.util.Arrays.copyOf(c, c.length * 2); }
            p[3 * nv] = x; p[3 * nv + 1] = y; p[3 * nv + 2] = z; n[3 * nv] = nx; n[3 * nv + 1] = ny; n[3 * nv + 2] = nz; c[nv++] = col;
        }
        void tri(float[] a, float[] b, float[] d, int col) {
            float ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2], wx = d[0] - a[0], wy = d[1] - a[1], wz = d[2] - a[2];
            float nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, l = (float) Math.sqrt(nx * nx + ny * ny + nz * nz); if (l > 0) { nx /= l; ny /= l; nz /= l; }
            v(a[0], a[1], a[2], nx, ny, nz, col); v(b[0], b[1], b[2], nx, ny, nz, col); v(d[0], d[1], d[2], nx, ny, nz, col);
        }
        void quad(float[] a, float[] b, float[] d, float[] e, int col) { tri(a, b, d, col); tri(a, d, e, col); }
        /** Kvádr; volitelné zúžení horní plochy (tx, ty = ubrání z každé strany nahoře v x / y). */
        void box(float x0, float y0, float z0, float x1, float y1, float z1, int col) { boxT(x0, y0, z0, x1, y1, z1, 0, 0, 0, col); }
        void boxT(float x0, float y0, float z0, float x1, float y1, float z1, float tfx, float tbx, float ty, int col) {
            float[] a = { x0, y0, z0 }, b = { x1, y0, z0 }, d = { x1, y1, z0 }, e = { x0, y1, z0 };
            float[] A = { x0 + tbx, y0 + ty, z1 }, B = { x1 - tfx, y0 + ty, z1 }, D = { x1 - tfx, y1 - ty, z1 }, E = { x0 + tbx, y1 - ty, z1 };
            int side = shade(col, 0.9f), bot = shade(col, 0.6f);
            quad(A, B, D, E, col); quad(a, e, d, b, bot);
            quad(a, b, B, A, side); quad(b, d, D, B, side); quad(d, e, E, D, side); quad(e, a, A, E, side);
        }
        /** Válec podél osy y (kolo): střed (cx, cz), poloměr r, od y0 do y1. */
        void cylY(float cx, float y0, float y1, float cz, float r, int seg, int col, int hub) {
            for (int i = 0; i < seg; i++) {
                double a0 = 2 * Math.PI * i / seg, a1 = 2 * Math.PI * (i + 1) / seg;
                float x0 = cx + r * (float) Math.cos(a0), z0 = cz + r * (float) Math.sin(a0), x1 = cx + r * (float) Math.cos(a1), z1 = cz + r * (float) Math.sin(a1);
                quad(new float[] { x0, y0, z0 }, new float[] { x1, y0, z1 }, new float[] { x1, y1, z1 }, new float[] { x0, y1, z0 }, col);
                tri(new float[] { cx, y1, cz }, new float[] { x0, y1, z0 }, new float[] { x1, y1, z1 }, hub);
                tri(new float[] { cx, y0, cz }, new float[] { x1, y0, z1 }, new float[] { x0, y0, z0 }, hub);
            }
        }
        /** Disk ve vodorovné rovině z (barva středu a okraje – pro záři, stín, vrtule). */
        void disk(float cx, float cy, float z, float r, int seg, int cIn, int cOut) {
            for (int i = 0; i < seg; i++) {
                double a0 = 2 * Math.PI * i / seg, a1 = 2 * Math.PI * (i + 1) / seg;
                v(cx, cy, z, 0, 0, 1, cIn);
                v(cx + r * (float) Math.cos(a0), cy + r * (float) Math.sin(a0), z, 0, 0, 1, cOut);
                v(cx + r * (float) Math.cos(a1), cy + r * (float) Math.sin(a1), z, 0, 0, 1, cOut);
            }
        }
    }
    static int shade(int c, float k) { return (c & 0xFF000000) | Math.min(255, (int) (((c >> 16) & 255) * k)) << 16 | Math.min(255, (int) (((c >> 8) & 255) * k)) << 8 | Math.min(255, (int) ((c & 255) * k)); }

    static final int WHITE = 0xFFF4F6F7, BLUE = 0xFF0D47A1, NEON = 0xFFC6E000, GLASS = 0xFF1C262B, TYRE = 0xFF1A1A1A, RIM = 0xFFB0BEC5, DARK = 0xFF263238;

    /** Policejní auto (kombi ~ 4,7 × 1,8 m): bílá, modrý a reflexně žlutozelený pruh, maják, světla. */
    static VL policeCar() {
        VL m = new VL();
        m.boxT(-2.35f, -0.9f, 0.32f, 2.35f, 0.9f, 0.88f, 0.25f, 0.05f, 0.03f, WHITE);          // spodek karoserie
        m.box(-2.36f, -0.915f, 0.46f, 2.2f, 0.915f, 0.6f, BLUE);                               // pruhy na bocích
        m.box(-2.36f, -0.917f, 0.6f, 2.2f, 0.917f, 0.68f, NEON);
        m.boxT(-2.05f, -0.82f, 0.88f, 0.95f, 0.82f, 1.38f, 0.55f, 0.1f, 0.1f, GLASS);         // kabina (okna)
        m.box(-1.95f, -0.71f, 1.38f, 0.3f, 0.71f, 1.43f, WHITE);                                // střecha
        m.box(-0.75f, 0.02f, 1.43f, -0.45f, 0.55f, 1.55f, 0x011030FF);                        // maják: dvě poloviny střídavě
        m.box(-0.75f, -0.55f, 1.43f, -0.45f, -0.02f, 1.55f, 0x022050FF);
        m.box(-0.77f, -0.6f, 1.43f, -0.43f, 0.6f, 1.45f, DARK);
        m.box(2.3f, 0.45f, 0.62f, 2.37f, 0.78f, 0.76f, 0x03FFF6D5);                           // světlomety
        m.box(2.3f, -0.78f, 0.62f, 2.37f, -0.45f, 0.76f, 0x03FFF6D5);
        m.box(2.31f, -0.12f, 0.5f, 2.38f, 0.12f, 0.58f, 0x011030FF);                           // modrá v masce
        m.box(-2.38f, 0.5f, 0.66f, -2.33f, 0.8f, 0.82f, 0x03C62828);                          // zadní světla
        m.box(-2.38f, -0.8f, 0.66f, -2.33f, -0.5f, 0.82f, 0x03C62828);
        m.box(-2.4f, -0.85f, 0.32f, -2.3f, 0.85f, 0.45f, DARK); m.box(2.3f, -0.85f, 0.32f, 2.42f, 0.85f, 0.45f, DARK);   // nárazníky
        for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) {
            float cx = sx * 1.42f, y0 = sy > 0 ? 0.74f : -0.96f, y1 = sy > 0 ? 0.96f : -0.74f;
            m.cylY(cx, y0, y1, 0.33f, 0.33f, 10, TYRE, RIM);
        }
        return m;
    }

    /** Policejní vrtulník (~ EC135): modrostříbrný trup, ocasní nosník, ližiny, reflektor pod přídí; rotor zvlášť. */
    static VL heli() {
        VL m = new VL(); int B = 0xFF1565C0, S = 0xFFD5DDE2;
        m.boxT(-1.4f, -0.85f, 0.55f, 1.6f, 0.85f, 1.35f, 0.3f, 0.2f, 0.05f, B);                // trup dole modrý
        m.boxT(-1.2f, -0.8f, 1.35f, 1.3f, 0.8f, 2.05f, 0.7f, 0.4f, 0.18f, S);                  // horní stříbrná část
        m.boxT(1.3f, -0.7f, 0.65f, 2.45f, 0.7f, 1.75f, 0.75f, 0f, 0.15f, GLASS);               // prosklená příď
        m.box(-0.5f, -0.5f, 2.05f, 0.4f, 0.5f, 2.3f, S);                                       // kapota motorů
        m.box(-0.08f, -0.08f, 2.3f, 0.08f, 0.08f, 2.55f, DARK);                                 // stožár rotoru
        m.boxT(-6.2f, -0.24f, 1.25f, -1.2f, 0.24f, 1.7f, 0f, 0f, 0.06f, B);                    // ocasní nosník
        m.box(-6.5f, -0.06f, 1.25f, -5.7f, 0.06f, 2.9f, B);                                     // svislá ploutev (fenestron)
        m.box(-4.9f, -1.05f, 1.42f, -4.5f, 1.05f, 1.5f, S);                                     // vodorovný stabilizátor
        m.box(-4.85f, 1.05f, 1.4f, -4.6f, 1.12f, 1.55f, 0x0300E676); m.box(-4.85f, -1.12f, 1.4f, -4.6f, -1.05f, 1.55f, 0x03FF1744);   // poziční světla
        m.box(-6.35f, -0.08f, 2.9f, -6.1f, 0.08f, 3.0f, 0x04FF1744);                           // protisrážkový záblesk
        m.box(-0.3f, -0.12f, 0.45f, 0.1f, 0.12f, 0.55f, 0x04FFFFFF);                           // záblesk dole
        m.box(-3.2f, -0.255f, 1.35f, -1.6f, 0.255f, 1.55f, NEON);                               // reflexní pruh
        for (int sy = -1; sy <= 1; sy += 2) {                                                   // ližiny
            float y = sy * 1.0f;
            m.box(-1.3f, y - 0.05f, 0f, 1.7f, y + 0.05f, 0.08f, DARK);
            m.box(-0.8f, y - 0.04f, 0.08f, -0.7f, y + 0.04f, 0.6f, DARK); m.box(0.9f, y - 0.04f, 0.08f, 1.0f, y + 0.04f, 0.6f, DARK);
        }
        m.box(1.55f, -0.18f, 0.3f, 1.9f, 0.18f, 0.55f, DARK);                                   // reflektor pod přídí
        m.box(1.9f, -0.14f, 0.34f, 1.93f, 0.14f, 0.51f, 0x03FFF8E1);
        return m;
    }
    /** Hlavní rotor: 4 listy 5 m (kolem počátku, nad stožárem). */
    static VL rotor() {
        VL m = new VL();
        for (int k = 0; k < 4; k++) {
            double a = Math.PI / 2 * k; float c = (float) Math.cos(a), s = (float) Math.sin(a);
            float[] p0 = { -0.13f * s, 0.13f * c, 0 }, p1 = { 5f * c - 0.13f * s, 5f * s + 0.13f * c, 0 }, p2 = { 5f * c + 0.13f * s, 5f * s - 0.13f * c, 0 }, p3 = { 0.13f * s, -0.13f * c, 0 };
            m.quad(p0, p1, p2, p3, 0xFF37474F); m.quad(p3, p2, p1, p0, 0xFF37474F);
        }
        m.disk(0, 0, -0.01f, 5f, 24, 0x30000000 | 0x404040, 0x08000000 | 0x404040);           // rozmazaný kotouč (průsvitný, kreslí se v režimu stínu)
        return m;
    }
    /** FPV dron 5" (~ 0,25 m): rám X, tělo, LED (zelená vpředu, červená vzadu), vrtule zvlášť jako kotouče. */
    static VL drone() {
        VL m = new VL();
        for (int k = 0; k < 4; k++) {
            double a = Math.PI / 4 + Math.PI / 2 * k; float c = (float) Math.cos(a), s = (float) Math.sin(a);
            float hx = 0.012f; float[] p0 = { -hx * s, hx * c, 0 }, p1 = { 0.16f * c - hx * s, 0.16f * s + hx * c, 0 }, p2 = { 0.16f * c + hx * s, 0.16f * s - hx * c, 0 }, p3 = { hx * s, -hx * c, 0 };
            float[] q0 = { p0[0], p0[1], 0.012f }, q1 = { p1[0], p1[1], 0.012f }, q2 = { p2[0], p2[1], 0.012f }, q3 = { p3[0], p3[1], 0.012f };
            m.quad(q0, q1, q2, q3, 0xFF212121); m.quad(p3, p2, p1, p0, 0xFF111111);
            m.box(0.16f * c - 0.018f, 0.16f * s - 0.018f, 0.012f, 0.16f * c + 0.018f, 0.16f * s + 0.018f, 0.04f, 0xFF616161);   // motor
            m.disk(0.16f * c, 0.16f * s, 0.045f, 0.065f, 12, 0xFF9E9E9E, 0xFF424242);         // vrtule (rozmazaná)
        }
        m.box(-0.06f, -0.035f, 0.012f, 0.07f, 0.035f, 0.05f, 0xFFFF6D00);                       // tělo / baterie
        m.box(0.07f, -0.015f, 0.02f, 0.085f, 0.015f, 0.045f, DARK);                             // kamera
        m.box(0.03f, -0.02f, 0.0f, 0.06f, 0.02f, 0.012f, 0x0300E676); m.box(-0.06f, -0.02f, 0.0f, -0.03f, 0.02f, 0.012f, 0x03FF1744);   // LED
        return m;
    }
    /** Kužel paprsku podél +x, délka 1, poloměr konce tan(úhlu): teplá bílá u zdroje, k okraji do černa (aditivně). */
    static VL beam(float halfAngle) {
        VL m = new VL(); float r = (float) Math.tan(halfAngle); int seg = 20;
        for (int i = 0; i < seg; i++) {
            double a0 = 2 * Math.PI * i / seg, a1 = 2 * Math.PI * (i + 1) / seg;
            m.v(0, 0, 0, 1, 0, 0, 0xFF6E6550);
            m.v(1, r * (float) Math.cos(a0), r * (float) Math.sin(a0), 1, 0, 0, 0xFF0A0906);
            m.v(1, r * (float) Math.cos(a1), r * (float) Math.sin(a1), 1, 0, 0, 0xFF0A0906);
        }
        return m;
    }
    /** Kruhová skvrna (poloměr 1): světlo reflektoru na zemi / stín (alfa ve středu, k okraji 0). */
    static VL glow(int centre) { VL m = new VL(); m.disk(0, 0, 0, 1, 24, centre, centre & 0x00FFFFFF); return m; }
}
