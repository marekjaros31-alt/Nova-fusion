package cz.maros.phonemodule.operator;

import java.util.HashMap;

/**
 * 3D modely režimu Hra: barevné a jemně dělené (stromy, domy, bedny, branky, kruhy, mince, míč, kuličky, bagr, hasičské auto…).
 * Osa x dopředu, y doleva, z nahoru, počátek na zemi (jako ostatní modely v {@link Model3D}).
 */
final class GameMeshes {
    private GameMeshes() {}
    static final int WOOD = 0xFF8D6E63, WOOD_D = 0xFF6D4C41, BARK = 0xFF795548, LEAF1 = 0xFF66BB6A, LEAF2 = 0xFF43A047, LEAF3 = 0xFF9CCC65,
            PINE1 = 0xFF2E7D32, PINE2 = 0xFF388E3C, GLASS = 0xFF90CAF9, WHITE = 0xFFF5F5F5, DARK = 0xFF263238, GREY = 0xFF90A4AE,
            YELLOW = 0xFFFFC107, RED = 0xFFE53935, ORANGE = 0xFFFF7043, GOLD = 0xFFFFD54F, GOLD_D = 0xFFFFB300, TIRE = 0xFF1C1C1C, RIM = 0xFFB0BEC5, BURNT = 0xFF2B2522;

    // ---------------------------------------------------------------- primitiva
    /** Komolý kužel svisle (z0 → z1, poloměry r0 → r1), n stran; konvexní díl. */
    static void frustumZ(Model3D.Builder b, double x, double y, double z0, double z1, double r0, double r1, int n, int c, int cap) {
        double[][] a = new double[n][], t = new double[n][];
        for (int i = 0; i < n; i++) {
            double an = 2 * Math.PI * i / n, cs = Math.cos(an), sn = Math.sin(an);
            a[i] = new double[] { x + r0 * cs, y + r0 * sn, z0 }; t[i] = new double[] { x + r1 * cs, y + r1 * sn, z1 };
        }
        for (int i = 0; i < n; i++) { int j = (i + 1) % n; if (r1 > 1e-6) b.face(c, a[i], a[j], t[j], t[i]); else b.face(c, a[i], a[j], t[i]); }
        if (r0 > 1e-6 && cap != 0) b.face(cap, a);
        if (r1 > 1e-6 && cap != 0) b.face(cap, t);
        b.end();
    }
    interface Col { int at(int lat, int lon); }
    /** Koule ze svislých plátků (každý konvexní), barva podle pásu / segmentu. */
    static void sphere(Model3D.Builder b, double x, double y, double z, double R, int nLat, int nLon, Col col) {
        for (int k = 0; k < nLat; k++) {
            double a0 = -Math.PI / 2 + Math.PI * k / nLat, a1 = -Math.PI / 2 + Math.PI * (k + 1) / nLat;
            double z0 = z + R * Math.sin(a0), z1 = z + R * Math.sin(a1), r0 = R * Math.cos(a0), r1 = R * Math.cos(a1);
            double[][] lo = new double[nLon][], hi = new double[nLon][];
            for (int i = 0; i < nLon; i++) { double an = 2 * Math.PI * i / nLon; lo[i] = new double[] { x + r0 * Math.cos(an), y + r0 * Math.sin(an), z0 }; hi[i] = new double[] { x + r1 * Math.cos(an), y + r1 * Math.sin(an), z1 }; }
            for (int i = 0; i < nLon; i++) {
                int j = (i + 1) % nLon, c = col.at(k, i);
                if (r0 < 1e-6) b.face(c, lo[i], hi[j], hi[i]);
                else if (r1 < 1e-6) b.face(c, lo[i], lo[j], hi[i]);
                else b.face(c, lo[i], lo[j], hi[j], hi[i]);
            }
            if (r0 > 1e-6 && k > 0) b.face(col.at(k, 0), lo);
            if (r1 > 1e-6 && k < nLat - 1) b.face(col.at(k, 0), hi);
            b.end();
        }
    }
    static Col solid(final int c) { return new Col() { public int at(int a, int b) { return c; } }; }
    /** Koule s jemným stínováním (světlejší nahoře) – živější barva bez textur. */
    static Col soft(final int c, final int nLat) { return new Col() { public int at(int a, int b2) { return GameWorld.shade(c, 0.18 * (a / (double) Math.max(1, nLat - 1) - 0.35)); } }; }
    /** Trojboký hranol střechy: délka podél x, šířka w, výška h, spodní hrana z. */
    static void roof(Model3D.Builder b, double x, double y, double z, double len, double w, double h, int c, int gable) {
        double x0 = x - len / 2, x1 = x + len / 2, yl = y + w / 2, yr = y - w / 2, zt = z + h;
        double[] a = { x0, yl, z }, bb = { x0, yr, z }, t0 = { x0, y, zt }, c0 = { x1, yl, z }, d0 = { x1, yr, z }, t1 = { x1, y, zt };
        b.face(c, a, c0, t1, t0); b.face(c, d0, bb, t0, t1); b.face(gable, a, t0, bb); b.face(gable, c0, d0, t1); b.face(c, a, bb, d0, c0);
        b.end();
    }

    // ---------------------------------------------------------------- příroda
    private static final HashMap<String, Model3D.Mesh> cache = new HashMap<String, Model3D.Mesh>();
    static synchronized Model3D.Mesh get(String key) { return cache.get(key); }
    static synchronized Model3D.Mesh put(String key, Model3D.Mesh m) { cache.put(key, m); return m; }

    /** Listnatý strom (~7 m): kmen s větvemi, koruna z několika koulí. var = varianta barev, burnt = ohořelý. */
    static Model3D.Mesh tree(int var, boolean burnt, boolean lod) {
        String k = "tree" + var + burnt + lod; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        int bark = burnt ? BURNT : BARK, n = lod ? 7 : 12;
        frustumZ(b, 0, 0, 0, 3.4, 0.32, 0.2, n, bark, bark);
        b.beam(0, 0, 2.6, 0.9, 0.5, 3.9, 0.16, 0.16, bark); b.beam(0, 0, 2.8, -0.8, -0.6, 4.0, 0.15, 0.15, bark);
        if (!burnt) {
            int[][] pal = { { LEAF1, LEAF2, LEAF3 }, { 0xFF7CB342, 0xFF558B2F, 0xFFAED581 }, { 0xFFFFA726, 0xFFEF6C00, 0xFFFFCC80 } };
            int[] p = pal[var % pal.length]; int lat = lod ? 4 : 7, lon = lod ? 6 : 12;
            sphere(b, 0, 0, 4.9, 2.3, lat, lon, soft(p[0], lat));
            sphere(b, 1.3, 0.6, 4.2, 1.6, lat, lon, soft(p[1], lat));
            sphere(b, -1.2, -0.7, 4.4, 1.7, lat, lon, soft(p[2], lat));
            sphere(b, 0.2, -1.1, 5.8, 1.4, lat, lon, soft(p[0], lat));
        } else {
            for (int i = 0; i < 5; i++) { double a = i * 1.3; b.beam(0, 0, 3.2, Math.cos(a) * 1.6, Math.sin(a) * 1.6, 4.6 + (i % 2) * 0.8, 0.1, 0.1, bark); }
        }
        return put(k, b.mesh());
    }
    /** Jehličnan (~9 m): kmen a vrstvené kužely. */
    static Model3D.Mesh pine(boolean burnt, boolean lod) {
        String k = "pine" + burnt + lod; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder(); int n = lod ? 7 : 14;
        frustumZ(b, 0, 0, 0, 2.2, 0.3, 0.22, n, burnt ? BURNT : BARK, burnt ? BURNT : BARK);
        for (int i = 0; i < 4; i++) {
            double z0 = 1.6 + i * 1.75, r = 2.6 - i * 0.55;
            frustumZ(b, 0, 0, z0, z0 + 2.6, r, 0, n, burnt ? 0xFF3E2723 : (i % 2 == 0 ? PINE1 : PINE2), burnt ? 0xFF3E2723 : 0xFF1B5E20);
        }
        return put(k, b.mesh());
    }

    // ---------------------------------------------------------------- stavby
    /** Domek 8 × 7 m se sedlovou střechou, okny a dveřmi; ruin = rozbořený. */
    static Model3D.Mesh house(int roofCol, int wallVar, boolean ruin, boolean burnt) {
        String k = "house" + roofCol + wallVar + ruin + burnt; Model3D.Mesh m = get(k); if (m != null) return m;
        int[] walls = { 0xFFFFF3E0, 0xFFFFECB3, 0xFFE1F5FE, 0xFFF3E5F5, 0xFFE8F5E9 };
        int w = burnt ? 0xFF4E4440 : walls[wallVar % walls.length], rc = burnt ? 0xFF2B2522 : roofCol;
        Model3D.Builder b = new Model3D.Builder();
        if (ruin) {
            b.box(0, 3.4, 0.9, 8, 0.4, 1.8, w).box(0, -3.4, 0.5, 8, 0.4, 1.0, w).box(3.8, 0, 1.3, 0.4, 6.4, 2.6, w).box(-3.8, 1.5, 0.6, 0.4, 3.2, 1.2, w);
            for (int i = 0; i < 9; i++) b.box(-2.5 + (i % 3) * 2.2, -2 + (i / 3) * 1.9, 0.25, 1.1 + (i % 2) * 0.4, 0.9, 0.5, i % 3 == 0 ? rc : 0xFF8D8D8D);
            return put(k, b.mesh());
        }
        b.box(0, 0, 2.5, 8, 7, 5, w);
        roof(b, 0, 0, 5, 8.8, 7.8, 2.8, rc, w);
        b.box(2.2, 1.8, 7.0, 0.8, 0.8, 1.8, 0xFFB71C1C);                                       // komín
        for (int s = -1; s <= 1; s += 2) {
            for (int i = -1; i <= 1; i += 2) { b.box(i * 2.2, s * 3.51, 3.4, 1.4, 0.04, 1.2, burnt ? DARK : GLASS); b.box(i * 2.2, s * 3.53, 3.4, 1.6, 0.03, 0.12, WHITE); }
            b.box(s * 4.01, 1.6, 2.6, 0.04, 1.3, 1.2, burnt ? DARK : GLASS); b.box(s * 4.01, -1.6, 2.6, 0.04, 1.3, 1.2, burnt ? DARK : GLASS);
            b.box(s * 4.01, 1.6, 1.0, 0.04, 1.3, 1.0, burnt ? DARK : GLASS);
        }
        b.box(4.02, -1.4, 1.1, 0.06, 1.2, 2.2, burnt ? DARK : 0xFF6D4C41);                     // dveře
        b.box(4.3, -1.4, 0.08, 0.7, 1.6, 0.16, GREY);
        return put(k, b.mesh());
    }
    /** Činžovní dům 12 × 10 × 11 m (3 patra) s rovnou střechou. */
    static Model3D.Mesh bigHouse(int col, boolean ruin, boolean burnt) {
        String k = "big" + col + ruin + burnt; Model3D.Mesh m = get(k); if (m != null) return m;
        int w = burnt ? 0xFF4E4440 : GameWorld.mix(col, 0xFFFFFFFF, 0.55);
        Model3D.Builder b = new Model3D.Builder();
        if (ruin) { b.box(0, 4.8, 2, 12, 0.5, 4, w).box(5.8, 0, 3, 0.5, 10, 6, w).box(-2, -4.8, 1, 8, 0.5, 2, w); for (int i = 0; i < 12; i++) b.box(-4.5 + (i % 4) * 3, -3 + (i / 4) * 3, 0.35, 1.8, 1.4, 0.7, 0xFF9E9E9E); return put(k, b.mesh()); }
        b.box(0, 0, 5.5, 12, 10, 11, w);
        b.box(0, 0, 11.15, 12.4, 10.4, 0.3, burnt ? DARK : col);
        for (int fl = 0; fl < 3; fl++) for (int s = -1; s <= 1; s += 2) for (int i = 0; i < 4; i++) {
            double z = 2.2 + fl * 3.3;
            b.box(-4.5 + i * 3, s * 5.01, z, 1.6, 0.04, 1.6, burnt ? DARK : GLASS);
            b.box(s * 6.01, -3.6 + i * 2.4, z, 0.04, 1.4, 1.6, burnt ? DARK : GLASS);
        }
        b.box(6.03, 0, 1.2, 0.06, 2.2, 2.4, burnt ? DARK : 0xFF5D4037);
        b.box(6.6, 0, 3.0, 1.4, 3.0, 0.15, burnt ? DARK : col);                                 // stříška
        return put(k, b.mesh());
    }
    /** Nemocnice s heliportem na střeše (H) a červeným křížem. */
    static Model3D.Mesh hospital() {
        Model3D.Mesh m = get("hosp"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        b.box(0, 0, 4, 18, 14, 8, WHITE).box(0, 0, 8.1, 18.4, 14.4, 0.2, 0xFF90A4AE);
        frustumZ(b, 0, 0, 8.2, 8.3, 6, 6, 24, 0xFF546E7A, 0xFF546E7A);
        b.box(0, 0, 8.32, 0.8, 4.4, 0.04, WHITE).box(1.6, 0, 8.32, 0.8, 4.4, 0.04, WHITE).box(0.8, 0, 8.32, 2.4, 0.8, 0.04, WHITE);   // H
        b.box(9.02, 0, 6, 0.06, 3.2, 1, RED).box(9.02, 0, 6, 0.06, 1, 3.2, RED);                // kříž
        for (int i = 0; i < 6; i++) for (int s = -1; s <= 1; s += 2) b.box(-7.5 + i * 3, s * 7.01, 3, 2, 0.04, 1.6, GLASS);
        b.box(9.02, 0, 1.3, 0.06, 4, 2.6, GLASS);
        return put("hosp", b.mesh());
    }
    /** Hasičská zbrojnice s věží a vraty (základna k obraně). */
    static Model3D.Mesh station() {
        Model3D.Mesh m = get("stat"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        b.box(0, 0, 3, 14, 10, 6, 0xFFFFCCBC); roof(b, 0, 0, 6, 14.6, 10.6, 2.4, RED, 0xFFFFCCBC);
        b.box(-8.5, 0, 7, 4, 4, 14, 0xFFFFAB91); frustumZ(b, -8.5, 0, 14, 16.5, 3.2, 0, 4, RED, RED);
        for (int i = 0; i < 2; i++) b.box(7.02, -2.5 + i * 5, 2, 0.06, 3.6, 3.8, 0xFFB71C1C);
        b.box(-6.47, 0, 11, 0.06, 1.2, 1.2, 0xFF263238);
        return put("stat", b.mesh());
    }

    // ---------------------------------------------------------------- drobnosti
    static Model3D.Mesh crate() {
        Model3D.Mesh m = get("crate"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        b.box(0, 0, 0.6, 1.2, 1.2, 1.2, WOOD);
        for (int s = -1; s <= 1; s += 2) { b.box(s * 0.61, 0, 0.6, 0.03, 1.22, 0.14, WOOD_D); b.box(0, s * 0.61, 0.6, 1.22, 0.03, 0.14, WOOD_D); b.beam(s * 0.612, -0.55, 0.08, s * 0.612, 0.55, 1.12, 0.1, 0.02, WOOD_D); }
        b.box(0, 0, 1.21, 1.22, 1.22, 0.02, 0xFFA1887F);
        return put("crate", b.mesh());
    }
    static Model3D.Mesh barrel() {
        Model3D.Mesh m = get("barrel"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        frustumZ(b, 0, 0, 0, 1.25, 0.42, 0.42, 16, RED, 0xFFB71C1C);
        frustumZ(b, 0, 0, 0.3, 0.36, 0.43, 0.43, 16, 0xFFFFEB3B, 0xFFFFEB3B); frustumZ(b, 0, 0, 0.9, 0.96, 0.43, 0.43, 16, 0xFFFFEB3B, 0xFFFFEB3B);
        return put("barrel", b.mesh());
    }
    static Model3D.Mesh cone() {
        Model3D.Mesh m = get("cone"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        b.box(0, 0, 0.03, 0.5, 0.5, 0.06, ORANGE);
        frustumZ(b, 0, 0, 0.06, 0.35, 0.2, 0.15, 14, ORANGE, ORANGE); frustumZ(b, 0, 0, 0.35, 0.48, 0.15, 0.11, 14, WHITE, WHITE); frustumZ(b, 0, 0, 0.48, 0.75, 0.11, 0.02, 14, ORANGE, ORANGE);
        return put("cone", b.mesh());
    }
    static Model3D.Mesh fence(boolean broken) {
        String k = "fence" + broken; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        for (int i = 0; i < 3; i++) b.box(-2 + i * 2, 0, broken && i == 1 ? 0.25 : 0.55, 0.14, 0.14, broken && i == 1 ? 0.5 : 1.1, WOOD_D);
        if (broken) { b.beam(-2, 0, 0.8, 0.3, 0.1, 0.1, 0.08, 0.14, WOOD); b.beam(2, 0, 0.5, -0.2, -0.2, 0.08, 0.08, 0.14, WOOD); }
        else { b.box(0, 0, 0.85, 4.1, 0.06, 0.14, WOOD); b.box(0, 0, 0.45, 4.1, 0.06, 0.14, WOOD); }
        return put(k, b.mesh());
    }
    static Model3D.Mesh lamp() {
        Model3D.Mesh m = get("lamp"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        frustumZ(b, 0, 0, 0, 5.2, 0.11, 0.07, 10, 0xFF37474F, 0xFF37474F);
        b.beam(0, 0, 5.1, 0.9, 0, 5.3, 0.08, 0.08, 0xFF37474F);
        b.box(1.0, 0, 5.2, 0.6, 0.3, 0.14, 0xFFFFF59D);
        return put("lamp", b.mesh());
    }
    static Model3D.Mesh bench() {
        Model3D.Mesh m = get("bench"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        b.box(0, 0, 0.45, 0.5, 1.8, 0.06, WOOD).box(-0.22, 0, 0.75, 0.06, 1.8, 0.5, WOOD);
        for (int s = -1; s <= 1; s += 2) b.box(0, s * 0.8, 0.22, 0.45, 0.08, 0.45, DARK);
        return put("bench", b.mesh());
    }
    /** Branka 14 × 6 m se sítí (otevřená ve směru +x). */
    static Model3D.Mesh goal(int col) {
        String k = "goal" + col; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        for (int s = -1; s <= 1; s += 2) { frustumZ(b, 0, s * 7, 0, 6, 0.18, 0.18, 10, WHITE, WHITE); b.beam(0, s * 7, 6, -4, s * 7, 0.1, 0.12, 0.12, col); b.beam(-4, s * 7, 0.1, 0, s * 7, 0.1, 0.1, 0.1, col); }
        b.beam(0, -7, 6, 0, 7, 6, 0.36, 0.36, WHITE);
        for (int i = -6; i <= 6; i += 2) b.beam(0, i, 6, -4, i, 0.1, 0.03, 0.03, 0xCCFFFFFF);
        for (int z = 1; z < 6; z += 1) b.beam(-4 * (1 - z / 6.0), -7, z, -4 * (1 - z / 6.0), 7, z, 0.03, 0.03, 0xCCFFFFFF);
        return put(k, b.mesh());
    }
    /** Závodní kruh (poloměr 5 m) ze 32 segmentů; on = další na řadě. Rovina kruhu: y–z (průlet podél x). */
    static Model3D.Mesh ring(boolean on) {
        String k = "ring" + on; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        int n = 32; double R = 5;
        for (int i = 0; i < n; i++) {
            double a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
            b.beam(0, R * Math.cos(a0), R + R * Math.sin(a0), 0, R * Math.cos(a1), R + R * Math.sin(a1), 0.55, 0.55, on ? (i % 2 == 0 ? 0xFFFFEA00 : 0xFFFF6D00) : (i % 2 == 0 ? 0x9900E5FF : 0x992979FF));
        }
        return put(k, b.mesh());
    }
    /** Mince (svislý disk, točí se kurzem). */
    static Model3D.Mesh coin() {
        Model3D.Mesh m = get("coin"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        b.cylY(0, 0.9, -0.07, 0.07, 0.55, 24, GOLD, GOLD_D);
        b.cylY(0, 0.9, -0.09, 0.09, 0.32, 16, GOLD_D, 0xFFFFE082);
        return put("coin", b.mesh());
    }
    /** Hvězda / bonus (nitro). */
    static Model3D.Mesh bonus(int col) {
        String k = "bonus" + col; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        sphere(b, 0, 0, 1.2, 0.55, 6, 12, soft(col, 6));
        for (int i = 0; i < 5; i++) { double a = i * 2 * Math.PI / 5; b.beam(0, 0, 1.2, 0, Math.cos(a) * 1.1, 1.2 + Math.sin(a) * 1.1, 0.12, 0.3, col); }
        return put(k, b.mesh());
    }
    /** Míč pro autofotbal (poloměr R) – barevné panely. */
    static Model3D.Mesh ball(double R) {
        String k = "ball" + R; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        sphere(b, 0, 0, 0, R, 10, 16, new Col() { public int at(int a, int c) { return ((a / 2) + (c / 2)) % 3 == 0 ? 0xFF1E88E5 : ((a / 2) + (c / 2)) % 3 == 1 ? 0xFFFFFFFF : 0xFFFF7043; } });
        return put(k, b.mesh());
    }
    static final int[] MARBLE = { 0xFFE53935, 0xFF1E88E5, 0xFF43A047, 0xFFFDD835, 0xFF8E24AA, 0xFFFF7043, 0xFF00ACC1, 0xFFEC407A };
    static final String[] MARBLE_NAME = { "červená", "modrá", "zelená", "žlutá", "fialová", "oranžová", "tyrkysová", "růžová" };
    static Model3D.Mesh marble(int i, double R) {
        String k = "marble" + i + R; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        final int c = MARBLE[i % MARBLE.length];
        sphere(b, 0, 0, 0, R, 8, 14, new Col() { public int at(int a, int q) { return q % 7 == 0 ? 0xFFFFFFFF : GameWorld.shade(c, 0.22 * (a / 7.0 - 0.3)); } });
        return put(k, b.mesh());
    }
    /** Základna k obraně: kupole se štítem a vlajkou. */
    static Model3D.Mesh baseDome(boolean hit) {
        String k = "dome" + hit; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        frustumZ(b, 0, 0, 0, 1.2, 9, 9, 24, 0xFF78909C, 0xFF78909C);
        for (int i = 0; i < 6; i++) {
            double a0 = Math.PI / 2 * i / 6, a1 = Math.PI / 2 * (i + 1) / 6;
            frustumZ(b, 0, 0, 1.2 + 7 * Math.sin(a0), 1.2 + 7 * Math.sin(a1), 8 * Math.cos(a0), 8 * Math.cos(a1), 24, hit ? (i % 2 == 0 ? 0xFFFF5252 : 0xFFFF8A80) : (i % 2 == 0 ? 0xFF4FC3F7 : 0xFF81D4FA), 0xFF4FC3F7);
        }
        frustumZ(b, 0, 0, 8, 13, 0.08, 0.08, 6, DARK, DARK); b.box(0, 0.8, 12.3, 0.03, 1.6, 1.0, 0xFF43A047);
        return put(k, b.mesh());
    }
    /** Člověk k záchraně (mává) – kreslí se Model3D.walker. Plošina na střeše / skále: */
    static Model3D.Mesh pad(int col) {
        String k = "pad" + col; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        frustumZ(b, 0, 0, 0, 0.12, 3.2, 3.2, 24, col, col);
        b.box(0, 0, 0.13, 0.5, 2.2, 0.02, WHITE).box(0, 0, 0.13, 2.2, 0.5, 0.02, WHITE);
        return put(k, b.mesh());
    }
    /** Ukazatel cíle (šipka nad místem). */
    static Model3D.Mesh beacon(int col) {
        String k = "beacon" + col; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        frustumZ(b, 0, 0, 0, 0.1, 4, 4, 28, GameWorld.mix(col, 0xFFFFFFFF, 0.3), col);
        frustumZ(b, 0, 0, 5.5, 7.5, 0, 1.4, 12, col, col); frustumZ(b, 0, 0, 7.5, 9.5, 0.55, 0.55, 12, col, col);
        return put(k, b.mesh());
    }
    /** Trosky (kousek dřeva / zdi). */
    static Model3D.Mesh chunk(int col) {
        String k = "chunk" + col; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        b.box(0, 0, 0, 0.45, 0.3, 0.2, col);
        return put(k, b.mesh());
    }

    // ---------------------------------------------------------------- stroje
    /** Bagr (pásový, žlutý) bez ramene; rameno {@link #bagrArm}. */
    static Model3D.Mesh bagr() {
        Model3D.Mesh m = get("bagr"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        for (int s = -1; s <= 1; s += 2) {
            b.box(0, s * 1.15, 0.45, 4.0, 0.7, 0.9, 0xFF212121);
            for (int i = 0; i < 5; i++) b.cylY(-1.6 + i * 0.8, 0.45, s > 0 ? 0.78 : -1.52, s > 0 ? 1.52 : -0.78, 0.36, 14, 0xFF424242, 0xFF757575);
            for (int i = 0; i < 12; i++) b.box(-1.9 + i * 0.35, s * 1.15, 0.92, 0.16, 0.72, 0.06, 0xFF424242);
        }
        b.box(0, 0, 1.05, 1.4, 1.4, 0.3, 0xFF37474F);
        b.box(-0.4, 0, 1.75, 3.2, 2.4, 1.1, YELLOW);
        b.box(-1.95, 0, 1.9, 0.5, 2.4, 1.4, 0xFF616161);                                     // protiváha
        b.box(0.55, 0.65, 2.9, 1.3, 1.05, 1.5, YELLOW);
        b.box(1.21, 0.65, 2.95, 0.04, 0.95, 1.2, GLASS).box(0.55, 1.18, 2.95, 1.1, 0.04, 1.2, GLASS).box(0.55, 0.12, 2.95, 1.1, 0.04, 1.2, GLASS);
        b.box(0.55, 0.65, 3.68, 1.35, 1.1, 0.08, 0xFFFFA000);
        frustumZ(b, -1.2, -0.7, 2.3, 3.6, 0.09, 0.07, 8, DARK, DARK);                         // výfuk
        b.box(1.05, 1.15, 3.8, 0.12, 0.12, 0.12, 0xFFFF6F00);                                // maják
        return put("bagr", b.mesh());
    }
    /** Rameno bagru: lift 0 (lžíce dole u země) … 1 (nahoře); full = lžíce plná hlíny. Pivot v (1.0, −0.3, 2.0). */
    static Model3D.Mesh bagrArm(int lift8, boolean full) {
        String k = "arm" + lift8 + full; Model3D.Mesh m = get(k); if (m != null) return m;
        double lift = lift8 / 8.0;
        Model3D.Builder b = new Model3D.Builder();
        double px = 1.0, py = -0.3, pz = 2.0;
        double a1 = (-10 + 60 * lift) * Math.PI / 180, L1 = 3.4;                             // výložník
        double ex = px + Math.cos(a1) * L1, ez = pz + Math.sin(a1) * L1;
        double a2 = a1 - (95 - 40 * lift) * Math.PI / 180, L2 = 2.6;                         // násada
        double fx = ex + Math.cos(a2) * L2, fz = ez + Math.sin(a2) * L2;
        b.beam(px, py, pz, ex, py, ez, 0.45, 0.55, YELLOW);
        b.beam(ex, py, ez, fx, py, fz, 0.35, 0.4, YELLOW);
        b.beam(px - 0.2, py, pz - 0.3, ex - 0.4, py, ez - 0.25, 0.14, 0.14, 0xFFBDBDBD);       // hydraulika
        double bx = fx + 0.35, bz = fz - 0.1;                                                 // lžíce
        b.box(bx, py, bz, 0.8, 1.1, 0.7, 0xFF424242);
        for (int i = 0; i < 4; i++) b.box(bx + 0.45, py - 0.4 + i * 0.27, bz - 0.3, 0.18, 0.1, 0.1, 0xFFBDBDBD);
        if (full) sphere(b, bx, py, bz + 0.35, 0.5, 4, 8, solid(0xFF6D4C41));
        return put(k, b.mesh());
    }
    /** Hasičské auto (červené, žebřík, vodní dělo, majáky). */
    static Model3D.Mesh fireTruck(boolean flash) {
        String k = "fire" + flash; Model3D.Mesh m = get(k); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        b.box(1.7, 0, 1.45, 1.8, 2.3, 1.9, RED);
        b.box(2.62, 0, 1.75, 0.04, 2.0, 0.9, GLASS); b.box(1.8, 1.16, 1.75, 1.0, 0.04, 0.8, GLASS); b.box(1.8, -1.16, 1.75, 1.0, 0.04, 0.8, GLASS);
        b.box(-1.2, 0, 1.35, 4.0, 2.4, 1.7, RED);
        for (int i = 0; i < 3; i++) b.box(-2.4 + i * 1.2, 1.21, 1.35, 1.0, 0.03, 1.3, 0xFFC62828);
        b.box(-1.0, 0, 2.3, 4.6, 0.6, 0.12, 0xFFBDBDBD);
        for (int i = 0; i < 9; i++) b.box(-3.2 + i * 0.55, 0, 2.42, 0.06, 0.6, 0.06, 0xFFE0E0E0);
        b.box(-1.2, 0.9, 0.9, 4.0, 0.03, 0.12, 0xFFFFEB3B).box(-1.2, -0.9, 0.9, 4.0, 0.03, 0.12, 0xFFFFEB3B);
        b.box(1.7, 0.6, 2.47, 0.3, 0.5, 0.15, flash ? 0xFF2979FF : 0xFF0D47A1).box(1.7, -0.6, 2.47, 0.3, 0.5, 0.15, flash ? 0xFF0D47A1 : 0xFF2979FF);
        b.box(2.65, 0, 0.75, 0.1, 2.3, 0.3, 0xFFBDBDBD);
        frustumZ(b, 0.6, 0, 2.4, 2.75, 0.22, 0.18, 10, 0xFF9E9E9E, 0xFF9E9E9E);
        b.beam(0.6, 0, 2.7, 1.5, 0, 2.95, 0.14, 0.14, 0xFF9E9E9E);                           // vodní dělo
        double[][] wl = { { 1.8, 1 }, { 1.8, -1 }, { -2.2, 1 }, { -2.2, -1 } };
        int idx = 0;
        for (double[] w : wl) { boolean fr = w[0] > 0; b.wheel(w[0], 0.5, w[1] * 0.9, w[1] * 1.2, 0.5, fr, (fr ? 0 : 2) + (w[1] > 0 ? 1 : 0), TIRE, RIM, 0xFFE0E0E0); idx++; }
        return put(k, b.mesh());
    }
    /** Chodec v 16 fázích kroku (sdílené modely – bez nové sítě za každý snímek). */
    static Model3D.Mesh walker(double ph, double a) {
        int k = ((int) Math.floor(ph / (2 * Math.PI) * 16) % 16 + 16) % 16, ak = (int) Math.round(Math.max(0, Math.min(1, a)) * 4);
        String key = "walk" + k + "_" + ak; Model3D.Mesh m = get(key); if (m != null) return m;
        return put(key, Model3D.walker(k * 2 * Math.PI / 16, ak / 4.0));
    }
    /** Barevná varianta auta (provoz, soupeři). */
    static Model3D.Mesh carColor(int c) {
        String k = "car" + c; Model3D.Mesh m = get(k); if (m != null) return m;
        return put(k, new Model3D.Mesh(Model3D.M_CAR, c));
    }
}
