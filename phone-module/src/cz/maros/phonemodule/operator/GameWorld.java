package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Random;

/**
 * Svět režimu Hra: herní ostrov (výšky, povrchy, silnice, rozmístění objektů) nebo skutečné okolí s herními úpravami.
 * Úpravy terénu (bagr, krátery od rakety) a rampy fungují v obou světech. Čistá Java (bez Androidu) – testuje se na PC.
 *
 * Ostrov ~1,3 km: náměstí se startem uprostřed, městečko na jihu, stadion na východě (derby, autofotbal), park skoků
 * na severovýchodě, Kopec na severozápadě (kuličky, sjezd), okružní silnice r = 380 m s provozem, pláž a moře.
 */
final class GameWorld {
    final boolean arena;
    /** Rovna louka misto ostrova (cvicne mapy FPV park a hala). */
    boolean flat; static final double FLAT_H = 2;
    GameWorld(boolean arena) { this.arena = arena; }

    // ---------------------------------------------------------------- místa ostrova
    static final double PLAZA_R = 48, LOOP_R = 380;
    static final double STAD_E = 250, STAD_N = -62, STAD_HL = 75, STAD_HW = 48;          // stadion: střed, půl délky (v), půl šířky (s)
    static final double TOWN_E = 0, TOWN_N = -260, TOWN_HL = 110, TOWN_HW = 80;            // městečko (obdélník ulic)
    static final double PARK_E = 260, PARK_N = 260, PARK_R = 95;                           // park skoků
    static final double HILL_E = -350, HILL_N = 330, HILL_H = 48, HILL_R = 125;            // Kopec
    static final double BASE_H = 2.0;                                                      // výška roviny ostrova

    /** Pobřeží ostrova ve směru th [rad]. */
    static double coast(double th) { return 615 + 45 * Math.sin(3 * th + 0.4) + 25 * Math.sin(7 * th + 1.3) + 12 * Math.sin(13 * th); }

    static double smooth(double t) { t = Math.max(0, Math.min(1, t)); return t * t * (3 - 2 * t); }
    /** Hladký šum (hodnotový, 2 oktávy) −1…1. */
    static double noise(double x, double y) { return 0.65 * vn(x, y) + 0.35 * vn(x * 2.13 + 17.1, y * 2.13 - 9.7); }
    private static double vn(double x, double y) {
        int xi = (int) Math.floor(x), yi = (int) Math.floor(y); double fx = x - xi, fy = y - yi;
        double a = h2(xi, yi), b = h2(xi + 1, yi), c = h2(xi, yi + 1), d = h2(xi + 1, yi + 1);
        double u = fx * fx * (3 - 2 * fx), v = fy * fy * (3 - 2 * fy);
        return (a + (b - a) * u) + ((c + (d - c) * u) - (a + (b - a) * u)) * v;
    }
    static double h2(int x, int y) { int h = x * 374761393 + y * 668265263; h = (h ^ (h >>> 13)) * 1274126177; h ^= h >>> 16; return (h & 0xFFFF) / 32767.5 - 1; }

    /** Silnice: okruh a ulice městečka (pro texturu, rovnání terénu a provoz). */
    static final List<double[]> ROADS = new ArrayList<double[]>();
    static {
        double[] loop = new double[129 * 2];
        for (int i = 0; i <= 128; i++) { double a = 2 * Math.PI * i / 128; loop[i * 2] = LOOP_R * Math.sin(a); loop[i * 2 + 1] = LOOP_R * Math.cos(a); }
        ROADS.add(loop);
        ROADS.add(new double[] { TOWN_E - TOWN_HL, TOWN_N + TOWN_HW, TOWN_E + TOWN_HL, TOWN_N + TOWN_HW, TOWN_E + TOWN_HL, TOWN_N - TOWN_HW, TOWN_E - TOWN_HL, TOWN_N - TOWN_HW, TOWN_E - TOWN_HL, TOWN_N + TOWN_HW });
        ROADS.add(new double[] { TOWN_E, TOWN_N + TOWN_HW, TOWN_E, TOWN_N - TOWN_HW });                    // hlavní ulice
        ROADS.add(new double[] { 0, -PLAZA_R, 0, TOWN_N + TOWN_HW });                                       // náměstí → městečko
        ROADS.add(new double[] { PLAZA_R, 0, LOOP_R, 0 });                                                  // náměstí → okruh (východ)
        ROADS.add(new double[] { 0, PLAZA_R, 0, LOOP_R });                                                  // náměstí → okruh (sever)
        ROADS.add(new double[] { -PLAZA_R, 0, -LOOP_R, 0 });
        ROADS.add(new double[] { STAD_E, 0, STAD_E, STAD_N + STAD_HW + 3 });                                // k vjezdu stadionu
    }
    static final double ROAD_HW = 4.2;
    /** Vzdálenost k nejbližší silnici [m] a do out[1] index silnice; out[2] = poloha podél úseku 0…1 (pro čáry). */
    static double roadDist(double e, double n, double[] out) {
        double best = 1e9; int bi = -1; double bt = 0;
        for (int r = 0; r < ROADS.size(); r++) {
            double[] p = ROADS.get(r);
            for (int i = 0; i + 3 < p.length; i += 2) {
                double ax = p[i], ay = p[i + 1], bx = p[i + 2], by = p[i + 3];
                if (Math.min(ax, bx) - 12 > e || Math.max(ax, bx) + 12 < e || Math.min(ay, by) - 12 > n || Math.max(ay, by) + 12 < n) continue;
                double dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy, t = L2 > 0 ? Math.max(0, Math.min(1, ((e - ax) * dx + (n - ay) * dy) / L2)) : 0;
                double d = Math.hypot(e - ax - t * dx, n - ay - t * dy);
                if (d < best) { best = d; bi = r; bt = (i / 2 + t) * Math.sqrt(L2); }
            }
        }
        if (out != null) { out[1] = bi; out[2] = bt; }
        return best;
    }

    static boolean inStadium(double e, double n, double m) { return Math.abs(e - STAD_E) < STAD_HL + m && Math.abs(n - STAD_N) < STAD_HW + m; }
    static boolean inTown(double e, double n, double m) { return Math.abs(e - TOWN_E) < TOWN_HL + m && Math.abs(n - TOWN_N) < TOWN_HW + m; }

    /** Základní výška ostrova bez ramp a úprav [m]; moře pod 0. */
    static double arenaBase(double e, double n) {
        double r = Math.hypot(e, n), c = coast(Math.atan2(n, e));
        if (r > c) return Math.max(-14, -0.6 - (r - c) * 0.06);
        double beach = smooth((c - r) / 38);                                           // pláž: z 0,2 m k rovině
        double h = 0.2 + (BASE_H - 0.2) * beach;
        double hills = 2.2 * noise(e / 140, n / 140) + 0.7 * noise(e / 37, n / 37);
        h += hills * smooth((c - r - 30) / 80);
        double dh = Math.hypot(e - HILL_E, n - HILL_N);                                 // Kopec (gauss + mírná terasa)
        h += HILL_H * Math.exp(-dh * dh / (2 * HILL_R * HILL_R * 0.36)) * (1 + 0.06 * noise(e / 20, n / 20));
        // rovné plochy: náměstí, stadion, městečko, park skoků, silnice
        double flat = 0;
        flat = Math.max(flat, 1 - smooth((r - PLAZA_R) / 25));
        flat = Math.max(flat, 1 - smooth(Math.max(Math.abs(e - STAD_E) - STAD_HL - 12, Math.abs(n - STAD_N) - STAD_HW - 12) / 25));
        flat = Math.max(flat, 1 - smooth(Math.max(Math.abs(e - TOWN_E) - TOWN_HL - 15, Math.abs(n - TOWN_N) - TOWN_HW - 15) / 30));
        flat = Math.max(flat, 1 - smooth((Math.hypot(e - PARK_E, n - PARK_N) - PARK_R) / 30));
        if (flat > 0) h += (BASE_H - h) * flat;
        double rd = roadDist(e, n, null);
        if (rd < 22 && dh > HILL_R * 0.9) { double k = 1 - smooth((rd - ROAD_HW - 1) / 16); h += (smoothAlong(e, n) - h) * k; }
        return h;
    }
    /** Výška pro silnici: krajina bez drobných nerovností (silnice kopíruje jen velké tvary). */
    private static double smoothAlong(double e, double n) {
        double r = Math.hypot(e, n), c = coast(Math.atan2(n, e));
        double h = 0.2 + (BASE_H - 0.2) * smooth((c - r) / 38);
        h += 2.2 * noise(e / 140, n / 140) * smooth((c - r - 30) / 80);
        if (1 - smooth((r - PLAZA_R) / 25) > 0) h += (BASE_H - h) * (1 - smooth((r - PLAZA_R) / 25));
        double dh = Math.hypot(e - HILL_E, n - HILL_N);
        h += HILL_H * Math.exp(-dh * dh / (2 * HILL_R * HILL_R * 0.36));
        if (inTown(e, n, 15) || inStadium(e, n, 12)) h = BASE_H;
        return h;
    }

    // ---------------------------------------------------------------- rampy (výška nad terénem) – oba světy
    static final class Ramp {
        double e, n, hdg, len, wid, h; int kind;              // kind 0 klín (skokánek), 1 dopadová (klesá), 2 val (oboustranný), 3 kopeček (bump)
        Ramp(double e, double n, double hdg, double len, double wid, double h, int kind) { this.e = e; this.n = n; this.hdg = hdg; this.len = len; this.wid = wid; this.h = h; this.kind = kind; }
        /** Výška rampy nad terénem v bodě (NaN = mimo). */
        double at(double pe, double pn) {
            double s = Math.sin(hdg * Math.PI / 180), c = Math.cos(hdg * Math.PI / 180), dx = pe - e, dy = pn - n;
            double f = dx * s + dy * c, l = dx * c - dy * s;                                   // f: podél (0 = začátek), l: napříč
            if (Math.abs(l) > wid / 2 || f < 0 || f > len) return Double.NaN;
            double t = f / len;
            switch (kind) {
                case 0: return h * Math.pow(t, 1.35);                                          // skokánek: na konci nejvyšší, mírně prohnutý
                case 1: return h * (1 - t);
                case 2: return h * Math.sin(Math.PI * t);
                default: return h * 0.5 * (1 - Math.cos(2 * Math.PI * t));
            }
        }
        double r() { return Math.hypot(len, wid); }
    }
    final List<Ramp> ramps = new ArrayList<Ramp>();

    // ---------------------------------------------------------------- úpravy terénu po 1 m (bagr, krátery)
    final HashMap<Long, float[]> dig = new HashMap<Long, float[]>();
    static final int CH = 16;
    double minE = 1e9, maxE = -1e9, minN = 1e9, maxN = -1e9;     // obal úprav (pro jemnou síť)
    int digVer;
    static int fdiv(int a, int b) { int q = a / b; if ((a % b != 0) && ((a < 0) != (b < 0))) q--; return q; }
    static int fmod(int a, int b) { int m = a % b; return m < 0 ? m + b : m; }
    static long ck(int i, int j) { return ((long) i << 32) ^ (j & 0xFFFFFFFFL); }
    float digAt(int x, int y) {
        float[] a = dig.get(ck(fdiv(x, CH), fdiv(y, CH)));
        return a == null ? 0 : a[fmod(y, CH) * CH + fmod(x, CH)];
    }
    /** Úprava terénu (bilineárně mezi body po 1 m). */
    double digH(double e, double n) {
        if (dig.isEmpty() || e < minE - 2 || e > maxE + 2 || n < minN - 2 || n > maxN + 2) return 0;
        int x = (int) Math.floor(e), y = (int) Math.floor(n); double fx = e - x, fy = n - y;
        double a = digAt(x, y), b = digAt(x + 1, y), c = digAt(x, y + 1), d = digAt(x + 1, y + 1);
        return (a + (b - a) * fx) + ((c + (d - c) * fx) - (a + (b - a) * fx)) * fy;
    }
    /** Změnit terén v kruhu: dh [m] ve středu, k okraji měkce (záporné = jáma). Vrací objem [m³] (kladný). */
    double deform(double e, double n, double rad, double dh) {
        double vol = 0; int r = (int) Math.ceil(rad);
        for (int y = (int) Math.floor(n) - r; y <= (int) Math.floor(n) + r + 1; y++) for (int x = (int) Math.floor(e) - r; x <= (int) Math.floor(e) + r + 1; x++) {
            double d = Math.hypot(x - e, y - n); if (d > rad) continue;
            double k = 0.5 * (1 + Math.cos(Math.PI * d / rad)), v = dh * k;
            long key = ck(fdiv(x, CH), fdiv(y, CH)); float[] a = dig.get(key);
            if (a == null) { a = new float[CH * CH]; dig.put(key, a); }
            int o = fmod(y, CH) * CH + fmod(x, CH);
            float nv = (float) Math.max(-8, Math.min(8, a[o] + v)); vol += Math.abs(nv - a[o]); a[o] = nv;
        }
        minE = Math.min(minE, e - rad); maxE = Math.max(maxE, e + rad); minN = Math.min(minN, n - rad); maxN = Math.max(maxN, n + rad);
        digVer++;
        return vol;
    }
    /** Kráter: jáma s valem kolem. */
    void crater(double e, double n, double rad, double depth) {
        deform(e, n, rad, -depth);
        for (int k = 0; k < 10; k++) { double a = k * Math.PI / 5; deform(e + Math.cos(a) * rad * 1.05, n + Math.sin(a) * rad * 1.05, rad * 0.45, depth * 0.12); }
    }
    void resetDig() { dig.clear(); minE = minN = 1e9; maxE = maxN = -1e9; digVer++; }

    // předpočítaná výška ostrova po 2 m (počítá se na pozadí; do té doby přímo)
    static final double HC_R = 720, HC_S = 2; static final int HC_N = (int) (2 * HC_R / HC_S) + 1;
    private volatile float[] hc;
    void buildCache() {
        if (flat) return;
        float[] a = new float[HC_N * HC_N];
        for (int j = 0; j < HC_N; j++) for (int i = 0; i < HC_N; i++) a[j * HC_N + i] = (float) arenaBase(-HC_R + i * HC_S, -HC_R + j * HC_S);
        hc = a;
    }
    boolean cacheReady() { return flat || hc != null; }
    double arenaH(double e, double n) {
        if (flat) return FLAT_H;
        float[] a = hc;
        double x = (e + HC_R) / HC_S, y = (n + HC_R) / HC_S;
        if (a == null || x < 0 || y < 0 || x >= HC_N - 1 || y >= HC_N - 1) return arenaBase(e, n);
        int i = (int) x, j = (int) y; double fx = x - i, fy = y - j; int o = j * HC_N + i;
        double p = a[o] + (a[o + 1] - a[o]) * fx, q = a[o + HC_N] + (a[o + HC_N + 1] - a[o + HC_N]) * fx;
        return p + (q - p) * fy;
    }

    /** Výška povrchu: základ (ostrov nebo skutečný terén h) + rampy + úpravy. */
    double height(double e, double n, double realH) {
        double h = arena ? arenaH(e, n) : realH;
        double rh = 0;
        for (int i = 0; i < ramps.size(); i++) { Ramp r = ramps.get(i); if (Math.abs(e - r.e) > r.r() || Math.abs(n - r.n) > r.r()) continue; double v = r.at(e, n); if (!Double.isNaN(v) && v > rh) rh = v; }
        return h + rh + digH(e, n);
    }
    /** Dotýká se dlaždice něčeho, co potřebuje jemnou síť (rampa, úprava)? */
    boolean detail(double e0, double n0, double L) {
        double e1 = e0 + L, n1 = n0 - L;
        if (!dig.isEmpty() && e1 > minE && e0 < maxE && n0 > minN && n1 < maxN) return true;
        for (Ramp r : ramps) if (r.e + r.r() > e0 && r.e - r.r() < e1 && r.n + r.r() > n1 && r.n - r.r() < n0) return true;
        return false;
    }

    // ---------------------------------------------------------------- povrch: barva a přilnavost
    static final int SEA = 0, SAND = 1, GRASS = 2, ROAD = 3, PLAZA = 4, PITCH = 5, DIRT = 6, ROCK = 7, TOWN = 8;
    final double[] tmp = new double[3];
    int surface(double e, double n) {
        if (!arena || flat) return GRASS;
        double h = arenaH(e, n);
        if (h < 0.05) return SEA;
        double r = Math.hypot(e, n), c = coast(Math.atan2(n, e));
        if (c - r < 26) return SAND;
        if (roadDist(e, n, tmp) < ROAD_HW) return ROAD;
        if (r < PLAZA_R) return PLAZA;
        if (Math.abs(e - STAD_E) < STAD_HL && Math.abs(n - STAD_N) < STAD_HW) return PITCH;
        if (inTown(e, n, 18)) return TOWN;
        if (Math.hypot(e - PARK_E, n - PARK_N) < PARK_R) return DIRT;
        double dh = Math.hypot(e - HILL_E, n - HILL_N);
        if (dh < HILL_R * 0.55 && noise(e / 9, n / 9) > -0.2) return ROCK;
        return GRASS;
    }
    /** Přilnavost a valivý odpor (mu, crr) pro auto. */
    double[] grip(double e, double n) {
        switch (surface(e, n)) {
            case ROAD: case PLAZA: case TOWN: return new double[] { 1.25, 0.011 };
            case PITCH: return new double[] { 1.0, 0.016 };
            case DIRT: return new double[] { 0.9, 0.02 };
            case SAND: return new double[] { 0.75, 0.05 };
            case ROCK: return new double[] { 0.95, 0.02 };
            default: return new double[] { 0.85, 0.025 };
        }
    }
    static int mix(int a, int b, double t) {
        t = Math.max(0, Math.min(1, t));
        int r = (int) (((a >> 16) & 255) * (1 - t) + ((b >> 16) & 255) * t), g = (int) (((a >> 8) & 255) * (1 - t) + ((b >> 8) & 255) * t), bl = (int) ((a & 255) * (1 - t) + (b & 255) * t);
        return 0xFF000000 | r << 16 | g << 8 | bl;
    }
    static int shade(int c, double k) { return mix(c, k > 0 ? 0xFFFFFFFF : 0xFF000000, Math.abs(k)); }
    /** Barva textury ostrova v bodě (sytá, „hračková“). */
    int color(double e, double n) {
        if (flat) return shade(mix(0xFF7CCB5B, 0xFF4E9F3D, 0.5 + 0.5 * noise(e / 6.3, n / 6.3)), 0.06 * noise(e / 1.7 + 40, n / 1.7));
        double h = arenaH(e, n);
        double nz = noise(e / 6.3, n / 6.3), nz2 = noise(e / 1.7 + 40, n / 1.7);
        double dg = digH(e, n);
        int c;
        if (h < 0.05) {                                                               // moře: od tyrkysové u pláže do hluboké modré
            double dep = -h;
            c = mix(0xFF4DD0E1, 0xFF1565C0, dep / 6);
            c = shade(c, 0.08 * nz2);
            if (dep < 0.35 && nz2 > 0.3) c = mix(c, 0xFFFFFFFF, 0.5);              // pěna u břehu
            return c;
        }
        double r = Math.hypot(e, n), cst = coast(Math.atan2(n, e));
        double rd = roadDist(e, n, tmp);
        if (rd < ROAD_HW) {
            c = shade(0xFF4A5560, 0.05 * nz2);
            double along = tmp[2], ri = tmp[1];
            if (rd < 0.14 && (ri == 0 ? (along % 9) < 4.5 : true)) c = ri == 0 ? 0xFFFFFFFF : 0xFFFFD54F;   // středová čára
            if (Math.abs(rd - (ROAD_HW - 0.35)) < 0.12) c = 0xFFECEFF1;               // krajnice
        } else if (cst - r < 26) {
            c = shade(mix(0xFFFFE082, 0xFFF6D27A, (cst - r) / 26), 0.06 * nz2);
        } else if (r < PLAZA_R) {
            boolean tl = ((int) Math.floor(e / 2) + (int) Math.floor(n / 2)) % 2 == 0;
            c = tl ? 0xFFE0D6C6 : 0xFFCFC2AE;
            if (r < 9) c = (int) (Math.atan2(n, e) / (Math.PI / 6) + 12) % 2 == 0 ? 0xFFFF8A65 : 0xFFFFCC80;   // barevná růžice
        } else if (Math.abs(e - STAD_E) < STAD_HL && Math.abs(n - STAD_N) < STAD_HW) {
            double x = e - STAD_E, y = n - STAD_N;
            c = ((int) Math.floor((x + STAD_HL) / 7.5)) % 2 == 0 ? 0xFF4CAF50 : 0xFF43A047;
            boolean line = Math.abs(Math.abs(x) - (STAD_HL - 2)) < 0.25 && Math.abs(y) < STAD_HW - 2 || Math.abs(Math.abs(y) - (STAD_HW - 2)) < 0.25 && Math.abs(x) < STAD_HL - 2
                    || Math.abs(x) < 0.25 && Math.abs(y) < STAD_HW - 2 || Math.abs(Math.hypot(x, y) - 12) < 0.25
                    || Math.abs(Math.abs(x) - (STAD_HL - 18)) < 0.25 && Math.abs(y) < 22 || Math.abs(Math.abs(y) - 22) < 0.25 && Math.abs(x) > STAD_HL - 18 && Math.abs(x) < STAD_HL - 2;
            if (line) c = 0xFFFFFFFF;
        } else if (inTown(e, n, 18)) {
            c = inTown(e, n, -6) ? shade(0xFFB0BEC5, 0.04 * nz2) : 0xFFD7CCC8;        // dlažba / chodník
        } else if (Math.hypot(e - PARK_E, n - PARK_N) < PARK_R) {
            c = shade(mix(0xFFBC8F6A, 0xFFA1785A, 0.5 + 0.5 * nz), 0.07 * nz2);
        } else {
            double dh = Math.hypot(e - HILL_E, n - HILL_N);
            c = mix(0xFF7CCB5B, 0xFF4E9F3D, 0.5 + 0.5 * nz);                          // tráva: světlá a tmavší skvrny
            c = shade(c, 0.06 * nz2);
            if (nz2 > 0.82) c = (int) ((e + n) * 7) % 3 == 0 ? 0xFFFFEB3B : (int) ((e - n) * 5) % 2 == 0 ? 0xFFFF80AB : 0xFFFFFFFF;   // kytičky
            if (dh < HILL_R * 0.55) { double k = smooth((HILL_R * 0.55 - dh) / 25); if (noise(e / 9, n / 9) > -0.2) c = mix(c, shade(0xFF9E9E9E, 0.12 * nz2), k); }
        }
        if (dg < -0.15) c = mix(c, 0xFF6D4C41, Math.min(1, -dg / 0.8));               // vykopaná hlína / kráter
        else if (dg > 0.15) c = mix(c, 0xFF8D6E63, Math.min(1, dg / 0.8));
        return c;
    }

    // ---------------------------------------------------------------- rozmístění objektů ostrova (deterministické)
    static final int O_TREE = 0, O_PINE = 1, O_HOUSE = 2, O_CRATE = 3, O_CONE = 4, O_FENCE = 5, O_WALL = 6, O_BARREL = 7, O_LAMP = 8, O_BENCH = 9, O_HOSPITAL = 10, O_GOAL = 11, O_TOWER = 12, O_BIGHOUSE = 13;
    /** {kind, e, n, hdg, scale, barva} */
    static List<double[]> layout(long seed) {
        List<double[]> out = new ArrayList<double[]>();
        Random rnd = new Random(seed);
        int[] roof = { 0xFFE53935, 0xFF1E88E5, 0xFF43A047, 0xFFFB8C00, 0xFF8E24AA, 0xFF00ACC1, 0xFFFDD835 };
        // městečko: domy podél obdélníku ulic a hlavní ulice
        for (int side = 0; side < 4; side++) for (int k = 0; k < 7; k++) {
            double t = (k + 0.5) / 7; double e, n, hd;
            if (side == 0) { e = TOWN_E - TOWN_HL + t * 2 * TOWN_HL; n = TOWN_N + TOWN_HW - 14; hd = 0; }
            else if (side == 1) { e = TOWN_E - TOWN_HL + t * 2 * TOWN_HL; n = TOWN_N - TOWN_HW + 14; hd = 180; }
            else if (side == 2) { e = TOWN_E - TOWN_HL + 14; n = TOWN_N - TOWN_HW + 20 + t * (2 * TOWN_HW - 40); hd = 270; }
            else { e = TOWN_E + TOWN_HL - 14; n = TOWN_N - TOWN_HW + 20 + t * (2 * TOWN_HW - 40); hd = 90; }
            if (Math.abs(e - TOWN_E) < 12) continue;                                   // hlavní ulice
            out.add(new double[] { rnd.nextInt(5) == 0 ? O_BIGHOUSE : O_HOUSE, e, n, hd, 0.9 + rnd.nextDouble() * 0.3, roof[rnd.nextInt(roof.length)] });
            if (rnd.nextInt(3) == 0) out.add(new double[] { O_TREE, e + (side < 2 ? 8 : 0), n + (side >= 2 ? 8 : 0), rnd.nextDouble() * 360, 0.8 + rnd.nextDouble() * 0.4, 0 });
        }
        for (int k = 0; k < 6; k++) out.add(new double[] { O_LAMP, TOWN_E + 6, TOWN_N - TOWN_HW + 15 + k * 26, 0, 1, 0 });
        for (int k = 0; k < 6; k++) out.add(new double[] { O_LAMP, TOWN_E - 6, TOWN_N - TOWN_HW + 28 + k * 26, 180, 1, 0 });
        out.add(new double[] { O_HOSPITAL, 30, 30, 225, 1, 0xFFFFFFFF });             // nemocnice s heliportem u náměstí
        out.add(new double[] { O_TOWER, -30, -30, 45, 1, 0xFFFF7043 });               // hasičská zbrojnice / základna
        for (int k = 0; k < 8; k++) { double a = k * Math.PI / 4 + 0.39; out.add(new double[] { O_BENCH, Math.sin(a) * 20, Math.cos(a) * 20, a * 180 / Math.PI, 1, 0 }); }
        // stadion: branky, mantinel z bariér
        out.add(new double[] { O_GOAL, STAD_E - STAD_HL + 1, STAD_N, 90, 1, 0xFF1E88E5 });
        out.add(new double[] { O_GOAL, STAD_E + STAD_HL - 1, STAD_N, 270, 1, 0xFFE53935 });
        // les a stromy po ostrově (mimo silnice a plochy)
        int placed = 0;
        for (int tries = 0; tries < 6000 && placed < 520; tries++) {
            double a = rnd.nextDouble() * 2 * Math.PI, r = Math.sqrt(rnd.nextDouble()) * 600;
            double e = Math.sin(a) * r, n = Math.cos(a) * r;
            if (Math.hypot(e, n) > coast(Math.atan2(n, e)) - 32) continue;
            if (roadDist(e, n, null) < ROAD_HW + 4 || Math.hypot(e, n) < PLAZA_R + 6 || inStadium(e, n, 16) || inTown(e, n, 20) || Math.hypot(e - PARK_E, n - PARK_N) < PARK_R + 8) continue;
            double forest = noise(e / 90 + 3, n / 90 - 7);                              // shluky lesa
            if (forest < 0.05 && rnd.nextDouble() > 0.12) continue;
            boolean pine = Math.hypot(e - HILL_E, n - HILL_N) < HILL_R * 1.2 || forest > 0.45;
            out.add(new double[] { pine ? O_PINE : O_TREE, e, n, rnd.nextDouble() * 360, 0.75 + rnd.nextDouble() * 0.6, 0 });
            placed++;
        }
        // bedny a sudy na rozbití, kužely
        for (int k = 0; k < 40; k++) {
            double a = rnd.nextDouble() * 2 * Math.PI, r = 60 + rnd.nextDouble() * 480, e = Math.sin(a) * r, n = Math.cos(a) * r;
            if (Math.hypot(e, n) > coast(Math.atan2(n, e)) - 30 || roadDist(e, n, null) < ROAD_HW + 1 || inTown(e, n, 4) || inStadium(e, n, 4)) continue;
            int cnt = 1 + rnd.nextInt(4);
            for (int q = 0; q < cnt; q++) out.add(new double[] { rnd.nextInt(3) == 0 ? O_BARREL : O_CRATE, e + q * 1.4, n + (q % 2) * 1.3, rnd.nextDouble() * 90, 1, 0 });
        }
        for (int k = 0; k < 14; k++) { double a = k * 2 * Math.PI / 14; out.add(new double[] { O_CONE, PARK_E + Math.sin(a) * (PARK_R - 6), PARK_N + Math.cos(a) * (PARK_R - 6), 0, 1, 0 }); }
        // ploty kolem polí mezi okruhem a pobřežím
        for (int k = 0; k < 24; k++) { double a = Math.PI * 1.1 + k * 0.035; out.add(new double[] { O_FENCE, Math.sin(a) * 455, Math.cos(a) * 455, (a * 180 / Math.PI + 90) % 360, 1, 0 }); }
        return out;
    }
    /** Rampy parku skoků. */
    void parkRamps() {
        ramps.add(new Ramp(PARK_E - 60, PARK_N - 20, 90, 16, 8, 3.2, 0));
        ramps.add(new Ramp(PARK_E - 30, PARK_N - 20, 90, 16, 8, 2.6, 1));
        ramps.add(new Ramp(PARK_E + 10, PARK_N - 40, 45, 22, 10, 5.0, 0));
        ramps.add(new Ramp(PARK_E + 45, PARK_N - 5, 45, 22, 10, 4.0, 1));
        ramps.add(new Ramp(PARK_E - 20, PARK_N + 30, 0, 10, 14, 1.4, 2));
        ramps.add(new Ramp(PARK_E - 20, PARK_N + 50, 0, 10, 14, 1.4, 2));
        ramps.add(new Ramp(PARK_E + 30, PARK_N + 45, 300, 14, 7, 2.5, 3));
        ramps.add(new Ramp(PARK_E - 70, PARK_N + 40, 160, 26, 12, 7.5, 0));          // velký skok
        ramps.add(new Ramp(PARK_E + 55, PARK_N - 55, 225, 8, 6, 1.5, 0));
        ramps.add(new Ramp(-200, 250, 135, 14, 8, 2.5, 0));                            // skokánek u Kopce
        ramps.add(new Ramp(LOOP_R * 0.707 - 4, -LOOP_R * 0.707 - 20, 0, 5, 9, 0.35, 3)); // retardéry na okruhu
    }
    /** Rampy u startu ve skutečném okolí (relativně k bodu startu, kurz hd). */
    void localRamps(double e0, double n0, double hd) {
        double s = Math.sin(hd * Math.PI / 180), c = Math.cos(hd * Math.PI / 180);
        ramps.add(new Ramp(e0 + s * 25, n0 + c * 25, hd, 14, 7, 2.6, 0));
        ramps.add(new Ramp(e0 + s * 55 + c * 18, n0 + c * 55 - s * 18, hd + 30, 18, 8, 3.8, 0));
        ramps.add(new Ramp(e0 - s * 30, n0 - c * 30, hd + 180, 10, 12, 1.2, 2));
    }

    /** Kopec: start kuliček a cíl na úpatí (směrem ke středu ostrova). */
    static double[] marbleStart() { return new double[] { HILL_E + 8, HILL_N - 8 }; }
    static double[] marbleFinish() { double dx = -HILL_E, dy = -HILL_N, l = Math.hypot(dx, dy); return new double[] { HILL_E + dx / l * 150, HILL_N + dy / l * 150, Math.atan2(dx, dy) * 180 / Math.PI }; }
}
