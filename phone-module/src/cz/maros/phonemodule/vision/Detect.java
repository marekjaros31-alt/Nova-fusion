package cz.maros.phonemodule.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Rozpoznavani objektu v obraze (ciste Java, bez neuronove site):
 *  - ZNACKY MAROS: ctverec 6x6 poli (cerny okraj + 4x4 bity), az 32 ruznych cisel; pozna cislo, natoceni a z velikosti znacky vzdalenost
 *    a polohu (napr. pristavaci plocha, nabijecka, oznaceni mistnosti). Znacky k tisku vyrobi aplikace (bits()).
 *  - BAREVNE OBJEKTY: barva naucena klepnutim do obrazu (odstin, sytost, jas), souvisle oblasti.
 *  - POHYB: rozdil snimku, kdyz kamera stoji.
 *  - SLEDOVANI: vybrany objekt (klepnuti a podrzeni) se hleda normalizovanou korelaci v okoli posledni polohy.
 *  - Obliceje dodava Android (android.media.FaceDetector) do stejneho seznamu.
 * Kazdy objekt ma ID mezi snimky (Tracker) a, kdyz stoji na zemi, vzdalenost a polohu ve svete.
 */
public final class Detect {

    public static final class Obj {
        public String kind = "", label = "";
        public int id, age, color = 0xFF66BB6A;
        public float x0, y0, x1, y1, score;
        public double dist = Double.NaN, e = Double.NaN, n = Double.NaN, bearing = Double.NaN;
        public float[] corners;                     // znacka: 4 rohy (x,y)
        public float cx() { return (x0 + x1) / 2; }
        public float cy() { return (y0 + y1) / 2; }
        public String text() {
            String s = label;
            if (!Double.isNaN(dist)) s += String.format(Locale.US, " %.1f m", dist);
            return s;
        }
    }

    // ================================================================ znacky MAROS
    public static final int[] CODES;                 // 16bitove kody 4x4 (radky shora, bit 15 = levy horni), 1 = bila
    static {
        List<Integer> acc = new ArrayList<Integer>();
        int x = 0x2F1A;
        for (int it = 0; it < 65536 && acc.size() < 32; it++) {
            x = (x * 25173 + 13849) & 0xFFFF;
            int c = x, ones = Integer.bitCount(c);
            if (ones < 5 || ones > 11) continue;
            int[] r = rots(c);
            boolean ok = true;
            for (int k = 1; k < 4 && ok; k++) if (Integer.bitCount(r[0] ^ r[k]) < 4) ok = false;     // natoceni musi byt jednoznacne
            for (int a : acc) for (int k = 0; k < 4 && ok; k++) if (Integer.bitCount(a ^ r[k]) < 5) ok = false;
            if (ok) acc.add(c);
        }
        CODES = new int[acc.size()];
        for (int i = 0; i < CODES.length; i++) CODES[i] = acc.get(i);
    }

    static int bit(int c, int r, int col) { return (c >> (15 - (r * 4 + col))) & 1; }
    static int rot90(int c) {                         // otoceni o 90 deg po smeru hodin
        int o = 0;
        for (int r = 0; r < 4; r++) for (int col = 0; col < 4; col++) if (bit(c, r, col) == 1) { int nr = col, nc = 3 - r; o |= 1 << (15 - (nr * 4 + nc)); }
        return o;
    }
    static int[] rots(int c) { int[] r = new int[4]; r[0] = c; for (int k = 1; k < 4; k++) r[k] = rot90(r[k - 1]); return r; }

    /** Pole 6x6 znacky id (true = bila) pro tisk: cerny okraj, uvnitr bity kodu. */
    public static boolean[][] bits(int id) {
        boolean[][] b = new boolean[6][6];
        int c = CODES[id % CODES.length];
        for (int r = 0; r < 4; r++) for (int col = 0; col < 4; col++) b[r + 1][col + 1] = bit(c, r, col) == 1;
        return b;
    }

    /** Najde znacky; sizeM = delka strany znacky (vnejsi cerny ctverec) v metrech, cam pro vzdalenost (muze byt null). */
    public static List<Obj> markers(Img im, CamModel cam, double sizeM) {
        List<Obj> out = new ArrayList<Obj>();
        int w = im.w, h = im.h;
        int[] mean = Img.boxBlur(im.gray, w, h, 7);
        boolean[] dark = new boolean[w * h];
        for (int i = 0; i < w * h; i++) dark[i] = im.gray[i] < mean[i] - 7;
        int[] lab = new int[w * h]; int[] stack = new int[w * h], comp = new int[w * h];
        int next = 1;
        for (int s0 = 0; s0 < w * h; s0++) {
            if (!dark[s0] || lab[s0] != 0) continue;
            int sp = 0, cnt = 0; stack[sp++] = s0; lab[s0] = next;
            int minx = w, maxx = 0, miny = h, maxy = 0; long sx = 0, sy = 0;
            while (sp > 0) {                                              // 1. pruchod: jen pocet, obdelnik a pixely do sdileneho pole
                int p = stack[--sp], x = p % w, y = p / w; comp[cnt++] = p; sx += x; sy += y;
                if (x < minx) minx = x; if (x > maxx) maxx = x; if (y < miny) miny = y; if (y > maxy) maxy = y;
                if (x > 0 && dark[p - 1] && lab[p - 1] == 0) { lab[p - 1] = next; stack[sp++] = p - 1; }
                if (x < w - 1 && dark[p + 1] && lab[p + 1] == 0) { lab[p + 1] = next; stack[sp++] = p + 1; }
                if (y > 0 && dark[p - w] && lab[p - w] == 0) { lab[p - w] = next; stack[sp++] = p - w; }
                if (y < h - 1 && dark[p + w] && lab[p + w] == 0) { lab[p + w] = next; stack[sp++] = p + w; }
            }
            next++;
            int bw = maxx - minx + 1, bh = maxy - miny + 1;
            if (bw < 14 || bh < 14 || bw > w * 0.9 || bh > h * 0.9 || cnt < 60) continue;          // sum a velke plochy: bez dalsi prace
            if (bw > 4 * bh || bh > 4 * bw || minx == 0 || miny == 0 || maxx == w - 1 || maxy == h - 1) continue;
            List<int[]> pix = new ArrayList<int[]>();                    // 2. jen u kandidatu: okrajove body
            for (int i = 0; i < cnt; i++) { int p = comp[i]; if (!dark[p - 1] || !dark[p + 1] || !dark[p - w] || !dark[p + w]) pix.add(new int[] { p % w, p / w }); }
            float[] q = quad(pix, (float) sx / cnt, (float) sy / cnt);
            if (q == null) continue;
            Obj o = decode(im, q);
            if (o == null) continue;
            if (cam != null && sizeM > 0) pose(o, cam, sizeM);
            out.add(o);
        }
        return out;
    }

    /** Konvexni obal (monotonni retez) - jen vnejsi obrys (diry bilych bitu uvnitr znacky se nepocitaji). */
    static List<int[]> hull(List<int[]> pts) {
        int[][] p = pts.toArray(new int[0][]);
        java.util.Arrays.sort(p, new java.util.Comparator<int[]>() { public int compare(int[] a, int[] b) { return a[0] != b[0] ? a[0] - b[0] : a[1] - b[1]; } });
        int n = p.length, k = 0; if (n < 3) return pts;
        int[][] hh = new int[2 * n][];
        for (int i = 0; i < n; i++) { while (k >= 2 && cross(hh[k - 2], hh[k - 1], p[i]) <= 0) k--; hh[k++] = p[i]; }
        for (int i = n - 2, t = k + 1; i >= 0; i--) { while (k >= t && cross(hh[k - 2], hh[k - 1], p[i]) <= 0) k--; hh[k++] = p[i]; }
        List<int[]> out = new ArrayList<int[]>();
        for (int i = 0; i < k - 1; i++) out.add(hh[i]);
        return out;
    }
    static long cross(int[] o, int[] a, int[] b) { return (long) (a[0] - o[0]) * (b[1] - o[1]) - (long) (a[1] - o[1]) * (b[0] - o[0]); }

    /** 4 rohy konvexniho ctyruhelniku z okrajovych bodu: nejvzdalenejsi od teziste, protilehly, a dva nejdal od uhlopricky. */
    static float[] quad(List<int[]> all, float mx, float my) {
        if (all.size() < 20) return null;
        List<int[]> pix = hull(all);
        if (pix.size() < 4) return null;
        int[] a = null, b = null, c = null, d = null; double best = -1;
        for (int[] p : pix) { double v = (p[0] - mx) * (p[0] - mx) + (p[1] - my) * (p[1] - my); if (v > best) { best = v; a = p; } }
        best = -1;
        for (int[] p : pix) { double v = (p[0] - a[0]) * (p[0] - a[0]) + (p[1] - a[1]) * (p[1] - a[1]); if (v > best) { best = v; c = p; } }
        double lx = c[0] - a[0], ly = c[1] - a[1], ln = Math.hypot(lx, ly); if (ln < 10) return null;
        double bp = 0, bn = 0;
        for (int[] p : pix) { double cr = (lx * (p[1] - a[1]) - ly * (p[0] - a[0])) / ln; if (cr > bp) { bp = cr; b = p; } if (cr < bn) { bn = cr; d = p; } }
        if (b == null || d == null || bp < ln * 0.2 || -bn < ln * 0.2) return null;
        float[] q = { a[0], a[1], b[0], b[1], c[0], c[1], d[0], d[1] };
        // kontrola: vrcholy obalu lezi na hranach ctyruhelniku a ctyruhelnik vyplnuje obal (neni to kruh ani trojuhelnik)
        for (int[] p : pix) if (edgeDist(q, p[0], p[1]) > Math.max(2.0, ln * 0.06)) return null;
        double hullA = 0, quadA = 0;
        for (int i = 0; i < pix.size(); i++) { int[] p1 = pix.get(i), p2 = pix.get((i + 1) % pix.size()); hullA += (double) p1[0] * p2[1] - (double) p2[0] * p1[1]; }
        for (int i = 0; i < 4; i++) quadA += (double) q[2 * i] * q[(2 * i + 3) % 8] - (double) q[(2 * i + 2) % 8] * q[2 * i + 1];
        if (Math.abs(quadA) < 0.85 * Math.abs(hullA)) return null;
        return q;
    }

    static double edgeDist(float[] q, float x, float y) {
        double m = 1e9;
        for (int i = 0; i < 4; i++) {
            float ax = q[2 * i], ay = q[2 * i + 1], bx = q[(2 * i + 2) % 8], by = q[(2 * i + 3) % 8];
            double vx = bx - ax, vy = by - ay, t = ((x - ax) * vx + (y - ay) * vy) / (vx * vx + vy * vy);
            t = Math.max(0, Math.min(1, t));
            m = Math.min(m, Math.hypot(ax + t * vx - x, ay + t * vy - y));
        }
        return m;
    }

    /** Homografie jednotkoveho ctverce (0,0)(1,0)(1,1)(0,1) na rohy q; 3x3 radkove, h[8] = 1. */
    public static double[] homography(float[] q) {
        double x0 = q[0], y0 = q[1], x1 = q[2], y1 = q[3], x2 = q[4], y2 = q[5], x3 = q[6], y3 = q[7];
        double dx1 = x1 - x2, dx2 = x3 - x2, dy1 = y1 - y2, dy2 = y3 - y2, sx = x0 - x1 + x2 - x3, sy = y0 - y1 + y2 - y3;
        double den = dx1 * dy2 - dx2 * dy1; if (Math.abs(den) < 1e-9) return null;
        double g = (sx * dy2 - dx2 * sy) / den, hh = (dx1 * sy - sx * dy1) / den;
        return new double[] { x1 - x0 + g * x1, x3 - x0 + hh * x3, x0, y1 - y0 + g * y1, y3 - y0 + hh * y3, y0, g, hh, 1 };
    }

    static double[] map(double[] H, double u, double v) { double z = H[6] * u + H[7] * v + H[8]; return new double[] { (H[0] * u + H[1] * v + H[2]) / z, (H[3] * u + H[4] * v + H[5]) / z }; }

    static Obj decode(Img im, float[] q) {
        // poradi rohu po smeru hodin v obraze (y dolu)
        float mx = (q[0] + q[2] + q[4] + q[6]) / 4, my = (q[1] + q[3] + q[5] + q[7]) / 4;
        Integer[] o = { 0, 1, 2, 3 }; final double[] ang = new double[4];
        for (int i = 0; i < 4; i++) ang[i] = Math.atan2(q[2 * i + 1] - my, q[2 * i] - mx);
        java.util.Arrays.sort(o, new java.util.Comparator<Integer>() { public int compare(Integer a, Integer b) { return Double.compare(ang[a], ang[b]); } });
        float[] s = new float[8];
        for (int i = 0; i < 4; i++) {                                     // rohy jsou stredy krajnich pixelu: posunout o 0,7 px ven (hrana pixelu)
            float x = q[2 * o[i]], y = q[2 * o[i] + 1], dx = x - mx, dy = y - my, l = (float) Math.hypot(dx, dy);
            s[2 * i] = l > 0 ? x + 0.7f * dx / l : x; s[2 * i + 1] = l > 0 ? y + 0.7f * dy / l : y;
        }
        double[] H = homography(s); if (H == null) return null;
        int[][] v = new int[6][6]; int mn = 255, mxv = 0;
        for (int r = 0; r < 6; r++) for (int c = 0; c < 6; c++) {
            double[] p = map(H, (c + 0.5) / 6, (r + 0.5) / 6);
            int x = (int) Math.round(p[0]), y = (int) Math.round(p[1]);
            if (x < 0 || y < 0 || x >= im.w || y >= im.h) return null;
            int sum = 0, nn = 0;
            for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) { int xx = x + dx, yy = y + dy; if (xx >= 0 && yy >= 0 && xx < im.w && yy < im.h) { sum += im.gray[yy * im.w + xx]; nn++; } }
            v[r][c] = sum / nn; mn = Math.min(mn, v[r][c]); mxv = Math.max(mxv, v[r][c]);
        }
        if (mxv - mn < 40) return null;
        int thr = (mn + mxv) / 2, bad = 0;
        for (int i = 0; i < 6; i++) { if (v[0][i] > thr) bad++; if (v[5][i] > thr) bad++; if (i > 0 && i < 5) { if (v[i][0] > thr) bad++; if (v[i][5] > thr) bad++; } }
        if (bad > 1) return null;
        int code = 0;
        for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) if (v[r + 1][c + 1] > thr) code |= 1 << (15 - (r * 4 + c));
        for (int id = 0; id < CODES.length; id++) {
            int[] rs = rots(CODES[id]);
            for (int k = 0; k < 4; k++) {
                if (Integer.bitCount(rs[k] ^ code) > 1) continue;
                // v obraze je kod otoceny o k x 90 deg po smeru hodin: levy horni roh znacky je roh index k (po smeru hodin)
                Obj ob = new Obj(); ob.kind = "marker"; ob.label = "Značka " + id; ob.id = id; ob.color = 0xFF29B6F6; ob.score = 1 - Integer.bitCount(rs[k] ^ code) * 0.3f;
                ob.corners = new float[8];
                for (int i = 0; i < 4; i++) { int j = (i + k) % 4; ob.corners[2 * i] = s[2 * j]; ob.corners[2 * i + 1] = s[2 * j + 1]; }
                ob.x0 = Math.min(Math.min(s[0], s[2]), Math.min(s[4], s[6])); ob.x1 = Math.max(Math.max(s[0], s[2]), Math.max(s[4], s[6]));
                ob.y0 = Math.min(Math.min(s[1], s[3]), Math.min(s[5], s[7])); ob.y1 = Math.max(Math.max(s[1], s[3]), Math.max(s[5], s[7]));
                return ob;
            }
        }
        return null;
    }

    /** Vzdalenost znacky z homografie (rozklad H = K [r1 r2 t]), smer od stredu obrazu. */
    static void pose(Obj o, CamModel cam, double sizeM) {
        float[] q = o.corners;
        float[] nq = new float[8];
        for (int i = 0; i < 4; i++) { nq[2 * i] = (float) ((q[2 * i] - cam.cx) / cam.fx); nq[2 * i + 1] = (float) ((q[2 * i + 1] - cam.cy) / cam.fy); }
        double[] H = homography(nq); if (H == null) return;
        double n1 = Math.sqrt(H[0] * H[0] + H[3] * H[3] + H[6] * H[6]), n2 = Math.sqrt(H[1] * H[1] + H[4] * H[4] + H[7] * H[7]);
        double lam = 2.0 / (n1 + n2);
        double tx = H[2] * lam * sizeM, ty = H[5] * lam * sizeM, tz = H[8] * lam * sizeM;   // roh (0,0) znacky v souradnicich kamery
        double ccx = (q[0] + q[4]) / 2, ccy = (q[1] + q[5]) / 2;
        double[] r = cam.ray(ccx, ccy);
        double rn = Math.sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        double d = Math.sqrt(tx * tx + ty * ty + tz * tz);
        o.dist = d; o.bearing = Math.toDegrees(Math.atan2(r[1], r[0]));
        o.score = (float) Math.min(o.score, 1.0);
        o.e = r[0] / rn * d; o.n = -r[1] / rn * d;                                          // zatim vpred / vlevo vuci robotu (Tracker prepocte na svet)
    }

    // ================================================================ barevne objekty
    public static final class ColorModel {
        public float h, s, v, tolH = 18; public String name = "Barva"; public int rgb;
        public float minS = Float.NaN, minV = Float.NaN;          // pevne prahy (nastaveni); NaN = z naucene barvy
        /** Prednastavene barvy: red, green, blue, yellow, orange. */
        public static ColorModel preset(String k) {
            ColorModel m = new ColorModel();
            if ("green".equals(k)) { m.h = 120; m.tolH = 25; m.name = "Zelená"; m.rgb = 0xFF43A047; }
            else if ("blue".equals(k)) { m.h = 220; m.tolH = 22; m.name = "Modrá"; m.rgb = 0xFF1E88E5; }
            else if ("yellow".equals(k)) { m.h = 55; m.tolH = 12; m.name = "Žlutá"; m.rgb = 0xFFFDD835; }
            else if ("orange".equals(k)) { m.h = 25; m.tolH = 10; m.name = "Oranžová"; m.rgb = 0xFFFB8C00; }
            else { m.h = 0; m.tolH = 15; m.name = "Červená"; m.rgb = 0xFFE53935; }
            m.s = 0.7f; m.v = 0.6f; m.minS = 0.45f; m.minV = 0.22f;
            return m;
        }
    }

    public static ColorModel learn(Img im, int x, int y, int r) {
        float[] hs = new float[3]; double sx = 0, sy = 0, ss = 0, sv = 0; int n = 0; long rr = 0, gg = 0, bb = 0;
        for (int yy = Math.max(0, y - r); yy <= Math.min(im.h - 1, y + r); yy++) for (int xx = Math.max(0, x - r); xx <= Math.min(im.w - 1, x + r); xx++) {
            int c = im.rgb[yy * im.w + xx]; Img.hsv(c, hs);
            sx += Math.cos(Math.toRadians(hs[0])); sy += Math.sin(Math.toRadians(hs[0])); ss += hs[1]; sv += hs[2]; n++;
            rr += (c >> 16) & 255; gg += (c >> 8) & 255; bb += c & 255;
        }
        ColorModel m = new ColorModel();
        m.h = (float) ((Math.toDegrees(Math.atan2(sy, sx)) + 360) % 360); m.s = (float) (ss / n); m.v = (float) (sv / n);
        m.rgb = 0xFF000000 | (int) (rr / n) << 16 | (int) (gg / n) << 8 | (int) (bb / n);
        return m;
    }

    public static List<Obj> colorBlobs(Img im, ColorModel m, int minArea) {
        boolean[] mask = new boolean[im.w * im.h]; float[] hs = new float[3];
        float minS = !Float.isNaN(m.minS) ? m.minS : Math.max(0.2f, m.s * 0.5f), minV = !Float.isNaN(m.minV) ? m.minV : Math.max(0.12f, m.v * 0.4f);
        for (int i = 0; i < mask.length; i++) {
            Img.hsv(im.rgb[i], hs);
            float dh = Math.abs(hs[0] - m.h); if (dh > 180) dh = 360 - dh;
            mask[i] = dh < m.tolH && hs[1] >= minS && hs[2] >= minV;
        }
        List<Obj> l = blobs(mask, im.w, im.h, minArea, "color", m.name, m.rgb | 0xFF000000);
        return l;
    }

    /** Pohyb: rozdil rozmazanych snimku (kamera musi stat). */
    public static List<Obj> motion(Img im, int[] prevBlur, int[] curBlur, int thr, int minArea) {
        if (prevBlur == null || prevBlur.length != curBlur.length) return new ArrayList<Obj>();
        boolean[] mask = new boolean[curBlur.length];
        for (int i = 0; i < mask.length; i++) mask[i] = Math.abs(curBlur[i] - prevBlur[i]) > thr;
        return blobs(mask, im.w, im.h, minArea, "motion", "Pohyb", 0xFFFFA726);
    }

    static List<Obj> blobs(boolean[] mask, int w, int h, int minArea, String kind, String label, int color) {
        List<Obj> out = new ArrayList<Obj>();
        int[] lab = new int[w * h], stack = new int[w * h]; int next = 1;
        for (int s0 = 0; s0 < w * h; s0++) {
            if (!mask[s0] || lab[s0] != 0) continue;
            int sp = 0, cnt = 0, minx = w, maxx = 0, miny = h, maxy = 0; stack[sp++] = s0; lab[s0] = next;
            while (sp > 0) {
                int p = stack[--sp], x = p % w, y = p / w; cnt++;
                if (x < minx) minx = x; if (x > maxx) maxx = x; if (y < miny) miny = y; if (y > maxy) maxy = y;
                if (x > 0 && mask[p - 1] && lab[p - 1] == 0) { lab[p - 1] = next; stack[sp++] = p - 1; }
                if (x < w - 1 && mask[p + 1] && lab[p + 1] == 0) { lab[p + 1] = next; stack[sp++] = p + 1; }
                if (y > 0 && mask[p - w] && lab[p - w] == 0) { lab[p - w] = next; stack[sp++] = p - w; }
                if (y < h - 1 && mask[p + w] && lab[p + w] == 0) { lab[p + w] = next; stack[sp++] = p + w; }
            }
            next++;
            if (cnt < minArea) continue;
            Obj o = new Obj(); o.kind = kind; o.label = label; o.color = color; o.x0 = minx; o.y0 = miny; o.x1 = maxx + 1; o.y1 = maxy + 1; o.score = cnt;
            out.add(o);
        }
        java.util.Collections.sort(out, new java.util.Comparator<Obj>() { public int compare(Obj a, Obj b) { return Float.compare(b.score, a.score); } });
        while (out.size() > 8) out.remove(out.size() - 1);
        return out;
    }

    // ================================================================ sledovani vybraneho objektu (NCC)
    /**
     * Sledovac sablony (NCC): predpoved polohy (pohyb objektu v obraze + otoceni robota z odometrie), meritko 0,92-1,08
     * (priblizovani k cili), pomala adaptace vzhledu, po ztrate hledani v cim dal vetsi oblasti az po cely obraz.
     */
    public static final class Template {
        int[] t; int tw, th; public float x, y; public float score; public boolean lost;
        public float scale = 1f; public int lostFrames;
        float vx, vy;                                          // pohyb objektu v obraze [px / snimek]
        public Template(Img im, int cx, int cy, int size) {
            tw = th = size; t = new int[size * size]; x = cx; y = cy;
            for (int j = 0; j < size; j++) for (int i = 0; i < size; i++) t[j * size + i] = px(im, cx - size / 2 + i, cy - size / 2 + j);
        }
        static int px(Img im, int x, int y) { x = Math.max(0, Math.min(im.w - 1, x)); y = Math.max(0, Math.min(im.h - 1, y)); return im.gray[y * im.w + x]; }
        double ncc(Img im, int cx, int cy) { return ncc(im, cx, cy, scale, 2); }
        double ncc(Img im, int cx, int cy, float sc, int st) {
            double s1 = 0, si = 0, stt = 0, sii = 0, sti = 0; int n = 0;
            for (int j = 0; j < th; j += st) for (int i = 0; i < tw; i += st) {
                int a = t[j * tw + i], b = px(im, cx + Math.round((i - tw / 2) * sc), cy + Math.round((j - th / 2) * sc));
                s1 += a; si += b; stt += a * a; sii += b * b; sti += a * b; n++;
            }
            double cov = sti - s1 * si / n, va = stt - s1 * s1 / n, vb = sii - si * si / n;
            return va < 1 || vb < 1 ? 0 : cov / Math.sqrt(va * vb);
        }
        public void update(Img im, int radius) { update(im, radius, 0); }

        /** shiftX = posun obrazu otocenim robota od minuleho snimku [px] (otoceni doprava -> objekty doleva). */
        public void update(Img im, int radius, float shiftX) {
            float px0 = x + vx + shiftX, py0 = y + vy;                                // predpoved
            int r = lostFrames == 0 ? radius : lostFrames < 4 ? radius * 2 : Math.max(im.w, im.h);
            int step = r > radius * 2 ? 4 : 2;
            int bx = (int) px0, by = (int) py0; double best = -1; float bs = scale;
            for (int dy = -r; dy <= r; dy += step) for (int dx = -r; dx <= r; dx += step) {
                int cx = (int) px0 + dx, cy = (int) py0 + dy;
                if (cx < 0 || cy < 0 || cx >= im.w || cy >= im.h) continue;
                double s2 = ncc(im, cx, cy, scale, step > 2 ? 3 : 2); if (s2 > best) { best = s2; bx = cx; by = cy; }
            }
            int fx = bx, fy = by;
            float[] scs = { scale * 0.92f, scale, scale * 1.08f };
            for (float sc : scs) {
                if (sc < 0.4f || sc > 3f) continue;
                for (int dy = -2; dy <= 2; dy++) for (int dx = -2; dx <= 2; dx++) { double s2 = ncc(im, bx + dx, by + dy, sc, 2); if (s2 > best + 1e-4) { best = s2; fx = bx + dx; fy = by + dy; bs = sc; } }
            }
            score = (float) best; lost = best < 0.55;
            if (!lost) {
                vx = 0.6f * vx + 0.4f * (fx - x - shiftX); vy = 0.6f * vy + 0.4f * (fy - y);
                vx = Math.max(-20, Math.min(20, vx)); vy = Math.max(-20, Math.min(20, vy));
                x = fx; y = fy; scale = bs; lostFrames = 0;
                if (best > 0.8) for (int j = 0; j < th; j++) for (int i = 0; i < tw; i++)          // pomala adaptace vzhledu (v aktualnim meritku)
                    t[j * tw + i] = (t[j * tw + i] * 9 + px(im, fx + Math.round((i - tw / 2) * scale), fy + Math.round((j - th / 2) * scale))) / 10;
            } else { lostFrames++; vx *= 0.5f; vy *= 0.5f; x = Math.max(0, Math.min(im.w - 1, px0)); y = Math.max(0, Math.min(im.h - 1, py0)); }
        }
        public Obj obj() { Obj o = new Obj(); o.kind = "track"; o.label = lost ? "Sledovaný (ztracen)" : "Sledovaný"; o.color = lost ? 0xFFEF5350 : 0xFFFFEE58; o.x0 = x - tw * scale / 2f; o.x1 = x + tw * scale / 2f; o.y0 = y - th * scale / 2f; o.y1 = y + th * scale / 2f; o.score = score; return o; }
    }

    // ================================================================ ID mezi snimky a poloha ve svete
    public static final class Tracker {
        final List<Obj> live = new ArrayList<Obj>(); int nextId = 1;
        public List<Obj> update(List<Obj> det, CamModel cam, double e, double n, double hdg) {
            List<Obj> out = new ArrayList<Obj>();
            boolean[] used = new boolean[live.size()];
            for (Obj d : det) {
                int bi = -1; double bd = 60;
                for (int i = 0; i < live.size(); i++) {
                    Obj l = live.get(i);
                    if (used[i] || !l.kind.equals(d.kind) || (d.kind.equals("marker") && l.id != d.id)) continue;
                    double dd = Math.hypot(l.cx() - d.cx(), l.cy() - d.cy());
                    if (dd < bd) { bd = dd; bi = i; }
                }
                if (!d.kind.equals("marker")) d.id = bi >= 0 ? live.get(bi).id : nextId++;
                d.age = bi >= 0 ? live.get(bi).age + 1 : 0;
                if (bi >= 0) used[bi] = true;
                // poloha: znacka z homografie, ostatni podle spodni hrany (stoji na zemi)
                double f, l;
                if (d.kind.equals("marker") && !Double.isNaN(d.e)) { f = d.e; l = d.n; }
                else { double[] g = cam != null ? cam.ground(d.cx(), d.y1, 15) : null; if (g == null) { out.add(d); continue; } f = g[0]; l = g[1]; d.dist = Math.hypot(f, l); }
                double[] w = VSlam.toWorld(e, n, hdg, f, l); d.e = w[0]; d.n = w[1];
                d.bearing = Math.toDegrees(Math.atan2(-l, f));
                out.add(d);
            }
            live.clear(); live.addAll(out);
            return out;
        }
    }
}
