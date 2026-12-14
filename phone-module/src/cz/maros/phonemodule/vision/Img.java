package cz.maros.phonemodule.vision;

/**
 * Snimek pro zpracovani: sedotonovy (0..255) a barevny (ARGB) obraz stejne velikosti. Ciste Java (Android jen plni pole z Bitmap.getPixels).
 */
public final class Img {
    public final int w, h;
    public final int[] gray;     // 0..255
    public final int[] rgb;      // 0xAARRGGBB (muze byt null)

    public Img(int w, int h, int[] gray, int[] rgb) { this.w = w; this.h = h; this.gray = gray; this.rgb = rgb; }

    /** Z ARGB pixelu (Bitmap.getPixels) se zmensenim na sirku maxW (prumer bloku). */
    public static Img fromArgb(int[] px, int sw, int sh, int maxW) {
        int f = 1;
        while (sw / f > maxW) f++;
        int w = sw / f, h = sh / f;
        int[] g = new int[w * h], c = new int[w * h];
        int n = f * f;
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
            int r = 0, gg = 0, b = 0;
            for (int dy = 0; dy < f; dy++) {
                int o = (y * f + dy) * sw + x * f;
                for (int dx = 0; dx < f; dx++) { int p = px[o + dx]; r += (p >> 16) & 255; gg += (p >> 8) & 255; b += p & 255; }
            }
            r /= n; gg /= n; b /= n;
            c[y * w + x] = 0xFF000000 | (r << 16) | (gg << 8) | b;
            g[y * w + x] = (r * 77 + gg * 150 + b * 29) >> 8;
        }
        return new Img(w, h, g, c);
    }

    public int at(int x, int y) { return gray[y * w + x]; }

    private int[] blur2;
    /** Rozmazani 5x5 (deskriptory ORB, pohyb) - spocte se jednou na snimek. */
    public int[] blur2() { if (blur2 == null) blur2 = boxBlur(gray, w, h, 2); return blur2; }

    /** Prumer v okne (2r+1)^2 pres integralni obraz; okraje se zkraceji. */
    public static int[] boxBlur(int[] src, int w, int h, int r) {
        long[] ii = integral(src, w, h);
        int[] o = new int[w * h];
        for (int y = 0; y < h; y++) {
            int y0 = Math.max(0, y - r), y1 = Math.min(h - 1, y + r);
            for (int x = 0; x < w; x++) {
                int x0 = Math.max(0, x - r), x1 = Math.min(w - 1, x + r);
                long s = sum(ii, w, x0, y0, x1, y1);
                o[y * w + x] = (int) (s / ((long) (x1 - x0 + 1) * (y1 - y0 + 1)));
            }
        }
        return o;
    }

    /** Integralni obraz (w+1)x(h+1). */
    public static long[] integral(int[] src, int w, int h) {
        long[] ii = new long[(w + 1) * (h + 1)];
        for (int y = 0; y < h; y++) {
            long row = 0;
            for (int x = 0; x < w; x++) { row += src[y * w + x]; ii[(y + 1) * (w + 1) + x + 1] = ii[y * (w + 1) + x + 1] + row; }
        }
        return ii;
    }

    /** Soucet obdelniku vcetne krajnich pixelu. */
    public static long sum(long[] ii, int w, int x0, int y0, int x1, int y1) {
        int W = w + 1;
        return ii[(y1 + 1) * W + x1 + 1] - ii[y0 * W + x1 + 1] - ii[(y1 + 1) * W + x0] + ii[y0 * W + x0];
    }

    /** RGB -> odstin (0..360), sytost a jas (0..1). */
    public static float[] hsv(int c, float[] out) {
        float r = ((c >> 16) & 255) / 255f, g = ((c >> 8) & 255) / 255f, b = (c & 255) / 255f;
        float mx = Math.max(r, Math.max(g, b)), mn = Math.min(r, Math.min(g, b)), d = mx - mn, hh;
        if (d < 1e-6f) hh = 0;
        else if (mx == r) hh = 60 * (((g - b) / d) % 6);
        else if (mx == g) hh = 60 * ((b - r) / d + 2);
        else hh = 60 * ((r - g) / d + 4);
        if (hh < 0) hh += 360;
        out[0] = hh; out[1] = mx < 1e-6f ? 0 : d / mx; out[2] = mx;
        return out;
    }
}
