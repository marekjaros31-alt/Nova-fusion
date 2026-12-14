package cz.maros.phonemodule.vision;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

/**
 * Body obrazu pro odometrii a SLAM: rohy FAST-9 s potlacenim nemaxim a rozlozenim do mrizky, orientace z teziste jasu
 * a binarni deskriptor ORB (256 bitu BRIEF, natoceny podle orientace) na rozmazanem obraze. Parovani podle Hammingovy vzdalenosti
 * s testem pomeru a vzajemnosti (volitelne v okne kolem predpovedi).
 */
public final class Features {

    public static final class Kp {
        public float x, y, angle, score;
        public final long[] d = new long[4];
        public int track = -1;          // id stopy (prirazuje odometrie)
        public float gx = Float.NaN, gy = Float.NaN;   // bod na zemi v souradnicich robota (vpred, vlevo) [m], NaN = nad horizontem
    }

    static final int[][] CIRCLE = { { 0, -3 }, { 1, -3 }, { 2, -2 }, { 3, -1 }, { 3, 0 }, { 3, 1 }, { 2, 2 }, { 1, 3 }, { 0, 3 }, { -1, 3 }, { -2, 2 }, { -3, 1 }, { -3, 0 }, { -3, -1 }, { -2, -2 }, { -1, -3 } };
    static final int PATCH = 15;                   // polomer okoli deskriptoru
    static final int ROT = 30;                     // kroky orientace (12 deg)
    static final byte[][][] PAIRS = new byte[ROT][256][4];

    static {
        Random r = new Random(0x4D41524FL);        // pevne vzory (stejne pro vsechny snimky a zarizeni)
        int[][] base = new int[256][4];
        for (int i = 0; i < 256; i++) for (int k = 0; k < 4; k++) {
            int v; do { v = (int) Math.round(r.nextGaussian() * PATCH / 2.5); } while (Math.abs(v) > PATCH - 3);
            base[i][k] = v;
        }
        for (int a = 0; a < ROT; a++) {
            double t = 2 * Math.PI * a / ROT, c = Math.cos(t), s = Math.sin(t);
            for (int i = 0; i < 256; i++) for (int k = 0; k < 4; k += 2) {
                double x = base[i][k], y = base[i][k + 1];
                int rx = (int) Math.round(c * x - s * y), ry = (int) Math.round(s * x + c * y);
                PAIRS[a][i][k] = (byte) Math.max(-PATCH + 1, Math.min(PATCH - 1, rx));
                PAIRS[a][i][k + 1] = (byte) Math.max(-PATCH + 1, Math.min(PATCH - 1, ry));
            }
        }
    }

    /** Rohy FAST-9 (prah t), nejvys perCell nejsilnejsich v kazde bunce cell x cell, s deskriptory. Okraj = PATCH + 1. */
    public static List<Kp> detect(Img im, int t, int cell, int perCell) {
        int w = im.w, h = im.h; int[] g = im.gray;
        float[] sc = new float[w * h];
        int b = PATCH + 1;
        int[] off = new int[16];
        for (int i = 0; i < 16; i++) off[i] = CIRCLE[i][1] * w + CIRCLE[i][0];
        for (int y = b; y < h - b; y++) for (int x = b; x < w - b; x++) {
            int o = y * w + x, c = g[o], hi = c + t, lo = c - t;
            int p0 = g[o + off[0]], p4 = g[o + off[4]], p8 = g[o + off[8]], p12 = g[o + off[12]];
            int nb = (p0 > hi ? 1 : 0) + (p4 > hi ? 1 : 0) + (p8 > hi ? 1 : 0) + (p12 > hi ? 1 : 0);
            int nd = (p0 < lo ? 1 : 0) + (p4 < lo ? 1 : 0) + (p8 < lo ? 1 : 0) + (p12 < lo ? 1 : 0);
            if (nb < 2 && nd < 2) continue;
            int run = 0, best = 0, runD = 0, bestD = 0; float s = 0;
            for (int k = 0; k < 25; k++) {
                int v = g[o + off[k & 15]];
                if (v > hi) { run++; if (run > best) best = run; } else run = 0;
                if (v < lo) { runD++; if (runD > bestD) bestD = runD; } else runD = 0;
                if (k < 16) s += Math.abs(v - c);
            }
            if (best >= 9 || bestD >= 9) sc[o] = s;
        }
        List<Kp> all = new ArrayList<Kp>();
        for (int y = b; y < h - b; y++) for (int x = b; x < w - b; x++) {
            int o = y * w + x; float s = sc[o];
            if (s <= 0) continue;
            if (s < sc[o - 1] || s < sc[o + 1] || s < sc[o - w] || s < sc[o + w] || s < sc[o - w - 1] || s < sc[o - w + 1] || s < sc[o + w - 1] || s < sc[o + w + 1]) continue;
            Kp k = new Kp(); k.x = x; k.y = y; k.score = s; all.add(k);
        }
        // rozlozeni do mrizky
        int cw = (w + cell - 1) / cell, ch = (h + cell - 1) / cell;
        List<List<Kp>> cells = new ArrayList<List<Kp>>();
        for (int i = 0; i < cw * ch; i++) cells.add(new ArrayList<Kp>());
        for (Kp k : all) cells.get(((int) k.y / cell) * cw + (int) k.x / cell).add(k);
        List<Kp> out = new ArrayList<Kp>();
        Kp[] tmp = new Kp[0];
        for (List<Kp> l : cells) {
            if (l.isEmpty()) continue;
            Kp[] a = l.toArray(tmp);
            Arrays.sort(a, new java.util.Comparator<Kp>() { public int compare(Kp p, Kp q) { return p.score > q.score ? -1 : (p.score < q.score ? 1 : 0); } });
            for (int i = 0; i < a.length && i < perCell; i++) out.add(a[i]);
        }
        describe(im, out);
        return out;
    }

    /** Orientace (teziste jasu) a deskriptor 256 bitu na obraze rozmazanem 5x5. */
    public static void describe(Img im, List<Kp> kps) {
        int w = im.w;
        int[] s = Img.boxBlur(im.gray, im.w, im.h, 2);
        for (Kp k : kps) {
            int cx = (int) k.x, cy = (int) k.y;
            long m01 = 0, m10 = 0;
            for (int dy = -PATCH + 1; dy < PATCH; dy++) {
                int dxm = (int) Math.sqrt((PATCH - 1) * (PATCH - 1) - dy * dy);
                for (int dx = -dxm; dx <= dxm; dx++) { int v = im.gray[(cy + dy) * w + cx + dx]; m10 += (long) dx * v; m01 += (long) dy * v; }
            }
            double a = Math.atan2(m01, m10);
            k.angle = (float) a;
            int bin = (int) Math.round(a / (2 * Math.PI) * ROT);
            bin = ((bin % ROT) + ROT) % ROT;
            byte[][] P = PAIRS[bin];
            Arrays.fill(k.d, 0);
            for (int i = 0; i < 256; i++) {
                byte[] q = P[i];
                int v1 = s[(cy + q[1]) * w + cx + q[0]], v2 = s[(cy + q[3]) * w + cx + q[2]];
                if (v1 < v2) k.d[i >> 6] |= 1L << (i & 63);
            }
        }
    }

    public static int hamming(long[] a, long[] b) {
        return Long.bitCount(a[0] ^ b[0]) + Long.bitCount(a[1] ^ b[1]) + Long.bitCount(a[2] ^ b[2]) + Long.bitCount(a[3] ^ b[3]);
    }

    /**
     * Parovani a -> b: pro kazdy bod a nejlepsi v b (Hamming <= maxDist, test pomeru, vzajemne nejlepsi).
     * pred[i] = predpovezena pozice bodu a[i] v b ({x,y}) nebo null; radius = okno hledani (<= 0 = vsude).
     * Vraci pole indexu do b (-1 = bez paru).
     */
    public static int[] match(List<Kp> a, List<Kp> b, int maxDist, float ratio, float[][] pred, float radius) {
        int na = a.size(), nb = b.size();
        int[] best = new int[na], bestB = new int[nb], bestBd = new int[nb];
        Arrays.fill(bestB, -1); Arrays.fill(bestBd, Integer.MAX_VALUE);
        float r2 = radius * radius;
        for (int i = 0; i < na; i++) {
            Kp p = a.get(i);
            int d1 = Integer.MAX_VALUE, d2 = Integer.MAX_VALUE, j1 = -1;
            float px = pred != null && pred[i] != null ? pred[i][0] : p.x, py = pred != null && pred[i] != null ? pred[i][1] : p.y;
            for (int j = 0; j < nb; j++) {
                Kp q = b.get(j);
                if (radius > 0) { float dx = q.x - px, dy = q.y - py; if (dx * dx + dy * dy > r2) continue; }
                int d = hamming(p.d, q.d);
                if (d < d1) { d2 = d1; d1 = d; j1 = j; } else if (d < d2) d2 = d;
            }
            best[i] = (j1 >= 0 && d1 <= maxDist && (d2 == Integer.MAX_VALUE || d1 < ratio * d2)) ? j1 : -1;
            if (best[i] >= 0 && d1 < bestBd[j1]) { bestBd[j1] = d1; bestB[j1] = i; }
        }
        for (int i = 0; i < na; i++) if (best[i] >= 0 && bestB[best[i]] != i) best[i] = -1;    // vzajemne
        return best;
    }
}
