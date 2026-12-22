package cz.maros.phonemodule.operator;

import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.RectF;

/**
 * Kresleni modelu s hloubkovou pameti (z-buffer) do bitmapy: spravne kouty a pruniky sten (bez chyb poradi ploch
 * malirskeho algoritmu), orez blizkou rovinou kamery a rezem patra, hrany mezi rovinami (kouty, obrys) dopocitane
 * z bitmapy. Bitmapa ma nizsi rozliseni nez obrazovka (rychlost) a zvetsuje se s vyhlazenim.
 */
public final class ZRender {
    public int bw, bh;
    public float scale = 1;
    private int[] px = new int[0], id = new int[0];
    private float[] zb = new float[0];
    private Bitmap bmp;
    private final Paint bp = new Paint();
    public int drawn;
    public long ms;
    private long t0;
    private boolean persp;

    // roviny trojuhelniku (stejna rovina = jedna plocha, mezi plochami se kresli hrana)
    private PropModel planesOf;
    private int[] planes = new int[0];

    public ZRender() { bp.setFilterBitmap(true); bp.setAntiAlias(true); }

    /** Zacatek snimku: W x H obrazovka, s = meritko bitmapy (0,3..1). */
    private int[] gl = new int[0]; private int gpass;

    public void begin(int W, int H, float s, boolean persp) {
        t0 = System.currentTimeMillis();
        this.persp = persp;
        if (bmp == null || Math.abs(s - scale) > 0.12 || s > scale + 0.02 && s >= 0.99) scale = Math.round(s * 8) / 8f;   // bez nove bitmapy kazdy snimek
        if (scale <= 0) scale = 0.125f;
        int w = Math.max(16, Math.round(W * scale)), h = Math.max(16, Math.round(H * scale));
        if (w != bw || h != bh || bmp == null) {
            bw = w; bh = h;
            px = new int[w * h]; id = new int[w * h]; zb = new float[w * h]; gl = new int[w * h];
            if (bmp != null) bmp.recycle();
            bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888);
        }
        java.util.Arrays.fill(px, 0);
        if (++gpass == Integer.MAX_VALUE) { gpass = 1; java.util.Arrays.fill(gl, 0); }   // značka "sklo už v tomto pixelu" (bez mazání pole každý snímek)
        java.util.Arrays.fill(id, 0);
        java.util.Arrays.fill(zb, Float.NEGATIVE_INFINITY);
        drawn = 0;
    }

    // pracovni pole polygonu (az 3 + 2 orezy = 5 bodu, rezerva 8)
    private final double[] mx = new double[8], my = new double[8], mz = new double[8], tx = new double[8], ty = new double[8], tz = new double[8];
    private final double[] cq = new double[3];
    private final float[] sp = new float[3];
    private final float[] qx = new float[8], qy = new float[8], qd = new float[8];

    /**
     * Model: pr = kamera (cam/screen/near), (lx, ly, lz) svetlo, (vx, vy, vz) smer pohledu, cutZ = rez (NaN = bez),
     * idBase = cislo plochy pro rozliseni modelu (hrany mezi modely).
     */
    public void model(PropModel m, PropRender.ClipProj pr, double lx, double ly, double lz, double vx, double vy, double vz, double cutZ, int idBase) {
        int nt = m.tris();
        int[] planes;
        if (m.group != null && m.group.length == nt) planes = m.group;          // skupiny ploch dane modelem (postava, teren)
        else if (idBase != 0) planes = planeIds(m);                            // pomocne modely: bez mezipameti
        else { if (planesOf != m) { this.planes = planeIds(m); planesOf = m; } planes = this.planes; }
        boolean cut = !Double.isNaN(cutZ);
        double near = persp ? pr.near() : -1e9;
        float[] v = m.v;
        for (int pass = 0; pass < 2; pass++) {                              // 0 = nepruhledne, 1 = sklo (bez zapisu hloubky)
            for (int t = 0; t < nt; t++) {
                boolean glass = m.kind.length > t && m.kind[t] == PropModel.K_GLASS;
                if (glass != (pass == 1)) continue;
                int o = t * 9;
                double z0 = Math.min(v[o + 2], Math.min(v[o + 5], v[o + 8]));
                if (cut && z0 > cutZ) continue;
                int n = 3;
                for (int i = 0; i < 3; i++) { mx[i] = v[o + i * 3]; my[i] = v[o + i * 3 + 1]; mz[i] = v[o + i * 3 + 2]; }
                if (cut && Math.max(v[o + 2], Math.max(v[o + 5], v[o + 8])) > cutZ) {
                    n = clipZ(n, cutZ);
                    if (n < 3) continue;
                }
                // do souradnic kamery
                for (int i = 0; i < n; i++) { pr.cam(mx[i], my[i], mz[i], cq); mx[i] = cq[0]; my[i] = cq[1]; mz[i] = cq[2]; }
                if (persp) { n = clipNear(n, near); if (n < 3) continue; }
                float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
                for (int i = 0; i < n; i++) {
                    pr.screen(mx[i], my[i], mz[i], sp);
                    qx[i] = sp[0] * scale; qy[i] = sp[1] * scale;
                    qd[i] = (float) (persp ? 1.0 / mz[i] : -mz[i]);
                    minx = Math.min(minx, qx[i]); maxx = Math.max(maxx, qx[i]); miny = Math.min(miny, qy[i]); maxy = Math.max(maxy, qy[i]);
                }
                if (maxx < 0 || maxy < 0 || minx >= bw || miny >= bh) continue;
                // stinovani: Slunce + "celovka" (steny proti pohledu svetlejsi, kouty citelne)
                double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
                double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, nl = Math.sqrt(nx * nx + ny * ny + nz * nz);
                double sh = nl < 1e-12 ? 0.8 : 0.5 + 0.3 * Math.abs((nx * lx + ny * ly + nz * lz) / nl) + 0.28 * Math.abs((nx * vx + ny * vy + nz * vz) / nl);
                int col = Model3D.shade(m.col[t], sh) | 0xFF000000;
                int pid = idBase + planes[t] + 1;
                for (int i = 1; i + 1 < n; i++) tri(0, i, i + 1, col, pid, glass);
                drawn++;
            }
        }
    }

    /** Konec snimku: hrany mezi plochami a vykresleni bitmapy na obrazovku. */
    public void end(Canvas c, int W, int H, int edgeColor) {
        if (edgeColor != 0) {
            int ea = edgeColor >>> 24, er = (edgeColor >> 16) & 255, eg = (edgeColor >> 8) & 255, eb = edgeColor & 255;
            for (int y = 0; y < bh - 1; y++) {
                int row = y * bw;
                for (int x = 0; x < bw - 1; x++) {
                    int i = row + x, a = id[i];
                    int b = id[i + 1], d = id[i + bw];
                    if (a == b && a == d) continue;
                    // hrana: kresli se na blizsi plose (obrys pred pozadim i kout)
                    int j = i;
                    if (a == 0) j = b != 0 ? i + 1 : i + bw;
                    else if (b != 0 && zb[i + 1] > zb[i] && a != b) j = i + 1;
                    else if (d != 0 && zb[i + bw] > zb[i] && a != d) j = i + bw;
                    int p = px[j];
                    if (p == 0) continue;
                    int r = (p >> 16) & 255, g = (p >> 8) & 255, bl = p & 255;
                    r += (er - r) * ea / 255; g += (eg - g) * ea / 255; bl += (eb - bl) * ea / 255;
                    px[j] = 0xFF000000 | (r << 16) | (g << 8) | bl;
                }
            }
        }
        bmp.setPixels(px, 0, bw, 0, 0, bw, bh);
        c.drawBitmap(bmp, null, new RectF(0, 0, W, H), bp);
        ms = System.currentTimeMillis() - t0;
    }

    /** Hloubka v bode obrazovky: vzdalenost dopredu od kamery (m), NaN = nic. */
    public double depthAt(float x, float y) {
        int ix = (int) (x * scale), iy = (int) (y * scale);
        if (ix < 0 || iy < 0 || ix >= bw || iy >= bh) return Double.NaN;
        float d = zb[iy * bw + ix];
        if (d == Float.NEGATIVE_INFINITY) return Double.NaN;
        return persp ? 1.0 / d : -d;
    }

    // ------------------------------------------------------------ rasterizace

    private void tri(int a, int b, int c, int col, int pid, boolean glass) {
        float x0 = qx[a], y0 = qy[a], x1 = qx[b], y1 = qy[b], x2 = qx[c], y2 = qy[c];
        float area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
        if (Math.abs(area) < 1e-6f) return;
        float inv = 1f / area;
        float d0 = qd[a], d1 = qd[b], d2 = qd[c];
        int ix0 = Math.max(0, (int) Math.floor(Math.min(x0, Math.min(x1, x2)))), ix1 = Math.min(bw - 1, (int) Math.ceil(Math.max(x0, Math.max(x1, x2))));
        int iy0 = Math.max(0, (int) Math.floor(Math.min(y0, Math.min(y1, y2)))), iy1 = Math.min(bh - 1, (int) Math.ceil(Math.max(y0, Math.max(y1, y2))));
        if (ix0 > ix1 || iy0 > iy1) return;
        // barycentricke souradnice (normovane plochou -> nezavisle na smeru otaceni)
        float a0x = -(y2 - y1) * inv, a1x = -(y0 - y2) * inv, a2x = -(y1 - y0) * inv;
        float a0y = (x2 - x1) * inv, a1y = (x0 - x2) * inv, a2y = (x1 - x0) * inv;
        float px0 = ix0 + 0.5f, py0 = iy0 + 0.5f;
        float w0r = ((x2 - x1) * (py0 - y1) - (y2 - y1) * (px0 - x1)) * inv;
        float w1r = ((x0 - x2) * (py0 - y2) - (y0 - y2) * (px0 - x2)) * inv;
        float w2r = ((x1 - x0) * (py0 - y0) - (y1 - y0) * (px0 - x0)) * inv;
        final float eps = -1e-4f;
        int gr = (col >> 16) & 255, gg = (col >> 8) & 255, gb = col & 255;
        for (int y = iy0; y <= iy1; y++) {
            float w0 = w0r, w1 = w1r, w2 = w2r;
            int row = y * bw;
            boolean in = false;
            for (int x = ix0; x <= ix1; x++) {
                if (w0 >= eps && w1 >= eps && w2 >= eps) {
                    in = true;
                    float d = w0 * d0 + w1 * d1 + w2 * d2;
                    int i = row + x;
                    if (d > zb[i]) {
                        if (!glass) { zb[i] = d; px[i] = col; id[i] = pid; }
                        else if (gl[i] != gpass) {                            // sklo: jen jemný nádech, víc vrstev (dvojsklo, trojsklo) se nesčítá
                            gl[i] = gpass;
                            int p = px[i];
                            if (p == 0) px[i] = (col & 0x00FFFFFF) | 0x26000000;   // za sklem nic z modelu: je vidět ven (to, co je pod bitmapou)
                            else {
                                int r = (p >> 16) & 255, g = (p >> 8) & 255, bl = p & 255;
                                px[i] = (p & 0xFF000000) | ((r * 7 + gr) >> 3) << 16 | ((g * 7 + gg) >> 3) << 8 | ((bl * 7 + gb) >> 3);
                            }
                        }
                    }
                } else if (in) break;                                       // za pravym okrajem trojuhelniku
                w0 += a0x; w1 += a1x; w2 += a2x;
            }
            w0r += a0y; w1r += a1y; w2r += a2y;
        }
    }

    /** Orez polygonu (mx, my, mz) rovinou z <= cut. */
    private int clipZ(int n, double cut) {
        int k = 0;
        for (int i = 0; i < n; i++) {
            int j = (i + 1) % n;
            boolean ia = mz[i] <= cut, ib = mz[j] <= cut;
            if (ia) { tx[k] = mx[i]; ty[k] = my[i]; tz[k] = mz[i]; k++; }
            if (ia != ib) {
                double t = (cut - mz[i]) / (mz[j] - mz[i]);
                tx[k] = mx[i] + (mx[j] - mx[i]) * t; ty[k] = my[i] + (my[j] - my[i]) * t; tz[k] = cut; k++;
            }
        }
        for (int i = 0; i < k; i++) { mx[i] = tx[i]; my[i] = ty[i]; mz[i] = tz[i]; }
        return k;
    }

    /** Orez polygonu v souradnicich kamery (mx = vpravo, my = nahoru, mz = dopredu) blizkou rovinou. */
    private int clipNear(int n, double near) {
        int k = 0;
        for (int i = 0; i < n; i++) {
            int j = (i + 1) % n;
            boolean ia = mz[i] >= near, ib = mz[j] >= near;
            if (ia) { tx[k] = mx[i]; ty[k] = my[i]; tz[k] = mz[i]; k++; }
            if (ia != ib) {
                double t = (near - mz[i]) / (mz[j] - mz[i]);
                tx[k] = mx[i] + (mx[j] - mx[i]) * t; ty[k] = my[i] + (my[j] - my[i]) * t; tz[k] = near; k++;
            }
        }
        for (int i = 0; i < k; i++) { mx[i] = tx[i]; my[i] = ty[i]; mz[i] = tz[i]; }
        return k;
    }

    /** Cislo roviny kazdeho trojuhelniku (normala po 3 st, vzdalenost po 3 cm). */
    static int[] planeIds(PropModel m) {
        int nt = m.tris();
        int[] r = new int[nt];
        java.util.HashMap<Long, Integer> map = new java.util.HashMap<Long, Integer>();
        float[] v = m.v;
        for (int t = 0; t < nt; t++) {
            int o = t * 9;
            double ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, nl = Math.sqrt(nx * nx + ny * ny + nz * nz);
            if (nl < 1e-12) { r[t] = 0; continue; }
            nx /= nl; ny /= nl; nz /= nl;
            if (nz < -1e-6 || Math.abs(nz) <= 1e-6 && (ny < -1e-6 || Math.abs(ny) <= 1e-6 && nx < 0)) { nx = -nx; ny = -ny; nz = -nz; }   // obe strany = stejna rovina
            double dd = nx * v[o] + ny * v[o + 1] + nz * v[o + 2];
            long key = ((Math.round(nx * 20) + 64) << 50) ^ ((Math.round(ny * 20) + 64) << 42) ^ ((Math.round(nz * 20) + 64) << 34) ^ (Math.round(dd / 0.03) & 0x3FFFFFFFFL);
            Integer k = map.get(key);
            if (k == null) { k = map.size() + 1; map.put(key, k); }
            r[t] = k;
        }
        return r;
    }
}
