package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Bitmap;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.GLUtils;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.ShortBuffer;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.Map;

import javax.microedition.khronos.egl.EGL10;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.egl.EGLDisplay;
import javax.microedition.khronos.opengles.GL10;

/**
 * Vykreslovani sceny pres OpenGL ES 2. Lezi POD SimView: SimView sem posila snimek (kamera, dlazdice s vyskami, silnice, budovy, vozidla)
 * a pres GlCanvas i vse, co je pripoutane ke svetu (nazvy, znacky, trasa) – jeden snimek, nic se proti sobe neposouva. Na platno jde jen HUD.
 * Hloubka z GPU, mipmapy (mene blikani v dalce), opar k horizontu. Vrcholy relativne ke kamere (bez ztraty presnosti).
 */
public final class GlTerrain extends GLSurfaceView implements GLSurfaceView.Renderer {

    /**
     * Statická síť (budovy jedné dlaždice): vrcholy relativně ke kotvě (x, y, z float + barva RGBA bajty = 16 B),
     * do grafické paměti se nahraje jednou (VBO); každý snímek se jen posune o kotva − kamera.
     */
    public static final class Static {
        ByteBuffer data; final int n, stride; int vbo, gen = -1; long used; volatile boolean dead;
        /** Po nahrání do grafiky uvolnit kopii v paměti aplikace (síť jde znovu postavit z disku); lost = grafika ji ztratila. */
        public volatile boolean dropData, lost;
        /** > 0: kreslit jako body (mračno), velikost bodu ve světě [m] – na obrazovce podle vzdálenosti. */
        public float pointM;
        /** Posun hloubky (silnice nad terénem): 0 žádný, 1 plochy, 2 vozovky a chodníky, 3 značení. */
        public int offset;
        /** Barvy bez stínování: stěny osvětlí až grafický čip (model domu), jinak je stín už v barvě. */
        public boolean raw;
        public Static(float[] xyz, int[] col, int n) { this(xyz, col, null, n); }
        /** uv (2 na vrchol, může být null): fasády – x = okna podél stěny, y = patra od přízemí (záporné = sokl). */
        public Static(float[] xyz, int[] col, float[] uv, int n) {
            this.n = n; stride = uv != null ? 24 : 16;
            data = ByteBuffer.allocateDirect(Math.max(1, n) * stride).order(ByteOrder.nativeOrder());
            for (int i = 0; i < n; i++) {
                data.putFloat(xyz[3 * i]); data.putFloat(xyz[3 * i + 1]); data.putFloat(xyz[3 * i + 2]);
                int c = col[i]; data.put((byte) (c >> 16)); data.put((byte) (c >> 8)); data.put((byte) c); data.put((byte) (c >>> 24));
                if (uv != null) { data.putFloat(uv[2 * i]); data.putFloat(uv[2 * i + 1]); }
            }
            data.position(0);
        }
        /** Už je v grafické paměti (dá se kreslit bez nahrávání). */
        public boolean uploaded() { return vbo != 0 && !dead; }
        /** Uvolnit grafickou paměť (síť se už nekreslí). */
        public void release() { dead = true; }
        public int vertices() { return n; }
    }

    /** Jeden snimek: kamera a dlazdice (vrcholy x, y, z relativne ke kamere [m], u, v). */
    public static final class Frame {
        /** Statické sítě v tomto snímku a jejich posun (kotva − kamera). */
        Static[] st = new Static[32]; float[] sto = new float[32 * 3]; int nst;
        /** Sítě jen nahrát do grafické paměti (zatím nekreslit) – nová síť silnic, než se vymění za starou. */
        Static[] up = new Static[16]; int nup;
        public void addUpload(Static s) { if (s == null || s.n == 0 || s.uploaded()) return; if (nup == up.length) up = java.util.Arrays.copyOf(up, nup * 2); up[nup++] = s; }
        public void addStatic(Static s, double ae, double an, double au) {
            if (s == null || s.n == 0) return;
            if (nst == st.length) { st = java.util.Arrays.copyOf(st, nst * 2); sto = java.util.Arrays.copyOf(sto, nst * 6); }
            st[nst] = s; sto[nst * 3] = (float) (ae - oe); sto[nst * 3 + 1] = (float) (an - on); sto[nst * 3 + 2] = (float) (au - ou); nst++;
        }
        // ---- vrstva nad scénou (názvy, značky, trasa) z GlCanvas: x, y v prostoru obrazovky, u, v atlasu, r, g, b, a (přednásobené)
        float[] ov = new float[8 * 4096]; int nov, nob, ovGen = -1, ovW, ovH; int[] obPage = new int[64], obStart = new int[64]; long no;

        // ---- výška sítě terénu tak, jak je v tomto snímku vidět (silnice a popisky na ní leží přesně)
        private double[] te = new double[256 * 3]; private int hitT;
        /** Dlaždice z commit(): severozápadní roh a délka strany [m]. */
        public void at(double e0, double n0, double L) { int i = (nt - 1) * 3; if (te.length < i + 3) te = java.util.Arrays.copyOf(te, te.length * 2); te[i] = e0; te[i + 1] = n0; te[i + 2] = L; }
        /** Výška vykreslené sítě v bodě [m n. m.]; NaN = není tu žádná dlaždice (mimo obraz). */
        public double meshH(double e, double n) {
            if (nt == 0) return Double.NaN;
            if (hitT >= nt || !in(hitT, e, n)) { int k = find(e, n); if (k < 0) return Double.NaN; hitT = k; }
            int t = hitT, m = mm[t], o = start[t] * 5 + 2; double c = te[t * 3 + 2] / m, x = (e - te[t * 3]) / c, y = (te[t * 3 + 1] - n) / c;
            int i = Math.min(m - 1, (int) x), j = Math.min(m - 1, (int) y); x -= i; y -= j;
            int p = o + (j * (m + 1) + i) * 5, r = p + (m + 1) * 5; double q = v[p + 5], s = v[r];                     // stejná úhlopříčka jako indices()
            return ou + (x + y <= 1 ? v[p] + (q - v[p]) * x + (s - v[p]) * y : v[r + 5] + (s - v[r + 5]) * (1 - x) + (q - v[r + 5]) * (1 - y));
        }
        // vyhledání dlaždice pod bodem: mřížka 48 × 48 políček přes všechny dlaždice snímku, v políčku seznam dlaždic
        private static final int GN = 48; private final int[] gHead = new int[GN * GN]; private int[] gTile = new int[1024], gNext = new int[1024]; private int gFor; private double gx, gy, gc;
        private int find(double e, double n) {
            if (gFor != nt) {
                gFor = nt; double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18; int m = 1;
                for (int t = 0; t < nt; t++) { double L = te[t * 3 + 2]; x0 = Math.min(x0, te[t * 3]); x1 = Math.max(x1, te[t * 3] + L); y1 = Math.max(y1, te[t * 3 + 1]); y0 = Math.min(y0, te[t * 3 + 1] - L); }
                gx = x0; gy = y1; gc = Math.max(1e-6, Math.max(x1 - x0, y1 - y0)) / GN * 1.000001; java.util.Arrays.fill(gHead, 0);
                for (int t = 0; t < nt; t++) {
                    double L = te[t * 3 + 2]; int i0 = cell(te[t * 3] - gx), i1 = cell(te[t * 3] + L - gx), j0 = cell(gy - te[t * 3 + 1]), j1 = cell(gy - te[t * 3 + 1] + L);
                    for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++) {
                        if (m == gTile.length) { gTile = java.util.Arrays.copyOf(gTile, m * 2); gNext = java.util.Arrays.copyOf(gNext, m * 2); }
                        gTile[m] = t; gNext[m] = gHead[j * GN + i]; gHead[j * GN + i] = m++;
                    }
                }
            }
            double x = (e - gx) / gc, y = (gy - n) / gc; if (!(x >= 0 && y >= 0 && x < GN && y < GN)) return -1;
            for (int k = gHead[(int) y * GN + (int) x]; k != 0; k = gNext[k]) if (in(gTile[k], e, n)) return gTile[k];
            return -1;
        }
        private int cell(double v) { return Math.max(0, Math.min(GN - 1, (int) (v / gc))); }
        private boolean in(int t, double e, double n) { double x = e - te[t * 3], y = te[t * 3 + 1] - n, L = te[t * 3 + 2]; return x >= 0 && y >= 0 && x <= L && y <= L; }
        public float[] v = new float[5 * 4096];
        public int nv;
        Bitmap[] bmp = new Bitmap[256];
        int[] start = new int[256], mm = new int[256];
        int nt;
        final float[] mat = new float[16];
        float W, H, F, sP, cP, sR, cR, fog0, fog1;
        /** Střed stínů (stroj nebo kamera), jeho výška nad terénem a terén pod ním. */
        double fe, fn, fu, fh; boolean foc;
        public void focus(double e, double n, double ground, double h) { fe = e; fn = n; fu = ground; fh = Math.max(0, h); foc = true; }
        /** Modely domů, ve kterých je kamera nebo stroj: kreslí se až po smazání hloubky, nad výškou cut [m n. m.] se oříznou. */
        Static[] in = new Static[4]; float[] ino = new float[16]; int nin;
        public void addInside(Static s, double ae, double an, double au, double cut) {
            if (s == null || s.n == 0) return; if (nin == in.length) { in = java.util.Arrays.copyOf(in, nin * 2); ino = java.util.Arrays.copyOf(ino, nin * 8); }
            in[nin] = s; ino[nin * 4] = (float) (ae - oe); ino[nin * 4 + 1] = (float) (an - on); ino[nin * 4 + 2] = (float) (au - ou); ino[nin * 4 + 3] = Double.isNaN(cut) ? 1e6f : (float) (cut - ou); nin++;
        }

        /** Misto pro dalsi dlazdici s (m+1)^2 vrcholy; vraci index prvni hodnoty. */
        public int reserve(int m) {
            int need = (nv + (m + 1) * (m + 1)) * 5;
            if (v.length < need) v = java.util.Arrays.copyOf(v, Math.max(need, v.length * 2));
            return nv * 5;
        }

        /** k-tý vrchol na obvodu mřížky m × m. */
        static int rim(int k, int m) { int i = k % m, w = m + 1; switch (k / m % 4) { case 0: return i; case 1: return i * w + m; case 2: return m * w + m - i; default: return (m - i) * w; } }
        public void commit(Bitmap b, int m) {
            if (nt == bmp.length) { bmp = java.util.Arrays.copyOf(bmp, nt * 2); start = java.util.Arrays.copyOf(start, nt * 2); mm = java.util.Arrays.copyOf(mm, nt * 2); }
            bmp[nt] = b; start[nt] = nv; mm[nt] = m; nt++;
            int o = nv * 5, w = m + 1, g = nv + w * w, k4 = 4 * m;
            if (v.length < (g + k4) * 5) v = java.util.Arrays.copyOf(v, Math.max((g + k4) * 5, v.length * 2));
            float dz = Math.max(0.5f, Math.abs(v[o + m * 5] - v[o]) / m * 0.35f);                // svislý okraj dolů: zakryje spáry mezi dlaždicemi různé podrobnosti
            for (int k = 0; k < k4; k++) { int s = o + rim(k, m) * 5, q = (g + k) * 5; v[q] = v[s]; v[q + 1] = v[s + 1]; v[q + 2] = v[s + 2] - dz; v[q + 3] = v[s + 3]; v[q + 4] = v[s + 4]; }
            nv = g + k4;
        }

        // ---- vzhled a střed obrazu (mapa má horizont níž než v půlce a tmavou oblohu)
        float[] top = TOP, hor = HOR, gnd = GND;
        /** Střed pohledu svisle: o kolik pixelů je pod polovinou obrazovky. */
        float shiftY;
        /** Síla oparu v dálce 0–1. Vypnutý (přání uživatele: žádná modrá mlha). */
        float fogMax = 0;
        /** Domy dál než endR od bodu (endE, endN) se nekreslí – terén tam už není. */
        double endE, endN, endR = 1e9;
        private double bx, by, bz, ux, uy, uz, fx, fy, fz, foc2, near2;
        /** Kamera pro {@link #line} (stejná jako v submit). */
        public void cam(double yawDeg, double pitchDeg, double F, double near) {
            double y = Math.toRadians(yawDeg), p = Math.toRadians(pitchDeg), sY = Math.sin(y), cY = Math.cos(y), sP = Math.sin(p), cP = Math.cos(p);
            bx = cY; by = -sY; bz = 0; ux = -sY * sP; uy = -cY * sP; uz = cP; fx = sY * cP; fy = cY * cP; fz = sP; foc2 = F; near2 = near;
        }
        private double[] lp = new double[256 * 5];
        /**
         * Čára po terénu se stálou šířkou v pixelech, zakrytá terénem a domy. pull (0,98) = o kolik blíž ke kameře se zapíše hloubka,
         * na obrazovce se tím neposune. Body bližší než 3 px se slučují, části mimo obraz a za kamerou se vynechají.
         */
        public void line(double[] e, double[] n, double[] u, int k, float wPx, int c, double pull) {
            int m = 0; double lx = 0, ly = 0;
            for (int i = 0; i <= k; i++) {
                boolean end = i == k; double z = 0, X = 0, Y = 0, x = 0, y = 0, h = 0;
                if (!end) {
                    x = e[i] - oe; y = n[i] - on; h = u[i] - ou; z = x * fx + y * fy + h * fz;
                    if (z > near2) { X = (x * bx + y * by) * foc2 / z; Y = (x * ux + y * uy + h * uz) * foc2 / z; }
                }
                if (end || !(z > near2)) { ribbon(m, wPx, c); m = 0; continue; }              // i NaN
                if (m > 1 && i + 1 < k && Math.abs(X - lx) + Math.abs(Y - ly) < 3) continue;
                if (lp.length < (m + 1) * 5) lp = java.util.Arrays.copyOf(lp, lp.length * 2);
                int o = m++ * 5; lp[o] = x * pull; lp[o + 1] = y * pull; lp[o + 2] = h * pull; lp[o + 3] = X; lp[o + 4] = Y; lx = X; ly = Y;
            }
        }
        private void ribbon(int m, float w, int c) {
            if (m < 2) return;
            double hw = Math.max(1, w) / 2; float al = ((c >>> 24) & 255) / 255f * Math.min(1, w), r = ((c >> 16) & 255) / 255f, g = ((c >> 8) & 255) / 255f, b = (c & 255) / 255f;
            double LX = foc2 * 1.6 + 40, pxn = 0, pyn = 0;
            for (int i = 0; i + 1 < m; i++) {
                int a = i * 5, q = a + 5; double dx = lp[q + 3] - lp[a + 3], dy = lp[q + 4] - lp[a + 4], l = Math.sqrt(dx * dx + dy * dy);
                if (l < 1e-6) continue;
                double nx = -dy / l, ny = dx / l, sx = nx, sy = ny;                                   // kolmice na obrazovce; na začátku úseku spojená s předchozím
                if (i > 0 && pxn * nx + pyn * ny > 0.3) { sx = nx + pxn; sy = ny + pyn; double t = 2 / (sx * sx + sy * sy); sx *= t; sy *= t; }
                double ex = nx, ey = ny;
                if (i + 2 < m) { double d2 = lp[q + 8] - lp[q + 3], e2 = lp[q + 9] - lp[q + 4], l2 = Math.sqrt(d2 * d2 + e2 * e2); if (l2 > 1e-6) { double mx = -e2 / l2, my = d2 / l2; if (mx * nx + my * ny > 0.3) { ex = nx + mx; ey = ny + my; double t = 2 / (ex * ex + ey * ey); ex *= t; ey *= t; } } }
                pxn = nx; pyn = ny;
                if (lp[a + 3] < -LX && lp[q + 3] < -LX || lp[a + 3] > LX && lp[q + 3] > LX || lp[a + 4] < -LX && lp[q + 4] < -LX || lp[a + 4] > LX && lp[q + 4] > LX) continue;
                if (rv.length < (nrv + 18) * 7) rv = java.util.Arrays.copyOf(rv, rv.length * 2);
                double in = hw - 0.5, out = hw + 0.5;
                strip(a, q, sx, sy, ex, ey, out, 0, in, al, r, g, b);
                if (in > 0) strip(a, q, sx, sy, ex, ey, in, al, -in, al, r, g, b);
                strip(a, q, sx, sy, ex, ey, -in, al, -out, 0, r, g, b);
            }
        }
        private void strip(int a, int q, double sx, double sy, double ex, double ey, double o0, float a0, double o1, float a1, float r, float g, float b) {
            lv(a, sx * o0, sy * o0, r, g, b, a0); lv(q, ex * o0, ey * o0, r, g, b, a0); lv(q, ex * o1, ey * o1, r, g, b, a1);
            lv(a, sx * o0, sy * o0, r, g, b, a0); lv(q, ex * o1, ey * o1, r, g, b, a1); lv(a, sx * o1, sy * o1, r, g, b, a1);
        }
        private void lv(int p, double X, double Y, float r, float g, float b, float al) {
            double x = lp[p], y = lp[p + 1], z = lp[p + 2], k = (x * fx + y * fy + z * fz) / foc2; X *= k; Y *= k;
            int o = nrv++ * 7; rv[o] = (float) (x + bx * X + ux * Y); rv[o + 1] = (float) (y + by * X + uy * Y); rv[o + 2] = (float) (z + uz * Y); rv[o + 3] = r; rv[o + 4] = g; rv[o + 5] = b; rv[o + 6] = al;
        }

        void clear() { endE = endN = 0; endR = 1e9; shiftY = 0; top = TOP; hor = HOR; gnd = GND; nov = nob = 0; ovGen = -1; hitT = 0; gFor = 0; nv = 0; for (int i = 0; i < nt; i++) bmp[i] = null; nt = 0; ncv = 0; nrv = 0; ncn = 0; near = false; foc = false; for (int i = 0; i < nin; i++) in[i] = null; nin = 0; for (int i = 0; i < nst; i++) st[i] = null; nst = 0; for (int i = 0; i < nup; i++) up[i] = null; nup = 0; }

        /** Interier: dum a postava/vozidlo uvnitr se kresli az po smazani hloubky – teren (svah nad podlahou) je pak nezakryje. */
        public boolean near;
        public float[] cn = new float[7 * 4096];
        public int ncn;

        // ---- barevne trojuhelniky sceny (budovy, domy, vozidla, letadla...) a silnice: x, y, z relativne ke kamere + r, g, b, a
        public float[] cv = new float[7 * 8192], rv = new float[7 * 4096];
        public int ncv, nrv;
        /** Poloha kamery (vychod, sever, vyska) – vrcholy se ukladaji relativne k ni. */
        public double oe, on, ou;

        private void put(boolean road, double e, double n, double u, int c) {
            if (road) {
                if (rv.length < (nrv + 1) * 7) rv = java.util.Arrays.copyOf(rv, rv.length * 2);
                int o = nrv++ * 7; w(rv, o, e, n, u, c);
            } else if (near) {
                if (cn.length < (ncn + 1) * 7) cn = java.util.Arrays.copyOf(cn, cn.length * 2);
                int o = ncn++ * 7; w(cn, o, e, n, u, c);
            } else {
                if (cv.length < (ncv + 1) * 7) cv = java.util.Arrays.copyOf(cv, cv.length * 2);
                int o = ncv++ * 7; w(cv, o, e, n, u, c);
            }
        }

        private void w(float[] a, int o, double e, double n, double u, int c) {
            a[o] = (float) (e - oe); a[o + 1] = (float) (n - on); a[o + 2] = (float) (u - ou);
            a[o + 3] = ((c >> 16) & 255) / 255f; a[o + 4] = ((c >> 8) & 255) / 255f; a[o + 5] = (c & 255) / 255f; a[o + 6] = ((c >>> 24) & 255) / 255f;
        }

        public void tri(double e0, double n0, double u0, double e1, double n1, double u1, double e2, double n2, double u2, int c) {
            put(false, e0, n0, u0, c); put(false, e1, n1, u1, c); put(false, e2, n2, u2, c);
        }

        /** Konvexni mnohouhelnik (vejir). */
        public void poly(double[] e, double[] n, double[] u, int k, int c) {
            for (int i = 1; i + 1 < k; i++) tri(e[0], n[0], u[0], e[i], n[i], u[i], e[i + 1], n[i + 1], u[i + 1], c);
        }

        /** Usek silnice: pas sirky w [m] mezi dvema body (lezi nad terenem). */
        public void road(double e0, double n0, double u0, double e1, double n1, double u1, double wd, int c) {
            double de = e1 - e0, dn = n1 - n0, l = Math.hypot(de, dn);
            if (l < 1e-6) return;
            double px = -dn / l * wd / 2, py = de / l * wd / 2;
            put(true, e0 + px, n0 + py, u0, c); put(true, e1 + px, n1 + py, u1, c); put(true, e1 - px, n1 - py, u1, c);
            put(true, e0 + px, n0 + py, u0, c); put(true, e1 - px, n1 - py, u1, c); put(true, e0 - px, n0 - py, u0, c);
        }

        /** Silnice jako souvisly pas pres body (e, n, u): spoje "miter" (bez mezer a zubu v zatackach), sirka wd [m]. */
        public void roadStrip(double[] e, double[] n, double[] u, int k, double wd, int c) {
            if (k < 2) return;
            double pxPrev = 0, pyPrev = 0, h = wd / 2;
            if (rlx.length < k) { rlx = new double[k * 2]; rly = new double[k * 2]; }
            double[] lx = rlx, ly = rly;
            for (int i = 0; i < k; i++) {
                double ax, ay;                                                  // smer v bode = prumer sousednich useku
                double dx1 = 0, dy1 = 0, dx2 = 0, dy2 = 0;
                if (i > 0) { dx1 = e[i] - e[i - 1]; dy1 = n[i] - n[i - 1]; double l = Math.hypot(dx1, dy1); if (l > 1e-6) { dx1 /= l; dy1 /= l; } }
                if (i + 1 < k) { dx2 = e[i + 1] - e[i]; dy2 = n[i + 1] - n[i]; double l = Math.hypot(dx2, dy2); if (l > 1e-6) { dx2 /= l; dy2 /= l; } }
                ax = dx1 + dx2; ay = dy1 + dy2;
                double l = Math.hypot(ax, ay);
                if (l < 1e-6) { lx[i] = pxPrev; ly[i] = pyPrev; continue; }
                ax /= l; ay /= l;
                double nx = -ay, ny = ax, sc = 1;
                if (i > 0 && i + 1 < k) { double cosHalf = nx * -dy1 + ny * dx1; sc = 1 / Math.max(0.5, Math.abs(cosHalf)); }   // miter, max 2x
                lx[i] = nx * h * sc; ly[i] = ny * h * sc; pxPrev = lx[i]; pyPrev = ly[i];
            }
            for (int i = 0; i + 1 < k; i++) {
                put(true, e[i] + lx[i], n[i] + ly[i], u[i], c); put(true, e[i + 1] + lx[i + 1], n[i + 1] + ly[i + 1], u[i + 1], c); put(true, e[i + 1] - lx[i + 1], n[i + 1] - ly[i + 1], u[i + 1], c);
                put(true, e[i] + lx[i], n[i] + ly[i], u[i], c); put(true, e[i + 1] - lx[i + 1], n[i + 1] - ly[i + 1], u[i + 1], c); put(true, e[i] - lx[i], n[i] - ly[i], u[i], c);
            }
        }

        private int[] ix = new int[64];

        /** Mnohouhelnik i nekonvexni (strecha z pudorysu OSM): orezavani usi v rovine (e, n). */
        private double[] rlx = new double[256], rly = new double[256];
        public void polyConcave(double[] e, double[] n, double[] u, int k, int c) {
            if (k < 3) return;
            if (ix.length < k) ix = new int[k * 2];
            double area = 0;
            for (int i = 0; i < k; i++) { int j = (i + 1) % k; area += e[i] * n[j] - e[j] * n[i]; }
            for (int i = 0; i < k; i++) ix[i] = area > 0 ? i : k - 1 - i;     // CCW
            int m = k, guard = k * k + 10;
            while (m > 3 && guard-- > 0) {
                boolean cut = false;
                for (int i = 0; i < m; i++) {
                    int a = ix[(i + m - 1) % m], b = ix[i], d = ix[(i + 1) % m];
                    double cr = (e[b] - e[a]) * (n[d] - n[a]) - (n[b] - n[a]) * (e[d] - e[a]);
                    if (cr <= 1e-9) continue;                                   // reflexni vrchol
                    boolean in = false;
                    for (int q = 0; q < m && !in; q++) {
                        int v = ix[q];
                        if (v == a || v == b || v == d) continue;
                        in = inTri(e[v], n[v], e[a], n[a], e[b], n[b], e[d], n[d]);
                    }
                    if (in) continue;
                    tri(e[a], n[a], u[a], e[b], n[b], u[b], e[d], n[d], u[d], c);
                    System.arraycopy(ix, i + 1, ix, i, m - i - 1); m--;
                    cut = true;
                    break;
                }
                if (!cut) break;                                                // degenerovany: zbytek vejirem
            }
            for (int i = 1; i + 1 < m; i++) tri(e[ix[0]], n[ix[0]], u[ix[0]], e[ix[i]], n[ix[i]], u[ix[i]], e[ix[i + 1]], n[ix[i + 1]], u[ix[i + 1]], c);
        }

        /** Trojúhelníky (indexy po třech) nekonvexního obrysu – jednou pro budovu, pak jen {@link #trisIdx}. */
        public static int[] triangulate(double[] e, double[] n, int k) {
            if (k < 3) return new int[0];
            int[] ix = new int[k], out = new int[(k - 2) * 3]; int no = 0;
            double area = 0;
            for (int i = 0; i < k; i++) { int j = (i + 1) % k; area += e[i] * n[j] - e[j] * n[i]; }
            for (int i = 0; i < k; i++) ix[i] = area > 0 ? i : k - 1 - i;
            int m = k, guard = k * k + 10;
            while (m > 3 && guard-- > 0) {
                boolean cut = false;
                for (int i = 0; i < m; i++) {
                    int a = ix[(i + m - 1) % m], b = ix[i], d = ix[(i + 1) % m];
                    double cr = (e[b] - e[a]) * (n[d] - n[a]) - (n[b] - n[a]) * (e[d] - e[a]);
                    if (cr <= 1e-9) continue;
                    boolean in = false;
                    for (int q = 0; q < m && !in; q++) { int v = ix[q]; if (v == a || v == b || v == d) continue; in = inTri(e[v], n[v], e[a], n[a], e[b], n[b], e[d], n[d]); }
                    if (in) continue;
                    if (no + 3 > out.length) out = java.util.Arrays.copyOf(out, out.length * 2 + 3);
                    out[no++] = a; out[no++] = b; out[no++] = d;
                    System.arraycopy(ix, i + 1, ix, i, m - i - 1); m--; cut = true; break;
                }
                if (!cut) break;
            }
            for (int i = 1; i + 1 < m; i++) { if (no + 3 > out.length) out = java.util.Arrays.copyOf(out, out.length * 2 + 3); out[no++] = ix[0]; out[no++] = ix[i]; out[no++] = ix[i + 1]; }
            return java.util.Arrays.copyOf(out, no);
        }
        public void trisIdx(double[] e, double[] n, double[] u, int[] t, int c) {
            for (int i = 0; i + 2 < t.length; i += 3) { int a = t[i], b = t[i + 1], d = t[i + 2]; tri(e[a], n[a], u[a], e[b], n[b], u[b], e[d], n[d], u[d], c); }
        }

        private static boolean inTri(double px, double py, double ax, double ay, double bx, double by, double cx, double cy) {
            double d1 = (px - bx) * (ay - by) - (ax - bx) * (py - by), d2 = (px - cx) * (by - cy) - (bx - cx) * (py - cy), d3 = (px - ax) * (cy - ay) - (cx - ax) * (py - ay);
            boolean neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
            return !(neg && pos);
        }
    }

    private final Frame[] pool = { new Frame(), new Frame(), new Frame() };
    private Frame pending, drawing, last; private long frames;
    /** Texty čekající na nahrání do atlasu. */
    final java.util.concurrent.ConcurrentLinkedQueue<GlCanvas.Up> ups = new java.util.concurrent.ConcurrentLinkedQueue<GlCanvas.Up>();
    /** Pořadí grafického kontextu (po ztrátě se atlas textů staví znovu). */
    int ctx() { return glGen; }
    private final Object lock = new Object();
    public volatile String error;
    public volatile int texCount, uploads;
    /** Kolik snímků už je vidět od vzniku plochy (0 = zatím jen prázdná plocha). */
    public volatile int shown;

    public GlTerrain(Context c) {
        super(c);
        setEGLContextClientVersion(2);
        setEGLConfigChooser(new GLSurfaceView.EGLConfigChooser() {       // 24bit hloubka (dalky teren), jinak 16
            public EGLConfig chooseConfig(EGL10 egl, EGLDisplay dpy) {
                int[][] tries = { { 24 }, { 16 } };
                for (int[] t : tries) {
                    int[] at = { EGL10.EGL_RED_SIZE, 5, EGL10.EGL_GREEN_SIZE, 6, EGL10.EGL_BLUE_SIZE, 5, EGL10.EGL_DEPTH_SIZE, t[0], EGL10.EGL_RENDERABLE_TYPE, 4, EGL10.EGL_NONE };
                    EGLConfig[] cf = new EGLConfig[1]; int[] n = new int[1];
                    if (egl.eglChooseConfig(dpy, at, cf, 1, n) && n[0] > 0) return cf[0];
                }
                throw new IllegalArgumentException("OpenGL ES 2 bez hloubky");
            }
        });
        setRenderer(this);
        setRenderMode(RENDERMODE_WHEN_DIRTY);
    }

    /** Volny snimek pro naplneni (UI vlakno). */
    public Frame begin() {
        synchronized (lock) {
            for (Frame f : pool) if (f != pending && f != drawing && f != last) { f.clear(); f.no = ++frames; return f; }
            Frame f = pending; pending = null; f.clear(); f.no = ++frames; return f;         // GPU nestiha: nahradit cekajici snimek
        }
    }

    /** Hotovy snimek: kamera stejna jako SimView.proj (yaw/pitch/roll ve stupnich, F ohnisko v px). */
    public void submit(Frame f, double W, double H, double F, double yawDeg, double pitchDeg, double rollDeg, double near, double far, double fogFrom, double fogTo) {
        matrix(f.mat, W, H, F, yawDeg, pitchDeg, rollDeg, near, far);
        if (f.shiftY != 0) for (int i = 0; i < 4; i++) f.mat[i * 4 + 1] -= 2 * f.shiftY / (float) H * f.mat[i * 4 + 3];
        double p = Math.toRadians(pitchDeg), r = Math.toRadians(rollDeg);
        f.W = (float) W; f.H = (float) H; f.F = (float) F;
        f.sP = (float) Math.sin(p); f.cP = (float) Math.cos(p); f.sR = (float) Math.sin(r); f.cR = (float) Math.cos(r);
        f.fog0 = (float) fogFrom; f.fog1 = (float) fogTo;
        synchronized (lock) { pending = f; }
        requestRender();
    }

    /**
     * Matice (sloupcove, pro GL) z relativni polohy ke kamere do clip prostoru – presne jako SimView.proj:
     * x = dx cY - dy sY, y = -dx sY sP - dy cY sP + dz cP, z = dx sY cP + dy cY cP + dz sP, otoceni o roll, X = F x / z.
     */
    public static void matrix(float[] m, double W, double H, double F, double yawDeg, double pitchDeg, double rollDeg, double n, double f) {
        double y = Math.toRadians(yawDeg), p = Math.toRadians(pitchDeg), r = Math.toRadians(rollDeg);
        double sY = Math.sin(y), cY = Math.cos(y), sP = Math.sin(p), cP = Math.cos(p), sR = Math.sin(r), cR = Math.cos(r);
        double[] rx = { cY, -sY, 0 }, ry = { -sY * sP, -cY * sP, cP }, rz = { sY * cP, cY * cP, sP };
        double ax = 2 * F / W, ay = 2 * F / H, A = (f + n) / (f - n), B = -2 * f * n / (f - n);
        for (int i = 0; i < 3; i++) {
            m[i * 4] = (float) (ax * (cR * rx[i] - sR * ry[i]));
            m[i * 4 + 1] = (float) (ay * (sR * rx[i] + cR * ry[i]));
            m[i * 4 + 2] = (float) (A * rz[i]);
            m[i * 4 + 3] = (float) rz[i];
        }
        m[12] = 0; m[13] = 0; m[14] = (float) B; m[15] = 0;
    }

    // ------------------------------------------------------------ GL vlakno

    // ---- stíny: mapa hloubky od slunce (statická pro budovy, překreslí se jen po posunu; pohyblivá pro stroje a předměty, každý snímek)
    private static final String HP = "#ifdef GL_FRAGMENT_PRECISION_HIGH\nprecision highp float;\n#else\nprecision mediump float;\n#endif\n";
    private static final float SD = 250;                                       // půl rozsahu hloubky [m]
    /** Vrcholy: poloha v soustavě slunce (vpravo, nahoru, ke slunci) od středu každé mapy [m]. */
    private static final String SH_V = "uniform vec3 uS1, uS2, uLr, uLu, uLd; varying vec3 vA, vB;" +
            "void shv(vec3 p){ vec3 q = p + uS1; vA = vec3(dot(q, uLr), dot(q, uLu), dot(q, uLd)); q = p + uS2; vB = vec3(dot(q, uLr), dot(q, uLu), dot(q, uLd)); }";
    /** Pixely: sun(n·l) = 0 ve stínu … 1 na slunci, okraj vyhlazený z 9 vzorků. uK: 1/dosah obou map, rozlišení. */
    private static final String SH_F = "uniform sampler2D uD1, uD2; uniform vec4 uK; varying vec3 vA, vB;" +
            "float un(vec2 uv, sampler2D t, float z){ return step(z, dot(texture2D(t, uv), vec4(1.0, 1.0 / 255.0, 1.0 / 65025.0, 1.0 / 16581375.0))); }" +
            "float map(sampler2D t, vec3 p, float k, float res, float bias){ vec2 a = p.xy * k; float ed = max(abs(a.x), abs(a.y)); if (ed > 0.98) return 1.0;" +
            " float z = 0.5 - (p.z + bias) / " + (2 * SD) + "; vec2 q = (a * 0.5 + 0.5) * res, i = floor(q), f = q - i; i = (i + 0.5) / res; float o = 1.0 / res;" +
            " vec2 w0 = 0.5 * (1.0 - f) * (1.0 - f), w2 = 0.5 * f * f, w1 = 1.0 - w0 - w2; vec3 X = vec3(-o, 0.0, o);" +
            " vec3 a0 = vec3(un(i + X.xx, t, z), un(i + X.yx, t, z), un(i + X.zx, t, z)), a1 = vec3(un(i + X.xy, t, z), un(i + X.yy, t, z), un(i + X.zy, t, z)), a2 = vec3(un(i + X.xz, t, z), un(i + X.yz, t, z), un(i + X.zz, t, z)), wx = vec3(w0.x, w1.x, w2.x);" +
            " float s = dot(a0, wx) * w0.y + dot(a1, wx) * w1.y + dot(a2, wx) * w2.y;" +
            " return mix(s, 1.0, smoothstep(0.85, 0.98, ed)); }" +
            "float sun(float nl, float dyn){ float s = 1.0, g = 1.0 + 2.0 * (1.0 - nl); if (uK.x > 0.0) s = map(uD1, vA, uK.x, uK.z, (0.03 + 3.0 / (uK.x * uK.z)) * g); if (uK.y > 0.0 && s > 0.0) s = min(s, map(uD2, vB, uK.y, uK.w, dyn + 3.0 / (uK.y * uK.w) * g)); return s; }" +
            "const vec3 SHC = vec3(0.60, 0.65, 0.75);";
    private static final String VS_D = "uniform vec3 uO, uLr, uLu, uLd; uniform float uR; attribute vec3 aP; attribute vec4 aC; varying float vZ;" +
            "void main(){ vec3 p = aP + uO; vZ = 0.5 - dot(p, uLd) / " + (2 * SD) + "; gl_Position = aC.a < 0.9 ? vec4(2.0, 2.0, 2.0, 1.0) : vec4(dot(p, uLr) * uR, dot(p, uLu) * uR, vZ * 2.0 - 1.0, 1.0); }";
    private static final String FS_D = HP + "varying float vZ; void main(){ vec4 e = fract(clamp(vZ, 0.0, 0.9999) * vec4(1.0, 255.0, 65025.0, 16581375.0)); gl_FragColor = e - vec4(e.yzw, 0.0) / 255.0; }";

    private static final String VS_T =
            "uniform mat4 uM; uniform vec3 uFd; attribute vec3 aP; attribute vec2 aT; varying vec2 vT; varying float vF;" + SH_V +
            "void main(){ shv(aP); vT = aT; vF = clamp((length(aP.xy) - uFd.x) / max(1.0, uFd.y - uFd.x), 0.0, uFd.z); gl_Position = uM * vec4(aP, 1.0); }";
    private static final String FS_T =
            HP + "uniform sampler2D uS; uniform vec3 uFog; varying vec2 vT; varying float vF;" + SH_F +
            "void main(){ vec3 c = texture2D(uS, vT).rgb; if (uK.x + uK.y > 0.0) c *= mix(SHC, vec3(1.0), sun(0.8, 0.05)); gl_FragColor = vec4(mix(c, uFog, vF), 1.0); }";
    // obloha: smer paprsku z pixelu (stejna kamera), nad horizontem prechod, pod horizontem barva zeme (za dosahem dlazdic)
    private static final String VS_S = "attribute vec2 aP; void main(){ gl_Position = vec4(aP, 0.9999, 1.0); }";
    private static final String FS_S =
            "#ifdef GL_FRAGMENT_PRECISION_HIGH\nprecision highp float;\n#else\nprecision mediump float;\n#endif\nuniform vec4 uC; uniform vec4 uR; uniform vec3 uTop; uniform vec3 uHor; uniform vec3 uGnd;" +
            "void main(){ float X = gl_FragCoord.x - uC.x * 0.5, Y = gl_FragCoord.y - uC.y * 0.5 + uC.w;" +
            " float x = X * uR.w + Y * uR.z, y = -X * uR.z + Y * uR.w;" +
            " float dz = y * uR.y + uC.z * uR.x; float l = length(vec3(x, y, uC.z)); float e = dz / l;" +
            " vec3 c = e < 0.0 ? mix(uHor, uGnd, clamp(-e * 40.0, 0.0, 1.0)) : mix(uHor, uTop, clamp(e * 2.2, 0.0, 1.0));" +
            " gl_FragColor = vec4(c, 1.0); }";

    private static final String VS_C =
            "uniform mat4 uM; uniform vec3 uFd; attribute vec3 aP; attribute vec4 aC; varying vec4 vC; varying float vF;" + SH_V +
            "void main(){ shv(aP); vC = aC; vF = clamp((length(aP.xy) - uFd.x) / max(1.0, uFd.y - uFd.x), 0.0, uFd.z); gl_Position = uM * vec4(aP, 1.0); }";
    private static final String FS_C =
            HP + "uniform vec3 uFog; varying vec4 vC; varying float vF;" + SH_F +
            "void main(){ vec3 c = vC.rgb; if (uK.x + uK.y > 0.0 && vC.a > 0.9) c *= mix(SHC, vec3(1.0), sun(0.6, 0.35)); gl_FragColor = vec4(mix(c, uFog, vF), vC.a); }";
    // vrstva nad scénou: čáry, plochy a texty z atlasu, bez hloubky
    private static final String VS_O = "attribute vec2 aP; attribute vec2 aT; attribute vec4 aC; varying vec2 vT; varying vec4 vC; void main(){ vT = aT; vC = aC; gl_Position = vec4(aP, 0.0, 1.0); }";
    private static final String FS_O = HP + "uniform sampler2D uS; varying vec2 vT; varying vec4 vC; void main(){ gl_FragColor = texture2D(uS, vT) * vC; }";
    private int progO, oP, oT, oC, oS; private final int[] ovTex = new int[GlCanvas.PAGES]; private FloatBuffer ob;

    private void overlay(Frame f) {
        for (GlCanvas.Up u; (u = ups.peek()) != null && u.no <= f.no;) {
            ups.poll();
            if (u.gen == glGen && f.ovW > 0) {
                if (ovTex[u.page] == 0) {
                    int[] t = new int[1]; GLES20.glGenTextures(1, t, 0); ovTex[u.page] = t[0]; GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, t[0]);
                    GLES20.glTexImage2D(GLES20.GL_TEXTURE_2D, 0, GLES20.GL_RGBA, f.ovW, f.ovH, 0, GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, null);
                    GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR); GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
                    GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE); GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
                }
                GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, ovTex[u.page]); GLUtils.texSubImage2D(GLES20.GL_TEXTURE_2D, 0, u.x, u.y, u.b);
            }
            u.b.recycle();
        }
        if (f.nov == 0 || f.ovGen != glGen) return;
        ob = buf(ob, f.ov, f.nov * 8);
        GLES20.glDisable(GLES20.GL_DEPTH_TEST); GLES20.glEnable(GLES20.GL_BLEND); GLES20.glBlendFunc(GLES20.GL_ONE, GLES20.GL_ONE_MINUS_SRC_ALPHA);
        GLES20.glUseProgram(progO); GLES20.glUniform1i(oS, 0);
        GLES20.glEnableVertexAttribArray(oP); GLES20.glEnableVertexAttribArray(oT); GLES20.glEnableVertexAttribArray(oC);
        ob.position(0); GLES20.glVertexAttribPointer(oP, 2, GLES20.GL_FLOAT, false, 32, ob);
        ob.position(2); GLES20.glVertexAttribPointer(oT, 2, GLES20.GL_FLOAT, false, 32, ob);
        ob.position(4); GLES20.glVertexAttribPointer(oC, 4, GLES20.GL_FLOAT, false, 32, ob);
        for (int i = 0; i < f.nob; i++) {
            int a = f.obStart[i], n = (i + 1 < f.nob ? f.obStart[i + 1] : f.nov) - a; if (n <= 0 || ovTex[f.obPage[i]] == 0) continue;
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, ovTex[f.obPage[i]]); GLES20.glDrawArrays(GLES20.GL_TRIANGLES, a, n);
        }
        GLES20.glDisableVertexAttribArray(oP); GLES20.glDisableVertexAttribArray(oT); GLES20.glDisableVertexAttribArray(oC);
        GLES20.glDisable(GLES20.GL_BLEND);
    }

    private int progC, cP, cC, cM, cFd, cFog;
    // statické sítě (budovy): posun uO = kotva − kamera
    private static final String VS_ST =
            "uniform mat4 uM; uniform vec3 uFd; uniform vec3 uO; attribute vec3 aP; attribute vec4 aC; varying vec4 vC; varying float vF;" +
            "uniform float uPs; varying vec2 vS; attribute vec2 aU; varying vec2 vU; varying vec3 vP;" + SH_V + " void main(){ vec3 p = aP + uO; shv(p); vC = aC; vU = aU; vP = p; vF = clamp((length(p.xy) - uFd.x) / max(1.0, uFd.y - uFd.x), 0.0, uFd.z); gl_Position = uM * vec4(p, 1.0);" +
            " vS = vec2(aP.x + aP.y * 0.618, aP.z); gl_PointSize = clamp(uPs / max(0.3, length(p)), 1.5, 7.0); }";
    /** Statické sítě: stěny budov (alfa 254) dostanou okna a římsy po patrech – fasáda bez textur, počítaná v grafickém čipu. */
    private static final String FS_ST =
            HP + "uniform vec3 uFog; uniform vec3 uCam; uniform float uT; varying vec4 vC; varying float vF; varying vec2 vS; varying vec2 vU; varying vec3 vP;" + SH_F + "uniform vec3 uLn, uFv, uEnd; uniform float uLit, uCut;" +
            "void main(){ vec3 c = vC.rgb;" +
            "\n#ifndef INSIDE\n vec2 de = (vP.xy - uEnd.xy) / uEnd.z; if (dot(de, de) > 1.0) discard;\n#endif\n" +
            " if (vC.a > 0.988 && vC.a < 0.994) {" +                                              // voda: vlnky a odlesk oblohy podle úhlu pohledu
            "  vec3 w = vP + uCam; float r1 = sin(w.x * 0.9 + w.y * 0.6 + uT * 1.4), r2 = sin(w.x * -0.5 + w.y * 1.3 - uT * 1.9), r3 = sin((w.x + w.y) * 2.7 + uT * 3.1);" +
            "  float rip = r1 * 0.5 + r2 * 0.35 + r3 * 0.15; vec3 v = normalize(vP); float fr = pow(1.0 - min(1.0, abs(v.z) + rip * 0.04), 3.0);" +
            "  c = mix(c * (0.92 + 0.08 * rip), vec3(0.62, 0.74, 0.86), clamp(0.15 + fr * 0.75, 0.0, 0.85)); }" +
            " else if (vC.a > 0.994 && vC.a < 0.998) {" +
            "  if (vU.y < 0.0) c *= 0.72;" +                                                     // sokl
            "  else if (vU.x >= 0.0) { vec3 c0 = c * 0.84; float fl = fract(vU.y), al = fract(vU.x); vec2 cell = floor(vU);" +
            "   float k = fract(sin(cell.x * 12.9898 + cell.y * 78.233) * 43758.5);" +
            "   if (fl > 0.30 && fl < 0.80 && al > 0.24 && al < 0.76) {" +
            "    if (al < 0.28 || al > 0.72 || fl < 0.34 || fl > 0.76) c = mix(c, vec3(0.93, 0.92, 0.88), 0.7);" +   // rám okna
            "    else { c = mix(vec3(0.16, 0.21, 0.27), vec3(0.42, 0.50, 0.58), 0.35 + 0.45 * (fl - 0.34) + 0.2 * k); if (k > 0.94) c = vec3(0.92, 0.82, 0.55); if (abs(al - 0.5) < 0.012) c *= 0.75; } }" +
            "   else if (fl > 0.94) c *= 0.88; else if (fl > 0.26 && fl < 0.30 && al > 0.2 && al < 0.8) c *= 0.85;" +
            "\n#ifdef DV\n c = mix(c, c0, smoothstep(0.12, 0.4, max(fwidth(vU.x), fwidth(vU.y))));\n#endif\n" +        // okna menší než pár pixelů splynou s fasádou (v dálce by zrnila)
            " } }" +   // římsa mezi patry, parapet
            // světlo: normála z tvaru plochy, otočená ke kameře (nezáleží na pořadí vrcholů); odvrácená stěna nebo vržený stín = jen světlo oblohy
            "\n#ifdef INSIDE\n if (vP.z > uCut) discard;\n#endif\n" +
            "\n#ifdef DV\n if (uLit > -0.5) { vec3 n = cross(dFdx(vP), dFdy(vP)); float l = length(n); n = l > 0.0 ? n / l : vec3(0.0, 0.0, 1.0); if (dot(n, vP) > 0.0) n = -n; float nl = dot(n, uLn);" +
            "\n#ifdef INSIDE\n c *= min(1.12, 0.5 + 0.3 * abs(nl) + 0.28 * abs(dot(n, uFv)));" +
            "\n#else\n float s = nl > 0.02 ? (uK.x + uK.y > 0.0 ? sun(nl, 0.05) : 1.0) : 0.0;" +
            " if (uLit > 0.5) c *= vec3(0.50, 0.53, 0.60) + 0.10 * abs(n.z) + 0.05 * abs(n.x) + s * max(nl, 0.0) * vec3(0.56, 0.52, 0.44);" +
            " else if (uK.x + uK.y > 0.0) c *= nl > 0.02 ? mix(SHC, vec3(1.0), s) : vec3(0.90, 0.92, 0.96); \n#endif\n }\n#endif\n" +
            " gl_FragColor = vec4(mix(c, uFog, vF), 1.0); }";
    private int stU = -1, upBytes, stCam = -1, stT = -1;
    private int progSt, stP, stC, stM, stFd, stFog, stO, stPs; private volatile int glGen;
    private final java.util.ArrayList<Static> statics = new java.util.ArrayList<Static>();
    private long frameNo;
    public volatile int staticVerts, staticMeshes;
    private FloatBuffer cb, rb, nb;
    private int progT, progS, aP, aT, uM, uS, uFog, uFd, sP, sC, sR, sTop, sHor, sGnd;
    private FloatBuffer vb, quad;
    private final ShortBuffer[] idx = new ShortBuffer[33];
    private final int[] idxN = new int[33];
    private final LinkedHashMap<Bitmap, int[]> tex = new LinkedHashMap<Bitmap, int[]>(256, 0.75f, true);
    private static final int TEX_MAX = 320, UPLOAD_MAX = 48;

    /** Umí grafika počítat normálu v pixelu (pak se model domu stínuje a krájí v ní)? Známé po prvním spuštění 3D. */
    public static volatile boolean deriv;
    /** Stíny: 2 = budovy i pohyblivé věci, 1 = jen budovy, 0 = vypnuto (slabá grafika). */
    public static volatile int shadows = 2;
    private static final double SAZ = Math.toRadians(150), SEL = Math.toRadians(50);     // stejné světlo jako SimBase.LIGHT_AZ, LIGHT_EL
    private static final float[] LD = { (float) (Math.cos(SEL) * Math.sin(SAZ)), (float) (Math.cos(SEL) * Math.cos(SAZ)), (float) Math.sin(SEL) },
            LR = { (float) Math.cos(SAZ), (float) -Math.sin(SAZ), 0 }, LU = { LR[1] * LD[2] - LR[2] * LD[1], LR[2] * LD[0] - LR[0] * LD[2], LR[0] * LD[1] - LR[1] * LD[0] };
    /** Umístění uniforem stínů v jednom programu. */
    private static final class Sh {
        final int s1, s2, lr, lu, ld, d1, d2, k;
        Sh(int p) { s1 = u(p, "uS1"); s2 = u(p, "uS2"); lr = u(p, "uLr"); lu = u(p, "uLu"); ld = u(p, "uLd"); d1 = u(p, "uD1"); d2 = u(p, "uD2"); k = u(p, "uK"); }
        static int u(int p, String n) { return GLES20.glGetUniformLocation(p, n); }
    }
    private Sh shT, shC, shS;
    private int progD, dP, dC, dO, dR, progIn, inP, inC, inM, inFd, inFog, inO, inCut, inLn, inFv, inLit, stLn, stEnd, stLit, vw, vh;
    private static final class SMap { int fbo, tex, rb, res; double e, n, u; float r; boolean ok; }
    private SMap m1, m2; private long m1sig; private boolean cbReady;

    private SMap map(int res) {
        SMap m = new SMap(); m.res = res; int[] a = new int[1];
        GLES20.glGenTextures(1, a, 0); m.tex = a[0]; GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, m.tex);
        GLES20.glTexImage2D(GLES20.GL_TEXTURE_2D, 0, GLES20.GL_RGBA, res, res, 0, GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, null);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_NEAREST); GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_NEAREST);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE); GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
        GLES20.glGenRenderbuffers(1, a, 0); m.rb = a[0]; GLES20.glBindRenderbuffer(GLES20.GL_RENDERBUFFER, m.rb); GLES20.glRenderbufferStorage(GLES20.GL_RENDERBUFFER, GLES20.GL_DEPTH_COMPONENT16, res, res);
        GLES20.glGenFramebuffers(1, a, 0); m.fbo = a[0]; GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, m.fbo);
        GLES20.glFramebufferTexture2D(GLES20.GL_FRAMEBUFFER, GLES20.GL_COLOR_ATTACHMENT0, GLES20.GL_TEXTURE_2D, m.tex, 0);
        GLES20.glFramebufferRenderbuffer(GLES20.GL_FRAMEBUFFER, GLES20.GL_DEPTH_ATTACHMENT, GLES20.GL_RENDERBUFFER, m.rb);
        boolean ok = GLES20.glCheckFramebufferStatus(GLES20.GL_FRAMEBUFFER) == GLES20.GL_FRAMEBUFFER_COMPLETE; GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
        return ok ? m : null;
    }
    /** Připravit kreslení do mapy; střed a dosah v m. */
    private void mapBegin(SMap m, double e, double n, double u, float r) {
        m.e = e; m.n = n; m.u = u; m.r = r; m.ok = true;
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, m.fbo); GLES20.glViewport(0, 0, m.res, m.res);
        GLES20.glClearColor(1, 1, 1, 1); GLES20.glDepthMask(true); GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        GLES20.glEnable(GLES20.GL_DEPTH_TEST); GLES20.glDepthFunc(GLES20.GL_LEQUAL); GLES20.glDisable(GLES20.GL_BLEND); GLES20.glDisable(GLES20.GL_CULL_FACE);
        GLES20.glUseProgram(progD); GLES20.glUniform3fv(Sh.u(progD, "uLr"), 1, LR, 0); GLES20.glUniform3fv(Sh.u(progD, "uLu"), 1, LU, 0); GLES20.glUniform3fv(Sh.u(progD, "uLd"), 1, LD, 0); GLES20.glUniform1f(dR, 1 / r);
        GLES20.glEnableVertexAttribArray(dP); GLES20.glEnableVertexAttribArray(dC);
    }
    private void mapEnd() { GLES20.glDisableVertexAttribArray(dP); GLES20.glDisableVertexAttribArray(dC); GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0); GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0); GLES20.glViewport(0, 0, vw, vh); }
    private static boolean casts(Static s) { return !s.dead && s.vbo != 0 && s.offset == 0 && s.pointM <= 0; }
    private void cast(Frame f, Static s, float x, float y, float z, SMap m) {
        if (!casts(s) || s.gen != glGen) return;
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, s.vbo); GLES20.glVertexAttribPointer(dP, 3, GLES20.GL_FLOAT, false, s.stride, 0); GLES20.glVertexAttribPointer(dC, 4, GLES20.GL_UNSIGNED_BYTE, true, s.stride, 12);
        GLES20.glUniform3f(dO, (float) (x + f.oe - m.e), (float) (y + f.on - m.n), (float) (z + f.ou - m.u)); GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, s.n);
    }
    /** Stínové mapy pro tento snímek. Budovy stojí, takže jejich mapa vydrží, dokud se stroj neposune o čtvrtinu dosahu nebo nepřibude síť. */
    private void shadowMaps(Frame f) {
        cbReady = false; if (m1 == null || shadows == 0 || !f.foc) { if (m1 != null) m1.ok = false; if (m2 != null) m2.ok = false; return; }
        float r = f.fh < 15 ? 60 : f.fh < 50 ? 110 : f.fh < 130 ? 200 : 320; long sig = glGen; int big = 0;
        for (int i = 0; i < f.nst; i++) if (casts(f.st[i])) { sig = sig * 31 + System.identityHashCode(f.st[i]); big++; }
        for (int i = 0; i < f.nin; i++) if (casts(f.in[i])) { sig = sig * 31 + System.identityHashCode(f.in[i]); big++; }
        if (!m1.ok || sig != m1sig || r != m1.r || Math.hypot(f.fe - m1.e, f.fn - m1.n) > r * 0.25 || Math.abs(f.fu - m1.u) > 60) {
            mapBegin(m1, f.fe, f.fn, f.fu, r); m1sig = sig;
            for (int i = 0; i < f.nst; i++) cast(f, f.st[i], f.sto[i * 3], f.sto[i * 3 + 1], f.sto[i * 3 + 2], m1);
            for (int i = 0; i < f.nin; i++) cast(f, f.in[i], f.ino[i * 4], f.ino[i * 4 + 1], f.ino[i * 4 + 2], m1);
            mapEnd(); m1draws++;
        }
        if (m2 == null || shadows < 2 || f.ncv == 0) { if (m2 != null) m2.ok = false; return; }
        cb = buf(cb, f.cv, f.ncv * 7); cbReady = true;
        mapBegin(m2, f.fe, f.fn, f.fu, f.fh < 25 ? 35 : 70);
        GLES20.glUniform3f(dO, (float) (f.oe - m2.e), (float) (f.on - m2.n), (float) (f.ou - m2.u));
        cb.position(0); GLES20.glVertexAttribPointer(dP, 3, GLES20.GL_FLOAT, false, 28, cb); cb.position(3); GLES20.glVertexAttribPointer(dC, 4, GLES20.GL_FLOAT, false, 28, cb);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, f.ncv); mapEnd();
    }
    public volatile int m1draws;
    /** Uniformy stínů pro právě zvolený program. */
    private void shSet(Sh h, Frame f) {
        boolean a = m1 != null && m1.ok, b = m2 != null && m2.ok;
        GLES20.glUniform4f(h.k, a ? 1 / m1.r : 0, b ? 1 / m2.r : 0, m1 == null ? 1 : m1.res, m2 == null ? 1 : m2.res); GLES20.glUniform1i(h.d1, 1); GLES20.glUniform1i(h.d2, 2);
        GLES20.glUniform3fv(h.lr, 1, LR, 0); GLES20.glUniform3fv(h.lu, 1, LU, 0); GLES20.glUniform3fv(h.ld, 1, LD, 0);
        if (a) GLES20.glUniform3f(h.s1, (float) (f.oe - m1.e), (float) (f.on - m1.n), (float) (f.ou - m1.u));
        if (b) GLES20.glUniform3f(h.s2, (float) (f.oe - m2.e), (float) (f.on - m2.n), (float) (f.ou - m2.u));
    }
    private long perfAt, perfLast; private int perfN, perfStop; private float perfWas;
    /** Slabý telefon: když snímky trvají přes 60 ms, ubrat stíny; když to nepomohlo, vrátit je a dál neměřit. */
    private void perf() {
        long now = android.os.SystemClock.uptimeMillis(); long gap = now - perfLast; perfLast = now; if (perfAt == 0 || gap > 700) { perfAt = now; perfN = 0; return; }
        if (perfStop > 0 || ++perfN < 90) return; float ms = (now - perfAt) / (float) perfN; perfAt = now; perfN = 0;
        if (perfWas > 0) { if (ms > perfWas * 0.88f) { shadows = Math.min(2, shadows + 1); perfStop = 1; return; } perfWas = 0; }
        if (ms > 60 && shadows > 0) { perfWas = ms; shadows--; }
    }

    public void onSurfaceCreated(GL10 unused, EGLConfig cfg) {
        shown = 0; tex.clear();                                                      // novy kontext: stare textury neplati
        glGen++; statics.clear();                                         // i VBO statických sítí
        try {
            progT = prog(VS_T, FS_T); progS = prog(VS_S, FS_S);
            aP = GLES20.glGetAttribLocation(progT, "aP"); aT = GLES20.glGetAttribLocation(progT, "aT");
            uM = GLES20.glGetUniformLocation(progT, "uM"); uS = GLES20.glGetUniformLocation(progT, "uS");
            uFog = GLES20.glGetUniformLocation(progT, "uFog"); uFd = GLES20.glGetUniformLocation(progT, "uFd");
            sP = GLES20.glGetAttribLocation(progS, "aP"); sC = GLES20.glGetUniformLocation(progS, "uC"); sR = GLES20.glGetUniformLocation(progS, "uR");
            sTop = GLES20.glGetUniformLocation(progS, "uTop"); sHor = GLES20.glGetUniformLocation(progS, "uHor"); sGnd = GLES20.glGetUniformLocation(progS, "uGnd");
            quad = fb(new float[] { -1, -1, 1, -1, -1, 1, 1, 1 });
            progC = prog(VS_C, FS_C);
            progO = prog(VS_O, FS_O); java.util.Arrays.fill(ovTex, 0);
            oP = GLES20.glGetAttribLocation(progO, "aP"); oT = GLES20.glGetAttribLocation(progO, "aT"); oC = GLES20.glGetAttribLocation(progO, "aC"); oS = GLES20.glGetUniformLocation(progO, "uS");
            cP = GLES20.glGetAttribLocation(progC, "aP"); cC = GLES20.glGetAttribLocation(progC, "aC");
            cM = GLES20.glGetUniformLocation(progC, "uM"); cFd = GLES20.glGetUniformLocation(progC, "uFd"); cFog = GLES20.glGetUniformLocation(progC, "uFog");
            String ex = GLES20.glGetString(GLES20.GL_EXTENSIONS), dv = ""; if (ex != null && ex.contains("OES_standard_derivatives")) dv = "#extension GL_OES_standard_derivatives : enable\n#define DV 1\n";
            try { progSt = prog(VS_ST, dv + FS_ST); progIn = prog(VS_ST, dv + "#define INSIDE 1\n" + FS_ST); } catch (RuntimeException e) { dv = ""; progSt = prog(VS_ST, FS_ST); progIn = 0; }
            deriv = dv.length() > 0; shT = new Sh(progT); shC = new Sh(progC); shS = new Sh(progSt); stLn = Sh.u(progSt, "uLn"); stEnd = Sh.u(progSt, "uEnd"); stLit = Sh.u(progSt, "uLit");
            if (progIn != 0) { inP = GLES20.glGetAttribLocation(progIn, "aP"); inC = GLES20.glGetAttribLocation(progIn, "aC"); inM = Sh.u(progIn, "uM"); inFd = Sh.u(progIn, "uFd"); inFog = Sh.u(progIn, "uFog"); inO = Sh.u(progIn, "uO"); inCut = Sh.u(progIn, "uCut"); inLn = Sh.u(progIn, "uLn"); inFv = Sh.u(progIn, "uFv"); inLit = Sh.u(progIn, "uLit"); }
            m1 = m2 = null;
            try {
                int[] pr = new int[3]; GLES20.glGetShaderPrecisionFormat(GLES20.GL_FRAGMENT_SHADER, GLES20.GL_HIGH_FLOAT, new int[2], 0, pr, 0); int[] mx = new int[1]; GLES20.glGetIntegerv(GLES20.GL_MAX_TEXTURE_SIZE, mx, 0); int[] un = new int[1]; GLES20.glGetIntegerv(GLES20.GL_MAX_TEXTURE_IMAGE_UNITS, un, 0);
                if (deriv && pr[0] >= 16 && un[0] >= 3) { progD = prog(VS_D, FS_D); dP = GLES20.glGetAttribLocation(progD, "aP"); dC = GLES20.glGetAttribLocation(progD, "aC"); dO = Sh.u(progD, "uO"); dR = Sh.u(progD, "uR"); m1 = map(mx[0] >= 4096 ? 2048 : 1024); m2 = m1 == null ? null : map(1024); }
            } catch (Throwable t) { m1 = m2 = null; }                       // bez stínů, kreslí se dál
            stP = GLES20.glGetAttribLocation(progSt, "aP"); stC = GLES20.glGetAttribLocation(progSt, "aC"); stU = GLES20.glGetAttribLocation(progSt, "aU");
            stM = GLES20.glGetUniformLocation(progSt, "uM"); stFd = GLES20.glGetUniformLocation(progSt, "uFd"); stFog = GLES20.glGetUniformLocation(progSt, "uFog"); stO = GLES20.glGetUniformLocation(progSt, "uO"); stPs = GLES20.glGetUniformLocation(progSt, "uPs"); stCam = GLES20.glGetUniformLocation(progSt, "uCam"); stT = GLES20.glGetUniformLocation(progSt, "uT");
            error = null;
        } catch (Throwable t) { error = String.valueOf(t.getMessage()); }
    }

    public void onSurfaceChanged(GL10 unused, int w, int h) { vw = w; vh = h; GLES20.glViewport(0, 0, w, h); }

    public void onDrawFrame(GL10 unused) {
        Frame f;
        synchronized (lock) {
            if (pending != null) { last = pending; pending = null; }
            f = last; drawing = f;
        }
        try {
            if (f != null && error == null) { perf(); shadowMaps(f); shadowBind(); }
            GLES20.glClearColor(0.48f, 0.54f, 0.45f, 1);
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
            if (f == null || error != null) return;
            sky(f);
            terrain(f); shown++;
            statics(f);
            colored(f);
            overlay(f);
        } catch (Throwable t) { error = t.getClass().getSimpleName() + ": " + t.getMessage(); }
        finally { synchronized (lock) { drawing = null; } }
    }

    private static final float[] TOP = { 0x2C / 255f, 0x6C / 255f, 0xB0 / 255f }, HOR = { 0x9C / 255f, 0xC4 / 255f, 0xE4 / 255f }, GND = { 0x7A / 255f, 0x8A / 255f, 0x74 / 255f };

    private void shadowBind() {
        if (m1 != null) { GLES20.glActiveTexture(GLES20.GL_TEXTURE1); GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, m1.tex); }
        if (m2 != null) { GLES20.glActiveTexture(GLES20.GL_TEXTURE2); GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, m2.tex); }
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
    }

    private void sky(Frame f) {
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glUseProgram(progS);
        GLES20.glUniform4f(sC, f.W, f.H, f.F, f.shiftY);
        GLES20.glUniform4f(sR, f.sP, f.cP, f.sR, f.cR);
        GLES20.glUniform3fv(sTop, 1, f.top, 0); GLES20.glUniform3fv(sHor, 1, f.hor, 0); GLES20.glUniform3fv(sGnd, 1, f.gnd, 0);
        quad.position(0);
        GLES20.glEnableVertexAttribArray(sP);
        GLES20.glVertexAttribPointer(sP, 2, GLES20.GL_FLOAT, false, 0, quad);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
        GLES20.glDisableVertexAttribArray(sP);
    }

    private void terrain(Frame f) {
        if (f.nt == 0) return;
        int floats = f.nv * 5;
        if (vb == null || vb.capacity() < floats) vb = ByteBuffer.allocateDirect(Math.max(floats, 4096) * 2 * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
        vb.clear(); vb.put(f.v, 0, floats);
        GLES20.glEnable(GLES20.GL_DEPTH_TEST);
        GLES20.glDepthFunc(GLES20.GL_LEQUAL);
        GLES20.glDisable(GLES20.GL_CULL_FACE);
        GLES20.glUseProgram(progT);
        GLES20.glUniformMatrix4fv(uM, 1, false, f.mat, 0);
        GLES20.glUniform1i(uS, 0); shSet(shT, f);
        GLES20.glUniform3fv(uFog, 1, f.hor, 0);
        GLES20.glUniform3f(uFd, f.fog0, f.fog1, f.fogMax);
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
        GLES20.glEnableVertexAttribArray(aP); GLES20.glEnableVertexAttribArray(aT);
        int up = 0;
        for (int i = 0; i < f.nt; i++) {
            Bitmap b = f.bmp[i];
            int[] t = tex.get(b);
            if (t == null) {
                if (up >= UPLOAD_MAX || b == null || b.isRecycled()) continue;     // dalsi snimek (bez zaseknuti)
                t = upload(b); up++;
                if (t == null) continue;
            }
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, t[0]);
            int m = f.mm[i];
            ShortBuffer ib = indices(m);
            vb.position(f.start[i] * 5);
            GLES20.glVertexAttribPointer(aP, 3, GLES20.GL_FLOAT, false, 20, vb);
            vb.position(f.start[i] * 5 + 3);
            GLES20.glVertexAttribPointer(aT, 2, GLES20.GL_FLOAT, false, 20, vb);
            GLES20.glDrawElements(GLES20.GL_TRIANGLES, idxN[m], GLES20.GL_UNSIGNED_SHORT, ib);
        }
        GLES20.glDisableVertexAttribArray(aP); GLES20.glDisableVertexAttribArray(aT);
        uploads = up; texCount = tex.size();
        if (up >= UPLOAD_MAX) requestRender();
        // stare textury pryc (LRU)
        final int max = Math.max(TEX_MAX, f.nt + 16);                    // co je v obraze, zustava (jinak by se nahravalo kazdy snimek znovu)
        if (tex.size() > max) {
            Iterator<Map.Entry<Bitmap, int[]>> it = tex.entrySet().iterator();
            int[] del = new int[tex.size() - max]; int k = 0;
            while (it.hasNext() && k < del.length) { del[k++] = it.next().getValue()[0]; it.remove(); }
            GLES20.glDeleteTextures(k, del, 0);
        }
    }

    /** Statické sítě (budovy po dlaždicích) z VBO: nahrání jen poprvé, pak jen posun; nepoužívané se uvolní. */
    private void statics(Frame f) {
        frameNo++; upBytes = 0;
        if (f.nst > 0) {
            GLES20.glEnable(GLES20.GL_DEPTH_TEST);
            GLES20.glDepthFunc(GLES20.GL_LEQUAL);
            GLES20.glDisable(GLES20.GL_BLEND);
            GLES20.glUseProgram(progSt);
            GLES20.glUniformMatrix4fv(stM, 1, false, f.mat, 0);
            GLES20.glUniform3f(stFd, f.fog0, f.fog1, f.fogMax);
            GLES20.glUniform3f(stEnd, (float) (f.endE - f.oe), (float) (f.endN - f.on), (float) f.endR); GLES20.glUniform3fv(stFog, 1, f.hor, 0); shSet(shS, f); if (stLn >= 0) GLES20.glUniform3fv(stLn, 1, LD, 0);
            if (stCam >= 0) GLES20.glUniform3f(stCam, (float) (f.oe % 2000.0), (float) (f.on % 2000.0), 0f);
            if (stT >= 0) GLES20.glUniform1f(stT, (android.os.SystemClock.uptimeMillis() % 600000L) / 1000f);
            GLES20.glEnableVertexAttribArray(stP); GLES20.glEnableVertexAttribArray(stC);
            int verts = 0;
            for (int i = 0; i < f.nst; i++) {
                Static s = f.st[i];
                if (s.dead) continue;
                if (s.gen != glGen || s.vbo == 0) {
                    if (s.data == null) { s.lost = true; continue; }                  // kopie uvolněná, grafika ji ztratila → majitel postaví znovu
                    if (upBytes > UP_FRAME) continue;                                  // nahrát jindy (bez záseku), teď nekreslit
                    upload(s);
                }
                s.used = frameNo;
                GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, s.vbo);
                GLES20.glVertexAttribPointer(stP, 3, GLES20.GL_FLOAT, false, s.stride, 0);
                GLES20.glVertexAttribPointer(stC, 4, GLES20.GL_UNSIGNED_BYTE, true, s.stride, 12);
                if (stU >= 0) { if (s.stride == 24) { GLES20.glEnableVertexAttribArray(stU); GLES20.glVertexAttribPointer(stU, 2, GLES20.GL_FLOAT, false, 24, 16); } else { GLES20.glDisableVertexAttribArray(stU); GLES20.glVertexAttrib2f(stU, -1f, -1f); } }
                GLES20.glUniform3f(stO, f.sto[i * 3], f.sto[i * 3 + 1], f.sto[i * 3 + 2]);
                if (stLit >= 0) GLES20.glUniform1f(stLit, s.pointM > 0 ? -1 : s.raw ? 1 : 0);
                if (s.pointM > 0) { GLES20.glUniform1f(stPs, s.pointM * f.F); GLES20.glDrawArrays(GLES20.GL_POINTS, 0, s.n); }
                else if (s.offset > 0) {
                    GLES20.glEnable(GLES20.GL_POLYGON_OFFSET_FILL); GLES20.glPolygonOffset(-1.5f * s.offset, -6f * s.offset);
                    GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, s.n);
                    GLES20.glDisable(GLES20.GL_POLYGON_OFFSET_FILL);
                }
                else GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, s.n);
                verts += s.n;
            }
            GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0);
            GLES20.glDisableVertexAttribArray(stP); GLES20.glDisableVertexAttribArray(stC); if (stU >= 0) GLES20.glDisableVertexAttribArray(stU);
            staticVerts = verts;
        }
        for (int i = 0; i < f.nup; i++) {                                           // připravované sítě: nahrát po kouscích
            Static s = f.up[i];
            if (s.dead || s.gen == glGen && s.vbo != 0) { if (!s.dead) s.used = frameNo; continue; }
            if (upBytes > UP_FRAME) break;
            if (s.data == null) { s.lost = true; continue; }
            upload(s); s.used = frameNo;
        }
        for (int i = 0; i < f.nin; i++) { Static s = f.in[i]; if (s.dead) continue; if (s.gen != glGen || s.vbo == 0) { if (s.data == null) { s.lost = true; continue; } upload(s); } s.used = frameNo; }
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0);
        // uvolnit VBO zrušených nebo dlouho nepoužitých sítí (~10 s)
        for (int i = statics.size() - 1; i >= 0; i--) {
            Static s = statics.get(i);
            if (s.dead || frameNo - s.used > 600) {
                if (s.vbo != 0 && s.gen == glGen) GLES20.glDeleteBuffers(1, new int[] { s.vbo }, 0);
                s.vbo = 0; s.gen = -1; statics.remove(i);
            }
        }
        staticMeshes = statics.size();
    }

    static final int UP_FRAME = 1500000;                                            // ~1,5 MB do grafické paměti za snímek
    private void upload(Static s) {
        int[] b = new int[1]; GLES20.glGenBuffers(1, b, 0); s.vbo = b[0]; s.gen = glGen;
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, s.vbo);
        s.data.position(0);
        GLES20.glBufferData(GLES20.GL_ARRAY_BUFFER, s.n * s.stride, s.data, GLES20.GL_STATIC_DRAW);
        if (s.dropData) s.data = null;                                              // v paměti aplikace už nepotřebná
        if (!statics.contains(s)) statics.add(s);
        upBytes += s.n * s.stride;
    }

    /** Silnice (s posunem hloubky, at neprobliknou terenem) a barevne trojuhelniky sceny (pruhledne az nakonec – poradi z UI). */
    private void colored(Frame f) {
        if (f.ncv == 0 && f.nrv == 0 && f.ncn == 0 && f.nin == 0) return;
        GLES20.glEnable(GLES20.GL_DEPTH_TEST);
        GLES20.glDepthFunc(GLES20.GL_LEQUAL);
        GLES20.glEnable(GLES20.GL_BLEND);
        GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
        GLES20.glUseProgram(progC);
        GLES20.glUniformMatrix4fv(cM, 1, false, f.mat, 0);
        GLES20.glUniform3f(cFd, f.fog0, f.fog1, f.fogMax);
        GLES20.glUniform3fv(cFog, 1, f.hor, 0); shSet(shC, f);
        GLES20.glEnableVertexAttribArray(cP); GLES20.glEnableVertexAttribArray(cC);
        if (f.nrv > 0) {
            rb = buf(rb, f.rv, f.nrv * 7);
            GLES20.glEnable(GLES20.GL_POLYGON_OFFSET_FILL);
            GLES20.glPolygonOffset(-4f, -16f);
            draw(rb, f.nrv);
            GLES20.glDisable(GLES20.GL_POLYGON_OFFSET_FILL);
        }
        if (f.ncv > 0) { if (!cbReady) cb = buf(cb, f.cv, f.ncv * 7); draw(cb, f.ncv); }
        if (f.ncn > 0 || f.nin > 0) GLES20.glClear(GLES20.GL_DEPTH_BUFFER_BIT);    // interier: vlastni hloubka (teren ho neprekryje)
        if (f.nin > 0) { inside(f); GLES20.glUseProgram(progC); GLES20.glEnableVertexAttribArray(cP); GLES20.glEnableVertexAttribArray(cC); }
        if (f.ncn > 0) {
            GLES20.glUniform4f(shC.k, 0, 0, 1, 1);
            nb = buf(nb, f.cn, f.ncn * 7); draw(nb, f.ncn);
        }
        GLES20.glDisableVertexAttribArray(cP); GLES20.glDisableVertexAttribArray(cC);
        GLES20.glDisable(GLES20.GL_BLEND);
    }

    /** Dům zevnitř nebo v řezu: jedna síť v grafické paměti, stínování i řez patrem počítá čip. */
    private void inside(Frame f) {
        GLES20.glDisableVertexAttribArray(cP); GLES20.glDisableVertexAttribArray(cC); GLES20.glDisable(GLES20.GL_BLEND);
        GLES20.glUseProgram(progIn); GLES20.glUniformMatrix4fv(inM, 1, false, f.mat, 0); GLES20.glUniform3f(inFd, f.fog0, f.fog1, f.fogMax); GLES20.glUniform3fv(inFog, 1, f.hor, 0);
        if (inLn >= 0) GLES20.glUniform3fv(inLn, 1, LD, 0); if (inFv >= 0) GLES20.glUniform3f(inFv, f.mat[3], f.mat[7], f.mat[11]); if (inLit >= 0) GLES20.glUniform1f(inLit, 1);
        GLES20.glEnableVertexAttribArray(inP); GLES20.glEnableVertexAttribArray(inC);
        for (int i = 0; i < f.nin; i++) { Static s = f.in[i]; if (s.dead || s.vbo == 0) continue;
            GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, s.vbo); GLES20.glVertexAttribPointer(inP, 3, GLES20.GL_FLOAT, false, s.stride, 0); GLES20.glVertexAttribPointer(inC, 4, GLES20.GL_UNSIGNED_BYTE, true, s.stride, 12);
            GLES20.glUniform3f(inO, f.ino[i * 4], f.ino[i * 4 + 1], f.ino[i * 4 + 2]); GLES20.glUniform1f(inCut, f.ino[i * 4 + 3]); GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, s.n); }
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0); GLES20.glDisableVertexAttribArray(inP); GLES20.glDisableVertexAttribArray(inC); GLES20.glEnable(GLES20.GL_BLEND);
    }

    private void draw(FloatBuffer b, int n) {
        b.position(0); GLES20.glVertexAttribPointer(cP, 3, GLES20.GL_FLOAT, false, 28, b);
        b.position(3); GLES20.glVertexAttribPointer(cC, 4, GLES20.GL_FLOAT, false, 28, b);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, n);
    }

    private static FloatBuffer buf(FloatBuffer b, float[] a, int n) {
        if (b == null || b.capacity() < n) b = ByteBuffer.allocateDirect(Math.max(n, 8192) * 2 * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
        b.clear(); b.put(a, 0, n); b.position(0);
        return b;
    }

    private int[] upload(Bitmap b) {
        try {
            int[] t = new int[1];
            GLES20.glGenTextures(1, t, 0);
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, t[0]);
            GLUtils.texImage2D(GLES20.GL_TEXTURE_2D, 0, b, 0);
            int w = b.getWidth(), h = b.getHeight();
            boolean pot = (w & (w - 1)) == 0 && (h & (h - 1)) == 0;
            if (pot) GLES20.glGenerateMipmap(GLES20.GL_TEXTURE_2D);
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, pot ? GLES20.GL_LINEAR_MIPMAP_LINEAR : GLES20.GL_LINEAR);
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
            GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
            tex.put(b, t);
            return t;
        } catch (Throwable e) { return null; }                         // bitmapa mezitim uvolnena
    }

    /** Indexy mrizky (m+1)x(m+1), dva trojuhelniky na ctverec. */
    private ShortBuffer indices(int m) {
        if (idx[m] != null) return idx[m];
        short[] a = new short[m * m * 6 + 24 * m]; int k = 0;
        for (int j = 0; j < m; j++) for (int i = 0; i < m; i++) {
            int p = j * (m + 1) + i, q = p + 1, r = p + m + 1, s = r + 1;
            a[k++] = (short) p; a[k++] = (short) q; a[k++] = (short) r; a[k++] = (short) q; a[k++] = (short) s; a[k++] = (short) r;
        }
        for (int i = 0, g = (m + 1) * (m + 1); i < 4 * m; i++) {
            int j = (i + 1) % (4 * m), p = Frame.rim(i, m), q = Frame.rim(j, m), r = g + i, s = g + j;
            a[k++] = (short) p; a[k++] = (short) q; a[k++] = (short) r; a[k++] = (short) q; a[k++] = (short) s; a[k++] = (short) r;
        }
        ShortBuffer sb = ByteBuffer.allocateDirect(a.length * 2).order(ByteOrder.nativeOrder()).asShortBuffer();
        sb.put(a).position(0);
        idx[m] = sb; idxN[m] = a.length;
        return sb;
    }

    private static FloatBuffer fb(float[] a) {
        FloatBuffer b = ByteBuffer.allocateDirect(a.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
        b.put(a).position(0);
        return b;
    }

    private static int shader(int type, String src) {
        int s = GLES20.glCreateShader(type);
        GLES20.glShaderSource(s, src);
        GLES20.glCompileShader(s);
        int[] ok = new int[1];
        GLES20.glGetShaderiv(s, GLES20.GL_COMPILE_STATUS, ok, 0);
        if (ok[0] == 0) { String l = GLES20.glGetShaderInfoLog(s); GLES20.glDeleteShader(s); throw new RuntimeException("shader: " + l); }
        return s;
    }

    private static int prog(String vs, String fs) {
        int p = GLES20.glCreateProgram();
        GLES20.glAttachShader(p, shader(GLES20.GL_VERTEX_SHADER, vs));
        GLES20.glAttachShader(p, shader(GLES20.GL_FRAGMENT_SHADER, fs));
        GLES20.glLinkProgram(p);
        int[] ok = new int[1];
        GLES20.glGetProgramiv(p, GLES20.GL_LINK_STATUS, ok, 0);
        if (ok[0] == 0) throw new RuntimeException("program: " + GLES20.glGetProgramInfoLog(p));
        return p;
    }

    /** Umi telefon OpenGL ES 2? */
    public static boolean supported(Context c) {
        try {
            android.app.ActivityManager am = (android.app.ActivityManager) c.getSystemService(Context.ACTIVITY_SERVICE);
            return am.getDeviceConfigurationInfo().reqGlEsVersion >= 0x20000;
        } catch (Throwable t) { return false; }
    }
}
