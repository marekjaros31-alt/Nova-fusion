package cz.maros.phonemodule.operator;

import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Typeface;

import java.util.HashMap;
import java.util.Iterator;

/**
 * Plátno pro věci připoutané ke světu (názvy měst a ulic, značky, trasa, ploty, cíle): volání Canvas převede na trojúhelníky
 * v obrazovkových pixelech a přidá je do snímku {@link GlTerrain.Frame}. Grafický čip je tak nakreslí ve STEJNÉM snímku jako
 * terén. Dřív ležely na samostatném plátně nad GL plochou a systém obě vrstvy zobrazoval nezávisle – při otáčení se rozjížděly.
 *
 * Texty se kreslí jednou do bitmapy a drží v atlasu v grafické paměti (3 stránky dokola). Pořadí kreslení zůstává.
 * Barvy jsou přednásobené průhledností. Umí jen to, co simulace používá (čáry, cesty, kruhy, obdélníky, text, otočení).
 */
public final class GlCanvas extends Canvas {
    static final int PAGES = 3, MIGRATE = 12;
    final int pw, ph; final float pad;
    private GlTerrain.Frame f; private GlTerrain gl; private int gen = -1, W, H; private long frameNo;

    public GlCanvas(float density) { pw = density >= 1.5f ? 2048 : 1024; ph = 1024; pad = (float) Math.ceil(5 * density); }

    /** Nový snímek. */
    GlCanvas begin(GlTerrain g, GlTerrain.Frame fr, int w, int h) {
        f = fr; gl = g; W = w; H = h; frameNo++; migr = 0;
        a = d = 1; b = c = tx = ty = 0; sp = 0;
        if (gen != g.ctx()) { gen = g.ctx(); map.clear(); cur = -1; for (int i = 0; i < PAGES; i++) used[i] = 0; page(0); }     // nový grafický kontext: atlas znovu
        f.ovGen = gen; f.ovW = pw; f.ovH = ph;
        return this;
    }

    // ---- poloha (otočení popisků ulic, úlomky)
    private float a = 1, b, c, d = 1, tx, ty; private float[] stk = new float[48]; private int sp;
    @Override public int save() {
        if (stk.length < sp + 6) stk = java.util.Arrays.copyOf(stk, stk.length * 2);
        stk[sp++] = a; stk[sp++] = b; stk[sp++] = c; stk[sp++] = d; stk[sp++] = tx; stk[sp++] = ty; return sp / 6;
    }
    @Override public void restore() { if (sp < 6) return; ty = stk[--sp]; tx = stk[--sp]; d = stk[--sp]; c = stk[--sp]; b = stk[--sp]; a = stk[--sp]; }
    @Override public void translate(float x, float y) { tx += a * x + c * y; ty += b * x + d * y; }
    @Override public void rotate(float deg) {
        float s = (float) Math.sin(Math.toRadians(deg)), k = (float) Math.cos(Math.toRadians(deg)), a0 = a, b0 = b;
        a = a0 * k + c * s; b = b0 * k + d * s; c = c * k - a0 * s; d = d * k - b0 * s;
    }
    // rotate(deg, px, py) je v Canvas final: volající skládají translate + rotate + translate
    @Override public int getWidth() { return W; }
    @Override public int getHeight() { return H; }

    // ---- vrcholy
    private float cr, cg, cb, ca;
    private void color(int col, float k) { ca = (col >>> 24) / 255f * k; cr = ((col >> 16) & 255) / 255f * ca; cg = ((col >> 8) & 255) / 255f * ca; cb = (col & 255) / 255f * ca; }
    /** Vrchol v pixelech obrazovky; al = násobek krytí (okraj 0 = vyhlazení). */
    private void v(float x, float y, float u, float w, float al) {
        float[] o = f.ov; int i = f.nov * 8;
        if (o.length < i + 8) f.ov = o = java.util.Arrays.copyOf(o, o.length * 2);
        o[i] = x * 2 / W - 1; o[i + 1] = 1 - y * 2 / H; o[i + 2] = u; o[i + 3] = w; o[i + 4] = cr * al; o[i + 5] = cg * al; o[i + 6] = cb * al; o[i + 7] = ca * al; f.nov++;
    }
    private void s(float x, float y, float al) { v(x, y, 2f / pw, 2f / ph, al); }                         // bílý bod atlasu: plocha bez textury
    private void quad(float x0, float y0, float a0, float x1, float y1, float a1, float x2, float y2, float a2, float x3, float y3, float a3) {
        s(x0, y0, a0); s(x1, y1, a1); s(x2, y2, a2); s(x0, y0, a0); s(x2, y2, a2); s(x3, y3, a3);
    }
    private static boolean bad(float x) { return !(x > -1e6f && x < 1e6f); }                                 // i NaN

    /** Dávka pro plochy: stačí libovolná stránka (bílý bod má každá). */
    private void solid() { if (f.nob == 0) batch(cur); }
    private void batch(int page) {
        if (f.nob > 0 && f.obPage[f.nob - 1] == page) return;
        if (f.nob == f.obPage.length) { f.obPage = java.util.Arrays.copyOf(f.obPage, f.nob * 2); f.obStart = java.util.Arrays.copyOf(f.obStart, f.nob * 2); }
        f.obPage[f.nob] = page; f.obStart[f.nob++] = f.nov; used[page] = frameNo;
    }

    // ---- čáry
    private float[] px = new float[256], py = new float[256], nx = new float[256], ny = new float[256];
    private void room(int n) { if (px.length < n) { n = Math.max(n, px.length * 2); px = java.util.Arrays.copyOf(px, n); py = java.util.Arrays.copyOf(py, n); nx = java.util.Arrays.copyOf(nx, n); ny = java.util.Arrays.copyOf(ny, n); } }
    /** Kolmice v bodech lomené čáry px, py (spoje se zkosením, nejvýš 2×). */
    private void normals(int n, boolean closed) {
        for (int i = 0; i < n; i++) {
            int p = i > 0 ? i - 1 : closed ? n - 1 : i, q = i + 1 < n ? i + 1 : closed ? 0 : i;
            float ax = px[i] - px[p], ay = py[i] - py[p], bx = px[q] - px[i], by = py[q] - py[i];
            float la = (float) Math.sqrt(ax * ax + ay * ay), lb = (float) Math.sqrt(bx * bx + by * by);
            if (la > 1e-4f) { ax /= la; ay /= la; } else { ax = ay = 0; }
            if (lb > 1e-4f) { bx /= lb; by /= lb; } else { bx = by = 0; }
            float mx = ax + bx, my = ay + by, l = (float) Math.sqrt(mx * mx + my * my);
            if (l < 1e-3f) { mx = la > 1e-4f ? ax : bx; my = la > 1e-4f ? ay : by; l = 1; }
            mx /= l; my /= l; float hx = la > 1e-4f ? ax : bx, hy = la > 1e-4f ? ay : by, k = 1 / Math.max(0.5f, Math.abs(mx * hx + my * hy));
            nx[i] = -my * k; ny[i] = mx * k;
        }
    }
    /** Pás podél bodů px, py [n]; hw = půl šířky. Okraje jsou vyhlazené přechodem 1 px. */
    private void strip(int n, boolean closed, float hw, int col) {
        if (n < 2) return; if (n < 3) closed = false;
        float k = 1; if (hw < 0.5f) { k = Math.max(0.15f, hw * 2); hw = 0.5f; }
        color(col, k); solid(); normals(n, closed);
        float in = hw - 0.5f, out = hw + 0.5f;
        for (int i = 0, m = closed ? n : n - 1; i < m; i++) {
            int j = i + 1 == n ? 0 : i + 1; float x0 = px[i], y0 = py[i], x1 = px[j], y1 = py[j], ax = nx[i], ay = ny[i], bx = nx[j], by = ny[j];
            if (outside(x0, x1, W, out) || outside(y0, y1, H, out)) continue;
            quad(x0 + ax * out, y0 + ay * out, 0, x1 + bx * out, y1 + by * out, 0, x1 + bx * in, y1 + by * in, 1, x0 + ax * in, y0 + ay * in, 1);
            if (in > 0) quad(x0 + ax * in, y0 + ay * in, 1, x1 + bx * in, y1 + by * in, 1, x1 - bx * in, y1 - by * in, 1, x0 - ax * in, y0 - ay * in, 1);
            quad(x0 - ax * in, y0 - ay * in, 1, x1 - bx * in, y1 - by * in, 1, x1 - bx * out, y1 - by * out, 0, x0 - ax * out, y0 - ay * out, 0);
        }
    }
    private static boolean outside(float p, float q, int s, float m) { m = m * 2 + 2; return p < -m && q < -m || p > s + m && q > s + m; }

    private float[] dx = new float[256], dy = new float[256];
    /** Obtažení bodů px, py podle štětce: konce čar, čárkování 14/9 px (jediné, které simulace používá). */
    private void stroke(int n, boolean closed, Paint p) {
        for (int i = 0; i < n; i++) if (bad(px[i]) || bad(py[i])) return;
        float hw = Math.max(1, p.getStrokeWidth()) / 2; int col = p.getColor();
        if (p.getPathEffect() != null) { dash(n, closed, hw, col); return; }
        if (!closed && n >= 2 && p.getStrokeCap() != Paint.Cap.BUTT) { ext(0, 1, hw); ext(n - 1, n - 2, hw); }
        strip(n, closed, hw, col);
    }
    private void ext(int i, int j, float by) { float x = px[i] - px[j], y = py[i] - py[j], l = (float) Math.sqrt(x * x + y * y); if (l > 1e-3f) { px[i] += x / l * by * 0.8f; py[i] += y / l * by * 0.8f; } }
    private void dash(int n, boolean closed, float hw, int col) {
        int m = closed ? n + 1 : n; if (dx.length < m) { dx = new float[m * 2]; dy = new float[m * 2]; }
        for (int i = 0; i < m; i++) { dx[i] = px[i % n]; dy[i] = py[i % n]; }
        float pos = 0; int guard = 0;
        for (int i = 0; i + 1 < m; i++) {
            float x = dx[i + 1] - dx[i], y = dy[i + 1] - dy[i], l = (float) Math.sqrt(x * x + y * y); if (l < 1e-3f) continue;
            if (l > 20000) continue;
            for (float t = 0; t < l && guard < 4000; guard++) {
                float ph = pos % 23, left = ph < 14 ? 14 - ph : 23 - ph, e = Math.min(l, t + left + 1e-3f);
                if (ph < 14) { px[0] = dx[i] + x * t / l; py[0] = dy[i] + y * t / l; px[1] = dx[i] + x * e / l; py[1] = dy[i] + y * e / l; strip(2, false, hw, col); }
                pos += e - t; t = e;
            }
        }
    }

    // ---- plochy
    private void fill(int n, int col) {
        while (n > 1 && Math.abs(px[n - 1] - px[0]) + Math.abs(py[n - 1] - py[0]) < 1e-3f) n--;
        if (n < 3) return;
        double ar = 0; for (int i = 0; i < n; i++) { if (bad(px[i]) || bad(py[i])) return; int j = i + 1 == n ? 0 : i + 1; ar += (double) px[i] * py[j] - (double) px[j] * py[i]; }
        color(col, 1); solid(); boolean convex = true;
        for (int i = 0; i < n && convex; i++) { int j = (i + 1) % n, k = (i + 2) % n; double z = (double) (px[j] - px[i]) * (py[k] - py[j]) - (double) (py[j] - py[i]) * (px[k] - px[j]); convex = ar > 0 ? z >= -1e-2 : z <= 1e-2; }
        if (convex) for (int i = 1; i + 1 < n; i++) { s(px[0], py[0], 1); s(px[i], py[i], 1); s(px[i + 1], py[i + 1], 1); }
        else {
            double[] ex = new double[n], ey = new double[n]; for (int i = 0; i < n; i++) { ex[i] = px[i]; ey[i] = py[i]; }
            for (int i : GlTerrain.Frame.triangulate(ex, ey, n)) s(px[i], py[i], 1);
        }
        normals(n, true); float o = ar > 0 ? -1 : 1;                                                          // vyhlazený okraj 1 px ven
        for (int i = 0; i < n; i++) { int j = i + 1 == n ? 0 : i + 1; quad(px[i], py[i], 1, px[j], py[j], 1, px[j] + nx[j] * o, py[j] + ny[j] * o, 0, px[i] + nx[i] * o, py[i] + ny[i] * o, 0); }
    }
    private void set(int i, float x, float y) { px[i] = a * x + c * y + tx; py[i] = b * x + d * y + ty; }
    private void shape(int n, Paint p) {                                                                       // uzavřený obrys v px, py
        Paint.Style st = p.getStyle();
        if (st != Paint.Style.STROKE) fill(n, p.getColor());
        if (st != Paint.Style.FILL) stroke(n, true, p);
    }
    private void ell(float x, float y, float rx, float ry, Paint p) {
        if (bad(x) || bad(y) || !(rx > 0) || !(ry > 0) || rx > 20000) return;
        if (x + rx < -50 || y + ry < -50 || x - rx > W + 50 || y - ry > H + 50) if (sp == 0) return;
        int n = Math.max(8, Math.min(72, (int) (6 + 4 * Math.sqrt(Math.max(rx, ry))))); room(n + 1);
        for (int i = 0; i < n; i++) { double t = 2 * Math.PI * i / n; set(i, x + rx * (float) Math.cos(t), y + ry * (float) Math.sin(t)); }
        shape(n, p);
    }
    @Override public void drawCircle(float x, float y, float r, Paint p) { ell(x, y, r, r, p); }
    @Override public void drawOval(RectF r, Paint p) { ell((r.left + r.right) / 2, (r.top + r.bottom) / 2, (r.right - r.left) / 2, (r.bottom - r.top) / 2, p); }
    @Override public void drawRect(float l, float t, float r, float q, Paint p) { set(0, l, t); set(1, r, t); set(2, r, q); set(3, l, q); shape(4, p); }
    @Override public void drawRect(RectF r, Paint p) { drawRect(r.left, r.top, r.right, r.bottom, p); }
    @Override public void drawRect(android.graphics.Rect r, Paint p) { drawRect((float) r.left, (float) r.top, (float) r.right, (float) r.bottom, p); }
    @Override public void drawRoundRect(RectF r, float rx, float ry, Paint p) {
        rx = Math.min(rx, (r.right - r.left) / 2); ry = Math.min(ry, (r.bottom - r.top) / 2); if (!(rx > 0.5f && ry > 0.5f)) { drawRect(r, p); return; }
        int n = 0;
        for (int q = 0; q < 4; q++) for (int i = 0; i <= 5; i++) {
            double t = Math.PI * (1 + q * 0.5 + i * 0.1); float x = q == 0 || q == 3 ? r.left + rx : r.right - rx, y = q < 2 ? r.top + ry : r.bottom - ry;
            set(n++, x + rx * (float) Math.cos(t), y + ry * (float) Math.sin(t));
        }
        shape(n, p);
    }
    @Override public void drawLine(float x0, float y0, float x1, float y1, Paint p) { set(0, x0, y0); set(1, x1, y1); stroke(2, false, p); }
    @Override public void drawPath(Path q, Paint p) {
        if (!(q instanceof GPath)) return;                                                                     // simulace používá všude GPath
        GPath g = (GPath) q; Paint.Style st = p.getStyle();
        for (int i = 0; i < g.nc; i++) {
            int s0 = g.st[i], n = g.end(i) - s0; if (n < 2) continue;
            room(n + 1);
            if (st != Paint.Style.STROKE && n > 2) { for (int k = 0; k < n; k++) set(k, g.xy[(s0 + k) * 2], g.xy[(s0 + k) * 2 + 1]); fill(n, p.getColor()); }
            if (st != Paint.Style.FILL) { for (int k = 0; k < n; k++) set(k, g.xy[(s0 + k) * 2], g.xy[(s0 + k) * 2 + 1]); stroke(n, g.cl[i], p); }
        }
    }

    // ---- text
    private static final class Key {
        String t; float size; int rgb; boolean bold; Typeface tf; Paint p;                                     // štětec: každý má svůj stín
        @Override public int hashCode() { return t.hashCode() * 31 + Float.floatToIntBits(size) * 7 + rgb + (bold ? 99 : 0); }
        @Override public boolean equals(Object x) { Key k = (Key) x; return k.size == size && k.rgb == rgb && k.bold == bold && k.tf == tf && k.p == p && k.t.equals(t); }
        Key copy() { Key k = new Key(); k.t = t; k.size = size; k.rgb = rgb; k.bold = bold; k.tf = tf; k.p = p; return k; }
    }
    private static final class Ent { int page, x, y, w, h; float base; }
    /** Kousek atlasu k nahrání do grafické paměti (před kreslením snímku s číslem ≥ no). */
    static final class Up { int page, x, y, gen; long no; Bitmap b; }
    private final HashMap<Key, Ent> map = new HashMap<Key, Ent>(); private final Key key = new Key(); private final long[] used = new long[PAGES];
    private int cur = -1, sx, sy, sh, migr;
    /** Štětec, kterým se kreslí obrys textu (ostatní texty jsou vždy plné). */
    Paint outline;
    int entries() { return map.size(); }

    private boolean page(int p) {
        if (cur >= 0) {
            if (used[p] == frameNo) return false;                                                              // tenhle snímek ji ještě používá
            for (Iterator<Ent> it = map.values().iterator(); it.hasNext();) if (it.next().page == p) it.remove();
        }
        cur = p; sx = 8; sy = 0; sh = 8;
        Bitmap w = Bitmap.createBitmap(4, 4, Bitmap.Config.ARGB_8888); w.eraseColor(0xFFFFFFFF); push(p, 0, 0, w);
        return true;
    }
    private void push(int p, int x, int y, Bitmap b) { Up u = new Up(); u.page = p; u.x = x; u.y = y; u.b = b; u.no = f.no; u.gen = gen; gl.ups.add(u); }

    private Ent make(Paint p) {
        Paint.FontMetrics m = p.getFontMetrics();
        float over = Math.max(1, -m.top), tw = p.measureText(key.t);
        int w = (int) Math.min(pw - 2, Math.ceil(tw + 2 * pad + key.size * 0.1f)), h = (int) Math.min(ph - 2, Math.ceil(over + m.bottom + 2 * pad));
        if (sx + w + 1 > pw) { sx = 0; sy += sh + 1; sh = 0; }
        if (sy + h + 1 > ph) { if (!page((cur + 1) % PAGES)) return null; if (sx + w + 1 > pw) { sx = 0; sy = 9; sh = 0; } }
        Bitmap bm = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888); Paint q = new Paint(p); q.setColor(0xFF000000 | key.rgb); if (p != outline) q.setStyle(Paint.Style.FILL);
        Ent e = new Ent(); e.page = cur; e.x = sx; e.y = sy; e.w = w; e.h = h; e.base = pad + over;
        new Canvas(bm).drawText(key.t, pad, e.base, q); push(cur, sx, sy, bm);
        sx += w + 1; sh = Math.max(sh, h); map.put(key.copy(), e);
        return e;
    }
    @Override public void drawText(String t, float x, float y, Paint p) {
        if (t == null || t.length() == 0 || bad(x) || bad(y)) return;
        int col = p.getColor(); if (col >>> 24 == 0) return;
        if (sp == 0 && (x > W + pad || y < -pad * 2 || y > H + p.getTextSize() * 2 + pad)) return;                  // mimo obraz
        key.t = t; key.size = p.getTextSize(); key.rgb = col & 0xFFFFFF; key.bold = p.isFakeBoldText(); key.tf = p.getTypeface(); key.p = p;
        Ent e = map.get(key);
        if (e != null && e.page == (cur + 1) % PAGES && migr < MIGRATE) { migr++; map.remove(key); Ent e2 = make(p); if (e2 != null) e = e2; }   // stránka, která přijde na řadu: přestěhovat
        else if (e == null) e = make(p);
        if (e == null) return;
        batch(e.page); color(0xFFFFFF | col & 0xFF000000, 1);
        float l = x - pad, r = l + e.w, tt = y - e.base, q = tt + e.h, u0 = e.x / (float) pw, u1 = (e.x + e.w) / (float) pw, v0 = e.y / (float) ph, v1 = (e.y + e.h) / (float) ph;
        set(0, l, tt); set(1, r, tt); set(2, r, q); set(3, l, q);
        v(px[0], py[0], u0, v0, 1); v(px[1], py[1], u1, v0, 1); v(px[2], py[2], u1, v1, 1); v(px[0], py[0], u0, v0, 1); v(px[2], py[2], u1, v1, 1); v(px[3], py[3], u0, v1, 1);
    }
}
