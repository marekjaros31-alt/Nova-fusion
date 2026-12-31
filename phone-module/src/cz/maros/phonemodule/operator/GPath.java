package cz.maros.phonemodule.operator;

import android.graphics.Path;

/** Cesta, která si pamatuje body – {@link GlCanvas} z ní udělá trojúhelníky (z obyčejné Path se body přečíst nedají). */
public final class GPath extends Path {
    float[] xy = new float[256];
    int n;                                             // počet bodů
    int[] st = new int[16]; boolean[] cl = new boolean[16];
    int nc;                                            // počet obrysů; obrys i má body st[i] .. st[i+1]-1 (poslední do n)
    private boolean open;

    private void start(float x, float y) {
        if (nc + 1 >= st.length) { st = java.util.Arrays.copyOf(st, nc * 2 + 2); cl = java.util.Arrays.copyOf(cl, nc * 2 + 2); }
        st[nc] = n; cl[nc] = false; nc++; open = true; pt(x, y);
    }
    private void pt(float x, float y) {
        if (xy.length < n * 2 + 2) xy = java.util.Arrays.copyOf(xy, xy.length * 2);
        xy[n * 2] = x; xy[n * 2 + 1] = y; n++;
    }
    private void cont() {                              // po close() pokračuje nový obrys z počátku předchozího
        if (open) return;
        if (nc == 0) start(0, 0); else { int s = st[nc - 1]; start(xy[s * 2], xy[s * 2 + 1]); }
    }
    int end(int i) { return i + 1 < nc ? st[i + 1] : n; }

    @Override public void reset() { super.reset(); clear(); }
    @Override public void rewind() { super.rewind(); clear(); }
    private void clear() { n = 0; nc = 0; open = false; }
    @Override public void moveTo(float x, float y) { super.moveTo(x, y); start(x, y); }
    @Override public void lineTo(float x, float y) { super.lineTo(x, y); cont(); pt(x, y); }
    @Override public void quadTo(float x1, float y1, float x2, float y2) {
        super.quadTo(x1, y1, x2, y2); cont();
        float x0 = xy[n * 2 - 2], y0 = xy[n * 2 - 1];
        for (int i = 1; i <= 8; i++) { float t = i / 8f, a = (1 - t) * (1 - t), b = 2 * t * (1 - t), c = t * t; pt(a * x0 + b * x1 + c * x2, a * y0 + b * y1 + c * y2); }
    }
    @Override public void close() { super.close(); if (nc > 0) cl[nc - 1] = true; open = false; }
}
