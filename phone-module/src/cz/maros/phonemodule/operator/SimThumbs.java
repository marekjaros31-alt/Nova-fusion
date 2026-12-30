package cz.maros.phonemodule.operator;

import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;

import java.util.HashMap;
import java.util.Map;

/**
 * Náhledy strojů pro nabídku Režim: stejné 3D modely jako v simulaci, nakreslené z pohledu zepředu šikmo shora
 * (vybraný typ RC letadla / vrtulníku). Režimy kamery bez modelu dostanou piktogram. Kreslí se v UI vlákně mimo snímek simulace.
 */
final class SimThumbs {
    private SimThumbs() {}
    private static final Map<String, Bitmap> cache = new HashMap<String, Bitmap>();

    /** Model pro položku nabídky (rc = vybraný typ RC modelu), null = režim bez modelu. */
    static Model3D.Mesh[] meshes(int menuMode, int rcPlane, int rcHeli) {
        switch (menuMode) {
            case SimBase.DRONE: return new Model3D.Mesh[] { Model3D.M_DRONE };
            case SimBase.FPV: return new Model3D.Mesh[] { Model3D.M_FPV5 };
            case SimBase.ROBOT: return new Model3D.Mesh[] { Model3D.M_ROBOT };
            case SimBase.RC: return new Model3D.Mesh[] { Model3D.M_RC };
            case SimBase.CAR: return new Model3D.Mesh[] { Model3D.M_CAR };
            case SimBase.PLANE: return new Model3D.Mesh[] { Model3D.M_PLANE };
            case SimBase.WALK: return new Model3D.Mesh[] { Model3D.walker(0.6, 1) };
            case SimBase.BIKE: return new Model3D.Mesh[] { Model3D.bike(0) };
            case SimBase.MOTO: return new Model3D.Mesh[] { Model3D.M_MOTO };
            case SimBase.JET: return new Model3D.Mesh[] { Model3D.M_JET };
            case SimBase.HELI: return new Model3D.Mesh[] { Model3D.M_HELI, Model3D.heliRotor(0.4) };
            case SimBase.RCPLANE: return new Model3D.Mesh[] { SimBase.playerModel(SimBase.PLANE, rcPlane) };
            case SimBase.RCHELI: return new Model3D.Mesh[] { SimBase.playerModel(SimBase.HELI, rcHeli), Model3D.rcRotor(rcHeli, 0.4) };
            default: return null;
        }
    }
    static String glyph(int menuMode) {
        switch (menuMode) {
            case SimBase.FREE: return "🎥";
            case 6: case 7: return "✈";
            case 8: return "🛰";
            case 9: return "📱";
            case 10: return "📡";
            default: return "?";
        }
    }

    /** Čtvercový náhled px × px (průhledné pozadí, tmavý podklad se zaoblením). */
    static Bitmap get(int menuMode, int rcPlane, int rcHeli, int px) {
        String key = menuMode + ":" + (menuMode == SimBase.RCPLANE ? rcPlane : menuMode == SimBase.RCHELI ? rcHeli : 0) + ":" + px;
        Bitmap b = cache.get(key);
        if (b != null) return b;
        b = Bitmap.createBitmap(px, px, Bitmap.Config.ARGB_8888);
        Canvas c = new Canvas(b);
        Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        p.setColor(0xFF22303C); c.drawRoundRect(new RectF(0, 0, px, px), px * 0.14f, px * 0.14f, p);
        p.setColor(0xFF2E4252); c.drawRect(px * 0.06f, px * 0.78f, px * 0.94f, px * 0.80f, p);   // náznak země
        Model3D.Mesh[] ms = null;
        try { ms = meshes(menuMode, rcPlane, rcHeli); } catch (Throwable t) { ms = null; }
        if (ms != null && ms[0] != null) {
            try { draw(c, p, ms, px); } catch (Throwable t) { glyphDraw(c, p, "?", px); }
        } else glyphDraw(c, p, glyph(menuMode), px);
        cache.put(key, b);
        return b;
    }

    /** Náhled libovolných modelů (herní stroje: bagr, hasiči, policie). */
    static Bitmap custom(String key, Model3D.Mesh[] ms, int px) {
        String k = "c:" + key + ":" + px; Bitmap b = cache.get(k); if (b != null) return b;
        b = Bitmap.createBitmap(px, px, Bitmap.Config.ARGB_8888);
        Canvas c = new Canvas(b); Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        p.setColor(0xFF22303C); c.drawRoundRect(new RectF(0, 0, px, px), px * 0.14f, px * 0.14f, p);
        p.setColor(0xFF2E4252); c.drawRect(px * 0.06f, px * 0.78f, px * 0.94f, px * 0.80f, p);
        try { draw(c, p, ms, px); } catch (Throwable t) { glyphDraw(c, p, "?", px); }
        cache.put(k, b); return b;
    }

    private static void glyphDraw(Canvas c, Paint p, String g, int px) {
        p.setColor(Color.WHITE); p.setTextAlign(Paint.Align.CENTER); p.setTextSize(px * 0.5f);
        Paint.FontMetrics fm = p.getFontMetrics();
        c.drawText(g, px / 2f, px / 2f - (fm.ascent + fm.descent) / 2, p);
    }

    /** Model ve středu, kurz 115° (nos šikmo vpravo k divákovi), kamera z jihovýchodu, 25° shora; měřítko podle obrysu. */
    private static void draw(Canvas c, Paint p, Model3D.Mesh[] ms, final int px) {
        Model3D.Mesh m = ms[0];
        double mnx = 1e9, mny = 1e9, mnz = 1e9, mxx = -1e9, mxy = -1e9, mxz = -1e9;
        for (int i = 0; i + 2 < m.v.length; i += 3) {
            mnx = Math.min(mnx, m.v[i]); mxx = Math.max(mxx, m.v[i]); mny = Math.min(mny, m.v[i + 1]); mxy = Math.max(mxy, m.v[i + 1]);
            mnz = Math.min(mnz, m.v[i + 2]); mxz = Math.max(mxz, m.v[i + 2]);
        }
        final double R = Math.max(0.05, Math.max(mxx - mnx, Math.max(mxy - mny, mxz - mnz)));
        final double sc = 1.0 / R;                                                  // model ~1 m
        final double ox = -(mnx + mxx) / 2 * sc, oy = -(mny + mxy) / 2 * sc, oz = -(mnz + mxz) / 2 * sc;
        final double yaw = 115, az = 160 * Math.PI / 180, el = 25 * Math.PI / 180, dist = 2.6;
        // kamera
        final double ce = Math.sin(az) * Math.cos(el) * dist, cn = Math.cos(az) * Math.cos(el) * dist, cu = Math.sin(el) * dist;
        final double fx = -ce / dist, fy = -cn / dist, fz = -cu / dist;               // dopředu (na střed)
        double rl = Math.hypot(fx, fy);
        final double rx = fy / rl, ry = -fx / rl;                                     // vpravo (vodorovně)
        final double ux = ry * fz - 0 * fy, uy = 0 * fx - rx * fz, uz = rx * fy - ry * fx;   // nahoru = vpravo × dopředu
        final double foc = px * 1.9;
        Model3D.Proj pr = new Model3D.Proj() { public boolean proj(double e, double n, double u, float[] o) {
            double dx = e - ce, dy = n - cn, dz = u - cu;
            double z = dx * fx + dy * fy + dz * fz; if (z < 0.05) return false;
            double x = dx * rx + dy * ry, y = dx * ux + dy * uy + dz * uz;
            o[0] = (float) (px / 2.0 + foc * x / z); o[1] = (float) (px * 0.5 - foc * y / z); o[2] = (float) z; return true;
        } };
        double la = 150 * Math.PI / 180, le = 50 * Math.PI / 180;
        double lx = Math.cos(le) * Math.sin(la), ly = Math.cos(le) * Math.cos(la), lz = Math.sin(le);
        Path pth = new Path();
        // střed modelu do počátku: posun v souřadnicích stroje otočený kurzem
        double sy = Math.sin(yaw * Math.PI / 180), cy = Math.cos(yaw * Math.PI / 180);
        double e0 = ox * sy + oy * cy, n0 = ox * cy - oy * sy;              // jako Model3D.tr (x dopředu)
        GlTerrain.Frame g = Model3D.gl; Model3D.gl = null;                           // na plátno náhledu, ne do snímku GL
        try {
            for (Model3D.Mesh mm : ms) if (mm != null) Model3D.draw(c, p, pth, pr, ce, cn, cu, mm, e0, n0, oz, yaw, 0, 0, sc, lx, ly, lz);
        } finally { Model3D.gl = g; }
    }
}
