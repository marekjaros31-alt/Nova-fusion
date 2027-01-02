package cz.maros.phonemodule.compat;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.ColorFilter;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.PixelFormat;
import android.graphics.RectF;
import android.graphics.drawable.Drawable;

import java.util.HashMap;

/**
 * Čárové ikony panelů kreslené z krátkého zápisu na síti 24 × 24 (bez obrázků: ostré v každé velikosti, pár bajtů v APK).
 * Zápis: M x y, L x y, C x1 y1 x2 y2 x y, Z, O x y r = kruh, R x1 y1 x2 y2 r = zaoblený obdélník, A x y r od úhel = oblouk, D x y r = plná tečka.
 */
public final class Icon extends Drawable {
    private static final HashMap<String, String> S = new HashMap<String, String>();
    static {
        String[] t = {
            "stop", "M 8 3 L 16 3 L 21 8 L 21 16 L 16 21 L 8 21 L 3 16 L 3 8 Z M 9 9 L 15 15 M 15 9 L 9 15",
            "module", "R 6 2.5 18 21.5 2.5 M 10 18.5 L 14 18.5",
            "photo", "R 2.5 6.5 21.5 20 2.5 O 12 13 3.8 M 8 6.5 L 9.5 4 L 14.5 4 L 16 6.5",
            "light", "M 9 18 L 15 18 M 10 21 L 14 21 M 9 15 C 9 13 6 12 6 8.7 C 6 5.3 8.7 3 12 3 C 15.3 3 18 5.3 18 8.7 C 18 12 15 13 15 15 Z",
            "zoom", "O 10.5 10.5 7 M 15.7 15.7 L 21 21 M 7.5 10.5 L 13.5 10.5 M 10.5 7.5 L 10.5 13.5",
            "map", "M 3 6 L 9 3.5 L 15 6 L 21 3.5 L 21 18 L 15 20.5 L 9 18 L 3 20.5 Z M 9 3.5 L 9 18 M 15 6 L 15 20.5",
            "slam", "M 3 21 L 3 4 L 13 4 L 13 9 L 21 9 L 21 21 L 14 21 M 3 14 L 8 14 M 9.5 21 L 3 21 D 12 15.5 1.8",
            "cube", "M 12 2.5 L 20.5 7 L 20.5 17 L 12 21.5 L 3.5 17 L 3.5 7 Z M 3.5 7 L 12 11.7 L 20.5 7 M 12 11.7 L 12 21.5",
            "game", "R 2.5 7 21.5 18 5.5 M 7 10.5 L 7 14.5 M 5 12.5 L 9 12.5 D 15.5 14 1.2 D 18 11 1.2",
            "grid", "R 3.5 3.5 10 10 1.5 R 14 3.5 20.5 10 1.5 R 3.5 14 10 20.5 1.5 R 14 14 20.5 20.5 1.5",
            "sat", "M 9.5 9.5 L 14.5 14.5 M 12.5 6.5 L 17.5 11.5 L 11.5 17.5 L 6.5 12.5 Z M 8 8 L 4.5 4.5 L 2.5 6.5 L 6 10 M 14 16 L 17.5 19.5 L 19.5 17.5 L 16 14 M 3 16 C 3 19 5 21 8 21",
            "horizon", "O 12 12 9 M 3.5 14.5 L 9 13 L 12 15.5 L 15 11.4 L 20.5 9.8 M 12 3 L 12 5.5",
            "wheels", "R 7 5 17 19 2.5 R 2.5 4 5 9 1 R 19 4 21.5 9 1 R 2.5 15 5 20 1 R 19 15 21.5 20 1 M 12 8.5 L 12 13 M 10 10.5 L 12 8.5 L 14 10.5",
            "diag", "M 2.5 12 L 7 12 L 9.5 5 L 14 19 L 16.5 12 L 21.5 12",
            "radio", "M 12 13 L 12 21 M 9 21 L 15 21 D 12 10 1.8 A 12 10 4.8 140 80 A 12 10 4.8 -40 80 A 12 10 8.6 140 80 A 12 10 8.6 -40 80",
            "chat", "M 5.5 4 L 18.5 4 C 20.5 4 21.5 5 21.5 7 L 21.5 13.5 C 21.5 15.5 20.5 16.5 18.5 16.5 L 11 16.5 L 6.5 20.5 L 6.5 16.5 L 5.5 16.5 C 3.5 16.5 2.5 15.5 2.5 13.5 L 2.5 7 C 2.5 5 3.5 4 5.5 4 Z M 7.5 8.5 L 16.5 8.5 M 7.5 12 L 13.5 12",
            "ble", "M 7 7.5 L 17 16.5 L 12 21 L 12 3 L 17 7.5 L 7 16.5",
            "balloon", "M 12 16 C 8 14 5.5 11.5 5.5 8.5 C 5.5 5 8.3 2.5 12 2.5 C 15.7 2.5 18.5 5 18.5 8.5 C 18.5 11.5 16 14 12 16 Z M 12 16 L 12 18.5 R 10 18.5 14 21.8 0.8",
            "route", "O 5.5 18.5 2.5 O 18.5 5.5 2.5 M 8 18.5 L 15 18.5 C 20 18.5 20 12 15 12 L 9 12 C 4 12 4 5.5 9 5.5 L 16 5.5",
            "drone", "O 5.5 6 3 O 18.5 6 3 O 5.5 18 3 O 18.5 18 3 R 9 9 15 15 1.8 M 7.7 8 L 9.4 9.6 M 16.3 8 L 14.6 9.6 M 7.7 16 L 9.4 14.4 M 16.3 16 L 14.6 14.4",
            "lidar", "D 12 12 1.8 A 12 12 5 200 140 A 12 12 9 200 140 M 12 12 L 19.5 18.5 M 12 12 L 4.5 18.5",
            "lidar3d", "M 12 2.5 L 20 7 L 20 16.5 L 12 21 L 4 16.5 L 4 7 Z D 8 9.5 1.1 D 12 8 1.1 D 16 9.5 1.1 D 9.5 13.5 1.1 D 14.5 13.5 1.1 D 12 17 1.1",
            "eye", "M 2 12 C 5 7 8.2 5 12 5 C 15.8 5 19 7 22 12 C 19 17 15.8 19 12 19 C 8.2 19 5 17 2 12 Z O 12 12 3.2",
            "stereo", "R 2 6.5 22 17.5 3 O 7.5 12 2.8 O 16.5 12 2.8",
            "blocks", "R 3 3.5 14 8.5 1.3 R 7 9.5 21 14.5 1.3 R 3 15.5 12 20.5 1.3",
            "house", "M 3 11 L 12 3.5 L 21 11 M 5.5 9 L 5.5 20.5 L 18.5 20.5 L 18.5 9 M 10 20.5 L 10 14 L 14 14 L 14 20.5",
            "model", "M 12 3 L 19 7 L 19 14 L 12 18 L 5 14 L 5 7 Z M 5 7 L 12 11 L 19 7 M 12 11 L 12 18 M 3 18.5 L 12 22 L 21 18.5",
            "cloud", "D 4 13 1.1 D 7 9 1.1 D 10 5.5 1.1 D 14 6.5 1.1 D 17.5 9.5 1.1 D 20 13 1.1 D 17 17 1.1 D 12.5 18.5 1.1 D 8 17.5 1.1 D 9 13 1.1 D 13 11 1.1 D 14.5 14.5 1.1",
            "sync", "A 12 12 8 200 130 A 12 12 8 20 130 M 19.8 4.5 L 19.3 9 L 14.9 8.2 M 4.2 19.5 L 4.7 15 L 9.1 15.8",
            "data", "M 4 6 C 4 2.5 20 2.5 20 6 C 20 9.5 4 9.5 4 6 Z M 4 6 L 4 18 C 4 21.5 20 21.5 20 18 L 20 6 M 4 12 C 4 15.5 20 15.5 20 12",
            "settings", "M 3 7 L 12 7 M 17 7 L 21 7 O 14.5 7 2.5 M 3 17 L 7 17 M 12 17 L 21 17 O 9.5 17 2.5",
            "splat", "M 3 20.5 L 21 20.5 M 5 20.5 L 5 11 M 19 20.5 L 19 11 M 9.7 20.5 L 9.7 11 M 14.3 20.5 L 14.3 11 M 3.5 11 L 20.5 11 L 12 4 Z",
            "video", "R 2.5 6 15.5 18 2.5 M 15.5 11 L 21.5 7.5 L 21.5 16.5 L 15.5 13",
            "ip", "O 12 12 9 M 3 12 L 21 12 M 12 3 C 7.5 7 7.5 17 12 21 C 16.5 17 16.5 7 12 3",
            "rotate", "A 12 12 8 -60 290 M 16.8 2.2 L 16 5.1 L 19.1 6.6", "mirror", "M 12 3 L 12 21 M 9 7 L 9 17 L 3 17 Z M 15 7 L 15 17 L 21 17 Z",
            "zero", "O 12 12 8.5 M 12 1.5 L 12 6 M 12 18 L 12 22.5 M 1.5 12 L 6 12 M 18 12 L 22.5 12 D 12 12 1.4",
            "bell", "M 6 16.5 L 6 10.5 C 6 6.5 8.5 4 12 4 C 15.5 4 18 6.5 18 10.5 L 18 16.5 L 20 18.5 L 4 18.5 Z M 10.5 21.5 L 13.5 21.5",
            "head", "R 5 4 19 15 3 O 9.3 9.5 1.6 O 14.7 9.5 1.6 M 12 15 L 12 18 M 6.5 21 C 6.5 17.4 17.5 17.4 17.5 21 Z",
            "trash", "M 4 6.5 L 20 6.5 M 9 6.5 L 9 3.5 L 15 3.5 L 15 6.5 M 6 6.5 L 7 20.5 L 17 20.5 L 18 6.5 M 10 10.5 L 10 16.5 M 14 10.5 L 14 16.5",
            "file", "M 6 2.5 L 14 2.5 L 19 7.5 L 19 21.5 L 6 21.5 Z M 14 2.5 L 14 7.5 L 19 7.5 M 9 13 L 16 13 M 9 17 L 16 17",
            "update", "M 12 15.5 L 12 3.5 M 7.5 8 L 12 3.5 L 16.5 8 M 4 15 L 4 20.5 L 20 20.5 L 20 15",
            "link", "R 2.5 8.5 12.5 15.5 3.5 R 11.5 8.5 21.5 15.5 3.5", "phone", "R 6 2.5 18 21.5 2.5 M 10 5 L 14 5 D 12 18.5 1",
            "wifi", "D 12 18.5 1.5 A 12 18.5 5 225 90 A 12 18.5 9.5 225 90 A 12 18.5 14 225 90",
            "power", "M 12 2.5 L 12 11 A 12 13 8 -50 280", "warn", "M 12 3.5 L 21.5 20 L 2.5 20 Z M 12 9.5 L 12 14 D 12 17 1.1",
            "focus", "M 3 8 L 3 3 L 8 3 M 16 3 L 21 3 L 21 8 M 21 16 L 21 21 L 16 21 M 8 21 L 3 21 L 3 16 O 12 12 3.5",
            "close", "M 5 5 L 19 19 M 19 5 L 5 19", "quality", "M 4 20 L 4 15 M 9.3 20 L 9.3 11 M 14.6 20 L 14.6 7 M 20 20 L 20 3.5",
        };
        for (int i = 0; i + 1 < t.length; i += 2) S.put(t[i], t[i + 1]);
    }

    private final Path line = new Path(), dots = new Path(); private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG); private final int size;

    public Icon(Context c, String name, int sizeDp, int color) {
        float d = Look.dp(c); size = Math.round(sizeDp * d); float k = size / 24f;
        p.setColor(color); p.setStrokeWidth(1.7f * k); p.setStrokeCap(Paint.Cap.ROUND); p.setStrokeJoin(Paint.Join.ROUND);
        String s = S.get(name); if (s != null) parse(s.split(" "), k);
        setBounds(0, 0, size, size);
    }
    public static boolean has(String n) { return S.containsKey(n); }

    private void parse(String[] t, float k) {
        int i = 0;
        while (i < t.length) {
            char o = t[i++].charAt(0); int n = o == 'C' ? 6 : o == 'R' || o == 'A' ? 5 : o == 'O' || o == 'D' ? 3 : o == 'Z' ? 0 : 2;
            float[] v = new float[n]; for (int j = 0; j < n; j++) v[j] = Float.parseFloat(t[i++]) * (o == 'A' && j > 2 ? 1 : k);
            switch (o) {
                case 'M': line.moveTo(v[0], v[1]); break;
                case 'L': line.lineTo(v[0], v[1]); break;
                case 'C': line.cubicTo(v[0], v[1], v[2], v[3], v[4], v[5]); break;
                case 'Z': line.close(); break;
                case 'O': line.addCircle(v[0], v[1], v[2], Path.Direction.CW); break;
                case 'D': dots.addCircle(v[0], v[1], v[2], Path.Direction.CW); break;
                case 'R': line.addRoundRect(new RectF(v[0], v[1], v[2], v[3]), v[4], v[4], Path.Direction.CW); break;
                case 'A': line.addArc(new RectF(v[0] - v[2], v[1] - v[2], v[0] + v[2], v[1] + v[2]), v[3], v[4]); break;
            }
        }
    }
    @Override public void draw(Canvas c) {
        android.graphics.Rect b = getBounds(); c.save(); c.translate(b.left + (b.width() - size) / 2f, b.top + (b.height() - size) / 2f);
        p.setStyle(Paint.Style.STROKE); c.drawPath(line, p); int l = p.getColor(); p.setStyle(Paint.Style.FILL); if (l == Look.TEXT) p.setColor(Look.ACCENT); c.drawPath(dots, p); p.setColor(l); c.restore();
    }
    @Override public int getIntrinsicWidth() { return size; }
    @Override public int getIntrinsicHeight() { return size; }
    @Override public void setAlpha(int a) { p.setAlpha(a); }
    @Override public void setColorFilter(ColorFilter f) { p.setColorFilter(f); }
    @Override public int getOpacity() { return PixelFormat.TRANSLUCENT; }
}
