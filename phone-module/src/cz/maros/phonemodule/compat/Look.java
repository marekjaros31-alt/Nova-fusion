package cz.maros.phonemodule.compat;

import android.content.Context;
import android.content.res.ColorStateList;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.Drawable;
import android.graphics.drawable.GradientDrawable;
import android.graphics.drawable.InsetDrawable;
import android.graphics.drawable.RippleDrawable;
import android.graphics.drawable.StateListDrawable;
import android.os.Build;
import android.view.View;

/**
 * Jednotný vzhled celé aplikace: paleta, písmo, pozadí tlačítek a karet. Panely si dál volí „barvu významu“ (zelená = spustit,
 * červená = zastavit, modrá = hlavní akce), Look z ní udělá odstín z jedné sladěné palety. Novější efekty (vlna při stisku) jen kde jsou.
 */
public final class Look {
    private Look() { }

    public static final int BG = 0xFF0B1015, BAR = 0xFF10171E, CARD = 0xFF141C24, CARD2 = 0xFF1B2530, LINE = 0xFF263340,
            TEXT = 0xFFE6EDF3, DIM = 0xFF90A4AE, FAINT = 0xFF607D8B, ACCENT = 0xFF4FC3F7,
            PRIMARY = 0xFF1B6FC2, GO = 0xFF23804D, STOP = 0xFFBF3039, WARN = 0xFFFFB300, NEUTRAL = 0xFF1E2A35;

    private static Typeface medium;

    public static float dp(Context c) { return c.getResources().getDisplayMetrics().density; }

    /** Středně tučné písmo systému (Android 5+), jinak tučné. */
    public static Typeface medium() {
        if (medium == null) medium = Build.VERSION.SDK_INT >= 21 ? Typeface.create("sans-serif-medium", Typeface.NORMAL) : Typeface.DEFAULT_BOLD;
        return medium;
    }

    public static int mix(int a, int b, float k) {
        return Color.argb(255, (int) (Color.red(a) + (Color.red(b) - Color.red(a)) * k), (int) (Color.green(a) + (Color.green(b) - Color.green(a)) * k), (int) (Color.blue(a) + (Color.blue(b) - Color.blue(a)) * k));
    }
    private static int alpha(int c, int a) { return (c & 0xFFFFFF) | a << 24; }

    /** Barva z panelu -> {výplň, obrys} ze sladěné palety (průhlednost zůstává – tlačítka přes obraz a 3D scénu). */
    public static int[] tone(int c) {
        int a = Color.alpha(c);
        if (a < 24) return new int[] { 0, 0 };
        float[] v = new float[3]; Color.colorToHSV(c | 0xFF000000, v);
        float hue = v[0], s = v[1], l = v[2];
        int fill, line;
        if (s > 0.7f && l > 0.6f && hue > 8 && hue < 36) { fill = 0xFFC2611E; line = 0xFFE08B4C; }                        // oranžová (pozor, spustit na stroji)
        else if (l > 0.84f && s > 0.3f) { fill = c | 0xFF000000; line = mix(fill, Color.WHITE, 0.25f); }                       // zářivá (upozornění): beze změny
        else if (s < 0.35f || l < 0.38f && !(s > 0.6f && hue > 60) || hue > 8 && hue < 34 && l < 0.6f) { fill = NEUTRAL; line = 0xFF33434F; }   // šedé, hnědé, tmavé
        else if (hue >= 335 || hue <= 8) { fill = STOP; line = 0xFFDB5A60; }
        else if (hue > 85 && hue < 155) { fill = GO; line = 0xFF3A9E69; }
        else if (hue >= 195 && hue <= 228) { fill = PRIMARY; line = 0xFF4790D9; }
        else { fill = mix(NEUTRAL, c, 0.42f); line = mix(NEUTRAL, c, 0.95f); }                                            // ostatní (fialová, tyrkysová…): jen nádech
        return new int[] { alpha(fill, a), alpha(line, a < 255 ? Math.min(a, 0x88) : 255) };
    }

    public static GradientDrawable round(int fill, int stroke, float radius, float strokeW) {
        GradientDrawable g = new GradientDrawable(); g.setColor(fill); g.setCornerRadius(radius);
        if (stroke != 0) g.setStroke(Math.max(1, Math.round(strokeW)), stroke);
        return g;
    }

    /** Pozadí ovládacího prvku: zaoblené, se stiskem (vlna od Androidu 5), odsazené o inset, aby sousední tlačítka nesplývala. */
    public static Drawable press(Context c, int fill, int stroke, float radiusDp, int inX, int inY) {
        float d = dp(c), r = radiusDp * d;
        Drawable n = round(fill, stroke, r, d);
        Drawable b;
        if (Build.VERSION.SDK_INT >= 21) b = New.ripple(n, round(0xFFFFFFFF, 0, r, 0));
        else {
            StateListDrawable sl = new StateListDrawable();
            sl.addState(new int[] { android.R.attr.state_pressed }, round(fill == 0 ? 0x334FC3F7 : mix(fill, Color.WHITE, 0.18f), stroke, r, d));
            sl.addState(new int[0], n); b = sl;
        }
        return inX == 0 && inY == 0 ? b : new InsetDrawable(b, inX, inY, inX, inY);
    }
    private static final class New {
        static Drawable ripple(Drawable n, Drawable mask) { return new RippleDrawable(ColorStateList.valueOf(0x40FFFFFF), n, mask); }
    }

    /** Dlaždice / tlačítko s ikonou nad popiskem. */
    public static Btn tile(Context c, String icon, String label, int iconDp, final Runnable r) {
        float d = dp(c); Btn b = new Btn(c);
        b.setText(label); b.setTextSize(iconDp > 24 ? 12.5f : 11); b.icon(icon, iconDp, TEXT);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    /** Položky seznamu v dialogu: první řádek normálně, popis pod ním menší a tlumený. */
    public static CharSequence[] items(CharSequence[] a) {
        CharSequence[] o = new CharSequence[a.length];
        for (int i = 0; i < a.length; i++) {
            String s = String.valueOf(a[i]); int n = s.indexOf('\n');
            if (n <= 0) { o[i] = a[i]; continue; }
            StringBuilder b = new StringBuilder(s.substring(0, n)); for (String l : s.substring(n + 1).split("\n")) b.append('\n').append(l.trim());
            android.text.SpannableString t = new android.text.SpannableString(b.append('\n'));
            t.setSpan(new android.text.style.RelativeSizeSpan(0.82f), n + 1, t.length() - 1, 0); t.setSpan(new android.text.style.ForegroundColorSpan(DIM), n + 1, t.length() - 1, 0);
            t.setSpan(new android.text.style.RelativeSizeSpan(0.45f), t.length() - 1, t.length(), 0); o[i] = t;
        }
        return o;
    }

    /** Samotné vstupní pole v dialogu: odsadit od okrajů (ostatní obsah má vlastní odsazení). */
    public static View pad(View v) {
        if (!(v instanceof android.widget.EditText) || v.getParent() != null) return v;
        float d = dp(v.getContext()); android.widget.FrameLayout f = new android.widget.FrameLayout(v.getContext());
        f.setPadding((int) (20 * d), (int) (8 * d), (int) (20 * d), 0); f.addView(v, new android.widget.FrameLayout.LayoutParams(-1, -2)); return f;
    }
    public static android.widget.TextView section(Context c, String s) {
        float d = dp(c); android.widget.TextView t = new android.widget.TextView(c);
        t.setText(s); t.setTextColor(ACCENT); t.setTextSize(13); t.setTypeface(medium()); t.setPadding((int) (4 * d), (int) (18 * d), 0, (int) (8 * d)); return t;
    }

    /** Karta: z plochého obdélníku zaoblená plocha s jemným okrajem (odsazení uvnitř zůstává). */
    public static void card(View v) { card(v, CARD); }
    public static void card(View v, int fill) {
        int l = v.getPaddingLeft(), t = v.getPaddingTop(), r = v.getPaddingRight(), b = v.getPaddingBottom(); float d = dp(v.getContext());
        v.setBackgroundDrawable(round(fill, mix(fill, Color.WHITE, 0.09f), 12 * d, d));
        v.setPadding(l, t, r, b);
    }
}
