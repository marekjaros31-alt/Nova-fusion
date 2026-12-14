package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.graphics.drawable.StateListDrawable;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.LinearLayout;
import android.widget.SeekBar;
import android.widget.TextView;

/**
 * Spolecny vzhled panelu operatora (tmave karty, zaoblene rohy, jeden akcent): stejne barvy jako kreslene panely
 * (GPS/RTK, A-GNSS). Jen zakladni widgety Androidu 2.3+.
 */
public final class Ui {
    private Ui() { }

    public static final int BG = 0xFF0B1015, CARD = 0xFF141C24, LINE = 0xFF263340, TEXT = 0xFFE6EDF3, DIM = 0xFF90A4AE, FAINT = 0xFF607D8B,
            ACCENT = 0xFF4FC3F7, ACCENT_D = 0xFF1565C0, OK = 0xFF43A047, WARN = 0xFFFFB300, BAD = 0xFFE53935;

    public static float dp(Context c) { return c.getResources().getDisplayMetrics().density; }

    public static GradientDrawable round(int fill, int stroke, float radius, float strokeW) {
        GradientDrawable g = new GradientDrawable();
        g.setColor(fill);
        g.setCornerRadius(radius);
        if (stroke != 0) g.setStroke(Math.max(1, (int) strokeW), stroke);
        return g;
    }

    /** Karta: svisly sloupec s nadpisem (a volitelnym podnadpisem). */
    public static LinearLayout card(Context c, LinearLayout parent, String title, String sub) {
        float d = dp(c);
        LinearLayout k = new LinearLayout(c);
        k.setOrientation(LinearLayout.VERTICAL);
        k.setBackgroundDrawable(round(CARD, LINE, 12 * d, 1));
        int p = (int) (14 * d);
        k.setPadding(p, (int) (12 * d), p, (int) (12 * d));
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2);
        lp.setMargins((int) (10 * d), (int) (6 * d), (int) (10 * d), (int) (6 * d));
        parent.addView(k, lp);
        TextView t = text(c, k, title, 16, TEXT, true);
        t.setPadding(0, 0, 0, (int) (2 * d));
        if (sub != null) text(c, k, sub, 12, DIM, false).setPadding(0, 0, 0, (int) (6 * d));
        return k;
    }

    public static TextView text(Context c, LinearLayout parent, String s, float sp, int col, boolean bold) {
        TextView t = new TextView(c);
        t.setText(s); t.setTextSize(sp); t.setTextColor(col);
        if (bold) t.setTypeface(Typeface.DEFAULT_BOLD);
        parent.addView(t);
        return t;
    }

    /** Prepinac (CheckBox) s popisem a nepovinnou napovedou pod nim. */
    public static CheckBox toggle(Context c, LinearLayout parent, String label, String hint, boolean on) {
        float d = dp(c);
        CheckBox b = new CheckBox(c);
        b.setText(label); b.setTextColor(TEXT); b.setTextSize(14); b.setChecked(on);
        b.setPadding(b.getPaddingLeft(), (int) (4 * d), 0, (int) (4 * d));
        parent.addView(b);
        if (hint != null) { TextView h = text(c, parent, hint, 11.5f, FAINT, false); h.setPadding((int) (34 * d), 0, 0, (int) (4 * d)); }
        return b;
    }

    /** Posuvnik s popiskem hodnoty (fmt dostane hodnotu min..max). */
    public interface Fmt { String f(int v); }

    public static SeekBar slider(Context c, LinearLayout parent, final String label, final int min, int max, int val, final Fmt fmt) {
        float d = dp(c);
        final TextView t = text(c, parent, label + ": " + fmt.f(val), 13.5f, TEXT, false);
        t.setPadding(0, (int) (8 * d), 0, 0);
        SeekBar s = new SeekBar(c);
        s.setMax(max - min); s.setProgress(val - min);
        s.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            public void onProgressChanged(SeekBar sb, int p, boolean u) { t.setText(label + ": " + fmt.f(p + min)); }
            public void onStartTrackingTouch(SeekBar sb) { }
            public void onStopTrackingTouch(SeekBar sb) { }
        });
        parent.addView(s, new LinearLayout.LayoutParams(-1, -2));
        return s;
    }

    /** Tlacitko: plne (primary) nebo obrysove. */
    public static Button button(Context c, String label, boolean primary, final Runnable r) {
        float d = dp(c);
        Button b = new Button(c);
        b.setText(label); b.setTextColor(primary ? Color.WHITE : ACCENT); b.setTextSize(13); b.setTypeface(Typeface.DEFAULT_BOLD);
        StateListDrawable sl = new StateListDrawable();
        sl.addState(new int[] { android.R.attr.state_pressed }, round(primary ? 0xFF0D47A1 : 0x334FC3F7, ACCENT, 10 * d, 1.2f * d));
        sl.addState(new int[0], round(primary ? ACCENT_D : 0x00000000, ACCENT, 10 * d, 1.2f * d));
        b.setBackgroundDrawable(sl);
        b.setPadding((int) (14 * d), (int) (8 * d), (int) (14 * d), (int) (8 * d));
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }

    /** Vodorovna rada (tlacitka). */
    public static LinearLayout row(Context c, LinearLayout parent) {
        LinearLayout r = new LinearLayout(c);
        r.setOrientation(LinearLayout.HORIZONTAL);
        r.setGravity(Gravity.CENTER_VERTICAL);
        r.setPadding(0, (int) (8 * dp(c)), 0, 0);
        parent.addView(r);
        return r;
    }

    public static void add(LinearLayout row, View v) {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-2, -2);
        lp.setMargins(0, 0, (int) (8 * dp(row.getContext())), 0);
        row.addView(v, lp);
    }

    public static void toast(Context c, String s) { android.widget.Toast.makeText(c, s, android.widget.Toast.LENGTH_LONG).show(); }

    public static void confirm(Context c, String title, String msg, final Runnable ok) {
        new android.app.AlertDialog.Builder(c).setTitle(title).setMessage(msg).setPositiveButton("Ano", new android.content.DialogInterface.OnClickListener() {
            public void onClick(android.content.DialogInterface d, int w) { ok.run(); } }).setNegativeButton("Zrušit", null).show();
    }

    /** Horni lista panelu: nadpis a tlacitko Zpet. */
    public static LinearLayout header(Context c, LinearLayout root, String title, Runnable back) {
        float d = dp(c);
        LinearLayout h = new LinearLayout(c);
        h.setOrientation(LinearLayout.HORIZONTAL);
        h.setGravity(Gravity.CENTER_VERTICAL);
        h.setBackgroundColor(0xFF101820);
        h.setPadding((int) (14 * d), (int) (10 * d), (int) (10 * d), (int) (10 * d));
        TextView t = new TextView(c);
        t.setText(title); t.setTextColor(TEXT); t.setTextSize(19); t.setTypeface(Typeface.DEFAULT_BOLD);
        h.addView(t, new LinearLayout.LayoutParams(0, -2, 1));
        h.addView(button(c, "Zpět", false, back));
        root.addView(h);
        View line = new View(c);
        line.setBackgroundColor(LINE);
        root.addView(line, new LinearLayout.LayoutParams(-1, Math.max(1, (int) d)));
        return h;
    }
}
