package cz.maros.phonemodule.compat;

import android.app.Activity;
import android.graphics.Color;
import android.graphics.Typeface;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

/** Malé UI pomůcky pro panely v balíčku compat (zrcadlí RadioNet, aby je compat kód nemusel brát z operator). */
final class Ui {
    private Ui() { }

    static Button btn(Activity a, String t, int bg, final Runnable r) {
        Button b = new Button(a); b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(bg); b.setPadding(6, 0, 6, 0);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    static TextView tv(Activity a, String s, int col, int sz, boolean bold) {
        TextView t = new TextView(a); t.setText(s); t.setTextColor(col); t.setTextSize(sz); if (bold) t.setTypeface(Typeface.DEFAULT_BOLD);
        t.setPadding(0, (int) (2 * a.getResources().getDisplayMetrics().density), 0, 0); return t;
    }
    static LinearLayout bar(Activity a, String title) {
        float d = a.getResources().getDisplayMetrics().density;
        LinearLayout bar = new LinearLayout(a); bar.setGravity(Gravity.CENTER_VERTICAL); bar.setBackgroundColor(0xFF1B242C); bar.setMinimumHeight((int) (48 * d));
        TextView t = new TextView(a); t.setText("  " + title); t.setTextColor(Color.WHITE); t.setTextSize(16); t.setTypeface(Typeface.DEFAULT_BOLD);
        bar.addView(t, new LinearLayout.LayoutParams(0, -2, 1));
        return bar;
    }
    static LinearLayout.LayoutParams fixed(Activity a, int dpW) { float d = a.getResources().getDisplayMetrics().density; return new LinearLayout.LayoutParams((int) (dpW * d), (int) (46 * d)); }
    static String age(long s) { if (s < 0) return "?"; if (s < 90) return s + " s"; if (s < 5400) return (s / 60) + " min"; if (s < 172800) return (s / 3600) + " h"; return (s / 86400) + " d"; }
}
