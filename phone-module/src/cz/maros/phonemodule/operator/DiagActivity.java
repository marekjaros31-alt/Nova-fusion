package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.view.Gravity;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Panel Diagnostika: automaticke vyhodnoceni mereni pohybu (MotionDiag v modulu) - duveryhodne / nejiste / chyba,
 * navrh korekce (pulzy na metr, rozchod kol) s potvrzenim, a strazce pasu stopy (rezervy vpred a 45 st vlevo / vpravo).
 * Data: GET /api/diag modulu (1 Hz). Korekce: POST /api/diag/apply k=ppm|track. Vynulovani: POST /api/diag/reset.
 */
public class DiagActivity extends Activity {
    private final Handler h = new Handler();
    private RemoteApi api;
    private float d;
    private String[] urls = new String[0], names = new String[0];
    private int sel = 0;
    private LinearLayout list;
    private TextView head, guard;
    private boolean busy;
    private long lastAt;
    private String sig = "";

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        api = new RemoteApi(h);
        String[] u = getIntent().getStringArrayExtra("urls"), n = getIntent().getStringArrayExtra("names");
        if (u != null) urls = u;
        if (n != null) names = n;
        if (urls.length > 0) api.setBase(urls[0]);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = new LinearLayout(this);
        bar.setGravity(Gravity.CENTER_VERTICAL);
        bar.setBackgroundColor(0xFF1B242C);
        TextView t = new TextView(this); t.setText("  Diagnostika měření"); t.setTextColor(Color.WHITE); t.setTextSize(16); t.setTypeface(Typeface.DEFAULT_BOLD);
        bar.addView(t, new LinearLayout.LayoutParams(0, -2, 1));
        if (urls.length > 1) bar.addView(btn("Modul", 0xFF37474F, new Runnable() { public void run() { pickModule(); } }), new LinearLayout.LayoutParams((int) (90 * d), (int) (46 * d)));
        bar.addView(btn("Vynulovat", 0xFF6D4C41, new Runnable() { public void run() { post("/api/diag/reset", null, "statistiky vynulovány"); } }), new LinearLayout.LayoutParams((int) (110 * d), (int) (46 * d)));
        bar.addView(btn("Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), new LinearLayout.LayoutParams((int) (80 * d), (int) (46 * d)));
        root.addView(bar);
        head = new TextView(this); head.setTextColor(0xFFB0BEC5); head.setTextSize(13); head.setPadding((int) (12 * d), (int) (6 * d), (int) (12 * d), (int) (2 * d));
        head.setText("Měří se samo při každé jízdě: úsek mezi dvěma zastaveními (robot stojí ≥ 1 s) se porovná s SLAM. Pro rychlé změření: jeď rovně ~1 m a zastav, pak se otoč o 90–360° a zastav, 3× opakuj.");
        root.addView(head);
        guard = new TextView(this); guard.setTextColor(0xFFFFE082); guard.setTextSize(14); guard.setPadding((int) (12 * d), (int) (4 * d), (int) (12 * d), (int) (4 * d)); guard.setBackgroundColor(0xFF15202A);
        root.addView(guard);
        ScrollView sv = new ScrollView(this);
        list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL); list.setPadding((int) (8 * d), (int) (4 * d), (int) (8 * d), (int) (8 * d));
        sv.addView(list);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
    }

    @Override protected void onResume() { super.onResume(); h.post(poll); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(poll); }

    private final Runnable poll = new Runnable() {
        public void run() {
            if (!busy && urls.length > 0) {
                busy = true;
                api.getFrom(urls[sel], "/api/diag", 2000, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                    busy = false;
                    if (o != null && o.has("items")) { lastAt = SystemClock.uptimeMillis(); render(o); }
                    else if (SystemClock.uptimeMillis() - lastAt > 4000) guard.setText(urls.length == 0 ? "Žádný modul" : "Modul neodpovídá" + (err != null ? " (" + err + ")" : "") + " – je v modulu MAROS Phone 1.84+?");
                } });
            } else if (urls.length == 0) guard.setText("Žádný modul. Otevři panel z Operátora s připojeným modulem.");
            h.postDelayed(this, 1000);
        }
    };

    private static String rs(int mm) { return mm < 0 ? "volno" : mm + " mm"; }

    private void render(JSONObject o) {
        JSONObject g = o.optJSONObject("guard");
        if (g != null) {
            double cm = g.optDouble("collideM", -1);
            guard.setText(String.format(Locale.US, "Pás stopy%s: rezerva vpřed %s · 45° vlevo %s · 45° vpravo %s · rychlost %d %%%s · objížďky %d",
                    g.optBoolean("active") ? "" : " (navigace nejede)", rs(g.optInt("front", -1)), rs(g.optInt("left45", -1)), rs(g.optInt("right45", -1)), g.optInt("speed", 100),
                    cm >= 0 ? String.format(Locale.US, " · HROZÍ KOLIZE za %.2f m", cm) : "", g.optInt("detours")));
        }
        JSONArray a = o.optJSONArray("items");
        if (a == null) return;
        String s = a.toString();
        if (s.equals(sig)) return;                               // bez zmeny neprekreslovat (tlacitka by blikala)
        sig = s;
        list.removeAllViews();
        for (int i = 0; i < a.length(); i++) {
            final JSONObject it = a.optJSONObject(i);
            int lv = it.optInt("level");
            int col = lv == 1 ? 0xFF2E7D32 : lv == 2 ? 0xFFF9A825 : lv == 3 ? 0xFFC62828 : 0xFF546E7A;
            LinearLayout card = new LinearLayout(this); card.setOrientation(LinearLayout.VERTICAL); card.setBackgroundColor(0xFF15202A);
            card.setPadding((int) (10 * d), (int) (6 * d), (int) (10 * d), (int) (6 * d));
            LinearLayout top = new LinearLayout(this); top.setGravity(Gravity.CENTER_VERTICAL);
            TextView nm = new TextView(this); nm.setText(it.optString("name")); nm.setTextColor(Color.WHITE); nm.setTextSize(15); nm.setTypeface(Typeface.DEFAULT_BOLD);
            top.addView(nm, new LinearLayout.LayoutParams(0, -2, 1));
            TextView lb = new TextView(this); lb.setText(" " + it.optString("levelText").toUpperCase(Locale.getDefault()) + " "); lb.setTextColor(Color.WHITE); lb.setTextSize(12); lb.setTypeface(Typeface.DEFAULT_BOLD); lb.setBackgroundColor(col);
            top.addView(lb);
            card.addView(top);
            TextView tx = new TextView(this); tx.setText(it.optString("text")); tx.setTextColor(0xFFCFD8DC); tx.setTextSize(13);
            card.addView(tx);
            if (it.has("fix")) {
                final String k = it.optString("fix");
                final double cur = it.optDouble("cur"), nw = it.optDouble("new");
                Button fb = btn(String.format(Locale.US, "Použít korekci: %s %.1f → %.1f", k.equals("ppm") ? "pulzy/m" : "rozchod mm", cur, nw), 0xFF1565C0, new Runnable() { public void run() { confirmFix(k, cur, nw); } });
                card.addView(fb, new LinearLayout.LayoutParams(-1, (int) (44 * d)));
            }
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.setMargins(0, (int) (4 * d), 0, 0);
            View strip = new View(this); strip.setBackgroundColor(col);
            LinearLayout row = new LinearLayout(this);
            row.addView(strip, new LinearLayout.LayoutParams((int) (5 * d), -1));
            row.addView(card, new LinearLayout.LayoutParams(0, -2, 1));
            list.addView(row, lp);
        }
    }

    private void confirmFix(final String k, double cur, double nw) {
        new AlertDialog.Builder(this).setTitle("Použít korekci?")
                .setMessage(String.format(Locale.US, "%s: %.1f → %.1f (%+.1f %%)\n\nHodnota se uloží do podvozku a měření této veličiny začne znovu – po pár jízdách se ukáže, jestli korekce sedí.",
                        k.equals("ppm") ? "Pulzy na metr" : "Rozchod kol [mm]", cur, nw, (nw / cur - 1) * 100))
                .setPositiveButton("Uložit do podvozku", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                    Map<String, String> q = new HashMap<String, String>(); q.put("k", k); post("/api/diag/apply", q, "korekce uložena"); } })
                .setNegativeButton("Zrušit", null).show();
    }

    private void post(String path, Map<String, String> q, final String ok) {
        if (urls.length == 0) return;
        api.postTo(urls[sel], path, q == null ? new HashMap<String, String>() : q, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            Toast.makeText(DiagActivity.this, o != null ? ok + (o.has("applied") ? ": " + o.optString("applied") : "") : "Nepovedlo se: " + err, Toast.LENGTH_LONG).show();
            sig = "";
        } });
    }

    private void pickModule() {
        new AlertDialog.Builder(this).setTitle("Modul").setItems(names.length == urls.length ? names : urls, new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { sel = w; sig = ""; } }).show();
    }

    private Button btn(String t, int bg, final Runnable r) {
        Button b = new Button(this); b.setText(t); b.setTextColor(Color.WHITE); b.setBackgroundColor(bg); b.setTextSize(13);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
}
