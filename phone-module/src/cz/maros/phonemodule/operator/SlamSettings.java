package cz.maros.phonemodule.operator;

import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Handler;
import android.widget.CheckBox;
import android.widget.LinearLayout;
import android.widget.RadioButton;
import android.widget.RadioGroup;
import android.widget.ScrollView;
import android.widget.SeekBar;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONObject;

import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.net.URLEncoder;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Nastavení SLAM modulu v panelu SLAM aplikace operátora (stejné parametry jako „Pokročilé ovládání SLAM“ ve webu modulu).
 * Hlavní volby nahoře (zdroj kurzu, kompas, fúze, mapa), jemné ladění párování skenů a zápisu mapy pod „Pokročilé“.
 * Odesílá se jen to, co se změnilo, jedním POST /api/slam.
 */
final class SlamSettings {
    private SlamSettings() { }

    /** Posuvník: klíč, popis, min, max, krok, jednotka. */
    private static final Object[][] ADV = {
            { "thRange", "Hledání ± otočení", 1.0, 30.0, 1.0, "°" },
            { "tRange", "Hledání ± posun", 0.05, 1.0, 0.05, "m" },
            { "thStep", "Krok hledání otočení", 0.5, 5.0, 0.5, "°" },
            { "tStep", "Krok hledání posunu", 0.02, 0.2, 0.01, "m" },
            { "accept", "Práh shody pro přijetí skenu", 0.0, 0.6, 0.01, "" },
            { "minMm", "LiDAR od", 50.0, 1000.0, 10.0, "mm" },
            { "maxMm", "LiDAR do", 1000.0, 16000.0, 500.0, "mm" },
            { "insMove", "Zápis do mapy po posunu", 0.01, 0.5, 0.01, "m" },
            { "insTurn", "Zápis do mapy po otočení", 0.5, 15.0, 0.5, "°" },
            { "occ", "Váha zásahu (log-odds)", 5.0, 300.0, 5.0, "" },
            { "free", "Váha volna (log-odds)", 1.0, 200.0, 1.0, "" },
            { "sigma", "Šum skenu σ (0 = automaticky)", 0.0, 0.3, 0.01, "m" },
            { "fastTurn", "Nezapisovat při otáčení nad", 10.0, 360.0, 10.0, "°/s" },
            { "rate", "Nejvýš skenů za sekundu (0 = všechny)", 0.0, 10.0, 0.5, "/s" },
    };

    static void show(final Context ctx, final String base, final JSONObject slam, final Handler h) {
        final float d = ctx.getResources().getDisplayMetrics().density;
        final JSONObject p = slam != null && slam.optJSONObject("params") != null ? slam.optJSONObject("params") : new JSONObject();
        final Map<String, String> orig = new LinkedHashMap<String, String>(), cur = new LinkedHashMap<String, String>();
        final LinearLayout l = new LinearLayout(ctx); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (18 * d), (int) (6 * d), (int) (18 * d), (int) (6 * d));

        if (slam != null && slam.has("headingSrc")) note(l, ctx, d, "Teď: " + slam.optString("headingSrc"));
        head(l, ctx, d, "Kurz robota");
        final String[] hv = { "auto", "chassis", "module", "bridge", "none" };
        final String[] hl = { "Automaticky – kompas podvozku, jinak modulu; z LiDAR Bridge jen gyro (doporučeno)", "IMU podvozku", "Kompas telefonu modulu",
                "IMU LiDAR Bridge vč. kompasu (jen kalibrovaný, motor ho ruší)", "Bez kompasu – kurz jen ze skenů" };
        radio(l, ctx, "heading", hv, hl, p.optString("heading", "auto"), orig, cur);
        check(l, ctx, "gyro", "Gyroskop (bridge / modul) pro otočení mezi skeny", p.optBoolean("gyro", true), orig, cur);
        slider(l, ctx, d, "compassW", "Váha kompasu (jak silně táhne mapu k severu; 0 = vůbec)", 0, 0.02, 0.001, "", p.optDouble("compassW", 0.004), orig, cur);

        head(l, ctx, d, "Pohyb a mapa");
        check(l, ctx, "fuse", "Fúze s odometrií podvozku a kamerou (Vize)", p.optBoolean("fuse", true), orig, cur);
        slider(l, ctx, d, "odoFix", "Korekce odometrie podvozku ze SLAM (podíl na sken; 0 = vypnuto)", 0, 1, 0.05, "", p.optDouble("odoFix", 0.6), orig, cur);
        check(l, ctx, "sharp", "Ostré stěny při opakovaných průjezdech", p.optBoolean("sharp", true), orig, cur);
        check(l, ctx, "lock", "Zdi z plánu domu pevné (lidar je nepřepisuje)", p.optBoolean("lock", true), orig, cur);
        String rv = String.format(Locale.US, "%.3f", p.optDouble("res", 0.05)).replaceAll("0+$", "");
        radio(l, ctx, "res", new String[] { "0.025", "0.05", "0.1" }, new String[] { "Rozlišení 2,5 cm (mapa do 25 m)", "Rozlišení 5 cm (do 51 m, doporučeno)", "Rozlišení 10 cm (do 102 m)" },
                rv.endsWith(".") ? rv.substring(0, rv.length() - 1) : rv, orig, cur);
        note(l, ctx, d, "Změna rozlišení začne novou mapu.");

        final LinearLayout adv = new LinearLayout(ctx); adv.setOrientation(LinearLayout.VERTICAL); adv.setVisibility(android.view.View.GONE);
        final TextView ah = head(l, ctx, d, "▸ Pokročilé – párování skenů a zápis mapy");
        ah.setOnClickListener(new android.view.View.OnClickListener() { public void onClick(android.view.View v) {
            boolean on = adv.getVisibility() != android.view.View.VISIBLE; adv.setVisibility(on ? android.view.View.VISIBLE : android.view.View.GONE);
            ah.setText((on ? "▾" : "▸") + " Pokročilé – párování skenů a zápis mapy");
        } });
        for (Object[] a : ADV) slider(adv, ctx, d, (String) a[0], (String) a[1], (Double) a[2], (Double) a[3], (Double) a[4], (String) a[5], p.optDouble((String) a[0], (Double) a[2]), orig, cur);
        l.addView(adv);

        ScrollView sv = new ScrollView(ctx); sv.addView(l);
        new AlertDialog.Builder(ctx).setTitle("Nastavení SLAM").setView(sv)
                .setPositiveButton("Použít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                    StringBuilder q = new StringBuilder();
                    for (Map.Entry<String, String> e : cur.entrySet()) {
                        if (e.getValue().equals(orig.get(e.getKey()))) continue;
                        try { q.append(q.length() > 0 ? "&" : "").append(e.getKey()).append('=').append(URLEncoder.encode(e.getValue(), "UTF-8")); } catch (Exception ignored) { }
                    }
                    if (q.length() == 0) { Toast.makeText(ctx, "Beze změny", Toast.LENGTH_SHORT).show(); return; }
                    send(ctx, base, q.toString(), "Nastavení SLAM uloženo v modulu", h);
                } })
                .setNeutralButton("Výchozí", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) { send(ctx, base, "defaults=1", "SLAM: výchozí nastavení", h); } })
                .setNegativeButton("Zrušit", null).show();
    }

    static void send(final Context ctx, final String base, final String q, final String ok, final Handler h) {
        new Thread(new Runnable() { public void run() {
            String err = null;
            try {
                HttpURLConnection c = (HttpURLConnection) new URL(base + "/api/slam?" + q).openConnection();
                c.setConnectTimeout(3000); c.setReadTimeout(6000); c.setRequestMethod("POST"); c.setDoOutput(true); c.setFixedLengthStreamingMode(0);
                OutputStream o = c.getOutputStream(); o.close();
                int code = c.getResponseCode(); c.disconnect();
                if (code >= 400) err = "HTTP " + code;
            } catch (Exception e) { err = e.getMessage(); }
            final String e2 = err;
            h.post(new Runnable() { public void run() { Toast.makeText(ctx, e2 == null ? ok : "Modul neodpověděl: " + e2, Toast.LENGTH_LONG).show(); } });
        } }).start();
    }

    private static TextView head(LinearLayout l, Context ctx, float d, String s) {
        TextView t = new TextView(ctx); t.setText(s); t.setTextSize(15); t.setTypeface(Typeface.DEFAULT_BOLD); t.setTextColor(0xFFFFB300);
        t.setPadding(0, (int) (14 * d), 0, (int) (4 * d)); l.addView(t); return t;
    }
    private static void note(LinearLayout l, Context ctx, float d, String s) {
        TextView t = new TextView(ctx); t.setText(s); t.setTextSize(12); t.setTextColor(0xFF90A4AE); t.setPadding(0, (int) (2 * d), 0, 0); l.addView(t);
    }
    private static void check(LinearLayout l, Context ctx, final String k, String label, boolean v, Map<String, String> orig, final Map<String, String> cur) {
        final CheckBox cb = new CheckBox(ctx); cb.setText(label); cb.setChecked(v); l.addView(cb);
        orig.put(k, v ? "1" : "0"); cur.put(k, v ? "1" : "0");
        cb.setOnCheckedChangeListener(new android.widget.CompoundButton.OnCheckedChangeListener() { public void onCheckedChanged(android.widget.CompoundButton b, boolean c) { cur.put(k, c ? "1" : "0"); } });
    }
    private static void radio(LinearLayout l, Context ctx, final String k, final String[] vals, String[] labels, String v, Map<String, String> orig, final Map<String, String> cur) {
        RadioGroup g = new RadioGroup(ctx);
        int sel = 0; for (int i = 0; i < vals.length; i++) if (vals[i].equals(v)) sel = i;
        for (int i = 0; i < vals.length; i++) { RadioButton b = new RadioButton(ctx); b.setText(labels[i]); b.setId(1000 + i); g.addView(b); }
        g.check(1000 + sel);
        orig.put(k, vals[sel]); cur.put(k, vals[sel]);
        g.setOnCheckedChangeListener(new RadioGroup.OnCheckedChangeListener() { public void onCheckedChanged(RadioGroup gr, int id) { int i = id - 1000; if (i >= 0 && i < vals.length) cur.put(k, vals[i]); } });
        l.addView(g);
    }
    private static void slider(LinearLayout l, Context ctx, float d, final String k, final String label, final double min, final double max, final double step, final String unit, double v,
                               Map<String, String> orig, final Map<String, String> cur) {
        final TextView t = new TextView(ctx); t.setTextColor(Color.WHITE); t.setTextSize(13); t.setPadding(0, (int) (8 * d), 0, 0); l.addView(t);
        final SeekBar sb = new SeekBar(ctx);
        final int n = (int) Math.round((max - min) / step);
        sb.setMax(n); sb.setProgress((int) Math.round((Math.max(min, Math.min(max, v)) - min) / step)); l.addView(sb);
        final String fmt = step >= 1 ? "%.0f" : step >= 0.1 ? "%.1f" : step >= 0.01 ? "%.2f" : "%.3f";
        String s0 = String.format(Locale.US, fmt, min + sb.getProgress() * step);
        orig.put(k, s0); cur.put(k, s0);
        t.setText(label + ": " + s0 + (unit.length() > 0 ? " " + unit : ""));
        sb.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            public void onProgressChanged(SeekBar s, int pr, boolean u) { String vs = String.format(Locale.US, fmt, min + pr * step); cur.put(k, vs); t.setText(label + ": " + vs + (unit.length() > 0 ? " " + unit : "")); }
            public void onStartTrackingTouch(SeekBar s) { }
            public void onStopTrackingTouch(SeekBar s) { }
        });
    }
}
