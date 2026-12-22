package cz.maros.phonemodule.operator;

import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.text.Editable;
import android.text.InputType;
import android.text.TextWatcher;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.SeekBar;
import android.widget.TextView;

import org.json.JSONObject;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Rozměr podvozku (délka, šířka -> poloměr pro průjezd navigací, ChassisSize) a rychlost autonomie 10-300 % (nad 100 % overdrive).
 * Stejný dialog pro panel operátora (reálný modul), simulaci reálného robota i virtuální robot / RC auto. Výsledek = parametry /api/nav.
 */
public final class ChassisSpeedDialog {
    public interface Done { void save(Map<String, String> q); }
    private ChassisSpeedDialog() {}

    public static void show(final Context ctx, JSONObject pr, final boolean car, String who, final Done done) {
        final float d = ctx.getResources().getDisplayMetrics().density;
        LinearLayout l = new LinearLayout(ctx); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (18 * d), (int) (6 * d), (int) (18 * d), 0);
        final double margin = pr != null ? pr.optDouble("margin", 0.12) : 0.12;
        double len = pr != null ? pr.optDouble("len", 0) : 0, wid = pr != null ? pr.optDouble("wid", 0) : 0, ovd = pr != null ? pr.optDouble("ovd", 1) : 1;
        if (!(len > 0) || !(wid > 0)) { len = car ? 0.45 : 0.35; wid = car ? 0.20 : 0.30; }
        TextView t1 = new TextView(ctx); t1.setText(car ? "RC auto – délka × šířka [m] (karoserie včetně kol a nárazníku)" : "Robot – délka × šířka [m] (celý obrys včetně kol a lidaru)"); l.addView(t1);
        LinearLayout row = new LinearLayout(ctx); row.setOrientation(LinearLayout.HORIZONTAL);
        final EditText eL = num(ctx, len, "délka"), eW = num(ctx, wid, "šířka");
        row.addView(eL, new LinearLayout.LayoutParams(0, -2, 1)); TextView x = new TextView(ctx); x.setText("  ×  "); row.addView(x); row.addView(eW, new LinearLayout.LayoutParams(0, -2, 1));
        l.addView(row);
        final TextView info = new TextView(ctx); info.setPadding(0, (int) (4 * d), 0, (int) (10 * d)); l.addView(info);
        final TextView sl = new TextView(ctx); l.addView(sl);
        final SeekBar sb = new SeekBar(ctx); sb.setMax(58); sb.setProgress((int) Math.round((Math.max(0.1, Math.min(3, ovd)) * 100 - 10) / 5)); l.addView(sb);
        final TextView warn = new TextView(ctx); warn.setTextSize(12); l.addView(warn);
        final Runnable upd = new Runnable() { public void run() {
            double a = parse(eL), b = parse(eW), r = cz.maros.phonemodule.ChassisSize.radius(a, b, car);
            info.setText(Double.isNaN(r) ? "Zadej délku i šířku (víc než 5 cm)" : String.format(Locale.US, "Poloměr pro navigaci %.2f m · projede mezerou od %.2f m (rezerva %.0f cm)%s",
                r, cz.maros.phonemodule.ChassisSize.gap(r, margin), margin * 100, car ? " · auto se neotáčí na místě" : " · otočka na místě"));
            int pct = 10 + sb.getProgress() * 5;
            sl.setText(String.format(Locale.US, "Rychlost v autonomním režimu: %d %%%s", pct, pct > 100 ? "  (OVERDRIVE)" : pct < 100 ? "  (zpomaleno)" : ""));
            sl.setTextColor(pct > 200 ? 0xFFFF5252 : pct > 100 ? 0xFFFFAB40 : 0xFFE0E0E0);
            warn.setText(pct > 100 ? "Nad 100 % dostane podvozek víc výkonu než při ručním řízení (až plný výkon ESC / motorů). Brzdná dráha a setrvačnost rostou – navigace víc brzdí před překážkou, v úzkých místech jede dál pomalu. Ruční řízení se nemění." : "100 % = rychlost z nastavení úloh. Platí jen pro autonomní jízdu.");
        } };
        TextWatcher tw = new TextWatcher() { public void beforeTextChanged(CharSequence s, int a, int b, int c) {} public void onTextChanged(CharSequence s, int a, int b, int c) {} public void afterTextChanged(Editable e) { upd.run(); } };
        eL.addTextChangedListener(tw); eW.addTextChangedListener(tw);
        sb.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() { public void onProgressChanged(SeekBar s, int p, boolean u) { upd.run(); } public void onStartTrackingTouch(SeekBar s) {} public void onStopTrackingTouch(SeekBar s) {} });
        upd.run();
        android.widget.ScrollView sv = new android.widget.ScrollView(ctx); sv.addView(l);
        new AlertDialog.Builder(ctx).setTitle("Podvozek a rychlost – " + who).setView(sv).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            Map<String, String> q = new HashMap<String, String>();
            double a = parse(eL), b = parse(eW);
            if (a > 0.05 && b > 0.05) { q.put("len", String.format(Locale.US, "%.3f", a)); q.put("wid", String.format(Locale.US, "%.3f", b)); }
            q.put("ovd", String.format(Locale.US, "%.2f", (10 + sb.getProgress() * 5) / 100.0));
            done.save(q);
        } }).setNegativeButton("Zrušit", null).show();
    }
    private static EditText num(Context c, double v, String hint) {
        EditText e = new EditText(c); e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL); e.setHint(hint); e.setText(String.format(Locale.US, "%.2f", v)); return e;
    }
    private static double parse(EditText e) { try { return Double.parseDouble(e.getText().toString().trim().replace(',', '.')); } catch (Exception ex) { return Double.NaN; } }
}
