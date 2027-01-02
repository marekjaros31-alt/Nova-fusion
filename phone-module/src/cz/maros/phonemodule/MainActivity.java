package cz.maros.phonemodule;

import android.app.Activity;
import android.content.Intent;
import android.os.Bundle;
import android.os.Handler;
import android.provider.Settings;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import cz.maros.phonemodule.compat.Bar;
import cz.maros.phonemodule.compat.Btn;
import cz.maros.phonemodule.compat.Grid;
import cz.maros.phonemodule.compat.Icon;
import cz.maros.phonemodule.compat.Look;
import cz.maros.phonemodule.operator.OperatorActivity;

import org.json.JSONObject;

/**
 * On-phone status screen. Asks for permissions once (Android 6+), then the
 * module runs in ModuleService. On Android 2.3 nothing needs to be allowed.
 */
public class MainActivity extends Activity {

    private static final int REQ_PERMS = 1;

    private TextView url, state;
    private LinearLayout checks, rows;
    private View bFiles, bInstall, bBattery;
    private final Handler h = new Handler();

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);

        // this phone was last used as an operator: go straight there
        if ("operator".equals(getSharedPreferences(OperatorActivity.PREFS, MODE_PRIVATE).getString("mode", "module"))) {
            startActivity(new Intent(this, OperatorActivity.class));
            finish();
            return;
        }

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        int pad = dp(12);
        root.setPadding(pad, dp(4), pad, dp(20));

        // adresa webového GUI: to hlavní na obrazovce modulu
        LinearLayout hero = card(root);
        state = text("Startuji…", 13, Look.WARN, true); hero.addView(state);
        url = text("…", 24, Look.TEXT, true);
        url.setPadding(0, dp(6), 0, dp(2));
        hero.addView(url);
        hero.addView(text("Otevři tuto adresu v prohlížeči na PC (stejná Wi-Fi)", 13, Look.DIM, false));

        // permissions that need a system settings screen (only shown when missing)
        checks = new LinearLayout(this);
        checks.setOrientation(LinearLayout.VERTICAL);
        bFiles = settingsButton("Povolit přístup k souborům", "Aby webové GUI vidělo celou SD kartu", Compat.allFilesIntent(this));
        bInstall = settingsButton("Povolit instalaci APK", "Aktualizace modulu z webového GUI", Compat.unknownSourcesIntent(this));
        bBattery = settingsButton("Vypnout omezení baterie", "Aby modul běžel stále i se zhasnutým displejem", Compat.batteryIntent(this));
        checks.addView(bFiles);
        checks.addView(bInstall);
        checks.addView(bBattery);
        root.addView(checks);

        rows = card(root);

        root.addView(Look.section(this, "Akce"));
        Grid g = new Grid(this, 150, 88, 4);
        g.addView(tile("drone", "Režim Operátor", new View.OnClickListener() {
            public void onClick(View v) {
                // potvrzení: omylem ťuknuté tlačítko by zastavilo modul na robotu (kamera, SLAM, navigace)
                new android.app.AlertDialog.Builder(MainActivity.this).setTitle("Přepnout na operátora?")
                        .setMessage("Tento telefon přestane být modulem robota: zastaví se kamera, SLAM, navigace i webové GUI. Zpět: v operátoru Panely → Aplikace → „Přepnout na režim Modul“.")
                        .setPositiveButton("Přepnout", new android.content.DialogInterface.OnClickListener() { public void onClick(android.content.DialogInterface d, int w) {
                            getSharedPreferences(OperatorActivity.PREFS, MODE_PRIVATE).edit().putString("mode", "operator").commit();
                            stopService(new Intent(MainActivity.this, ModuleService.class));
                            startActivity(new Intent(MainActivity.this, OperatorActivity.class));
                            finish();
                        } }).setNegativeButton("Zůstat modulem", null).show();
            }
        }));
        g.addView(tile("cube", "Simulace 3D", new View.OnClickListener() {
            public void onClick(View v) {
                new android.app.AlertDialog.Builder(MainActivity.this).setTitle("Spustit simulaci na modulu?")
                        .setMessage("Simulace 3D vytíží procesor modulu (zpomalí kameru a SLAM) a hraje zvuk motorů. Patří spíš do telefonu operátora.")
                        .setPositiveButton("Spustit bez zvuku", new android.content.DialogInterface.OnClickListener() { public void onClick(android.content.DialogInterface d, int w) {
                            startActivity(new Intent(MainActivity.this, cz.maros.phonemodule.operator.SimActivity.class).putExtra("mute", true));
                        } }).setNegativeButton("Zrušit", null).show();
            }
        }));
        g.addView(tile("wifi", "Nastavení Wi-Fi", new View.OnClickListener() {
            public void onClick(View v) { startActivity(new Intent(Settings.ACTION_WIFI_SETTINGS)); }
        }));
        Btn stop = tile("power", "Zastavit modul", new View.OnClickListener() {
            public void onClick(View v) {
                stopService(new Intent(MainActivity.this, ModuleService.class));
                finish();
            }
        });
        stop.setBackgroundColor(0xFFB71C1C); g.addView(stop);
        root.addView(g, new LinearLayout.LayoutParams(-1, -2));

        LinearLayout all = new LinearLayout(this); all.setOrientation(LinearLayout.VERTICAL); all.setBackgroundColor(Look.BG);
        Bar bar = new Bar(this); bar.title("MAROS Phone"); all.addView(bar);
        ScrollView sv = new ScrollView(this);
        sv.addView(root);
        all.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(all);

        String[] missing = Compat.missingRuntime(this);
        if (missing.length > 0) Compat.requestRuntime(this, missing, REQ_PERMS);
        startModule();
    }

    /** Android 6+ callback (no @Override: compiled against Android 2.3). */
    public void onRequestPermissionsResult(int code, String[] perms, int[] results) {
        // camera / location types of the service must be re-declared now
        ModuleService s = ModuleService.get();
        if (s != null) s.refreshForeground();
        else startModule();
    }

    private void startModule() {
        Compat.startService(this, new Intent(this, ModuleService.class));
    }

    private LinearLayout card(LinearLayout parent) {
        LinearLayout k = new LinearLayout(this); k.setOrientation(LinearLayout.VERTICAL); k.setPadding(dp(16), dp(14), dp(16), dp(14)); Look.card(k);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.topMargin = dp(10); parent.addView(k, lp); return k;
    }
    private Btn tile(String icon, String label, View.OnClickListener l) {
        Btn b = Look.tile(this, icon, label, 28, null); b.setPadding(0, dp(12), 0, dp(6)); b.setTextSize(13); b.setOnClickListener(l); return b;
    }

    /** Chybějící povolení: karta s vysvětlením, klepnutí otevře příslušné nastavení telefonu. */
    private View settingsButton(String label, String why, final Intent target) {
        LinearLayout k = new LinearLayout(this); k.setGravity(Gravity.CENTER_VERTICAL); k.setPadding(dp(14), dp(10), dp(14), dp(10));
        k.setBackgroundDrawable(Look.press(this, 0xFF2A2312, 0xFF7A5A12, 12, 0, 0)); k.setPadding(dp(14), dp(10), dp(14), dp(10));
        android.widget.ImageView i = new android.widget.ImageView(this); i.setImageDrawable(new Icon(this, "warn", 26, Look.WARN)); k.addView(i);
        LinearLayout tx = new LinearLayout(this); tx.setOrientation(LinearLayout.VERTICAL); tx.setPadding(dp(14), 0, 0, 0);
        tx.addView(text(label, 15, Look.TEXT, true)); tx.addView(text(why, 12, Look.DIM, false)); k.addView(tx, new LinearLayout.LayoutParams(0, -2, 1));
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.topMargin = dp(8); k.setLayoutParams(lp);
        k.setVisibility(View.GONE);
        k.setOnClickListener(new View.OnClickListener() {
            public void onClick(View v) {
                if (target == null) return;
                try { startActivity(target); }
                catch (Throwable e) { startActivity(new Intent(Settings.ACTION_SETTINGS)); }
            }
        });
        return k;
    }

    /** Řádky stavu (popis vlevo, hodnota vpravo); pohledy se používají znovu, mění se jen text. */
    private int rowN;
    private void row(String name, String val, int col) {
        LinearLayout r;
        if (rowN < rows.getChildCount()) r = (LinearLayout) rows.getChildAt(rowN);
        else {
            r = new LinearLayout(this); r.setPadding(0, dp(5), 0, dp(5));
            r.addView(text("", 14, Look.DIM, false), new LinearLayout.LayoutParams(dp(96), -2)); r.addView(text("", 14, Look.TEXT, false), new LinearLayout.LayoutParams(0, -2, 1)); rows.addView(r);
        }
        rowN++; r.setVisibility(View.VISIBLE); set((TextView) r.getChildAt(0), name); TextView v = (TextView) r.getChildAt(1); set(v, val); v.setTextColor(col);
    }
    private static void set(TextView t, String s) { if (!s.equals(t.getText().toString())) t.setText(s); }

    private TextView text(String s, int sp, int color, boolean bold) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(TypedValue.COMPLEX_UNIT_SP, sp);
        t.setTextColor(color);
        t.setGravity(Gravity.LEFT);
        if (bold) t.setTypeface(Look.medium());
        return t;
    }

    private int dp(int v) {
        return Math.round(v * getResources().getDisplayMetrics().density);
    }

    private void updateChecks() {
        bFiles.setVisibility(Compat.allFiles() ? View.GONE : View.VISIBLE);
        bInstall.setVisibility(Compat.canInstall(this) ? View.GONE : View.VISIBLE);
        bBattery.setVisibility(Compat.ignoringBattery(this) ? View.GONE : View.VISIBLE);
    }

    private final Runnable refresh = new Runnable() {
        public void run() {
            ModuleService s = ModuleService.get();
            rowN = 0;
            if (s == null) {
                set(state, "Startuji…"); state.setTextColor(Look.WARN); set(url, "…");
            } else {
                boolean err = s.httpError.length() > 0;
                set(state, err ? "Web neběží" : "Modul běží"); state.setTextColor(err ? 0xFFFF7A78 : 0xFF66D08F);
                set(url, s.url());
                try {
                    JSONObject st = s.router.status();
                    JSONObject bat = st.optJSONObject("battery");
                    JSONObject wifi = st.optJSONObject("wifi");
                    JSONObject cam = st.optJSONObject("cam");
                    JSONObject gps = st.optJSONObject("gps");
                    JSONObject perm = st.optJSONObject("perm");
                    final int T = Look.TEXT, W = Look.WARN, E = 0xFFFF7A78;
                    if (perm != null && (!perm.optBoolean("camera") || !perm.optBoolean("location")))
                        row("Oprávnění", "chybí " + (perm.optBoolean("camera") ? "" : "kamera ") + (perm.optBoolean("location") ? "" : "poloha"), E);
                    if (err) row("Chyba webu", s.httpError, E);
                    if (wifi != null) row("Wi-Fi", wifi.optString("ssid").replace("\"", "") + " · " + wifi.optInt("rssi") + " dBm", wifi.optInt("rssi") < -75 ? W : T);
                    if (bat != null) row("Baterie", bat.optInt("pct") + " % · " + bat.optDouble("tempC") + " °C" + (bat.optString("plugged").length() > 0 ? " · " + bat.optString("plugged") : ""), bat.optInt("pct") < 20 ? W : T);
                    if (cam != null) {
                        boolean run = cam.optBoolean("running");
                        row("Kamera", run ? cam.optInt("w") + " × " + cam.optInt("h") + " · " + cam.optDouble("fps") + " fps" : "spí, zapne se sama", run ? T : Look.DIM);
                        if (cam.optString("error").length() > 0) row("Chyba kamery", cam.optString("error"), E);
                    }
                    if (gps != null) row("GPS", (gps.optBoolean("enabled") ? (gps.optBoolean("fix") ? "poloha známá" : "hledá") : "vypnuto v nastavení")
                            + " · " + gps.optInt("satsUsed") + "/" + gps.optInt("satsSeen") + " satelitů", gps.optBoolean("enabled") ? T : W);
                    row("Připojeno", st.optInt("streams") + "× obraz · " + st.optInt("httpConn") + "× web", T);
                    String inst = st.optString("install");
                    if (inst.length() > 0) row("Instalace", inst, T);
                } catch (Exception e) {
                    row("Chyba", String.valueOf(e), 0xFFFF7A78);
                }
                row("Verze", s.version, Look.TEXT);
            }
            for (int i = rowN; i < rows.getChildCount(); i++) rows.getChildAt(i).setVisibility(View.GONE);
            updateChecks();
            h.postDelayed(this, 1000);
        }
    };

    @Override
    protected void onResume() {
        super.onResume();
        if (url == null) return;
        ModuleService s = ModuleService.get();
        if (s != null) s.refreshForeground();
        h.post(refresh);
    }

    @Override
    protected void onPause() {
        super.onPause();
        h.removeCallbacks(refresh);
    }
}
