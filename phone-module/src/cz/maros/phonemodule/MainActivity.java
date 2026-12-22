package cz.maros.phonemodule;

import android.app.Activity;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.provider.Settings;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import cz.maros.phonemodule.operator.OperatorActivity;

import org.json.JSONObject;

/**
 * On-phone status screen. Asks for permissions once (Android 6+), then the
 * module runs in ModuleService. On Android 2.3 nothing needs to be allowed.
 */
public class MainActivity extends Activity {

    private static final int REQ_PERMS = 1;

    private TextView url, info;
    private LinearLayout checks;
    private Button bFiles, bInstall, bBattery;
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
        root.setBackgroundColor(Color.BLACK);
        int pad = dp(14);
        root.setPadding(pad, pad, pad, pad);

        root.addView(text("MAROS Phone Module", 22, 0xFF4FC3F7, true));

        url = text("…", 26, Color.WHITE, true);
        url.setPadding(0, dp(18), 0, dp(4));
        root.addView(url);
        root.addView(text("Otevři tuto adresu v prohlížeči na PC (stejná Wi-Fi)", 13, 0xFF9E9E9E, false));

        // permissions that need a system settings screen (only shown when missing)
        checks = new LinearLayout(this);
        checks.setOrientation(LinearLayout.VERTICAL);
        checks.setPadding(0, dp(12), 0, 0);
        bFiles = settingsButton("Povolit přístup ke všem souborům (SD karta v GUI)", Compat.allFilesIntent(this));
        bInstall = settingsButton("Povolit instalaci APK z webového GUI", Compat.unknownSourcesIntent(this));
        bBattery = settingsButton("Vypnout omezení baterie (aby modul běžel stále)", Compat.batteryIntent(this));
        checks.addView(bFiles);
        checks.addView(bInstall);
        checks.addView(bBattery);
        root.addView(checks);

        info = text("", 15, 0xFFE0E0E0, false);
        info.setTypeface(Typeface.MONOSPACE);
        info.setPadding(0, dp(14), 0, dp(14));
        root.addView(info);

        Button op = new Button(this);
        op.setText("Režim Operátor – ovládat jiný modul (Samsung)");
        op.setOnClickListener(new View.OnClickListener() {
            public void onClick(View v) {
                // potvrzení: omylem ťuknuté tlačítko by zastavilo modul na robotu (kamera, SLAM, navigace)
                new android.app.AlertDialog.Builder(MainActivity.this).setTitle("Přepnout na operátora?")
                        .setMessage("Tento telefon přestane být modulem robota: zastaví se kamera, SLAM, navigace i webové GUI. Zpět: v panelu operátora menu → „Přepnout tento telefon na režim Modul“.")
                        .setPositiveButton("Přepnout", new android.content.DialogInterface.OnClickListener() { public void onClick(android.content.DialogInterface d, int w) {
                            getSharedPreferences(OperatorActivity.PREFS, MODE_PRIVATE).edit().putString("mode", "operator").commit();
                            stopService(new Intent(MainActivity.this, ModuleService.class));
                            startActivity(new Intent(MainActivity.this, OperatorActivity.class));
                            finish();
                        } }).setNegativeButton("Zůstat modulem", null).show();
            }
        });
        root.addView(op);

        Button sim = new Button(this);
        sim.setText("Simulace 3D (dron, robot, RC auto, auto, letadlo)");
        sim.setOnClickListener(new View.OnClickListener() {
            public void onClick(View v) {
                new android.app.AlertDialog.Builder(MainActivity.this).setTitle("Spustit simulaci na modulu?")
                        .setMessage("Simulace 3D vytíží procesor modulu (zpomalí kameru a SLAM) a hraje zvuk motorů. Patří spíš do telefonu operátora.")
                        .setPositiveButton("Spustit bez zvuku", new android.content.DialogInterface.OnClickListener() { public void onClick(android.content.DialogInterface d, int w) {
                            startActivity(new Intent(MainActivity.this, cz.maros.phonemodule.operator.SimActivity.class).putExtra("mute", true));
                        } }).setNegativeButton("Zrušit", null).show();
            }
        });
        root.addView(sim);

        Button wifi = new Button(this);
        wifi.setText("Nastavení Wi-Fi");
        wifi.setOnClickListener(new View.OnClickListener() {
            public void onClick(View v) { startActivity(new Intent(Settings.ACTION_WIFI_SETTINGS)); }
        });
        root.addView(wifi);

        Button stop = new Button(this);
        stop.setText("Zastavit modul");
        stop.setOnClickListener(new View.OnClickListener() {
            public void onClick(View v) {
                stopService(new Intent(MainActivity.this, ModuleService.class));
                finish();
            }
        });
        root.addView(stop);

        ScrollView sv = new ScrollView(this);
        sv.setBackgroundColor(Color.BLACK);
        sv.addView(root);
        setContentView(sv);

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

    private Button settingsButton(String label, final Intent target) {
        Button bt = new Button(this);
        bt.setText("⚠ " + label);
        bt.setVisibility(View.GONE);
        bt.setOnClickListener(new View.OnClickListener() {
            public void onClick(View v) {
                if (target == null) return;
                try { startActivity(target); }
                catch (Throwable e) { startActivity(new Intent(Settings.ACTION_SETTINGS)); }
            }
        });
        return bt;
    }

    private TextView text(String s, int sp, int color, boolean bold) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(TypedValue.COMPLEX_UNIT_SP, sp);
        t.setTextColor(color);
        t.setGravity(Gravity.LEFT);
        if (bold) t.setTypeface(Typeface.DEFAULT_BOLD);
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
            if (s == null) {
                url.setText("startuji…");
            } else {
                url.setText(s.url());
                StringBuilder b = new StringBuilder();
                b.append("Verze:    ").append(s.version).append('\n');
                try {
                    JSONObject st = s.router.status();
                    JSONObject bat = st.optJSONObject("battery");
                    JSONObject wifi = st.optJSONObject("wifi");
                    JSONObject cam = st.optJSONObject("cam");
                    JSONObject gps = st.optJSONObject("gps");
                    JSONObject perm = st.optJSONObject("perm");
                    if (wifi != null) b.append("Wi-Fi:    ").append(wifi.optString("ssid")).append("  ")
                            .append(wifi.optInt("rssi")).append(" dBm\n");
                    if (bat != null) b.append("Baterie:  ").append(bat.optInt("pct")).append(" %  ")
                            .append(bat.optDouble("tempC")).append(" °C ").append(bat.optString("plugged")).append('\n');
                    if (cam != null) b.append("Kamera:   ").append(cam.optBoolean("running") ? "běží " : "spí ")
                            .append(cam.optInt("w")).append('x').append(cam.optInt("h")).append("  ")
                            .append(cam.optDouble("fps")).append(" fps\n");
                    if (cam != null && cam.optString("error").length() > 0)
                        b.append("  chyba:  ").append(cam.optString("error")).append('\n');
                    b.append("Stream:   ").append(st.optInt("streams")).append(" klientů\n");
                    if (gps != null) b.append("GPS:      ").append(gps.optBoolean("enabled") ? (gps.optBoolean("fix") ? "fix" : "hledá") : "vypnuto v nastavení")
                            .append("  sat ").append(gps.optInt("satsUsed")).append('/').append(gps.optInt("satsSeen")).append('\n');
                    if (perm != null && (!perm.optBoolean("camera") || !perm.optBoolean("location")))
                        b.append("Oprávnění: chybí ").append(perm.optBoolean("camera") ? "" : "kamera ")
                                .append(perm.optBoolean("location") ? "" : "poloha").append('\n');
                    String inst = st.optString("install");
                    if (inst.length() > 0) b.append("Instalace: ").append(inst).append('\n');
                    b.append("HTTP:     ").append(st.optInt("httpConn")).append(" spojení\n");
                    if (s.httpError.length() > 0) b.append("  chyba:  ").append(s.httpError).append('\n');
                } catch (Exception e) {
                    b.append(e);
                }
                info.setText(b.toString());
            }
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
