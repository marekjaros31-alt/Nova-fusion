package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.text.InputType;
import android.view.MotionEvent;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.HashMap;
import java.util.Locale;

/**
 * Panel 3D lidar: prostorový sken prostředí z jednoho nebo dvou 2D lidarů, který skládá modul (Lidar3D, /api/lidar3d).
 *  - Konfigurace: jeden lidar z ruky (IMU + volitelně GPS) / dva lidary (vodorovný pro SLAM + svislý pevně nebo na otočném krku).
 *  - 3D náhled mračna: tah jedním prstem = otáčení, dvěma = posun a přiblížení, dvojité klepnutí = celé mračno.
 *  - Zpracování: řez výškou, barva podle výšky / zdroje, odstranění osamocených bodů, export PLY (s barvou) do MAROS/lidar3d.
 */
public class Lidar3DActivity extends Activity {
    private final Handler h = new Handler();
    private float d;
    private String[] urls = new String[0], names = new String[0];
    private int mi;
    private String base() { return urls.length > 0 ? urls[Math.min(mi, urls.length - 1)] : ""; }
    private SharedPreferences prefs;
    private TextView status;
    private CloudView view;
    private Button runBtn;
    private volatile JSONObject st;
    private volatile boolean alive = true, busy;

    // body ze modulu (cm -> m), tag zdroje
    private float[] px = new float[3 * 65536]; private byte[] ptag = new byte[65536]; private volatile int pn;
    private int serverTotal;
    private double sliceLo = -1e9, sliceHi = 1e9; private int colorMode;    // 0 výška, 1 zdroj, 2 jednobarevně

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        prefs = getSharedPreferences("lidar3d", MODE_PRIVATE);
        String[] u = getIntent().getStringArrayExtra("urls"), n = getIntent().getStringArrayExtra("names");
        if (u != null) urls = u; if (n != null) names = n;
        colorMode = prefs.getInt("color", 0);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1016);
        LinearLayout bar = new cz.maros.phonemodule.compat.Bar(this);
        addBtn(bar, "Zpět", 0xFF263340, new Runnable() { public void run() { finish(); } });
        addBtn(bar, "Konfigurace…", 0xFF1565C0, new Runnable() { public void run() { configWizard(); } });
        runBtn = addBtn(bar, "Start", 0xFF2E7D32, new Runnable() { public void run() { toggleRun(); } });
        addBtn(bar, "Reset", 0xFF6D4C41, new Runnable() { public void run() { post("reset=1", "Mračno vymazáno"); clearLocal(); } });
        addBtn(bar, "Motor…", 0xFF455A64, new Runnable() { public void run() { motorDialog(); } });
        addBtn(bar, "Zpracování…", 0xFF5E35B1, new Runnable() { public void run() { processDialog(); } });
        addBtn(bar, "Uložit", 0xFF00897B, new Runnable() { public void run() { save(); } });
        addBtn(bar, "Porovnat…", 0xFF00695C, new Runnable() { public void run() { scanAsRun(); } });
        addBtn(bar, "Anténa GNSS…", 0xFF37474F, new Runnable() { public void run() { gnssDialog(); } });
        root.addView(bar);
        status = new TextView(this); status.setTextColor(0xFFCFD8DC); status.setTextSize(11); status.setPadding((int) (6 * d), (int) (2 * d), (int) (6 * d), (int) (2 * d));
        root.addView(status);
        view = new CloudView(this);
        root.addView(view, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1));
        setContentView(root);
        if (urls.length == 0) status.setText("Není připojený modul – 3D sken skládá telefon modulu (vyber modul v aplikaci operátora)");
    }

    // dotazy na modul jen když je panel vidět (na pozadí nezatěžuje Wi-Fi ani modul)
    @Override protected void onResume() { super.onResume(); h.removeCallbacks(poll); h.post(poll); }
    @Override protected void onPause() { h.removeCallbacks(poll); super.onPause(); }
    @Override protected void onDestroy() { alive = false; h.removeCallbacks(poll); super.onDestroy(); }

    private Button addBtn(LinearLayout bar, String t, int col, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this);
        b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, (int) (42 * d), 1); lp.leftMargin = (int) (2 * d);
        bar.addView(b, lp); return b;
    }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }

    /** Sken (z ruky i ze svislého lidaru) jako průjezd místa / trasy v modulu: uloží se a porovná s minulým skenem téhož místa. */
    /** Mapování bez SLAM (jeden D800 + RTK): kde je anténa vůči lidaru, výška z RTK, kurz IMU vůči severu z jízdy. */
    private void gnssDialog() {
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), (int) (6 * d), (int) (16 * d), 0);
        TextView t = new TextView(this); t.setTextColor(0xFFB0BEC5); t.setTextSize(12);
        t.setText("Poloha antény GNSS vůči středu skenovacího lidaru, v cm (při rovném podvozku). Bod mračna se počítá z antény přes náklon a kurz IMU, takže v kopci a při naklonění se mračno nekřiví.");
        l.addView(t);
        final android.widget.EditText[] e = new android.widget.EditText[3];
        String[] k = { "antR", "antF", "antU" }, h = { "anténa vpravo od lidaru (+) / vlevo (−) [cm]", "anténa před lidarem (+) / za ním (−) [cm]", "anténa nad lidarem (+) / pod ním (−) [cm]" };
        for (int i = 0; i < 3; i++) {
            TextView lb = new TextView(this); lb.setText(h[i]); lb.setTextColor(0xFFCFD8DC); lb.setTextSize(12); l.addView(lb);
            e[i] = new android.widget.EditText(this); e[i].setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL | android.text.InputType.TYPE_NUMBER_FLAG_SIGNED);
            double v = 0; try { v = Double.parseDouble(prefs.getString(k[i], "0")); } catch (Exception ignored) { }
            e[i].setText(fmt(v * 100)); l.addView(e[i]);
        }
        final android.widget.CheckBox alt = new android.widget.CheckBox(this); alt.setText("Výška z RTK (při fixu ±15 cm a lépe) – jinak stálá výška nad zemí"); alt.setChecked(!"0".equals(prefs.getString("gpsAlt", "1"))); l.addView(alt);
        final android.widget.CheckBox nl = new android.widget.CheckBox(this); nl.setText("IMU bez kompasu (jen gyro): kurz zaměřit na sever z jízdy – na začátku popojeď rovně 2 m. S kompasem nech vypnuté."); nl.setChecked("1".equals(prefs.getString("northLearn", "0"))); l.addView(nl);
        if (st != null && st.has("imuNorth")) { TextView z = new TextView(this); z.setTextColor(0xFF80CBC4); z.setText(String.format(Locale.US, "Zaměřeno: IMU %+.1f° od severu (%d×)", st.optDouble("imuNorth"), st.optInt("imuNorthN"))); l.addView(z); }
        new AlertDialog.Builder(this).setTitle("Anténa GNSS – mapování bez SLAM").setView(l)
            .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                SharedPreferences.Editor ed = prefs.edit(); String[] kk = { "antR", "antF", "antU" }; StringBuilder q = new StringBuilder();
                for (int i = 0; i < 3; i++) { double v = 0; try { v = Double.parseDouble(e[i].getText().toString().replace(',', '.')) / 100.0; } catch (Exception ignored) { } ed.putString(kk[i], fmt(v)); q.append('&').append(kk[i]).append('=').append(fmt(v)); }
                ed.putString("gpsAlt", alt.isChecked() ? "1" : "0").putString("northLearn", nl.isChecked() ? "1" : "0").commit();
                q.append("&gpsAlt=").append(alt.isChecked() ? 1 : 0).append("&northLearn=").append(nl.isChecked() ? 1 : 0);
                post(q.substring(1), "Anténa GNSS uložena");
            } }).setNegativeButton("Zrušit", null).show();
    }
    private void scanAsRun() {
        if (urls.length == 0) { toast("Není připojený modul"); return; }
        final String b0 = base();
        new Thread(new Runnable() { public void run() {
            final java.util.List<String> names = new java.util.ArrayList<String>();
            try { JSONObject o = new JSONObject(new String(http(b0 + "/api/teach", "GET", 4000), "UTF-8"));
                org.json.JSONArray a = o.optJSONArray("places"); if (a != null) for (int i = 0; i < a.length(); i++) names.add(a.optString(i));
                a = o.optJSONArray("routes"); if (a != null) for (int i = 0; i < a.length(); i++) names.add(a.optString(i)); } catch (Exception ignored) { }
            h.post(new Runnable() { public void run() {
                final String[] it = new String[names.size() + 1]; it[0] = "＋ Nové místo…"; for (int i = 0; i < names.size(); i++) it[i + 1] = names.get(i);
                new AlertDialog.Builder(Lidar3DActivity.this).setTitle("Uložit sken jako průjezd a porovnat s minulým").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
                    if (w > 0) { sendScan(b0, it[w]); return; }
                    final android.widget.EditText ed = new android.widget.EditText(Lidar3DActivity.this); ed.setHint("název místa (např. garáž, zahrada sever)");
                    new AlertDialog.Builder(Lidar3DActivity.this).setTitle("Nové místo").setView(cz.maros.phonemodule.compat.Look.pad(ed)).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                        String nm = ed.getText().toString().trim(); if (nm.isEmpty()) nm = "sken"; sendScan(b0, nm); } }).setNegativeButton("Zrušit", null).show();
                } }).show();
            } });
        } }).start();
    }
    private void sendScan(final String b0, final String name) {
        new Thread(new Runnable() { public void run() {
            String msg;
            try { JSONObject o = new JSONObject(new String(http(b0 + "/api/teach/scan?name=" + java.net.URLEncoder.encode(name, "UTF-8"), "POST", 60000), "UTF-8")); msg = o.optString("summary", "uloženo"); }
            catch (Exception e) { msg = "Uložení selhalo: " + e.getMessage() + " (modul s verzí 1.185+?)"; }
            final String m2 = msg;
            h.post(new Runnable() { public void run() { new AlertDialog.Builder(Lidar3DActivity.this).setTitle(name).setMessage(m2).setPositiveButton("OK", null).show(); } });
        } }).start();
    }

    // ------------------------------------------------------------ síť
    static byte[] http(String u, String method, int timeout) throws java.io.IOException {
        HttpURLConnection c = (HttpURLConnection) new URL(u).openConnection(); c.setConnectTimeout(3000); c.setReadTimeout(timeout); c.setRequestMethod(method);
        if ("POST".equals(method)) { c.setDoOutput(true); c.setFixedLengthStreamingMode(0); OutputStream o = c.getOutputStream(); o.close(); }
        try {
            InputStream in = c.getInputStream(); ByteArrayOutputStream bo = new ByteArrayOutputStream(); byte[] b = new byte[16384]; int n;
            while ((n = in.read(b)) > 0) bo.write(b, 0, n);
            in.close(); return bo.toByteArray();
        } finally { c.disconnect(); }
    }

    private void post(final String q, final String okMsg) {
        if (urls.length == 0) return;
        final String u = base() + "/api/lidar3d?" + q;
        new Thread(new Runnable() { public void run() {
            String err = null;
            try { st = new JSONObject(new String(http(u, "POST", 5000), "UTF-8")); } catch (Exception e) { err = e.getMessage(); }
            final String e2 = err;
            h.post(new Runnable() { public void run() {
                if (e2 != null) toast("Modul neodpověděl: " + e2 + " (aktualizuj aplikaci na modulu na verzi tohoto telefonu)");
                else if (okMsg != null) toast(okMsg);
                updateStatus();
            } });
        } }).start();
    }

    private int tick;
    private final Runnable poll = new Runnable() { public void run() {
        if (!alive) return;
        h.postDelayed(this, 400);
        if (urls.length == 0 || busy) return;
        busy = true; final boolean full = tick++ % 3 == 0; final String b = base();
        new Thread(new Runnable() { public void run() {
            try {
                if (full) st = new JSONObject(new String(http(b + "/api/lidar3d", "GET", 3000), "UTF-8"));
                byte[] r = http(b + "/api/lidar3d/points?since=" + pn + "&max=40000", "GET", 8000);
                ingest(r);
            } catch (Exception e) { st = null; }
            busy = false;
            h.post(new Runnable() { public void run() { updateStatus(); view.invalidate(); } });
        } }).start();
    } };

    private synchronized void ingest(byte[] r) {
        if (r.length < 12) return;
        int total = i32(r, 0), from = i32(r, 4), c = i32(r, 8);
        if (total < pn || from > pn) { pn = 0; serverTotal = total; return; }   // modul vymazal mračno nebo jiný modul: začít znovu
        serverTotal = total;
        int base = from;
        for (int i = 0; i < c && 12 + i * 7 + 6 < r.length; i++) {
            int j = base + i;
            if (j < pn) continue;
            if (3 * j + 3 > px.length) { float[] q = new float[px.length * 2]; System.arraycopy(px, 0, q, 0, 3 * pn); px = q; byte[] t = new byte[ptag.length * 2]; System.arraycopy(ptag, 0, t, 0, pn); ptag = t; }
            int o = 12 + i * 7;
            px[3 * j] = (short) ((r[o] & 0xff) | ((r[o + 1] & 0xff) << 8)) / 100f;
            px[3 * j + 1] = (short) ((r[o + 2] & 0xff) | ((r[o + 3] & 0xff) << 8)) / 100f;
            px[3 * j + 2] = (short) ((r[o + 4] & 0xff) | ((r[o + 5] & 0xff) << 8)) / 100f;
            ptag[j] = r[o + 6]; pn = j + 1;
        }
        if (view.autoFit && pn > 50) view.fitPending = true;
    }
    static int i32(byte[] b, int o) { return (b[o] & 0xff) | ((b[o + 1] & 0xff) << 8) | ((b[o + 2] & 0xff) << 16) | ((b[o + 3] & 0xff) << 24); }
    private synchronized void clearLocal() { pn = 0; view.autoFit = true; }

    private void updateStatus() {
        JSONObject o = st;
        if (o == null) { status.setText(urls.length == 0 ? "Není připojený modul" : "Modul neodpovídá na /api/lidar3d – aktualizuj aplikaci na telefonu modulu"); return; }
        boolean run = o.optBoolean("running");
        runBtn.setText(run ? "Stop" : "Start"); runBtn.setBackgroundColor(run ? 0xFFC62828 : 0xFF2E7D32);
        int ps = o.optInt("posSrc");
        String pos = ps == 4 ? "optický tok" : ps == 3 ? "pevné místo" : ps == 2 ? "GPS" : ps == 1 ? "SLAM" : o.optInt("lidars") == 2 ? "SLAM / GPS" : "GPS / stojí";
        String cfg = (o.optInt("lidars") == 2 ? (o.optBoolean("rotating") ? "2 lidary: vodorovný SLAM + svislý na motoru" : "2 lidary: vodorovný SLAM + svislý pevně")
                : o.optBoolean("rotating") ? "1 lidar na motoru" : "1 lidar (IMU)") + " · poloha " + pos;
        if (o.optBoolean("rotating")) cfg += (o.optBoolean("neckSteps") ? " · úhel z kroků" : " · úhel z IMU") + (o.has("neckDeg") ? String.format(Locale.US, " %.0f°", o.optDouble("neckDeg")) : "")
                + (o.optBoolean("neckOn") ? String.format(Locale.US, " · motor %.0f °/s", o.optDouble("neckDps")) : " · motor stojí");
        String src = o.optInt("scanSrc") == 1 ? "STL-27L" : "LDS (LiDAR Bridge)";
        long age = o.optLong("scanAgeMs", -1);
        StringBuilder s = new StringBuilder();
        s.append(run ? "SKENUJE · " : "zastaveno · ").append(cfg).append(" · skenuje ").append(src);
        s.append(age < 0 ? " · zatím žádná otáčka" : age > 2000 ? " · lidar neposílá (" + age / 1000 + " s)" : "");
        s.append(String.format(Locale.US, " · %d bodů (%d otáček)", o.optInt("points"), o.optLong("scans")));
        if (o.optLong("skipImu") > 0) s.append(" · bez náklonu z IMU: ").append(o.optLong("skipImu")).append(" (firmware lidaru 2.9.321+)");
        if (o.optLong("skipPose") > 0) s.append(" · bez polohy: ").append(o.optLong("skipPose"));
        if (o.has("roll")) s.append(String.format(Locale.US, " · náklon %.0f° / %.0f°, kurz %.0f°, poloha %s", o.optDouble("roll"), o.optDouble("pitch"), o.optDouble("yaw"), o.optString("pos")));
        if (pn < serverTotal) s.append(" · stahuji ").append(pn).append('/').append(serverTotal);
        status.setText(s.toString());
    }

    private void toggleRun() {
        JSONObject o = st;
        boolean run = o != null && o.optBoolean("running");
        if (!run && !prefs.getBoolean("configured", false)) { configWizard(); return; }
        post((run ? "run=0" : "run=1" + cfgQuery()) + neckQuery(!run), run ? "Sken zastaven" : "Sken spuštěn");
    }

    private String cfgQuery() {
        StringBuilder q = new StringBuilder();
        String[] k = { "lidars", "scanSrc", "rotating", "mountRoll", "mountPitch", "mountYaw", "height", "fwd", "posSrc", "voxel", "maxR", "neckSteps", "spr", "flowRot", "flowMirror", "antR", "antF", "antU", "gpsAlt", "northLearn" };
        String[] def = { "1", "0", "0", "0", "0", "0", "1.2", "0", "0", "0.05", "12", "0", "3200", "0", "0", "0", "0", "0", "1", "0" };
        for (int i = 0; i < k.length; i++) q.append('&').append(k[i]).append('=').append(prefs.getString(k[i], def[i]));
        return q.toString();
    }

    // ------------------------------------------------------------ konfigurace
    // režimy: 0 jeden z ruky, 1 jeden svisle pevně, 2 jeden na krokovém motoru, 3 dva (svislý pevně), 4 dva (svislý na motoru)
    private void configWizard() {
        final String[] m = { "Jeden lidar – z ruky / na dronu (náklon a kurz z IMU)",
                "Jeden lidar – svisle pevně na robotu / dronu (IMU)",
                "Jeden lidar – svisle na krokovém motoru (otáčí se dokola)",
                "Dva lidary – vodorovný pro SLAM + svislý pevně (sken při jízdě)",
                "Dva lidary – vodorovný pro SLAM + svislý na krokovém motoru" };
        new AlertDialog.Builder(this).setTitle("3D sken – kolik lidarů a jak").setItems(cz.maros.phonemodule.compat.Look.items(m), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, final int w) {
            final String[] sl = { "LiDAR Bridge (LDS, ~8 m)", "STL-27L na Sensor Hub Drone (25 m)" };
            new AlertDialog.Builder(Lidar3DActivity.this).setTitle(w <= 2 ? "Kterým lidarem skenuješ" : "Který lidar je SVISLÝ (skenovací)").setItems(cz.maros.phonemodule.compat.Look.items(sl), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int s) {
                prefs.edit().putInt("mode", w).putString("lidars", w <= 2 ? "1" : "2").putString("scanSrc", String.valueOf(s)).putString("rotating", w == 2 || w == 4 ? "1" : "0").commit();
                if (w == 2 || w == 4) angleDialog(w); else { prefs.edit().putString("neckSteps", "0").commit(); mountDialog(w); }
            } }).show();
        } }).show();
    }

    private void angleDialog(final int w) {
        final String[] a = w == 2 ? new String[] { "Úhel z kroků motoru (IMU je na pevné základně)", "Úhel z IMU na otočné části s lidarem (jako krk LiDAR Bridge)" }
                : new String[] { "Úhel z kroků motoru (doporučeno, kompas ruší motor)", "Úhel z rozdílu kurzů IMU obou lidarů" };
        new AlertDialog.Builder(this).setTitle("Odkud brát úhel otáčení").setItems(cz.maros.phonemodule.compat.Look.items(a), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int k) {
            prefs.edit().putString("neckSteps", k == 0 ? "1" : "0").commit();
            mountDialog(w);
        } }).show();
    }

    private void mountDialog(final int w) {
        final String[] lab; final double[][] mt;
        if (w == 0) {
            lab = new String[] { "Rovina lidaru vodorovně vůči desce s IMU (naklápíš celé zařízení)", "Rovina svisle, podél osy zařízení", "Rovina svisle, napříč" };
            mt = new double[][] { { 0, 0, 0 }, { 0, 90, 0 }, { 0, 90, 90 } };
        } else if (w == 1 || w == 3) {
            lab = new String[] { "Svisle napříč jízdou (pruhy přes chodbu, nejčastější)", "Svisle podél jízdy", "Šikmo 45° dopředu dolů" };
            mt = new double[][] { { 0, 90, 90 }, { 0, 90, 0 }, { 0, 45, 0 } };
        } else {
            lab = new String[] { "Svisle, nulový paprsek dopředu (jako kokpit, výchozí)", "Svisle, nulový paprsek nahoru" };
            mt = new double[][] { { 0, 90, 0 }, { 90, 90, 0 } };
        }
        new AlertDialog.Builder(this).setTitle("Montáž skenovacího lidaru").setItems(cz.maros.phonemodule.compat.Look.items(lab), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int k) {
            prefs.edit().putString("mountRoll", fmt(mt[k][0])).putString("mountPitch", fmt(mt[k][1])).putString("mountYaw", fmt(mt[k][2])).commit();
            numbersDialog(w);
        } }).show();
    }

    private EditText num(LinearLayout l, String label, String val) {
        TextView t = new TextView(this); t.setText(label); l.addView(t);
        EditText e = new EditText(this); e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED); e.setText(val); l.addView(e);
        return e;
    }
    private static double pd(EditText e, double def) { try { return Double.parseDouble(e.getText().toString().replace(',', '.')); } catch (Exception x) { return def; } }

    private void numbersDialog(final int w) {
        final boolean one = w <= 2, rot = w == 2 || w == 4;
        final LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        final EditText eh = num(l, one ? "Výška lidaru nad zemí [m] (u optického toku: nad čidlem toku)" : "Výška svislého lidaru nad zemí [m]", prefs.getString("height", one ? "1.2" : "0.3"));
        final EditText ef = one ? null : num(l, "Svislý lidar před středem robota [m] (za ním záporně)", prefs.getString("fwd", "0"));
        final EditText ev = num(l, "Velikost voxelu [cm] (jeden bod na kostku)", fmt(Double.parseDouble(prefs.getString("voxel", "0.05")) * 100));
        final EditText er = num(l, "Největší vzdálenost [m]", prefs.getString("maxR", "12"));
        final EditText es = rot ? num(l, "Krokový motor: kroků na otáčku (200 × mikrokrok × převod; DRV8825 1/16 = 3200)", prefs.getString("spr", "3200")) : null;
        final EditText ed = rot ? num(l, "Rychlost otáčení [°/s] (pomalu = hustší sken; 20 °/s = otáčka za 18 s)", prefs.getString("neckDps", "20")) : null;
        final android.widget.CheckBox cw = rot ? new android.widget.CheckBox(this) : null;
        if (cw != null) { cw.setText("Po směru hodin (shora)"); cw.setChecked(!"0".equals(prefs.getString("neckCw", "1"))); l.addView(cw); }
        final android.widget.CheckBox auto = rot ? new android.widget.CheckBox(this) : null;
        if (auto != null) { auto.setText("Motor spouštět a zastavovat se skenem (LiDAR Bridge přes Wi-Fi)"); auto.setChecked(prefs.getBoolean("neckAuto", true)); l.addView(auto); }
        final String[] ps = one ? new String[] { "Poloha: GPS, když je fix (RTK nejlépe), jinak stojí", "Poloha: jen GPS (bez fixu se neskenuje)", "Poloha: optický tok MTF-01P (dron, bez SLAM)", "Bez polohy – skenuji z pevného místa" }
                : new String[] { "Poloha: SLAM (vnitřek)", "Poloha: GPS (venku, RTK)", "Poloha: SLAM, bez SLAM GPS", "Poloha: optický tok MTF-01P (bez SLAM)" };
        final int[] psv = one ? new int[] { 0, 2, 4, 3 } : new int[] { 1, 2, 0, 4 };
        TextView t = new TextView(this); t.setText("Zdroj polohy"); l.addView(t);
        final android.widget.RadioGroup rg = new android.widget.RadioGroup(this);
        int cur = Integer.parseInt(prefs.getString("posSrc", String.valueOf(psv[0])));
        for (int i = 0; i < ps.length; i++) { android.widget.RadioButton rb = new android.widget.RadioButton(this); rb.setText(ps[i]); rb.setId(100 + i); rg.addView(rb); if (psv[i] == cur) rb.setChecked(true); }
        if (rg.getCheckedRadioButtonId() < 0) rg.check(100);
        l.addView(rg);
        final EditText eo = num(l, "Optický tok: otočení čidla [°] (0 / 90 / 180 / 270; zkontroluj směr krátkou chůzí dopředu)", prefs.getString("flowRot", "0"));
        final android.widget.CheckBox fm = new android.widget.CheckBox(this); fm.setText("Optický tok: zrcadlit osu do strany"); fm.setChecked("1".equals(prefs.getString("flowMirror", "0"))); l.addView(fm);
        ScrollView sv = new ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle("Rozměry, motor a poloha").setView(sv).setPositiveButton("Uložit a spustit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int x) {
            SharedPreferences.Editor e = prefs.edit();
            e.putString("height", fmt(pd(eh, 0.3))).putString("fwd", ef != null ? fmt(pd(ef, 0)) : "0").putString("voxel", fmt(Math.max(1, Math.min(50, pd(ev, 5))) / 100.0)).putString("maxR", fmt(pd(er, 12)));
            if (rot) { e.putString("spr", String.valueOf((int) Math.max(4, pd(es, 3200)))).putString("neckDps", fmt(Math.max(0.5, Math.min(180, pd(ed, 20))))).putString("neckCw", cw.isChecked() ? "1" : "0").putBoolean("neckAuto", auto.isChecked()); }
            e.putString("flowRot", String.valueOf(((int) Math.round(pd(eo, 0) / 90) % 4 + 4) % 4 * 90)).putString("flowMirror", fm.isChecked() ? "1" : "0");
            e.putString("posSrc", String.valueOf(psv[Math.max(0, rg.getCheckedRadioButtonId() - 100)])).putBoolean("configured", true).commit();
            post("reset=1&run=1" + cfgQuery() + neckQuery(true), w == 0 ? "Skenuj: pomalu naklápěj a otáčej lidarem, ať rovina projde všechny směry"
                    : rot ? "Motor otáčí lidarem – sken roste dokola (stav ukazuje úhel motoru)" : "Jeď / leť pomalu (do 0,3 m/s) – sken roste za tebou");
            clearLocal();
        } }).setNegativeButton("Zrušit", null).show();
    }

    /** Motor krku: zapnout se skenem, když je otočný režim a automatika (nebo vypnout). */
    private String neckQuery(boolean run) {
        boolean rot = "1".equals(prefs.getString("rotating", "0"));
        boolean auto = rot && prefs.getBoolean("neckAuto", true);
        return (auto ? "&neckOn=" + (run ? 1 : 0) : "") + "&neckCw=" + prefs.getString("neckCw", "1") + "&neckDps=" + prefs.getString("neckDps", "20") + "&spr=" + prefs.getString("spr", "3200");
    }

    private void motorDialog() {
        final LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        TextView info = new TextView(this);
        JSONObject o = st;
        info.setText("Krokový motor krku LiDAR Bridge (DRV8825) přes Wi-Fi. Motor se drží, jen dokud panel posílá povel (vypne se sám do 1,5 s po ztrátě spojení)."
                + (o != null && o.has("neckDeg") ? String.format(Locale.US, "\nÚhel z kroků: %.0f°", o.optDouble("neckDeg")) : ""));
        l.addView(info);
        final EditText es = num(l, "Kroků na otáčku (200 × mikrokrok × převod)", prefs.getString("spr", "3200"));
        final EditText ed = num(l, "Rychlost [°/s]", prefs.getString("neckDps", "20"));
        final android.widget.CheckBox cw = new android.widget.CheckBox(this); cw.setText("Po směru hodin (shora)"); cw.setChecked(!"0".equals(prefs.getString("neckCw", "1"))); l.addView(cw);
        final android.widget.CheckBox auto = new android.widget.CheckBox(this); auto.setText("Spouštět a zastavovat se skenem"); auto.setChecked(prefs.getBoolean("neckAuto", true)); l.addView(auto);
        DialogInterface.OnClickListener apply = new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int which) {
            boolean on = which == DialogInterface.BUTTON_POSITIVE;
            prefs.edit().putString("spr", String.valueOf((int) Math.max(4, pd(es, 3200)))).putString("neckDps", fmt(Math.max(0.5, Math.min(180, pd(ed, 20))))).putString("neckCw", cw.isChecked() ? "1" : "0").putBoolean("neckAuto", auto.isChecked()).commit();
            post("neckOn=" + (on ? 1 : 0) + "&neckCw=" + (cw.isChecked() ? 1 : 0) + "&neckDps=" + prefs.getString("neckDps", "20") + "&spr=" + prefs.getString("spr", "3200"), on ? "Motor se otáčí" : "Motor zastaven");
        } };
        new AlertDialog.Builder(this).setTitle("Krokový motor").setView(l).setPositiveButton("Otáčet", apply).setNegativeButton("Zastavit", apply).setNeutralButton("Zavřít", null).show();
    }

    static String fmt(double v) { return String.format(Locale.US, "%.3f", v).replaceAll("0+$", "").replaceAll("\\.$", ""); }

    // ------------------------------------------------------------ zpracování a export
    private void processDialog() {
        final String[] it = { "Barva podle výšky", "Barva podle zdroje (z ruky / svislý / GPS)", "Jednobarevně", "Řez výškou…", "Celé mračno do obrazu", "Pohled shora", "Pohled zboku" };
        new AlertDialog.Builder(this).setTitle("Zpracování a zobrazení").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w <= 2) { colorMode = w; prefs.edit().putInt("color", w).commit(); }
            else if (w == 3) sliceDialog();
            else if (w == 4) view.fitPending = true;
            else if (w == 5) { view.pitch = 89; view.yaw = 0; view.fitPending = true; }
            else { view.pitch = 5; view.fitPending = true; }
            view.invalidate();
        } }).show();
    }

    private void sliceDialog() {
        final LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        TextView t = new TextView(this); t.setText("Zobrazit a uložit jen body ve výšce od – do [m] (prázdné = bez omezení). Např. 0,05 až 2,2 odstraní podlahu a strop."); l.addView(t);
        final EditText a = new EditText(this), b = new EditText(this);
        a.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED); b.setInputType(a.getInputType());
        if (sliceLo > -1e8) a.setText(fmt(sliceLo)); if (sliceHi < 1e8) b.setText(fmt(sliceHi));
        l.addView(a); l.addView(b);
        new AlertDialog.Builder(this).setTitle("Řez výškou").setView(l).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            try { sliceLo = a.getText().length() == 0 ? -1e9 : Double.parseDouble(a.getText().toString().replace(',', '.')); } catch (NumberFormatException e) { sliceLo = -1e9; }
            try { sliceHi = b.getText().length() == 0 ? 1e9 : Double.parseDouble(b.getText().toString().replace(',', '.')); } catch (NumberFormatException e) { sliceHi = 1e9; }
            view.invalidate();
        } }).setNegativeButton("Zrušit", null).show();
    }

    /** Body s aspoň minN sousedy v okolí 3×3×3 voxelů (vox [m]): odstraní osamocené odrazy. */
    static boolean[] keepDense(float[] p, int n, double vox, int minN) {
        HashMap<Long, Integer> m = new HashMap<Long, Integer>();
        long[] k = new long[n];
        for (int i = 0; i < n; i++) {
            long kk = key((int) Math.floor(p[3 * i] / vox), (int) Math.floor(p[3 * i + 1] / vox), (int) Math.floor(p[3 * i + 2] / vox)); k[i] = kk;
            Integer c = m.get(kk); m.put(kk, c == null ? 1 : c + 1);
        }
        boolean[] keep = new boolean[n];
        for (int i = 0; i < n; i++) {
            int x = (int) Math.floor(p[3 * i] / vox), y = (int) Math.floor(p[3 * i + 1] / vox), z = (int) Math.floor(p[3 * i + 2] / vox), c = 0;
            for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) for (int dz = -1; dz <= 1; dz++) { Integer q = m.get(key(x + dx, y + dy, z + dz)); if (q != null) c += q; }
            keep[i] = c - 1 >= minN;
        }
        return keep;
    }
    static long key(int x, int y, int z) { return ((long) (x & 0x1FFFFF) << 42) | ((long) (y & 0x1FFFFF) << 21) | (long) (z & 0x1FFFFF); }

    private void save() {
        final int n; final float[] p; final byte[] tg;
        synchronized (this) { n = pn; p = new float[3 * n]; System.arraycopy(px, 0, p, 0, 3 * n); tg = new byte[n]; System.arraycopy(ptag, 0, tg, 0, n); }
        if (n == 0) { toast("Mračno je prázdné"); return; }
        final double lo = sliceLo, hi = sliceHi; final int cm = colorMode;
        final double vox = Double.parseDouble(prefs.getString("voxel", "0.05"));
        toast("Ukládám " + n + " bodů…");
        new Thread(new Runnable() { public void run() {
            String msg;
            try {
                boolean[] keep = keepDense(p, n, Math.max(0.03, vox) * 2, 2);
                float zmin = Float.MAX_VALUE, zmax = -Float.MAX_VALUE; int c = 0;
                for (int i = 0; i < n; i++) { float z = p[3 * i + 2]; if (!keep[i] || z < lo || z > hi) { keep[i] = false; continue; } c++; if (z < zmin) zmin = z; if (z > zmax) zmax = z; }
                File dir = new File(Environment.getExternalStorageDirectory(), "MAROS/lidar3d/" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()));
                dir.mkdirs();
                String hd = "ply\nformat binary_little_endian 1.0\ncomment MAROS 3D lidar (x vychod, y sever, z nahoru, m)\nelement vertex " + c
                        + "\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
                FileOutputStream fo = new FileOutputStream(new File(dir, "mracno.ply"));
                fo.write(hd.getBytes("US-ASCII"));
                byte[] r = new byte[15 * 4096]; int k = 0;
                for (int i = 0; i < n; i++) {
                    if (!keep[i]) continue;
                    int col = color(cm, p[3 * i + 2], zmin, zmax, tg[i]);
                    for (int a = 0; a < 3; a++) { int f = Float.floatToIntBits(p[3 * i + a]); r[k++] = (byte) f; r[k++] = (byte) (f >> 8); r[k++] = (byte) (f >> 16); r[k++] = (byte) (f >> 24); }
                    r[k++] = (byte) (col >> 16); r[k++] = (byte) (col >> 8); r[k++] = (byte) col;
                    if (k == r.length) { fo.write(r, 0, k); k = 0; }
                }
                fo.write(r, 0, k); fo.close();
                JSONObject o = st;
                FileOutputStream fj = new FileOutputStream(new File(dir, "nastaveni.json"));
                fj.write((o != null ? o.toString(2) : "{}").getBytes("UTF-8")); fj.close();
                msg = String.format(Locale.US, "Uloženo %d bodů (odstraněno %d osamocených nebo mimo řez): %s/mracno.ply", c, n - c, dir.getAbsolutePath());
            } catch (Exception e) { msg = "Uložení selhalo: " + e.getMessage(); }
            final String m2 = msg;
            h.post(new Runnable() { public void run() { toast(m2); } });
        } }).start();
    }

    static final int[] RAMP = { 0x30123B, 0x4145AB, 0x4675ED, 0x39A2FC, 0x1BCFD4, 0x24ECA6, 0x61FC6C, 0xA4FC3B, 0xD1E834, 0xF3C63A, 0xFE9B2D, 0xF36315, 0xD93806, 0xB11901, 0x7A0402 };
    static int color(int mode, float z, float zmin, float zmax, byte tag) {
        if (mode == 2) return 0xB0BEC5;
        if (mode == 1) return tag == 2 ? 0xFFCA28 : tag == 1 ? 0x29B6F6 : 0x66BB6A;
        float t = zmax > zmin ? (z - zmin) / (zmax - zmin) : 0.5f;
        int i = Math.max(0, Math.min(RAMP.length - 1, (int) (t * RAMP.length)));
        return RAMP[i];
    }

    // ------------------------------------------------------------ 3D pohled
    final class CloudView extends View {
        double yaw = 30, pitch = 35, dist = 8, cx, cy, cz;
        volatile boolean fitPending = true, autoFit = true;
        private final Paint pt = new Paint(), gr = new Paint(), tx = new Paint();
        private float[][] buck = new float[RAMP.length + 2][];
        private int[] bn = new int[RAMP.length + 2];
        private float lx, ly, lsp; private int lastPointers; private long lastTap;

        CloudView(Context c) {
            super(c);
            pt.setStrokeWidth(2.2f * d); pt.setStrokeCap(Paint.Cap.ROUND); pt.setAntiAlias(false);
            gr.setColor(0x332E3B4A); gr.setStrokeWidth(1);
            tx.setColor(0xFF90A4AE); tx.setTextSize(11 * d); tx.setAntiAlias(true);
            for (int i = 0; i < buck.length; i++) buck[i] = new float[2 * 4096];
        }

        void fit(float[] p, int n) {
            if (n == 0) return;
            float x0 = Float.MAX_VALUE, x1 = -Float.MAX_VALUE, y0 = x0, y1 = x1, z0 = x0, z1 = x1;
            int st = Math.max(1, n / 20000);
            for (int i = 0; i < n; i += st) { float x = p[3 * i], y = p[3 * i + 1], z = p[3 * i + 2]; if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; if (z < z0) z0 = z; if (z > z1) z1 = z; }
            cx = (x0 + x1) / 2; cy = (y0 + y1) / 2; cz = (z0 + z1) / 2;
            dist = Math.max(2, 1.3 * Math.max(Math.max(x1 - x0, y1 - y0), z1 - z0));
        }

        @Override protected void onDraw(Canvas c) {
            int W = getWidth(), H = getHeight();
            c.drawColor(0xFF0B1016);
            final int n; final float[] p; final byte[] tg;
            synchronized (Lidar3DActivity.this) { n = pn; p = px; tg = ptag; }
            if (fitPending && n > 0) { fit(p, n); fitPending = false; if (n > 2000) autoFit = false; }
            double cyw = Math.cos(Math.toRadians(yaw)), syw = Math.sin(Math.toRadians(yaw)), cp = Math.cos(Math.toRadians(pitch)), sp = Math.sin(Math.toRadians(pitch));
            double f = Math.min(W, H) * 0.9;
            // mřížka 1 m na úrovni z = 0
            int gs = (int) Math.min(30, Math.ceil(dist));
            for (int g = -gs; g <= gs; g++) {
                line(c, cx + g - (cx % 1), cy - gs, 0, cx + g - (cx % 1), cy + gs, 0, cyw, syw, cp, sp, f, W, H);
                line(c, cx - gs, cy + g - (cy % 1), 0, cx + gs, cy + g - (cy % 1), 0, cyw, syw, cp, sp, f, W, H);
            }
            float zmin = Float.MAX_VALUE, zmax = -Float.MAX_VALUE;
            int st = Math.max(1, n / 250000);
            for (int i = 0; i < n; i += st) { float z = p[3 * i + 2]; if (z < sliceLo || z > sliceHi) continue; if (z < zmin) zmin = z; if (z > zmax) zmax = z; }
            for (int i = 0; i < bn.length; i++) bn[i] = 0;
            for (int i = 0; i < n; i += st) {
                float z = p[3 * i + 2]; if (z < sliceLo || z > sliceHi) continue;
                double x = p[3 * i] - cx, y = p[3 * i + 1] - cy, zz = z - cz;
                double xr = cyw * x - syw * y, yr = syw * x + cyw * y;            // otočení kolem svislé osy
                double depth = dist + cp * yr - sp * zz, up = sp * yr + cp * zz;   // kamera nad cílem, sklon pitch dolů
                if (depth < 0.1) continue;
                float sx = (float) (W / 2 + f * xr / depth), sy = (float) (H / 2 - f * up / depth);
                if (sx < 0 || sy < 0 || sx > W || sy > H) continue;
                int b = colorMode == 0 ? bucketZ(z, zmin, zmax) : colorMode == 1 ? RAMP.length + (tg[i] == 2 ? 1 : 0) : RAMP.length;
                if (colorMode == 1 && tg[i] == 1) b = 0;
                float[] a = buck[b]; if (bn[b] + 2 > a.length) { float[] q = new float[a.length * 2]; System.arraycopy(a, 0, q, 0, bn[b]); buck[b] = a = q; }
                a[bn[b]++] = sx; a[bn[b]++] = sy;
            }
            for (int b = 0; b < bn.length; b++) {
                if (bn[b] == 0) continue;
                int col = b < RAMP.length ? (colorMode == 1 && b == 0 ? 0x29B6F6 : RAMP[b]) : b == RAMP.length ? (colorMode == 1 ? 0x66BB6A : 0xB0BEC5) : 0xFFCA28;
                pt.setColor(0xFF000000 | col);
                c.drawPoints(buck[b], 0, bn[b], pt);
            }
            String info = n == 0 ? "Mračno je prázdné – Konfigurace… a Start" : String.format(Locale.US, "%d bodů · výška %.1f až %.1f m · tah = otáčení, 2 prsty = posun a zoom, 2× klepnout = celé", n, zmin == Float.MAX_VALUE ? 0 : zmin, zmax == -Float.MAX_VALUE ? 0 : zmax);
            c.drawText(info, 8 * d, H - 8 * d, tx);
        }

        private int bucketZ(float z, float a, float b) { float t = b > a ? (z - a) / (b - a) : 0.5f; return Math.max(0, Math.min(RAMP.length - 1, (int) (t * RAMP.length))); }

        private void line(Canvas c, double x0, double y0, double z0, double x1, double y1, double z1, double cyw, double syw, double cp, double sp, double f, int W, int H) {
            float[] a = proj(x0, y0, z0, cyw, syw, cp, sp, f, W, H), b = proj(x1, y1, z1, cyw, syw, cp, sp, f, W, H);
            if (a != null && b != null) c.drawLine(a[0], a[1], b[0], b[1], gr);
        }
        private float[] proj(double x, double y, double z, double cyw, double syw, double cp, double sp, double f, int W, int H) {
            x -= cx; y -= cy; z -= cz;
            double xr = cyw * x - syw * y, yr = syw * x + cyw * y, depth = dist + cp * yr - sp * z, up = sp * yr + cp * z;
            if (depth < 0.2) return null;
            return new float[] { (float) (W / 2 + f * xr / depth), (float) (H / 2 - f * up / depth) };
        }

        @Override public boolean onTouchEvent(MotionEvent e) {
            int pc = e.getPointerCount(), act = e.getAction() & MotionEvent.ACTION_MASK;
            if (act == MotionEvent.ACTION_DOWN) {
                long now = System.currentTimeMillis();
                if (now - lastTap < 300) { fitPending = true; invalidate(); }
                lastTap = now;
            }
            if (pc >= 2) {
                float mx = (e.getX(0) + e.getX(1)) / 2, my = (e.getY(0) + e.getY(1)) / 2;
                float sp = (float) Math.hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1));
                if (lastPointers >= 2 && act == MotionEvent.ACTION_MOVE) {
                    if (lsp > 10) dist = Math.max(0.5, Math.min(500, dist * lsp / Math.max(10, sp)));
                    double k = dist / (Math.min(getWidth(), getHeight()) * 0.9);
                    double dx = -(mx - lx) * k, dy = (my - ly) * k;                  // posun v rovině obrazu
                    double cyw = Math.cos(Math.toRadians(yaw)), syw = Math.sin(Math.toRadians(yaw));
                    cx += cyw * dx + syw * dy * Math.sin(Math.toRadians(pitch)); cy += -syw * dx + cyw * dy * Math.sin(Math.toRadians(pitch)); cz += dy * Math.cos(Math.toRadians(pitch));
                }
                lx = mx; ly = my; lsp = sp; lastPointers = pc; autoFit = false; invalidate(); return true;
            }
            if (act == MotionEvent.ACTION_MOVE && lastPointers == 1) {
                yaw += (e.getX() - lx) * 0.4; pitch = Math.max(-89, Math.min(89, pitch + (e.getY() - ly) * 0.3)); autoFit = false; invalidate();
            }
            lx = e.getX(); ly = e.getY(); lastPointers = act == MotionEvent.ACTION_UP ? 0 : 1;
            return true;
        }
    }
}
