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
        LinearLayout bar = new LinearLayout(this);
        addBtn(bar, "Zpět", 0xFF263340, new Runnable() { public void run() { finish(); } });
        addBtn(bar, "Konfigurace…", 0xFF1565C0, new Runnable() { public void run() { configWizard(); } });
        runBtn = addBtn(bar, "Start", 0xFF2E7D32, new Runnable() { public void run() { toggleRun(); } });
        addBtn(bar, "Reset", 0xFF6D4C41, new Runnable() { public void run() { post("reset=1", "Mračno vymazáno"); clearLocal(); } });
        addBtn(bar, "Zpracování…", 0xFF5E35B1, new Runnable() { public void run() { processDialog(); } });
        addBtn(bar, "Uložit", 0xFF00897B, new Runnable() { public void run() { save(); } });
        root.addView(bar);
        status = new TextView(this); status.setTextColor(0xFFCFD8DC); status.setTextSize(11); status.setPadding((int) (6 * d), (int) (2 * d), (int) (6 * d), (int) (2 * d));
        root.addView(status);
        view = new CloudView(this);
        root.addView(view, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1));
        setContentView(root);
        if (urls.length == 0) status.setText("Není připojený modul – 3D sken skládá telefon modulu (vyber modul v aplikaci operátora)");
        h.post(poll);
    }

    @Override protected void onDestroy() { alive = false; super.onDestroy(); }

    private Button addBtn(LinearLayout bar, String t, int col, final Runnable r) {
        Button b = new Button(this);
        b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, (int) (42 * d), 1); lp.leftMargin = (int) (2 * d);
        bar.addView(b, lp); return b;
    }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }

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
        String cfg = o.optInt("lidars") == 2 ? (o.optBoolean("rotating") ? "2 lidary: vodorovný SLAM + svislý na krku" : "2 lidary: vodorovný SLAM + svislý pevně")
                : "1 lidar z ruky (IMU" + (o.optInt("posSrc") == 3 ? ")" : " + GPS)");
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
        post(run ? "run=0" : "run=1" + cfgQuery(), run ? "Sken zastaven" : "Sken spuštěn");
    }

    private String cfgQuery() {
        StringBuilder q = new StringBuilder();
        String[] k = { "lidars", "scanSrc", "rotating", "mountRoll", "mountPitch", "mountYaw", "height", "fwd", "posSrc", "voxel", "maxR" };
        String[] def = { "1", "0", "0", "0", "0", "0", "1.2", "0", "0", "0.05", "12" };
        for (int i = 0; i < k.length; i++) q.append('&').append(k[i]).append('=').append(prefs.getString(k[i], def[i]));
        return q.toString();
    }

    // ------------------------------------------------------------ konfigurace
    private void configWizard() {
        final String[] m = { "Jeden lidar – sken z ruky / dron (náklon a kurz z IMU, poloha z GPS)",
                "Dva lidary – vodorovný pro SLAM + svislý pevně (sken při jízdě)",
                "Dva lidary – vodorovný pro SLAM + svislý na otočném krku (sken dokola)" };
        new AlertDialog.Builder(this).setTitle("3D sken – kolik lidarů a jak").setItems(m, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, final int w) {
            final String[] sl = { "LiDAR Bridge (LDS, ~8 m)", "STL-27L na Sensor Hub Drone (25 m)" };
            new AlertDialog.Builder(Lidar3DActivity.this).setTitle(w == 0 ? "Kterým lidarem skenuješ" : "Který lidar je SVISLÝ (skenovací)").setItems(sl, new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int s) {
                SharedPreferences.Editor e = prefs.edit();
                e.putString("lidars", w == 0 ? "1" : "2").putString("scanSrc", String.valueOf(s)).putString("rotating", w == 2 ? "1" : "0");
                e.commit();
                mountDialog(w);
            } }).show();
        } }).show();
    }

    private void mountDialog(final int w) {
        final String[] lab; final double[][] mt;
        if (w == 0) {
            lab = new String[] { "Rovina lidaru vodorovně vůči desce s IMU (naklápíš celé zařízení)", "Rovina svisle, podél osy zařízení", "Rovina svisle, napříč" };
            mt = new double[][] { { 0, 0, 0 }, { 0, 90, 0 }, { 0, 90, 90 } };
        } else if (w == 1) {
            lab = new String[] { "Svisle napříč jízdou (pruhy přes chodbu, nejčastější)", "Svisle podél jízdy", "Šikmo 45° dopředu dolů" };
            mt = new double[][] { { 0, 90, 90 }, { 0, 90, 0 }, { 0, 45, 0 } };
        } else {
            lab = new String[] { "Svisle, nulový paprsek dopředu (jako kokpit, výchozí)", "Svisle, nulový paprsek nahoru" };
            mt = new double[][] { { 0, 90, 0 }, { 90, 90, 0 } };
        }
        new AlertDialog.Builder(this).setTitle("Montáž skenovacího lidaru").setItems(lab, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int k) {
            prefs.edit().putString("mountRoll", fmt(mt[k][0])).putString("mountPitch", fmt(mt[k][1])).putString("mountYaw", fmt(mt[k][2])).commit();
            numbersDialog(w);
        } }).show();
    }

    private void numbersDialog(final int w) {
        final String[] lab = { w == 0 ? "Výška lidaru nad zemí při skenování [m]" : "Výška svislého lidaru nad zemí [m]", "Svislý lidar před středem robota [m] (za ním záporně)",
                "Velikost voxelu [cm] (jeden bod na kostku)", "Největší vzdálenost [m]" };
        final String[] key = { "height", "fwd", "voxel", "maxR" };
        final String[] val = { prefs.getString("height", w == 0 ? "1.2" : "0.3"), prefs.getString("fwd", "0"), fmt(Double.parseDouble(prefs.getString("voxel", "0.05")) * 100), prefs.getString("maxR", "12") };
        final LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        final EditText[] ed = new EditText[lab.length];
        for (int i = 0; i < lab.length; i++) {
            if (w == 0 && i == 1) continue;
            TextView t = new TextView(this); t.setText(lab[i]); l.addView(t);
            ed[i] = new EditText(this); ed[i].setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED); ed[i].setText(val[i]); l.addView(ed[i]);
        }
        final String[] ps = w == 0 ? new String[] { "Poloha: GPS, když je fix (RTK nejlépe), jinak stojí", "Poloha: jen GPS (bez fixu se neskenuje)", "Bez polohy – skenuji z jednoho místa" }
                : new String[] { "Poloha: SLAM (vnitřek)", "Poloha: GPS (venku, RTK)", "Poloha: SLAM, bez SLAM GPS" };
        final int[] psv = w == 0 ? new int[] { 0, 2, 3 } : new int[] { 1, 2, 0 };
        TextView t = new TextView(this); t.setText("Zdroj polohy"); l.addView(t);
        final android.widget.RadioGroup rg = new android.widget.RadioGroup(this);
        int cur = Integer.parseInt(prefs.getString("posSrc", String.valueOf(psv[0])));
        for (int i = 0; i < ps.length; i++) { android.widget.RadioButton rb = new android.widget.RadioButton(this); rb.setText(ps[i]); rb.setId(100 + i); rg.addView(rb); if (psv[i] == cur) rb.setChecked(true); }
        if (rg.getCheckedRadioButtonId() < 0) rg.check(100);
        l.addView(rg);
        ScrollView sv = new ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle("Rozměry a poloha").setView(sv).setPositiveButton("Uložit a spustit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int x) {
            SharedPreferences.Editor e = prefs.edit();
            for (int i = 0; i < key.length; i++) {
                if (ed[i] == null) { if (i == 1) e.putString("fwd", "0"); continue; }
                try {
                    double v = Double.parseDouble(ed[i].getText().toString().replace(',', '.'));
                    if (i == 2) v = Math.max(1, Math.min(50, v)) / 100.0;
                    e.putString(key[i], fmt(v));
                } catch (NumberFormatException ignored) { }
            }
            e.putString("posSrc", String.valueOf(psv[Math.max(0, rg.getCheckedRadioButtonId() - 100)])).putBoolean("configured", true).commit();
            post("reset=1&run=1" + cfgQuery(), w == 0 ? "Skenuj: pomalu naklápěj a otáčej lidarem, ať rovina projde všechny směry" : w == 1 ? "Jeď pomalu (do 0,3 m/s) – sken roste za robotem" : "Krk se musí otáčet (kokpit / panel Lidary) – sken roste dokola");
            clearLocal();
        } }).setNegativeButton("Zrušit", null).show();
    }

    static String fmt(double v) { return String.format(Locale.US, "%.3f", v).replaceAll("0+$", "").replaceAll("\\.$", ""); }

    // ------------------------------------------------------------ zpracování a export
    private void processDialog() {
        final String[] it = { "Barva podle výšky", "Barva podle zdroje (z ruky / svislý / GPS)", "Jednobarevně", "Řez výškou…", "Celé mračno do obrazu", "Pohled shora", "Pohled zboku" };
        new AlertDialog.Builder(this).setTitle("Zpracování a zobrazení").setItems(it, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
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
