package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.content.SharedPreferences;
import android.net.Uri;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.io.File;
import java.util.List;
import java.util.Map;

/**
 * Synchronizace telefonů: na stejné Wi-Fi se telefony s otevřeným panelem najdou samy, klepnutí na druhý telefon
 * (jeho čtyřmístný kód stačí zadat jednou) vymění domy, 3D modely, mračna, vrstvy stromů, vložená místa,
 * spawnpointy a společná nastavení simulace oběma směry. Bez sítě: Balík MAROS (.zip) do MAROS/sync.
 */
public class SyncActivity extends Activity {
    private float d; private final Handler h = new Handler();
    private PhoneSync ps; private PhoneSync.Finder finder; private LinearLayout peers; private TextView status;
    private CheckBox big; private android.net.wifi.WifiManager.MulticastLock lock; private volatile boolean busy;
    static final int REQ_ZIP = 61;
    static final long BIG = 50L * 1024 * 1024;

    /** Nastavení simulace (operator_map) pro synchronizaci. */
    public static PhoneSync.Prefs prefs(Context c) {
        final SharedPreferences sp = c.getApplicationContext().getSharedPreferences("operator_map", Context.MODE_PRIVATE);
        return new PhoneSync.Prefs() {
            public Object get(String k) { Map<String, ?> m = sp.getAll(); return m.get(k); }
            public void put(String k, Object v) {
                SharedPreferences.Editor e = sp.edit();
                if (v == null) e.remove(k); else if (v instanceof Boolean) e.putBoolean(k, (Boolean) v); else if (v instanceof Integer) e.putInt(k, (Integer) v);
                else if (v instanceof Long) e.putLong(k, (Long) v); else if (v instanceof Float) e.putFloat(k, (Float) v); else if (v instanceof Double) e.putFloat(k, (float) (double) (Double) v); else e.putString(k, v.toString());
                e.commit();
            }
        };
    }
    static PhoneSync make(Context c) {
        return new PhoneSync(c.getApplicationContext().getFilesDir(), Environment.getExternalStorageDirectory(), prefs(c), android.os.Build.MANUFACTURER + " " + android.os.Build.MODEL);
    }

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        d = getResources().getDisplayMetrics().density;
        ps = make(this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(Ui.BG); root.setPadding((int) (14 * d), (int) (12 * d), (int) (14 * d), (int) (12 * d));
        root.addView(tv("Tento telefon: " + ps.name + "\nKód pro druhý telefon:  " + ps.code, 16, 0xFFFFFFFF));
        root.addView(tv("Na druhém telefonu otevři taky Synchronizaci (stejná Wi-Fi). Vymění se domy, 3D modely, mračna, vrstvy stromů, vložená místa a spawnpointy a nastavení simulace – oběma směry, jen co je nové. Smazané se smaže i tam.", 13, 0xFFB0BEC5));
        big = new CheckBox(this); big.setText("I velké soubory (nad 50 MB – mračna, skeny)"); big.setTextColor(0xFFFFFFFF); big.setChecked(true); root.addView(big);
        root.addView(tv("Telefony v síti:", 15, 0xFF80CBC4));
        peers = new LinearLayout(this); peers.setOrientation(LinearLayout.VERTICAL); root.addView(peers);
        root.addView(btn("Připojit podle IP adresy…", new Runnable() { public void run() { ipDialog(); } }));
        root.addView(tv("Bez sítě:", 15, 0xFF80CBC4));
        root.addView(btn("Vytvořit Balík MAROS (.zip) a poslat…", new Runnable() { public void run() { exportZip(); } }));
        root.addView(btn("Načíst Balík MAROS…", new Runnable() { public void run() { pickZip(); } }));
        status = tv(ps.last, 13, 0xFFFFE082); root.addView(status);
        ScrollView sv = new ScrollView(this); sv.addView(root);
        LinearLayout all = new LinearLayout(this); all.setOrientation(LinearLayout.VERTICAL); all.setBackgroundColor(Ui.BG);
        Ui.header(this, all, "Synchronizace telefonů", new Runnable() { public void run() { finish(); } });
        all.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1)); setContentView(all);
        try { android.net.wifi.WifiManager wm = (android.net.wifi.WifiManager) getApplicationContext().getSystemService(Context.WIFI_SERVICE); lock = wm.createMulticastLock("maros-sync"); lock.setReferenceCounted(false); lock.acquire(); } catch (Throwable e) { }
        try { ps.start(); } catch (Exception e) { status.setText("Nejde poslouchat na síti: " + e.getMessage()); }
        ps.onPulled = new PhoneSync.OnPulled() { public void pulled(final PhoneSync.Stats st, final Exception err) { runOnUiThread(new Runnable() { public void run() {
            if (err == null) { done(); status.setText("Druhý telefon poslal: " + st.text()); } else status.setText("Druhý telefon: " + err.getMessage());
        } }); } };
        finder = new PhoneSync.Finder(ps.id); finder.start();
        h.post(refresh);
    }
    private final Runnable refresh = new Runnable() { public void run() {
        if (isFinishing()) return;
        List<PhoneSync.Peer> l = finder.list();
        peers.removeAllViews();
        if (l.isEmpty()) peers.addView(tv("hledám… (druhý telefon musí mít otevřenou Synchronizaci)", 13, 0xFF90A4AE));
        for (final PhoneSync.Peer p : l) peers.addView(btn("⇄ Synchronizovat s " + p.name + "  (" + p.ip + ")", new Runnable() { public void run() { go(p.ip, p.port, p.id); } }));
        ps.maxBytesForPeer = big.isChecked() ? Long.MAX_VALUE : BIG;
        h.postDelayed(this, 1500);
    } };
    private void go(final String ip, final int port, final String peerId) {
        if (busy) return;
        final SharedPreferences sp = getSharedPreferences("operator_map", MODE_PRIVATE);
        String known = peerId != null ? sp.getString("sync.peer." + peerId, null) : null;
        if (known != null) { run(ip, port, known, peerId); return; }
        final EditText et = new EditText(this); et.setInputType(android.text.InputType.TYPE_CLASS_NUMBER); et.setHint("4 číslice");
        new AlertDialog.Builder(this).setTitle("Kód druhého telefonu (je vidět na jeho obrazovce)").setView(cz.maros.phonemodule.compat.Look.pad(et)).setPositiveButton("Synchronizovat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) {
            run(ip, port, et.getText().toString().trim(), peerId); } }).setNegativeButton("Zrušit", null).show();
    }
    private void run(final String ip, final int port, final String code, final String peerId) {
        busy = true; status.setText("Synchronizuji…");
        final long max = big.isChecked() ? Long.MAX_VALUE : BIG;
        new Thread(new Runnable() { public void run() {
            String msg; boolean ok = false;
            try {
                PhoneSync.Stats st = ps.sync(ip, port, code, max, new PhoneSync.Progress() { public void step(final String what, final double f) { runOnUiThread(new Runnable() { public void run() { status.setText(String.format(java.util.Locale.US, "Stahuji %s  %.0f %%", what, f * 100)); } }); } });
                msg = "Hotovo – staženo od " + st.text() + "\nDruhý telefon si teď stahuje naše změny."; ok = true;
                if (peerId != null) getSharedPreferences("operator_map", MODE_PRIVATE).edit().putString("sync.peer." + peerId, code).commit();
            } catch (Exception e) { msg = "Chyba: " + e.getMessage(); if (peerId != null && String.valueOf(e.getMessage()).contains("kód")) getSharedPreferences("operator_map", MODE_PRIVATE).edit().remove("sync.peer." + peerId).commit(); }
            final String m2 = msg; final boolean ok2 = ok;
            runOnUiThread(new Runnable() { public void run() { busy = false; status.setText(m2); if (ok2) done(); } });
        } }).start();
    }
    private void ipDialog() {
        final EditText et = new EditText(this); et.setHint("např. 192.168.1.23");
        new AlertDialog.Builder(this).setTitle("IP adresa druhého telefonu").setView(cz.maros.phonemodule.compat.Look.pad(et)).setPositiveButton("Dál", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) {
            go(et.getText().toString().trim(), PhoneSync.PORT, null); } }).setNegativeButton("Zrušit", null).show();
    }
    /** Po synchronizaci: modely domů a simulace se načtou znovu. */
    private void done() { synchronized (PropertyActivity.class) { PropertyActivity.store = null; } }
    private void exportZip() {
        if (busy) return; busy = true; status.setText("Balím…");
        final long max = big.isChecked() ? Long.MAX_VALUE : BIG;
        new Thread(new Runnable() { public void run() {
            String msg; File out = null;
            try {
                out = new File(Environment.getExternalStorageDirectory(), "MAROS/sync/Balik MAROS " + new java.text.SimpleDateFormat("yyyy-MM-dd HH-mm", java.util.Locale.US).format(new java.util.Date()) + ".zip");
                int n = ps.exportZip(out, max, null);
                msg = String.format(java.util.Locale.US, "Balík: %d souborů, %.1f MB → MAROS/sync/%s", n, out.length() / 1048576.0, out.getName());
            } catch (Exception e) { msg = "Chyba: " + e.getMessage(); out = null; }
            final String m2 = msg; final File f2 = out;
            runOnUiThread(new Runnable() { public void run() {
                busy = false; status.setText(m2);
                if (f2 == null) return;
                try {
                    Intent i = new Intent(Intent.ACTION_SEND); i.setType("application/zip"); try { android.os.StrictMode.setVmPolicy(new android.os.StrictMode.VmPolicy.Builder().build()); } catch (Throwable t) { }
                    i.putExtra(Intent.EXTRA_STREAM, Uri.fromFile(f2)); i.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
                    startActivity(Intent.createChooser(i, "Poslat Balík MAROS"));
                } catch (Throwable t) { toast("Balík je v MAROS/sync – zkopíruj ho do druhého telefonu"); }
            } });
        } }).start();
    }
    private void pickZip() {
        Intent i = new Intent(Intent.ACTION_GET_CONTENT); i.setType("*/*"); i.addCategory(Intent.CATEGORY_OPENABLE);
        try { startActivityForResult(Intent.createChooser(i, "Balík MAROS (.zip)"), REQ_ZIP); } catch (Exception e) { toast("Zkopíruj balík do MAROS/sync"); }
    }
    @Override protected void onActivityResult(int rq, int rc, final Intent data) {
        super.onActivityResult(rq, rc, data);
        if (rq != REQ_ZIP || rc != RESULT_OK || data == null || data.getData() == null) return;
        busy = true; status.setText("Načítám balík…");
        final Uri u = data.getData();
        new Thread(new Runnable() { public void run() {
            String msg; boolean ok = false;
            File tmp = new File(getCacheDir(), "balik.zip");
            try {
                java.io.InputStream in = getContentResolver().openInputStream(u); java.io.FileOutputStream o = new java.io.FileOutputStream(tmp);
                byte[] buf = new byte[65536]; try { for (int r; (r = in.read(buf)) > 0; ) o.write(buf, 0, r); } finally { in.close(); o.close(); }
                PhoneSync.Stats st = ps.importZip(tmp, null);
                msg = "Balík načten – " + st.text(); ok = true;
            } catch (Exception e) { msg = "Chyba: " + e.getMessage(); }
            finally { tmp.delete(); }
            final String m2 = msg; final boolean ok2 = ok;
            runOnUiThread(new Runnable() { public void run() { busy = false; status.setText(m2); if (ok2) done(); } });
        } }).start();
    }
    @Override protected void onDestroy() {
        super.onDestroy();
        h.removeCallbacks(refresh);
        if (finder != null) finder.finish();
        if (ps != null) ps.stop();
        try { if (lock != null) lock.release(); } catch (Throwable e) { }
    }
    private TextView tv(String s, float sz, int c) { TextView t = new TextView(this); t.setText(s); t.setTextSize(sz); t.setTextColor(c); t.setPadding(0, (int) (6 * d), 0, (int) (4 * d)); return t; }
    private Button btn(String s, final Runnable r) { Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(s); b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } }); return b; }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }
}
