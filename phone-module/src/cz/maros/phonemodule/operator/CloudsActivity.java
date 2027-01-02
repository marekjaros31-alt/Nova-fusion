package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.app.ProgressDialog;
import android.content.DialogInterface;
import android.content.Intent;
import android.database.Cursor;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.net.Uri;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;
import android.widget.EditText;
import android.widget.HorizontalScrollView;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;

/**
 * Panel mračen bodů: všechna mračna v telefonu s náhledy (MAROS/clouds – stažená, importovaná a uložená z editoru,
 * MAROS/lidar3d – 3D lidar, MAROS/vision – skeny, Stažené). Import vlastních skenů (PLY, PCD, LAS, XYZ/PTS/TXT),
 * katalog hezkých veřejných mračen ke stažení (soubory, ZIP, Potree 1.x/2.0 z webu po úrovních detailu),
 * otevření v editoru (laso, zředění, šum, spojování skenů, ICP) a spojení více mračen.
 */
public class CloudsActivity extends Activity {
    private float d; private final Handler h = new Handler(); private LinearLayout list;
    private volatile boolean alive = true;
    private final ArrayList<Object[]> pending = new ArrayList<Object[]>(); private Thread worker;
    static final int REQ_IMPORT = 41;

    static File cloudDir() { File f = new File(Environment.getExternalStorageDirectory(), "MAROS/clouds"); f.mkdirs(); return f; }
    static File[] roots() {
        File ext = Environment.getExternalStorageDirectory();
        return new File[] { new File(ext, "MAROS/clouds"), new File(ext, "MAROS/lidar3d"), new File(ext, "MAROS/vision"), new File(ext, "MAROS/slam"), new File(ext, "Download") };
    }
    /** Všechna mračna v telefonu, nejnovější nahoře. */
    static List<File> listClouds() {
        ArrayList<File> out = new ArrayList<File>();
        for (File r : roots()) collect(r, out, 0);
        File[] a = out.toArray(new File[0]);
        Arrays.sort(a, new Comparator<File>() { public int compare(File x, File y) { long p = x.lastModified(), q = y.lastModified(); return p < q ? 1 : p > q ? -1 : 0; } });
        return new ArrayList<File>(Arrays.asList(a));
    }
    static void collect(File dir, List<File> out, int depth) {
        File[] fs = dir.listFiles(); if (fs == null || depth > 3) return;
        for (File f : fs) {
            if (f.isDirectory()) { if (!f.getName().startsWith(".") && !f.getName().equals("tiles")) collect(f, out, depth + 1); continue; }
            String n = f.getName().toLowerCase(Locale.ROOT);
            if (f.length() < 100 || n.endsWith(".part")) continue;
            if (!PointCloud.cloudFile(n)) continue;
            if ((n.endsWith(".txt") || n.endsWith(".csv")) && !dir.getAbsolutePath().contains("MAROS/clouds")) continue;   // texty jinde nejsou mračna
            if (n.endsWith(".ply") && dir.getName().equals("splat")) continue;
            out.add(f);
        }
    }

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        d = getResources().getDisplayMetrics().density;
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(Ui.BG);
        LinearLayout bar = new cz.maros.phonemodule.compat.Bar(this);
        TextView t = new TextView(this); t.setText("Mračna bodů"); t.setTextColor(0xFFE1F5FE); t.setTextSize(18);
        bar.addView(t);
        bar.addView(btn("Najít mračna", new Runnable() { public void run() { catalog(); } }));
        bar.addView(btn("Import souboru", new Runnable() { public void run() { importFile(); } }));
        bar.addView(btn("Z odkazu…", new Runnable() { public void run() { urlDialog(); } }));
        bar.addView(btn("Spojit více…", new Runnable() { public void run() { mergeDialog(); } }));
        bar.addView(btn("Limit bodů", new Runnable() { public void run() { limitDialog(); } }));
        bar.addView(btn("Obnovit", new Runnable() { public void run() { fill(); } }));
        bar.addView(btn("Zpět", new Runnable() { public void run() { finish(); } }));
        root.addView(bar);
        ScrollView sv = new ScrollView(this); list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL); list.setPadding((int) (8 * d), 0, (int) (8 * d), (int) (8 * d));
        sv.addView(list); root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
        fill();
    }
    @Override protected void onResume() { super.onResume(); if (list != null && list.getChildCount() > 0) fill(); }
    @Override protected void onDestroy() { alive = false; super.onDestroy(); }
    private Button btn(String s, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(s); b.setTextColor(0xFFFFFFFF); b.setBackgroundColor(0x99101820);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }
    private int maxPts() { return getSharedPreferences("maros_clouds", 0).getInt("maxPts", Integer.MAX_VALUE); }

    private void fill() {
        list.removeAllViews(); synchronized (pending) { pending.clear(); }
        List<File> fs = listClouds();
        TextView hd = new TextView(this); hd.setTextColor(0xFF4FC3F7); hd.setTextSize(15); hd.setPadding(0, (int) (10 * d), 0, (int) (4 * d));
        hd.setText("Mračna v telefonu (" + fs.size() + ") – klepni = otevřít, upravit, spojit");
        list.addView(hd);
        if (fs.isEmpty()) note("Zatím žádná. „Najít mračna“ = stáhnout ukázky (památky, letecký lidar, skeny místností ke spojení), „Import souboru“ = vlastní sken (PLY, PCD, LAS, XYZ, PTS).");
        for (final File f : fs) row(f);
    }
    private void note(String s) { TextView t = new TextView(this); t.setText(s); t.setTextColor(0xFF90A4AE); t.setTextSize(13); list.addView(t); }
    private void row(final File f) {
        LinearLayout r = new LinearLayout(this); cz.maros.phonemodule.compat.Look.card(r); r.setPadding((int) (6 * d), (int) (6 * d), (int) (6 * d), (int) (6 * d)); r.setGravity(Gravity.CENTER_VERTICAL);
        ImageView iv = new ImageView(this); iv.setBackgroundColor(0xFF1A2229);
        r.addView(iv, new LinearLayout.LayoutParams((int) (112 * d), (int) (84 * d)));
        LinearLayout tx = new LinearLayout(this); tx.setOrientation(LinearLayout.VERTICAL); tx.setPadding((int) (10 * d), 0, 0, 0);
        TextView a = new TextView(this); a.setText(f.getName()); a.setTextColor(0xFFFFFFFF); a.setTextSize(15);
        TextView b = new TextView(this); b.setTextColor(0xFFB0BEC5); b.setTextSize(12);
        b.setText(PointCloud.headerInfo(f) + String.format(Locale.US, " · %.1f MB · %s", f.length() / 1048576.0, f.getParentFile() != null ? f.getParentFile().getName() : ""));
        tx.addView(a); tx.addView(b); r.addView(tx, new LinearLayout.LayoutParams(0, -2, 1));
        r.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { menu(f); } });
        list.addView(r); View sp = new View(this); list.addView(sp, new LinearLayout.LayoutParams(-1, (int) (4 * d)));
        String key = f.getAbsolutePath() + ":" + f.lastModified() + ":" + f.length();
        Bitmap c = cached(key);
        if (c != null) iv.setImageBitmap(c); else { synchronized (pending) { pending.add(new Object[] { key, iv, f }); } startWorker(); }
    }
    private void menu(final File f) {
        final String[] it = { "Otevřít / upravit (laso, zředění, šum)", "Spojit s dalšími mračny…", "Přejmenovat…", "Smazat soubor", "Vložit do simulace (kam se díváš)", "Vyjmout z mapy a simulace (soubor zůstane)" };
        new AlertDialog.Builder(this).setTitle(f.getName()).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) {
            if (w == 0) startActivity(CloudEditActivity.open(CloudsActivity.this, f.getAbsolutePath()));
            else if (w == 1) mergeDialog(f);
            else if (w == 2) renameDialog(f);
            else if (w == 4) { Intent i = new Intent(CloudsActivity.this, SimActivity.class); i.putExtra("placeCloud", f.getAbsolutePath()); startActivity(i); }
            else if (w == 5) { int n = SimBase.removePlaced(CloudsActivity.this, f); toast(n > 0 ? "Vyjmuto z mapy a simulace (" + n + "×)" : "V mapě ani v simulaci nebylo"); }
            else new AlertDialog.Builder(CloudsActivity.this).setMessage("Smazat " + f.getName() + " z telefonu? Nejde vrátit.").setPositiveButton("Smazat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x2, int w2) { String ext = Environment.getExternalStorageDirectory().getAbsolutePath() + "/"; if (f.getAbsolutePath().startsWith(ext)) PhoneSync.markGone(SyncActivity.prefs(CloudsActivity.this), "f:ext:" + f.getAbsolutePath().substring(ext.length())); if (!f.delete()) toast("Nejde smazat"); fill(); } }).setNegativeButton("Zrušit", null).show();
        } }).show();
    }
    private void renameDialog(final File f) {
        final EditText et = new EditText(this); String n = f.getName(); final String ext = n.contains(".") ? n.substring(n.lastIndexOf('.')) : "";
        et.setText(n.substring(0, n.length() - ext.length())); et.setSingleLine(true);
        new AlertDialog.Builder(this).setTitle("Přejmenovat").setView(cz.maros.phonemodule.compat.Look.pad(et)).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) {
            String nn = et.getText().toString().trim().replaceAll("[^\\p{L}\\p{N} ._-]", "_"); if (nn.isEmpty()) return;
            File t = new File(f.getParentFile(), nn + ext); if (t.exists() || !f.renameTo(t)) toast("Nejde přejmenovat"); fill();
        } }).setNegativeButton("Zrušit", null).show();
    }
    private void mergeDialog() { mergeDialog(null); }
    private void mergeDialog(final File first) {
        final List<File> fs = listClouds(); if (fs.size() < 2) { toast("Ke spojení potřebuješ aspoň dvě mračna"); return; }
        String[] it = new String[fs.size()]; final boolean[] ch = new boolean[fs.size()];
        for (int i = 0; i < it.length; i++) { it[i] = fs.get(i).getName() + " · " + PointCloud.headerInfo(fs.get(i)); ch[i] = fs.get(i).equals(first); }
        new AlertDialog.Builder(this).setTitle("Vyber mračna ke spojení (první = pevné, ostatní se k němu srovnávají)").setMultiChoiceItems(it, ch, new DialogInterface.OnMultiChoiceClickListener() { public void onClick(DialogInterface x, int w, boolean on) { ch[w] = on; } })
            .setPositiveButton("Otevřít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) {
                List<String> p = new ArrayList<String>(); if (first != null) p.add(first.getAbsolutePath());
                for (int i = 0; i < ch.length; i++) if (ch[i] && !fs.get(i).equals(first)) p.add(fs.get(i).getAbsolutePath());
                if (p.size() < 2) { toast("Vyber aspoň dvě"); return; }
                startActivity(CloudEditActivity.open(CloudsActivity.this, p.toArray(new String[0])));
                toast("Aktivní mračno posuň/otoč na místo (Posun/otočení) a dolaď ICP, pak Uložit");
            } }).setNegativeButton("Zrušit", null).show();
    }
    private void limitDialog() {
        final int[] v = { Integer.MAX_VALUE, 1000000, 3000000, 8000000, 20000000 };
        String[] it = new String[v.length]; for (int i = 0; i < v.length; i++) it[i] = (v[i] == maxPts() ? "● " : "") + (v[i] == Integer.MAX_VALUE ? "Bez limitu – celé mračno (výchozí)" : PointCloud.fmtCount(v[i]) + " bodů");
        new AlertDialog.Builder(this).setTitle("Kolik bodů načíst (větší mračna se rovnoměrně zředí)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) {
            getSharedPreferences("maros_clouds", 0).edit().putInt("maxPts", v[w]).commit();
        } }).show();
    }

    // ---------------------------------------------------------------- náhledy
    private File thumbFile(String key) { File dd = new File(getCacheDir(), "cloudthumbs"); dd.mkdirs(); return new File(dd, Integer.toHexString(key.hashCode()) + ".png"); }
    private Bitmap cached(String key) { File f = thumbFile(key); return f.isFile() ? BitmapFactory.decodeFile(f.getAbsolutePath()) : null; }
    private void startWorker() {
        if (worker != null && worker.isAlive()) return;
        worker = new Thread(new Runnable() { public void run() {
            while (alive) {
                Object[] job; synchronized (pending) { if (pending.isEmpty()) return; job = pending.remove(0); }
                final String key = (String) job[0]; final ImageView iv = (ImageView) job[1]; File f = (File) job[2];
                Bitmap bm = null;
                try {
                    PointCloud pc = PointCloud.read(f, 120000, null);
                    bm = thumb(pc, 224, 168);
                    FileOutputStream o = new FileOutputStream(thumbFile(key)); bm.compress(Bitmap.CompressFormat.PNG, 90, o); o.close();
                } catch (Throwable t) { bm = null; }
                final Bitmap b2 = bm;
                h.post(new Runnable() { public void run() { if (b2 != null) iv.setImageBitmap(b2); } });
            }
        } }, "cloud-thumbs");
        worker.setPriority(Thread.MIN_PRIORITY); worker.start();
    }
    /** Náhled: šikmo shora (kurz 35°, sklon 35°), hloubková paměť, body 2×2 px. */
    static Bitmap thumb(PointCloud pc, int w, int hh) {
        int[] px = new int[w * hh]; Arrays.fill(px, 0xFF1A2229); float[] zb = new float[w * hh]; Arrays.fill(zb, Float.MAX_VALUE);
        float[] b = pc.bounds(true); float cx = (b[0] + b[3]) / 2, cy = (b[1] + b[4]) / 2, cz = (b[2] + b[5]) / 2;
        double ya = Math.toRadians(35), pa = Math.toRadians(35), cyw = Math.cos(ya), syw = Math.sin(ya), cp = Math.cos(pa), sp = Math.sin(pa);
        int n = pc.n; float[] sx = new float[n], sy = new float[n], dz = new float[n];
        float mnx = Float.MAX_VALUE, mxx = -Float.MAX_VALUE, mny = Float.MAX_VALUE, mxy = -Float.MAX_VALUE;
        for (int i = 0; i < n; i++) {
            double x = pc.p[3 * i] - cx, y = pc.p[3 * i + 1] - cy, z = pc.p[3 * i + 2] - cz;
            double xr = x * cyw - y * syw, yr = x * syw + y * cyw;              // otočení kolem svislé osy
            double v = z * cp - yr * sp, dep = yr * cp + z * sp;
            sx[i] = (float) xr; sy[i] = (float) v; dz[i] = (float) dep;
            if (sx[i] < mnx) mnx = sx[i]; if (sx[i] > mxx) mxx = sx[i]; if (sy[i] < mny) mny = sy[i]; if (sy[i] > mxy) mxy = sy[i];
        }
        float s = Math.min((w - 8) / Math.max(1e-6f, mxx - mnx), (hh - 8) / Math.max(1e-6f, mxy - mny));
        float lo = b[2], hi = Math.max(b[5], b[2] + 1e-3f);
        for (int i = 0; i < n; i++) {
            int u = (int) ((sx[i] - mnx) * s + (w - (mxx - mnx) * s) / 2), v = (int) (hh - ((sy[i] - mny) * s + (hh - (mxy - mny) * s) / 2));
            int c = pc.c != null ? pc.c[i] : CloudView.ramp((pc.p[3 * i + 2] - lo) / (hi - lo));
            for (int du = 0; du < 2; du++) for (int dv = 0; dv < 2; dv++) {
                int uu = u + du, vv = v + dv; if (uu < 0 || vv < 0 || uu >= w || vv >= hh) continue;
                int k = vv * w + uu; if (dz[i] < zb[k]) { zb[k] = dz[i]; px[k] = c; }
            }
        }
        return Bitmap.createBitmap(px, w, hh, Bitmap.Config.ARGB_8888);
    }

    // ---------------------------------------------------------------- import
    private void importFile() {
        Intent i = new Intent(Intent.ACTION_GET_CONTENT); i.setType("*/*"); i.addCategory(Intent.CATEGORY_OPENABLE);
        try { startActivityForResult(Intent.createChooser(i, "Vyber mračno (PLY, PCD, LAS, XYZ, PTS)"), REQ_IMPORT); }
        catch (Exception e) { toast("Není správce souborů. Zkopíruj soubor do složky MAROS/clouds nebo Stažené."); }
    }
    @Override protected void onActivityResult(int rq, int rs, Intent data) {
        super.onActivityResult(rq, rs, data);
        if (rq != REQ_IMPORT || rs != RESULT_OK || data == null || data.getData() == null) return;
        final Uri u = data.getData(); String nm = null;
        try { Cursor c = getContentResolver().query(u, new String[] { "_display_name" }, null, null, null); if (c != null) { if (c.moveToFirst()) nm = c.getString(0); c.close(); } } catch (Exception e) { }
        if (nm == null) nm = u.getLastPathSegment() != null ? new File(u.getLastPathSegment()).getName() : "import.ply";
        final String name = nm;
        if (!PointCloud.cloudFile(name) && !name.toLowerCase(Locale.ROOT).endsWith(".zip")) { toast("Neznámý formát: " + name + " (umím PLY, PCD, LAS, XYZ, PTS, TXT, ZIP s nimi)"); return; }
        task("Import " + name, new Job() { public String run(Prog pr) throws Exception {
            InputStream in = getContentResolver().openInputStream(u);
            try {
                if (name.toLowerCase(Locale.ROOT).endsWith(".zip")) { int k = unzipClouds(in, new File(cloudDir(), name.replaceFirst("\\.zip$", "")), pr); return "Rozbaleno " + k + " mračen"; }
                File out = uniq(new File(cloudDir(), name)); copy(in, out, -1, pr); return "Importováno: " + out.getName();
            } finally { in.close(); }
        } });
    }
    static File uniq(File f) {
        if (!f.exists()) return f;
        String n = f.getName(), ext = n.contains(".") ? n.substring(n.lastIndexOf('.')) : "", b = n.substring(0, n.length() - ext.length());
        for (int i = 2; ; i++) { File g = new File(f.getParentFile(), b + " (" + i + ")" + ext); if (!g.exists()) return g; }
    }

    // ---------------------------------------------------------------- stahování
    interface Prog { boolean step(String w, double f); }
    interface Job { String run(Prog pr) throws Exception; }
    private void task(String title, final Job job) {
        final ProgressDialog pd = new ProgressDialog(this); pd.setTitle(title); pd.setMessage("…"); pd.setCancelable(true);
        final boolean[] cancel = { false };
        pd.setOnCancelListener(new DialogInterface.OnCancelListener() { public void onCancel(DialogInterface x) { cancel[0] = true; } });
        pd.show();
        new Thread(new Runnable() { public void run() {
            String msg;
            try { msg = job.run(new Prog() { public boolean step(final String w, final double f) { h.post(new Runnable() { public void run() { pd.setMessage(w + (f > 0 ? String.format(Locale.US, " · %.0f %%", Math.min(100, f * 100)) : "")); } }); return !cancel[0]; } }); }
            catch (Throwable t) { msg = cancel[0] ? "Zrušeno" : t instanceof OutOfMemoryError ? "Došla paměť – sniž Limit bodů" : "Chyba: " + (t.getMessage() != null ? t.getMessage() : t.toString()); }
            final String m2 = msg;
            h.post(new Runnable() { public void run() { try { pd.dismiss(); } catch (Exception e) { } if (m2 != null) toast(m2); fill(); } });
        } }).start();
    }
    static PointCloud.Progress pp(final Prog p) { return new PointCloud.Progress() { public boolean step(String w, double f) { return p.step(w, f); } }; }
    static void copy(InputStream in, File out, long total, Prog pr) throws IOException {
        File tmp = new File(out.getPath() + ".part"); OutputStream o = new FileOutputStream(tmp);
        try {
            byte[] b = new byte[1 << 16]; long k = 0; int r; long lastT = 0;
            while ((r = in.read(b)) > 0) {
                o.write(b, 0, r); k += r;
                long t = System.currentTimeMillis();
                if (t - lastT > 300) { lastT = t; if (!pr.step(String.format(Locale.US, "%.1f%s MB", k / 1048576.0, total > 0 ? String.format(Locale.US, " / %.1f", total / 1048576.0) : ""), total > 0 ? (double) k / total : 0)) throw new IOException("zrušeno"); }
            }
        } finally { o.close(); }
        if (out.exists()) out.delete();
        if (!tmp.renameTo(out)) throw new IOException("nejde uložit " + out.getName());
    }
    static int unzipClouds(InputStream in, File dir, Prog pr) throws IOException {
        dir.mkdirs(); ZipInputStream z = new ZipInputStream(in); ZipEntry e; int k = 0;
        try {
            while ((e = z.getNextEntry()) != null) {
                String n = new File(e.getName()).getName();
                if (e.isDirectory() || !PointCloud.cloudFile(n) || n.startsWith(".")) continue;
                if (n.toLowerCase(Locale.ROOT).endsWith(".txt") || n.toLowerCase(Locale.ROOT).endsWith(".log")) continue;
                copy(new java.io.FilterInputStream(z) { @Override public void close() { } }, new File(dir, n), e.getSize(), pr); k++;
            }
        } finally { z.close(); }
        return k;
    }
    static InputStream http(String url, long[] len) throws IOException {
        HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
        c.setConnectTimeout(20000); c.setReadTimeout(60000); c.setRequestProperty("User-Agent", "MAROS-Phone"); c.setInstanceFollowRedirects(true);
        int code = c.getResponseCode();
        for (int i = 0; i < 4 && code >= 300 && code < 400; i++) {                // přesměrování (GitHub → úložiště)
            String loc = c.getHeaderField("Location"); c.disconnect(); if (loc == null) break;
            c = (HttpURLConnection) new URL(new URL(url), loc).openConnection(); c.setConnectTimeout(20000); c.setReadTimeout(60000); c.setRequestProperty("User-Agent", "MAROS-Phone"); code = c.getResponseCode();
        }
        if (code >= 400) throw new IOException("HTTP " + code);
        len[0] = c.getContentLength();
        return c.getInputStream();
    }

    // ---------------------------------------------------------------- katalog nalezených mračen
    static final String GH = "https://github.com/isl-org/open3d_downloads/releases/download/20220201-data/";
    static final String WLU = "https://3d.wlu.edu/v21/pointclouds/";
    /** {název, popis, typ (file/zip/potree), adresa, název souboru} */
    static final String[][] CAT = {
        { "Florencie – katedrála Duomo", "laserový sken celé katedrály (1,6 mld. bodů, Washington and Lee Univ.) – stáhne se zvolený počet bodů", "potree", WLU + "Duomo/Duomo_20250728/metadata.json", "Duomo Florencie" },
        { "Florencie – baptisterium", "laserový sken baptisteria San Giovanni (Potree 2.0)", "potree", WLU + "Baptistery/Baptistery_20260317/metadata.json", "Baptisterium Florencie" },
        { "Florencie – Palazzo Vecchio", "sken radnice a náměstí (Potree 2.0)", "potree", WLU + "PalazzoVecchio/PV20241204/metadata.json", "Palazzo Vecchio" },
        { "Florencie – San Lorenzo", "bazilika San Lorenzo (Potree 2.0)", "potree", WLU + "Lorenzo/SanLorenzo_20240111/metadata.json", "San Lorenzo" },
        { "Kaple Washington and Lee", "univerzitní kaple, interiér i exteriér (Potree 2.0)", "potree", WLU + "chapel/metadata.json", "University Chapel" },
        { "Lev Takanawa (Potree)", "barevný fotogrammetrický sken sochy lva, 270 tis. bodů", "potree", "https://raw.githubusercontent.com/potree/potree/develop/pointclouds/lion_takanawa/cloud.js", "Lev Takanawa" },
        { "Letecký lidar – Švýcarsko (Potree)", "pole a cesty z dronu/letadla, 500 tis. bodů s barvou", "potree", "https://raw.githubusercontent.com/potree/potree/develop/pointclouds/vol_total/cloud.js", "Vol total letecky lidar" },
        { "Autzen – letecký lidar (LAS)", "Oregon, USA: stadion a okolí, LAS s barvou a intenzitou, 3,7 MB", "file", "https://raw.githubusercontent.com/PDAL/PDAL/master/test/data/las/autzen_trim.las", "Autzen letecky lidar.las" },
        { "Orel – barevný sken (PLY)", "sken sochy orla, 800 tis. bodů s barvou, 22 MB (Open3D)", "file", GH + "EaglePointCloud.ply", "Orel.ply" },
        { "Obývák – RGB-D sken (PLY)", "fragment obýváku z hloubkové kamery, 200 tis. bodů (Redwood / Open3D)", "file", GH + "fragment.ply", "Obyvak fragment.ply" },
        { "3 skeny pokoje ke spojení (PCD)", "tři překrývající se skeny – na zkoušku Spojit + Doladit ICP, 11 MB", "zip", GH + "DemoICPPointClouds.zip", "Skeny ke spojeni" },
        { "2 barevné fragmenty ke spojení (PLY)", "dva barevné skeny místnosti s překryvem, 4,7 MB", "zip", GH + "DemoColoredICPPointClouds.zip", "Barevne fragmenty" },
        { "Stůl – laserový sken (PCD)", "laserový skener LMS400, 460 tis. bodů s intenzitou (PCL)", "file", "https://raw.githubusercontent.com/PointCloudLibrary/data/master/tutorials/table_scene_lms400.pcd", "Stul laser LMS400.pcd" },
        { "Stůl s hrnkem – stereo (PCD)", "stereo kamera s barvou, 200 tis. bodů (PCL)", "file", "https://raw.githubusercontent.com/PointCloudLibrary/data/master/tutorials/table_scene_mug_stereo_textured.pcd", "Stul s hrnkem stereo.pcd" },
    };
    private void catalog() {
        String[] it = new String[CAT.length];
        for (int i = 0; i < CAT.length; i++) it[i] = CAT[i][0] + "\n   " + CAT[i][1];
        new AlertDialog.Builder(this).setTitle("Hezká veřejná mračna ke stažení").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) { fetch(CAT[w]); } }).show();
    }
    private void fetch(final String[] c) {
        if (c[2].equals("potree")) { budgetDialog(c[0], c[3], c[4]); return; }
        task("Stahuji " + c[0], new Job() { public String run(Prog pr) throws Exception {
            long[] len = { -1 }; InputStream in = http(c[3], len);
            try {
                if (c[2].equals("zip")) { int k = unzipClouds(in, new File(cloudDir(), c[4]), pr); return "Staženo " + k + " mračen do MAROS/clouds/" + c[4]; }
                File out = new File(cloudDir(), c[4]); copy(in, out, len[0], pr); return "Staženo: " + out.getName();
            } finally { in.close(); }
        } });
    }
    private void budgetDialog(final String title, final String url, final String name) {
        final long free = cloudDir().getUsableSpace(), room = Math.max(0, free - 300L * 1048576);
        final long[] v = { 500000, 3000000, 10000000, 30000000, 100000000, 300000000, Long.MAX_VALUE };
        String[] it = { "Náhled – 0,5 mil. bodů", "3 mil. bodů (~60 MB)", "10 mil. bodů (~190 MB)", "30 mil. bodů (~570 MB)", "100 mil. bodů (~1,9 GB)", "300 mil. bodů (~5,7 GB)",
                String.format(Locale.US, "Celé mračno – omezuje jen volné místo (%.1f GB volno)", free / 1073741824.0) };
        new AlertDialog.Builder(this).setTitle(title + " – kolik bodů stáhnout (rovnou do souboru, paměť telefonu nevadí)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, final int w) {
            task("Stahuji " + title, new Job() { public String run(Prog pr) throws Exception {
                File out = uniq(new File(cloudDir(), name + ".ply"));
                long n = PotreeFetch.loadToFile(url, v[w], out, room, PotreeFetch.HTTP, pp(pr));
                boolean full = out.length() + 64L * 1048576 > room && v[w] == Long.MAX_VALUE;
                return "Staženo " + PointCloud.fmtCount(n) + String.format(Locale.US, " bodů (%.0f MB) → %s", out.length() / 1048576.0, out.getName())
                        + (full ? "\nDošlo místo v telefonu – mračno je jen částečné (rovnoměrně po úrovních)." : "")
                        + (n > PointCloud.memCap() ? "\nProhlížeč a simulace ho při otevření rovnoměrně zředí na to, co unese paměť; soubor je celý (i pro PC)." : "");
            } });
        } }).show();
    }
    private void urlDialog() {
        final EditText et = new EditText(this); et.setHint("https://…/metadata.json, cloud.js, .ply, .las, .pcd, .zip"); et.setSingleLine(true);
        new AlertDialog.Builder(this).setTitle("Stáhnout mračno z odkazu").setMessage("Potree (metadata.json / cloud.js) se stáhne po úrovních detailu, soubory celé.").setView(cz.maros.phonemodule.compat.Look.pad(et))
            .setPositiveButton("Stáhnout", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) {
                String u = et.getText().toString().trim(); if (!u.startsWith("http")) { toast("Zadej odkaz začínající http"); return; }
                String low = u.toLowerCase(Locale.ROOT), nm = u.replaceFirst("[?#].*$", ""); nm = nm.substring(nm.lastIndexOf('/') + 1);
                if (low.contains("metadata.json") || low.contains("cloud.js")) {
                    String p = u.replaceFirst("/[^/]*$", ""); String nn = p.substring(p.lastIndexOf('/') + 1);
                    budgetDialog(nn, u, nn.replaceAll("[^\\p{L}\\p{N} ._-]", "_"));
                } else if (low.endsWith(".zip")) fetch(new String[] { nm, "", "zip", u, nm.replaceFirst("\\.zip$", "") });
                else if (PointCloud.cloudFile(nm)) fetch(new String[] { nm, "", "file", u, nm.replaceAll("[^\\p{L}\\p{N} ._-]", "_") });
                else toast("Neznámý typ odkazu");
            } }).setNegativeButton("Zrušit", null).show();
    }
}
