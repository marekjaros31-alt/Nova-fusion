package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.content.Intent;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Path;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Správce 3D modelů s náhledy: nemovitosti (domy a modely v mapě) a soubory modelů – ARCore / vizuální skeny
 * (MAROS/vision), stažené mapy a modely (MAROS/splat: .glb .obj .zip ze Sketchfabu a ukázek), Stažené.
 * Model jde vložit do mapy jako dům (Nemovitosti: adresa, GPS, zarovnání na OSM), do simulace volnou kamerou
 * (kam se díváš), projít interiér nebo v něm létat v 3D památkách. Gaussian splaty se jen otevírají v 3D památkách.
 */
public class ModelsActivity extends Activity {
    private float d;
    private final Handler h = new Handler();
    private LinearLayout list;
    private Props store;
    private volatile boolean alive = true;
    private final ArrayList<Object[]> pending = new ArrayList<Object[]>();   // {klíč, ImageView, zdroj}
    private Thread worker;

    static File[] roots() {
        File ext = Environment.getExternalStorageDirectory();
        return new File[] { new File(ext, "MAROS/vision"), new File(ext, "MAROS/splat"), new File(ext, "MAROS/models"), new File(ext, "Download") };
    }
    static boolean meshFile(String n) { n = n.toLowerCase(Locale.ROOT); return n.endsWith(".glb") || n.endsWith(".gltf") || n.endsWith(".obj") || n.endsWith(".stl") || n.endsWith(".ifc") || n.endsWith(".zip"); }
    static boolean splatFile(String n) { n = n.toLowerCase(Locale.ROOT); return n.endsWith(".spz") || n.endsWith(".splat") || n.endsWith(".ply"); }

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        d = getResources().getDisplayMetrics().density;
        store = PropertyActivity.store(this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(Ui.BG);
        LinearLayout bar = new cz.maros.phonemodule.compat.Bar(this);
        TextView t = new TextView(this); t.setText("Moje 3D modely"); t.setTextColor(0xFFE1F5FE); t.setTextSize(18); t.setGravity(Gravity.CENTER_VERTICAL);
        bar.addView(t, new LinearLayout.LayoutParams(0, -1, 1));
        bar.addView(btn("Obnovit", new Runnable() { public void run() { fill(); } }));
        bar.addView(btn("Zpět", new Runnable() { public void run() { finish(); } }));
        root.addView(bar);
        ScrollView sv = new ScrollView(this); list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL); list.setPadding((int) (8 * d), 0, (int) (8 * d), (int) (8 * d));
        sv.addView(list); root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
        h.post(waitLoad);
    }
    private final Runnable waitLoad = new Runnable() { public void run() { if (!store.loaded) { h.postDelayed(this, 300); return; } fill(); } };
    @Override protected void onResume() { super.onResume(); if (store != null && store.loaded && list != null) fill(); }
    @Override protected void onDestroy() { alive = false; synchronized (pending) { pending.notifyAll(); } super.onDestroy(); }

    private Button btn(String s, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(s); b.setTextColor(0xFFFFFFFF); b.setBackgroundColor(0x99101820);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    private void head(String s) { TextView t = new TextView(this); t.setText(s); t.setTextColor(0xFF4FC3F7); t.setTextSize(15); t.setPadding(0, (int) (12 * d), 0, (int) (4 * d)); list.addView(t); }

    private void fill() {
        list.removeAllViews(); synchronized (pending) { pending.clear(); }
        head("Nemovitosti a modely v mapě");
        List<Props.Prop> ps = store.all();
        if (ps.isEmpty()) note("Zatím žádné – vlož model níže „do mapy jako dům“.");
        for (final Props.Prop p : ps) {
            String info = (p.placed() ? String.format(Locale.US, "v mapě %.5f, %.5f", p.lat, p.lon) : "neumístěno") + (p.model != null ? " · " + tri(p.model.tris()) : " · načítá se…");
            row(p.name, info, "prop:" + p.id + ":" + (p.model != null ? p.model.tris() : 0), p, new Runnable() { public void run() { propMenu(p); } });
        }
        head("Soubory modelů (skeny, stažené mapy, Stažené)");
        ArrayList<File> fs = new ArrayList<File>();
        for (File r : roots()) collectFiles(r, fs, 0);
        File[] arr = fs.toArray(new File[0]);
        Arrays.sort(arr, new Comparator<File>() { public int compare(File a, File b) { long x = b.lastModified(), y = a.lastModified(); return x < y ? -1 : x > y ? 1 : 0; } });
        if (arr.length == 0) note("Žádné .glb / .obj / .zip / .spz – naskenuj (ARCore / Vize) nebo stáhni v 3D památkách.");
        for (final File f : arr) {
            String nm = f.getParentFile() != null && f.getName().startsWith("model.") ? f.getParentFile().getName() : f.getName();
            String kind = splatFile(f.getName()) ? "gaussian splat" : "3D model";
            row(nm, String.format(Locale.US, "%s · %.1f MB · %s", kind, f.length() / 1048576.0, f.getParentFile() != null ? f.getParentFile().getName() : ""), "file:" + f.getAbsolutePath() + ":" + f.lastModified(), f,
                    new Runnable() { public void run() { fileMenu(f); } });
        }
    }
    private void note(String s) { TextView t = new TextView(this); t.setText(s); t.setTextColor(0xFF90A4AE); t.setTextSize(13); list.addView(t); }
    static String tri(int n) { return n >= 1000000 ? String.format(Locale.US, "%.1f mil. trojúhelníků", n / 1e6) : n >= 1000 ? (n / 1000) + " tis. trojúhelníků" : n + " trojúhelníků"; }
    static void collectFiles(File dir, ArrayList<File> out, int depth) {
        File[] fs = dir.listFiles(); if (fs == null || depth > 2) return;
        for (File f : fs) {
            if (f.isDirectory()) { if (!f.getName().equals("tiles") && !f.getName().startsWith(".")) collectFiles(f, out, depth + 1); continue; }
            String n = f.getName();
            if (n.endsWith(".part") || f.length() < 200) continue;
            if (meshFile(n) || splatFile(n)) {
                if (n.equals("model.ply") && new File(f.getParentFile(), "model.glb").exists()) continue;   // sken: stačí GLB
                out.add(f);
            }
        }
    }

    private void row(String title, String info, String key, Object src, final Runnable click) {
        LinearLayout r = new LinearLayout(this); r.setOrientation(LinearLayout.HORIZONTAL); r.setPadding(0, (int) (4 * d), 0, (int) (4 * d)); r.setBackgroundColor(0x22101820);
        ImageView iv = new ImageView(this); iv.setBackgroundColor(0xFF1A2229);
        r.addView(iv, new LinearLayout.LayoutParams((int) (112 * d), (int) (84 * d)));
        LinearLayout tx = new LinearLayout(this); tx.setOrientation(LinearLayout.VERTICAL); tx.setPadding((int) (10 * d), 0, 0, 0);
        TextView a = new TextView(this); a.setText(title); a.setTextColor(0xFFFFFFFF); a.setTextSize(15);
        TextView b = new TextView(this); b.setText(info); b.setTextColor(0xFFB0BEC5); b.setTextSize(12);
        tx.addView(a); tx.addView(b); r.addView(tx, new LinearLayout.LayoutParams(0, -2, 1));
        r.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { click.run(); } });
        list.addView(r);
        View sp = new View(this); list.addView(sp, new LinearLayout.LayoutParams(-1, (int) (4 * d)));
        Bitmap cached = cachedThumb(key);
        if (cached != null) iv.setImageBitmap(cached);
        else { synchronized (pending) { pending.add(new Object[] { key, iv, src }); pending.notifyAll(); } startWorker(); }
    }

    // ------------------------------------------------------------ náhledy (vykreslení modelu do obrázku na pozadí, mezipaměť PNG)
    private File thumbFile(String key) { File dd = new File(getCacheDir(), "thumbs"); dd.mkdirs(); return new File(dd, Integer.toHexString(key.hashCode()) + ".png"); }
    private Bitmap cachedThumb(String key) { File f = thumbFile(key); return f.isFile() ? BitmapFactory.decodeFile(f.getAbsolutePath()) : null; }
    private void startWorker() {
        if (worker != null && worker.isAlive()) return;
        worker = new Thread(new Runnable() { public void run() {
            while (alive) {
                Object[] job;
                synchronized (pending) { if (pending.isEmpty()) return; job = pending.remove(0); }
                final String key = (String) job[0]; final ImageView iv = (ImageView) job[1];
                Bitmap bm = null;
                try {
                    PropModel m = null;
                    if (job[2] instanceof Props.Prop) m = ((Props.Prop) job[2]).lod != null ? ((Props.Prop) job[2]).lod : ((Props.Prop) job[2]).model;
                    else { File f = (File) job[2]; if (meshFile(f.getName()) && f.length() < 120L << 20) m = loadModel(f); }
                    bm = m != null ? render(m, 224, 168) : splatIcon(job[2] instanceof File ? ((File) job[2]).getName() : "?", 224, 168);
                    FileOutputStream o = new FileOutputStream(thumbFile(key)); bm.compress(Bitmap.CompressFormat.PNG, 90, o); o.close();
                } catch (Throwable t) { bm = splatIcon("chyba náhledu", 224, 168); }
                final Bitmap b2 = bm;
                h.post(new Runnable() { public void run() { if (b2 != null) iv.setImageBitmap(b2); } });
            }
        } }, "model-thumbs");
        worker.setPriority(Thread.MIN_PRIORITY); worker.start();
    }
    static PropModel loadModel(File f) throws Exception {
        byte[] data = new byte[(int) f.length()]; FileInputStream in = new FileInputStream(f);
        try { int o = 0, r; while (o < data.length && (r = in.read(data, o, data.length - o)) > 0) o += r; } finally { in.close(); }
        PropModel m = PropModel.load(f.getName(), data, PropertyActivity.TEX, 0, true);
        return m.tris() > 6000 ? m.simplify(6000) : m;
    }
    /** Náhled: pohled šikmo shora (35° kurz, 30° sklon), malířův algoritmus, stínování podle normály. */
    static Bitmap render(PropModel m, int w, int hgt) {
        Bitmap bm = Bitmap.createBitmap(w, hgt, Bitmap.Config.ARGB_8888); Canvas c = new Canvas(bm); c.drawColor(0xFF1A2229);
        int n = m.tris(); if (n == 0) return bm;
        float x0 = 1e30f, x1 = -1e30f, y0 = 1e30f, y1 = -1e30f, z0 = 1e30f, z1 = -1e30f;
        for (int i = 0; i < n * 9; i += 3) { x0 = Math.min(x0, m.v[i]); x1 = Math.max(x1, m.v[i]); y0 = Math.min(y0, m.v[i + 1]); y1 = Math.max(y1, m.v[i + 1]); z0 = Math.min(z0, m.v[i + 2]); z1 = Math.max(z1, m.v[i + 2]); }
        float cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, cz = (z0 + z1) / 2;
        double ya = Math.toRadians(35), pa = Math.toRadians(30), cyw = Math.cos(ya), syw = Math.sin(ya), cp = Math.cos(pa), sp = Math.sin(pa);
        float[] sx = new float[n * 3], sy = new float[n * 3]; float[] depth = new float[n];
        float mnx = 1e30f, mxx = -1e30f, mny = 1e30f, mxy = -1e30f;
        for (int i = 0; i < n * 3; i++) {
            double x = m.v[3 * i] - cx, y = m.v[3 * i + 1] - cy, z = m.v[3 * i + 2] - cz;
            double rx = x * cyw - y * syw, ry = x * syw + y * cyw;                  // otočení kolem svislé osy
            double scrX = rx, scrY = -(z * cp - ry * sp), dep = ry * cp + z * sp;
            sx[i] = (float) scrX; sy[i] = (float) scrY; depth[i / 3] += (float) dep;
            mnx = Math.min(mnx, sx[i]); mxx = Math.max(mxx, sx[i]); mny = Math.min(mny, sy[i]); mxy = Math.max(mxy, sy[i]);
        }
        float sc = 0.9f * Math.min(w / Math.max(1e-3f, mxx - mnx), hgt / Math.max(1e-3f, mxy - mny)), ox = w / 2f - sc * (mnx + mxx) / 2, oy = hgt / 2f - sc * (mny + mxy) / 2;
        Integer[] ord = new Integer[n]; for (int i = 0; i < n; i++) ord[i] = i;
        final float[] dd = depth;
        Arrays.sort(ord, new Comparator<Integer>() { public int compare(Integer a, Integer b) { return Float.compare(dd[b], dd[a]); } });   // od nejvzdálenějšího
        Paint p = new Paint(Paint.ANTI_ALIAS_FLAG); p.setStyle(Paint.Style.FILL); Path pth = new Path();
        double lx = -0.4, ly = 0.5, lz = 0.77;
        for (int k = 0; k < n; k++) {
            int t = ord[k], o = t * 9;
            double ux = m.v[o + 3] - m.v[o], uy = m.v[o + 4] - m.v[o + 1], uz = m.v[o + 5] - m.v[o + 2], vx = m.v[o + 6] - m.v[o], vy = m.v[o + 7] - m.v[o + 1], vz = m.v[o + 8] - m.v[o + 2];
            double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx, nl = Math.sqrt(nx * nx + ny * ny + nz * nz); if (nl < 1e-12) continue;
            double sh = 0.45 + 0.55 * Math.abs((nx * lx + ny * ly + nz * lz) / nl);
            int col = m.col[t], r = (int) (((col >> 16) & 255) * sh), g = (int) (((col >> 8) & 255) * sh), bl = (int) ((col & 255) * sh);
            p.setColor(0xFF000000 | Math.min(255, r) << 16 | Math.min(255, g) << 8 | Math.min(255, bl));
            pth.reset(); pth.moveTo(ox + sc * sx[3 * t], oy + sc * sy[3 * t]); pth.lineTo(ox + sc * sx[3 * t + 1], oy + sc * sy[3 * t + 1]); pth.lineTo(ox + sc * sx[3 * t + 2], oy + sc * sy[3 * t + 2]); pth.close();
            c.drawPath(pth, p);
        }
        return bm;
    }
    static Bitmap splatIcon(String name, int w, int hgt) {
        Bitmap bm = Bitmap.createBitmap(w, hgt, Bitmap.Config.ARGB_8888); Canvas c = new Canvas(bm); c.drawColor(0xFF1A2229);
        Paint p = new Paint(Paint.ANTI_ALIAS_FLAG); java.util.Random r = new java.util.Random(name.hashCode());
        for (int i = 0; i < 260; i++) { p.setColor(0x60000000 | (r.nextInt(0xFFFFFF))); c.drawCircle(w / 2f + (float) r.nextGaussian() * w / 5, hgt / 2f + (float) r.nextGaussian() * hgt / 6, 2 + r.nextFloat() * 7, p); }
        p.setColor(0xFFFFFFFF); p.setTextSize(22); c.drawText("SPLAT", 10, hgt - 12, p);
        return bm;
    }

    // ------------------------------------------------------------ akce
    private void propMenu(final Props.Prop p) {
        String[] it = { "Umístit v mapě (adresa, GPS, zarovnat na OSM, otočit, posunout)…", "Vložit do simulace volnou kamerou (kam se díváš)", "Projít interiér / upravit", "Smazat z nemovitostí…" };
        new AlertDialog.Builder(this).setTitle(p.name).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) { Intent i = new Intent(ModelsActivity.this, PropertyActivity.class); i.putExtra("place", p.id); startActivity(i); }
            else if (w == 1) { Intent i = new Intent(ModelsActivity.this, SimActivity.class); i.putExtra("placeProp", p.id); startActivity(i); }
            else if (w == 2) { Intent i = new Intent(ModelsActivity.this, PropertyActivity.class); i.putExtra("open", p.id); startActivity(i); }
            else new AlertDialog.Builder(ModelsActivity.this).setTitle("Smazat „" + p.name + "“?").setMessage("Model zmizí z mapy i simulace (soubor ve složce zůstane).")
                    .setPositiveButton("Smazat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int k) { store.remove(p); fill(); } }).setNegativeButton("Zrušit", null).show();
        } }).show();
    }
    private void fileMenu(final File f) {
        final boolean splat = splatFile(f.getName());
        final boolean ply = f.getName().toLowerCase(Locale.ROOT).endsWith(".ply");
        String[] it = splat ? (ply ? new String[] { "Otevřít v 3D památkách (let dronem)", "Otevřít jako mračno bodů (úpravy, spojování)" } : new String[] { "Otevřít v 3D památkách (let dronem)" })
                : new String[] { "Vložit do mapy jako dům (Nemovitosti) a umístit…", "Vložit do simulace volnou kamerou (kam se díváš)", "Létat v něm v 3D památkách (freestyle dron)", "Do simulace jako mapa – jezdit po něm autem, létat uvnitř dronem", "Vyjmout z mapy a simulace (soubor zůstane)" };
        new AlertDialog.Builder(this).setTitle(f.getName()).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (splat && w == 1) { startActivity(CloudEditActivity.open(ModelsActivity.this, f.getAbsolutePath())); return; }
            if (!splat && w == 4) { int n = SimBase.removePlaced(ModelsActivity.this, f); Toast.makeText(ModelsActivity.this, n > 0 ? "Vyjmuto z mapy a simulace (" + n + "×)" : "V mapě ani v simulaci nebyl", Toast.LENGTH_SHORT).show(); return; }
            if (!splat && w == 3) { Intent i = new Intent(ModelsActivity.this, SimActivity.class); i.putExtra("placeCloud", "mesh:" + f.getAbsolutePath()); startActivity(i); return; }
            if (splat || w == 2) { openSplat(f); return; }
            if (w == 0) { Intent i = new Intent(ModelsActivity.this, PropertyActivity.class); i.putExtra("importFile", f.getAbsolutePath()); i.putExtra("importName", niceName(f)); startActivity(i); }
            else { Intent i = new Intent(ModelsActivity.this, SimActivity.class); i.putExtra("placeFile", f.getAbsolutePath()); i.putExtra("placeName", niceName(f)); startActivity(i); }
        } }).show();
    }
    static String niceName(File f) { return f.getName().startsWith("model.") && f.getParentFile() != null ? f.getParentFile().getName() : f.getName().replaceAll("\\.[A-Za-z0-9]+$", ""); }
    private void openSplat(File f) {
        try { Intent i = new Intent(); i.setClassName(this, "cz.maros.phonemodule.ar.SplatActivity"); i.putExtra("file", f.getAbsolutePath()); startActivity(i); }
        catch (Throwable t) { Toast.makeText(this, "3D památky potřebují Android 7 a novější", Toast.LENGTH_LONG).show(); }
    }
}
