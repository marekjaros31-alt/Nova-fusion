package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.app.ProgressDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.View;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.HorizontalScrollView;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Editor mračen bodů: prohlížení, ruční mazání lasem (smazat uvnitř / ponechat jen vnitřek), zředění, odstranění šumu,
 * spojování více skenů (ruční posun a otočení aktivního mračna + automatické doladění ICP), Zpět, uložení do MAROS/clouds.
 * Extra "paths" = seznam souborů k otevření (víc = spojování).
 */
public class CloudEditActivity extends Activity {
    private CloudView cv; private LassoView lasso; private TextView status; private LinearLayout moveBar;
    private Button bColor, bActive; private final Handler h = new Handler();
    private float d; private int maxPts;
    private final List<int[]> undo = new ArrayList<int[]>();      // {akce, mračno, krok}
    private int action = 0; private final int[] nextStep = new int[64];
    private double moveStep = 0.1;
    private boolean edited = false;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        d = getResources().getDisplayMetrics().density;
        maxPts = getSharedPreferences("maros_clouds", 0).getInt("maxPts", Integer.MAX_VALUE);
        FrameLayout root = new FrameLayout(this);
        cv = new CloudView(this); root.addView(cv, new FrameLayout.LayoutParams(-1, -1));
        cv.onChange = new Runnable() { public void run() { } };
        lasso = new LassoView(this); lasso.setVisibility(View.GONE); root.addView(lasso, new FrameLayout.LayoutParams(-1, -1));
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.VERTICAL);
        LinearLayout bar = new LinearLayout(this); bar.setBackgroundColor(0xB00B1220);
        bar.addView(btn("Zpět ↶", new Runnable() { public void run() { undo(); } }));
        bar.addView(btn("Laso: smazat", new Runnable() { public void run() { startLasso(true); } }));
        bar.addView(btn("Laso: ponechat", new Runnable() { public void run() { startLasso(false); } }));
        bar.addView(btn("Zředit…", new Runnable() { public void run() { thinDialog(); } }));
        bar.addView(btn("Odšumit…", new Runnable() { public void run() { noiseDialog(); } }));
        bColor = btn("Barvy: skutečné", new Runnable() { public void run() { cycleColor(); } }); bar.addView(bColor);
        bar.addView(btn("Body −", new Runnable() { public void run() { cv.pointSize = Math.max(1, cv.pointSize - 0.5f); cv.requestRender(); } }));
        bar.addView(btn("Body +", new Runnable() { public void run() { cv.pointSize = Math.min(12, cv.pointSize + 0.5f); cv.requestRender(); } }));
        bar.addView(btn("Osy Y→Z", new Runnable() { public void run() { act().yUpToZUp(); edited = true; cv.markAll(); cv.fit(); info(); } }));
        bar.addView(btn("Spojit…", new Runnable() { public void run() { addDialog(); } }));
        bActive = btn("Aktivní: –", new Runnable() { public void run() { nextActive(); } }); bar.addView(bActive);
        bar.addView(btn("Posun/otočení", new Runnable() { public void run() { moveBar.setVisibility(moveBar.getVisibility() == View.VISIBLE ? View.GONE : View.VISIBLE); } }));
        bar.addView(btn("Doladit ICP", new Runnable() { public void run() { icpDialog(); } }));
        bar.addView(btn("Celé", new Runnable() { public void run() { cv.fit(); } }));
        bar.addView(btn("Uložit…", new Runnable() { public void run() { saveDialog(); } }));
        bar.addView(btn("Na 3D model…", new Runnable() { public void run() { meshDialog(); } }));
        bar.addView(btn("Zavřít", new Runnable() { public void run() { close(); } }));
        HorizontalScrollView hs = new HorizontalScrollView(this); hs.addView(bar); top.addView(hs);
        moveBar = new LinearLayout(this); moveBar.setBackgroundColor(0xB0201810); moveBar.setVisibility(View.GONE);
        final Button bStep = btn("Krok 10 cm", null);
        bStep.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { moveStep = moveStep >= 1 ? 0.01 : moveStep * 10; bStep.setText("Krok " + (moveStep >= 1 ? "1 m" : moveStep >= 0.1 ? "10 cm" : "1 cm")); } });
        moveBar.addView(bStep);
        moveBar.addView(btn("◀", new Runnable() { public void run() { move(-1, 0, 0); } }));
        moveBar.addView(btn("▶", new Runnable() { public void run() { move(1, 0, 0); } }));
        moveBar.addView(btn("Dál", new Runnable() { public void run() { move(0, 1, 0); } }));
        moveBar.addView(btn("Blíž", new Runnable() { public void run() { move(0, -1, 0); } }));
        moveBar.addView(btn("Výš", new Runnable() { public void run() { move(0, 0, 1); } }));
        moveBar.addView(btn("Níž", new Runnable() { public void run() { move(0, 0, -1); } }));
        moveBar.addView(btn("⟲ 5°", new Runnable() { public void run() { turn(5); } }));
        moveBar.addView(btn("⟳ 5°", new Runnable() { public void run() { turn(-5); } }));
        moveBar.addView(btn("⟲ 1°", new Runnable() { public void run() { turn(1); } }));
        moveBar.addView(btn("⟳ 1°", new Runnable() { public void run() { turn(-1); } }));
        moveBar.addView(btn("Zrušit umístění", new Runnable() { public void run() { PointCloud a = act(); a.R = new double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1 }; a.tx = a.ty = a.tz = 0; cv.requestRender(); info(); } }));
        HorizontalScrollView hs2 = new HorizontalScrollView(this); hs2.addView(moveBar); top.addView(hs2);
        root.addView(top, new FrameLayout.LayoutParams(-1, -2, Gravity.TOP));
        status = new TextView(this); status.setTextColor(0xFFE0F2F1); status.setBackgroundColor(0x990B1220); status.setPadding((int) (8 * d), (int) (4 * d), (int) (8 * d), (int) (4 * d)); status.setTextSize(12);
        root.addView(status, new FrameLayout.LayoutParams(-2, -2, Gravity.BOTTOM | Gravity.LEFT));
        setContentView(root);
        String[] paths = getIntent().getStringArrayExtra("paths");
        if (paths == null) { String p1 = getIntent().getStringExtra("path"); paths = p1 != null ? new String[] { p1 } : new String[0]; }
        load(paths, false);
    }
    @Override protected void onPause() { super.onPause(); cv.onPause(); }
    @Override protected void onResume() { super.onResume(); cv.onResume(); }
    @Override public void onBackPressed() { if (lasso.getVisibility() == View.VISIBLE) { lasso.setVisibility(View.GONE); return; } close(); }
    private void close() {
        if (!edited) { finish(); return; }
        new AlertDialog.Builder(this).setMessage("Úpravy nejsou uložené. Zavřít bez uložení?").setPositiveButton("Zavřít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) { finish(); } })
            .setNeutralButton("Uložit…", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) { saveDialog(); } }).setNegativeButton("Zpět", null).show();
    }

    private Button btn(String s, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(s); b.setTextColor(0xFFFFFFFF); b.setBackgroundColor(0x00000000); b.setTextSize(13);
        b.setPadding((int) (10 * d), (int) (6 * d), (int) (10 * d), (int) (6 * d));
        if (r != null) b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }
    private PointCloud act() { return cv.clouds.get(Math.min(cv.active, cv.clouds.size() - 1)); }

    // ---------------------------------------------------------------- práce na pozadí s průběhem
    interface Job { String run(PointCloud.Progress pr) throws Exception; }
    private void bg(String title, final Job job, final Runnable done) {
        final ProgressDialog pd = new ProgressDialog(this); pd.setTitle(title); pd.setMessage("…"); pd.setCancelable(true);
        final boolean[] cancel = { false };
        pd.setOnCancelListener(new DialogInterface.OnCancelListener() { public void onCancel(DialogInterface x) { cancel[0] = true; } });
        pd.show();
        new Thread(new Runnable() { public void run() {
            String msg; boolean ok = true;
            try { msg = job.run(new PointCloud.Progress() { public boolean step(final String w, final double f) { h.post(new Runnable() { public void run() { pd.setMessage(w + (f > 0 ? String.format(Locale.US, " · %.0f %%", f * 100) : "")); } }); return !cancel[0]; } }); }
            catch (Throwable t) { ok = false; msg = t instanceof OutOfMemoryError ? "Došla paměť – sniž limit bodů v seznamu mračen" : (t.getMessage() != null ? t.getMessage() : t.toString()); }
            final String m2 = msg; final boolean ok2 = ok;
            h.post(new Runnable() { public void run() { try { pd.dismiss(); } catch (Exception e) { } if (m2 != null) toast(m2); if (ok2 && done != null) done.run(); info(); } });
        } }).start();
    }

    private void load(final String[] paths, final boolean add) {
        if (paths.length == 0) { info(); return; }
        final List<PointCloud> got = new ArrayList<PointCloud>();
        bg("Načítám mračno", new Job() { public String run(PointCloud.Progress pr) throws Exception {
            int per = maxPts == Integer.MAX_VALUE ? Integer.MAX_VALUE : Math.max(200000, maxPts / Math.max(1, paths.length + (add ? cv.clouds.size() : 0)));
            StringBuilder err = new StringBuilder();
            for (String p : paths) {
                try { PointCloud pc = PointCloud.read(new File(p), per, pr); got.add(pc); }
                catch (Exception e) { err.append(new File(p).getName()).append(": ").append(e.getMessage()).append('\n'); }
            }
            boolean thinned = false; for (PointCloud pc : got) if (pc.fileCount > pc.n) thinned = true;
            return err.length() > 0 ? err.toString().trim() : thinned ? "Velké mračno: načteno rovnoměrně zředěně na " + PointCloud.fmtCount(Math.min(maxPts, PointCloud.memCap())) + " bodů – víc se do paměti telefonu nevejde" : null;
        } }, new Runnable() { public void run() {
            if (got.isEmpty()) { if (cv.clouds.isEmpty()) finish(); return; }
            if (add) { for (PointCloud pc : got) cv.addCloud(pc); cv.active = cv.clouds.size() - 1; cv.colorMode = 3; cv.highlightActive = true; cv.markAll(); moveBar.setVisibility(View.VISIBLE); edited = true; }
            else cv.setClouds(got);
            if (cv.clouds.size() > 1 && !add) { cv.colorMode = 3; cv.markAll(); }
            updButtons();
        } });
    }
    private void info() {
        long tot = 0, file = 0; for (PointCloud pc : cv.clouds) { tot += pc.alive(); file += pc.fileCount; }
        StringBuilder sb = new StringBuilder();
        if (cv.clouds.size() == 1) { PointCloud a = cv.clouds.get(0); sb.append(a.name).append(" · ").append(a.format); }
        else sb.append(cv.clouds.size()).append(" mračna ke spojení · aktivní ").append(cv.clouds.isEmpty() ? "–" : act().name);
        sb.append(" · ").append(PointCloud.fmtCount(tot)).append(" bodů");
        if (file > tot) sb.append(" (v souborech ").append(PointCloud.fmtCount(file)).append(")");
        if (!undo.isEmpty()) sb.append(" · kroků zpět ").append(undo.size());
        status.setText(sb.toString());
        updButtons();
    }
    private void updButtons() {
        bColor.setText(new String[] { "Barvy: skutečné", "Barvy: výška", "Barvy: intenzita", "Barvy: podle mračna" }[cv.colorMode]);
        bActive.setText("Aktivní: " + (cv.clouds.isEmpty() ? "–" : (cv.active + 1) + "/" + cv.clouds.size() + " " + short1(act().name)));
    }
    static String short1(String s) { return s.length() > 14 ? s.substring(0, 13) + "…" : s; }
    private void cycleColor() { cv.colorMode = (cv.colorMode + 1) % 4; cv.markAll(); updButtons(); }
    private void nextActive() { if (cv.clouds.size() < 2) { toast("Jen jedno mračno – další přidáš tlačítkem Spojit"); return; } cv.active = (cv.active + 1) % cv.clouds.size(); cv.highlightActive = true; cv.markAll(); updButtons(); }

    // ---------------------------------------------------------------- úpravy s krokem Zpět
    private int stepFor(int ci) {
        if (nextStep[ci] >= 250) { cv.clouds.get(ci).compact(); nextStep[ci] = 0; List<int[]> keep = new ArrayList<int[]>(); for (int[] u : undo) if (u[1] != ci) keep.add(u); undo.clear(); undo.addAll(keep); }
        return ++nextStep[ci];
    }
    private void undo() {
        if (undo.isEmpty()) { toast("Není co vrátit"); return; }
        int a = undo.get(undo.size() - 1)[0]; int back = 0;
        while (!undo.isEmpty() && undo.get(undo.size() - 1)[0] == a) { int[] u = undo.remove(undo.size() - 1); back += cv.clouds.get(u[1]).undo(u[2]); cv.markDirty(u[1]); }
        toast("Vráceno " + PointCloud.fmtCount(back) + " bodů"); info();
    }
    private void startLasso(boolean inside) {
        if (cv.clouds.isEmpty()) return;
        lasso.inside = inside; lasso.clear(); lasso.setVisibility(View.VISIBLE);
        toast(inside ? "Obtáhni prstem, co smazat (celý sloupec za tím taky). Zpět = zrušit laso." : "Obtáhni, co ponechat – zbytek se smaže.");
    }
    void lassoDone(float[] xs, float[] ys, int np, final boolean inside) {
        lasso.setVisibility(View.GONE);
        if (np < 3) return;
        final int mw = Math.max(1, cv.w() / 2), mh = Math.max(1, cv.h() / 2);
        float[] x2 = new float[np], y2 = new float[np]; float sxx = (float) mw / lasso.getWidth(), syy = (float) mh / lasso.getHeight();
        for (int i = 0; i < np; i++) { x2[i] = xs[i] * sxx; y2[i] = ys[i] * syy; }
        final boolean[] mask = PointCloud.polyMask(x2, y2, np, mw, mh);
        final float[] vp = cv.viewProj(); final int a = ++action; final int[] tot = { 0 };
        bg(inside ? "Mažu vybrané body" : "Ponechávám vybrané body", new Job() { public String run(PointCloud.Progress pr) {
            for (int ci = 0; ci < cv.clouds.size(); ci++) {
                int st = stepFor(ci); int k = cv.clouds.get(ci).maskDelete(vp, mask, mw, mh, inside, st, cv.sx, cv.sy, cv.sz);
                if (k > 0) { synchronized (undo) { undo.add(new int[] { a, ci, st }); } tot[0] += k; }
            }
            return "Smazáno " + PointCloud.fmtCount(tot[0]) + " bodů";
        } }, new Runnable() { public void run() { if (tot[0] > 0) edited = true; cv.markAll(); } });
    }
    private void thinDialog() {
        final PointCloud a = act(); final double sp = a.spacing();
        final double[] v = { 0.005, 0.01, 0.02, 0.05, 0.1, 0.25 };
        String[] it = new String[v.length]; for (int i = 0; i < v.length; i++) it[i] = (v[i] < 0.01 ? "5 mm" : v[i] < 1 ? (int) Math.round(v[i] * 100) + " cm" : v[i] + " m") + (v[i] < sp * 0.7 ? " (skoro beze změny)" : "");
        new AlertDialog.Builder(this).setTitle(String.format(Locale.US, "Zředit mřížkou – body teď po cca %.1f cm%s", sp * 100, cv.clouds.size() > 1 ? " (aktivní mračno)" : ""))
            .setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, final int w) {
                final int ci = cv.active, st = stepFor(ci), ac = ++action;
                bg("Zřeďuji", new Job() { public String run(PointCloud.Progress pr) { int k = a.voxelThin(v[w], st); if (k > 0) undo.add(new int[] { ac, ci, st }); return "Odebráno " + PointCloud.fmtCount(k) + " bodů, zbývá " + PointCloud.fmtCount(a.alive()); } },
                   new Runnable() { public void run() { edited = true; cv.markDirty(ci); } });
            } }).show();
    }
    private void noiseDialog() {
        final PointCloud a = act();
        final String[] it = { "Jemně (jen úplně osamocené body)", "Středně", "Silně (i řídké okraje)" };
        new AlertDialog.Builder(this).setTitle("Odstranit šum – létající body" + (cv.clouds.size() > 1 ? " (aktivní mračno)" : "")).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, final int w) {
            final int ci = cv.active, st = stepFor(ci), ac = ++action;
            bg("Odstraňuji šum", new Job() { public String run(PointCloud.Progress pr) {
                double sp = a.spacing(); double r = sp * (w == 0 ? 3 : w == 1 ? 4 : 5); int mn = w == 0 ? 2 : w == 1 ? 6 : 12;
                int k = a.removeNoise(r, mn, st); if (k > 0) undo.add(new int[] { ac, ci, st });
                return "Odebráno " + PointCloud.fmtCount(k) + " bodů šumu";
            } }, new Runnable() { public void run() { edited = true; cv.markDirty(ci); } });
        } }).show();
    }

    // ---------------------------------------------------------------- spojování
    private void addDialog() {
        final List<File> fs = CloudsActivity.listClouds();
        if (fs.isEmpty()) { toast("Žádná další mračna – stáhni nebo importuj je v seznamu mračen"); return; }
        String[] it = new String[fs.size()]; final boolean[] ch = new boolean[fs.size()];
        for (int i = 0; i < it.length; i++) it[i] = fs.get(i).getName() + " · " + PointCloud.headerInfo(fs.get(i));
        new AlertDialog.Builder(this).setTitle("Přidat mračna ke spojení").setMultiChoiceItems(it, ch, new DialogInterface.OnMultiChoiceClickListener() { public void onClick(DialogInterface x, int w, boolean on) { ch[w] = on; } })
            .setPositiveButton("Přidat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) {
                List<String> p = new ArrayList<String>(); for (int i = 0; i < ch.length; i++) if (ch[i]) p.add(fs.get(i).getAbsolutePath());
                if (!p.isEmpty()) { load(p.toArray(new String[0]), true); toast("Aktivní je přidané mračno: hrubě ho posuň / otoč na místo (Posun/otočení), pak Doladit ICP"); }
            } }).setNegativeButton("Zrušit", null).show();
    }
    private void move(int r, int f, int u) {
        if (cv.clouds.isEmpty()) return;
        double[] ax = cv.screenAxes(); PointCloud a = act();
        a.tx += (ax[0] * r + ax[2] * f) * moveStep; a.ty += (ax[1] * r + ax[3] * f) * moveStep; a.tz += u * moveStep;
        edited = true; cv.requestRender();
    }
    private void turn(double deg) { if (cv.clouds.isEmpty()) return; act().rotateYaw(deg); edited = true; cv.requestRender(); }
    private void icpDialog() {
        if (cv.clouds.size() < 2) { toast("Doladění potřebuje aspoň dvě mračna – přidej další tlačítkem Spojit"); return; }
        final String[] it = { "Jemně – mračna už skoro sedí (do 5 cm)", "Středně – posun do 30 cm", "Hrubě – posun do 1 m" };
        final double[] dd = { 0.05, 0.3, 1.0 };
        new AlertDialog.Builder(this).setTitle("Doladit aktivní mračno na ostatní (ICP)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, final int w) {
            final PointCloud a = act(); final List<PointCloud> others = new ArrayList<PointCloud>();
            for (PointCloud q : cv.clouds) if (q != a) others.add(q);
            final double[] R0 = a.R.clone(); final double t0x = a.tx, t0y = a.ty, t0z = a.tz;
            final PointCloud.IcpResult[] res = { null };
            bg("Doladění ICP", new Job() { public String run(PointCloud.Progress pr) {
                double sp = Math.max(a.spacing(), 0.002);
                res[0] = PointCloud.icp(a, others, Math.max(dd[w], sp * 6), 50, pr);
                if (res[0] == null || res[0].pairs < 20) { a.R = R0; a.tx = t0x; a.ty = t0y; a.tz = t0z; return "Doladění se nechytlo – mračna se nepřekrývají. Posuň aktivní mračno blíž a zkus hrubší stupeň."; }
                return String.format(Locale.US, "Doladěno: odchylka %.1f mm, překryv %.0f %% bodů, %d kroků", res[0].rms * 1000, res[0].inliers * 100, res[0].iters);
            } }, new Runnable() { public void run() { edited = true; cv.requestRender();
                if (res[0] != null && res[0].pairs >= 20) new AlertDialog.Builder(CloudEditActivity.this).setMessage("Ponechat doladění?").setPositiveButton("Ano", null)
                    .setNegativeButton("Vrátit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) { a.R = R0; a.tx = t0x; a.ty = t0y; a.tz = t0z; cv.requestRender(); } }).show(); } });
        } }).show();
    }

    // ---------------------------------------------------------------- uložení
    private void saveDialog() {
        if (cv.clouds.isEmpty()) return;
        final EditText et = new EditText(this);
        String nm = cv.clouds.get(0).name; if (cv.clouds.size() > 1) nm = nm + " spojené"; else nm = nm + " upravené";
        et.setText(nm); et.setSingleLine(true);
        new AlertDialog.Builder(this).setTitle("Uložit do MAROS/clouds (PLY)").setView(cz.maros.phonemodule.compat.Look.pad(et)).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, int w) {
            final String n2 = et.getText().toString().trim().replaceAll("[^\\p{L}\\p{N} ._-]", "_");
            if (n2.isEmpty()) return;
            final File dir = new File(Environment.getExternalStorageDirectory(), "MAROS/clouds"); dir.mkdirs();
            final File f = new File(dir, n2 + ".ply");
            bg("Ukládám", new Job() { public String run(PointCloud.Progress pr) throws Exception { long k = PointCloud.writePly(f, cv.clouds, pr); return "Uloženo " + PointCloud.fmtCount(k) + " bodů do " + f.getName(); } },
               new Runnable() { public void run() { edited = false; setResult(RESULT_OK); } });
        } }).setNegativeButton("Zrušit", null).show();
    }

    // ---------------------------------------------------------------- převod na 3D model (síť s barvami)
    private void meshDialog() {
        if (cv.clouds.isEmpty()) return;
        final String[] it = { "Hrubý – rychle, málo ploch (velké scény, terén)", "Střední (doporučeno)", "Jemný – nejvíc detailu (malé předměty, místnosti)" };
        new AlertDialog.Builder(this).setTitle("Potáhnout mračno sítí – uloží GLB, PLY a OBJ do MAROS/models").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface x, final int w) {
            final String nm = cv.clouds.get(0).name.replaceAll("[^\\p{L}\\p{N} ._-]", "_") + (cv.clouds.size() > 1 ? " spojené" : "") + " síť";
            final File dir = new File(Environment.getExternalStorageDirectory(), "MAROS/models"); dir.mkdirs();
            final File glb = CloudsActivity.uniq(new File(dir, nm + ".glb"));
            final String[] made = { null };
            bg("Převádím na 3D model", new Job() { public String run(PointCloud.Progress pr) throws Exception {
                long cap = Math.min(12000000L, Runtime.getRuntime().maxMemory() / 10);           // ~7 B na krychli mřížky
                double vx = CloudMesh.voxelFor(cv.clouds, w, cap);
                CloudMesh m = CloudMesh.build(cv.clouds, vx, pr);
                pr.step("Ukládám GLB, PLY, OBJ", 0.9);
                String base = glb.getPath().replaceFirst("\\.glb$", "");
                m.writeGlb(glb, nm); m.writePly(new File(base + ".ply")); m.writeObj(new File(base + ".obj"));
                made[0] = glb.getAbsolutePath();
                return String.format(Locale.US, "Hotovo: %s trojúhelníků (krychle %.1f cm) → MAROS/models/%s (+ .ply, .obj)", PointCloud.fmtCount(m.nt), vx * 100, glb.getName());
            } }, new Runnable() { public void run() {
                if (made[0] == null) return;
                new AlertDialog.Builder(CloudEditActivity.this).setTitle("3D model hotový").setMessage("Najdeš ho ve 3D modelech. Vložit ho do simulace jako mapu a jezdit po něm / létat uvnitř?")
                    .setPositiveButton("Do simulace", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) { Intent i = new Intent(CloudEditActivity.this, SimActivity.class); i.putExtra("placeCloud", "mesh:" + made[0]); startActivity(i); } })
                    .setNegativeButton("Později", null).show();
            } });
        } }).show();
    }

    // ---------------------------------------------------------------- laso (kreslení prstem)
    final class LassoView extends View {
        boolean inside = true; final float[] xs = new float[4000], ys = new float[4000]; int np = 0;
        final Paint pl = new Paint(Paint.ANTI_ALIAS_FLAG), pf = new Paint(Paint.ANTI_ALIAS_FLAG), pt = new Paint(Paint.ANTI_ALIAS_FLAG);
        LassoView(Context c) {
            super(c);
            pl.setStyle(Paint.Style.STROKE); pl.setStrokeWidth(2.5f * d); pl.setColor(0xFFFFEB3B);
            pf.setStyle(Paint.Style.FILL); pt.setColor(Color.WHITE); pt.setTextSize(15 * d);
        }
        void clear() { np = 0; invalidate(); }
        @Override protected void onDraw(Canvas c) {
            c.drawColor(0x22000000);
            c.drawText(inside ? "Laso: obtáhni body ke smazání" : "Laso: obtáhni body, které zůstanou", 12 * d, getHeight() - 40 * d, pt);
            if (np < 2) return;
            Path p = new Path(); p.moveTo(xs[0], ys[0]); for (int i = 1; i < np; i++) p.lineTo(xs[i], ys[i]); p.close();
            pf.setColor(inside ? 0x44FF5252 : 0x4469F0AE); c.drawPath(p, pf); c.drawPath(p, pl);
        }
        @Override public boolean onTouchEvent(MotionEvent e) {
            int a = e.getAction() & MotionEvent.ACTION_MASK;
            if (a == MotionEvent.ACTION_DOWN) np = 0;
            if ((a == MotionEvent.ACTION_DOWN || a == MotionEvent.ACTION_MOVE) && np < xs.length) {
                for (int k = 0; k < e.getHistorySize() && np < xs.length; k++) add(e.getHistoricalX(k), e.getHistoricalY(k));
                add(e.getX(), e.getY()); invalidate();
            }
            if (a == MotionEvent.ACTION_UP) lassoDone(xs.clone(), ys.clone(), np, inside);
            return true;
        }
        void add(float x, float y) { if (np > 0 && Math.abs(x - xs[np - 1]) + Math.abs(y - ys[np - 1]) < 3 * d) return; xs[np] = x; ys[np] = y; np++; }
    }

    static Intent open(Context c, String... paths) { Intent i = new Intent(c, CloudEditActivity.class); i.putExtra("paths", paths); return i; }
}
