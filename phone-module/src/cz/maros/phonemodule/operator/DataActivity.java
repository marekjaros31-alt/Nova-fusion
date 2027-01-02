package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.view.View;
import android.view.Window;
import android.widget.CheckBox;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.SeekBar;
import android.widget.TextView;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Sprava stazenych podkladu operatora: kolik zabiraji mapove dlazdice (OSM, letecke Esri, ortofoto CUZK), prehledove
 * dlazdice, teren, budovy/silnice/koleje, nazvy obci, modely nemovitosti; mazani po druzich a starych dlazdic, mez
 * uloziste a oblasti pro offline (stahnout okoli mista, chranit pred automatickym mazanim, obnovit).
 */
public class DataActivity extends Activity implements TileCache.Listener {
    private final Handler h = new Handler();
    private SharedPreferences prefs;
    private LinearLayout col;
    private File files, mroot;
    private TileCache tiles;
    private DemCache dem;
    private OsmLayer osm;
    private double lat = Double.NaN, lon = Double.NaN;
    private TextView progress;
    private volatile List<Cat> cats = new ArrayList<Cat>();
    private volatile boolean scanning;

    /** Druh dat: nazev, slozka/soubory, barva, vysledek pruzkumu. */
    static final class Cat {
        String name, sub; File[] paths; int color; boolean tiles;
        long bytes, count, oldest = Long.MAX_VALUE, newest;
        long[] perZoom = new long[24];
        Cat(String n, String s, int c, boolean t, File... p) { name = n; sub = s; color = c; tiles = t; paths = p; }
    }

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        prefs = getSharedPreferences("operator_map", MODE_PRIVATE);
        files = getFilesDir();
        mroot = cz.maros.phonemodule.MapStorage.root(this);
        SharedMaps.acquire(this, this);
        tiles = SharedMaps.tiles(); dem = SharedMaps.dem(); osm = SharedMaps.osm();
        lat = getIntent().getDoubleExtra("lat", Double.NaN); lon = getIntent().getDoubleExtra("lon", Double.NaN);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(Ui.BG);
        Ui.header(this, root, "Data a mapové podklady", new Runnable() { public void run() { finish(); } });
        ScrollView sv = new ScrollView(this);
        col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        col.setPadding(0, (int) (6 * Ui.dp(this)), 0, (int) (24 * Ui.dp(this)));
        sv.addView(col);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
        applyPins(prefs, tiles);
        rescan();
        h.post(tick);
    }

    public void onTile() { }

    @Override
    protected void onDestroy() {
        h.removeCallbacks(tick);
        SharedMaps.release(this);
        super.onDestroy();
    }

    private List<Cat> categories() {
        File t = new File(mroot, "tiles");
        List<Cat> l = new ArrayList<Cat>();
        // vrstvy podle slozek v ulozisti (i ty, ktere uz kod nepouziva – data zustanou, dokud je nesmazes)
        java.util.LinkedHashMap<String, String[]> known = new java.util.LinkedHashMap<String, String[]>();
        known.put("osm", new String[] { "Mapa OpenStreetMap", "dlaždice mapy", "FF66BB6A" });
        known.put("esri", new String[] { "Letecké snímky Esri", "satelitní a letecké snímky ve světě", "FF42A5F5" });
        known.put("cuzk", new String[] { "Ortofoto ČÚZK", "letecké snímky ČR", "FF26C6DA" });
        known.put("ov", new String[] { "Přehledové dlaždice", "zmenšeniny pro oddálení (JPEG) – lze smazat, složí se znovu", "FF9CCC65" });
        known.put("terr", new String[] { "Výškový terén", "3D terén a výšky (Terrarium PNG)", "FFFFA726" });
        java.util.Set<String> ids = new java.util.LinkedHashSet<String>(known.keySet());
        File[] fs = t.listFiles();
        if (fs != null) for (File f : fs) if (f.isDirectory()) ids.add(f.getName());
        for (String id : ids) {
            String[] k = known.get(id);
            if (k != null) l.add(new Cat(k[0], k[1] + " · tiles/" + id, (int) Long.parseLong(k[2], 16), true, new File(t, id)));
            else l.add(new Cat("Vrstva „" + id + "“ (kód ji teď nepoužívá)", "data zůstala ze starší verze nebo jiného zdroje · tiles/" + id, 0xFF8D6E63, true, new File(t, id)));
        }
        l.add(new Cat("Budovy, silnice a koleje", "OpenStreetMap přes Overpass · osm (+ původní odpovědi osm/raw)", 0xFFAB47BC, false, new File(mroot, "osm")));
        l.add(new Cat("Názvy měst a obcí", "OpenStreetMap", 0xFFFFEE58, false, new File(files, "places")));
        l.add(new Cat("Modely nemovitostí", "3D modely, místnosti, body zájmu", 0xFFEF5350, false, new File(files, "props")));
        l.add(new Cat("Trasy a nastavení", "naplánovaná trasa, A-GNSS, předvolby", 0xFF78909C, false, new File(files, "route.json"), new File(files, "agnss.json"), new File(getFilesDir().getParentFile(), "shared_prefs")));
        return l;
    }

    private void rescan() {
        if (scanning) return;
        scanning = true;
        new Thread("data-scan") { public void run() {
            List<Cat> l = categories();
            for (Cat c : l) for (File f : c.paths) walk(c, f, 0, -1);
            cats = l;
            scanning = false;
            h.post(new Runnable() { public void run() { build(); } });
        } }.start();
    }

    private static void walk(Cat c, File f, int depth, int zoom) {
        if (!f.exists() || depth > 7) return;
        if (f.isDirectory()) {
            File[] fs = f.listFiles();
            if (fs == null) return;
            for (File x : fs) {
                int z = zoom;
                if (c.tiles && zoom < 0 && x.isDirectory()) { try { int v = Integer.parseInt(x.getName()); if (v >= 0 && v < 24) z = v; } catch (NumberFormatException ignored) { } }
                walk(c, x, depth + 1, z);
            }
            return;
        }
        long l = f.length(), m = f.lastModified();
        c.bytes += l; c.count++;
        if (m > 0) { c.oldest = Math.min(c.oldest, m); c.newest = Math.max(c.newest, m); }
        if (zoom >= 0) c.perZoom[zoom]++;
    }

    static String mb(long b) { return b >= 1L << 30 ? String.format(Locale.US, "%.2f GB", b / 1073741824.0) : b >= 1L << 20 ? String.format(Locale.US, "%.1f MB", b / 1048576.0) : String.format(Locale.US, "%d kB", (b + 1023) / 1024); }

    // ------------------------------------------------------------ obsah

    private void build() {
        col.removeAllViews();
        float d = Ui.dp(this);
        long total = 0;
        for (Cat c : cats) total += c.bytes;
        long free = tiles != null ? tiles.freeBytes() : -1;
        // ---- prehled: pruhovy graf
        LinearLayout k = Ui.card(this, col, "Úložiště telefonu", "Celkem " + mb(total) + " stažených podkladů" + (free >= 0 ? " · volno " + mb(free) : ""));
        k.addView(new Bar(this, cats, free), new LinearLayout.LayoutParams(-1, (int) (30 * d)));
        LinearLayout leg = new LinearLayout(this);
        leg.setOrientation(LinearLayout.VERTICAL);
        leg.setPadding(0, (int) (8 * d), 0, 0);
        k.addView(leg);
        for (Cat c : cats) if (c.bytes > 0) {
            TextView t = Ui.text(this, leg, "■  " + c.name + "   " + mb(c.bytes), 12.5f, Ui.TEXT, false);
            android.text.SpannableString ss = new android.text.SpannableString(t.getText());
            ss.setSpan(new android.text.style.ForegroundColorSpan(c.color), 0, 1, 0);
            t.setText(ss);
        }
        // ---- kde jsou data
        storageCard();
        // ---- mez a cisteni
        k = Ui.card(this, col, "Mez pro mapové dlaždice", "Nad mezí se mažou nejdéle nepoužité dlaždice (mimo oblasti pro offline).");
        final int cur = prefs.getInt("tiles.maxMB", 0);
        final SeekBar lim = Ui.slider(this, k, "Mez", 0, 64, cur <= 0 ? 0 : Math.max(1, cur / 512), new Ui.Fmt() { public String f(int v) { return v == 0 ? "automaticky (polovina volného místa, nejvýš 16 GB)" : mb(v * 512L << 20); } });
        LinearLayout r = Ui.row(this, k);
        Ui.add(r, Ui.button(this, "Použít", true, new Runnable() { public void run() {
            int v = lim.getProgress() * 512;
            prefs.edit().putInt("tiles.maxMB", v).commit();
            applyLimit(prefs, tiles);
            Ui.toast(DataActivity.this, v == 0 ? "Mez automaticky" : "Mez " + mb((long) v << 20));
            h.postDelayed(new Runnable() { public void run() { rescan(); } }, 1500);
        } }));
        Ui.add(r, Ui.button(this, "Smazat dlaždice starší 90 dní", false, new Runnable() { public void run() { olderThan(90); } }));
        // ---- oblasti pro offline
        areas();
        // ---- jednotlive druhy
        for (final Cat c : cats) {
            String sub = c.sub + "\n" + (c.count == 0 ? "prázdné" : mb(c.bytes) + " · " + c.count + " souborů"
                    + (c.newest > 0 ? " · " + date(c.oldest) + " – " + date(c.newest) : ""));
            LinearLayout cc = Ui.card(this, col, c.name, sub);
            cc.getChildAt(0).setPadding((int) (2 * d), 0, 0, (int) (2 * d));
            View stripe = new View(this);
            stripe.setBackgroundDrawable(Ui.round(c.color, 0, 3 * d, 0));
            cc.addView(stripe, 1, new LinearLayout.LayoutParams((int) (42 * d), (int) (4 * d)));
            if (c.tiles && c.count > 0) cc.addView(new Zooms(this, c), new LinearLayout.LayoutParams(-1, (int) (56 * d)));
            if (c.count > 0 && !c.name.startsWith("Trasy")) {
                LinearLayout rr = Ui.row(this, cc);
                Ui.add(rr, Ui.button(this, "Smazat", false, new Runnable() { public void run() {
                    String warn = c.name.startsWith("Modely") ? "Smažou se všechny modely nemovitostí včetně umístění a bodů zájmu – nedají se obnovit, jen znovu importovat." : "Data se při používání mapy stáhnou znovu (s internetem nebo z modulu).";
                    Ui.confirm(DataActivity.this, "Smazat: " + c.name + " (" + mb(c.bytes) + ")?", warn, new Runnable() { public void run() { delete(c); } });
                } }));
            }
        }
    }

    private static String date(long t) { return new SimpleDateFormat("d. M. yyyy", Locale.US).format(new Date(t)); }

    private void delete(final Cat c) {
        new Thread("data-del") { public void run() {
            for (File f : c.paths) del(f, 0);
            h.post(new Runnable() { public void run() {
                if (c.paths[0].getName().equals("osm") && !c.tiles) { if (osm != null) osm.forget(); }
                else if (c.paths[0].getName().equals("terr")) { if (dem != null) dem.forget(); }
                else if (c.paths[0].getName().equals("props")) { PropertyActivity.store = null; }
                if (tiles != null) tiles.rescan();
                Ui.toast(DataActivity.this, "Smazáno: " + c.name);
                rescan();
            } });
        } }.start();
    }

    private static void del(File f, int depth) {
        if (depth > 8 || !f.exists()) return;
        if (f.isDirectory()) { File[] fs = f.listFiles(); if (fs != null) for (File x : fs) del(x, depth + 1); }
        f.delete();
    }

    private void olderThan(final int days) {
        Ui.confirm(this, "Smazat mapové dlaždice nepoužité " + days + " dní?", "Týká se map, leteckých snímků, přehledů a terénu mimo oblasti pro offline.", new Runnable() { public void run() {
            new Thread("data-old") { public void run() {
                final long lim = System.currentTimeMillis() - days * 86400000L;
                final List<double[]> pins = pins(prefs);
                final int[] n = { 0 };
                File t = new File(mroot, "tiles");
                oldWalk(t, t, lim, pins, n, 0);
                h.post(new Runnable() { public void run() { if (tiles != null) tiles.rescan(); Ui.toast(DataActivity.this, "Smazáno " + n[0] + " dlaždic"); rescan(); } });
            } }.start();
        } });
    }

    private static void oldWalk(File root, File f, long lim, List<double[]> pins, int[] n, int depth) {
        if (depth > 7) return;
        if (f.isDirectory()) { File[] fs = f.listFiles(); if (fs != null) for (File x : fs) oldWalk(root, x, lim, pins, n, depth + 1); return; }
        if (f.lastModified() >= lim || inPins(root, f, pins)) return;
        if (f.delete()) n[0]++;
    }

    static boolean inPins(File root, File f, List<double[]> pins) {
        if (pins.isEmpty()) return false;
        String[] q = f.getPath().substring(root.getPath().length() + 1).split("/");
        if (q.length < 4) return false;
        try {
            int z = Integer.parseInt(q[q.length - 3]), x = Integer.parseInt(q[q.length - 2]), y = Integer.parseInt(q[q.length - 1].substring(0, q[q.length - 1].indexOf('.')));
            double nn = 1 << z, lo = (x + 0.5) / nn * 360 - 180, la = Math.toDegrees(Math.atan(Math.sinh(Math.PI * (1 - 2 * (y + 0.5) / nn))));
            for (double[] b : pins) if (la >= Math.min(b[0], b[2]) && la <= Math.max(b[0], b[2]) && lo >= Math.min(b[1], b[3]) && lo <= Math.max(b[1], b[3])) return true;
        } catch (Exception ignored) { }
        return false;
    }

    // ------------------------------------------------------------ oblasti pro offline

    static List<double[]> pins(SharedPreferences p) {
        List<double[]> out = new ArrayList<double[]>();
        try {
            JSONArray a = new JSONArray(p.getString("offline.areas", "[]"));
            for (int i = 0; i < a.length(); i++) { JSONObject o = a.getJSONObject(i); out.add(new double[] { o.optDouble("lat0"), o.optDouble("lon0"), o.optDouble("lat1"), o.optDouble("lon1") }); }
        } catch (Exception ignored) { }
        return out;
    }

    /** Chranene oblasti a mez z predvoleb do mezipameti dlazdic (vola i mapa pri startu). */
    static void applyPins(SharedPreferences p, TileCache t) {
        if (t == null) return;
        t.setPins(pins(p));
        applyLimit(p, t);
    }

    static void applyLimit(SharedPreferences p, TileCache t) {
        int mbv = p.getInt("tiles.maxMB", 0);
        t.setMaxDisk(mbv > 0 ? (long) mbv << 20 : -1);
    }

    private JSONArray areaList() { try { return new JSONArray(prefs.getString("offline.areas", "[]")); } catch (Exception e) { return new JSONArray(); } }

    /** Uloziste map: telefon / slozka MAROS / SD karta, presun dat. */
    private void storageCard() {
        float d = Ui.dp(this);
        String want = prefs.getString(cz.maros.phonemodule.MapStorage.PREF, null);
        String warnSt = want != null && !new File(want).getPath().equals(mroot.getPath()) ? "\n⚠ Zvolené místo " + want + " není dostupné (vyndaná SD karta / chybí oprávnění) – používá se složka aplikace." : "";
        LinearLayout k = Ui.card(this, col, "Úložiště map", "Teď: " + mroot.getPath() + warnSt + "\nStruktura a popis vrstev je ve složce v souborech CTI-ME.txt a MAROS-mapy.json – data jsou podle ID vrstvy, nová verze aplikace je použije bez stahování.");
        for (final cz.maros.phonemodule.MapStorage.Opt o : cz.maros.phonemodule.MapStorage.options(this)) {
            boolean cur = o.root != null && cz.maros.phonemodule.MapStorage.same(o.root, mroot);
            Ui.text(this, k, (cur ? "● " : "○ ") + o.name, 13.5f, cur ? Ui.ACCENT : Ui.TEXT, true).setPadding(0, (int) (8 * d), 0, 0);
            Ui.text(this, k, o.hint + (o.free >= 0 ? " · volno " + mb(o.free) : ""), 11.5f, Ui.FAINT, false);
            if (cur) continue;
            LinearLayout rr = Ui.row(this, k);
            if (o.ok) Ui.add(rr, Ui.button(this, "Přesunout sem", false, new Runnable() { public void run() { moveTo(o); } }));
            else if (o.needsAllFiles && cz.maros.phonemodule.MapStorage.allFilesIntent(this) != null)
                Ui.add(rr, Ui.button(this, "Povolit přístup", false, new Runnable() { public void run() {
                    try { startActivity(cz.maros.phonemodule.MapStorage.allFilesIntent(DataActivity.this)); } catch (Throwable t) { Ui.toast(DataActivity.this, "Nastavení se nepodařilo otevřít"); }
                } }));
            else Ui.text(this, k, o.why != null ? o.why : "nedostupné", 11.5f, Ui.FAINT, false);
        }
    }

    private Boolean allFilesSeen;

    @Override
    protected void onResume() {                                                  // po povoleni pristupu ke vsem souborum
        super.onResume();
        boolean af = cz.maros.phonemodule.MapStorage.allFiles();
        if (allFilesSeen != null && allFilesSeen != af && col != null && !scanning) build();
        allFilesSeen = af;
    }

    /** Nahledy oblasti v pameti (prochazeni statisicu souboru se neopakuje pri kazdem prekresleni panelu). */
    private static final java.util.HashMap<String, Object[]> previews = new java.util.HashMap<String, Object[]>();

    /** Zkopirovat tiles/ a osm/ na nove misto, prepnout, smazat stare; Operator se pak zavre (mezipameti se otevrou znovu). */
    private void moveTo(final cz.maros.phonemodule.MapStorage.Opt o) {
        final File from = mroot, to = o.root;
        long size = 0;
        for (Cat c : cats) if (c.paths.length > 0 && c.paths[0].getPath().startsWith(from.getPath() + "/tiles") || c.paths.length > 0 && c.paths[0].equals(new File(from, "osm"))) size += c.bytes;
        final long need = size;
        if (o.free >= 0 && need > o.free - (200L << 20)) { Ui.toast(this, "Na cíli není dost místa: potřeba " + mb(need) + ", volno " + mb(o.free)); return; }
        Ui.confirm(this, "Přesunout mapová data (" + mb(need) + ")?", "Z: " + from.getPath() + "\nDo: " + to.getPath() + "\n\nKopíruje se na pozadí, pak se stará data smažou a Operátor se zavře – otevři ho znovu. Modely domů, trasy a nastavení zůstávají v aplikaci.", new Runnable() { public void run() {
            if (tiles != null) tiles.prefetchCancel();
            progress.setText("Přesouvám…");
            new Thread("data-move") { public void run() {
                final long[] done = { 0, 0 };
                String err = null;
                try {
                    to.mkdirs();
                    for (String sub : new String[] { "tiles", "osm" }) copyTree(new File(from, sub), new File(to, sub), done, need);
                } catch (Throwable t) { err = String.valueOf(t.getMessage()); }
                final String e = err;
                if (e == null) {
                    cz.maros.phonemodule.MapStorage.setRoot(DataActivity.this, to);
                    MapManifest.write(to);
                    for (String sub : new String[] { "tiles", "osm" }) del(new File(from, sub), 0);
                }
                h.post(new Runnable() { public void run() {
                    if (e != null) { progress.setText("Přesun selhal: " + e + " (původní data zůstala)"); return; }
                    new AlertDialog.Builder(DataActivity.this).setTitle("Mapy přesunuty").setMessage("Data jsou teď v " + to.getPath() + ". Operátor se zavře – otevři ho znovu, mapy se načtou z nového místa.")
                            .setCancelable(false).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                                android.os.Process.killProcess(android.os.Process.myPid());
                            } }).show();
                } });
            }
            void copyTree(File src, File dst, long[] done, long total) throws Exception {
                if (!src.exists()) return;
                if (src.isDirectory()) {
                    if (!dst.isDirectory() && !dst.mkdirs()) throw new Exception("nelze vytvořit " + dst.getPath());
                    File[] fs = src.listFiles();
                    if (fs != null) for (File f : fs) copyTree(f, new File(dst, f.getName()), done, total);
                    return;
                }
                if (dst.exists() && dst.length() == src.length()) { done[0] += src.length(); return; }
                java.io.InputStream in = new java.io.FileInputStream(src);
                java.io.OutputStream out = new java.io.FileOutputStream(dst);
                byte[] buf = new byte[65536];
                try { for (int r; (r = in.read(buf)) > 0; ) out.write(buf, 0, r); } finally { in.close(); out.close(); }
                dst.setLastModified(src.lastModified());
                done[0] += src.length();
                if (++done[1] % 500 == 0) {
                    final String t = String.format(Locale.US, "Přesouvám: %s z %s", mb(done[0]), mb(total));
                    h.post(new Runnable() { public void run() { progress.setText(t); } });
                }
            } }.start();
        } });
    }

    private void areas() {
        float d = Ui.dp(this);
        final JSONArray a = areaList();
        LinearLayout k = Ui.card(this, col, "Oblasti pro offline", "Stažené okolí se uchová trvale (automatické mazání ho nesmaže) – mapa, letecké snímky, terén, budovy a hrubé úrovně pro oddálení a dohled 3D simulace do 30 km. Doplnit stáhne jen to, co chybí.");
        progress = Ui.text(this, k, "", 12.5f, Ui.ACCENT, false);
        bar = new ProgBar(this);
        k.addView(bar, new LinearLayout.LayoutParams(-1, (int) (10 * d)));
        bar.setVisibility(View.GONE);
        LinearLayout ctl = Ui.row(this, k);
        Ui.add(ctl, Ui.button(this, "Zastavit stahování", false, new Runnable() { public void run() {
            if (tiles != null) tiles.prefetchCancel();
            if (dem != null) dem.cancelPending();
            if (osm != null) osm.cancelPrefetch();
            synchronized (Task.class) { Task.total = 0; }
            Ui.toast(DataActivity.this, "Stahování oblastí zastaveno (stažené zůstává, Doplnit pokračuje)");
        } }));
        Ui.add(ctl, Ui.button(this, "Zkusit znovu nedostupné", false, new Runnable() { public void run() {
            if (tiles != null) tiles.clearFailedNow();
            if (dem != null) dem.retryFailed();
            if (osm != null) osm.retryFailed();
            Ui.toast(DataActivity.this, "Nedostupné dlaždice se zkusí znovu (Doplnit je zařadí)");
        } }));
        diag = Ui.text(this, k, "", 11f, Ui.FAINT, false);
        final List<Object[]> jobs = new ArrayList<Object[]>();
        for (int i = 0; i < a.length(); i++) {
            final JSONObject o = a.optJSONObject(i);
            if (o == null) continue;
            final int idx = i;
            Ui.text(this, k, "● " + o.optString("name") + String.format(Locale.US, " · %.1f km · %s", o.optDouble("km"), o.optString("what")), 13.5f, Ui.TEXT, true).setPadding(0, (int) (10 * d), 0, (int) (4 * d));
            AreaPreview pv = new AreaPreview(this);
            k.addView(pv, new LinearLayout.LayoutParams(-1, (int) (150 * d)));
            TextView st = Ui.text(this, k, "staženo " + o.optString("date") + " · počítám pokrytí…", 11.5f, Ui.FAINT, false);
            Object[] cached = previews.get(o.toString());
            boolean busy = Task.total > 0;
            if (cached != null && (System.currentTimeMillis() - (Long) cached[6] < (busy ? 30000 : 600000))) {
                pv.set((android.graphics.Bitmap) cached[0], (Float) cached[1], (float[]) cached[2], (Integer) cached[3], (Integer) cached[4]);
                st.setText((String) cached[5]);
            } else jobs.add(new Object[] { o, pv, st });
            LinearLayout rr = Ui.row(this, k);
            Ui.add(rr, Ui.button(this, "Doplnit", false, new Runnable() { public void run() { download(o); } }));
            Ui.add(rr, Ui.button(this, "Přejmenovat", false, new Runnable() { public void run() { rename(idx); } }));
            LinearLayout r2 = Ui.row(this, k);
            Ui.add(r2, Ui.button(this, "Smazat data", false, new Runnable() { public void run() { deleteData(idx); } }));
            Ui.add(r2, Ui.button(this, "Odebrat", false, new Runnable() { public void run() {
                Ui.confirm(DataActivity.this, "Odebrat oblast „" + o.optString("name") + "“?", "Data v telefonu zůstanou, ale přestanou být chráněná a při nedostatku místa se časem promažou.", new Runnable() { public void run() {
                    JSONArray b = new JSONArray();
                    for (int j = 0; j < a.length(); j++) if (j != idx) b.put(a.optJSONObject(j));
                    prefs.edit().putString("offline.areas", b.toString()).commit();
                    applyPins(prefs, tiles);
                    build();
                } });
            } }));
        }
        LinearLayout rr = Ui.row(this, k);
        Ui.add(rr, Ui.button(this, "Stáhnout okolí…", true, new Runnable() { public void run() { newArea(); } }));
        if (a.length() > 1) Ui.add(rr, Ui.button(this, "Doplnit vše", false, new Runnable() { public void run() { for (int j = 0; j < a.length(); j++) if (a.optJSONObject(j) != null) download(a.optJSONObject(j)); } }));
        final int g = ++previewGen;
        new Thread("data-preview") { public void run() {
            for (Object[] j : jobs) {
                if (g != previewGen) return;
                try { preview((JSONObject) j[0], (AreaPreview) j[1], (TextView) j[2], g); } catch (Throwable ignored) { }
            }
        } }.start();
    }

    private volatile int previewGen;

    /** Nahled oblasti z dlazdic v telefonu + mrizka pokryti nejpodrobnejsi urovne + statistika vrstev (na pozadi). */
    private void preview(JSONObject o, final AreaPreview pv, final TextView st, int g) {
        final double a0 = o.optDouble("lat0"), b0 = o.optDouble("lon0"), a1 = o.optDouble("lat1"), b1 = o.optDouble("lon1");
        boolean aer = o.optBoolean("aer", true);
        TileCache.Source main = aer ? TileCache.aerialFor((a0 + a1) / 2, (b0 + b1) / 2) : TileCache.OSM;
        double[] ab = aerBox(o);
        // obrazek: uroven, kde oblast zabere do ~1024 px
        int zt = 16;
        double[] p0 = null, p1 = null;
        for (; zt >= 8; zt--) {
            p0 = OperatorMapView.world(Math.max(a0, a1), Math.min(b0, b1), zt); p1 = OperatorMapView.world(Math.min(a0, a1), Math.max(b0, b1), zt);
            if (p1[0] - p0[0] <= 1024) break;
        }
        int bw = Math.max(32, (int) (p1[0] - p0[0])), bh = Math.max(32, (int) (p1[1] - p0[1]));
        android.graphics.Bitmap img = android.graphics.Bitmap.createBitmap(bw, bh, android.graphics.Bitmap.Config.RGB_565);
        Canvas cv = new Canvas(img);
        cv.drawColor(0xFF1E2A35);
        android.graphics.BitmapFactory.Options op = new android.graphics.BitmapFactory.Options();
        op.inPreferredConfig = android.graphics.Bitmap.Config.RGB_565;
        Paint fp = new Paint(Paint.FILTER_BITMAP_FLAG);
        int n = 1 << zt;
        for (int ty = (int) (p0[1] / 256); ty <= (int) (p1[1] / 256); ty++) for (int tx = (int) (p0[0] / 256); tx <= (int) (p1[0] / 256); tx++) {
            android.graphics.Bitmap t = null;
            int up = 0;
            for (; up <= 4 && t == null; up++) {
                int z = zt - up, x = ((tx >> up) % (n >> up) + (n >> up)) % (n >> up), y = ty >> up;
                File f = tiles.tileFile(main, z, x, y);
                if (!f.exists()) f = tiles.tileFile(TileCache.OSM, z, x, y);
                if (f.exists()) t = android.graphics.BitmapFactory.decodeFile(f.getPath(), op);
                if (t != null) {
                    int q = 256 >> up, sl = (tx & ((1 << up) - 1)) * q, sq = (ty & ((1 << up) - 1)) * q;
                    float dx = (float) (tx * 256 - p0[0]), dy = (float) (ty * 256 - p0[1]);
                    cv.drawBitmap(t, new android.graphics.Rect(sl, sq, sl + q, sq + q), new RectF(dx, dy, dx + 256, dy + 256), fp);
                    t.recycle();
                }
            }
        }
        // pokryti nejpodrobnejsi urovne hlavni vrstvy
        int zm = main.maxZoom, nm = 1 << zm, gx = 28, gy = Math.max(6, Math.round(28f * bh / bw));
        double[] q0 = OperatorMapView.world(Math.max(a0, a1), Math.min(b0, b1), zm), q1 = OperatorMapView.world(Math.min(a0, a1), Math.max(b0, b1), zm);
        double[] qa0 = aer ? OperatorMapView.world(Math.max(ab[0], ab[2]), Math.min(ab[1], ab[3]), zm) : q0, qa1 = aer ? OperatorMapView.world(Math.min(ab[0], ab[2]), Math.max(ab[1], ab[3]), zm) : q1;
        int x0 = (int) (q0[0] / 256), y0 = (int) (q0[1] / 256), x1 = (int) (q1[0] / 256), y1 = (int) (q1[1] / 256);
        final float[] cov = new float[gx * gy];
        int[] all = new int[gx * gy], have = new int[gx * gy];
        long mAll = 0, mHave = 0, mBytes = 0;
        for (int y = y0; y <= y1; y++) {
            if (g != previewGen) { img.recycle(); return; }
            for (int x = x0; x <= x1; x++) {
                if (x < qa0[0] / 256 - 1 || x > qa1[0] / 256 || y < qa0[1] / 256 - 1 || y > qa1[1] / 256) continue;   // mimo okruh leteckych
                long l = tiles.tileFile(main, zm, ((x % nm) + nm) % nm, y).length();
                int ci = Math.min(gx - 1, (x - x0) * gx / Math.max(1, x1 - x0 + 1)), cj = Math.min(gy - 1, (y - y0) * gy / Math.max(1, y1 - y0 + 1));
                all[cj * gx + ci]++; mAll++;
                if (l > 0) { have[cj * gx + ci]++; mHave++; mBytes += l; }
            }
        }
        for (int i = 0; i < cov.length; i++) cov[i] = all[i] == 0 ? -1 : have[i] / (float) all[i];
        // ostatni vrstvy
        StringBuilder sb = new StringBuilder();
        long bytes = mBytes;
        if (o.optBoolean("map", true) && main != TileCache.OSM) { long[] r = tiles.areaStats(TileCache.OSM, a0, b0, a1, b1); sb.append("Mapa ").append(osmPct(r[1], r[0])).append(" · "); bytes += r[2]; }
        sb.append(aer ? "Letecké " : "Mapa ").append(aer ? pct(mHave, mAll) : osmPct(mHave, mAll)).append(" · ");
        if (o.optBoolean("ter", true) && dem != null) { long[] r = dem.areaStats(a0, b0, a1, b1); sb.append("Terén ").append(pct(r[1], r[0])).append(" · "); bytes += r[2]; }
        if (o.optBoolean("osm", true) && osm != null) { long[] r = osm.areaStats(a0, b0, a1, b1); sb.append("Budovy ").append(pct(r[1], r[0])).append(" · "); bytes += r[2]; }
        final String txt = "staženo " + o.optString("date") + "\n" + sb + mb(bytes) + " v telefonu";
        final android.graphics.Bitmap fi = img;
        final float aspect = bw / (float) bh;
        final int fgx = gx, fgy = gy;
        final String key = o.toString();
        h.post(new Runnable() { public void run() {
            Object[] old = previews.put(key, new Object[] { fi, aspect, cov, fgx, fgy, txt, System.currentTimeMillis() });
            if (old != null && old[0] != fi) ((android.graphics.Bitmap) old[0]).recycle();
            pv.set(fi, aspect, cov, fgx, fgy); st.setText(txt);
        } });
    }

    /** Mapa OSM: podrobná úroveň jen ve vnitřním kruhu (OSM_CAP), procenta proti tomu, co se opravdu stahuje. */
    private static String osmPct(long have, long all) { return all > OSM_CAP ? pct(Math.min(have, OSM_CAP), OSM_CAP) + " (podrobně ~2 km)" : pct(have, all); }

    private static String pct(long have, long all) {
        if (all <= 0) return "–";
        if (have >= all) return "100 %";
        return String.format(Locale.US, "%d %%", Math.min(99, have * 100 / all));
    }

    private void rename(final int idx) {
        final JSONArray a = areaList();
        final JSONObject o = a.optJSONObject(idx);
        if (o == null) return;
        final android.widget.EditText ed = new android.widget.EditText(this);
        ed.setText(o.optString("name"));
        ed.setSelectAllOnFocus(true);
        new AlertDialog.Builder(this).setTitle("Název oblasti").setView(cz.maros.phonemodule.compat.Look.pad(ed))
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                    try { o.put("name", ed.getText().toString().trim()); a.put(idx, o); } catch (Exception ignored) { }
                    prefs.edit().putString("offline.areas", a.toString()).commit();
                    build();
                } }).setNegativeButton("Zrušit", null).show();
    }

    /** Smazat stazena data oblasti (ne ta, ktera patri i jine chranene oblasti); oblast zustane v seznamu. */
    private void deleteData(final int idx) {
        final JSONArray a = areaList();
        final JSONObject o = a.optJSONObject(idx);
        if (o == null) return;
        Ui.confirm(this, "Smazat data oblasti „" + o.optString("name") + "“?", "Smaže mapu, letecké snímky, terén a budovy této oblasti z telefonu (části sdílené s jinou oblastí zůstanou). Oblast zůstane v seznamu – Doplnit ji stáhne znovu.", new Runnable() { public void run() {
            new Thread("data-del") { public void run() {
                final List<double[]> keep = new ArrayList<double[]>();
                for (int j = 0; j < a.length(); j++) {
                    JSONObject q = a.optJSONObject(j);
                    if (q != null && j != idx) keep.add(new double[] { q.optDouble("lat0"), q.optDouble("lon0"), q.optDouble("lat1"), q.optDouble("lon1") });
                }
                double a0 = o.optDouble("lat0"), b0 = o.optDouble("lon0"), a1 = o.optDouble("lat1"), b1 = o.optDouble("lon1");
                long[] r1 = tiles.deleteArea(TileCache.OSM, a0, b0, a1, b1, keep);
                long[] r2 = tiles.deleteArea(TileCache.aerialFor((a0 + a1) / 2, (b0 + b1) / 2), a0, b0, a1, b1, keep);
                final long cnt = r1[0] + r2[0], bytes = r1[1] + r2[1];
                h.post(new Runnable() { public void run() {
                    if (tiles != null) tiles.rescan();
                    Ui.toast(DataActivity.this, "Smazáno " + cnt + " dlaždic, " + mb(bytes));
                    rescan();
                } });
            } }.start();
        } });
    }

    /** Nahled oblasti: obrazek z dlazdic v telefonu, cervene/oranzove = chybi nejpodrobnejsi dlazdice. */
    static final class AreaPreview extends View {
        private android.graphics.Bitmap bmp;
        private float aspect = 1.6f;
        private float[] cov;
        private int gx, gy;
        private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG | Paint.FILTER_BITMAP_FLAG);
        private final float d;
        AreaPreview(Context c) { super(c); d = c.getResources().getDisplayMetrics().density; }
        void set(android.graphics.Bitmap b, float aspect, float[] cov, int gx, int gy) { bmp = b; this.aspect = aspect; this.cov = cov; this.gx = gx; this.gy = gy; invalidate(); }
        // bitmapa patri mezipameti nahledu (previews), neuvolnovat pri odpojeni
        @Override protected void onDraw(Canvas c) {
            float W = getWidth(), H = getHeight();
            float w = Math.min(W, H * aspect), hh = w / aspect, x0 = (W - w) / 2, y0 = (H - hh) / 2;
            RectF r = new RectF(x0, y0, x0 + w, y0 + hh);
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF1E2A35); c.drawRoundRect(r, 8 * d, 8 * d, p);
            if (bmp == null || bmp.isRecycled()) {
                p.setColor(Ui.FAINT); p.setTextSize(12 * d);
                c.drawText("Načítám náhled…", x0 + 12 * d, y0 + hh / 2, p);
                return;
            }
            c.drawBitmap(bmp, null, r, p);
            if (cov != null) for (int j = 0; j < gy; j++) for (int i = 0; i < gx; i++) {
                float v = cov[j * gx + i];
                if (v < 0 || v >= 0.999f) continue;
                p.setColor(v <= 0.001f ? 0x66E53935 : 0x55FFA000);
                c.drawRect(x0 + w * i / gx, y0 + hh * j / gy, x0 + w * (i + 1) / gx, y0 + hh * (j + 1) / gy, p);
            }
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xFF4FC3F7);
            c.drawRoundRect(r, 8 * d, 8 * d, p);
            float cx = x0 + w / 2, cy = y0 + hh / 2;
            c.drawLine(cx - 6 * d, cy, cx + 6 * d, cy, p); c.drawLine(cx, cy - 6 * d, cx, cy + 6 * d, p);
            p.setStyle(Paint.Style.FILL);
        }
    }

    private void newArea() {
        // stredy: poloha mapy a umistene domy
        final List<double[]> cs = new ArrayList<double[]>();
        final List<String> cn = new ArrayList<String>();
        if (!Double.isNaN(lat)) { cs.add(new double[] { lat, lon }); cn.add(String.format(Locale.US, "Střed mapy (%.4f, %.4f)", lat, lon)); }
        try { for (Props.Prop q : PropertyActivity.store(this).all()) if (q.placed()) { cs.add(new double[] { q.lat, q.lon }); cn.add("Dům: " + q.name); } } catch (Throwable ignored) { }
        if (cs.isEmpty()) { Ui.toast(this, "Poloha mapy není známá – otevři panel z mapy"); return; }
        final double[] ctr = cs.get(0).clone();
        final String[] cname = { cn.get(0).startsWith("Dům: ") ? cn.get(0).substring(5) : null };
        float d = Ui.dp(this);
        LinearLayout l = new LinearLayout(this);
        l.setOrientation(LinearLayout.VERTICAL);
        l.setPadding((int) (16 * d), (int) (8 * d), (int) (16 * d), 0);
        final android.widget.RadioGroup rg = new android.widget.RadioGroup(this);
        if (cs.size() > 1) {
            for (int i = 0; i < cs.size(); i++) {
                android.widget.RadioButton rb = new android.widget.RadioButton(this);
                rb.setText(cn.get(i)); rb.setTextColor(Ui.TEXT); rb.setId(1000 + i);
                rg.addView(rb);
            }
            rg.check(1000);
            l.addView(rg);
        }
        final TextView est = new TextView(this);
        final SeekBar km = Ui.slider(this, l, "Okruh", 1, 20, 4, new Ui.Fmt() { public String f(int v) { return String.format(Locale.US, "%.1f km", v * 0.5); } });
        final CheckBox cMap = Ui.toggle(this, l, "Mapa OSM", null, true);
        final CheckBox cAer = Ui.toggle(this, l, "Letecké snímky (ČÚZK / Esri)", "Nejvíc dat – ČÚZK má 4× víc dlaždic než mapa.", true);
        final SeekBar kmA = Ui.slider(this, l, "Okruh leteckých snímků", 1, 20, 4, new Ui.Fmt() { public String f(int v) { return String.format(Locale.US, "%.1f km", v * 0.5); } });
        final CheckBox cTer = Ui.toggle(this, l, "Výškový terén", null, true);
        final CheckBox cOsm = Ui.toggle(this, l, "Budovy, silnice a koleje", null, true);
        est.setTextColor(Ui.DIM); est.setTextSize(12);
        l.addView(est);
        final int[] gen = { 0 };
        final Runnable upd = new Runnable() { public void run() {           // odhad na pozadi (kontrola souboru u tisicu dlazdic)
            final double r = km.getProgress() * 0.5 + 0.5, ra = kmA.getProgress() * 0.5 + 0.5;
            final boolean m = cMap.isChecked(), ae = cAer.isChecked();
            final int g = ++gen[0];
            est.setText("Počítám…");
            new Thread("data-est") { public void run() {
                double[] b = box(ctr[0], ctr[1], r), ba = box(ctr[0], ctr[1], ra);
                StringBuilder sb = new StringBuilder();
                long bytes = 0, free = MapStorageFree();
                if (m) { int[] c = tiles.areaCount(TileCache.OSM, b[0], b[1], b[2], b[3]); long need = c[0] - Math.max(0, c[1]);
                    if (c[0] > OSM_CAP) need = Math.max(0, Math.min(need, OSM_CAP)); bytes += need * 18000L;
                    sb.append(String.format(Locale.US, "Mapa: %d dlaždic, chybí %d (~%s)%s\n", c[0], need, mb(need * 18000L), c[0] > OSM_CAP ? " – server OSM nedovolí hromadné stahování: podrobně jen vnitřní kruh ~2 km, dál hrubší mapa" : "")); }
                if (ae) { TileCache.Source s = TileCache.aerialFor(ctr[0], ctr[1]); int[] c = tiles.areaCount(s, ba[0], ba[1], ba[2], ba[3]); long need = c[0] < 0 ? 0 : c[0] - Math.max(0, c[1]); if (c[1] < 0) need = c[0]; bytes += need * 22000L;
                    sb.append(String.format(Locale.US, "Letecké (%s): %d dlaždic, chybí %d (~%s)%s\n", s.id, c[0], need, mb(need * 22000L), c[0] > CAP ? " – přes limit " + CAP + ", stáhne se vnitřní kruh" : "")); }
                sb.append("Celkem ~").append(mb(bytes)).append(free > 0 ? " · volno " + mb(free) : "").append(free > 0 && bytes > free * 0.9 ? "  ⚠ málo místa" : "");
                final String t = sb.toString();
                h.post(new Runnable() { public void run() { if (g == gen[0]) est.setText(t); } });
            } }.start();
        } };
        final TextView kmLabel = (TextView) l.getChildAt(cs.size() > 1 ? 1 : 0);
        rg.setOnCheckedChangeListener(new android.widget.RadioGroup.OnCheckedChangeListener() { public void onCheckedChanged(android.widget.RadioGroup g, int id) {
            int i = id - 1000;
            if (i < 0 || i >= cs.size()) return;
            ctr[0] = cs.get(i)[0]; ctr[1] = cs.get(i)[1];
            cname[0] = cn.get(i).startsWith("Dům: ") ? cn.get(i).substring(5) : null;
            upd.run();
        } });
        km.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            public void onProgressChanged(SeekBar sb, int p, boolean u) { kmLabel.setText(String.format(Locale.US, "Okruh: %.1f km", p * 0.5 + 0.5)); upd.run(); }
            public void onStartTrackingTouch(SeekBar sb) { }
            public void onStopTrackingTouch(SeekBar sb) { }
        });
        final TextView kmALabel = (TextView) l.getChildAt(l.indexOfChild(kmA) - 1);
        kmA.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            public void onProgressChanged(SeekBar sb, int p, boolean u) { kmALabel.setText(String.format(Locale.US, "Okruh leteckých snímků: %.1f km", p * 0.5 + 0.5)); upd.run(); }
            public void onStartTrackingTouch(SeekBar sb) { }
            public void onStopTrackingTouch(SeekBar sb) { }
        });
        android.widget.CompoundButton.OnCheckedChangeListener cl = new android.widget.CompoundButton.OnCheckedChangeListener() { public void onCheckedChanged(android.widget.CompoundButton b, boolean c) { upd.run(); } };
        cMap.setOnCheckedChangeListener(cl); cAer.setOnCheckedChangeListener(cl);
        upd.run();
        new AlertDialog.Builder(this).setTitle("Stáhnout okolí pro offline").setView(l)
                .setPositiveButton("Stáhnout", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                    try {
                        JSONObject o = new JSONObject();
                        double r = km.getProgress() * 0.5 + 0.5, ra = kmA.getProgress() * 0.5 + 0.5;
                        double[] b = box(ctr[0], ctr[1], r), ba = box(ctr[0], ctr[1], ra);
                        o.put("kmAer", ra); o.put("alat0", ba[0]); o.put("alon0", ba[1]); o.put("alat1", ba[2]); o.put("alon1", ba[3]);
                        o.put("name", cname[0] != null ? "Okolí – " + cname[0] : String.format(Locale.US, "Okolí %.4f, %.4f", ctr[0], ctr[1])); o.put("km", r);
                        o.put("lat0", b[0]); o.put("lon0", b[1]); o.put("lat1", b[2]); o.put("lon1", b[3]);
                        String what = (cMap.isChecked() ? "mapa " : "") + (cAer.isChecked() ? "letecká " : "") + (cTer.isChecked() ? "terén " : "") + (cOsm.isChecked() ? "budovy" : "");
                        o.put("what", what.trim().replace(" ", ", "));
                        o.put("map", cMap.isChecked()); o.put("aer", cAer.isChecked()); o.put("ter", cTer.isChecked()); o.put("osm", cOsm.isChecked());
                        o.put("date", new SimpleDateFormat("d. M. yyyy HH:mm", Locale.US).format(new Date()));
                        JSONArray a = areaList(); a.put(o);
                        prefs.edit().putString("offline.areas", a.toString()).commit();
                        applyPins(prefs, tiles);
                        download(o);
                        build();
                    } catch (Exception e) { Ui.toast(DataActivity.this, String.valueOf(e.getMessage())); }
                } }).setNegativeButton("Zrušit", null).show();
    }

    static double[] box(double la, double lo, double km) {
        double dla = km * 1000 / 111320.0, dlo = km * 1000 / (111320.0 * Math.cos(Math.toRadians(la)));
        return new double[] { la - dla, lo - dlo, la + dla, lo + dlo };
    }

    private int queued;

    /** Nejvic dlazdic jedne vrstvy v jednom stazeni (~5 GB) – stahuje se od stredu ven. */
    static final int CAP = 250000;
    /** Mapa OSM (tile.openstreetmap.org): pravidla serveru zakazují hromadné stahování a při něm server spojení dusí.
     *  Podrobně (z19) jen vnitřní kruh ~6000 dlaždic (~±1,9 km), dál hrubé úrovně z13–16, které mapa zvětší. */
    static final int OSM_CAP = 6000;

    private long MapStorageFree() { return cz.maros.phonemodule.MapStorage.free(mroot); }

    /** Obdelnik leteckych snimku (vlastni okruh), jinak oblast. */
    static double[] aerBox(JSONObject o) {
        if (o.has("alat0")) return new double[] { o.optDouble("alat0"), o.optDouble("alon0"), o.optDouble("alat1"), o.optDouble("alon1") };
        return new double[] { o.optDouble("lat0"), o.optDouble("lon0"), o.optDouble("lat1"), o.optDouble("lon1") };
    }

    /** Zaradit stazeni oblasti – na pozadi (kontrola tisicu souboru by zdrzela obrazovku). */
    private void download(final JSONObject o) {
        final double a0 = o.optDouble("lat0"), b0 = o.optDouble("lon0"), a1 = o.optDouble("lat1"), b1 = o.optDouble("lon1");
        tiles.setOnline(true);
        progress.setText("Připravuji stahování…");
        new Thread("data-area") { public void run() {
            int n = 0;
            double[] ab = aerBox(o);
            // nejdřív hrubé úrovně (celá oblast je hned použitelná, mapa je zvětší), pak podrobné od středu ven
            n += tiles.prefetchCoarse(TileCache.OSM, a0, b0, a1, b1);                         // oddaleni a dohled 3D bez internetu
            if (o.optBoolean("aer", true)) n += tiles.prefetchCoarse(TileCache.aerialFor((a0 + a1) / 2, (b0 + b1) / 2), a0, b0, a1, b1);
            if (o.optBoolean("map", true)) n += tiles.prefetchArea(TileCache.OSM, a0, b0, a1, b1, OSM_CAP);
            if (o.optBoolean("aer", true)) n += tiles.prefetchArea(TileCache.aerialFor((a0 + a1) / 2, (b0 + b1) / 2), ab[0], ab[1], ab[2], ab[3], CAP);
            if (o.optBoolean("ter", true) && dem != null) n += dem.prefetchArea(a0, b0, a1, b1);
            if (o.optBoolean("osm", true) && osm != null) n += osm.prefetchArea(a0, b0, a1, b1);
            final int nn = n;
            h.post(new Runnable() { public void run() {
                queued = nn;
                synchronized (Task.class) {                                  // ukol: celkem dlazdic (vrstvy + teren + budovy)
                    if (Task.total <= 0) { Task.start = System.currentTimeMillis(); Task.bytes0 = TileCache.NET_BYTES.get(); }
                    Task.total += nn;
                }
                if (nn > 0) MapDownloadService.start(DataActivity.this);           // oznameni s postupem, bezi i se zavrenym panelem
                Ui.toast(DataActivity.this, nn == 0 ? "Oblast už je celá stažená" : "Stahuji " + nn + " dlaždic – můžeš panel zavřít, stahování běží dál");
            } });
        } }.start();
    }

    /** Probihajici ukol stahovani (prezije zavreni panelu, dokud bezi aplikace). */
    static final class Task {
        static long total, start, bytes0;
    }

    private ProgBar bar;
    private TextView diag;
    private long lastT, lastBytes, lastDone = -1;
    private double rateB = -1, rateT = -1;

    private final Runnable tick = new Runnable() { public void run() {
        try { tickNow(); } catch (Throwable ignored) { }
        h.postDelayed(this, 1000);
    } };

    /** Postup: procenta celeho ukolu, rychlost (MB/s, dlazdice/s, vyhlazena), odhad zbyvajiciho casu, diagnostika. */
    private void tickNow() {
        if (progress == null || tiles == null) return;
        int[] p = tiles.progress();
        int pre = tiles.prefetchPending();
        int dp = dem != null ? dem.pendingCount() : 0, op = osm != null ? osm.pendingCount() : 0;
        long now = System.currentTimeMillis(), bytes = TileCache.NET_BYTES.get();
        long remain = (long) pre + dp + op, total;
        synchronized (Task.class) { total = Task.total; if (total > 0 && remain == 0 && p[1] == 0) Task.total = 0; }
        long done = Math.max(0, total - remain);
        if (lastT > 0) {
            double dt = Math.max(0.2, (now - lastT) / 1000.0);
            double rb = (bytes - lastBytes) / dt, rt = lastDone >= 0 ? Math.max(0, done - lastDone) / dt : 0;
            rateB = rateB < 0 ? rb : rateB * 0.8 + rb * 0.2;                        // vyhlazeni (~5 s)
            rateT = rateT < 0 ? rt : rateT * 0.8 + rt * 0.2;
        }
        lastT = now; lastBytes = bytes; lastDone = done;
        String speed = String.format(Locale.US, "%.2f MB/s · %.0f dlaždic/s", Math.max(0, rateB) / 1048576.0, Math.max(0, rateT));
        if (total > 0 && remain > 0) {
            double pc = 100.0 * done / total;
            String eta = rateT > 0.3 ? " · zbývá ~" + dur((long) (remain / rateT)) : tiles.offline() ? " · bez internetu – čeká" : "";
            progress.setText(String.format(Locale.US, "Stahování: %.1f %% (%d / %d) · %s%s", pc, done, total, speed, eta));
            bar.setVisibility(View.VISIBLE); bar.set((float) (pc / 100));
        } else if (p[1] > 0 || dp > 0 || op > 0) {
            progress.setText(String.format(Locale.US, "Mapa načítá %d / %d · %s", p[0], p[1], speed));
            bar.setVisibility(View.GONE);
        } else {
            progress.setText(queued > 0 ? "Stahování dokončeno" : "");
            bar.setVisibility(View.GONE);
        }
        if (diag != null) {
            long el = Task.start > 0 && total > 0 ? (now - Task.start) / 1000 : 0;
            diag.setText(String.format(Locale.US, "Fronta: oblasti %d · terén %d · budovy %d · nedostupné: dlaždice %d, terén %d, budovy %d%s%s%s",
                    pre, dp, op, tiles.failedCount(), dem != null ? dem.failedCount() : 0, osm != null ? osm.failedCount() : 0,
                    el > 0 ? String.format(Locale.US, " · úkol běží %s, staženo %s", dur(el), mb(bytes - Task.bytes0)) : "",
                    tiles.offline() ? " · režim bez internetu (30 s)" : "",
                    TileCache.lastNetError.length() > 0 ? "\nPoslední chyba sítě: " + TileCache.lastNetError : "")
                    + (osm != null && osm.lastError.length() > 0 ? "\nBudovy (Overpass): " + osm.lastError : ""));
        }
    }

    static String dur(long s) {
        if (s >= 3600) return String.format(Locale.US, "%d h %02d min", s / 3600, s / 60 % 60);
        if (s >= 60) return String.format(Locale.US, "%d min %02d s", s / 60, s % 60);
        return s + " s";
    }

    /** Ukazatel postupu (bez clipPath kvuli starym Androidum). */
    static final class ProgBar extends View {
        private float v;
        private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        ProgBar(Context c) { super(c); }
        void set(float x) { v = Math.max(0, Math.min(1, x)); invalidate(); }
        @Override protected void onDraw(Canvas c) {
            float W = getWidth(), H = getHeight(), r = H / 2;
            p.setColor(0xFF1E2A35); c.drawRoundRect(new RectF(0, 0, W, H), r, r, p);
            if (v > 0) { p.setColor(0xFF4FC3F7); c.drawRoundRect(new RectF(0, 0, Math.max(H, W * v), H), r, r, p); }
        }
    }

    // ------------------------------------------------------------ grafy

    /** Vodorovny skladany pruh: druhy dat a volne misto. */
    static final class Bar extends View {
        final List<Cat> cs; final long free; final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG); final float d;
        Bar(Context c, List<Cat> cs, long free) { super(c); this.cs = cs; this.free = free; d = c.getResources().getDisplayMetrics().density; }
        @Override protected void onDraw(Canvas c) {
            float W = getWidth(), H = getHeight(), r = H / 2;
            long tot = Math.max(1, free > 0 ? free : 0);
            for (Cat k : cs) tot += k.bytes;
            RectF all = new RectF(0, 0, W, H);
            p.setColor(0xFF1E2A35); c.drawRoundRect(all, r, r, p);
            float x = 0;                                               // bez clipPath (HW akcelerace na Androidu 3–4.2 ho neumi)
            int first = 0, lastCol = 0;
            for (Cat k : cs) {
                if (k.bytes <= 0) continue;
                float w = Math.max(2, W * k.bytes / tot);
                float a = Math.max(x, r), b = Math.min(x + w, W - r);
                if (first == 0) { first = k.color; p.setColor(k.color); c.drawCircle(r, r, r, p); }
                p.setColor(k.color); if (b > a) c.drawRect(a, 0, b, H, p);
                if (x + w >= W - r) { p.setColor(k.color); c.drawCircle(W - r, r, r, p); }
                p.setColor(0x55000000); if (x + w > r && x + w < W - r) c.drawRect(x + w - 1, 0, x + w, H, p);
                x += w; lastCol = k.color;
            }
            p.setColor(Ui.DIM); p.setTextSize(11 * d); p.setTypeface(Typeface.DEFAULT_BOLD);
            if (free > 0 && W - x > 90 * d) c.drawText("volno", W - p.measureText("volno") - 10 * d, H / 2 + 4 * d, p);
        }
    }

    /** Pocet dlazdic po urovnich priblizeni (sloupce). */
    static final class Zooms extends View {
        final Cat k; final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG); final float d;
        Zooms(Context c, Cat k) { super(c); this.k = k; d = c.getResources().getDisplayMetrics().density; }
        @Override protected void onDraw(Canvas c) {
            int z0 = 23, z1 = 0;
            long mx = 1;
            for (int z = 0; z < 24; z++) if (k.perZoom[z] > 0) { z0 = Math.min(z0, z); z1 = Math.max(z1, z); mx = Math.max(mx, k.perZoom[z]); }
            if (z1 < z0) return;
            float W = getWidth(), H = getHeight() - 16 * d, n = z1 - z0 + 1, bw = Math.min(28 * d, W / n - 4 * d);
            p.setTextSize(9.5f * d);
            for (int z = z0; z <= z1; z++) {
                float x = (z - z0) * (bw + 4 * d), hgt = (float) (Math.log(1 + k.perZoom[z]) / Math.log(1 + mx)) * (H - 4 * d);
                p.setColor(k.color & 0xCCFFFFFF); c.drawRoundRect(new RectF(x, H - hgt, x + bw, H), 3 * d, 3 * d, p);
                p.setColor(Ui.FAINT); String s = "z" + z; c.drawText(s, x + bw / 2 - p.measureText(s) / 2, H + 12 * d, p);
            }
        }
    }
}
