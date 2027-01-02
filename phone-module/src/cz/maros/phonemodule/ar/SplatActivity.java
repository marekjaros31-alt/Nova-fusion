package cz.maros.phonemodule.ar;

import android.app.Activity;
import android.app.ActivityManager;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.opengl.GLES30;
import android.opengl.GLSurfaceView;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.text.InputType;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;
import java.io.BufferedInputStream;
import java.io.DataInputStream;
import java.io.EOFException;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.IntBuffer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Locale;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * Prohlížeč 3D gaussian splatů (OpenGL ES 3): .splat (antimatter15) a .ply (INRIA 3DGS – Scaniverse, Brush, LichtFeld, Postshot).
 * Vykreslení jako antimatter15/splat: střed a 3D kovariance každého splatu v textuře RGBA32UI (2 texely), jeden instanční
 * čtverec na splat, 2D elipsa z projekce kovariance ve vertex shaderu, řazení zepředu dozadu (counting sort 16 bit) ve vlákně
 * na pozadí, skládání „pod“ (ONE_MINUS_DST_ALPHA). Pohledy: obíhání prstem, nebo let dronem (dvě páčky, FPV).
 * Ukázky se stahují do MAROS/splat: INRIA 3DGS scény (cakewalk/splat-data na Hugging Face) a skeny 3ds-scan.de (CC BY-SA 4.0).
 */
public class SplatActivity extends Activity implements GLSurfaceView.Renderer {
    static final String CW = "https://huggingface.co/cakewalk/splat-data/resolve/main/", NV = "http://developer.download.nvidia.com/ProGraphics/nvpro-samples/";
    /** Kvalitní scény: INRIA 3DGS (Mip-NeRF 360, Tanks and Temples) z ukázek prohlížeče antimatter15, a skeny 3ds-scan.de (CC BY-SA 4.0). */
    static final String DB = "https://huggingface.co/datasets/dylanebert/3dgs/resolve/main/";
    static final String SP = "https://sparkjs.dev/assets/splats/";
    static final String[][] SAMPLES = {
            { "★ Cesium ion – splatový tileset s LOD (3D Tiles, potřeba token)…", "tiles:ion", "tiles:ion" },
            { "★ Zasněžená ulice – SPZ (Spark / World Labs)", SP + "snow-street.spz", "snow-street.spz" },
            { "★ Údolí – krajina, SPZ", SP + "valley.spz", "valley.spz" },
            { "Malovaná ložnice – celý pokoj, SPZ (World Labs Marble)", "https://storage.googleapis.com/forge-dev-public/painted_bedroom.spz", "painted_bedroom.spz" },
            { "Šedá ložnice – celý pokoj, SPZ (World Labs Marble)", "https://storage.googleapis.com/forge-dev-public/marble-scenes/greyscale-room.spz", "greyscale-room.spz" },
            { "Kovárna – interiér, SPZ", SP + "forge.spz", "forge.spz" },
            { "Krb – interiér, SPZ", SP + "fireplace.spz", "fireplace.spz" },
            { "Iglú v dálce – SPZ", SP + "distant-igloo.spz", "distant-igloo.spz" },
            { "★ Kuchyň s Lego buldozerem – barevná, plná kvalita (59 MB)", "https://huggingface.co/ernestchu/splat-data/resolve/main/kitchen.splat", "kitchen.splat" },
            { "★ Sponza – atrium paláce, model Crytek (glTF s texturami, ~60 MB)", "https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/main/Models/Sponza/glTF/Sponza.gltf", "sponza.zip" },
            { "Bonsaj na stole – barevný interiér", DB + "bonsai/bonsai-7k.splat", "bonsai-7k.splat" },
            { "Pult s ovocem a hrnky", DB + "counter/counter-7k.splat", "counter-7k.splat" },
            { "Herna s hračkami", DB + "playroom/playroom-7k.splat", "playroom-7k.splat" },
            { "Květiny na louce", DB + "flowers/flowers-7k.splat", "flowers-7k.splat" },
            { "★ MAROS FPV park – závodní okruh 8 bran, bando, budovy (vestavěná mapa, bez stahování)", "builtin:park", "builtin:park" },
            { "Herní mapa three.js – collision-world (MIT, 92 kB)", "https://threejs.org/examples/models/gltf/collision-world.glb", "collision-world.glb" },
            { "Vlak – nádraží venku (33 MB)", CW + "train.splat", "train.splat" },
            { "Náklaďák na ulici (81 MB)", CW + "truck.splat", "truck.splat" },
            { "Pokoj (51 MB)", CW + "room.splat", "room.splat" },
            { "Zahrada se stolem (187 MB)", CW + "garden.splat", "garden.splat" },
            { "Kolo v parku (196 MB)", CW + "bicycle.splat", "bicycle.splat" },
            { "Pařez v lese (159 MB)", CW + "stump.splat", "stump.splat" },
            { "Strom na kopci (121 MB)", CW + "treehill.splat", "treehill.splat" },
            { "Fontána na náměstí, Francie – 3ds-scan.de, CC BY-SA 4.0 (ZIP)", NV + "fountain_place.zip", "fountain_place.zip" },
            { "Fontána Sindelfingen – 3ds-scan.de, CC BY-SA 4.0 (ZIP)", NV + "fountain_sindelfingen.zip", "fountain_sindelfingen.zip" },
            { "Plyšák – malý test (9 MB)", CW + "plush.splat", "plush.splat" },
            { "Motýl – malý test SPZ (Niantic formát)", SP + "butterfly.spz", "butterfly.spz" },
            { "Hlava robota – SPZ", SP + "robot-head.spz", "robot-head.spz" },
    };

    private GLSurfaceView gl;
    private final Handler h = new Handler();
    private TextView status;
    private Button viewBtn;
    private float d;
    private SharedPreferences prefs;
    private volatile String state = "Otevři ukázku nebo vlastní soubor (Otevřít ▾)";

    // ---- data scény (po načtení neměnná)
    private volatile Scene scene, pending;
    static final class Scene {
        String name; int n; float[] pos; IntBuffer tex; int texH;
        float cx, cy, cz, radius;
        float vox; LongSet solid; float[] sample;
        byte[] alpha; float[] size; volatile boolean[] keep; volatile int kept;   // čištění: průhlednost, velikost, které splaty kreslit
        MeshMap mesh; boolean metric;                                       // síťová mapa (herní mapa, GLB, vestavěný FPV park) – v metrech, z nahoru                         // kolize: obsazené kostky (jednotky souboru), vzorek poloh
    }

    /** Množina long bez boxingu (otevřené adresování). */
    static final class LongSet {
        long[] k; int n;
        LongSet(int cap) { int c = 1; while (c < cap * 2) c <<= 1; k = new long[c]; Arrays.fill(k, Long.MIN_VALUE); }
        int slot(long x) { long h = x * 0x9E3779B97F4A7C15L; return (int) (h >>> 40) & (k.length - 1); }
        boolean add(long x) { int i = slot(x); while (k[i] != Long.MIN_VALUE) { if (k[i] == x) return false; i = (i + 1) & (k.length - 1); } k[i] = x; n++; return true; }
        boolean has(long x) { int i = slot(x); while (k[i] != Long.MIN_VALUE) { if (k[i] == x) return true; i = (i + 1) & (k.length - 1); } return false; }
    }
    static long key(int x, int y, int z) { return ((long) (x + 1048576) << 42) | ((long) (y + 1048576) << 21) | (long) (z + 1048576); }

    /** Obsazené kostky z neprůhledných menších splatů (≥ 2 splaty v kostce = pevná plocha, ne létající šum). */
    static void buildSolid(Scene s, float[] alpha, float[] size) {
        s.vox = s.radius / 75f;
        LongSet once = new LongSet(Math.max(1024, s.n)), two = new LongSet(Math.max(1024, s.n / 2));
        for (int i = 0; i < s.n; i++) {
            if (alpha[i] < 0.55f || size[i] > s.vox * 3) continue;
            long kk = key((int) Math.floor(s.pos[3 * i] / s.vox), (int) Math.floor(s.pos[3 * i + 1] / s.vox), (int) Math.floor(s.pos[3 * i + 2] / s.vox));
            if (!once.add(kk)) two.add(kk);
        }
        s.solid = two;
    }

    // ---- kamera: orientace „nahoru“ v souřadnicích souboru, obíhání / let
    private int upMode;                                                  // 0 = −Y (COLMAP), 1 = +Y, 2 = +Z, 3 = −Z
    static final String[] UP_NAME = { "−Y nahoru (COLMAP, výchozí)", "+Y nahoru", "+Z nahoru", "−Z nahoru" };
    private volatile boolean fly;
    private volatile float yaw = 30, pitch = 20, dist = 5, tx, ty, tz;       // obíhání
    private volatile float ex, ey, ez, fYaw, fPitch;                      // let: poloha a natočení
    private final float[] stickL = new float[2], stickR = new float[2];   // −1..1
    private long lastFrameNs;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON | WindowManager.LayoutParams.FLAG_FULLSCREEN);
        d = getResources().getDisplayMetrics().density;
        prefs = getSharedPreferences("splat", MODE_PRIVATE);
        FrameLayout root = new FrameLayout(this);
        gl = new GLSurfaceView(this);
        gl.setEGLContextClientVersion(3);
        gl.setEGLConfigChooser(8, 8, 8, 8, 16, 0);
        gl.setPreserveEGLContextOnPause(true);
        gl.setRenderer(this);
        gl.setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
        root.addView(gl);
        sticks = new Sticks(this); sticks.setVisibility(View.GONE);
        root.addView(sticks, new FrameLayout.LayoutParams(-1, -1));
        LinearLayout bar = new LinearLayout(this); bar.setOrientation(LinearLayout.HORIZONTAL); bar.setBackgroundColor(0x99000000);
        btn(bar, "Zpět", 0xFF263340, new Runnable() { public void run() { finish(); } });
        btn(bar, "Otevřít ▾", 0xFF00897B, new Runnable() { public void run() { openMenu(); } });
        viewBtn = btn(bar, "Obíhání ▾", 0xFF1565C0, new Runnable() { public void run() { viewMenu(); } });
        btn(bar, "Nahoru ▾", 0xFF6D4C41, new Runnable() { public void run() { upMenu(); } });
        btn(bar, "Vyčistit ▾", 0xFF455A64, new Runnable() { public void run() { cleanMenu(); } });
        root.addView(bar, new FrameLayout.LayoutParams(-1, (int) (48 * d), Gravity.TOP));
        status = new TextView(this); status.setTextColor(Color.WHITE); status.setTextSize(12); status.setBackgroundColor(0x88000000); status.setPadding((int) (8 * d), (int) (4 * d), (int) (8 * d), (int) (4 * d));
        root.addView(status, new FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM));
        setContentView(root);
        initTouch();
        sorter = new Thread(new Runnable() { public void run() { sortLoop(); } }, "splat-sort"); sorter.start();
        h.post(tick);
        String f = getIntent().getStringExtra("file"); if (f != null) load(new File(f));
        else if (!prefs.getBoolean("seen", false)) { prefs.edit().putBoolean("seen", true).apply(); h.postDelayed(new Runnable() { public void run() { samplesDialog(); } }, 400); }
    }

    /** Podpora: Android 4.3+ a OpenGL ES 3. */
    public static boolean supported(Context c) {
        if (android.os.Build.VERSION.SDK_INT < 18) return false;
        try { return ((ActivityManager) c.getSystemService(ACTIVITY_SERVICE)).getDeviceConfigurationInfo().reqGlEsVersion >= 0x30000; } catch (Throwable e) { return false; }
    }

    private Button btn(LinearLayout bar, String t, int col, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, -1, 1); lp.leftMargin = (int) (2 * d); bar.addView(b, lp); return b;
    }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }

    private final Runnable tick = new Runnable() { public void run() {
        if (!alive) return;
        Scene s = scene;
        status.setText(s == null ? state : String.format(Locale.US, "%s · %,d %s%s · %s · %s", s.name, s.n, s.mesh != null ? "trojúhelníků" : "splatů", s.keep != null && s.kept < s.n ? String.format(Locale.US, " (kreslí se %,d)", s.kept) : "",
                fly ? "LET: levá páčka = výška + otáčení, pravá = dopředu + do stran" : "1 prst otáčí, 2 prsty přiblíží a posunou, dvojklik = celá scéna", state));
        h.postDelayed(this, 500);
    } };

    @Override protected void onResume() { super.onResume(); gl.onResume(); }
    @Override protected void onPause() { gl.onPause(); super.onPause(); }
    private volatile boolean alive = true; private Thread sorter;
    @Override protected void onDestroy() { alive = false; h.removeCallbacks(tick); if (sorter != null) sorter.interrupt(); super.onDestroy(); }

    // ------------------------------------------------------------ nabídky
    static File dir() { File f = new File(Environment.getExternalStorageDirectory(), "MAROS/splat"); f.mkdirs(); return f; }

    private void openMenu() {
        String[] it = { "Mapy a ukázky (SPZ scény, FPV park, Sponza…)…", "Cesium / 3D Tiles – splatový tileset (ion asset nebo tileset.json)…", "Sketchfab – HLEDAT MAPY (města, herní mapy, tratě, vesnice…) nebo odkaz…",
                "Soubor z telefonu – .spz / .splat / .ply / .glb / .obj / .zip (MAROS/splat, Stažené)…", "Ze zadané adresy (.spz / .ply / .glb / tileset.json…)…" };
        new AlertDialog.Builder(this).setTitle("Otevřít").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) samplesDialog(); else if (w == 1) tilesDialog(); else if (w == 2) sketchfabSearch(); else if (w == 3) filesDialog(); else urlDialog();
        } }).show();
    }

    private void samplesDialog() {
        String[] it = new String[SAMPLES.length];
        for (int i = 0; i < it.length; i++) { File f = local(SAMPLES[i][2]); it[i] = SAMPLES[i][0] + (!SAMPLES[i][1].startsWith("builtin:") && f.isFile() ? "  ✓ staženo" : ""); }
        new AlertDialog.Builder(this).setTitle("Ukázky ke stažení (Wi-Fi doporučeno)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (SAMPLES[w][1].startsWith("builtin:")) { loadMesh(MeshMap.park(), "MAROS FPV park"); return; }
            if (SAMPLES[w][1].startsWith("tiles:")) { tilesDialog(); return; }
            File f = local(SAMPLES[w][2]);
            if (f.isFile()) load(f);
            else if (SAMPLES[w][1].endsWith(".gltf")) downloadGltf(SAMPLES[w][1], f);
            else download(SAMPLES[w][1], new File(dir(), SAMPLES[w][2]));
        } }).setNegativeButton("Zavřít", null).show();
    }

    /** Stažený soubor (ZIP se po stažení rozbalí na .ply se stejným jménem). */
    static File local(String name) {
        if (name.equals("sponza.zip")) return new File(dir(), name);           // síťová mapa zůstává jako ZIP
        return new File(dir(), name.endsWith(".zip") ? name.substring(0, name.length() - 4) + ".ply" : name);
    }

    /** Ze ZIPu vybere splat: největší .ply / .splat (u výstupu 3DGS má přednost point_cloud/iteration_30000), uloží ho vedle ZIPu. */
    static File unzip(File zip) throws Exception {
        String best = null; long bestSize = -1; int bestPrio = -1;
        java.util.zip.ZipFile z = new java.util.zip.ZipFile(zip);
        try {
            java.util.Enumeration<? extends java.util.zip.ZipEntry> en = z.entries();
            while (en.hasMoreElements()) {
                java.util.zip.ZipEntry e = en.nextElement(); String n = e.getName().toLowerCase(Locale.ROOT);
                if (e.isDirectory() || n.endsWith("input.ply") || !(n.endsWith(".ply") || n.endsWith(".splat") || n.endsWith(".spz"))) continue;
                int prio = n.contains("iteration_30000") ? 2 : n.contains("point_cloud") ? 1 : 0;
                if (prio > bestPrio || prio == bestPrio && e.getSize() > bestSize) { best = e.getName(); bestSize = e.getSize(); bestPrio = prio; }
            }
            if (best == null) throw new Exception("v ZIPu není žádný .ply ani .splat");
            String base = zip.getName(); if (base.toLowerCase(Locale.ROOT).endsWith(".zip")) base = base.substring(0, base.length() - 4);
            String bl = best.toLowerCase(Locale.ROOT);
            File out = new File(zip.getParentFile(), base + (bl.endsWith(".splat") ? ".splat" : bl.endsWith(".spz") ? ".spz" : ".ply"));
            InputStream in = z.getInputStream(z.getEntry(best)); OutputStream o = new FileOutputStream(out);
            byte[] buf = new byte[1 << 16]; int r; while ((r = in.read(buf)) > 0) o.write(buf, 0, r);
            o.close(); in.close();
            return out;
        } finally { z.close(); }
    }

    private void filesDialog() {
        final ArrayList<File> fs = new ArrayList<File>();
        for (File dd : new File[] { dir(), Environment.getExternalStoragePublicDirectory(Environment.DIRECTORY_DOWNLOADS) }) {
            File[] l = dd.listFiles(); if (l == null) continue; Arrays.sort(l);
            for (File f : l) { String n = f.getName().toLowerCase(Locale.ROOT); if (f.isFile() && (n.endsWith(".splat") || n.endsWith(".ply") || n.endsWith(".spz") || n.endsWith(".glb") || n.endsWith(".gltf") || n.endsWith(".obj") || n.endsWith(".zip") && dd != dir())) fs.add(f); }
        }
        if (fs.isEmpty()) { toast("V MAROS/splat ani ve Stažených není žádný .spz / .splat / .ply / .glb."); return; }
        String[] it = new String[fs.size()];
        for (int i = 0; i < it.length; i++) it[i] = fs.get(i).getName() + "  (" + fs.get(i).length() / (1 << 20) + " MB)";
        new AlertDialog.Builder(this).setTitle("Soubor splatu").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { load(fs.get(w)); } }).show();
    }

    private void urlDialog() {
        final EditText e = new EditText(this); e.setHint("https://…/scena.spz | .glb | tileset.json"); e.setInputType(InputType.TYPE_TEXT_VARIATION_URI);
        new AlertDialog.Builder(this).setTitle("Adresa splatu").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Stáhnout", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            String u = e.getText().toString().trim(); if (u.length() == 0) return;
            String n = u.substring(u.lastIndexOf('/') + 1); if (n.indexOf('?') > 0) n = n.substring(0, n.indexOf('?'));
            String nl = n.toLowerCase(Locale.ROOT); if (nl.equals("tileset.json") || nl.endsWith(".json")) { loadTiles(u, null, "3D Tiles " + u.replaceAll("^https?://([^/]+)/.*$", "$1")); return; }
            if (!nl.endsWith(".splat") && !nl.endsWith(".ply") && !nl.endsWith(".spz") && !nl.endsWith(".zip") && !nl.endsWith(".glb") && !nl.endsWith(".gltf") && !nl.endsWith(".obj")) n = n + ".splat";
            download(u, new File(dir(), n));
        } }).setNegativeButton("Zrušit", null).show();
    }

    // ------------------------------------------------------------ Sketchfab (Download API, osobní API token uživatele)
    static final String PALACE = "https://sketchfab.com/3d-models/palace-of-fine-arts-san-francisco-ca-a5e91dea48804b6c901d64483eb25b81";
    private void sketchfabDialog() {
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        TextView t = new TextView(this);
        t.setText("Odkaz na model na Sketchfabu (musí mít tlačítko Download). API token najdeš po přihlášení: sketchfab.com → Settings → Password & API → API Token. Token se uloží jen v tomto telefonu.");
        l.addView(t);
        final EditText url = new EditText(this); url.setHint("https://sketchfab.com/3d-models/…"); url.setText(prefs.getString("sf.last", PALACE)); url.setInputType(InputType.TYPE_TEXT_VARIATION_URI); l.addView(url);
        final EditText tok = new EditText(this); tok.setHint("API token"); tok.setText(prefs.getString("sf.token", "")); l.addView(tok);
        new AlertDialog.Builder(this).setTitle("Model ze Sketchfabu").setView(l).setPositiveButton("Stáhnout a letět", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            String u = url.getText().toString().trim(), k = tok.getText().toString().trim();
            prefs.edit().putString("sf.last", u).putString("sf.token", k).apply();
            java.util.regex.Matcher m = java.util.regex.Pattern.compile("([0-9a-f]{32})").matcher(u);
            if (!m.find()) { toast("V odkazu není ID modelu (32 znaků na konci adresy)"); return; }
            if (k.length() < 10) { toast("Chybí API token ze Sketchfabu (Settings → Password & API)"); return; }
            sketchfabDownload(m.group(1), k);
        } }).setNeutralButton("Palace of Fine Arts", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            String k = tok.getText().toString().trim(); prefs.edit().putString("sf.token", k).putString("sf.last", PALACE).apply();
            if (k.length() < 10) { toast("Nejdřív vlož API token ze Sketchfabu (Settings → Password & API)"); return; }
            sketchfabDownload("a5e91dea48804b6c901d64483eb25b81", k);
        } }).setNegativeButton("Zrušit", null).show();
    }
    /** Hledání ve veřejném katalogu Sketchfabu (bez přihlášení): jen stažitelné modely, řazené podle oblíbenosti. */
    static final String[][] SF_PRESETS = {
            { "Herní mapy (game map / level)", "game map level environment" }, { "Města (low poly i realistická)", "city" },
            { "Herní město (game ready city)", "game ready city" }, { "Vesnice a městečka", "village town" },
            { "Závodní a FPV tratě", "race track" }, { "Vojenská základna / letiště", "military base airfield" },
            { "Opuštěné budovy (bando)", "abandoned building" }, { "Ostrov / krajina", "island landscape" },
            { "Památky (fotogrammetrie)", "photogrammetry monument" } };
    private void sketchfabSearch() {
        String[] it = new String[SF_PRESETS.length + 2];
        for (int i = 0; i < SF_PRESETS.length; i++) it[i] = SF_PRESETS[i][0];
        it[SF_PRESETS.length] = "Vlastní hledání…"; it[SF_PRESETS.length + 1] = "Odkaz na model / API token…";
        new AlertDialog.Builder(this).setTitle("Sketchfab – stažitelné modely (CC licence)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w < SF_PRESETS.length) sfQuery(SF_PRESETS[w][1]);
            else if (w == SF_PRESETS.length) {
                final EditText e = new EditText(SplatActivity.this); e.setHint("např. tokyo street, desert map, harbor"); e.setText(prefs.getString("sf.q", ""));
                new AlertDialog.Builder(SplatActivity.this).setTitle("Hledat na Sketchfabu").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Hledat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int k) {
                    String q = e.getText().toString().trim(); if (q.length() == 0) return; prefs.edit().putString("sf.q", q).apply(); sfQuery(q);
                } }).setNegativeButton("Zrušit", null).show();
            } else sketchfabDialog();
        } }).show();
    }
    private void sfQuery(final String q) {
        state = "Sketchfab: hledám „" + q + "“…";
        new Thread(new Runnable() { public void run() {
            String err = null; final ArrayList<String[]> res = new ArrayList<String[]>();
            try {
                String u = "https://api.sketchfab.com/v3/search?type=models&downloadable=true&count=24&sort_by=-likeCount&max_face_count=1500000&q=" + java.net.URLEncoder.encode(q, "UTF-8");
                org.json.JSONObject j = new org.json.JSONObject(new String(fetch(u), "UTF-8"));
                org.json.JSONArray a = j.optJSONArray("results");
                for (int i = 0; a != null && i < a.length(); i++) {
                    org.json.JSONObject m = a.optJSONObject(i); if (m == null) continue;
                    int faces = m.optInt("faceCount", 0); if (faces > 1500000) continue;
                    org.json.JSONObject us = m.optJSONObject("user"), li = m.optJSONObject("license");
                    String author = us != null ? us.optString("displayName", us.optString("username", "")) : "", lic = li != null ? li.optString("label", "") : m.optString("license", "");
                    res.add(new String[] { m.optString("uid"), m.optString("name"), author, lic, String.valueOf(faces) });
                }
            } catch (Throwable t) { err = t.getMessage() != null ? t.getMessage() : t.toString(); }
            final String e2 = err;
            h.post(new Runnable() { public void run() {
                state = "";
                if (e2 != null) { toast("Sketchfab: " + e2); return; }
                if (res.isEmpty()) { toast("Nic stažitelného nenalezeno – zkus jiná slova (anglicky)"); return; }
                String[] it = new String[res.size()];
                for (int i = 0; i < it.length; i++) { String[] r = res.get(i); int f = Integer.parseInt(r[4]);
                    it[i] = r[1] + "\n" + r[2] + " · " + (f >= 1000 ? (f / 1000) + " tis." : String.valueOf(f)) + " trojúhelníků · " + r[3]; }
                new AlertDialog.Builder(SplatActivity.this).setTitle("„" + q + "“ – vyber model").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                    String[] r = res.get(w); String k = prefs.getString("sf.token", "");
                    prefs.edit().putString("sf.last", "https://sketchfab.com/3d-models/" + r[0]).apply();
                    toast("„" + r[1] + "“ – autor " + r[2] + " (" + r[3] + ")");
                    if (k.length() < 10) { toast("Pro stažení vlož jednou API token ze Sketchfabu (Settings → Password & API)"); sketchfabDialog(); return; }
                    sketchfabDownload(r[0], k);
                } }).setNegativeButton("Zpět", null).show();
            } });
        } }).start();
    }
    private void sketchfabDownload(final String uid, final String token) {
        final File glb = new File(dir(), "sketchfab_" + uid + ".glb"), zip = new File(dir(), "sketchfab_" + uid + ".zip");
        if (glb.isFile()) { load(glb); return; } if (zip.isFile()) { load(zip); return; }
        state = "Sketchfab: zjišťuji odkaz ke stažení…";
        new Thread(new Runnable() { public void run() {
            String err = null, link = null; boolean isGlb = false;
            try {
                HttpURLConnection c = (HttpURLConnection) new URL("https://api.sketchfab.com/v3/models/" + uid + "/download").openConnection();
                c.setRequestProperty("Authorization", "Token " + token); c.setConnectTimeout(15000); c.setReadTimeout(30000);
                int code = c.getResponseCode();
                if (code == 401) throw new Exception("neplatný API token");
                if (code == 403) throw new Exception("model nejde stáhnout (autor nepovolil stažení)");
                if (code != 200) throw new Exception("HTTP " + code);
                InputStream in = c.getInputStream(); java.io.ByteArrayOutputStream o = new java.io.ByteArrayOutputStream(); byte[] b = new byte[8192]; int r;
                while ((r = in.read(b)) > 0) o.write(b, 0, r); in.close();
                org.json.JSONObject j = new org.json.JSONObject(o.toString("UTF-8"));
                org.json.JSONObject g = j.optJSONObject("glb");
                if (g != null && g.optString("url", "").length() > 0) { link = g.getString("url"); isGlb = true; }
                else if (j.optJSONObject("gltf") != null) link = j.getJSONObject("gltf").getString("url");
                if (link == null) throw new Exception("Sketchfab nenabízí GLB ani glTF");
            } catch (Throwable t) { err = t.getMessage() != null ? t.getMessage() : t.toString(); }
            final String e2 = err, l2 = link; final File out = isGlb ? glb : zip;
            h.post(new Runnable() { public void run() {
                if (e2 != null) { state = ""; toast("Sketchfab: " + e2); return; }
                download(l2, out);                                              // stáhne a otevře jako mapu (GLB / ZIP s glTF)
            } });
        } }).start();
    }

    private void viewMenu() {
        String[] it = { (!fly ? "✓ " : "") + "Obíhání kolem scény", (fly && !acro ? "✓ " : "") + "Let – jednoduchý (kamera na páčkách)",
                (acro ? "✓ " : "") + "FREESTYLE DRON – akro (fyzika, režim 2: levá = plyn + bočení, pravá = klopení + klonění)",
                "Měřítko scény pro dron… (" + SCALE_NAME[scaleIdx()] + ")", "Celá scéna (vycentrovat)" };
        new AlertDialog.Builder(this).setTitle("Pohled").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) setFly(false); else if (w == 1) { acro = false; setFly(true); } else if (w == 2) startAcro(); else if (w == 3) scaleMenu(); else { setFly(false); fit(); }
        } }).show();
    }
    // ------------------------------------------------------------ freestyle dron (akro)
    static final float[] SCALES = { 10, 30, 100, 300 };                   // poloměr scény [m]
    static final String[] SCALE_NAME = { "malá – 10 m", "dům / náměstí – 30 m", "areál – 100 m", "město – 300 m" };
    private volatile boolean acro;
    private final float[] dp = new float[3], dv = new float[3], bx = new float[3], by = new float[3], bz = new float[3];
    private float thr, flightT, bestSpeed, crashT, groundH; private int crashes; private boolean armed;
    static final float G = 9.81f, TWR = 5f, KD = 0.045f, CAM_TILT = 25f, RATE_C = 200f, RATE_MAX = 670f;
    private int scaleIdx() { Scene s = scene; return s == null ? 1 : prefs.getInt("scale." + s.name, 1); }
    private float mPerUnit() { Scene s = scene; return s == null ? 1 : s.metric ? 1 : SCALES[scaleIdx()] / s.radius; }
    private void scaleMenu() {
        final Scene s = scene; if (s == null) return;
        new AlertDialog.Builder(this).setTitle("Jak velká je scéna (poloměr)").setSingleChoiceItems(SCALE_NAME, scaleIdx(), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            prefs.edit().putInt("scale." + s.name, w).apply(); dd.dismiss(); if (acro) respawn();
        } }).show();
    }
    private void startAcro() {
        if (scene == null) { toast("Nejdřív otevři scénu"); return; }
        acro = true; setFly(true); respawn();
        toast("Freestyle: levá páčka nahoru = plyn (drží polohu), do stran = bočení; pravá = klopení a klonění. Rychlý náraz = havárie.");
    }
    /** Start: nad středem scény, nad nejvyšší pevnou kostkou v okolí, vodorovně, plyn 0. */
    private void respawn() {
        Scene s = scene; if (s == null) return;
        float[][] B = basis(); float[] u = B[2];
        float[] hs = new float[s.sample.length / 3];
        for (int i = 0; i < hs.length; i++) hs[i] = s.sample[3 * i] * u[0] + s.sample[3 * i + 1] * u[1] + s.sample[3 * i + 2] * u[2];
        Arrays.sort(hs); groundH = hs[(int) (hs.length * 0.02f)];
        float cH = s.cx * u[0] + s.cy * u[1] + s.cz * u[2];
        float lift = groundH - cH + 2f / mPerUnit();
        dp[0] = s.cx + u[0] * lift; dp[1] = s.cy + u[1] * lift; dp[2] = s.cz + u[2] * lift;
        for (int k = 0; k < 400 && hit(s, dp); k++) for (int a = 0; a < 3; a++) dp[a] += u[a] * s.vox;   // ven z geometrie
        if (s.mesh != null && s.mesh.hasSpawn) {                             // FPV park: za první bránou, čelem k ní
            dp[0] = s.mesh.spawnX; dp[1] = s.mesh.spawnY; dp[2] = s.mesh.spawnZ; groundH = 0;
            double a = Math.toRadians(s.mesh.spawnYaw); fYaw = 0;
            float[] f0 = { (float) Math.cos(a), (float) Math.sin(a), 0 };
            System.arraycopy(u, 0, by, 0, 3); System.arraycopy(f0, 0, bz, 0, 3);
            float[] r0 = cross(bz, by); norm(r0); System.arraycopy(r0, 0, bx, 0, 3);
            dv[0] = dv[1] = dv[2] = 0; thr = 0; stickL[1] = 1; flightT = 0; crashT = 0; armed = true; nextGate = 0; lapStart = -1;
            return;
        }
        float[] f = dirFrom(fYaw, 0);
        System.arraycopy(u, 0, by, 0, 3); System.arraycopy(f, 0, bz, 0, 3);
        float[] r = cross(bz, by); norm(r); System.arraycopy(r, 0, bx, 0, 3);
        dv[0] = dv[1] = dv[2] = 0; thr = 0; stickL[1] = 1; flightT = 0; crashT = 0; armed = true;
    }
    private boolean hit(Scene s, float[] p) {
        if (s.solid == null) return false;
        return s.solid.has(key((int) Math.floor(p[0] / s.vox), (int) Math.floor(p[1] / s.vox), (int) Math.floor(p[2] / s.vox)));
    }
    static float rate(float x) { float a = Math.abs(x); return Math.signum(x) * (RATE_C * a + (RATE_MAX - RATE_C) * a * a * a); }   // °/s, jako Betaflight „actual“
    static void rot(float[] a, float[] b, float ang) {                     // a, b → otočení v rovině (a, b): a k −b
        float c = (float) Math.cos(ang), sn = (float) Math.sin(ang);
        for (int i = 0; i < 3; i++) { float x = a[i] * c - b[i] * sn, y = b[i] * c + a[i] * sn; a[i] = x; b[i] = y; }
    }
    private void stepAcro(float dt, Scene s) {
        if (crashT > 0) { crashT -= dt; if (crashT <= 0) respawn(); return; }
        thr = Math.max(0, Math.min(1, (1 - stickL[1]) / 2));
        float k = mPerUnit(); float[] u = basis()[2];
        int steps = Math.max(1, (int) (dt / 0.005f)); float h = dt / steps;
        for (int st = 0; st < steps; st++) {
            // rotace v těle: klopení (pravá svisle), klonění (pravá vodorovně), bočení (levá vodorovně)
            float pitchDn = (float) Math.toRadians(rate(-stickR[1])) * h, rollR = (float) Math.toRadians(rate(stickR[0])) * h, yawR = (float) Math.toRadians(rate(stickL[0]) * 0.7f) * h;
            rot(bz, by, pitchDn);                    // dopředu k dolů
            rot(bx, by, rollR);                      // pravé rameno dolů
            float[] nb = bx.clone(); for (int i = 0; i < 3; i++) nb[i] = -nb[i];
            rot(bz, nb, yawR); for (int i = 0; i < 3; i++) bx[i] = -nb[i];   // dopředu k vpravo
            norm(bz); float[] r = cross(bz, by); norm(r); System.arraycopy(r, 0, bx, 0, 3); float[] up2 = cross(bx, bz); norm(up2); System.arraycopy(up2, 0, by, 0, 3);
            // síly [m/s²]: tah podél osy těla, tíže, odpor vzduchu
            float tA = TWR * G * (float) Math.pow(thr, 1.3);
            float vm = (float) Math.sqrt(dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2]);
            float[] np = new float[3];
            for (int i = 0; i < 3; i++) {
                float acc = by[i] * tA - u[i] * G - dv[i] * (KD * vm + 0.08f);
                dv[i] += acc * h; np[i] = dp[i] + dv[i] * h / k;
            }
            float hgt = np[0] * u[0] + np[1] * u[1] + np[2] * u[2];
            boolean ground = hgt < groundH;
            if (ground || hit(s, np)) {
                if (vm > 7f) { crashes++; crashT = 1.2f; lapStart = -1; nextGate = 0; state = "HAVÁRIE " + Math.round(vm * 3.6f) + " km/h"; return; }
                for (int i = 0; i < 3; i++) dv[i] *= -0.25f;                 // pomalý dotek: odraz
                if (ground) { float vu = dv[0] * u[0] + dv[1] * u[1] + dv[2] * u[2]; if (vu < 0) for (int i = 0; i < 3; i++) dv[i] -= u[i] * vu; }
                continue;
            }
            if (s.mesh != null && s.mesh.ng > 0) checkGate(s.mesh, dp, np);
            System.arraycopy(np, 0, dp, 0, 3);
        }
        if (thr > 0.05f) flightT += dt;
        raceT += dt;
        float vkm = (float) Math.sqrt(dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2]) * 3.6f; if (vkm > bestSpeed) bestSpeed = vkm;
        state = "";
    }
    // závod: brány po pořadí, čas kola
    private int nextGate, laps; private float lapStart = -1, lastLap, bestLap; private float raceT;
    private void checkGate(MeshMap m, float[] p0, float[] p1) {
        int o = nextGate * 8; float cx = m.gates[o], cy = m.gates[o + 1], cz = m.gates[o + 2], nx = m.gates[o + 3], ny = m.gates[o + 4], w = m.gates[o + 5], hh = m.gates[o + 6];
        float d0 = (p0[0] - cx) * nx + (p0[1] - cy) * ny, d1 = (p1[0] - cx) * nx + (p1[1] - cy) * ny;
        if (!(d0 < 0 && d1 >= 0)) return;
        float lat = -(p1[0] - cx) * ny + (p1[1] - cy) * nx, vert = p1[2] - cz;
        if (Math.abs(lat) > w || Math.abs(vert) > hh) return;
        if (nextGate == 0) {
            if (lapStart >= 0) { lastLap = raceT - lapStart; laps++; if (bestLap == 0 || lastLap < bestLap) bestLap = lastLap; }
            lapStart = raceT;
        }
        nextGate = (nextGate + 1) % m.ng;
    }

    /** OSD pro overlay: plyn, rychlost, výška, čas, havárie. */
    String osd() {
        Scene s = scene; if (s == null || !acro) return null;
        float[] u = basis()[2]; float hm = ((dp[0] * u[0] + dp[1] * u[1] + dp[2] * u[2]) - groundH) * mPerUnit();
        float v = (float) Math.sqrt(dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2]) * 3.6f;
        String race = "";
        if (s.mesh != null && s.mesh.ng > 0)
            race = String.format(Locale.US, "   BRÁNA %d/%d   KOLO %s   POSLEDNÍ %s   NEJLEPŠÍ %s", nextGate + 1, s.mesh.ng,
                    lapStart < 0 ? "–" : String.format(Locale.US, "%.1f s", raceT - lapStart), lastLap > 0 ? String.format(Locale.US, "%.1f s", lastLap) : "–", bestLap > 0 ? String.format(Locale.US, "%.1f s", bestLap) : "–");
        return String.format(Locale.US, "PLYN %3d %%   %3.0f km/h   VÝŠKA %4.1f m   ČAS %d:%02d   HAVÁRIE %d%s%s", Math.round(thr * 100), v, hm,
                (int) flightT / 60, (int) flightT % 60, crashes, race, crashT > 0 ? "   ✖ HAVÁRIE" : "");
    }

    private void setFly(boolean on) {
        if (!on) acro = false;
        if (on && !fly) {                                                    // let začíná tam, kde je kamera obíhání
            float[] e = orbitEye(); ex = e[0]; ey = e[1]; ez = e[2]; fYaw = yaw + 180; fPitch = -pitch;
        }
        fly = on; sticks.setVisibility(on ? View.VISIBLE : View.GONE);
        viewBtn.setText(on ? "Let ▾" : "Obíhání ▾");
    }
    static final String[] CLEAN_NAME = { "Vypnuto (vše, i mlha a obloha)", "Mírně – bez obřích skvrn a vzdáleného pozadí (výchozí)", "Silně – jen ostré části stavby", "Velmi silně – jen jádro scény" };
    /** Které splaty kreslit: bez příliš velkých (mlha, obloha), příliš průhledných a příliš vzdálených od středu. */
    static void applyClean(Scene s, int lvl) {
        float maxSize = lvl == 0 ? Float.MAX_VALUE : lvl == 1 ? s.radius * 0.25f : lvl == 2 ? s.radius * 0.08f : s.radius * 0.04f;
        float maxDist = lvl == 0 ? Float.MAX_VALUE : lvl == 1 ? s.radius * 5f : lvl == 2 ? s.radius * 2.5f : s.radius * 1.5f;
        int minA = lvl == 0 ? 0 : lvl == 1 ? 12 : lvl == 2 ? 50 : 90;
        boolean[] k = new boolean[s.n]; int c = 0; float md2 = maxDist * maxDist;
        for (int i = 0; i < s.n; i++) {
            float dx = s.pos[3 * i] - s.cx, dy = s.pos[3 * i + 1] - s.cy, dz = s.pos[3 * i + 2] - s.cz;
            boolean ok = s.size[i] <= maxSize && (s.alpha[i] & 255) >= minA && dx * dx + dy * dy + dz * dz <= md2;
            k[i] = ok; if (ok) c++;
        }
        s.keep = k; s.kept = c;
    }
    private void cleanMenu() {
        new AlertDialog.Builder(this).setTitle("Vyčistit scénu").setSingleChoiceItems(CLEAN_NAME, prefs.getInt("clean", 1), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            prefs.edit().putInt("clean", w).apply(); dd.dismiss();
            final Scene s = scene; final int lv = w;
            if (s != null) new Thread(new Runnable() { public void run() { applyClean(s, lv); synchronized (sortLock) { forceSort = true; } } }).start();
        } }).show();
    }

    private void upMenu() {
        new AlertDialog.Builder(this).setTitle("Která osa souboru je nahoru").setSingleChoiceItems(UP_NAME, upMode, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            upMode = w; Scene s = scene; if (s != null) prefs.edit().putInt("up." + s.name, w).apply(); dd.dismiss();
        } }).show();
    }

    // ------------------------------------------------------------ stažení a načtení
    private void download(final String url, final File to) {
        final AlertDialog wait = new AlertDialog.Builder(this).setTitle("Stahuji").setMessage(to.getName()).setCancelable(false).show();
        new Thread(new Runnable() { public void run() {
            String err = null; File part = new File(to.getPath() + ".part");
            try {
                HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
                c.setConnectTimeout(15000); c.setReadTimeout(60000); c.setInstanceFollowRedirects(true);
                int code = c.getResponseCode();
                for (int hop = 0; hop < 5 && (code == 301 || code == 302 || code == 303 || code == 307 || code == 308); hop++) {   // přesměrování i na jiný server (CDN)
                    String loc = c.getHeaderField("Location"); c.disconnect();
                    c = (HttpURLConnection) new URL(new URL(url), loc).openConnection(); c.setConnectTimeout(15000); c.setReadTimeout(60000); code = c.getResponseCode();
                }
                if (code != 200) throw new Exception("HTTP " + code);
                final long total = c.getContentLength();
                InputStream in = new BufferedInputStream(c.getInputStream(), 1 << 16); OutputStream out = new FileOutputStream(part);
                byte[] buf = new byte[1 << 16]; long got = 0, lastUi = 0; int r;
                while ((r = in.read(buf)) > 0) {
                    out.write(buf, 0, r); got += r;
                    if (System.currentTimeMillis() - lastUi > 300) { lastUi = System.currentTimeMillis(); final long g2 = got;
                        h.post(new Runnable() { public void run() { wait.setMessage(to.getName() + "\n" + (g2 >> 20) + (total > 0 ? " / " + (total >> 20) : "") + " MB"); } }); }
                }
                out.close(); in.close(); c.disconnect();
                if (!part.renameTo(to)) throw new Exception("nejde uložit do " + to.getParent());
            } catch (Throwable t) { err = t.getMessage() != null ? t.getMessage() : t.toString(); part.delete(); }
            final String e2 = err;
            h.post(new Runnable() { public void run() {
                try { wait.dismiss(); } catch (Throwable ignored) { }
                if (e2 != null) toast("Stažení selhalo: " + e2); else load(to);
            } });
        } }).start();
    }

    /** glTF s externími soubory: stáhne .gltf, buffery a textury (relativní adresy) a složí je do ZIPu, který umí načíst model. */
    private void downloadGltf(final String url, final File zipOut) {
        final AlertDialog wait = new AlertDialog.Builder(this).setTitle("Stahuji model").setMessage(zipOut.getName()).setCancelable(false).show();
        new Thread(new Runnable() { public void run() {
            String err = null; File part = new File(zipOut.getPath() + ".part");
            try {
                byte[] g = fetch(url);
                org.json.JSONObject j = new org.json.JSONObject(new String(g, "UTF-8"));
                ArrayList<String> uris = new ArrayList<String>();
                for (String key : new String[] { "buffers", "images" }) {
                    org.json.JSONArray a = j.optJSONArray(key); if (a == null) continue;
                    for (int i = 0; i < a.length(); i++) { String u = a.optJSONObject(i).optString("uri", ""); if (u.length() > 0 && !u.startsWith("data:") && !uris.contains(u)) uris.add(u); }
                }
                java.util.zip.ZipOutputStream z = new java.util.zip.ZipOutputStream(new FileOutputStream(part));
                String base = url.substring(0, url.lastIndexOf('/') + 1), name = url.substring(url.lastIndexOf('/') + 1);
                z.putNextEntry(new java.util.zip.ZipEntry(name)); z.write(g); z.closeEntry();
                for (int i = 0; i < uris.size(); i++) {
                    final String msg = zipOut.getName() + "\nsoubor " + (i + 1) + " / " + uris.size();
                    h.post(new Runnable() { public void run() { wait.setMessage(msg); } });
                    String u = uris.get(i);
                    byte[] b = fetch(base + u.replace(" ", "%20"));
                    z.putNextEntry(new java.util.zip.ZipEntry(java.net.URLDecoder.decode(u, "UTF-8"))); z.write(b); z.closeEntry();
                }
                z.close();
                if (!part.renameTo(zipOut)) throw new Exception("nejde uložit");
            } catch (Throwable t) { err = t.getMessage() != null ? t.getMessage() : t.toString(); part.delete(); }
            final String e2 = err;
            h.post(new Runnable() { public void run() { try { wait.dismiss(); } catch (Throwable ignored) { } if (e2 != null) toast("Stažení selhalo: " + e2); else load(zipOut); } });
        } }).start();
    }
    static byte[] fetch(String url) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection(); c.setConnectTimeout(15000); c.setReadTimeout(60000);
        if (c.getResponseCode() != 200) throw new Exception("HTTP " + c.getResponseCode() + " " + url.substring(url.lastIndexOf('/') + 1));
        InputStream in = c.getInputStream(); java.io.ByteArrayOutputStream o = new java.io.ByteArrayOutputStream(); byte[] b = new byte[1 << 16]; int r;
        while ((r = in.read(b)) > 0) o.write(b, 0, r); in.close(); c.disconnect(); return o.toByteArray();
    }

    private void load(final File f) {
        state = "načítám " + f.getName() + "…";
        new Thread(new Runnable() { public void run() {
            try {
                String fl = f.getName().toLowerCase(Locale.ROOT);
                if (fl.endsWith(".zip")) {                                     // ZIP: splat rozbalit; jinak herní mapa (GLB/OBJ uvnitř)
                    state = "rozbaluji " + f.getName() + "…";
                    File out = null; try { out = unzip(f); } catch (Exception noSplat) { out = null; }
                    if (out != null) { if (f.getParentFile().equals(dir())) f.delete(); final File o2 = out; h.post(new Runnable() { public void run() { load(o2); } }); return; }
                }
                long max = Math.max(200000, Math.min(1500000, Runtime.getRuntime().maxMemory() / 80));   // ~80 B/splat na haldě i v textuře
                if (fl.endsWith(".spz") || ((fl.endsWith(".glb") || fl.endsWith(".gltf")) && f.length() < (1L << 30) && SplatFormats.isSplatGltf(head(f)))) {
                    byte[] data = readAll(f);
                    SplatFormats.Raw raw = fl.endsWith(".spz") ? SplatFormats.readSpzFile(data, (int) max) : SplatFormats.readSplatGltf(data, null, null, (int) max);
                    data = null;
                    finishSplat(fromRaw(raw), f.getName(), fl.endsWith(".spz") ? 0 : 1, false); return;
                }
                if (fl.endsWith(".glb") || fl.endsWith(".obj") || fl.endsWith(".zip") || fl.endsWith(".gltf")) {
                    state = "načítám mapu " + f.getName() + "…";
                    byte[] data = readAll(f);
                    cz.maros.phonemodule.operator.PropModel pm = cz.maros.phonemodule.operator.PropModel.load(f.getName(), data, TEX, 1.0, true);
                    if (pm.tris() > 400000) pm = pm.simplify(400000);
                    MeshMap mm = new MeshMap(); mm.v = pm.v; mm.col = pm.col; mm.nt = pm.tris();
                    final MeshMap m2 = mm; final String nm = f.getName();
                    h.post(new Runnable() { public void run() { loadMesh(m2, nm); } }); return;
                }
                tmpA = new float[(int) max]; tmpS = new float[(int) max];
                Scene s = f.getName().toLowerCase(Locale.ROOT).endsWith(".ply") ? readPly(f, (int) max) : readSplat(f, (int) max);
                finishSplat(s, f.getName(), 0, false);
            } catch (Throwable t) {
                tmpA = null; tmpS = null;
                state = "nejde načíst: " + (t.getMessage() != null ? t.getMessage() : t.toString());
                final String m = state; h.post(new Runnable() { public void run() { toast(m); } });
            }
        } }).start();
    }

    /** Dokončení splatové scény (tmpA/tmpS naplněné při put): střed, kolize, čištění, předání do GL. */
    private void finishSplat(Scene s, String name, int upDefault, boolean metric) {
        s.name = name; s.metric = metric;
        center(s);
        buildSolid(s, tmpA, tmpS);
        s.alpha = new byte[s.n]; s.size = Arrays.copyOf(tmpS, s.n);
        for (int i = 0; i < s.n; i++) s.alpha[i] = (byte) Math.round(tmpA[i] * 255);
        tmpA = null; tmpS = null;
        applyClean(s, prefs.getInt("clean", 1));
        final Scene s2 = s; final int ud = upDefault;
        h.post(new Runnable() { public void run() {
            upMode = prefs.getInt("up." + s2.name, ud);
            pending = s2; state = "";
            setFly(false); fitScene(s2);
        } });
    }
    static Scene fromRaw(SplatFormats.Raw r) {
        Scene s = new Scene(); s.n = r.n; s.pos = new float[r.n * 3]; allocTex(s);
        tmpA = new float[r.n]; tmpS = new float[r.n];
        float[] sc = new float[3], q = new float[4];
        for (int i = 0; i < r.n; i++) {
            sc[0] = r.s[3 * i]; sc[1] = r.s[3 * i + 1]; sc[2] = r.s[3 * i + 2];
            q[0] = r.q[4 * i]; q[1] = r.q[4 * i + 1]; q[2] = r.q[4 * i + 2]; q[3] = r.q[4 * i + 3];
            put(s, i, r.p[3 * i], r.p[3 * i + 1], r.p[3 * i + 2], sc, q, r.c[i]);
        }
        return s;
    }
    static byte[] readAll(File f) throws Exception { byte[] d = new byte[(int) f.length()]; DataInputStream di = new DataInputStream(new FileInputStream(f)); di.readFully(d); di.close(); return d; }
    static byte[] head(File f) throws Exception {
        DataInputStream di = new DataInputStream(new FileInputStream(f));
        try { byte[] h = new byte[20]; di.readFully(h); int cl = ByteBuffer.wrap(h).order(ByteOrder.LITTLE_ENDIAN).getInt(12);
            if (h[0] != 'g' || h[1] != 'l') { byte[] d = new byte[(int) Math.min(f.length(), 1 << 20)]; System.arraycopy(h, 0, d, 0, 20); di.readFully(d, 20, d.length - 20); return d; }
            byte[] d = new byte[20 + Math.max(0, Math.min(cl, 8 << 20))]; System.arraycopy(h, 0, d, 0, 20); di.readFully(d, 20, d.length - 20); return d;
        } finally { di.close(); }
    }

    // ------------------------------------------------------------ Cesium ion / 3D Tiles se splaty
    private void tilesDialog() {
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        TextView t = new TextView(this);
        t.setText("Cesium ion: číslo assetu + tvůj přístupový token (zdarma: ion.cesium.com → Access Tokens). 4547222 = veřejný splatový tileset z návodu Cesia. Nebo vlož přímou adresu tileset.json (pak token nech prázdný, nebo ho použij jako Bearer).");
        l.addView(t);
        final EditText asset = new EditText(this); asset.setHint("ion asset ID nebo https://…/tileset.json"); asset.setText(prefs.getString("ion.asset", "4547222")); l.addView(asset);
        final EditText tok = new EditText(this); tok.setHint("Cesium ion access token"); tok.setText(prefs.getString("ion.token", "")); l.addView(tok);
        new AlertDialog.Builder(this).setTitle("3D Tiles – gaussian splaty").setView(l).setPositiveButton("Načíst", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            final String a = asset.getText().toString().trim(), k = tok.getText().toString().trim();
            prefs.edit().putString("ion.asset", a).putString("ion.token", k).apply();
            if (a.startsWith("http")) { loadTiles(a, k, "3D Tiles " + a.replaceAll("^https?://([^/]+)/.*$", "$1")); return; }
            if (!a.matches("\\d+")) { toast("Zadej číslo assetu nebo adresu tileset.json"); return; }
            if (k.length() < 20) { toast("Chybí Cesium ion token (ion.cesium.com → Access Tokens)"); return; }
            state = "Cesium ion: asset " + a + "…";
            new Thread(new Runnable() { public void run() {
                try { final String[] ep = SplatFormats.ionEndpoint(Integer.parseInt(a), k);
                    h.post(new Runnable() { public void run() { loadTiles(ep[0], ep[1], "ion " + a); } });
                } catch (final Throwable e) { state = ""; h.post(new Runnable() { public void run() { toast("Cesium ion: " + e.getMessage()); } }); }
            } }).start();
        } }).setNegativeButton("Zrušit", null).show();
    }
    private void loadTiles(final String url, final String bearer, final String name) {
        final AlertDialog wait = new AlertDialog.Builder(this).setTitle("3D Tiles").setMessage(name).setCancelable(false).show();
        new Thread(new Runnable() { public void run() {
            String err = null;
            try {
                long max = Math.max(200000, Math.min(1500000, Runtime.getRuntime().maxMemory() / 80));
                String key = url.split("\\?")[0];
                File cache = new File(dir(), "tiles/" + Integer.toHexString(key.hashCode()));
                SplatFormats.Raw raw = SplatFormats.loadTileset(url, SplatFormats.cached(cache, bearer), 60, (int) max, new SplatFormats.Progress() { public void msg(final String m) {
                    h.post(new Runnable() { public void run() { wait.setMessage(name + "\n" + m); } }); } });
                h.post(new Runnable() { public void run() { wait.setMessage(name + "\nskládám scénu…"); } });
                finishSplat(fromRaw(raw), name, 2, true);
            } catch (Throwable t) { tmpA = null; tmpS = null; err = t.getMessage() != null ? t.getMessage() : t.toString(); }
            final String e2 = err;
            h.post(new Runnable() { public void run() { try { wait.dismiss(); } catch (Throwable ignored) { } if (e2 != null) toast("3D Tiles: " + e2); } });
        } }).start();
    }

    static final cz.maros.phonemodule.operator.PropModel.Tex TEX = new cz.maros.phonemodule.operator.PropModel.Tex() {
        public int[] decode(byte[] img, int[] wh) {
            try {
                android.graphics.BitmapFactory.Options o = new android.graphics.BitmapFactory.Options(); o.inJustDecodeBounds = true;
                android.graphics.BitmapFactory.decodeByteArray(img, 0, img.length, o);
                int sc = 1; while (Math.max(o.outWidth, o.outHeight) / sc > 256) sc *= 2;
                o = new android.graphics.BitmapFactory.Options(); o.inSampleSize = sc;
                android.graphics.Bitmap b = android.graphics.BitmapFactory.decodeByteArray(img, 0, img.length, o); if (b == null) return null;
                wh[0] = b.getWidth(); wh[1] = b.getHeight(); int[] px = new int[wh[0] * wh[1]]; b.getPixels(px, 0, wh[0], 0, 0, wh[0], wh[1]); b.recycle(); return px;
            } catch (Throwable t) { return null; }
        }
    };

    /** Síťová mapa → scéna: vrcholy jako body pro střed / start, kolizní kostky z trojúhelníků (0,35 m). */
    private void loadMesh(final MeshMap mm, final String name) {
        state = "připravuji mapu " + name + "…";
        new Thread(new Runnable() { public void run() {
            try {
                Scene s = new Scene(); s.name = name; s.mesh = mm; s.metric = true;
                s.n = mm.nt * 3; s.pos = java.util.Arrays.copyOf(mm.v, mm.nt * 9);
                center(s); s.n = mm.nt;
                float x0 = 1e30f, x1 = -1e30f, y0 = 1e30f, y1 = -1e30f, z0 = 1e30f, z1 = -1e30f;
                for (int i = 0; i < mm.nt * 9; i += 3) { x0 = Math.min(x0, mm.v[i]); x1 = Math.max(x1, mm.v[i]); y0 = Math.min(y0, mm.v[i + 1]); y1 = Math.max(y1, mm.v[i + 1]); z0 = Math.min(z0, mm.v[i + 2]); z1 = Math.max(z1, mm.v[i + 2]); }
                float ext = Math.max(x1 - x0, Math.max(y1 - y0, z1 - z0));
                s.metric = mm.hasSpawn || (ext >= 5 && ext <= 3000);            // fotogrammetrie bez měřítka → měřítko jako u splatů
                buildSolidMesh(s);
                final Scene s2 = s;
                h.post(new Runnable() { public void run() {
                    upMode = prefs.getInt("up." + s2.name, 2);
                    pending = s2; state = ""; setFly(false); fitScene(s2);
                    if (mm.ng > 0) toast("Pohled ▾ → FREESTYLE DRON: start u žluté plošiny, prolétej brány 1–8 po směru, měří se čas kola");
                    else if (!s2.metric) toast("Model nemá skutečné rozměry – pro let nastav Pohled ▾ → Měřítko scény");
                } });
            } catch (Throwable t) { state = "mapa nejde připravit: " + t; }
        } }).start();
    }
    static void buildSolidMesh(Scene s) {
        MeshMap m = s.mesh; float area = 0;
        for (int t = 0; t < m.nt; t++) area += triArea(m.v, t * 9);
        s.vox = Math.max(s.metric ? 0.35f : s.radius / 150f, (float) Math.sqrt(area * 16 / 2e7));      // nejvýš ~20 milionů vzorků
        LongSet set = new LongSet(Math.max(4096, (int) Math.min(8e6, area / (s.vox * s.vox) * 2)));
        float st = s.vox * 0.5f;
        for (int t = 0; t < m.nt; t++) {
            int o = t * 9; float ax = m.v[o], ay = m.v[o + 1], az = m.v[o + 2];
            float ux = m.v[o + 3] - ax, uy = m.v[o + 4] - ay, uz = m.v[o + 5] - az, wx = m.v[o + 6] - ax, wy = m.v[o + 7] - ay, wz = m.v[o + 8] - az;
            int n1 = Math.max(1, (int) Math.ceil(Math.sqrt(ux * ux + uy * uy + uz * uz) / st)), n2 = Math.max(1, (int) Math.ceil(Math.sqrt(wx * wx + wy * wy + wz * wz) / st));
            for (int i = 0; i <= n1; i++) for (int j = 0; j <= n2 - i * n2 / n1; j++) {
                float a = i / (float) n1, b = j / (float) n2; if (a + b > 1.0001f) continue;
                float x = ax + ux * a + wx * b, y = ay + uy * a + wy * b, z = az + uz * a + wz * b;
                set.add(key((int) Math.floor(x / s.vox), (int) Math.floor(y / s.vox), (int) Math.floor(z / s.vox)));
            }
        }
        s.solid = set;
    }
    static float triArea(float[] v, int o) {
        float ux = v[o + 3] - v[o], uy = v[o + 4] - v[o + 1], uz = v[o + 5] - v[o + 2], wx = v[o + 6] - v[o], wy = v[o + 7] - v[o + 1], wz = v[o + 8] - v[o + 2];
        float cx = uy * wz - uz * wy, cy = uz * wx - ux * wz, cz = ux * wy - uy * wx; return 0.5f * (float) Math.sqrt(cx * cx + cy * cy + cz * cz);
    }

    /** .splat: 32 B na splat – poloha 3×f32, měřítko 3×f32, barva RGBA u8, rotace u8 ×4 (w, x, y, z; (b − 128) / 128). */
    static Scene readSplat(File f, int max) throws Exception {
        long n = f.length() / 32; if (n == 0) throw new Exception("prázdný soubor");
        int keep = (int) Math.min(n, max);
        Scene s = new Scene(); s.n = keep; s.pos = new float[keep * 3]; allocTex(s);
        DataInputStream in = new DataInputStream(new BufferedInputStream(new FileInputStream(f), 1 << 16));
        byte[] rec = new byte[32]; ByteBuffer bb = ByteBuffer.wrap(rec).order(ByteOrder.LITTLE_ENDIAN);
        float[] sc = new float[3], q = new float[4]; int j = 0; long acc = 0;
        try {
            for (long i = 0; i < n && j < keep; i++) {
                in.readFully(rec);
                acc += keep; if (acc < n && n > keep) continue; if (n > keep) acc -= n;   // rovnoměrný výběr, když je splatů víc než paměť
                float x = bb.getFloat(0), y = bb.getFloat(4), z = bb.getFloat(8);
                sc[0] = bb.getFloat(12); sc[1] = bb.getFloat(16); sc[2] = bb.getFloat(20);
                int rgba = (rec[24] & 255) | (rec[25] & 255) << 8 | (rec[26] & 255) << 16 | (rec[27] & 255) << 24;
                for (int k = 0; k < 4; k++) q[k] = ((rec[28 + k] & 255) - 128) / 128f;
                put(s, j++, x, y, z, sc, q, rgba);
            }
        } catch (EOFException ignored) { } finally { in.close(); }
        s.n = j; return s;
    }

    /** PLY z 3DGS: x y z, f_dc_0..2, opacity, scale_0..2 (log), rot_0..3 (w x y z); vše float32, little endian. */
    static Scene readPly(File f, int max) throws Exception {
        DataInputStream in = new DataInputStream(new BufferedInputStream(new FileInputStream(f), 1 << 16));
        try {
            StringBuilder hd = new StringBuilder(); ArrayList<String> props = new ArrayList<String>(); long n = 0; boolean le = false, inVertex = false;
            while (true) {
                StringBuilder line = new StringBuilder(); int c;
                while ((c = in.read()) >= 0 && c != '\n') line.append((char) c);
                if (c < 0) throw new Exception("hlavička PLY bez konce");
                String l = line.toString().trim(); hd.append(l).append('\n');
                if (l.startsWith("format")) le = l.contains("binary_little_endian");
                else if (l.startsWith("element")) { String[] p = l.split("\\s+"); inVertex = p[1].equals("vertex"); if (inVertex) n = Long.parseLong(p[2]); }
                else if (l.startsWith("property") && inVertex) {
                    String[] p = l.split("\\s+");
                    if (!p[1].equals("float") && !p[1].equals("float32")) throw new Exception("PLY má vlastnost " + p[2] + " typu " + p[1] + " – komprimovaný PLY převeď na běžný (superspl.at/convert)");
                    props.add(p[2]);
                }
                else if (l.equals("end_header")) break;
            }
            if (!le) throw new Exception("jen binary_little_endian PLY");
            int ix = props.indexOf("x"), idc = props.indexOf("f_dc_0"), iop = props.indexOf("opacity"), isc = props.indexOf("scale_0"), irt = props.indexOf("rot_0");
            if (ix < 0 || idc < 0 || iop < 0 || isc < 0 || irt < 0) throw new Exception("tohle PLY není gaussian splat (chybí f_dc / opacity / scale / rot) – síť z 3D skeneru otevři v Nemovitostech");
            int np = props.size(); int keep = (int) Math.min(n, max);
            Scene s = new Scene(); s.n = keep; s.pos = new float[keep * 3]; allocTex(s);
            byte[] rec = new byte[np * 4]; ByteBuffer bb = ByteBuffer.wrap(rec).order(ByteOrder.LITTLE_ENDIAN);
            float[] sc = new float[3], q = new float[4]; final float SH_C0 = 0.28209479177387814f; int j = 0; long acc = 0;
            for (long i = 0; i < n && j < keep; i++) {
                in.readFully(rec);
                acc += keep; if (acc < n && n > keep) continue; if (n > keep) acc -= n;
                float x = bb.getFloat(ix * 4), y = bb.getFloat(ix * 4 + 4), z = bb.getFloat(ix * 4 + 8);
                int r = c255(0.5f + SH_C0 * bb.getFloat(idc * 4)), g = c255(0.5f + SH_C0 * bb.getFloat(idc * 4 + 4)), b = c255(0.5f + SH_C0 * bb.getFloat(idc * 4 + 8));
                int a = c255(1f / (1f + (float) Math.exp(-bb.getFloat(iop * 4))));
                for (int k = 0; k < 3; k++) sc[k] = (float) Math.exp(bb.getFloat((isc + k) * 4));
                float ql = 0; for (int k = 0; k < 4; k++) { q[k] = bb.getFloat((irt + k) * 4); ql += q[k] * q[k]; }
                ql = (float) Math.sqrt(ql); if (ql > 0) for (int k = 0; k < 4; k++) q[k] /= ql;
                put(s, j++, x, y, z, sc, q, r | g << 8 | b << 16 | a << 24);
            }
            s.n = j; return s;
        } finally { in.close(); }
    }
    static int c255(float v) { int i = (int) (v * 255f + 0.5f); return i < 0 ? 0 : i > 255 ? 255 : i; }

    static void allocTex(Scene s) {
        s.texH = (s.n + 1023) / 1024;                                         // 1024 splatů na řádek = 2048 texelů
        s.tex = ByteBuffer.allocateDirect(2048 * s.texH * 4 * 4).order(ByteOrder.nativeOrder()).asIntBuffer();
    }

    /** Zápis splatu j: texel 2j = (x, y, z, –), texel 2j+1 = (Σ00 Σ01, Σ02 Σ11, Σ12 Σ22 jako half2, RGBA). Σ = 4·(R S)(R S)ᵀ jako antimatter15. */
    static float[] tmpA, tmpS;                                            // průhlednost a velikost pro kolizní mřížku (jen při načítání)
    static void put(Scene s, int j, float x, float y, float z, float[] sc, float[] q, int rgba) {
        if (tmpA != null && j < tmpA.length) { tmpA[j] = (rgba >>> 24) / 255f; tmpS[j] = Math.max(sc[0], Math.max(sc[1], sc[2])); }
        s.pos[3 * j] = x; s.pos[3 * j + 1] = y; s.pos[3 * j + 2] = z;
        float w = q[0], a = q[1], b = q[2], c = q[3];
        float m0 = (1 - 2 * (b * b + c * c)) * sc[0], m1 = 2 * (a * b + w * c) * sc[0], m2 = 2 * (a * c - w * b) * sc[0];
        float m3 = 2 * (a * b - w * c) * sc[1], m4 = (1 - 2 * (a * a + c * c)) * sc[1], m5 = 2 * (b * c + w * a) * sc[1];
        float m6 = 2 * (a * c + w * b) * sc[2], m7 = 2 * (b * c - w * a) * sc[2], m8 = (1 - 2 * (a * a + b * b)) * sc[2];
        float s0 = m0 * m0 + m3 * m3 + m6 * m6, s1 = m0 * m1 + m3 * m4 + m6 * m7, s2 = m0 * m2 + m3 * m5 + m6 * m8;
        float s3 = m1 * m1 + m4 * m4 + m7 * m7, s4 = m1 * m2 + m4 * m5 + m7 * m8, s5 = m2 * m2 + m5 * m5 + m8 * m8;
        int o = j * 8;
        s.tex.put(o, Float.floatToRawIntBits(x)); s.tex.put(o + 1, Float.floatToRawIntBits(y)); s.tex.put(o + 2, Float.floatToRawIntBits(z)); s.tex.put(o + 3, 0);
        s.tex.put(o + 4, half2(4 * s0, 4 * s1)); s.tex.put(o + 5, half2(4 * s2, 4 * s3)); s.tex.put(o + 6, half2(4 * s4, 4 * s5)); s.tex.put(o + 7, rgba);
    }
    static int half2(float a, float b) { return (half(a) & 0xFFFF) | (half(b) << 16); }
    /** float32 → float16 (zaokrouhlení, přetečení na ±∞, podtečení na 0). */
    static int half(float f) {
        int x = Float.floatToRawIntBits(f), sign = (x >>> 16) & 0x8000, e = ((x >>> 23) & 0xFF) - 127 + 15, m = x & 0x7FFFFF;
        if (e <= 0) { if (e < -10) return sign; m |= 0x800000; int t = 14 - e; return sign | ((m + (1 << (t - 1))) >> t); }
        if (e >= 31) return sign | 0x7C00;
        int hm = (m + 0x1000) >> 13; if ((hm & 0x400) != 0) { hm = 0; e++; if (e >= 31) return sign | 0x7C00; }
        return sign | (e << 10) | hm;
    }

    /** Střed = medián, poloměr = 80. percentil vzdálenosti (odolné vůči létajícím splatům). */
    static void center(Scene s) {
        int n = s.n, st = Math.max(1, n / 20000), k = 0; float[] xs = new float[n / st + 1], ys = new float[xs.length], zs = new float[xs.length];
        for (int i = 0; i < n; i += st) { xs[k] = s.pos[3 * i]; ys[k] = s.pos[3 * i + 1]; zs[k] = s.pos[3 * i + 2]; k++; }
        s.sample = new float[k * 3]; for (int i = 0; i < k; i++) { s.sample[3 * i] = xs[i]; s.sample[3 * i + 1] = ys[i]; s.sample[3 * i + 2] = zs[i]; }
        float[] a = Arrays.copyOf(xs, k), b = Arrays.copyOf(ys, k), c = Arrays.copyOf(zs, k); Arrays.sort(a); Arrays.sort(b); Arrays.sort(c);
        s.cx = a[k / 2]; s.cy = b[k / 2]; s.cz = c[k / 2];
        float[] dd = new float[k]; for (int i = 0; i < k; i++) { float dx = xs[i] - s.cx, dy = ys[i] - s.cy, dz = zs[i] - s.cz; dd[i] = (float) Math.sqrt(dx * dx + dy * dy + dz * dz); }
        Arrays.sort(dd); s.radius = Math.max(0.1f, dd[(int) (k * 0.8f)]);
    }

    private void fit() { Scene s = scene != null ? scene : pending; if (s != null) fitScene(s); }
    private void fitScene(Scene s) { tx = s.cx; ty = s.cy; tz = s.cz; dist = s.radius * 1.6f; yaw = 30; pitch = 20; }

    // ------------------------------------------------------------ kamera (OpenCV: x vpravo, y dolů, z dopředu)
    private float[] up() { switch (upMode) { case 1: return new float[] { 0, 1, 0 }; case 2: return new float[] { 0, 0, 1 }; case 3: return new float[] { 0, 0, -1 }; default: return new float[] { 0, -1, 0 }; } }
    /** Dva vodorovné směry kolmé na „nahoru“. */
    private float[][] basis() {
        float[] u = up(); float[] e1 = Math.abs(u[0]) < 0.9f ? new float[] { 1, 0, 0 } : new float[] { 0, 1, 0 };
        float[] e2 = cross(u, e1); norm(e2); e1 = cross(e2, u); norm(e1);
        return new float[][] { e1, e2, u };
    }
    private float[] dirFrom(float yawDeg, float pitchDeg) {
        float[][] B = basis(); double y = Math.toRadians(yawDeg), p = Math.toRadians(pitchDeg);
        float c = (float) Math.cos(p), s = (float) Math.sin(p), cy = (float) Math.cos(y), sy = (float) Math.sin(y);
        return new float[] { c * (cy * B[0][0] + sy * B[1][0]) + s * B[2][0], c * (cy * B[0][1] + sy * B[1][1]) + s * B[2][1], c * (cy * B[0][2] + sy * B[1][2]) + s * B[2][2] };
    }
    private float[] orbitEye() { float[] v = dirFrom(yaw, pitch); return new float[] { tx + dist * v[0], ty + dist * v[1], tz + dist * v[2] }; }
    static float[] cross(float[] a, float[] b) { return new float[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] }; }
    static void norm(float[] v) { float l = (float) Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); if (l > 1e-9f) { v[0] /= l; v[1] /= l; v[2] /= l; } }

    /** Jako buildView, ale se zadaným směrem „nahoru“ kamery (náklon dronu). */
    private void buildViewUp(float[] m, float[] eye, float[] fwd, float[] camUp) {
        norm(fwd); float[] r = cross(fwd, camUp); norm(r); float[] dn = cross(fwd, r);
        m[0] = r[0]; m[4] = r[1]; m[8] = r[2]; m[12] = -(r[0] * eye[0] + r[1] * eye[1] + r[2] * eye[2]);
        m[1] = dn[0]; m[5] = dn[1]; m[9] = dn[2]; m[13] = -(dn[0] * eye[0] + dn[1] * eye[1] + dn[2] * eye[2]);
        m[2] = fwd[0]; m[6] = fwd[1]; m[10] = fwd[2]; m[14] = -(fwd[0] * eye[0] + fwd[1] * eye[1] + fwd[2] * eye[2]);
        m[3] = 0; m[7] = 0; m[11] = 0; m[15] = 1;
    }

    /** view (sloupcově): řádky = vpravo, dolů, dopředu. */
    private void buildView(float[] m, float[] eye, float[] fwd) {
        float[] u = up(); norm(fwd);
        float[] r = cross(fwd, u); if (r[0] * r[0] + r[1] * r[1] + r[2] * r[2] < 1e-8f) r = basis()[1]; norm(r);
        float[] dn = cross(fwd, r);
        m[0] = r[0]; m[4] = r[1]; m[8] = r[2]; m[12] = -(r[0] * eye[0] + r[1] * eye[1] + r[2] * eye[2]);
        m[1] = dn[0]; m[5] = dn[1]; m[9] = dn[2]; m[13] = -(dn[0] * eye[0] + dn[1] * eye[1] + dn[2] * eye[2]);
        m[2] = fwd[0]; m[6] = fwd[1]; m[10] = fwd[2]; m[14] = -(fwd[0] * eye[0] + fwd[1] * eye[1] + fwd[2] * eye[2]);
        m[3] = 0; m[7] = 0; m[11] = 0; m[15] = 1;
    }

    // ------------------------------------------------------------ řazení (vlákno na pozadí)
    private final Object sortLock = new Object();
    private float[] sortView; private boolean forceSort;                // požadavek: view matice
    private int[] sortedOut; private Scene sortedFor;                    // výsledek pro GL
    private void sortLoop() {
        int[] counts = new int[65536]; int[] depth = new int[0]; float[] dz = new float[0]; int[][] outs = new int[2][]; int k2 = 0;
        float[] last = null; Scene lastS = null;
        while (alive) {
            float[] v; Scene s;
            synchronized (sortLock) { v = sortView; s = scene; }
            boolean force; synchronized (sortLock) { force = forceSort; forceSort = false; }
            if (v == null || s == null || (!force && s == lastS && last != null && sameView(v, last))) { try { Thread.sleep(8); } catch (InterruptedException e) { return; } continue; }
            if (s.mesh != null) { try { Thread.sleep(30); } catch (InterruptedException e) { return; } last = null; continue; }
            boolean[] keep = s.keep; int nk = keep != null ? s.kept : s.n;
            int n = s.n; if (depth.length < n) depth = new int[n];
            float mn = Float.MAX_VALUE, mx = -Float.MAX_VALUE; float[] p = s.pos;
            float a = v[2], b = v[6], c = v[10];
            if (dz.length < n) dz = new float[n];
            for (int i = 0; i < n; i++) { float z = a * p[3 * i] + b * p[3 * i + 1] + c * p[3 * i + 2]; dz[i] = z; if (z < mn) mn = z; if (z > mx) mx = z; }
            float k = 65535f / Math.max(1e-6f, mx - mn);
            Arrays.fill(counts, 0);
            for (int i = 0; i < n; i++) { if (keep != null && !keep[i]) continue; int q = (int) ((dz[i] - mn) * k); depth[i] = q; counts[q]++; }
            for (int i = 1; i < 65536; i++) counts[i] += counts[i - 1];
            k2 ^= 1; if (outs[k2] == null || outs[k2].length != nk) outs[k2] = new int[nk];   // dvě pole střídavě, GL kopíruje pod zámkem
            int[] out = outs[k2];
            for (int i = n - 1; i >= 0; i--) { if (keep != null && !keep[i]) continue; out[--counts[depth[i]]] = i; }      // vzestupně = zepředu dozadu
            synchronized (sortLock) { sortedOut = out; sortedFor = s; }
            last = v; lastS = s;
        }
    }
    static boolean sameView(float[] a, float[] b) { for (int i = 0; i < 16; i++) if (Math.abs(a[i] - b[i]) > 0.002f * (i >= 12 ? 10 : 1)) return false; return true; }

    // ------------------------------------------------------------ GL
    private int prog, texId, quadBuf, idxBuf, uploadedN = -1; private Scene uploaded; private int vw, vh;
    private int uProj, uView, uFocal, uViewport, aPos, aIdx;
    private final float[] proj = new float[16], view = new float[16]; private IntBuffer idxData;

    static final String VS = "#version 300 es\nprecision highp float; precision highp int;\n"
            + "uniform highp usampler2D u_tex; uniform mat4 projection, view; uniform vec2 focal; uniform vec2 viewport; uniform float u_near;\n"
            + "in vec2 position; in int index; out vec4 vColor; out vec2 vPosition;\n"
            + "void main(){\n"
            + " uvec4 cen = texelFetch(u_tex, ivec2((uint(index) & 0x3ffu) << 1, uint(index) >> 10), 0);\n"
            + " vec4 cam = view * vec4(uintBitsToFloat(cen.xyz), 1.0);\n"
            + " vec4 pos2d = projection * cam;\n"
            + " float clip = 1.2 * pos2d.w;\n"
            + " if (pos2d.z < -clip || pos2d.x < -clip || pos2d.x > clip || pos2d.y < -clip || pos2d.y > clip || cam.z < u_near) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }\n"
            + " uvec4 cov = texelFetch(u_tex, ivec2(((uint(index) & 0x3ffu) << 1) | 1u, uint(index) >> 10), 0);\n"
            + " vec2 u1 = unpackHalf2x16(cov.x), u2 = unpackHalf2x16(cov.y), u3 = unpackHalf2x16(cov.z);\n"
            + " mat3 Vrk = mat3(u1.x, u1.y, u2.x, u1.y, u2.y, u3.x, u2.x, u3.x, u3.y);\n"
            + " mat3 J = mat3(focal.x / cam.z, 0., -(focal.x * cam.x) / (cam.z * cam.z), 0., -focal.y / cam.z, (focal.y * cam.y) / (cam.z * cam.z), 0., 0., 0.);\n"
            + " mat3 T = transpose(mat3(view)) * J;\n"
            + " mat3 cov2d = transpose(T) * Vrk * T;\n"
            + " float mid = (cov2d[0][0] + cov2d[1][1]) / 2.0;\n"
            + " float radius = length(vec2((cov2d[0][0] - cov2d[1][1]) / 2.0, cov2d[0][1]));\n"
            + " float l1 = mid + radius, l2 = mid - radius;\n"
            + " if (l2 < 0.0) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }\n"
            + " vec2 diag = normalize(vec2(cov2d[0][1], l1 - cov2d[0][0]));\n"
            + " vec2 major = min(sqrt(2.0 * l1), 1024.0) * diag;\n"
            + " vec2 minor = min(sqrt(2.0 * l2), 1024.0) * vec2(diag.y, -diag.x);\n"
            + " vColor = clamp(pos2d.z / pos2d.w + 1.0, 0.0, 1.0) * vec4(float(cov.w & 0xffu), float((cov.w >> 8) & 0xffu), float((cov.w >> 16) & 0xffu), float((cov.w >> 24) & 0xffu)) / 255.0;\n"
            + " vPosition = position;\n"
            + " vec2 vCenter = vec2(pos2d) / pos2d.w;\n"
            + " gl_Position = vec4(vCenter + position.x * major / viewport + position.y * minor / viewport, 0.0, 1.0);\n"
            + "}\n";
    static final String FS = "#version 300 es\nprecision highp float;\nin vec4 vColor; in vec2 vPosition; out vec4 fragColor;\n"
            + "void main(){ float A = -dot(vPosition, vPosition); if (A < -4.0) discard; float B = exp(A) * vColor.a; fragColor = vec4(B * vColor.rgb, B); }\n";

    static int shader(int type, String src) {
        int s = GLES30.glCreateShader(type); GLES30.glShaderSource(s, src); GLES30.glCompileShader(s);
        int[] ok = new int[1]; GLES30.glGetShaderiv(s, GLES30.GL_COMPILE_STATUS, ok, 0);
        if (ok[0] == 0) throw new RuntimeException("shader: " + GLES30.glGetShaderInfoLog(s));
        return s;
    }

    @Override public void onSurfaceCreated(GL10 g, EGLConfig cfg) {
        try {
            prog = GLES30.glCreateProgram();
            GLES30.glAttachShader(prog, shader(GLES30.GL_VERTEX_SHADER, VS)); GLES30.glAttachShader(prog, shader(GLES30.GL_FRAGMENT_SHADER, FS));
            GLES30.glLinkProgram(prog);
            int[] ok = new int[1]; GLES30.glGetProgramiv(prog, GLES30.GL_LINK_STATUS, ok, 0);
            if (ok[0] == 0) throw new RuntimeException("link: " + GLES30.glGetProgramInfoLog(prog));
        } catch (final Throwable t) { state = "GPU: " + t.getMessage(); h.post(new Runnable() { public void run() { toast(state); } }); prog = 0; return; }
        uProj = GLES30.glGetUniformLocation(prog, "projection"); uView = GLES30.glGetUniformLocation(prog, "view");
        uFocal = GLES30.glGetUniformLocation(prog, "focal"); uViewport = GLES30.glGetUniformLocation(prog, "viewport");
        aPos = GLES30.glGetAttribLocation(prog, "position"); aIdx = GLES30.glGetAttribLocation(prog, "index");
        int[] b = new int[2]; GLES30.glGenBuffers(2, b, 0); quadBuf = b[0]; idxBuf = b[1];
        FloatBuffer q = ByteBuffer.allocateDirect(32).order(ByteOrder.nativeOrder()).asFloatBuffer(); q.put(new float[] { -2, -2, 2, -2, 2, 2, -2, 2 }).position(0);
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, quadBuf); GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, 32, q, GLES30.GL_STATIC_DRAW);
        int[] t = new int[1]; GLES30.glGenTextures(1, t, 0); texId = t[0];
        uploaded = null; uploadedN = -1; meshProg = 0; meshFor = null;   // nový GL kontext
    }

    @Override public void onSurfaceChanged(GL10 g, int w, int hh) { vw = w; vh = hh; GLES30.glViewport(0, 0, w, hh); }

    @Override public void onDrawFrame(GL10 g) {
        long now = System.nanoTime(); float dt = lastFrameNs == 0 ? 0 : Math.min(0.1f, (now - lastFrameNs) / 1e9f); lastFrameNs = now;
        GLES30.glClearColor(0, 0, 0, 0); GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT);
        Scene p = pending; if (p != null) { pending = null; synchronized (sortLock) { scene = p; sortedOut = null; } }
        Scene s = scene; if (s == null || prog == 0 || vw == 0) return;
        if (acro) stepAcro(dt, s); else if (fly) stepFly(dt, s);
        // kamera
        float[] eye, fwd;
        if (acro) {                                                          // FPV kamera skloněná nahoru o CAM_TILT
            float t = (float) Math.toRadians(CAM_TILT), c = (float) Math.cos(t), sn = (float) Math.sin(t);
            eye = dp.clone(); fwd = new float[3]; float[] cu = new float[3];
            for (int i = 0; i < 3; i++) { fwd[i] = bz[i] * c + by[i] * sn; cu[i] = by[i] * c - bz[i] * sn; }
            buildViewUp(view, eye, fwd, cu);
        } else {
            if (fly) { eye = new float[] { ex, ey, ez }; fwd = dirFrom(fYaw, fPitch); }
            else { eye = orbitEye(); fwd = new float[] { tx - eye[0], ty - eye[1], tz - eye[2] }; }
            buildView(view, eye, fwd);
        }
        if (acro && sticks != null) sticks.postInvalidate();
        float fy = vh / 2f / (float) Math.tan(Math.toRadians(30)), fx = fy;   // svislé zorné pole 60°
        float zn = Math.max(0.01f, s.radius * 0.002f), zf = s.radius * 200;
        Arrays.fill(proj, 0);
        proj[0] = 2 * fx / vw; proj[5] = -2 * fy / vh; proj[10] = zf / (zf - zn); proj[11] = 1; proj[14] = -(zf * zn) / (zf - zn);
        if (s.mesh != null) { drawMesh(s, eye); return; }
        synchronized (sortLock) { sortView = view.clone(); }
        // nahrát data scény
        if (uploaded != s) {
            GLES30.glBindTexture(GLES30.GL_TEXTURE_2D, texId);
            GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D, GLES30.GL_TEXTURE_MIN_FILTER, GLES30.GL_NEAREST);
            GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D, GLES30.GL_TEXTURE_MAG_FILTER, GLES30.GL_NEAREST);
            GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D, GLES30.GL_TEXTURE_WRAP_S, GLES30.GL_CLAMP_TO_EDGE);
            GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D, GLES30.GL_TEXTURE_WRAP_T, GLES30.GL_CLAMP_TO_EDGE);
            s.tex.position(0);
            GLES30.glTexImage2D(GLES30.GL_TEXTURE_2D, 0, GLES30.GL_RGBA32UI, 2048, s.texH, 0, GLES30.GL_RGBA_INTEGER, GLES30.GL_UNSIGNED_INT, s.tex);
            uploaded = s; uploadedN = -1;
        }
        int no = 0;
        synchronized (sortLock) {
            int[] order = sortedFor == s ? sortedOut : null; sortedOut = null;
            if (order != null) {
                if (idxData == null || idxData.capacity() < order.length) idxData = ByteBuffer.allocateDirect(order.length * 4).order(ByteOrder.nativeOrder()).asIntBuffer();
                idxData.position(0); idxData.put(order, 0, order.length); idxData.position(0); no = order.length;
            }
        }
        if (no > 0) {
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, idxBuf);
            if (no != uploadedN) GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, no * 4, idxData, GLES30.GL_DYNAMIC_DRAW);
            else GLES30.glBufferSubData(GLES30.GL_ARRAY_BUFFER, 0, no * 4, idxData);
            uploadedN = no;
        }
        if (uploadedN <= 0) return;
        GLES30.glUseProgram(prog);
        GLES30.glDisable(GLES30.GL_DEPTH_TEST);
        GLES30.glEnable(GLES30.GL_BLEND);
        GLES30.glBlendFuncSeparate(GLES30.GL_ONE_MINUS_DST_ALPHA, GLES30.GL_ONE, GLES30.GL_ONE_MINUS_DST_ALPHA, GLES30.GL_ONE);   // zepředu dozadu
        GLES30.glUniformMatrix4fv(uProj, 1, false, proj, 0); GLES30.glUniformMatrix4fv(uView, 1, false, view, 0);
        GLES30.glUniform2f(uFocal, fx, fy); GLES30.glUniform2f(uViewport, vw, vh);
        GLES30.glUniform1f(GLES30.glGetUniformLocation(prog, "u_near"), acro ? 0.25f / mPerUnit() : s.radius * 0.03f);   // splaty těsně u kamery (obří skvrny) nekreslit
        GLES30.glActiveTexture(GLES30.GL_TEXTURE0); GLES30.glBindTexture(GLES30.GL_TEXTURE_2D, texId);
        GLES30.glUniform1i(GLES30.glGetUniformLocation(prog, "u_tex"), 0);
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, quadBuf); GLES30.glEnableVertexAttribArray(aPos);
        GLES30.glVertexAttribPointer(aPos, 2, GLES30.GL_FLOAT, false, 0, 0); GLES30.glVertexAttribDivisor(aPos, 0);
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, idxBuf); GLES30.glEnableVertexAttribArray(aIdx);
        GLES30.glVertexAttribIPointer(aIdx, 1, GLES30.GL_INT, 0, 0); GLES30.glVertexAttribDivisor(aIdx, 1);
        GLES30.glDrawArraysInstanced(GLES30.GL_TRIANGLE_FAN, 0, 4, uploadedN);
        GLES30.glDisableVertexAttribArray(aPos); GLES30.glDisableVertexAttribArray(aIdx);
    }

    // ------------------------------------------------------------ síťová mapa (GLES3): osvětlení od slunce, mlha k obloze
    private int meshProg, meshBuf, meshN; private Scene meshFor;
    static final String MVS = "#version 300 es\nprecision highp float;\nuniform mat4 projection, view; uniform float fogDist;\n"
            + "in vec3 p; in vec3 n; in vec4 c; out vec3 vc; out float fogf;\n"
            + "void main(){ vec4 cam = view * vec4(p, 1.0); gl_Position = projection * cam;\n"
            + " vec3 sun = normalize(vec3(0.35, -0.45, 0.82)); float l = 0.42 + 0.58 * abs(dot(normalize(n), sun));\n"
            + " vc = c.rgb * l; fogf = clamp(length(cam.xyz) / fogDist, 0.0, 1.0); }\n";
    static final String MFS = "#version 300 es\nprecision mediump float;\nin vec3 vc; in float fogf; out vec4 o;\n"
            + "void main(){ vec3 sky = vec3(0.62, 0.78, 0.95); o = vec4(mix(vc, sky, fogf * fogf), 1.0); }\n";
    private void drawMesh(Scene s, float[] eye) {
        if (meshProg == 0) {
            meshProg = GLES30.glCreateProgram();
            GLES30.glAttachShader(meshProg, shader(GLES30.GL_VERTEX_SHADER, MVS)); GLES30.glAttachShader(meshProg, shader(GLES30.GL_FRAGMENT_SHADER, MFS));
            GLES30.glBindAttribLocation(meshProg, 0, "p"); GLES30.glBindAttribLocation(meshProg, 1, "n"); GLES30.glBindAttribLocation(meshProg, 2, "c");
            GLES30.glLinkProgram(meshProg);
            int[] b = new int[1]; GLES30.glGenBuffers(1, b, 0); meshBuf = b[0];
        }
        if (meshFor != s) {                                                   // nahrát: poloha, normála trojúhelníku, barva (28 B na vrchol)
            MeshMap m = s.mesh; ByteBuffer bb = ByteBuffer.allocateDirect(m.nt * 3 * 28).order(ByteOrder.nativeOrder());
            for (int t = 0; t < m.nt; t++) {
                int o = t * 9;
                float ux = m.v[o + 3] - m.v[o], uy = m.v[o + 4] - m.v[o + 1], uz = m.v[o + 5] - m.v[o + 2], wx = m.v[o + 6] - m.v[o], wy = m.v[o + 7] - m.v[o + 1], wz = m.v[o + 8] - m.v[o + 2];
                float nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, nl = (float) Math.sqrt(nx * nx + ny * ny + nz * nz); if (nl > 0) { nx /= nl; ny /= nl; nz /= nl; }
                int c = m.col[t];
                for (int k = 0; k < 3; k++) {
                    bb.putFloat(m.v[o + 3 * k]); bb.putFloat(m.v[o + 3 * k + 1]); bb.putFloat(m.v[o + 3 * k + 2]); bb.putFloat(nx); bb.putFloat(ny); bb.putFloat(nz);
                    bb.put((byte) (c >> 16)); bb.put((byte) (c >> 8)); bb.put((byte) c); bb.put((byte) 255);
                }
            }
            bb.position(0);
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, meshBuf); GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, bb.capacity(), bb, GLES30.GL_STATIC_DRAW);
            meshN = m.nt * 3; meshFor = s;
        }
        GLES30.glClearColor(0.62f, 0.78f, 0.95f, 1); GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT | GLES30.GL_DEPTH_BUFFER_BIT);
        GLES30.glEnable(GLES30.GL_DEPTH_TEST); GLES30.glDepthFunc(GLES30.GL_LEQUAL); GLES30.glDisable(GLES30.GL_BLEND); GLES30.glDisable(GLES30.GL_CULL_FACE);
        GLES30.glUseProgram(meshProg);
        float[] pr = proj.clone(); float zn = s.metric ? 0.05f : s.radius * 0.002f, zf = s.metric ? Math.max(400, s.radius * 6) : s.radius * 20;   // OpenGL hloubka −1..1
        pr[10] = (zf + zn) / (zf - zn); pr[14] = -2 * zf * zn / (zf - zn);
        GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(meshProg, "projection"), 1, false, pr, 0);
        GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(meshProg, "view"), 1, false, view, 0);
        GLES30.glUniform1f(GLES30.glGetUniformLocation(meshProg, "fogDist"), s.metric ? Math.max(150, s.radius * 4) : s.radius * 8);
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, meshBuf);
        GLES30.glEnableVertexAttribArray(0); GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 28, 0); GLES30.glVertexAttribDivisor(0, 0);
        GLES30.glEnableVertexAttribArray(1); GLES30.glVertexAttribPointer(1, 3, GLES30.GL_FLOAT, false, 28, 12); GLES30.glVertexAttribDivisor(1, 0);
        GLES30.glEnableVertexAttribArray(2); GLES30.glVertexAttribPointer(2, 4, GLES30.GL_UNSIGNED_BYTE, true, 28, 24); GLES30.glVertexAttribDivisor(2, 0);
        GLES30.glDrawArrays(GLES30.GL_TRIANGLES, 0, meshN);
        GLES30.glDisableVertexAttribArray(0); GLES30.glDisableVertexAttribArray(1); GLES30.glDisableVertexAttribArray(2);
        GLES30.glDisable(GLES30.GL_DEPTH_TEST);
    }

    /** Let dronem: levá páčka = stoupání (svisle) a otáčení (vodorovně), pravá = dopředu / dozadu a do stran; rychlost podle velikosti scény. */
    private void stepFly(float dt, Scene s) {
        float sp = s.radius * 0.6f;
        fYaw -= stickL[0] * 90 * dt;
        fPitch = Math.max(-80, Math.min(80, fPitch));
        float[][] B = basis(); float[] f = dirFrom(fYaw, 0), r = cross(f, B[2]); norm(r);
        float fw = -stickR[1] * sp * dt, st = stickR[0] * sp * dt, upv = -stickL[1] * sp * dt;
        ex += f[0] * fw + r[0] * st + B[2][0] * upv; ey += f[1] * fw + r[1] * st + B[2][1] * upv; ez += f[2] * fw + r[2] * st + B[2][2] * upv;
    }

    // ------------------------------------------------------------ dotyk
    private ScaleGestureDetector scaleDet; private float lx, ly; private int lastCount; private long lastTap;
    private void initTouch() {
        scaleDet = new ScaleGestureDetector(this, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override public boolean onScale(ScaleGestureDetector g) { if (!fly) dist = Math.max(0.05f, dist / g.getScaleFactor()); return true; }
        });
        gl.setOnTouchListener(new View.OnTouchListener() { @Override public boolean onTouch(View v, MotionEvent e) {
            if (acro) return true;                                           // v akro jen páčky
            if (fly) {                                                       // v letu: táhnutí mimo páčky = sklon kamery
                if (e.getActionMasked() == MotionEvent.ACTION_MOVE && e.getPointerCount() == 1) fPitch = Math.max(-80, Math.min(80, fPitch - (e.getY() - ly) * 0.2f));
                ly = e.getY(); return true;
            }
            scaleDet.onTouchEvent(e);
            int n = e.getPointerCount(); float mx = 0, my = 0;
            for (int i = 0; i < n; i++) { mx += e.getX(i); my += e.getY(i); } mx /= n; my /= n;
            int a = e.getActionMasked();
            if (a == MotionEvent.ACTION_DOWN) { long now = System.currentTimeMillis(); if (now - lastTap < 300) fit(); lastTap = now; }
            if (a == MotionEvent.ACTION_MOVE && n == lastCount) {
                if (n == 1) { yaw -= (mx - lx) * 0.3f; pitch = Math.max(-85, Math.min(85, pitch + (my - ly) * 0.3f)); }
                else {
                    float k = dist / Math.max(1, vh) * 1.2f;
                    float[] eye = orbitEye(), f = new float[] { tx - eye[0], ty - eye[1], tz - eye[2] }; norm(f);
                    float[] r = cross(f, up()); norm(r); float[] dn = cross(f, r);
                    float dx = -(mx - lx) * k, dy = -(my - ly) * k;
                    tx += r[0] * dx + dn[0] * dy; ty += r[1] * dx + dn[1] * dy; tz += r[2] * dx + dn[2] * dy;
                }
            }
            lx = mx; ly = my; lastCount = (a == MotionEvent.ACTION_POINTER_UP || a == MotionEvent.ACTION_UP) ? -1 : n;
            return true;
        } });
    }

    // ------------------------------------------------------------ páčky (let)
    private Sticks sticks;
    final class Sticks extends View {
        final Paint pr = new Paint(Paint.ANTI_ALIAS_FLAG), pk = new Paint(Paint.ANTI_ALIAS_FLAG), osdP = new Paint(Paint.ANTI_ALIAS_FLAG);
        int idL = -1, idR = -1;
        Sticks(Context c) { super(c); pr.setStyle(Paint.Style.STROKE); pr.setStrokeWidth(2 * d); pr.setColor(0x99FFFFFF); pk.setColor(0xCCFFB300); }
        float R() { return Math.min(getWidth(), getHeight()) * 0.16f; }
        float cx(boolean left) { return left ? R() * 1.4f : getWidth() - R() * 1.4f; }
        float cy() { return getHeight() - R() * 1.5f; }
        @Override protected void onDraw(Canvas c) {
            float r = R();
            for (int s = 0; s < 2; s++) { boolean l = s == 0; float[] st = l ? stickL : stickR;
                c.drawCircle(cx(l), cy(), r, pr); c.drawCircle(cx(l) + st[0] * r, cy() + st[1] * r, r * 0.28f, pk); }
            String o = osd();
            if (o != null) {                                               // OSD jako ve FPV brýlích: kříž, plyn, údaje
                float w = getWidth(), hh = getHeight();
                osdP.setColor(0xFFFFFFFF); osdP.setTextSize(13 * d); osdP.setShadowLayer(3 * d, 0, 0, 0xFF000000);
                c.drawText(o, 10 * d, 66 * d, osdP);
                c.drawLine(w / 2 - 14 * d, hh / 2, w / 2 - 5 * d, hh / 2, pr); c.drawLine(w / 2 + 5 * d, hh / 2, w / 2 + 14 * d, hh / 2, pr);
                c.drawLine(w / 2, hh / 2 - 5 * d, w / 2, hh / 2 + 5 * d, pr);
                if (crashT > 0) { osdP.setColor(0xFFFF5252); osdP.setTextSize(34 * d); float tw = osdP.measureText("HAVÁRIE"); c.drawText("HAVÁRIE", (w - tw) / 2, hh / 2 - 30 * d, osdP); }
            }
        }
        @Override public boolean onTouchEvent(MotionEvent e) {
            int a = e.getActionMasked(), pi = e.getActionIndex(), id = e.getPointerId(pi);
            if (a == MotionEvent.ACTION_DOWN || a == MotionEvent.ACTION_POINTER_DOWN) {
                boolean left = e.getX(pi) < getWidth() / 2f;
                if (Math.abs(e.getY(pi) - cy()) > R() * 1.6f) return false;   // mimo páčky – pustit k pohledu
                if (left) idL = id; else idR = id;
            } else if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_POINTER_UP || a == MotionEvent.ACTION_CANCEL) {
                if (id == idL || a == MotionEvent.ACTION_CANCEL) { idL = -1; stickL[0] = 0; if (!acro) stickL[1] = 0; }   // plyn v akro zůstává
                if (id == idR || a == MotionEvent.ACTION_CANCEL) { idR = -1; stickR[0] = 0; stickR[1] = 0; }
            }
            for (int i = 0; i < e.getPointerCount(); i++) {
                int pid = e.getPointerId(i); if (a == MotionEvent.ACTION_POINTER_UP && i == pi) continue;
                boolean l = pid == idL; if (!l && pid != idR) continue;
                float[] st = l ? stickL : stickR; float r = R();
                st[0] = Math.max(-1, Math.min(1, (e.getX(i) - cx(l)) / r)); st[1] = Math.max(-1, Math.min(1, (e.getY(i) - cy()) / r));
            }
            invalidate();
            return idL >= 0 || idR >= 0;
        }
    }
}
