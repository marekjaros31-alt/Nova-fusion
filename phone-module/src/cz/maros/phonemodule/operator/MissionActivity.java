package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.os.SystemClock;
import android.text.InputType;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.HorizontalScrollView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Planovac misi: mapa s tazenim bodu, detail bodu, vyskovy profil s terenem a budovami, efekty, soubory, kontrola, nahrani do INAV
 * a let po trajektorii ve 3D simulaci (SimActivity, extra "fplan"). Rezim Krivky (experimentalni) pridava Bezier s vektory a B-spline.
 * Telefon mise jen pripravuje a nahrava do odarmovaneho radice; NEARMUJE a nespousti (to dela pilot / panel INAV).
 */
public class MissionActivity extends Activity implements InavLink.Listener {
    private static final int REQ_SIM = 71, C_BTN = 0xFF263340, C_ON = 0xFF1565C0;
    private float d;
    private final Handler h = new Handler();
    private SharedPreferences prefs;
    private FlightPlan f = new FlightPlan();
    private volatile Traj traj;                              // posledni vypocet i s terenem
    private Traj quick;                                      // okamzity vypocet pro kresleni
    private int sel = -1;
    private boolean add = true, pickHome, pickPoi, curves;
    private final List<String> undo = new ArrayList<String>(), redo = new ArrayList<String>();
    private String last = "";
    private PlanView map;
    private ProfileView prof;
    private TextView info;
    private LinearLayout side, bar;
    private ScrollView sideBox;
    private Button bAdd, bMode, bCheck;
    private TileCache tiles;
    private DemCache dem;
    private OsmLayer osm;
    private boolean dead;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        prefs = getSharedPreferences("planner", MODE_PRIVATE);
        curves = prefs.getBoolean("curves", false);
        TileCache.Listener tl = new TileCache.Listener() { public void onTile() { if (map != null) map.postInvalidate(); h.removeCallbacks(late); h.postDelayed(late, 900); } };
        tiles = new TileCache(getFilesDir(), getCacheDir(), tl);
        dem = new DemCache(getFilesDir(), tl);
        osm = new OsmLayer(getFilesDir(), tl);
        try { f = FlightPlan.fromJson(new JSONObject(b != null && b.containsKey("plan") ? b.getString("plan") : prefs.getString("plan", ""))); } catch (Exception e) { f = new FlightPlan(); }
        last = f.toJson().toString();

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xFF0B1015);
        bar = new LinearLayout(this);
        bar.setBackgroundColor(0xFF1B242C);
        bar.setPadding((int) (3 * d), (int) (2 * d), (int) (3 * d), (int) (2 * d));
        barBtn("Zpět", 60, new Runnable() { public void run() { finish(); } });
        bMode = barBtn("", 118, new Runnable() { public void run() { curves = !curves; prefs.edit().putBoolean("curves", curves).commit(); if (!curves && f.curve > FlightPlan.C_SMOOTH) { f.curve = FlightPlan.C_SMOOTH; changed(); } labels(); panel();
            if (curves) toast("Křivky (experimentální): vyber bod a táhni fialový vektor. V řadiči se křivka nahradí body mise."); } });
        bAdd = barBtn("", 96, new Runnable() { public void run() { add = !add; pickHome = pickPoi = false; labels(); toast(add ? "Klepnutí do mapy přidá bod, na čáru ho vloží mezi body" : "Klepnutí jen vybírá, body posouváš tažením"); } });
        barBtn("↶", 40, new Runnable() { public void run() { step(undo, redo); } });
        barBtn("↷", 40, new Runnable() { public void run() { step(redo, undo); } });
        barBtn("Stroj", 62, new Runnable() { public void run() { vehDialog(); } });
        barBtn("Efekty", 68, new Runnable() { public void run() { fxDialog(); } });
        barBtn("Celá trasa", 88, new Runnable() { public void run() { wholeDialog(); } });
        bCheck = barBtn("Kontrola", 84, new Runnable() { public void run() { checkDialog(); } });
        Button s = barBtn("▶ Simulace 3D", 112, new Runnable() { public void run() { simulate(); } });
        s.setBackgroundDrawable(Ui.round(0xFF2E7D32, 0x33FFFFFF, 8 * d, 1));
        barBtn("Soubor", 70, new Runnable() { public void run() { fileDialog(); } });
        Button u = barBtn("Nahrát…", 78, new Runnable() { public void run() { uploadDialog(); } });
        u.setBackgroundDrawable(Ui.round(0xFFE65100, 0x33FFFFFF, 8 * d, 1));
        HorizontalScrollView hs = new HorizontalScrollView(this);
        hs.setHorizontalScrollBarEnabled(false); hs.addView(bar); hs.setBackgroundColor(0xFF1B242C);
        root.addView(hs, new LinearLayout.LayoutParams(-1, -2));
        info = new TextView(this);
        info.setTextColor(0xFFCFD8DC); info.setTextSize(12); info.setPadding((int) (8 * d), (int) (2 * d), (int) (8 * d), (int) (2 * d));
        root.addView(info);
        LinearLayout mid = new LinearLayout(this);
        map = new PlanView(this);
        mid.addView(map, new LinearLayout.LayoutParams(0, -1, 1));
        side = new LinearLayout(this);
        side.setOrientation(LinearLayout.VERTICAL);
        side.setPadding((int) (6 * d), (int) (4 * d), (int) (6 * d), (int) (4 * d));
        sideBox = new ScrollView(this);
        sideBox.setBackgroundColor(0xFF121A20);
        sideBox.addView(side);
        mid.addView(sideBox, new LinearLayout.LayoutParams((int) (196 * d), -1));
        root.addView(mid, new LinearLayout.LayoutParams(-1, 0, 1));
        prof = new ProfileView(this);
        root.addView(prof, new LinearLayout.LayoutParams(-1, (int) (84 * d)));
        setContentView(root);
        labels(); rebuild(); panel();
        if (f.pts.isEmpty()) toast("Klepni do mapy a přidej body, nebo zvol Efekty");
    }

    @Override protected void onSaveInstanceState(Bundle o) { super.onSaveInstanceState(o); o.putString("plan", f.toJson().toString()); }
    @Override protected void onPause() { super.onPause(); prefs.edit().putString("plan", f.toJson().toString()).commit(); map.saveView(); }
    @Override protected void onDestroy() { dead = true; h.removeCallbacksAndMessages(null); if (link != null) link.stop(); tiles.shutdown(); dem.shutdown(); osm.shutdown(); super.onDestroy(); }

    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }
    private Button btn(String label, int col, final Runnable r) {
        Button b = new Button(this);
        b.setText(label); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setPadding(2, 0, 2, 0); b.setMinWidth(0); b.setMinimumWidth(0); b.setMinHeight(0); b.setMinimumHeight(0);
        b.setBackgroundDrawable(Ui.round(col, 0x33FFFFFF, 8 * d, 1));
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    private Button barBtn(String t, int w, Runnable r) { Button b = btn(t, C_BTN, r); LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams((int) (w * d), (int) (42 * d)); lp.rightMargin = (int) (3 * d); bar.addView(b, lp); return b; }
    private void labels() {
        bMode.setText(curves ? "Křivky (exper.)" : "Režim: mise"); bMode.setBackgroundDrawable(Ui.round(curves ? 0xFF6A1B9A : C_BTN, 0x33FFFFFF, 8 * d, 1));
        bAdd.setText(pickHome ? "Klepni: domov" : pickPoi ? "Klepni: cíl" : add ? "Přidávám body" : "Jen upravuji"); bAdd.setBackgroundDrawable(Ui.round(pickHome || pickPoi ? 0xFFE65100 : add ? C_ON : C_BTN, 0x33FFFFFF, 8 * d, 1));
    }

    // ------------------------------------------------------------ zmeny, zpet / vpred, vypocet
    /** Po kazde dokoncene uprave: ulozit pro Zpet, prepocitat. */
    private void changed() {
        String s = f.toJson().toString();
        if (!s.equals(last)) { undo.add(last); if (undo.size() > 80) undo.remove(0); redo.clear(); last = s; }
        if (sel >= f.pts.size()) sel = -1;
        rebuild(); panel();
    }
    private void step(List<String> from, List<String> to) {
        if (from.isEmpty()) { toast("Nic k vrácení"); return; }
        try { to.add(last); last = from.remove(from.size() - 1); f = FlightPlan.fromJson(new JSONObject(last)); } catch (Exception ignored) { }
        if (sel >= f.pts.size()) sel = -1; rebuild(); panel();
    }
    private void rebuild() {
        quick = new Traj(f); showInfo(); map.invalidate(); prof.invalidate();
        final FlightPlan c = f.copy(); final int id = ++calcId;
        h.removeCallbacks(late); synchronized (calcLock) { calcPlan = c; calcFor = id; calcLock.notifyAll(); if (worker == null) { worker = new Thread("planner") { public void run() { calc(); } }; worker.start(); } }
    }
    private final Runnable late = new Runnable() { public void run() { Traj t = traj; if (!dead && f.pts.size() > 1 && (t == null || t.noTerrain || t.noBld || ++lateN % 4 == 0)) rebuild(); } };
    private int lateN;
    private final Object calcLock = new Object(); private FlightPlan calcPlan; private int calcFor; private volatile int calcId; private Thread worker;
    private void calc() {
        while (!dead) {
            FlightPlan p; final int id;
            synchronized (calcLock) { while (calcPlan == null && !dead) try { calcLock.wait(1000); } catch (InterruptedException e) { return; } if (dead) return; p = calcPlan; calcPlan = null; id = calcFor; }
            try { final Traj t = new Traj(p); t.resolve(env(t)); if (id == calcId) h.post(new Runnable() { public void run() { if (id != calcId || dead) return; traj = t; showInfo(); map.invalidate(); prof.invalidate(); } }); } catch (Throwable ignored) { }
        }
    }
    static double wx(double lon, double n) { return (lon + 180) / 360 * n; }
    static double wy(double lat, double n) { double s = Math.sin(Math.toRadians(lat)); return (0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)) * n; }
    /** Teren a budovy kolem trajektorie (z pameti telefonu, chybejici se stahnou). Vola se ve vypocetnim vlakne. */
    private Traj.Env env(Traj t) {
        final DemCache.Sampler sm = new DemCache.Sampler(dem); final double nd = 256 * Math.pow(2, DemCache.Z), nb = 256 * Math.pow(2, OsmLayer.ZW);
        final List<OsmLayer.Bld> bl = new ArrayList<OsmLayer.Bld>();
        if (t.n > 1) {
            double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18; for (int i = 0; i < t.n; i += Math.max(1, t.n / 300)) { double x = wx(t.f.lon(t.E[i]), nb), y = wy(t.f.lat(t.N[i]), nb); x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
            List<OsmLayer.Tile> tl = osm.loaded(x0, y0, x1, y1); double tw = nb / Math.pow(2, OsmLayer.Z); long need = (long) (Math.floor(x1 / tw) - Math.floor(x0 / tw) + 1) * (long) (Math.floor(y1 / tw) - Math.floor(y0 / tw) + 1);
            t.noBld = tl.size() < need;
            for (OsmLayer.Tile q : tl) for (OsmLayer.Bld b : q.b) if (b.x1 >= x0 && b.x0 <= x1 && b.y1 >= y0 && b.y0 <= y1) bl.add(b);
        }
        return new Traj.Env() {
            public double ground(double la, double lo) { return sm.heightWorld(wx(lo, nd), wy(la, nd)); }
            public double top(double la, double lo) {
                double x = wx(lo, nb), y = wy(la, nb), r = Double.NaN;
                for (OsmLayer.Bld b : bl) {
                    if (x < b.x0 || x > b.x1 || y < b.y0 || y > b.y1 || !inside(b, x, y)) continue;
                    double g = sm.heightWorld(b.cx / 32, b.cy / 32); if (Double.isNaN(g)) continue; double z = g + b.h; if (Double.isNaN(r) || z > r) r = z;
                }
                return r;
            }
        };
    }
    private static boolean inside(OsmLayer.Bld b, double x, double y) { boolean in = false; int n = b.x.length; for (int i = 0, j = n - 1; i < n; j = i++) if ((b.y[i] > y) != (b.y[j] > y) && x < (b.x[j] - b.x[i]) * (y - b.y[i]) / (b.y[j] - b.y[i]) + b.x[i]) in = !in; return in; }
    private Traj best() { Traj t = traj; return t != null && t.f.pts.size() == f.pts.size() && t.f.toJson().toString().equals(f.toJson().toString()) ? t : null; }
    private double maxAlt() { return prefs.getFloat("maxAlt", 120); }
    private double maxDist() { return prefs.getFloat("maxDist", 500); }
    private void showInfo() {
        Traj t = best(); int bad = 0, warn = 0;
        if (t != null && f.pts.size() > 1) for (Traj.Issue i : t.check(maxAlt(), maxDist())) if (i.bad) bad++; else warn++;
        info.setText(f.name + " · " + f.summary(quick) + (upMsg.length() > 0 ? " · " + upMsg : ""));
        bCheck.setText(f.pts.size() < 2 ? "Kontrola" : t == null ? "Počítám…" : bad > 0 ? "⚠ " + bad + " chyb" : warn > 0 ? "Pozn.: " + warn : "✓ V pořádku");
        bCheck.setBackgroundDrawable(Ui.round(t == null || f.pts.size() < 2 ? C_BTN : bad > 0 ? 0xFFB71C1C : warn > 0 ? 0xFF8D6E00 : 0xFF2E7D32, 0x33FFFFFF, 8 * d, 1));
    }

    // ------------------------------------------------------------ pravy panel: bod nebo cely plan
    interface Num { void set(double v); }
    private void head(String s) { TextView t = new TextView(this); t.setText(s); t.setTextColor(0xFF4FC3F7); t.setTextSize(14); t.setTypeface(Typeface.DEFAULT_BOLD); t.setPadding(0, (int) (4 * d), 0, (int) (3 * d)); side.addView(t); }
    private void add(View v) { LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, (int) (36 * d)); lp.bottomMargin = (int) (3 * d); side.addView(v, lp); }
    private void row(Button... b) { LinearLayout l = new LinearLayout(this); for (Button x : b) { LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, -1, 1); lp.rightMargin = (int) (3 * d); l.addView(x, lp); } add(l); }
    /** Radek − hodnota +; klepnuti na hodnotu = presne zadani. */
    private void val(final String name, final String unit, final double v, final double stp, final double lo, final double hi, final Num n) {
        LinearLayout l = new LinearLayout(this);
        final Num ok = new Num() { public void set(double x) { n.set(Math.max(lo, Math.min(hi, x))); changed(); } };
        l.addView(btn("−", C_BTN, new Runnable() { public void run() { ok.set(v - stp); } }), new LinearLayout.LayoutParams((int) (36 * d), -1));
        LinearLayout.LayoutParams m = new LinearLayout.LayoutParams(0, -1, 1); m.leftMargin = m.rightMargin = (int) (2 * d);
        l.addView(btn(name + "\n" + fmt(v) + " " + unit, 0xFF1C2830, new Runnable() { public void run() { numDialog(name + " [" + unit + "]", v, ok); } }), m);
        l.addView(btn("+", C_BTN, new Runnable() { public void run() { ok.set(v + stp); } }), new LinearLayout.LayoutParams((int) (36 * d), -1));
        add(l);
    }
    static String fmt(double v) { return Math.abs(v - Math.rint(v)) < 0.005 ? String.valueOf(Math.round(v)) : String.format(Locale.US, "%.1f", v); }
    private void numDialog(String title, double v, final Num n) {
        final EditText e = num(v);
        new AlertDialog.Builder(this).setTitle(title).setView(e).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { try { n.set(parse(e)); } catch (NumberFormatException x) { toast("Neplatné číslo"); } } }).setNegativeButton("Zrušit", null).show();
    }
    private EditText num(double v) { EditText e = new EditText(this); e.setText(String.format(Locale.US, v == Math.rint(v) ? "%.0f" : "%.2f", v)); e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED); e.setSelectAllOnFocus(true); return e; }
    private static double parse(EditText e) { return Double.parseDouble(e.getText().toString().trim().replace(',', '.')); }

    private void panel() {
        side.removeAllViews();
        if (sel >= 0 && sel < f.pts.size()) pointPanel(f.pts.get(sel)); else planPanel();
    }
    private void pointPanel(final FlightPlan.P p) {
        head("Bod " + (sel + 1) + " / " + f.pts.size());
        row(btn("◀", C_BTN, new Runnable() { public void run() { sel = (sel + f.pts.size() - 1) % f.pts.size(); show(); } }), btn("▶", C_BTN, new Runnable() { public void run() { sel = (sel + 1) % f.pts.size(); show(); } }), btn("Plán", C_BTN, new Runnable() { public void run() { sel = -1; show(); } }));
        if (!f.ground()) val(f.altRef == FlightPlan.AGL ? "Výška nad terénem" : "Výška nad startem", "m", p.alt, 1, -200, 1000, new Num() { public void set(double v) { p.alt = v; } });
        val(p.speed > 0 ? "Rychlost" : "Rychlost (podle plánu)", "m/s", p.speed > 0 ? p.speed : f.speed, 0.5, 0, f.vCap(), new Num() { public void set(double v) { p.speed = v < 0.3 ? 0 : v; } });
        if (!f.plane()) val("Čekat v bodě", "s", p.hold, 1, 0, 3600, new Num() { public void set(double v) { p.hold = (int) Math.round(v); } });
        if (curves && f.curve == FlightPlan.C_BEZIER && quick != null && quick.f.pts.size() == f.pts.size()) {
            final double[] v = quick.handle(sel); final double l = Math.hypot(v[0], v[1]), dir = Traj.hdg(v[0], v[1]);
            head("Vektor křivky" + (p.hSet ? "" : " (automatický)"));
            val("Délka", "m", l, 1, 0, 500, new Num() { public void set(double x) { vec(p, x, dir, v[2]); } });
            val("Směr", "°", dir, 5, -360, 720, new Num() { public void set(double x) { vec(p, Math.max(0.1, l), x, v[2]); } });
            if (!f.ground()) val("Stoupání", "m", v[2], 0.5, -300, 300, new Num() { public void set(double x) { vec(p, l, dir, x); } });
            if (p.hSet) add(btn("Vektor automaticky", C_BTN, new Runnable() { public void run() { p.hSet = false; p.hE = p.hN = p.hU = 0; changed(); } }));
        }
        row(btn(p.gate ? "Brána ✓" : "Brána", p.gate ? 0xFFE65100 : C_BTN, new Runnable() { public void run() { p.gate = !p.gate; changed(); } }), btn("Vložit za", C_BTN, new Runnable() { public void run() { insertAfter(sel); } }));
        if (p.gate) val("Šířka brány", "m", p.gateW, 0.1, 0.3, 50, new Num() { public void set(double v) { p.gateW = v; } });
        add(btn(String.format(Locale.US, "%.7f\n%.7f", p.lat, p.lon), 0xFF1C2830, new Runnable() { public void run() { posDialog(p); } }));
        add(btn("Smazat bod", 0xFFB71C1C, new Runnable() { public void run() { f.pts.remove(sel); sel = Math.min(sel, f.pts.size() - 1); changed(); } }));
    }
    private void show() { panel(); map.invalidate(); prof.invalidate(); }
    private void vec(FlightPlan.P p, double l, double dir, double up) { p.hSet = true; p.hE = l * Math.sin(Math.toRadians(dir)); p.hN = l * Math.cos(Math.toRadians(dir)); p.hU = up; }
    private void insertAfter(int i) {
        if (quick == null || quick.n < 2 || i < 0) return; int j = i + 1; FlightPlan.P a = f.pts.get(i), n = a.copy(); n.hold = 0; n.gate = false; n.hSet = false;
        if (j < f.pts.size()) { int k = quick.idx((quick.ptS[i] + quick.ptS[j]) / 2); n.lat = f.lat(quick.N[k]); n.lon = f.lon(quick.E[k]); if (!f.ground()) n.alt = quick.A[k]; }
        else { int k = quick.n - 1, m = Math.max(0, quick.idx(quick.len - 2)); double de = quick.E[k] - quick.E[m], dn = quick.N[k] - quick.N[m], l = Math.max(0.1, Math.hypot(de, dn)); n.lat = f.lat(quick.N[k] + dn / l * 10); n.lon = f.lon(quick.E[k] + de / l * 10); }
        f.pts.add(j, n); sel = j; changed();
    }
    private void posDialog(final FlightPlan.P p) {
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        final EditText a = num(0), b = num(0); a.setText(String.format(Locale.US, "%.8f", p.lat)); b.setText(String.format(Locale.US, "%.8f", p.lon)); l.addView(a); l.addView(b);
        new AlertDialog.Builder(this).setTitle("Zeměpisná šířka a délka").setView(l).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            try { double x = parse(a), y = parse(b); if (!FlightPlan.okLL(x, y)) throw new NumberFormatException(); p.lat = x; p.lon = y; changed(); } catch (NumberFormatException e) { toast("Neplatná poloha"); } } }).setNegativeButton("Zrušit", null).show();
    }
    private void choose(String title, String[] it, int cur, final Num n) {
        new AlertDialog.Builder(this).setTitle(title).setSingleChoiceItems(it, cur, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { dd.dismiss(); n.set(w); changed(); } }).show();
    }
    private void planPanel() {
        head("Plán");
        add(btn("Stroj: " + FlightPlan.VEH[f.veh], 0xFF1C2830, new Runnable() { public void run() { vehDialog(); } }));
        val("Rychlost", "m/s", f.speed, 0.5, Math.max(0.3, f.vMin()), f.vCap(), new Num() { public void set(double v) { f.speed = v; } });
        add(btn("Křivka: " + FlightPlan.CURVE[f.curve], 0xFF1C2830, new Runnable() { public void run() { choose("Trajektorie mezi body", curves ? FlightPlan.CURVE : new String[] { FlightPlan.CURVE[0], FlightPlan.CURVE[1] }, f.curve, new Num() { public void set(double v) { f.curve = (int) v; } }); } }));
        if (!f.ground()) {
            add(btn("Výšky: " + (f.altRef == FlightPlan.AGL ? "nad terénem" : "nad startem"), 0xFF1C2830, new Runnable() { public void run() { choose("Výšky bodů", new String[] { "Nad místem startu (jako INAV)", "Nad terénem (kopíruje svah)" }, f.altRef, new Num() { public void set(double v) { f.altRef = (int) v; } }); } }));
            add(btn("Kurz: " + FlightPlan.YAW[f.yawMode], 0xFF1C2830, new Runnable() { public void run() { choose("Natočení stroje", FlightPlan.YAW, f.yawMode, new Num() { public void set(double v) { f.yawMode = (int) v; if (v == FlightPlan.Y_POI) { pickPoi = true; pickHome = false; labels(); toast("Klepni do mapy na cíl, na který se má dron dívat"); } } }); } }));
            if (f.yawMode == FlightPlan.Y_FIXED) val("Kurz", "°", f.yawFix, 5, 0, 359, new Num() { public void set(double v) { f.yawFix = v; } });
            add(btn("Konec: " + FlightPlan.END[f.end], 0xFF1C2830, new Runnable() { public void run() { choose("Po poslední bodě", FlightPlan.END, f.end, new Num() { public void set(double v) { f.end = (int) v; } }); } }));
        }
        val("Počet kol", "", f.loops, 1, 1, 99, new Num() { public void set(double v) { f.loops = (int) Math.round(v); } });
        add(btn(Double.isNaN(f.homeLat) ? "Start: první bod" : "Start: zadaný v mapě", 0xFF1C2830, new Runnable() { public void run() {
            new AlertDialog.Builder(MissionActivity.this).setTitle("Místo startu (nula výšek)").setItems(new String[] { "Klepnout do mapy", "Poloha dronu z INAV", "První bod trasy" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                if (w == 0) { pickHome = true; pickPoi = false; labels(); } else if (w == 1) { if (link != null && link.up && link.st.fix >= 2) { f.homeLat = link.st.lat; f.homeLon = link.st.lon; changed(); } else toast("Dron není připojený nebo nemá GPS – připojíš ho přes Nahrát…"); } else { f.homeLat = f.homeLon = Double.NaN; changed(); } } }).show(); } }));
        head("Limity stroje");
        val("Zrychlení v zatáčce", "m/s²", f.aLat, 0.5, 0.3, 40, new Num() { public void set(double v) { f.aLat = v; } });
        val("Rozjezd a brzdění", "m/s²", f.aLong, 0.5, 0.3, 40, new Num() { public void set(double v) { f.aLong = v; } });
        if (!f.ground()) {
            val("Stoupání", "m/s", f.vUp, 0.5, 0.2, 30, new Num() { public void set(double v) { f.vUp = v; } });
            val("Klesání", "m/s", f.vDown, 0.5, 0.2, 30, new Num() { public void set(double v) { f.vDown = v; } });
            val("Odstup od překážek", "m", f.clear, 1, 0, 50, new Num() { public void set(double v) { f.clear = v; } });
            val("Nejvyšší výška", "m", maxAlt(), 5, 2, 500, new Num() { public void set(double v) { prefs.edit().putFloat("maxAlt", (float) v).commit(); } });
        }
        val("Nejdál od startu", "m", maxDist(), 50, 10, 5000, new Num() { public void set(double v) { prefs.edit().putFloat("maxDist", (float) v).commit(); } });
    }

    // ------------------------------------------------------------ dialogy
    private void vehDialog() { choose("Stroj (rychlosti a limity jako v simulaci)", FlightPlan.VEH, f.veh, new Num() { public void set(double v) { f.setVeh((int) v); } }); }

    private void fxDialog() {
        new AlertDialog.Builder(this).setTitle("Efekt").setItems(FlightPlan.FX, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int k) { fxParams(k); } }).show();
    }
    private void fxParams(final int k) {
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        final EditText[] e = new EditText[6]; double big = f.plane() ? (f.veh == FlightPlan.V_CORSAIR ? 6 : 4) : f.ground() ? 0.3 : 1; final String[] nm = FlightPlan.FX_P[k];
        for (int i = 0; i < 4; i++) if (nm[i].length() > 0 && !(f.ground() && i == 2)) e[i] = field(l, nm[i], FlightPlan.FX_D[k][i] * (i < 2 ? big : 1));
        if (!f.ground()) e[4] = field(l, "Výška [m]", k == 13 ? 2 : f.plane() ? 40 : 10); e[5] = field(l, "Natočení [°]", 0);
        ScrollView sv = new ScrollView(this); sv.addView(l); final boolean has = !f.pts.isEmpty();
        AlertDialog.Builder b = new AlertDialog.Builder(this).setTitle(FlightPlan.FX[k] + " kolem středu mapy").setView(sv).setPositiveButton(has ? "Nahradit trasu" : "Vložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { fxApply(k, e, false); } }).setNegativeButton("Zrušit", null);
        if (has) b.setNeutralButton("Přidat na konec", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { fxApply(k, e, true); } });
        b.show();
    }
    private EditText field(LinearLayout l, String t, double v) { TextView q = new TextView(this); q.setText(t); l.addView(q); EditText e = num(v); l.addView(e); return e; }
    private void fxApply(int k, EditText[] e, boolean app) {
        try {
            double[] p = FlightPlan.FX_D[k].clone(); for (int i = 0; i < 4; i++) if (e[i] != null) p[i] = parse(e[i]);
            double alt = e[4] == null ? 0 : parse(e[4]);
            List<FlightPlan.P> l = FlightPlan.effect(k, map.cLat, map.cLon, p, alt, parse(e[5]), 12);
            if (!app) f.pts.clear(); if (f.pts.size() + l.size() > 1000) { toast("Moc bodů"); return; }
            f.pts.addAll(l); if (FlightPlan.fxCurved(k) && f.curve == FlightPlan.C_LINE) f.curve = FlightPlan.C_SMOOTH; else if (!app && !FlightPlan.fxCurved(k) && !f.plane()) f.curve = FlightPlan.C_LINE;
            sel = -1; changed(); map.fit();
        } catch (NumberFormatException x) { toast("Neplatné číslo"); }
    }
    private void wholeDialog() {
        if (f.pts.isEmpty()) { toast("Plán je prázdný"); return; }
        String[] it = { "Přesunout na střed mapy", "Otočit…", "Změnit velikost…", "Zvýšit nebo snížit…", "Posunout na sever / východ…", "Obrátit směr", "Zrcadlit", "Uzavřít okruh", "Zvednout nad překážky", "Smazat všechno" };
        new AlertDialog.Builder(this).setTitle("Celá trasa").setItems(it, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            switch (w) {
                case 0: { double[] c = f.centroid(); f.transform((map.cLon - c[1]) * FlightPlan.kLon(c[0]), (map.cLat - c[0]) * FlightPlan.K, 0, 1, 0); changed(); break; }
                case 1: numDialog("Otočit po směru hodin [°]", 90, new Num() { public void set(double v) { f.transform(0, 0, v, 1, 0); changed(); } }); break;
                case 2: numDialog("Velikost [%]", 100, new Num() { public void set(double v) { f.transform(0, 0, 0, Math.max(1, Math.min(2000, v)) / 100, 0); changed(); } }); break;
                case 3: numDialog("Změna výšky [m]", 5, new Num() { public void set(double v) { f.transform(0, 0, 0, 1, v); changed(); } }); break;
                case 4: numDialog("Na sever [m] (− = na jih)", 0, new Num() { public void set(final double n) { numDialog("Na východ [m] (− = na západ)", 0, new Num() { public void set(double e) { f.transform(e, n, 0, 1, 0); changed(); } }); } }); break;
                case 5: f.reverse(); changed(); break;
                case 6: f.mirror(); changed(); break;
                case 7: if (f.pts.size() > 2) { FlightPlan.P a = f.pts.get(0).copy(); a.hold = 0; f.pts.add(a); changed(); } break;
                case 8: lift(); break;
                default: f.pts.clear(); sel = -1; changed();
            }
        } }).show();
    }
    private void lift() {
        final FlightPlan c = f.copy(); toast("Počítám…");
        new Thread("lift") { public void run() { int r; boolean nt = false; try { Traj t = new Traj(c); Traj.Env e = env(t); t.resolve(e); nt = t.noTerrain || t.noBld; r = Traj.lift(c, e); } catch (Throwable x) { r = -1; } final int q = r; final boolean noT = nt;
            h.post(new Runnable() { public void run() { if (dead) return; if (noT) { toast("Chybí výšky terénu nebo budovy – připoj internet a zkus to znovu"); return; } if (q < 0) toast("Nepodařilo se – uprav trasu ručně"); else if (q == 0) toast("Trasa už má dostatečný odstup"); else { f = c; changed(); toast("Trasa zvednutá nad terén a budovy"); } } }); } }.start();
    }
    private void checkDialog() {
        final Traj t = best(); if (f.pts.size() < 2) { toast("Přidej aspoň dva body"); return; } if (t == null) { toast("Ještě počítám terén a budovy"); return; }
        final List<Traj.Issue> l = t.check(maxAlt(), maxDist());
        if (l.isEmpty()) { new AlertDialog.Builder(this).setTitle("Bez výhrad").setMessage(String.format(Locale.US, "Odstup od terénu a budov aspoň %.0f m.\n\nBudovy jsou z OpenStreetMap a výšky z map. Stromy, dráty a novostavby kontrola nevidí.", f.clear)).setPositiveButton("OK", null).show(); return; }
        String[] it = new String[l.size()]; for (int i = 0; i < it.length; i++) it[i] = (l.get(i).bad ? "⚠ " : "· ") + l.get(i).text;
        new AlertDialog.Builder(this).setTitle("Kontrola (klepni = ukázat místo)").setItems(it, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { int i = t.idx(l.get(w).s); if (t.n > 1) { map.cLat = f.lat(t.N[i]); map.cLon = f.lon(t.E[i]); sel = t.seg[i]; show(); } } })
                .setPositiveButton("Zvednout nad překážky", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { lift(); } }).setNegativeButton("Zavřít", null).show();
    }

    private void simulate() {
        if (f.pts.size() < 2) { toast("Přidej aspoň dva body"); return; }
        Intent i = new Intent(this, SimActivity.class); i.putExtra("fplan", f.toJson().toString()); i.putExtra("lat", f.oLat()); i.putExtra("lon", f.oLon()); startActivityForResult(i, REQ_SIM);
    }
    @Override protected void onActivityResult(int rq, int rc, Intent i) {
        if (rq != REQ_SIM || rc != RESULT_OK || i == null || i.getStringExtra("fplan") == null) return;
        try { f = FlightPlan.fromJson(new JSONObject(i.getStringExtra("fplan"))); changed(); toast("Úpravy ze simulace převzaty (Zpět je vrátí)"); } catch (Exception e) { toast("Plán ze simulace nejde přečíst"); }
    }

    // ------------------------------------------------------------ soubory
    private static File dir(boolean routes) { File x = new File(Environment.getExternalStorageDirectory(), routes ? "MAROS/routes" : "MAROS/missions"); x.mkdirs(); return x; }
    private void fileDialog() {
        new AlertDialog.Builder(this).setTitle("Soubor (MAROS/missions)").setItems(new String[] { "Uložit plán", "Otevřít…", "Export pro INAV, PC, Google Earth…", "Přejmenovat…", "Nový prázdný plán" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) save(0); else if (w == 1) openDialog(); else if (w == 2) new AlertDialog.Builder(MissionActivity.this).setTitle("Export").setItems(PlanIo.FMT, new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int k) { save(k); } }).show();
            else if (w == 3) rename(null); else { f = new FlightPlan(); sel = -1; changed(); }
        } }).show();
    }
    private void rename(final Runnable then) {
        final EditText e = new EditText(this); e.setText(f.name); e.setSelectAllOnFocus(true);
        new AlertDialog.Builder(this).setTitle("Název plánu").setView(e).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { String s = e.getText().toString().trim(); if (s.length() > 0) { f.name = s; changed(); if (then != null) then.run(); } } }).setNegativeButton("Zrušit", null).show();
    }
    private void save(final int k) {
        if (f.pts.isEmpty()) { toast("Plán je prázdný"); return; }
        if ("mise".equals(f.name)) { rename(new Runnable() { public void run() { if (!"mise".equals(f.name)) save(k); else write(k); } }); return; }
        write(k);
    }
    private void write(final int k) {
        try {
            Traj t = best(); if (t == null) { t = new Traj(f); t.resolve(null); if (f.altRef == FlightPlan.AGL && k > 0 && k < 3) { toast("Ještě počítám terén, zkus to za chvíli"); return; } }
            final byte[] b = PlanIo.write(k, t).getBytes("UTF-8"); final File o = new File(dir(k == 6), f.name.replaceAll("[^\\p{L}\\p{N}._ -]+", "_") + PlanIo.EXT[k]);
            if (o.exists()) new AlertDialog.Builder(this).setMessage("Soubor " + o.getName() + " už existuje. Přepsat?").setPositiveButton("Přepsat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { put(o, b); } }).setNegativeButton("Zrušit", null).show(); else put(o, b);
        } catch (Exception e) { toast(e.getMessage() == null ? "Export se nepovedl" : e.getMessage()); }
    }
    private void put(File o, byte[] b) { try { FileOutputStream s = new FileOutputStream(o); try { s.write(b); } finally { s.close(); } toast("Uloženo: " + o.getParentFile().getName() + "/" + o.getName()); } catch (Exception e) { toast("Uložení se nepovedlo: " + e.getMessage()); } }
    private void openDialog() {
        final List<File> l = new ArrayList<File>(); File[] ds = { dir(false), dir(true), new File(Environment.getExternalStorageDirectory(), "Download"), new File(Environment.getExternalStorageDirectory(), "Download/MAROS") };
        for (File x : ds) { File[] q = x.listFiles(); if (q == null) continue; Arrays.sort(q); boolean own = x.getPath().contains("MAROS/"); for (File y : q) { String n = y.getName().toLowerCase(Locale.ROOT); if (y.isFile() && y.length() < 8000000 && (n.matches(".*\\.(mission|gpx|kml)$") || n.matches(".*\\.(plan|mise)\\.json$") || own && n.matches(".*\\.(json|csv)$"))) l.add(y); } }
        if (l.isEmpty()) { toast("V MAROS/missions, MAROS/routes ani ve Stažených není žádná mise"); return; }
        String[] it = new String[l.size()]; for (int i = 0; i < it.length; i++) it[i] = l.get(i).getParentFile().getName() + " / " + l.get(i).getName();
        new AlertDialog.Builder(this).setTitle("Otevřít").setItems(it, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            try {
                File x = l.get(w); byte[] b = new byte[(int) x.length()]; FileInputStream s = new FileInputStream(x); try { int o = 0, r; while (o < b.length && (r = s.read(b, o, b.length - o)) > 0) o += r; } finally { s.close(); }
                int v = f.veh; FlightPlan q = PlanIo.read(x.getName(), b); if (!new String(b, 0, Math.min(200, b.length), "UTF-8").contains("maros-flightplan")) q.veh = v; f = q; sel = -1; if (f.curve > FlightPlan.C_SMOOTH) curves = true; labels(); changed(); map.fit(); toast("Načteno " + f.pts.size() + " bodů");
            } catch (Exception e) { toast("Nejde načíst: " + (e.getMessage() == null ? "poškozený soubor" : e.getMessage())); }
        } }).show();
    }

    // ------------------------------------------------------------ nahrani do INAV
    private InavLink link; private String upMsg = ""; private List<InavProto.Wp> up; private int upI, rdI; private Runnable whenUp; private boolean saveFc;
    private void uploadDialog() {
        final boolean on = link != null && link.up;
        new AlertDialog.Builder(this).setTitle(on ? "INAV připojen" + (link.st.armed ? " – ARMOVÁNO" : "") : "Nahrát do dronu").setItems(new String[] { "Nahrát do INAV (do vypnutí)", "Nahrát do INAV a uložit natrvalo", "Načíst misi z INAV", "IP Sensor Hubu Drone…", "Letový počítač hubu: přes kokpit…" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0 || w == 1) { saveFc = w == 1; prepUpload(); }
            else if (w == 2) connect(new Runnable() { public void run() { rdI = 0; up = null; link.send(InavProto.MSP_WP_GETINFO, null, "rinfo"); } });
            else if (w == 3) hostDialog(null);
            else { new AlertDialog.Builder(MissionActivity.this).setTitle("Letový počítač Sensor Hubu Drone").setMessage("Uložím misi pro PC. V programu MAROS ji otevři v záložce Mise, pošli do kokpitu a nahraj přes MISSION CTRL. Nejvýš 24 bodů a výška do limitu hubu (výchozí 8 m).").setPositiveButton("Uložit misi pro PC", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) { save(2); } }).setNegativeButton("Zrušit", null).show(); }
        } }).show();
    }
    private void prepUpload() {
        final Traj t = best(); if (f.pts.size() < 2) { toast("Přidej aspoň dva body"); return; } if (t == null) { toast("Ještě počítám terén a budovy, zkus to za chvíli"); return; }
        int bad = 0; for (Traj.Issue i : t.check(maxAlt(), maxDist())) if (i.bad) bad++;
        final Runnable go = new Runnable() { public void run() { connect(new Runnable() { public void run() { startUpload(t); } }); } };
        if (bad > 0) new AlertDialog.Builder(this).setTitle("Kontrola našla " + bad + " chyb").setMessage("Mise může vést do překážky nebo mimo limity. Nahrát ji přesto?").setPositiveButton("Ukázat chyby", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { checkDialog(); } }).setNegativeButton("Přesto nahrát", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { go.run(); } }).show();
        else go.run();
    }
    private void startUpload(Traj t) {
        if (!link.st.status) { toast("Řadič ještě neposlal stav, zkus to znovu"); return; }
        if (link.st.armed) { toast("Dron je armovaný – mise se nahrává jen na zemi s vypnutými motory"); return; }
        try { up = PlanIo.toInav(t, link.st.wpMax > 0 ? link.st.wpMax : PlanIo.INAV_MAX); } catch (Exception e) { toast(e.getMessage()); return; }
        upI = 0; msg("nahrávám 1/" + up.size()); link.send(InavProto.MSP_SET_WP, InavProto.setWp(1, up.get(0)), "up");
    }
    private void msg(String s) { upMsg = s; showInfo(); }
    private void connect(final Runnable r) {
        if (link != null && link.up) { r.run(); return; }
        String host = getSharedPreferences("inav", MODE_PRIVATE).getString("host", ""); if (host.length() == 0) { hostDialog(r); return; }
        if (link == null) link = new InavLink(this); whenUp = r; msg("připojuji " + host + "…"); link.start(host);
        h.postDelayed(new Runnable() { public void run() { if (whenUp == r && !dead) { whenUp = null; msg(""); toast("Řadič neodpovídá. Zkontroluj IP hubu a zavři panel INAV nebo Configurator – připojit se může jen jeden."); link.stop(); } } }, 8000);
    }
    private void hostDialog(final Runnable r) {
        final SharedPreferences ip = getSharedPreferences("inav", MODE_PRIVATE); final EditText e = new EditText(this); e.setText(ip.getString("host", "sensor-hub-drone.local"));
        new AlertDialog.Builder(this).setTitle("IP Sensor Hubu Drone").setView(e).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { ip.edit().putString("host", e.getText().toString().trim()).commit(); if (link != null) link.stop(); link = null; if (r != null) connect(r); } }).setNegativeButton("Zrušit", null).show();
    }
    public void onLink(final boolean on, final String m) { h.post(new Runnable() { public void run() { if (dead) return; if (on && whenUp != null) h.postDelayed(new Runnable() { public void run() { Runnable r = whenUp; whenUp = null; msg(""); if (r != null && link != null && link.up) r.run(); } }, 1200); if (!on && up != null) { boolean wr = upI >= 0; up = null; msg(wr ? "spojení s řadičem přerušeno – mise není ověřená, nahraj ji znovu" : "spojení s řadičem přerušeno při čtení"); } } }); }
    public void onState() { }
    public void onReply(final int cmd, final InavProto.Msg m, final boolean ok, final Object tag) { if (tag != null) h.post(new Runnable() { public void run() { if (!dead && link != null) reply(m, ok, String.valueOf(tag)); } }); }
    /** Nahrani: bod po bodu, pak se cela mise precte zpet a porovna. */
    private void reply(InavProto.Msg m, boolean ok, String tag) {
        if (tag.equals("up")) {
            if (up == null) return; if (!ok) { up = null; msg("nahrání selhalo u bodu " + (upI + 1)); return; }
            if (++upI < up.size()) { msg("nahrávám " + (upI + 1) + "/" + up.size()); link.send(InavProto.MSP_SET_WP, InavProto.setWp(upI + 1, up.get(upI)), "up"); }
            else { rdI = 0; msg("ověřuji…"); link.send(InavProto.MSP_WP, new byte[] { 1 }, "ver"); }
        } else if (tag.equals("ver")) {
            if (up == null) return; InavProto.Wp a = ok && m != null ? InavProto.parseWp(m.p) : null, b = up.get(rdI); boolean jump = b.action == InavProto.WPA_JUMP;
            if (a == null || a.action != b.action || a.flag != b.flag || !jump && (a.lat != b.lat || a.lon != b.lon || a.altCm != b.altCm || a.p1 != b.p1)) { msg("NESOUHLASÍ bod " + (rdI + 1) + " – nahraj znovu"); up = null; toast("Mise v řadiči nesouhlasí s plánem. Nelétej s ní a nahraj ji znovu."); return; }
            if (++rdI < up.size()) link.send(InavProto.MSP_WP, new byte[] { (byte) (rdI + 1) }, "ver");
            else if (saveFc) link.send(InavProto.MSP_WP_MISSION_SAVE, new byte[] { 0 }, "sav"); else done("");
        } else if (tag.equals("sav")) { if (ok) done(" a uloženo natrvalo"); else { up = null; msg("nahráno, ale uložení natrvalo selhalo"); } }
        else if (tag.equals("rinfo")) { if (!ok || link.st.wpCount == 0) { toast("V řadiči není mise"); return; } up = new ArrayList<InavProto.Wp>(); upI = -1; rdI = 0; link.send(InavProto.MSP_WP, new byte[] { 1 }, "rd"); }
        else if (tag.equals("rd")) {
            InavProto.Wp a = ok && m != null ? InavProto.parseWp(m.p) : null; if (a == null || up == null) { up = null; toast("Čtení mise selhalo"); return; }
            up.add(a); if (up.size() < link.st.wpCount) { msg("čtu " + up.size() + "/" + link.st.wpCount); link.send(InavProto.MSP_WP, new byte[] { (byte) (up.size() + 1) }, "rd"); return; }
            List<InavProto.Wp> l = up; up = null; msg(""); try { FlightPlan q = PlanIo.fromInav(l); if (link.st.fix >= 2) { q.homeLat = link.st.lat; q.homeLon = link.st.lon; } f = q; sel = -1; changed(); map.fit(); toast("Načteno z řadiče: " + l.size() + " bodů"); } catch (Exception e) { toast(e.getMessage()); }
        }
    }
    private void done(String s) { int n = up.size(); up = null; msg("INAV: mise nahrána a ověřena (" + n + " bodů)" + s); toast("Mise je v řadiči" + s + ". Spouští ji pilot přepínačem NAV WP nebo panel INAV."); }

    // ------------------------------------------------------------ mapa
    final class PlanView extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), t = new Paint(Paint.ANTI_ALIAS_FLAG);
        double cLat, cLon, zoom; float lx, ly, dx, dy; long at; boolean moved, multi; double pinch; int drag = -1; boolean dragVec;
        PlanView(Context c) {
            super(c); SharedPreferences o = getSharedPreferences("operator_map", MODE_PRIVATE);
            cLat = prefs.contains("lat") ? prefs.getFloat("lat", 0) : o.getFloat("lat", 49.2f); cLon = prefs.contains("lat") ? prefs.getFloat("lon", 0) : o.getFloat("lon", 16.6f); zoom = prefs.getFloat("zoom", 17.5f);
            if (!f.pts.isEmpty()) { double[] q = f.centroid(); cLat = q[0]; cLon = q[1]; }
        }
        void saveView() { prefs.edit().putFloat("lat", (float) cLat).putFloat("lon", (float) cLon).putFloat("zoom", (float) zoom).commit(); }
        double world() { return 256 * Math.pow(2, zoom); }
        float X(double lon) { return (float) ((wx(lon, world())) - wx(cLon, world()) + getWidth() / 2.0); }
        float Y(double lat) { return (float) (wy(lat, world()) - wy(cLat, world()) + getHeight() / 2.0); }
        double lonOf(float x) { return (wx(cLon, world()) + x - getWidth() / 2.0) / world() * 360 - 180; }
        double latOf(float y) { return Math.toDegrees(Math.atan(Math.sinh(Math.PI * (1 - 2 * (wy(cLat, world()) + y - getHeight() / 2.0) / world())))); }
        void fit() {
            if (f.pts.isEmpty()) return; double a = 90, b = -90, c = 180, e = -180; for (FlightPlan.P q : f.pts) { a = Math.min(a, q.lat); b = Math.max(b, q.lat); c = Math.min(c, q.lon); e = Math.max(e, q.lon); }
            cLat = (a + b) / 2; cLon = (c + e) / 2; double sp = Math.max((b - a) * FlightPlan.K, (e - c) * FlightPlan.kLon(cLat)) * 1.35 + 15, m = Math.max(150, Math.min(getWidth(), getHeight()));
            zoom = Math.max(4, Math.min(21.5, Math.log(156543.0 * Math.cos(Math.toRadians(cLat)) * m / sp) / Math.log(2))); invalidate();
        }
        @Override protected void onDraw(Canvas c) {
            c.drawColor(0xFF1A2026); int W = getWidth(), H = getHeight();
            TileCache.Source src = TileCache.aerialFor(cLat, cLon); if (src == null) src = TileCache.OSM;
            int z = (int) Math.max(TileCache.FAR_MIN, Math.min(src.maxZoom, Math.floor(zoom))); double sc = Math.pow(2, zoom - z), nz = 256 * Math.pow(2, z), x0 = wx(cLon, nz) - W / 2.0 / sc, y0 = wy(cLat, nz) - H / 2.0 / sc; float ts = (float) (256 * sc);
            p.setFilterBitmap(true); p.setColor(Color.WHITE); p.setStyle(Paint.Style.FILL);
            for (int ty = (int) Math.floor(y0 / 256); ty * 256 <= y0 + H / sc; ty++) for (int tx = (int) Math.floor(x0 / 256); tx * 256 <= x0 + W / sc; tx++) { Bitmap b = tiles.get(src, z, tx, ty, 0); if (b == null) continue; float sx = (float) ((tx * 256 - x0) * sc), sy = (float) ((ty * 256 - y0) * sc); c.drawBitmap(b, null, new RectF(sx, sy, sx + ts, sy + ts), p); }
            Traj q = quick, r = best();
            p.setStrokeCap(Paint.Cap.ROUND); p.setStyle(Paint.Style.STROKE);
            if (f.curve == FlightPlan.C_BSPLINE) { p.setStrokeWidth(1.2f * d); p.setColor(0x99FFFFFF); for (int i = 0; i + 1 < f.pts.size(); i++) c.drawLine(X(f.pts.get(i).lon), Y(f.pts.get(i).lat), X(f.pts.get(i + 1).lon), Y(f.pts.get(i + 1).lat), p); }
            if (q != null && q.n > 1) {
                int st = Math.max(1, q.n / 1500);
                for (int pass = 0; pass < 2; pass++) { float ax = X(f.lon(q.E[0])), ay = Y(f.lat(q.N[0])); p.setStrokeWidth((pass == 0 ? 7 : 4) * d); p.setColor(0xAA000000);
                    for (int i = Math.min(st, q.n - 1); ; i = Math.min(q.n - 1, i + st)) { float bx = X(f.lon(q.E[i])), by = Y(f.lat(q.N[i])); if (pass == 1) { boolean hit = r != null && r.n == q.n && r.U != null && (f.ground() ? r.O[i] - r.G[i] > 0.5 : r.U[i] - r.O[i] < f.clear); p.setColor(hit ? 0xFFFF1744 : SimBase.speedCol(q.V[i] / Math.max(0.5, q.vMax))); } c.drawLine(ax, ay, bx, by, p); ax = bx; ay = by; if (i == q.n - 1) break; } }
            }
            t.setTypeface(Typeface.DEFAULT_BOLD); t.setTextSize(11 * d);
            if (!Double.isNaN(f.homeLat)) mark(c, X(f.homeLon), Y(f.homeLat), "START", 0xFF43A047);
            if (f.yawMode == FlightPlan.Y_POI && !Double.isNaN(f.poiLat)) mark(c, X(f.poiLon), Y(f.poiLat), "CÍL", 0xFFE65100);
            for (int i = 0; i < f.pts.size(); i++) {
                FlightPlan.P w = f.pts.get(i); float x = X(w.lon), y = Y(w.lat); if (x < -80 || y < -80 || x > W + 80 || y > H + 80) continue; boolean s = i == sel;
                if (w.gate && q != null && q.n > 1 && i < q.ptS.length) { int k = q.idx(q.ptS[i]), k1 = Math.min(q.n - 1, k + 1), k0 = Math.max(0, k - 1); double hd = Math.atan2(q.E[k1] - q.E[k0], q.N[k1] - q.N[k0]); double px = w.gateW / 2 * world() / (2 * Math.PI * 6378137 * Math.cos(Math.toRadians(w.lat))); px = Math.max(px, 12 * d); float gx = (float) (Math.cos(hd) * px), gy = (float) (Math.sin(hd) * px); p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(5 * d); p.setColor(0xFFFF6D00); c.drawLine(x - gx, y - gy, x + gx, y + gy, p); }
                p.setStyle(Paint.Style.FILL); p.setColor(s ? 0xFFE040FB : w.hold > 0 ? 0xFF42A5F5 : 0xFFFFC107); c.drawCircle(x, y, (s ? 13 : 10) * d, p); t.setColor(Color.BLACK); String n = String.valueOf(i + 1); c.drawText(n, x - t.measureText(n) / 2, y + 4 * d, t);
                if (!f.ground() && (s || f.pts.size() < 40)) { String a = fmt(w.alt) + " m"; t.setColor(Color.BLACK); c.drawText(a, x + 13 * d + 1, y - 7 * d + 1, t); t.setColor(Color.WHITE); c.drawText(a, x + 13 * d, y - 7 * d, t); }
            }
            float[] v = vecEnd(); if (v != null) { FlightPlan.P w = f.pts.get(sel); p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(3 * d); p.setColor(0xFFE040FB); float x = X(w.lon), y = Y(w.lat); c.drawLine(2 * x - v[0], 2 * y - v[1], v[0], v[1], p); p.setStyle(Paint.Style.FILL); c.drawCircle(v[0], v[1], 9 * d, p); }
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xCCFFFFFF); c.drawLine(W / 2f - 8 * d, H / 2f, W / 2f + 8 * d, H / 2f, p); c.drawLine(W / 2f, H / 2f - 8 * d, W / 2f, H / 2f + 8 * d, p);
            if (link != null && link.up && link.st.fix >= 2) mark(c, X(link.st.lon), Y(link.st.lat), "DRON", link.st.armed ? 0xFFEF5350 : 0xFF29B6F6);
            t.setTypeface(Typeface.DEFAULT); t.setColor(Color.WHITE); t.setTextSize(10 * d); c.drawText(src.attribution + (r != null && !r.noTerrain ? "" : " · výšky terénu se načítají"), 6 * d, H - 6 * d, t);
        }
        void mark(Canvas c, float x, float y, String s, int col) { p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawRect(x - 7 * d, y - 7 * d, x + 7 * d, y + 7 * d, p); t.setColor(Color.WHITE); c.drawText(s, x + 10 * d, y + 4 * d, t); }
        /** Konec vektoru vybraneho bodu na obrazovce (3x zvetseny Bezier kvuli prstu). */
        float[] vecEnd() { if (!curves || f.curve != FlightPlan.C_BEZIER || sel < 0 || sel >= f.pts.size() || quick == null || quick.f.pts.size() != f.pts.size()) return null; double[] v = quick.handle(sel); FlightPlan.P w = f.pts.get(sel); return new float[] { X(w.lon + v[0] / FlightPlan.kLon(w.lat)), Y(w.lat + v[1] / FlightPlan.K) }; }
        int hit(float x, float y) { int b = -1; double bd = 24 * d; for (int i = 0; i < f.pts.size(); i++) { double q = Math.hypot(X(f.pts.get(i).lon) - x, Y(f.pts.get(i).lat) - y) - (i == sel ? 4 * d : 0); if (q < bd) { bd = q; b = i; } } return b; }
        @Override public boolean onTouchEvent(MotionEvent e) {
            int a = e.getAction() & MotionEvent.ACTION_MASK; float x = e.getX(), y = e.getY();
            if (e.getPointerCount() > 1) { double q = Math.hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1)); if (!multi) { multi = true; pinch = q; moved = true; if (drag >= 0 || dragVec) { drag = -1; dragVec = false; changed(); } } else if (pinch > 10 && q > 10) { zoom = Math.max(4, Math.min(22, zoom + Math.log(q / pinch) / Math.log(2))); pinch = q; invalidate(); } return true; }
            if (a == MotionEvent.ACTION_DOWN) { lx = dx = x; ly = dy = y; moved = multi = false; at = SystemClock.uptimeMillis(); drag = -1; dragVec = false; float[] v = vecEnd(); if (!pickHome && !pickPoi) { if (v != null && Math.hypot(v[0] - x, v[1] - y) < 24 * d) dragVec = true; else drag = hit(x, y); } getParent().requestDisallowInterceptTouchEvent(true); return true; }
            if (a == MotionEvent.ACTION_MOVE && !multi) {
                if (Math.hypot(x - dx, y - dy) > 8 * d) moved = true; if (!moved) return true;
                if (dragVec) { FlightPlan.P w = f.pts.get(sel); double up = quick.handle(sel)[2]; w.hSet = true; w.hE = (lonOf(x) - w.lon) * FlightPlan.kLon(w.lat); w.hN = (latOf(y) - w.lat) * FlightPlan.K; w.hU = up; quick = new Traj(f); prof.invalidate(); }
                else if (drag >= 0) { FlightPlan.P w = f.pts.get(drag); w.lat = latOf(y); w.lon = lonOf(x); sel = drag; quick = new Traj(f); prof.invalidate(); }
                else { double n = world(), wxc = wx(cLon, n) - (x - lx), wyc = wy(cLat, n) - (y - ly); cLon = wxc / n * 360 - 180; cLat = Math.max(-84, Math.min(84, Math.toDegrees(Math.atan(Math.sinh(Math.PI * (1 - 2 * wyc / n)))))); }
                lx = x; ly = y; invalidate(); return true;
            }
            if (a == MotionEvent.ACTION_CANCEL) { if (moved && (drag >= 0 || dragVec)) changed(); drag = -1; dragVec = false; return true; }
            if (a == MotionEvent.ACTION_UP) {
                if (multi) { multi = false; return true; }
                if (moved) { if (drag >= 0 || dragVec) changed(); drag = -1; dragVec = false; return true; }
                if (pickHome) { pickHome = false; f.homeLat = latOf(y); f.homeLon = lonOf(x); labels(); changed(); return true; }
                if (pickPoi) { pickPoi = false; f.poiLat = latOf(y); f.poiLon = lonOf(x); f.yawMode = FlightPlan.Y_POI; labels(); changed(); return true; }
                int q = drag; drag = -1; if (dragVec) { dragVec = false; return true; }
                if (q >= 0) { sel = q; show(); return true; }
                if (!add) { sel = -1; show(); return true; }
                if (f.pts.size() >= 1000) return true;
                int on = onLine(x, y); FlightPlan.P w = f.pts.isEmpty() ? new FlightPlan.P(0, 0, f.ground() ? 0 : f.plane() ? 40 : 10) : f.pts.get(on >= 0 ? on : f.pts.size() - 1).copy(); w.lat = latOf(y); w.lon = lonOf(x); w.hold = 0; w.gate = false; w.hSet = false;
                if (on >= 0) { FlightPlan.P m = f.pts.get(on + 1); w.alt = (w.alt + m.alt) / 2; f.pts.add(on + 1, w); sel = on + 1; } else { f.pts.add(w); sel = f.pts.size() - 1; }
                changed();
            }
            return true;
        }
        int onLine(float x, float y) { Traj q = quick; if (q == null || q.n < 2) return -1; double bd = 14 * d; int b = -1; for (int i = 0; i < q.n; i += Math.max(1, q.n / 2000)) { double z = Math.hypot(X(f.lon(q.E[i])) - x, Y(f.lat(q.N[i])) - y); if (z < bd) { bd = z; b = q.seg[i]; } } return b; }
    }

    // ------------------------------------------------------------ vyskovy profil: teren, budovy, trasa; tazeni bodu = vyska
    final class ProfileView extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), t = new Paint(Paint.ANTI_ALIAS_FLAG); int drag = -1; float y0; double a0, lo, hi; boolean hold;
        ProfileView(Context c) { super(c); }
        float X(double s) { return (float) (44 * d + s / Math.max(1, quick.len) * (getWidth() - 56 * d)); }
        float Y(double a) { return (float) (getHeight() - 8 * d - (a - lo) / (hi - lo) * (getHeight() - 24 * d)); }
        @Override protected void onDraw(Canvas c) {
            c.drawColor(0xFF0E151A); Traj q = quick; if (q == null || q.n < 2) { t.setColor(0xFF78909C); t.setTextSize(12 * d); c.drawText("Výškový profil", 10 * d, getHeight() / 2f, t); return; }
            Traj r = best(); boolean ter = r != null && r.U != null && r.n == q.n && !r.noTerrain, agl = f.altRef == FlightPlan.AGL; int st = Math.max(1, q.n / Math.max(200, getWidth() / 2));
            if (!hold) { lo = 0; hi = 5; for (int i = 0; i < q.n; i += st) { double g = ter ? agl ? 0 : r.G[i] - r.homeG : 0, o = ter ? g + r.O[i] - r.G[i] : 0; lo = Math.min(lo, Math.min(q.A[i], g)); hi = Math.max(hi, Math.max(q.A[i], o)); } hi += (hi - lo) * 0.12; }
            if (ter) for (int i = 0; i < q.n; i += st) { double g = agl ? 0 : r.G[i] - r.homeG, o = g + r.O[i] - r.G[i]; float x = X(q.S[i]); p.setStrokeWidth(Math.max(1.5f, (float) st / q.n * getWidth() + 1)); p.setColor(0xFF4E5D3A); c.drawLine(x, getHeight(), x, Y(g), p); if (o > g + 0.5) { p.setColor(0xFF8D6E63); c.drawLine(x, Y(g), x, Y(o), p); } }
            else { p.setStrokeWidth(d); p.setColor(0xFF4E5D3A); c.drawLine(X(0), Y(0), X(q.len), Y(0), p); }
            p.setStrokeWidth(2.5f * d); float ax = X(0), ay = Y(q.A[0]); for (int i = st; i < q.n; i += st) { float bx = X(q.S[i]), by = Y(q.A[i]); p.setColor(SimBase.speedCol(q.V[i] / Math.max(0.5, q.vMax))); c.drawLine(ax, ay, bx, by, p); ax = bx; ay = by; }
            t.setTextSize(10 * d); t.setTypeface(Typeface.DEFAULT_BOLD);
            for (int i = 0; i < f.pts.size() && i < q.ptS.length; i++) { float x = X(q.ptS[i]), y = Y(f.ground() ? 0 : f.pts.get(i).alt); p.setColor(i == sel ? 0xFFE040FB : 0xFFFFC107); c.drawCircle(x, y, (i == sel ? 8 : 6) * d, p); if (f.pts.size() < 40 || i == sel) { t.setColor(Color.BLACK); String s = String.valueOf(i + 1); c.drawText(s, x - t.measureText(s) / 2, y + 3.5f * d, t); } }
            t.setTypeface(Typeface.DEFAULT); t.setColor(0xFFB0BEC5); c.drawText(fmt(Math.rint(hi)) + " m", 4 * d, 12 * d, t); c.drawText(fmt(Math.rint(lo)) + " m", 4 * d, getHeight() - 6 * d, t);
            String s = (agl ? "nad terénem" : "nad startem") + (f.ground() ? "" : " · táhni bod nahoru nebo dolů"); c.drawText(s, getWidth() - t.measureText(s) - 6 * d, 12 * d, t);
        }
        @Override public boolean onTouchEvent(MotionEvent e) {
            Traj q = quick; if (q == null || q.n < 2) return true; int a = e.getAction() & MotionEvent.ACTION_MASK;
            if (a == MotionEvent.ACTION_DOWN) { drag = -1; double bd = 30 * d; for (int i = 0; i < f.pts.size() && i < q.ptS.length; i++) { double z = Math.hypot(X(q.ptS[i]) - e.getX(), (Y(f.ground() ? 0 : f.pts.get(i).alt) - e.getY()) * 0.6); if (z < bd) { bd = z; drag = i; } } if (drag >= 0) { sel = drag; y0 = e.getY(); a0 = f.pts.get(drag).alt; hold = true; show(); } }
            else if (a == MotionEvent.ACTION_MOVE && drag >= 0 && !f.ground()) { double v = a0 + (y0 - e.getY()) / (getHeight() - 24 * d) * (hi - lo); f.pts.get(drag).alt = Math.rint(v * 2) / 2; quick = new Traj(f); invalidate(); map.invalidate(); }
            else if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_CANCEL) { hold = false; if (drag >= 0) changed(); drag = -1; }
            return true;
        }
    }
}
