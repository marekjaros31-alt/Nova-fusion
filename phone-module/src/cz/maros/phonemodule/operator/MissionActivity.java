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
 * a let po trajektorii ve 3D simulaci (SimActivity, extra "fplan"). Na zacatku lobby s vyberem rezimu (FlightPlan.MODE); kazdy rezim ma svuj rozdelany plan.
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
    private boolean add = true, pickHome, pickPoi, inLobby;
    private final List<String> undo = new ArrayList<String>(), redo = new ArrayList<String>();
    private String last = "";
    private PlanView map;
    private ProfileView prof;
    private TextView info;
    private LinearLayout side, bar;
    private ScrollView sideBox;
    private Button bAdd, bMode, bCheck, bUp;
    private FrameLayout lobby; private LinearLayout editor;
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
        TileCache.Listener tl = new TileCache.Listener() { public void onTile() { if (map != null) map.postInvalidate(); h.removeCallbacks(late); h.postDelayed(late, 900); } };
        tiles = new TileCache(getFilesDir(), getCacheDir(), tl);
        dem = new DemCache(getFilesDir(), tl);
        osm = new OsmLayer(getFilesDir(), tl);
        String old = prefs.getString("plan", null);              // 1.213.0 mela jediny rozdelany plan
        if (old != null) { try { FlightPlan q = FlightPlan.fromJson(new JSONObject(old).put("mode", -1)); if (!q.pts.isEmpty() && !prefs.contains("plan." + q.mode)) prefs.edit().putString("plan." + q.mode, old).commit(); } catch (Exception ignored) { } prefs.edit().remove("plan").remove("curves").commit(); }
        inLobby = b == null || b.getBoolean("lobby", true);
        try { f = b != null && b.containsKey("plan") ? FlightPlan.fromJson(new JSONObject(b.getString("plan"))) : draft(prefs.getInt("mode", 0)); } catch (Exception e) { f = FlightPlan.fresh(0); }
        last = f.toJson().toString(); if (f.world != 0 && (demoCh = DemoLib.find(f.chap)) != null) demoOrig = demoCh.plan(); if (f.world != 0 && demoCh == null) { f = FlightPlan.fresh(f.mode); last = f.toJson().toString(); }

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xFF0B1015);
        bar = new LinearLayout(this);
        bar.setBackgroundColor(0xFF1B242C);
        bar.setPadding((int) (3 * d), (int) (2 * d), (int) (3 * d), (int) (2 * d));
        barBtn("‹ Režimy", 78, new Runnable() { public void run() { showLobby(); } });
        bMode = barBtn("", 118, new Runnable() { public void run() { showLobby(); } });
        bAdd = barBtn("", 96, new Runnable() { public void run() { add = !add; pickHome = pickPoi = false; labels(); toast(add ? "Klepnutí do mapy přidá bod, na čáru ho vloží mezi body" : "Klepnutí jen vybírá, body posouváš tažením"); } });
        barBtn("↶", 40, new Runnable() { public void run() { step(undo, redo); } });
        barBtn("↷", 40, new Runnable() { public void run() { step(redo, undo); } });
        barBtn("Stroj", 62, new Runnable() { public void run() { vehDialog(); } });
        barBtn("Efekty", 68, new Runnable() { public void run() { fxDialog(); } });
        barBtn("Celá trasa", 88, new Runnable() { public void run() { wholeDialog(); } });
        bCheck = barBtn("Kontrola", 84, new Runnable() { public void run() { checkDialog(); } });
        Button s = barBtn("▶ Simulace 3D", 112, new Runnable() { public void run() { simulate(); } });
        s.setBackgroundColor(0xFF2E7D32);
        barBtn("Soubor", 70, new Runnable() { public void run() { fileDialog(); } });
        bUp = barBtn("Nahrát…", 108, new Runnable() { public void run() { uploadDialog(); } });
        bUp.setBackgroundColor(0xFFE65100);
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
        editor = root; lobby = new FrameLayout(this);
        FrameLayout all = new FrameLayout(this); all.addView(root); all.addView(lobby); setContentView(all);
        labels(); rebuild(); panel();
        if (inLobby) showLobby(); else lobby.setVisibility(View.GONE);
    }

    @Override protected void onSaveInstanceState(Bundle o) { super.onSaveInstanceState(o); o.putString("plan", f.toJson().toString()); o.putBoolean("lobby", inLobby); }
    @Override protected void onPause() { super.onPause(); keep(); map.saveView(); }
    @Override public void onBackPressed() { if (inLobby && lobbyDemo >= 0) { lobbyDemo = -1; showLobby(); } else if (inLobby) super.onBackPressed(); else showLobby(); }

    // ------------------------------------------------------------ lobby: vyber rezimu
    private static final int[] M_COL = { 0xFF1565C0, 0xFF6A1B9A, 0xFFE65100, 0xFF2E7D32, 0xFF00838F, 0xFFC62828, 0xFF00695C, 0xFF455A64, 0xFF8D6E00 };
    private static final String[] M_TXT = {
            "Běžné mise po bodech: focení, okruhy, spirály. Letí je samotný INAV, nahraješ je přímo do řadiče.",
            "Experimentální. Bézier s vektory a B-spline. Dron letí přesně po křivce přes Sensor Hub Drone.",
            "Závodní trať s branami, každý nový bod je brána. Dron ji proletí sám přes Sensor Hub Drone.",
            "Trasy pro Bixler 2, Toro 300, Corsair a T-Rex. Vzlétneš ručně, trasu pak odletí řadič Fly Unit.",
            "Trasa po zemi pro RC Car Chassis. Uloží se do MAROS/routes, odkud ji načte navigace.",
            "Řízení směrem tahu: přemety, Split-S a halová trať jako v Curychu. Zatím jen simulace.",
            "Mise pro DJI Mavic Pro s kamerou, větrem a odhadem baterie. Letí ji aplikace Litchi, odsud ji vyexportuješ." };
    private void keep() { if (!inLobby && f.world != 0) { prefs.edit().putString("demo." + f.chap, f.toJson().toString()).commit(); return; } if (!inLobby) prefs.edit().putString("plan." + f.mode, f.toJson().toString()).putInt("mode", f.mode).commit(); }
    /** Rozdelany plan rezimu, jinak prazdny s vychozim nastavenim. */
    private FlightPlan draft(int m) { try { FlightPlan q = FlightPlan.fromJson(new JSONObject(prefs.getString("plan." + m, ""))); if (q.mode == m) return q; } catch (Exception ignored) { } return FlightPlan.fresh(m); }
    private void showLobby() {
        if (hub != null && !closeHub()) return;
        if (!inLobby && f.world != 0) { keep(); showDemo(f.mode); return; }
        lobbyDemo = -1; if (!inLobby) map.saveView(); keep(); inLobby = true; pickHome = pickPoi = false; labels(); lobby.removeAllViews(); lobby.setBackgroundColor(0xFF0B1015); lobby.setClickable(true);
        LinearLayout v = new LinearLayout(this); v.setOrientation(LinearLayout.VERTICAL); v.setPadding((int) (10 * d), (int) (6 * d), (int) (10 * d), (int) (10 * d));
        LinearLayout top = new cz.maros.phonemodule.compat.Bar(this);
        top.addView(btn("Zpět", C_BTN, new Runnable() { public void run() { finish(); } }), new LinearLayout.LayoutParams((int) (66 * d), (int) (40 * d)));
        TextView t = new TextView(this); t.setText("Plánovač misí – co chceš naplánovat?"); t.setTextColor(Color.WHITE); t.setTextSize(18); t.setTypeface(Typeface.DEFAULT_BOLD); t.setPadding((int) (12 * d), 0, 0, 0); top.addView(t); v.addView(top);
        int mode = prefs.getInt("mode", -1);
        for (int r = 0; r < 3; r++) {
            LinearLayout l = new LinearLayout(this); LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, (int) (168 * d)); lp.topMargin = (int) (8 * d);
            for (int c = 0; c < 3; c++) { final int m = r * 3 + c; LinearLayout.LayoutParams cp = new LinearLayout.LayoutParams(0, -1, 1); if (c > 0) cp.leftMargin = (int) (8 * d); l.addView(m < FlightPlan.MODE.length + 2 ? card(m, m == mode) : new View(this), cp); }
            v.addView(l, lp);
        }
        ScrollView sv = new ScrollView(this); sv.addView(v); lobby.addView(sv); lobby.setVisibility(View.VISIBLE);
    }
    private View card(final int m, boolean lastUsed) {
        final boolean file = m >= FlightPlan.MODE.length, lib = m > FlightPlan.MODE.length; FlightPlan q = file ? null : draft(m);
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (10 * d), (int) (6 * d), (int) (10 * d), (int) (6 * d)); l.setBackgroundDrawable(Ui.round(0xFF17212A, M_COL[m], 12 * d, lastUsed ? 3 : 1));
        LinearLayout h = new LinearLayout(this); h.setGravity(Gravity.CENTER_VERTICAL); h.addView(new Glyph(this, m), new LinearLayout.LayoutParams((int) (56 * d), (int) (38 * d)));
        TextView t = new TextView(this); t.setText(lib ? "Hotové tratě" : file ? "Otevřít soubor" : FlightPlan.MODE[m]); t.setTextColor(Color.WHITE); t.setTextSize(16); t.setTypeface(Typeface.DEFAULT_BOLD); t.setPadding((int) (8 * d), 0, 0, 0); h.addView(t); l.addView(h);
        TextView x = new TextView(this); x.setText(lib ? "Extrémní tratě pro každý model. Umístíš je kamkoliv a nahraješ do stroje." : file ? "Uložený plán, mise z INAV Configuratoru, Litchi, GPX, KML nebo trasa podvozku. Režim se vybere sám." : M_TXT[m]); x.setTextColor(0xFFB0BEC5); x.setTextSize(12); l.addView(x, new LinearLayout.LayoutParams(-1, 0, 1));
        TextView s = new TextView(this); s.setText(lib ? DemoLib.TR.length + " tratí ›" : file ? "MAROS/missions a Stažené" : q.pts.isEmpty() ? "Nový plán ›" : "Pokračovat: " + ("mise".equals(q.name) ? "" : q.name + ", ") + body(q.pts.size()) + " ›"); s.setTextColor(file || q.pts.isEmpty() ? 0xFF90A4AE : 0xFFFFC107); s.setTextSize(12); s.setTypeface(Typeface.DEFAULT_BOLD); s.setSingleLine(true); l.addView(s);
        if (!file) { int n = 0; for (DemoLib.Chapter c : DemoLib.CH[m]) if (prefs.getBoolean("demo.done." + c.id(), false)) n++; LinearLayout.LayoutParams bp = new LinearLayout.LayoutParams(-1, (int) (32 * d)); bp.topMargin = (int) (4 * d); l.addView(btn("🎬 Demo a lekce" + (n > 0 ? "  " + n + "/" + DemoLib.CH[m].length + " ✓" : ""), M_COL[m], new Runnable() { public void run() { showDemo(m); } }), bp); }
        l.setClickable(true); l.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { if (lib) tracksDialog(-1); else if (file) openDialog(); else enter(draft(m)); } });
        return l;
    }
    static String body(int n) { return n + (n == 1 ? " bod" : n < 5 && n > 0 ? " body" : " bodů"); }
    /** Otevre editor s planem; rezim urcuje plan. Zpet se pocita znovu od tohoto planu. */
    private void enter(FlightPlan q) {
        if (q.world == 0) demoCh = null; if (f != null && !inLobby) map.saveView();
        inLobby = false; lobbyDemo = -1; f = q; sel = -1; add = q.world == 0; undo.clear(); redo.clear(); last = f.toJson().toString(); lobby.setVisibility(View.GONE); keep(); labels(); rebuild(); panel();
        if (f.world == 0 && f.pts.isEmpty() && map.atSea()) { SharedPreferences o = getSharedPreferences("operator_map", MODE_PRIVATE); map.cLat = prefs.getFloat("lat", o.getFloat("lat", 49.2f)); map.cLon = prefs.getFloat("lon", o.getFloat("lon", 16.6f)); map.zoom = prefs.getFloat("zoom", 17.5f); }
        map.post(new Runnable() { public void run() { map.fit(); } });
        if (f.pts.isEmpty()) toast(f.mode == FlightPlan.M_FPV || f.mode == FlightPlan.M_RACE ? "Klepni do mapy a stav brány, nebo zvol Efekty › FPV trať" : "Klepni do mapy a přidej body, nebo zvol Efekty");
    }
    // ------------------------------------------------------------ demo: kapitoly rezimu, lekce, hotove trate, umisteni do reality
    private int lobbyDemo = -1, demoStep; private DemoLib.Chapter demoCh; private FlightPlan demoOrig; private boolean simRun;
    private void showDemo(final int m) {
        inLobby = true; lobbyDemo = m; pickHome = pickPoi = false; lobby.removeAllViews(); lobby.setBackgroundColor(0xFF0B1015); lobby.setClickable(true);
        LinearLayout v = new LinearLayout(this); v.setOrientation(LinearLayout.VERTICAL); v.setPadding((int) (10 * d), (int) (6 * d), (int) (10 * d), (int) (10 * d)); LinearLayout top = new cz.maros.phonemodule.compat.Bar(this);
        top.addView(btn("‹ Režimy", C_BTN, new Runnable() { public void run() { lobbyDemo = -1; showLobby(); } }), new LinearLayout.LayoutParams((int) (82 * d), (int) (40 * d)));
        TextView t = new TextView(this); t.setText("Demo: " + FlightPlan.MODE[m]); t.setTextColor(Color.WHITE); t.setTextSize(18); t.setTypeface(Typeface.DEFAULT_BOLD); t.setPadding((int) (12 * d), 0, (int) (12 * d), 0); top.addView(t, new LinearLayout.LayoutParams(0, -2, 1));
        top.addView(btn("Hotové tratě…", 0xFF8D6E00, new Runnable() { public void run() { tracksDialog(m); } }), new LinearLayout.LayoutParams((int) (120 * d), (int) (40 * d))); v.addView(top);
        DemoLib.Chapter[] ch = DemoLib.CH[m];
        for (int i = 0; i < ch.length; i += 2) { LinearLayout l = new LinearLayout(this); LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, (int) (138 * d)); lp.topMargin = (int) (8 * d); for (int k = i; k < i + 2; k++) { LinearLayout.LayoutParams cp = new LinearLayout.LayoutParams(0, -1, 1); if (k > i) cp.leftMargin = (int) (8 * d); l.addView(k < ch.length ? chapter(ch[k], k + 1) : new View(this), cp); } v.addView(l, lp); }
        ScrollView sv = new ScrollView(this); sv.addView(v); lobby.addView(sv); lobby.setVisibility(View.VISIBLE);
    }
    private View chapter(final DemoLib.Chapter c, int no) {
        boolean ex = "Extrém".equals(c.kind); LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (10 * d), (int) (6 * d), (int) (10 * d), (int) (6 * d)); l.setBackgroundDrawable(Ui.round(0xFF17212A, ex ? 0xFFFF6D00 : M_COL[c.mode], 12 * d, ex ? 2 : 1));
        TextView k = new TextView(this); k.setText(no + ". " + c.kind + " · " + DemoWorld.NAME[c.world] + (prefs.getBoolean("demo.done." + c.id(), false) ? " · ✓ hotovo" : "")); k.setTextColor(ex ? 0xFFFFAB40 : 0xFF4FC3F7); k.setTextSize(12); l.addView(k);
        TextView t = new TextView(this); t.setText(c.title); t.setTextColor(Color.WHITE); t.setTextSize(16); t.setTypeface(Typeface.DEFAULT_BOLD); l.addView(t); TextView x = new TextView(this); x.setText(c.desc); x.setTextColor(0xFFB0BEC5); x.setTextSize(12); l.addView(x, new LinearLayout.LayoutParams(-1, 0, 1));
        LinearLayout b = new LinearLayout(this); Button p = btn("▶ Ukázka", 0xFF2E7D32, new Runnable() { public void run() { openChapter(c, true); } }), q = btn("Lekce ›", C_ON, new Runnable() { public void run() { openChapter(c, false); } }); LinearLayout.LayoutParams a = new LinearLayout.LayoutParams(0, (int) (36 * d), 1); a.rightMargin = (int) (6 * d); b.addView(p, a); b.addView(q, new LinearLayout.LayoutParams(0, (int) (36 * d), 1)); l.addView(b); return l;
    }
    private void openChapter(DemoLib.Chapter c, boolean show) {
        FlightPlan q = null; if (!show) try { q = FlightPlan.fromJson(new JSONObject(prefs.getString("demo." + c.id(), ""))); if (q.world != c.world || !q.chap.equals(c.id()) || q.pts.isEmpty()) q = null; } catch (Exception ignored) { }
        demoCh = c; demoOrig = c.plan(); demoStep = 0; simRun = false; enter(q != null ? q : demoOrig.copy()); if (show) simulate();
    }
    /** Karta lekce nad panelem: text kroku, splneni ukolu, ukazka a umisteni do reality. */
    private void lesson() {
        if (demoCh == null || f.world == 0) return; final DemoLib.Step[] st = demoCh.steps; demoStep = Math.max(0, Math.min(st.length - 1, demoStep)); DemoLib.Step q = st[demoStep]; boolean ok = DemoLib.done(q.task, demoOrig, f, simRun), task = q.task != DemoLib.T_READ && q.task != DemoLib.T_REAL;
        LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding((int) (8 * d), (int) (6 * d), (int) (8 * d), (int) (6 * d)); box.setBackgroundDrawable(Ui.round(0xFF10261A, task && !ok ? 0xFFFFC107 : 0xFF43A047, 10 * d, 2)); TextView t = new TextView(this); t.setTextColor(0xFFFFC107); t.setTextSize(12); t.setTypeface(Typeface.DEFAULT_BOLD); t.setText("Lekce " + (demoStep + 1) + "/" + st.length + (task ? ok ? " · ✓ splněno" : " · úkol" : "")); box.addView(t);
        TextView x = new TextView(this); x.setTextColor(Color.WHITE); x.setTextSize(13); x.setText(q.text); x.setPadding(0, (int) (2 * d), 0, (int) (5 * d)); box.addView(x); LinearLayout b = new LinearLayout(this);
        Button p = btn("‹", C_BTN, new Runnable() { public void run() { demoStep = Math.max(0, demoStep - 1); add = st[demoStep].task == DemoLib.T_ADD; labels(); panel(); } }), n = btn(demoStep == st.length - 1 ? "Kapitoly" : "Další ›", ok ? 0xFF2E7D32 : C_BTN, new Runnable() { public void run() { if (demoStep == st.length - 1) { prefs.edit().putBoolean("demo.done." + demoCh.id(), true).commit(); showLobby(); } else { demoStep++; add = st[demoStep].task == DemoLib.T_ADD; labels(); panel(); } } });
        LinearLayout.LayoutParams a = new LinearLayout.LayoutParams((int) (40 * d), (int) (34 * d)); a.rightMargin = (int) (4 * d); b.addView(p, a); b.addView(n, new LinearLayout.LayoutParams(0, (int) (34 * d), 1)); box.addView(b); LinearLayout.LayoutParams bp = new LinearLayout.LayoutParams(-1, -2); bp.bottomMargin = (int) (4 * d); side.addView(box, bp);
        add(btn("Umístit do reality…", 0xFFE65100, new Runnable() { public void run() { placeDialog(f, f.mode); } })); add(btn("Vrátit původní trať", C_BTN, new Runnable() { public void run() { f = demoOrig.copy(); sel = -1; changed(); map.fit(); } }));
    }
    /** Hotove trate: m = rezim (jen jeho stroje), -1 = vsechny z lobby. */
    private void tracksDialog(final int m) {
        final List<DemoLib.Track> l = m < 0 ? Arrays.asList(DemoLib.TR) : DemoLib.tracks(m); String[] it = new String[l.size()]; for (int i = 0; i < it.length; i++) it[i] = FlightPlan.VEH[l.get(i).veh].replaceAll(" \\(.*", "") + " · " + l.get(i).title + "\n" + l.get(i).desc;
        new AlertDialog.Builder(this).setTitle("Hotové extrémní tratě").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { FlightPlan q = l.get(w).plan(); placeDialog(q, m >= 0 ? m : q.mode); } }).setNegativeButton("Zavřít", null).show();
    }
    /** Umisteni trati na skutecnou mapu: misto, velikost, natoceni a rychlost. */
    private void placeDialog(final FlightPlan src, final int m) {
        final boolean here = !inLobby && f.world == 0; LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0); final double[] dr = hub != null && hub.up() && hub.st.pos ? new double[] { hub.st.lat, hub.st.lon } : link != null && link.up && link.st.fix >= 2 ? new double[] { link.st.lat, link.st.lon } : null;
        final android.widget.RadioGroup g = new android.widget.RadioGroup(this); String[] nm = { here ? "Na střed mapy" : "Na místo, kde jsi plánoval naposledy", "Tam, kde je teď telefon", "Tam, kde je dron" }; for (int i = 0; i < (dr != null ? 3 : 2); i++) { android.widget.RadioButton q = new android.widget.RadioButton(this); q.setId(100 + i); q.setText(nm[i]); g.addView(q); } g.check(100); l.addView(g);
        final EditText a = field(l, "Velikost [%]", 100), b = field(l, "Natočení po směru hodin [°]", 0); final android.widget.CheckBox c = new android.widget.CheckBox(this); c.setText("Plná rychlost trati (jinak bezpečné výchozí limity stroje)"); l.addView(c); ScrollView sv = new ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle("Umístit: " + src.name).setView(sv).setNegativeButton("Zrušit", null).setPositiveButton("Umístit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            try {
                double la = here ? map.cLat : prefs.getFloat("lat", Float.NaN), lo = here ? map.cLon : prefs.getFloat("lon", 0); int k = g.getCheckedRadioButtonId() - 100;
                if (k == 1) { android.location.LocationManager lm = (android.location.LocationManager) getSystemService(LOCATION_SERVICE); android.location.Location x = null; try { x = lm.getLastKnownLocation(android.location.LocationManager.GPS_PROVIDER); if (x == null) x = lm.getLastKnownLocation(android.location.LocationManager.NETWORK_PROVIDER); } catch (Throwable ignored) { } if (x == null) { toast("Poloha telefonu zatím není. Zapni GPS nebo zvol jiné místo."); return; } la = x.getLatitude(); lo = x.getLongitude(); }
                else if (k == 2 && dr != null) { la = dr[0]; lo = dr[1]; }
                if (Double.isNaN(la)) { SharedPreferences o = getSharedPreferences("operator_map", MODE_PRIVATE); la = o.getFloat("lat", 49.2f); lo = o.getFloat("lon", 16.6f); }
                final FlightPlan q = convert(src.place(la, lo, parse(b), Math.max(0.1, Math.min(10, parse(a) / 100)), c.isChecked()), m); if (src.pts.size() < 2) return;
                final Runnable go = new Runnable() { public void run() { if (here && f.mode == m) { f = q; sel = -1; labels(); changed(); map.fit(); } else { keep(); enter(q); } toast("Trať je na skutečné mapě. Doladíš ji přes Celá trasa. Zkontroluj překážky, výšky a limity, než ji nahraješ."); } }; int n = here && f.mode == m ? 0 : draft(m).pts.size();
                if (n == 0) go.run(); else new AlertDialog.Builder(MissionActivity.this).setMessage("V režimu " + FlightPlan.MODE[m] + " máš rozdělaný plán (" + body(n) + "). Nahradit ho?").setPositiveButton("Nahradit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) { go.run(); } }).setNegativeButton("Zrušit", null).show();
            } catch (NumberFormatException e) { toast("Neplatné číslo"); }
        } }).show();
    }
    /** Plan do jineho rezimu; krivky, ktere novy rezim neumi, se rozlozi na body. */
    private FlightPlan convert(FlightPlan p, int m) { FlightPlan q = p.copy(); if (!FlightPlan.curves(m)) Traj.flatten(q, m == FlightPlan.M_INAV ? 100 : 300, 0.3); q.setMode(m); return q; }
    private void moveDialog() {
        if (f.pts.isEmpty()) { toast("Plán je prázdný"); return; } if (f.world != 0) { placeDialog(f, f.mode); return; }
        new AlertDialog.Builder(this).setTitle("Zkopírovat trasu do režimu").setItems(FlightPlan.MODE, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, final int m) {
            if (m == f.mode) { toast("V tomhle režimu už jsi"); return; }
            final Runnable go = new Runnable() { public void run() { keep(); enter(convert(f, m)); } }; int n = draft(m).pts.size();
            if (n == 0) go.run(); else new AlertDialog.Builder(MissionActivity.this).setMessage("V režimu " + FlightPlan.MODE[m] + " už máš rozdělaný plán (" + body(n) + "). Nahradit ho?").setPositiveButton("Nahradit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w) { go.run(); } }).setNegativeButton("Zrušit", null).show();
        } }).show();
    }
    /** Maly obrazek rezimu, vektorove. */
    final class Glyph extends View {
        final int m; final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        Glyph(Context c, int m) { super(c); this.m = m; }
        @Override protected void onDraw(Canvas c) {
            float w = getWidth(), h = getHeight(); p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(3 * d); p.setStrokeCap(Paint.Cap.ROUND); p.setStrokeJoin(Paint.Join.ROUND); p.setColor(M_COL[m] == 0xFF455A64 ? 0xFF90A4AE : lighter(M_COL[m])); Path q = new Path();
            if (m == 0) { float[] a = { .1f, .8f, .35f, .25f, .62f, .7f, .9f, .2f }; for (int i = 0; i < 8; i += 2) if (i == 0) q.moveTo(a[0] * w, a[1] * h); else q.lineTo(a[i] * w, a[i + 1] * h); c.drawPath(q, p); p.setStyle(Paint.Style.FILL); p.setColor(0xFFFFC107); for (int i = 0; i < 8; i += 2) c.drawCircle(a[i] * w, a[i + 1] * h, 4 * d, p); }
            else if (m == 1) { q.moveTo(.08f * w, .75f * h); q.cubicTo(.35f * w, -.35f * h, .6f * w, 1.4f * h, .92f * w, .25f * h); c.drawPath(q, p); p.setStrokeWidth(1.5f * d); p.setColor(0xFFFFFFFF); c.drawLine(.3f * w, .1f * h, .72f * w, .92f * h, p); p.setStyle(Paint.Style.FILL); c.drawCircle(.3f * w, .1f * h, 3 * d, p); c.drawCircle(.72f * w, .92f * h, 3 * d, p); }
            else if (m == 2) { c.drawRect(.08f * w, .2f * h, .42f * w, .85f * h, p); c.drawRect(.58f * w, .12f * h, .92f * w, .72f * h, p); p.setColor(0xFFFFFFFF); p.setStrokeWidth(2 * d); q.moveTo(0, .7f * h); q.quadTo(.45f * w, .4f * h, w, .4f * h); c.drawPath(q, p); }
            else if (m == 3) { c.drawLine(.5f * w, .1f * h, .5f * w, .9f * h, p); c.drawLine(.1f * w, .42f * h, .9f * w, .42f * h, p); c.drawLine(.34f * w, .85f * h, .66f * w, .85f * h, p); }
            else if (m == 4) { q.moveTo(.08f * w, .65f * h); q.lineTo(.08f * w, .45f * h); q.lineTo(.3f * w, .42f * h); q.lineTo(.42f * w, .18f * h); q.lineTo(.68f * w, .18f * h); q.lineTo(.8f * w, .42f * h); q.lineTo(.92f * w, .46f * h); q.lineTo(.92f * w, .65f * h); q.close(); c.drawPath(q, p); p.setStyle(Paint.Style.FILL); p.setColor(0xFFFFFFFF); c.drawCircle(.28f * w, .72f * h, 5 * d, p); c.drawCircle(.73f * w, .72f * h, 5 * d, p); }
            else if (m == 5) { c.drawCircle(.5f * w, .42f * h, .34f * h, p); c.drawLine(.05f * w, .8f * h, .62f * w, .78f * h, p); c.drawLine(.38f * w, .78f * h, .95f * w, .8f * h, p); p.setColor(0xFFFFFFFF); c.drawRect(.42f * w, .0f, .58f * w, .2f * h, p); }
            else if (m == 6) { for (int i = 0; i < 4; i++) { float x = (i & 1) == 0 ? .16f : .84f, y = i < 2 ? .16f : .6f; c.drawLine(.5f * w, .38f * h, x * w, y * h, p); c.drawCircle(x * w, y * h, .13f * h, p); } p.setStyle(Paint.Style.FILL); c.drawRect(.4f * w, .26f * h, .6f * w, .52f * h, p); p.setColor(0x66FFFFFF); q.moveTo(.5f * w, .5f * h); q.lineTo(.3f * w, h); q.lineTo(.7f * w, h); q.close(); c.drawPath(q, p); }
            else if (m == 8) { q.moveTo(.1f * w, .7f * h); q.cubicTo(.1f * w, .0f, .45f * w, .1f * h, .5f * w, .5f * h); q.cubicTo(.55f * w, .95f * h, .9f * w, .95f * h, .9f * w, .3f * h); c.drawPath(q, p); p.setStyle(Paint.Style.FILL); p.setColor(0xFFFFFFFF); c.drawCircle(.9f * w, .28f * h, 5 * d, p); }
            else { q.moveTo(.12f * w, .85f * h); q.lineTo(.12f * w, .18f * h); q.lineTo(.4f * w, .18f * h); q.lineTo(.5f * w, .34f * h); q.lineTo(.88f * w, .34f * h); q.lineTo(.88f * w, .85f * h); q.close(); c.drawPath(q, p); }
        }
        int lighter(int k) { return 0xFF000000 | Math.min(255, (k >> 16 & 255) + 70) << 16 | Math.min(255, (k >> 8 & 255) + 70) << 8 | Math.min(255, (k & 255) + 70); }
    }
    @Override protected void onDestroy() { dead = true; h.removeCallbacksAndMessages(null); if (link != null) link.stop(); if (hub != null) hub.close(); tiles.shutdown(); dem.shutdown(); osm.shutdown(); super.onDestroy(); }

    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }
    private Button btn(String label, int col, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this);
        b.setText(label); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setPadding(2, 0, 2, 0); b.setMinWidth(0); b.setMinimumWidth(0); b.setMinHeight(0); b.setMinimumHeight(0);
        b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    private Button barBtn(String t, int w, Runnable r) { Button b = btn(t, C_BTN, r); LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams((int) (w * d), (int) (42 * d)); lp.rightMargin = (int) (3 * d); bar.addView(b, lp); return b; }
    private void labels() {
        bMode.setText(FlightPlan.MODE[f.mode]); bMode.setBackgroundColor(M_COL[f.mode]); bUp.setText(f.world != 0 ? "Do reality…" : f.mode == FlightPlan.M_INAV ? "Nahrát…" : f.ground() ? "Pro podvozek" : f.mode == FlightPlan.M_DJI ? "Litchi…" : "Do stroje…");
        bAdd.setText(pickHome ? "Klepni: domov" : pickPoi ? "Klepni: cíl" : add ? "Přidávám body" : "Jen upravuji"); bAdd.setBackgroundColor(pickHome || pickPoi ? 0xFFE65100 : add ? C_ON : C_BTN);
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
        if (t.f.world != 0) return DemoWorld.get(t.f.world).env();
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
    private double maxDist() { return f.world != 0 ? 3000 : prefs.getFloat("maxDist", 500); }
    private void showInfo() {
        Traj t = best(); int bad = 0, warn = 0;
        if (t != null && f.pts.size() > 1) for (Traj.Issue i : t.check(maxAlt(), maxDist())) if (i.bad) bad++; else warn++;
        String bt = ""; if (f.veh == FlightPlan.V_MAVIC && t != null && t.n > 1) { Mavic.Est es = Mavic.estimate(t); bt = String.format(Locale.US, " · baterie asi %.0f %%", es.used * 100); }
        info.setText(f.name + " · " + f.summary(quick) + bt + (upMsg.length() > 0 ? " · " + upMsg : ""));
        bCheck.setText(f.pts.size() < 2 ? "Kontrola" : t == null ? "Počítám…" : bad > 0 ? "⚠ " + bad + " chyb" : warn > 0 ? "Pozn.: " + warn : "✓ V pořádku");
        bCheck.setBackgroundColor(t == null || f.pts.size() < 2 ? C_BTN : bad > 0 ? 0xFFB71C1C : warn > 0 ? 0xFF8D6E00 : 0xFF2E7D32);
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
        new AlertDialog.Builder(this).setTitle(title).setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { try { n.set(parse(e)); } catch (NumberFormatException x) { toast("Neplatné číslo"); } } }).setNegativeButton("Zrušit", null).show();
    }
    private EditText num(double v) { EditText e = new EditText(this); e.setText(String.format(Locale.US, v == Math.rint(v) ? "%.0f" : "%.2f", v)); e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED); e.setSelectAllOnFocus(true); return e; }
    private static double parse(EditText e) { return Double.parseDouble(e.getText().toString().trim().replace(',', '.')); }

    private void panel() {
        side.removeAllViews();
        if (hub != null) { hubPanel(); return; }
        lesson();
        if (sel >= 0 && sel < f.pts.size()) pointPanel(f.pts.get(sel)); else planPanel();
    }
    private void pointPanel(final FlightPlan.P p) {
        head("Bod " + (sel + 1) + " / " + f.pts.size());
        row(btn("◀", C_BTN, new Runnable() { public void run() { sel = (sel + f.pts.size() - 1) % f.pts.size(); show(); } }), btn("▶", C_BTN, new Runnable() { public void run() { sel = (sel + 1) % f.pts.size(); show(); } }), btn("Plán", C_BTN, new Runnable() { public void run() { sel = -1; show(); } }));
        if (!f.ground()) val(f.altRef == FlightPlan.AGL ? "Výška nad terénem" : "Výška nad startem", "m", p.alt, 1, -200, 1000, new Num() { public void set(double v) { p.alt = v; } });
        val(p.speed > 0 ? "Rychlost" : "Rychlost (podle plánu)", "m/s", p.speed > 0 ? p.speed : f.speed, 0.5, 0, f.vCap(), new Num() { public void set(double v) { p.speed = v < 0.3 ? 0 : v; } });
        if (!f.plane()) val("Čekat v bodě", "s", p.hold, 1, 0, 3600, new Num() { public void set(double v) { p.hold = (int) Math.round(v); } });
        if (f.curve == FlightPlan.C_BEZIER && quick != null && quick.f.pts.size() == f.pts.size()) {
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
        add(btn("Křivka: " + FlightPlan.CURVE[f.curve], 0xFF1C2830, new Runnable() { public void run() { choose("Trajektorie mezi body", FlightPlan.curves(f.mode) ? FlightPlan.CURVE : new String[] { FlightPlan.CURVE[0], FlightPlan.CURVE[1] }, f.curve, new Num() { public void set(double v) { f.curve = (int) v; } }); } }));
        if (!f.ground()) {
            add(btn("Výšky: " + (f.altRef == FlightPlan.AGL ? "nad terénem" : "nad startem"), 0xFF1C2830, new Runnable() { public void run() { choose("Výšky bodů", new String[] { "Nad místem startu (jako INAV)", "Nad terénem (kopíruje svah)" }, f.altRef, new Num() { public void set(double v) { f.altRef = (int) v; } }); } }));
            add(btn("Kurz: " + FlightPlan.YAW[f.yawMode], 0xFF1C2830, new Runnable() { public void run() { choose("Natočení stroje", FlightPlan.YAW, f.yawMode, new Num() { public void set(double v) { f.yawMode = (int) v; if (v == FlightPlan.Y_POI) { pickPoi = true; pickHome = false; labels(); toast("Klepni do mapy na cíl, na který se má dron dívat"); } } }); } }));
            if (f.yawMode == FlightPlan.Y_FIXED) val("Kurz", "°", f.yawFix, 5, 0, 359, new Num() { public void set(double v) { f.yawFix = v; } });
            add(btn("Konec: " + FlightPlan.END[f.end], 0xFF1C2830, new Runnable() { public void run() { choose("Po poslední bodě", FlightPlan.END, f.end, new Num() { public void set(double v) { f.end = (int) v; } }); } }));
        }
        val("Počet kol", "", f.loops, 1, 1, 99, new Num() { public void set(double v) { f.loops = (int) Math.round(v); } });
        add(btn(Double.isNaN(f.homeLat) ? "Start: první bod" : "Start: zadaný v mapě", 0xFF1C2830, new Runnable() { public void run() {
            new AlertDialog.Builder(MissionActivity.this).setTitle("Místo startu (nula výšek)").setItems(new String[] { "Klepnout do mapy", "Poloha dronu z INAV", "První bod trasy" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                if (w == 0) { pickHome = true; pickPoi = false; labels(); } else if (w == 1) { if (hub != null && hub.up() && hub.st.pos) { f.homeLat = hub.st.lat; f.homeLon = hub.st.lon; changed(); } else if (link != null && link.up && link.st.fix >= 2) { f.homeLat = link.st.lat; f.homeLon = link.st.lon; changed(); } else toast("Dron není připojený nebo nemá GPS – připojíš ho přes Nahrát…"); } else { f.homeLat = f.homeLon = Double.NaN; changed(); } } }).show(); } }));
        if (f.veh == FlightPlan.V_MAVIC) {
            head("Kamera"); final double[] SH = { 0, FlightPlan.S_VIDEO, 5, 10, 15, 20, 30, 50 }; final String[] sn = { "nic", "video celý let", "fotka po 5 m", "fotka po 10 m", "fotka po 15 m", "fotka po 20 m", "fotka po 30 m", "fotka po 50 m" }; int c0 = -1; for (int i = 0; i < SH.length; i++) if (SH[i] == f.shot) c0 = i; final int cur = c0;
            add(btn("Snímat: " + (cur >= 0 ? sn[cur] : "fotka po " + fmt(f.shot) + " m"), 0xFF1C2830, new Runnable() { public void run() { choose("Co má kamera dělat", sn, cur, new Num() { public void set(double v) { f.shot = SH[(int) v]; } }); } }));
            if (f.yawMode == FlightPlan.Y_POI) val("Výška cíle kamery", "m", f.poiAlt, 1, -200, 500, new Num() { public void set(double v) { f.poiAlt = v; } }); else val("Sklon kamery", "°", f.gimbal, 5, -90, 20, new Num() { public void set(double v) { f.gimbal = v; } });
            head("Počasí"); val("Vítr", "m/s", f.wind, 1, 0, 30, new Num() { public void set(double v) { f.wind = v; } });
            if (f.wind > 0) val("Fouká od", "°", f.windDir, 15, 0, 359, new Num() { public void set(double v) { f.windDir = v; } });
        }
        head("Limity stroje");
        val(f.veh == FlightPlan.V_RACE ? "Největší tah" : "Zrychlení v zatáčce", "m/s²", f.aLat, 0.5, 0.3, 40, new Num() { public void set(double v) { f.aLat = v; } });
        val("Rozjezd a brzdění", "m/s²", f.aLong, 0.5, 0.3, 40, new Num() { public void set(double v) { f.aLong = v; } });
        if (!f.ground()) {
            if (f.veh != FlightPlan.V_RACE) val("Stoupání", "m/s", f.vUp, 0.5, 0.2, 30, new Num() { public void set(double v) { f.vUp = v; } });
            if (f.veh != FlightPlan.V_RACE) val("Klesání", "m/s", f.vDown, 0.5, 0.2, 30, new Num() { public void set(double v) { f.vDown = v; } });
            val("Odstup od překážek", "m", f.clear, 1, 0, 50, new Num() { public void set(double v) { f.clear = v; } });
            val("Nejvyšší výška", "m", maxAlt(), 5, 2, 500, new Num() { public void set(double v) { prefs.edit().putFloat("maxAlt", (float) v).commit(); } });
        }
        val("Nejdál od startu", "m", maxDist(), 50, 10, 5000, new Num() { public void set(double v) { prefs.edit().putFloat("maxDist", (float) v).commit(); } });
    }

    // ------------------------------------------------------------ dialogy
    private void vehDialog() {
        final int[] v = FlightPlan.MODE_VEH[f.mode]; if (v.length == 1) { toast("V tomhle režimu: " + FlightPlan.VEH[v[0]]); return; }
        String[] it = new String[v.length]; int cur = 0; for (int i = 0; i < v.length; i++) { it[i] = FlightPlan.VEH[v[i]]; if (v[i] == f.veh) cur = i; }
        choose("Stroj (rychlosti a limity jako v simulaci)", it, cur, new Num() { public void set(double x) { f.setVeh(v[(int) x]); } });
    }

    private static final int[] FX_FLAT = { 0, 1, 4, 5, 6, 7, 8, 10, 12 };                 // tvary, ktere davaji smysl po zemi
    private boolean fxOnly;
    private void fxDialog() {
        if (f.world == 0 && !fxOnly) { new AlertDialog.Builder(this).setTitle("Efekty a tratě").setItems(new String[] { "Efekty (kruh, spirála, osmička…)", "Hotové extrémní tratě…" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { if (w == 0) { fxOnly = true; fxDialog(); fxOnly = false; } else tracksDialog(f.mode); } }).show(); return; }
        final int[] k = f.ground() ? FX_FLAT : new int[FlightPlan.FX.length]; if (!f.ground()) for (int i = 0; i < k.length; i++) k[i] = f.mode == FlightPlan.M_FPV || f.mode == FlightPlan.M_RACE ? (i + 13) % k.length : i;   // FPV: trat s branami prvni
        String[] it = new String[k.length]; for (int i = 0; i < k.length; i++) it[i] = FlightPlan.FX[k[i]];
        new AlertDialog.Builder(this).setTitle("Efekt").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { fxParams(k[w]); } }).show();
    }
    private void fxParams(final int k) {
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        final EditText[] e = new EditText[6]; double big = f.plane() ? (f.veh == FlightPlan.V_CORSAIR ? 6 : 4) : f.ground() ? 0.3 : 1; final String[] nm = FlightPlan.FX_P[k];
        for (int i = 0; i < 4; i++) if (nm[i].length() > 0 && !(f.ground() && i == 2)) e[i] = field(l, nm[i], i == 2 && low() ? Math.min(7, FlightPlan.FX_D[k][2]) : FlightPlan.FX_D[k][i] * (i < 2 ? big : 1));
        if (!f.ground()) e[4] = field(l, "Výška [m]", k == 13 ? 2 : k == 2 || k == 3 || k == 11 ? Math.min(2, defAlt()) + (low() ? 0 : defAlt() - 2) : defAlt()); e[5] = field(l, "Natočení [°]", 0);
        ScrollView sv = new ScrollView(this); sv.addView(l); final boolean has = !f.pts.isEmpty();
        AlertDialog.Builder b = new AlertDialog.Builder(this).setTitle(FlightPlan.FX[k] + " kolem středu mapy").setView(sv).setPositiveButton(has ? "Nahradit trasu" : "Vložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { fxApply(k, e, false); } }).setNegativeButton("Zrušit", null);
        if (has) b.setNeutralButton("Přidat na konec", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { fxApply(k, e, true); } });
        b.show();
    }
    /** Dron pres Sensor Hub Drone meri vysku dalkomerem jen asi do 8 m, proto nizsi vychozi vysky. */
    private boolean low() { return (f.mode == FlightPlan.M_CURVE || f.mode == FlightPlan.M_FPV) && f.veh == FlightPlan.V_DISCOVERY; }
    private double defAlt() { return f.veh == FlightPlan.V_RACE ? 2.5 : f.ground() ? 0 : f.plane() ? 40 : low() ? 4 : 10; }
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
        new AlertDialog.Builder(this).setTitle("Celá trasa").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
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
        new AlertDialog.Builder(this).setTitle("Kontrola (klepni = ukázat místo)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { int i = t.idx(l.get(w).s); if (t.n > 1) { map.cLat = f.lat(t.N[i]); map.cLon = f.lon(t.E[i]); sel = t.seg[i]; show(); } } })
                .setPositiveButton("Zvednout nad překážky", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { lift(); } }).setNegativeButton("Zavřít", null).show();
    }

    private void simulate() {
        if (f.pts.size() < 2) { toast("Přidej aspoň dva body"); return; }
        Intent i = new Intent(this, SimActivity.class); i.putExtra("fplan", f.toJson().toString()); i.putExtra("lat", f.oLat()); i.putExtra("lon", f.oLon()); if (f.world != 0) { i.putExtra("auto", true); if (demoCh != null && f.pts.size() == demoOrig.pts.size()) i.putExtra("cues", demoCh.cues); simRun = true; } startActivityForResult(i, REQ_SIM);
    }
    @Override protected void onActivityResult(int rq, int rc, Intent i) {
        if (rq == REQ_SIM && f.world != 0) panel();
        if (rq != REQ_SIM || rc != RESULT_OK || i == null || i.getStringExtra("fplan") == null) return;
        try { f = FlightPlan.fromJson(new JSONObject(i.getStringExtra("fplan"))); changed(); toast("Úpravy ze simulace převzaty (Zpět je vrátí)"); } catch (Exception e) { toast("Plán ze simulace nejde přečíst"); }
    }

    // ------------------------------------------------------------ soubory
    private static File dir(boolean routes) { File x = new File(Environment.getExternalStorageDirectory(), routes ? "MAROS/routes" : "MAROS/missions"); x.mkdirs(); return x; }
    private void fileDialog() {
        new AlertDialog.Builder(this).setTitle("Soubor (MAROS/missions)").setItems(new String[] { "Uložit plán", "Otevřít…", "Export pro INAV, Litchi, PC, Google Earth…", "Přejmenovat…", "Zkopírovat trasu do jiného režimu…", "Nový prázdný plán" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) save(0); else if (w == 1) openDialog(); else if (w == 2) new AlertDialog.Builder(MissionActivity.this).setTitle("Export").setItems(PlanIo.FMT, new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int k) { save(k); } }).show();
            else if (w == 3) rename(null); else if (w == 4) moveDialog(); else { f = FlightPlan.fresh(f.mode); sel = -1; changed(); }
        } }).show();
    }
    private void rename(final Runnable then) {
        final EditText e = new EditText(this); e.setText(f.name); e.setSelectAllOnFocus(true);
        new AlertDialog.Builder(this).setTitle("Název plánu").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { String s = e.getText().toString().trim(); if (s.length() > 0) { f.name = s; changed(); if (then != null) then.run(); } } }).setNegativeButton("Zrušit", null).show();
    }
    private void save(final int k) {
        if (f.pts.isEmpty()) { toast("Plán je prázdný"); return; } if (f.world != 0 && k != 0) { toast("Cvičná mapa: do jiných formátů jde uložit až trať umístěná do reality"); return; }
        if ("mise".equals(f.name)) { rename(new Runnable() { public void run() { if (!"mise".equals(f.name)) save(k); else write(k); } }); return; }
        write(k);
    }
    private void write(final int k) {
        try {
            Traj t = best(); if (t == null) { t = new Traj(f); t.resolve(null); if (f.altRef == FlightPlan.AGL && (k > 0 && k < 3 || k == 7)) { toast("Ještě počítám terén, zkus to za chvíli"); return; } }
            final byte[] b = PlanIo.write(k, t).getBytes("UTF-8"); final File o = new File(dir(k == 6), f.name.replaceAll("[^\\p{L}\\p{N}._ -]+", "_") + PlanIo.EXT[k]);
            if (o.exists()) new AlertDialog.Builder(this).setMessage("Soubor " + o.getName() + " už existuje. Přepsat?").setPositiveButton("Přepsat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { put(o, b); } }).setNegativeButton("Zrušit", null).show(); else put(o, b);
        } catch (Exception e) { toast(e.getMessage() == null ? "Export se nepovedl" : e.getMessage()); }
    }
    private void put(File o, byte[] b) { try { FileOutputStream s = new FileOutputStream(o); try { s.write(b); } finally { s.close(); } if (o.getName().endsWith(PlanIo.EXT[7])) howto(o.getName()); else toast("Uloženo: " + o.getParentFile().getName() + "/" + o.getName()); } catch (Exception e) { toast("Uložení se nepovedlo: " + e.getMessage()); } }
    private void openDialog() {
        final List<File> l = new ArrayList<File>(); File[] ds = { dir(false), dir(true), new File(Environment.getExternalStorageDirectory(), "Download"), new File(Environment.getExternalStorageDirectory(), "Download/MAROS") };
        for (File x : ds) { File[] q = x.listFiles(); if (q == null) continue; Arrays.sort(q); boolean own = x.getPath().contains("MAROS/"); for (File y : q) { String n = y.getName().toLowerCase(Locale.ROOT); if (y.isFile() && y.length() < 8000000 && (n.matches(".*\\.(mission|gpx|kml)$") || n.matches(".*\\.(plan|mise)\\.json$") || n.contains("litchi") && n.endsWith(".csv") || own && n.matches(".*\\.(json|csv)$"))) l.add(y); } }
        if (l.isEmpty()) { toast("V MAROS/missions, MAROS/routes ani ve Stažených není žádná mise"); return; }
        String[] it = new String[l.size()]; for (int i = 0; i < it.length; i++) it[i] = l.get(i).getParentFile().getName() + " / " + l.get(i).getName();
        new AlertDialog.Builder(this).setTitle("Otevřít").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            try {
                File x = l.get(w); byte[] b = new byte[(int) x.length()]; FileInputStream s = new FileInputStream(x); try { int o = 0, r; while (o < b.length && (r = s.read(b, o, b.length - o)) > 0) o += r; } finally { s.close(); }
                FlightPlan q = PlanIo.read(x.getName(), b); boolean own = new String(b, 0, Math.min(200, b.length), "UTF-8").contains("maros-flightplan");
                if (!own) q = convert(q, x.getName().endsWith(".json") && x.getPath().contains("MAROS/routes") ? FlightPlan.M_CAR : q.veh == FlightPlan.V_MAVIC ? FlightPlan.M_DJI : inLobby || x.getName().endsWith(".mission") ? FlightPlan.M_INAV : f.mode);
                final FlightPlan z = q; final Runnable go = new Runnable() { public void run() { if (!inLobby && z.mode == f.mode) { f = z; sel = -1; labels(); changed(); map.fit(); } else { keep(); enter(z); } toast(FlightPlan.MODE[z.mode] + ": načteno " + body(z.pts.size())); } };
                int n = !inLobby && z.mode == f.mode ? 0 : draft(z.mode).pts.size();
                if (n == 0) go.run(); else new AlertDialog.Builder(MissionActivity.this).setMessage("V režimu " + FlightPlan.MODE[z.mode] + " máš rozdělaný plán (" + body(n) + "). Nahradit ho souborem?").setPositiveButton("Nahradit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) { go.run(); } }).setNegativeButton("Zrušit", null).show();
            } catch (Exception e) { toast("Nejde načíst: " + (e.getMessage() == null ? "poškozený soubor" : e.getMessage())); }
        } }).show();
    }

    // ------------------------------------------------------------ nahrani do INAV
    private InavLink link; private String upMsg = ""; private List<InavProto.Wp> up; private int upI, rdI; private Runnable whenUp; private boolean saveFc;
    private void uploadDialog() {
        if (f.world != 0) { toast("Tohle je cvičná mapa. Nejdřív trať umísti na skutečné místo."); placeDialog(f, f.mode); return; }
        if (f.mode == FlightPlan.M_RACE) { new AlertDialog.Builder(this).setTitle("Závodní 3D").setMessage("Přemety a Split-S zatím umí jen simulace. Skutečný dron na ně potřebuje přímé řízení tahu a otáčení (Fly Unit pro kvadrokoptéru) a v hale navíc přesnou polohu bez GPS, například z kamer.\n\nKlidnější verzi stejné trati můžeš letět venku v režimu FPV trať.").setPositiveButton("Do režimu FPV trať", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { if (f.pts.isEmpty()) return; keep(); enter(convert(f, FlightPlan.M_FPV)); } }).setNeutralButton("Uložit plán", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { save(0); } }).setNegativeButton("Zavřít", null).show(); return; }
        if (f.ground()) { save(6); return; }
        if (f.mode == FlightPlan.M_DJI) { litchiDialog(); return; }
        if (f.mode == FlightPlan.M_INAV) { inavDialog(); return; }
        if (f.veh == FlightPlan.V_DISCOVERY) { new AlertDialog.Builder(this).setTitle(FlightPlan.MODE[f.mode]).setItems(new String[] { "Letět po křivce (Sensor Hub Drone)", "Zkopírovat do režimu Mise pro INAV", "Uložit misi pro kokpit (nejvýš 24 bodů)" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { if (w == 0) openHub(); else if (w == 1) toInavMode(); else save(2); } }).show(); return; }
        final boolean pl = f.plane(); new AlertDialog.Builder(this).setTitle(FlightPlan.VEH[f.veh]).setItems(pl ? new String[] { "Letět po trajektorii (Fly Unit)", "Uložit plán", "Zkopírovat do režimu Mise pro INAV" } : new String[] { "Letět po trajektorii (Fly Unit)", "Uložit plán" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { if (w == 0) openHub(); else if (w == 1) save(0); else toInavMode(); } }).show();
    }
    // ------------------------------------------------------------ Mavic: export pro Litchi
    private void litchiDialog() {
        Traj t = best(); if (f.pts.size() < 2) { toast("Přidej aspoň dva body"); return; } if (t == null) { toast("Ještě počítám terén a budovy, zkus to za chvíli"); return; }
        int e = 0; for (Traj.Issue i : t.check(maxAlt(), maxDist())) if (i.bad) e++; if (e > 0) { toast("Kontrola našla " + e + " chyb, nejdřív je oprav"); checkDialog(); return; }
        int n; try { n = Litchi.rows(t).size(); } catch (IllegalArgumentException x) { new AlertDialog.Builder(this).setTitle("Nejde vyexportovat").setMessage(x.getMessage()).setPositiveButton("OK", null).show(); return; }
        Mavic.Est s = Mavic.estimate(t);
        new AlertDialog.Builder(this).setTitle("Mise pro Litchi").setMessage(String.format(Locale.US, "%s, asi %d:%02d a %.0f %% baterie i s návratem%s.\n\nMAROS s Mavicem sám nelétá. Uloží soubor, misi pak nahraješ do aplikace Litchi (placená, od jiného autora). Postup ukážu po uložení.", body(n), (int) s.time / 60, (int) s.time % 60, s.used * 100, f.wind > 0 ? String.format(Locale.US, " při větru %.0f m/s", f.wind) : " bez větru"))
                .setPositiveButton("Uložit soubor", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { save(7); } }).setNeutralButton("Postup", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { howto(""); } }).setNegativeButton("Zrušit", null).show();
    }
    private void howto(String file) { new AlertDialog.Builder(this).setTitle("Jak misi dostat do Mavicu").setMessage((file.length() > 0 ? "Uloženo: MAROS/missions/" + file + "\nSoubor si přenes do počítače.\n\n" : "") + Litchi.howto(f)).setPositiveButton("OK", null).show(); }

    // ------------------------------------------------------------ let po krivce: Sensor Hub Drone (HubTraj, firmware flight_traj.h)
    private HubTraj.Data hubData; private HubTraj hub; private TextView hTop, hTxt; private Button hUp, hGo, hPause; private String hubPlan = "", hubSent = ""; private int hubLast = -1;
    private void openHub() {
        if (link != null) { link.stop(); link = null; whenUp = null; up = null; upMsg = ""; }            // spojeni s INAV by hubu branilo ve vzletu
        String host = getSharedPreferences("inav", MODE_PRIVATE).getString(f.veh != FlightPlan.V_DISCOVERY ? "flyHost" : "host", ""); hubPlan = hubSent = ""; hubLast = -1;
        hub = new HubTraj(host, prefs.getInt("hubKey", 0x4D41), f.veh != FlightPlan.V_DISCOVERY, new HubTraj.Listener() { public void onHub() { h.post(new Runnable() { public void run() { if (!dead) hubText(); } }); } }); hub.open(); panel(); hubTick.run();
    }
    private final Runnable hubTick = new Runnable() { public void run() { h.removeCallbacks(this); if (hub == null || dead) return; hubText(); h.postDelayed(this, 1000); } };
    /** false = dron leti, panel zustava otevreny (povely Pristat a Vypnout motory musi byt po ruce). */
    private boolean closeHub() { if (!hub.fly && hub.up() && hub.st.flying()) { toast("Dron letí. Nejdřív s ním přistaň, nebo ho převezmi vysílačem."); return false; } hub.close(); hub = null; panel(); map.invalidate(); return true; }
    private void hubPanel() {
        final boolean fu = hub.fly, pl = f.plane(); head(fu ? "Fly Unit" : "Let po křivce"); hTop = new TextView(this); hTop.setTextSize(13); hTop.setTypeface(Typeface.DEFAULT_BOLD); side.addView(hTop); hTxt = new TextView(this); hTxt.setTextColor(0xFFCFD8DC); hTxt.setTextSize(12); hTxt.setPadding(0, (int) (2 * d), 0, (int) (5 * d)); side.addView(hTxt);
        hUp = btn(fu ? "Nahrát trajektorii" : "Nahrát do dronu", C_ON, new Runnable() { public void run() { hubUpload(); } }); add(hUp);
        hGo = btn(fu ? "▶ Letět po trajektorii" : "▶ Vzlétnout a letět", 0xFF2E7D32, new Runnable() { public void run() { hubStart(); } }); add(hGo);
        hPause = btn("Pauza", C_BTN, new Runnable() { public void run() { if (hub.st == null) return; if (hub.st.st == HubTraj.PAUSED) hub.resume(); else hub.pause(); } }); add(hPause);
        add(btn(pl ? "Kroužit na místě" : "Přistát teď", 0xFFE65100, new Runnable() { public void run() { hub.land(); } }));
        if (!fu) add(btn("VYPNOUT MOTORY…", 0xFFB71C1C, new Runnable() { public void run() { new AlertDialog.Builder(MissionActivity.this).setTitle("Vypnout motory?").setMessage("Dron ve vzduchu okamžitě spadne.").setPositiveButton("Vypnout", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { if (hub != null) hub.kill(); } }).setNegativeButton("Zrušit", null).show(); } }));
        add(btn("Spojení…", C_BTN, new Runnable() { public void run() { hubSettings(); } }));
        add(btn("Zavřít panel", C_BTN, new Runnable() { public void run() { closeHub(); } })); hubText();
    }
    private void hubText() {
        if (hub == null || hTop == null) return; HubTraj.Status s = hub.st; boolean on = hub.up(); String cur = last;
        if (hub.readyId >= 0 && hubPlan.length() == 0) { hubPlan = hubSent; }
        boolean ready = on && hub.readyId >= 0 && hub.readyId == s.id && cur.equals(hubPlan), fly = on && s.flying();
        if (!on) { hTop.setTextColor(0xFFFFB74D); hTop.setText(hub.upText.startsWith("síť") ? "Telefon není v síti" : s == null ? (hub.fly ? "Hledám Fly Unit…" : "Hledám Sensor Hub Drone…") : hub.fly ? "Spojení s Fly Unit přerušeno" : "Spojení s hubem přerušeno"); hTxt.setText(s == null ? (hub.fly ? "Telefon a model musí být na stejné Wi‑Fi. Venku se připoj na síť FlyUnit-Recovery, kterou jednotka sama vysílá." : "Telefon a dron musí být na stejné Wi‑Fi.") : hub.fly ? "Model pokračuje sám. Převezmeš ho vypnutím přepínače AUTO na vysílači." : "Dron pokračuje v letu sám. Převezmeš ho přepínačem autority na vysílači."); }
        else {
            boolean bad = s.st == HubTraj.FAIL || s.st == HubTraj.ABORT; String w = HubTraj.cz(s.why) + (s.note.length() > 0 ? HubTraj.cz(s.note) : "");
            hTop.setTextColor(bad ? 0xFFEF5350 : fly ? 0xFF4FC3F7 : 0xFF81C784); hTop.setText(HubTraj.ST[s.st].substring(0, 1).toUpperCase() + HubTraj.ST[s.st].substring(1) + (w.length() > 0 ? ": " + w : "") + (bad && s.fault.length() > 0 && !"OK".equals(s.fault) ? " (" + HubTraj.cz(s.fault) + ")" : ""));
            StringBuilder b = new StringBuilder(); if (fly) b.append(String.format(Locale.US, "%.0f / %.0f m%s · odchylka %.1f m\n", s.s, s.len, s.loops > 1 ? " · kolo " + s.loop + "/" + s.loops : "", s.err)); else if (s.pre.length() > 0) b.append("Start: ").append(HubTraj.cz(s.pre)).append('\n'); else b.append(hub.fly ? (s.fs != 0 ? (f.plane() ? "Kroužím, řízení vrátíš vypnutím AUTO\n" : "Visím, řízení vrátíš vypnutím AUTO\n") : "Připraveno, řídí pilot\n") : "Dron je připravený ke startu\n");
            if (hub.fly) b.append(String.format(Locale.US, "Výška %.0f m · %.0f m/s · %s\n%s · %.1f V", s.h, s.v, s.mode, s.pos ? "GPS v pořádku" : "bez GPS", s.bat));
            else b.append(String.format(Locale.US, "Výška %.1f m · %.1f m/s\n%s · %.1f V", s.h, s.v, s.q == 4 ? "RTK FIX" : s.q == 5 ? "RTK FLOAT" : "bez RTK", s.bat)); if (s.obst < 20) b.append(String.format(Locale.US, "\nPřekážka %.1f m%s", s.obst, s.avoid ? " – brzdím" : ""));
            if (hub.upText.length() > 0 && !fly) b.append('\n').append(ready ? hub.upText : hub.readyId >= 0 ? "Plán se změnil, nahraj ho znovu" : hub.upText); hTxt.setText(b.toString());
        }
        hUp.setEnabled(on && !fly); hGo.setEnabled(ready && !fly && s.pre.length() == 0); hPause.setEnabled(fly); hPause.setText(on && s.st == HubTraj.PAUSED ? "Pokračovat" : "Pauza"); hUp.getBackground().setAlpha(hUp.isEnabled() ? 255 : 90); hGo.getBackground().setAlpha(hGo.isEnabled() ? 255 : 90); hPause.getBackground().setAlpha(fly ? 255 : 90); map.invalidate();
    }
    private void hubUpload() {
        Traj t = best(); if (f.pts.size() < 2) { toast("Přidej aspoň dva body"); return; } if (t == null) { toast("Ještě počítám terén a budovy, zkus to za chvíli"); return; } if (!hub.up()) return;
        final HubTraj.Status hs = hub.st; if (hub.fly && !hs.pos) { toast("Fly Unit ještě nemá polohu z GPS"); return; }
        final HubTraj.Data o; try {
            if (hub.fly) {
                boolean heli = "heli".equals(hs.frame); if (heli == f.plane()) throw new IllegalArgumentException("Fly Unit je nastavená jako " + (heli ? "vrtulník" : "letadlo") + ", plán je pro " + FlightPlan.VEH[f.veh] + ".");
                double la = hs.home ? hs.hlat : hs.lat, lo = hs.home ? hs.hlon : hs.lon, g = env(new Traj(f)).ground(la, lo); if (Double.isNaN(g)) throw new IllegalArgumentException("V telefonu chybí výška terénu v místě modelu. Otevři ho na mapě s internetem.");
                o = HubTraj.buildFly(t, g); o.refLat = la; o.refLon = lo;
            } else o = HubTraj.build(t);
        } catch (IllegalArgumentException e) { new AlertDialog.Builder(this).setTitle("Nejde nahrát").setMessage(e.getMessage()).setPositiveButton("OK", null).show(); return; }
        String bad = HubTraj.check(o, hub.st); if (bad != null) { new AlertDialog.Builder(this).setTitle(hub.fly ? "Mimo limity Fly Unit" : "Mimo limity dronu").setMessage(bad).setPositiveButton("OK", null).show(); return; }
        int e = 0; for (Traj.Issue i : t.check(Math.min(maxAlt(), 500), maxDist())) if (i.bad) e++; if (e > 0) { toast("Kontrola našla " + e + " chyb, nejdřív je oprav"); checkDialog(); return; }
        double g = 99; for (FlightPlan.P p : f.pts) if (p.gate) g = Math.min(g, p.gateW); if (!hub.fly && g < 2 * hub.st.dStop + 0.5) toast(String.format(Locale.US, "Skutečnou bránu %.1f m dron neproletí: před překážkou blíž než %.1f m zastaví.", g, hub.st.dStop));
        hubPlan = ""; hubSent = last; hubData = o; hub.upload(o); hubText();
    }
    private void hubStart() {
        if (hub.st == null) return;
        if (hub.fly) {
            HubTraj.Status s = hub.st; if (hubData != null && s.home && Math.hypot((s.hlat - hubData.refLat) * FlightPlan.K, (s.hlon - hubData.refLon) * FlightPlan.kLon(s.hlat)) > 30) { new AlertDialog.Builder(this).setTitle("Nahraj trajektorii znovu").setMessage("Model byl zapnutý jinde, než kde se trajektorie nahrávala. Výšky by neseděly.").setPositiveButton("OK", null).show(); return; }
            new AlertDialog.Builder(this).setTitle("Letět po trajektorii?").setMessage(String.format(Locale.US, "Fly Unit převezme řízení a poletí %.0f m po trajektorii. ", s.len * f.loops) + (f.plane() ? "Na konci krouží nebo se vrátí, přistaneš ručně." : "Na konci visí, přistane nebo se vrátí podle plánu.") + "\n\nVysílač drž v ruce: vypnutím přepínače AUTO nebo velkou výchylkou páčky řídíš hned sám. Plyn a režim nech tak, aby model po převzetí letěl dál.")
                    .setPositiveButton("Letět", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { if (hub != null && hub.up() && hub.readyId >= 0) hub.start(); } }).setNegativeButton("Zrušit", null).show(); return;
        }
        new AlertDialog.Builder(this).setTitle("Vzlétnout a letět?").setMessage(String.format(Locale.US, "Dron sám nastartuje motory, vzlétne a poletí %.0f m po trajektorii, nejvýš %.1f m/s.\n\nNikdo nesmí být blízko. Měj vysílač v ruce: vypnutím přepínače autority řízení hned převezmeš.", hub.st.len * f.loops, Math.min(f.vCap(), hub.st.maxV)))
                .setPositiveButton("Letět", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { if (hub != null && hub.up() && hub.readyId >= 0) hub.start(); } }).setNegativeButton("Zrušit", null).show();
    }
    private void hubSettings() {
        if (hub.up() && hub.st.flying()) { toast("Za letu nejde spojení měnit"); return; }
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0); final SharedPreferences ip = getSharedPreferences("inav", MODE_PRIVATE);
        TextView a = new TextView(this); final String hk = hub.fly ? "flyHost" : "host"; a.setText((hub.fly ? "IP Fly Unit" : "IP hubu") + " (prázdné = najít v síti)" + (hub.addr.length() > 0 ? "\nteď: " + hub.addr : "")); l.addView(a); final EditText e = new EditText(this); e.setText(ip.getString(hk, "")); l.addView(e); TextView b = new TextView(this); b.setText(hub.fly ? "Klíč (traj_key v YAML)" : "Klíč dronu (drone_key v YAML)"); l.addView(b); final EditText k = new EditText(this); k.setText(String.format("0x%04X", prefs.getInt("hubKey", 0x4D41))); l.addView(k);
        new AlertDialog.Builder(this).setTitle(hub.fly ? "Spojení s Fly Unit" : "Spojení s hubem").setView(l).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { try { int v = Integer.decode(k.getText().toString().trim()); if (v < 0 || v > 65535) throw new NumberFormatException(); ip.edit().putString(hk, e.getText().toString().trim()).commit(); prefs.edit().putInt("hubKey", v).commit(); if (hub != null) hub.close(); openHub(); } catch (NumberFormatException x) { toast("Klíč zadej jako 0x4D41"); } } }).setNegativeButton("Zrušit", null).show();
    }
    private void toInavMode() {
        if (f.pts.isEmpty()) { toast("Plán je prázdný"); return; }
        final Runnable go = new Runnable() { public void run() { keep(); FlightPlan q = convert(f, FlightPlan.M_INAV); boolean heli = f.veh != q.veh; enter(q); toast(heli ? "Zkopírováno. Stroj přepnutý na " + FlightPlan.VEH[q.veh] : "Zkopírováno. Zkontroluj a dej Nahrát…"); } }; int n = draft(FlightPlan.M_INAV).pts.size();
        if (n == 0) go.run(); else new AlertDialog.Builder(this).setMessage("V režimu Mise pro INAV máš rozdělaný plán (" + body(n) + "). Nahradit ho?").setPositiveButton("Nahradit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { go.run(); } }).setNegativeButton("Zrušit", null).show();
    }
    private void inavDialog() {
        final boolean on = link != null && link.up;
        new AlertDialog.Builder(this).setTitle(on ? "INAV připojen" + (link.st.armed ? " – ARMOVÁNO" : "") : "Nahrát do dronu").setItems(new String[] { "Nahrát do INAV (do vypnutí)", "Nahrát do INAV a uložit natrvalo", "Načíst misi z INAV", "IP Sensor Hub Drone…" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0 || w == 1) { saveFc = w == 1; prepUpload(); }
            else if (w == 2) connect(new Runnable() { public void run() { rdI = 0; up = null; link.send(InavProto.MSP_WP_GETINFO, null, "rinfo"); } });
            else hostDialog(null);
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
        new AlertDialog.Builder(this).setTitle("IP Sensor Hub Drone").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { ip.edit().putString("host", e.getText().toString().trim()).commit(); if (link != null) link.stop(); link = null; if (r != null) connect(r); } }).setNegativeButton("Zrušit", null).show();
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
            List<InavProto.Wp> l = up; up = null; msg(""); try { FlightPlan q = PlanIo.fromInav(l); int v = f.veh; q.setMode(FlightPlan.M_INAV); if (f.mode == FlightPlan.M_INAV && v != q.veh) { double sp = q.speed; q.setVeh(v); q.speed = Math.max(q.vMin(), Math.min(q.vCap(), sp)); } if (link.st.fix >= 2) { q.homeLat = link.st.lat; q.homeLon = link.st.lon; } f = q; sel = -1; changed(); map.fit(); toast("Načteno z řadiče: " + l.size() + " bodů"); } catch (Exception e) { toast(e.getMessage()); }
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
            if (atSea()) { cLat = o.getFloat("lat", 49.2f); cLon = o.getFloat("lon", 16.6f); }
            if (!f.pts.isEmpty()) { double[] q = f.centroid(); cLat = q[0]; cLon = q[1]; }
        }
        void saveView() { if (f.world != 0) return; prefs.edit().putFloat("lat", (float) cLat).putFloat("lon", (float) cLon).putFloat("zoom", (float) zoom).commit(); }
        boolean atSea() { return cLat > 55.1 && cLat < 55.3 && cLon > 4 && cLon < 4.2; }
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
            TileCache.Source src = TileCache.aerialFor(cLat, cLon); if (src == null) src = TileCache.OSM; boolean demo = f.world != 0; if (demo) drawWorld(c, W, H);
            int z = (int) Math.max(TileCache.FAR_MIN, Math.min(src.maxZoom, Math.floor(zoom))); double sc = Math.pow(2, zoom - z), nz = 256 * Math.pow(2, z), x0 = wx(cLon, nz) - W / 2.0 / sc, y0 = wy(cLat, nz) - H / 2.0 / sc; float ts = (float) (256 * sc);
            p.setFilterBitmap(true); p.setColor(Color.WHITE); p.setStyle(Paint.Style.FILL);
            if (!demo) for (int ty = (int) Math.floor(y0 / 256); ty * 256 <= y0 + H / sc; ty++) for (int tx = (int) Math.floor(x0 / 256); tx * 256 <= x0 + W / sc; tx++) { Bitmap b = tiles.get(src, z, tx, ty, 0); if (b == null) continue; float sx = (float) ((tx * 256 - x0) * sc), sy = (float) ((ty * 256 - y0) * sc); c.drawBitmap(b, null, new RectF(sx, sy, sx + ts, sy + ts), p); }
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
            if (hub != null && hub.st != null && hub.st.pos) { mark(c, X(hub.st.lon), Y(hub.st.lat), hub.fly ? "MODEL" : "DRON", !hub.up() ? 0xFF757575 : hub.st.armed ? 0xFFEF5350 : 0xFF29B6F6); double a = Math.toRadians(hub.st.yaw); float x = X(hub.st.lon), y = Y(hub.st.lat); p.setStrokeWidth(3 * d); p.setColor(Color.WHITE); c.drawLine(x, y, x + (float) Math.sin(a) * 18 * d, y - (float) Math.cos(a) * 18 * d, p); }
            if (link != null && link.up && link.st.fix >= 2) mark(c, X(link.st.lon), Y(link.st.lat), "DRON", link.st.armed ? 0xFFEF5350 : 0xFF29B6F6);
            t.setTypeface(Typeface.DEFAULT); t.setColor(Color.WHITE); t.setTextSize(10 * d); c.drawText(demo ? "Cvičná mapa: " + DemoWorld.NAME[f.world] : src.attribution + (r != null && !r.noTerrain ? "" : " · výšky terénu se načítají"), 6 * d, H - 6 * d, t);
        }
        // ---- cvicne mapy: ostrov po dlazdicich 128 px (barvy jako ve hre), park a hala jako jeden obraz shora; pocita se na pozadi
        final java.util.LinkedHashMap<Long, Bitmap> wt = new java.util.LinkedHashMap<Long, Bitmap>(128, 0.75f, true) { protected boolean removeEldestEntry(java.util.Map.Entry<Long, Bitmap> e) { return size() > 200; } };
        final java.util.LinkedList<Long> wq = new java.util.LinkedList<Long>(); Thread wth; final RectF wr = new RectF(); static final double WL = 1536;
        void drawWorld(Canvas c, int W, int H) {
            int k = f.world; DemoWorld w = DemoWorld.ready(k); double m = X(DemoWorld.lon(1)) - (double) X(DemoWorld.lon(0)); float ox = X(DemoWorld.LON), oy = Y(DemoWorld.LAT); c.drawColor(k == DemoWorld.ISLAND ? 0xFF1565C0 : 0xFF5EA54A);
            if (k != DemoWorld.ISLAND) { Bitmap b = tile(-(long) k); if (b != null) { double s = k == DemoWorld.HALL ? 20 : 100; wr.set((float) (ox - s * m), (float) (oy - s * m), (float) (ox + s * m), (float) (oy + s * m)); p.setFilterBitmap(true); p.setColor(Color.WHITE); c.drawBitmap(b, null, wr, p); } else wait(c, W, H); return; }
            int lv = Math.max(0, Math.min(7, (int) Math.ceil(Math.log(m * WL / 128) / Math.log(2)))), n = 1 << lv; double L = WL / n; p.setFilterBitmap(true); p.setColor(Color.WHITE);
            for (int j = 0; j < n; j++) for (int i = 0; i < n; i++) {
                double e = -WL / 2 + i * L, y = WL / 2 - j * L; wr.set((float) (ox + e * m), (float) (oy - y * m), (float) (ox + (e + L) * m) + 0.5f, (float) (oy - (y - L) * m) + 0.5f); if (wr.right < 0 || wr.bottom < 0 || wr.left > W || wr.top > H) continue; Bitmap b = tile(key(lv, i, j)); if (b != null) { c.drawBitmap(b, null, wr, p); continue; }
                for (int q = lv - 1; q >= 0; q--) { int sh = lv - q; Bitmap a; synchronized (wt) { a = wt.get(key(q, i >> sh, j >> sh)); } if (a == null) continue; int z = 128 >> sh, sx = (i - (i >> sh << sh)) * z, sy = (j - (j >> sh << sh)) * z; if (z > 0) c.drawBitmap(a, new android.graphics.Rect(sx, sy, sx + z, sy + z), wr, p); break; }
            }
            if (w == null) { wait(c, W, H); return; } if (m < 0.5) return; p.setStyle(Paint.Style.FILL);
            for (DemoWorld.Solid o : w.solids) { float x = (float) (ox + o.x * m), y = (float) (oy - o.y * m); if (x < -60 || y < -60 || x > W + 60 || y > H + 60) continue; if (o.r > 0) { p.setColor(o.kind == GameWorld.O_TREE ? 0xFF2E7D32 : o.kind == GameWorld.O_PINE ? 0xFF1B5E20 : o.kind == GameWorld.O_CONE ? 0xFFFF6D00 : 0xFFB0BEC5); c.drawCircle(x, y, (float) Math.max(1.5 * d, o.r * m), p); }
                else { p.setColor(o.kind == GameWorld.O_HOUSE || o.kind == GameWorld.O_BIGHOUSE || o.kind == GameWorld.O_HOSPITAL || o.kind == GameWorld.O_TOWER ? 0xFF000000 | o.col : 0xFF8D6E63); c.save(); c.translate(x, y); c.rotate((float) -Math.toDegrees(o.a)); c.drawRect((float) ((o.off - o.hx) * m), (float) (-o.hy * m), (float) ((o.off + o.hx) * m), (float) (o.hy * m), p); c.restore(); } }
        }
        void wait(Canvas c, int W, int H) { t.setColor(Color.WHITE); t.setTextSize(15 * d); t.setTypeface(Typeface.DEFAULT_BOLD); String s = "Připravuji cvičnou mapu…"; c.drawText(s, W / 2f - t.measureText(s) / 2, H / 2f - 20 * d, t); }
        long key(int lv, int i, int j) { return ((long) lv << 40) | ((long) i << 20) | j; }
        Bitmap tile(long k) {
            synchronized (wt) { Bitmap b = wt.get(k); if (b != null) return b; } synchronized (wq) { wq.remove(Long.valueOf(k)); wq.addFirst(k); while (wq.size() > 80) wq.removeLast(); if (wth == null) { wth = new Thread("plan-world") { public void run() { worldLoop(); } }; wth.start(); } wq.notifyAll(); } return null;
        }
        void worldLoop() {
            while (!dead) {
                long k; synchronized (wq) { while (wq.isEmpty()) { if (dead) return; try { wq.wait(1000); } catch (InterruptedException e) { return; } } k = wq.removeFirst(); } synchronized (wt) { if (wt.containsKey(k)) continue; }
                try { Bitmap b = k < 0 ? topView((int) -k) : islandTile((int) (k >> 40), (int) (k >> 20 & 0xFFFFF), (int) (k & 0xFFFFF)); synchronized (wt) { wt.put(k, b); } postInvalidate(); } catch (Throwable e) { try { Thread.sleep(300); } catch (InterruptedException x) { return; } }
            }
        }
        Bitmap islandTile(int lv, int i, int j) { DemoWorld w = DemoWorld.get(DemoWorld.ISLAND); double L = WL / (1 << lv), e0 = -WL / 2 + i * L, n0 = WL / 2 - j * L; int[] q = new int[128 * 128]; for (int y = 0; y < 128; y++) for (int x = 0; x < 128; x++) q[y * 128 + x] = w.gw.color(e0 + L * (x + 0.5) / 128, n0 - L * (y + 0.5) / 128); return Bitmap.createBitmap(q, 128, 128, Bitmap.Config.RGB_565); }
        /** Park nebo hala shora: trojuhelniky od nejnizsich. */
        Bitmap topView(int k) {
            final FpvPark g = DemoWorld.get(k).park; int S = 1024; double s = k == DemoWorld.HALL ? 20 : 100, m = S / (2 * s); Bitmap b = Bitmap.createBitmap(S, S, Bitmap.Config.RGB_565); Canvas c = new Canvas(b); c.drawColor(0xFF5EA54A); Paint q = new Paint(); q.setAntiAlias(true); Path h = new Path(); long[] o = new long[g.nt];
            for (int i = 0; i < g.nt; i++) { float z = Math.max(g.v[i * 9 + 2], Math.max(g.v[i * 9 + 5], g.v[i * 9 + 8])); o[i] = ((long) ((z + 10) * 1000) << 24) | i; } Arrays.sort(o);
            for (long x : o) { int i = (int) (x & 0xFFFFFF), a = i * 9; if (k == DemoWorld.HALL && g.v[a + 2] > 7.7f) continue; h.rewind(); h.moveTo((float) ((g.v[a] + s) * m), (float) ((s - g.v[a + 1]) * m)); h.lineTo((float) ((g.v[a + 3] + s) * m), (float) ((s - g.v[a + 4]) * m)); h.lineTo((float) ((g.v[a + 6] + s) * m), (float) ((s - g.v[a + 7]) * m)); h.close(); q.setColor(0xFF000000 | g.col[i]); c.drawPath(h, q); }
            return b;
        }
        void mark(Canvas c, float x, float y, String s, int col) { p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawRect(x - 7 * d, y - 7 * d, x + 7 * d, y + 7 * d, p); t.setColor(Color.WHITE); c.drawText(s, x + 10 * d, y + 4 * d, t); }
        /** Konec vektoru vybraneho bodu na obrazovce (3x zvetseny Bezier kvuli prstu). */
        float[] vecEnd() { if (f.curve != FlightPlan.C_BEZIER || sel < 0 || sel >= f.pts.size() || quick == null || quick.f.pts.size() != f.pts.size()) return null; double[] v = quick.handle(sel); FlightPlan.P w = f.pts.get(sel); return new float[] { X(w.lon + v[0] / FlightPlan.kLon(w.lat)), Y(w.lat + v[1] / FlightPlan.K) }; }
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
                int on = onLine(x, y); FlightPlan.P w = f.pts.isEmpty() ? new FlightPlan.P(0, 0, defAlt()) : f.pts.get(on >= 0 ? on : f.pts.size() - 1).copy(); w.lat = latOf(y); w.lon = lonOf(x); w.hold = 0; w.gate = f.mode == FlightPlan.M_FPV || f.mode == FlightPlan.M_RACE; w.hSet = false;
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
