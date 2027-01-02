package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Matrix;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import cz.maros.phonemodule.NavMap;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Mapovani a navigace interieru (panel Domy): pripravena mapa patra z rezu 3D modelem (bez dveri), editace (steny,
 * volno, zakazane zony, trasy), start ve stredu mistnosti, nahrani do robota (SLAM lokalizace v pripravene mape),
 * mapovani podvozkem s LiDARem (klice skenu automaticky / rucne), prevzeti a vycisteni SLAM mapy a autonomni jizda
 * (na misto, trasa, hlidka dokola, domu, pruzkum) s geofencingem.
 * Extra: "prop" (id nemovitosti), "url" (modul), "name".
 */
public class IndoorActivity extends Activity {

    static final int T_PAN = 0, T_START = 1, T_WALL = 2, T_FREE = 3, T_FENCE = 4, T_ROUTE = 5, T_GOTO = 6, T_FIND = 7, T_POSE = 8, T_KEYS = 9;
    static final String[] TOOL_NAMES = { "Posun", "Start", "Stěna", "Guma / volno", "Zákaz", "Trasa", "Jeď sem", "Kde je robot", "Poloha robota", "Klíče skenů" };
    static final int TOOLS_IN_COLUMN = 6;      // Jeď sem, Kde je robot, Poloha, Klíče se zapínají z nabídek / tlačítek níž

    private Props.Prop p;
    private IndoorPlan plan;
    private int storey;
    private double[] floors = new double[0];
    private String url = "", modName = "";
    private final Handler h = new Handler();
    private RemoteApi api;
    private float d;
    private MapView view;
    private TextView status;
    private final Map<Integer, Button> toolBtn = new LinkedHashMap<Integer, Button>();
    private int tool = T_PAN;
    private final List<byte[]> undo = new ArrayList<byte[]>();
    private boolean dirty;

    // ---- stav robota (souradnice SLAM)
    private JSONObject slam, nav;
    private double chassisHdg = Double.NaN;
    private long slamAt, statusAt;
    private Bitmap slamPng;
    private double[] slamPngB;            // x0, y0, x1, y1 [m SLAM]
    private int pngSeq = -1;
    private long pngAt;
    private boolean pngBusy, pollBusy;
    private JoyView joy;
    private double gx = Double.NaN, gy, gth;            // rucni poloha robota (duch) v m SLAM
    private JSONArray keys;                             // klice skenu z modulu [id, x, y, kurz, shoda]
    private long keysAt;
    private int keysN = -1;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        HeadingCal.init(this);
        api = new RemoteApi(h);
        url = s(getIntent().getStringExtra("url"));
        modName = s(getIntent().getStringExtra("name"));
        api.setBase(url);
        Props store = PropertyActivity.store(this);
        p = store.get(s(getIntent().getStringExtra("prop")));
        if (p == null || p.model == null) { toast("Nemovitost nemá 3D model"); finish(); return; }
        floors = floorList();
        storey = p.slamSet && p.slamStorey >= 0 && p.slamStorey < floors.length ? p.slamStorey : 0;
        loadPlan();

        FrameLayout root = new FrameLayout(this);
        root.setBackgroundColor(0xFF0B1015);
        view = new MapView(this);
        root.addView(view, new FrameLayout.LayoutParams(-1, -1));
        // jednoduchy rezim (vychozi): par velkych kroku; upravy planu jsou v rezimu Upravy
        simple = new LinearLayout(this);
        simple.setOrientation(LinearLayout.VERTICAL);
        simple.setPadding((int) (4 * d), (int) (4 * d), (int) (4 * d), (int) (4 * d));
        simple.addView(btn("Zpět", 0xE0263340, new Runnable() { public void run() { finish(); } }));
        prepBtn = btn("▶ Připravit", 0xE02E7D32, new Runnable() { public void run() { prepare(); } });
        simple.addView(prepBtn);
        simple.addView(btn("Start…", 0xE0263340, new Runnable() { public void run() { setTool(T_START); toast("Klepni do místnosti, kde robot startuje (dok). Tahem ze startu nastavíš směr."); } }));
        simple.addView(btn("Kde je robot", 0xE01565C0, new Runnable() { public void run() { setTool(T_FIND); toast("Klepni do místnosti, kde robot teď stojí"); } }));
        simple.addView(btn("Úlohy…", 0xE0E65100, new Runnable() { public void run() { tasksMenu(); } }));
        simple.addView(btn("Domů", 0xE0E65100, new Runnable() { public void run() { navCmd("home", "1", "Jedu domů na start"); } }));
        simple.addView(btn("Ruční", 0xE0263340, new Runnable() { public void run() { joy.setVisibility(joy.getVisibility() == View.VISIBLE ? View.GONE : View.VISIBLE); } }));
        Button stopB = btn("STOP", 0xE0B71C1C, new Runnable() { public void run() { navCmd("stop", "1", "Zastaveno"); } });
        stopB.setMinHeight((int) (64 * d));
        simple.addView(stopB);
        simple.addView(btn("⚙ Úpravy plánu", 0xE0263340, new Runnable() { public void run() { setAdvanced(true); } }));
        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        col.setPadding((int) (4 * d), (int) (4 * d), (int) (4 * d), (int) (4 * d));
        col.addView(btn("← Jednoduše", 0xE02E7D32, new Runnable() { public void run() { setAdvanced(false); } }));
        col.addView(btn("Zpět", 0xE0263340, new Runnable() { public void run() { finish(); } }));
        col.addView(btn("Patro…", 0xE0263340, new Runnable() { public void run() { chooseStorey(); } }));
        col.addView(btn("Řez z modelu", 0xE01565C0, new Runnable() { public void run() { sliceDialog(); } }));
        for (int t = 0; t < TOOLS_IN_COLUMN; t++) {
            final int k = t;
            Button bt = btn(TOOL_NAMES[t], 0xE0263340, new Runnable() { public void run() { setTool(k); } });
            toolBtn.put(t, bt);
            col.addView(bt);
        }
        col.addView(btn("Trasy…", 0xE0263340, new Runnable() { public void run() { routesMenu(); } }));
        col.addView(btn("Zpět krok", 0xE0263340, new Runnable() { public void run() { undo(); } }));
        col.addView(btn("Vyčistit", 0xE0263340, new Runnable() { public void run() { cleanMap(); } }));
        col.addView(btn("Do robota", 0xE02E7D32, new Runnable() { public void run() { upload(true); } }));
        col.addView(btn("Najít robota…", 0xE02E7D32, new Runnable() { public void run() { findMenu(); } }));
        Button pb = btn("Poloha robota", 0xE0263340, new Runnable() { public void run() { setTool(T_POSE); } });
        toolBtn.put(T_POSE, pb); col.addView(pb);
        col.addView(btn("Potvrdit polohu", 0xE0263340, new Runnable() { public void run() { confirmPose(); } }));
        col.addView(btn("Mapovat…", 0xE02E7D32, new Runnable() { public void run() { mappingMenu(); } }));
        col.addView(btn("Klíč skenu", 0xE02E7D32, new Runnable() { public void run() { key(); } }));
        Button kb = btn("Klíče skenů", 0xE0263340, new Runnable() { public void run() { setTool(T_KEYS); } });
        toolBtn.put(T_KEYS, kb); col.addView(kb);
        col.addView(btn("Verze mapy…", 0xE02E7D32, new Runnable() { public void run() { versionsMenu(); } }));
        col.addView(btn("Převzít SLAM", 0xE02E7D32, new Runnable() { public void run() { mergeSlam(); } }));
        col.addView(btn("Jízda…", 0xE0E65100, new Runnable() { public void run() { driveMenu(); } }));
        col.addView(btn("Ruční řízení", 0xE0E65100, new Runnable() { public void run() { joy.setVisibility(joy.getVisibility() == View.VISIBLE ? View.GONE : View.VISIBLE); } }));
        col.addView(btn("STOP", 0xE0B71C1C, new Runnable() { public void run() { navCmd("stop", "1", "Zastaveno"); } }));
        ScrollView sv = new ScrollView(this);
        sv.addView(col);
        advCol = sv;
        root.addView(sv, new FrameLayout.LayoutParams((int) (112 * d), -1, Gravity.LEFT));
        ScrollView ss = new ScrollView(this);
        ss.addView(simple);
        simpleCol = ss;
        root.addView(ss, new FrameLayout.LayoutParams((int) (112 * d), -1, Gravity.LEFT));
        status = new TextView(this);
        status.setTextColor(0xFFE0E6EA); status.setTextSize(12); status.setBackgroundColor(0xCC0B1015);
        status.setPadding((int) (8 * d), (int) (4 * d), (int) (8 * d), (int) (4 * d));
        FrameLayout.LayoutParams sl = new FrameLayout.LayoutParams(-1, -2, Gravity.TOP);
        sl.leftMargin = (int) (114 * d);
        root.addView(status, sl);
        joy = new JoyView(this);
        joy.setVisibility(View.GONE);
        FrameLayout.LayoutParams jl = new FrameLayout.LayoutParams((int) (170 * d), (int) (170 * d), Gravity.BOTTOM | Gravity.RIGHT);
        jl.rightMargin = (int) (12 * d); jl.bottomMargin = (int) (26 * d);
        root.addView(joy, jl);
        setContentView(root);
        setTool(T_PAN);
        setAdvanced(getSharedPreferences("indoor", MODE_PRIVATE).getBoolean("adv", false));
        if (plan == null && advanced) h.postDelayed(new Runnable() { public void run() { sliceDialog(); } }, 300);
    }

    // ------------------------------------------------------------ jednoduchy rezim

    /** Stav po krocich v obycejne reci. */
    private void simpleStatus() {
        StringBuilder b = new StringBuilder();
        b.append(p.name).append(" · ").append(storeyName(storey)).append('\n');
        boolean conn = url.length() > 0 && slam != null && SystemClock.uptimeMillis() - slamAt < 5000;
        String btnTxt = "▶ Připravit";
        if (url.length() == 0) b.append("① Robot (modul) není připojen.");
        else if (!conn) b.append("① Čekám na spojení s robotem…");
        else if (plan == null || !plan.hasStart()) b.append("② Klepni „Připravit“ – pak klepni do místnosti, kde robot stojí.");
        else if (!slam.has("prior")) b.append("② Klepni „Připravit“ – plán se nahraje do robota.");
        else if (!localized()) { b.append("③ Robot hledá svou polohu v plánu… Když ji nenajde, klepni do místnosti, kde stojí."); btnTxt = "↻ Znovu nahrát"; }
        else {
            computeFit();
            btnTxt = "✓ Připraveno";
            b.append("✓ Robot zná polohu");
            if (!Double.isNaN(fitPct)) b.append(String.format(Locale.US, " · lidar sedí na plán %.0f %%%s", fitPct, fitPct < 45 ? " ⚠ nesedí – klepni „Kde je robot“" : ""));
            b.append(" · klepni = jeď sem · podrž prst = místnost");
            if (nav != null) {
                String st = nav.optString("state"), task = nav.optString("task");
                if (!"idle".equals(nav.optString("mode")) || task.length() > 0) b.append("\nJízda: ").append(task.length() > 0 ? task + " – " : "").append(st);
                JSONObject ms = nav.optJSONObject("mission"), fo = nav.optJSONObject("follow");
                if (ms != null && ms.optBoolean("active")) b.append(String.format(Locale.US, " · úloha %d/%d", ms.optInt("step"), ms.optInt("n")));
                if (fo != null && "follow".equals(nav.optString("mode"))) b.append(String.format(Locale.US, " · %.0f %% trasy", fo.optDouble("progress")));
                if (nav.optString("msg").length() > 0 && "idle".equals(nav.optString("mode"))) b.append(" (").append(nav.optString("msg")).append(")");
            }
        }
        if (prepBtn != null) prepBtn.setText(btnTxt);
        status.setText(b.toString());
    }

    private LinearLayout simple; private View simpleCol, advCol; private Button prepBtn;
    private boolean advanced, pendingPrep, goArmed;
    private double fitPct = Double.NaN;

    private void setAdvanced(boolean on) {
        advanced = on;
        simpleCol.setVisibility(on ? View.GONE : View.VISIBLE);
        advCol.setVisibility(on ? View.VISIBLE : View.GONE);
        if (!on) setTool(T_PAN);
        getSharedPreferences("indoor", MODE_PRIVATE).edit().putBoolean("adv", on).commit();
        updateStatus();
    }

    private boolean localized() { return slam != null && slam.has("prior") && slam.optBoolean("localized", false) && slam.optBoolean("running", true) && SystemClock.uptimeMillis() - slamAt < 5000; }

    /** Jedno tlacitko: plan z modelu (rez 20 cm), start = mistnost s robotem, nahrat do robota, mapovat nad planem (zdi pevne). */
    private void prepare() {
        if (!needModule()) return;
        if (plan == null) slice(0.20);
        if (!plan.hasStart()) { pendingPrep = true; setTool(T_START); toast("Klepni do místnosti, kde robot teď stojí (to bude start)"); return; }
        status.setText("Nahrávám plán do robota…");
        upload("map", new Runnable() { public void run() {
            Map<String, String> q = new LinkedHashMap<String, String>();
            q.put("run", "1"); q.put("mapMode", "map"); q.put("keyMode", "cont"); q.put("lock", "1"); q.put("sharp", "1");
            api.post("/api/slam", q, new RemoteApi.Result() { public void done(JSONObject r, String err) {
                if (err != null) { toast("SLAM: " + err); return; }
                slam = r;
                toast("Plán je v robotu. Robot hledá polohu – když ji do pár sekund nenajde, klepni „Kde je robot“.");
            } });
        } });
    }

    /** Klepnuti v jednoduchem rezimu: robot zna polohu -> jet sem, jinak -> robot je v teto mistnosti. */
    private void simpleTap(final double x, final double y) {
        if (!needModule()) return;
        if (!localized()) {
            final PropModel.Room r = p.roomAt(x, y, p.model.storeys.isEmpty() ? -1 : storey);
            Ui.confirm(this, "Robot stojí tady?", "Robot zatím nezná svou polohu v plánu. Mám ho hledat " + (r != null ? "v místnosti " + (r.name.length() > 0 ? r.name : r.number) : "v okolí 5 × 5 m") + "?",
                    new Runnable() { public void run() { findAt(x, y); } });
            return;
        }
        if (goArmed) { gotoModel(x, y); return; }
        Ui.confirm(this, "Jeď sem?", "Robot pojede sám podle mapy a objede překážky. Zastaví ho STOP nebo ruční řízení. Další klepnutí už se nepotvrzují.",
                new Runnable() { public void run() { goArmed = true; gotoModel(x, y); } });
    }

    /** Podrzeni prstu na mistnosti: nabidka pro mistnost. */
    private void roomMenu(final double x, final double y) {
        final PropModel.Room r = p.roomAt(x, y, p.model.storeys.isEmpty() ? -1 : storey);
        final String rn = r != null ? (r.name.length() > 0 ? r.name : r.number) : "okolí 4 × 4 m";
        String[] it = { "Jeď sem", "Vysát " + (r != null ? "místnost " + rn : rn), "Robot stojí tady (najít polohu)", "Odsud bude start (domů)" };
        new AlertDialog.Builder(this).setTitle(r != null ? "Místnost " + rn : "Místo v plánu").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) simpleTap(x, y);
            else if (w == 1) coverRoom(r, x, y);
            else if (w == 2) findAt(x, y);
            else { setStart(x, y); toast("Start změněn – klepni „Připravit“, ať ho robot převezme"); }
        } }).show();
    }

    /** Vysat mistnost (mnohouhelnik IFC) nebo ctverec 4 x 4 m: mise pokryti zony, pak domu. */
    private void coverRoom(PropModel.Room r, double x, double y) {
        if (!needModule() || !needStart()) return;
        if (!localized()) { toast("Robot zatím nezná polohu v plánu – nejdřív „Připravit“ / „Kde je robot“"); return; }
        double[] mx, my;
        if (r != null && r.x.length >= 3) { mx = r.x; my = r.y; }
        else { mx = new double[] { x - 2, x + 2, x + 2, x - 2 }; my = new double[] { y - 2, y - 2, y + 2, y + 2 }; }
        try {
            JSONArray z = new JSONArray();
            for (int i = 0; i < mx.length; i++) { double[] q = toRobot(mx[i], my[i]); z.put(new JSONArray().put(Math.round(q[0] * 100) / 100.0).put(Math.round(q[1] * 100) / 100.0)); }
            JSONArray steps = new JSONArray();
            steps.put(new JSONObject().put("do", "cover").put("kind", "vacuum").put("zone", z));
            steps.put(new JSONObject().put("do", "home"));
            Map<String, String> q = new LinkedHashMap<String, String>();
            q.put("mission", steps.toString()); q.put("name", "vysávání " + (r != null ? (r.name.length() > 0 ? r.name : r.number) : "okolí"));
            api.post("/api/nav", q, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                if (err != null) toast("Úloha: " + err);
                else if (o.has("error")) toast("Úloha nejde spustit: " + o.optString("error"));
                else { slam = o; nav = o.optJSONObject("nav"); toast("Vysávám místnost (vysavač zapni ručně)"); }
            } });
        } catch (Exception e) { toast(String.valueOf(e)); }
    }

    private void tasksMenu() {
        if (!needModule()) return;
        final List<String> it = new ArrayList<String>();
        final List<Runnable> act = new ArrayList<Runnable>();
        it.add("Vysát místnost… (podrž prst na místnosti)"); act.add(new Runnable() { public void run() { toast("Podrž prst na místnosti v plánu"); } });
        it.add("Vysát celé patro"); act.add(new Runnable() { public void run() { mission("vacuum", "Vysávám celé patro (vysavač zapni ručně)"); } });
        it.add("Automaticky domapovat patro (prozkoumat, uložit, domů)"); act.add(new Runnable() { public void run() { mission("automap", "Mapuji patro"); } });
        it.add("Sekat trávu (celá mapa)"); act.add(new Runnable() { public void run() { mission("mow", "Sekám (žací motor zapni ručně)"); } });
        if (plan != null) for (final IndoorPlan.Route r : plan.routes) {
            if (r.pts.isEmpty()) continue;
            it.add("Trasa „" + r.name + "“"); act.add(new Runnable() { public void run() { route(r, false); } });
            it.add("Hlídka „" + r.name + "“ dokola"); act.add(new Runnable() { public void run() { route(r, true); } });
        }
        it.add("Domů na start"); act.add(new Runnable() { public void run() { navCmd("home", "1", "Jedu domů na start"); } });
        new AlertDialog.Builder(this).setTitle("Úlohy").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w > 0 && !localized()) { toast("Robot zatím nezná polohu v plánu – nejdřív „Připravit“ / „Kde je robot“"); return; }
            act.get(w).run();
        } }).show();
    }

    private void mission(String name, final String ok) {
        Map<String, String> q = new LinkedHashMap<String, String>();
        q.put("mission", name);
        api.post("/api/nav", q, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (err != null) toast("Úloha: " + err);
            else if (o.has("error")) toast("Úloha nejde spustit: " + o.optString("error"));
            else { slam = o; nav = o.optJSONObject("nav"); toast(ok); }
        } });
    }

    /** Jak lidar sedi na plan: podil bodu skenu do 15 cm od steny planu. */
    private void computeFit() {
        fitPct = Double.NaN;
        if (slam == null || plan == null || !p.slamSet) return;
        JSONArray sn = slam.optJSONArray("scan");
        if (sn == null || sn.length() < 20) return;
        int n = 0, ok = 0;
        for (int i = 0; i < sn.length(); i += 2) {
            JSONArray q = sn.optJSONArray(i); if (q == null) continue;
            double[] m = fromRobot(q.optDouble(0), q.optDouble(1));
            n++;
            boolean near = false;
            for (double dy = -0.15; dy <= 0.15 && !near; dy += 0.05) for (double dx = -0.15; dx <= 0.15; dx += 0.05) if (plan.map.at(m[0] + dx, m[1] + dy) == NavMap.WALL) { near = true; break; }
            if (near) ok++;
        }
        if (n > 10) fitPct = 100.0 * ok / n;
    }

    @Override
    protected void onResume() { super.onResume(); h.post(poll); }

    @Override
    protected void onPause() { h.removeCallbacks(poll); savePlan(); super.onPause(); }

    private static String s(String v) { return v == null ? "" : v; }

    private void toast(String t) { Toast.makeText(this, t, Toast.LENGTH_LONG).show(); }

    private Button btn(String label, int col, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this);
        b.setText(label); b.setTextColor(Color.WHITE); b.setTextSize(12);
        b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, (int) (40 * d));
        lp.bottomMargin = (int) (3 * d);
        b.setLayoutParams(lp);
        return b;
    }

    private void setTool(int t) {
        tool = t;
        for (Map.Entry<Integer, Button> e : toolBtn.entrySet())
            e.getValue().setBackgroundDrawable(Ui.round(e.getKey() == t ? 0xF01565C0 : 0xE0263340, 0x33FFFFFF, 8 * d, 1));
        if (t == T_START) toast("Klepni do místnosti, kde robot startuje (vezme se její střed). Tažením ze startu nastavíš směr robota.");
        else if (t == T_WALL) toast("Táhni prstem: nová stěna");
        else if (t == T_FREE) toast("Táhni prstem: smaže stěny a zákaz (volný prostor)");
        else if (t == T_FENCE) toast("Táhni prstem obdélník: zakázaná zóna (geofence) – robot do ní nevjede");
        else if (t == T_ROUTE) toast("Klepej body trasy" + (plan != null && plan.active >= 0 ? " (" + plan.routes.get(plan.active).name + ")" : " – vznikne nová trasa"));
        else if (t == T_GOTO) toast("Klepni, kam má robot dojet");
        else if (t == T_FIND) toast("Klepni do místnosti, kde robot teď stojí – robot se v ní sám najde (všechny směry)");
        else if (t == T_POSE) { startGhost(); toast("Táhni robota na jeho skutečné místo, tahem okolo něj ho otoč (červený sken musí sednout na stěny), pak Potvrdit polohu"); }
        else if (t == T_KEYS) { keysAt = 0; toast("Klíče skenů: klepni na čtvereček – smazání klíče (mapa se ze zbylých sestaví znovu)"); }
        if (view != null) view.invalidate();
    }

    // ------------------------------------------------------------ patra a plan

    private double[] floorList() {
        if (!p.model.storeys.isEmpty()) { double[] r = new double[p.model.storeys.size()]; for (int i = 0; i < r.length; i++) r[i] = p.model.storeys.get(i).z; return r; }
        double[] f = p.model.floors();
        return f.length == 0 ? new double[] { p.model.minZ } : f;
    }

    private String storeyName(int i) {
        if (i < p.model.storeys.size() && p.model.storeys.get(i).name.length() > 0) return p.model.storeys.get(i).name;
        return (i + 1) + ". podlaží (" + String.format(Locale.US, "%.1f m", floors[i]) + ")";
    }

    private File planFile() { return IndoorPlan.file(p.dir, storey); }

    private void loadPlan() {
        plan = p.dir == null ? null : IndoorPlan.load(planFile());
        undo.clear();
        if (view != null) { view.mapBmp = null; view.fit = true; view.invalidate(); }
    }

    private void savePlan() {
        if (plan == null || !dirty || p.dir == null) return;
        try { plan.save(planFile()); dirty = false; } catch (Exception e) { toast("Uložení mapy: " + e.getMessage()); }
    }

    private final Runnable saveLater = new Runnable() { public void run() { savePlan(); } };

    private void changed(boolean mapChanged) {
        dirty = true;
        if (mapChanged && view != null) view.mapBmp = null;
        h.removeCallbacks(saveLater);
        h.postDelayed(saveLater, 1500);
        if (view != null) view.invalidate();
    }

    private void pushUndo() {
        if (plan == null) return;
        undo.add(plan.map.c.clone());
        while (undo.size() > 15) undo.remove(0);
    }

    private void undo() {
        if (plan == null || undo.isEmpty()) { toast("Není co vracet"); return; }
        plan.map.c = undo.remove(undo.size() - 1);
        changed(true);
    }

    private void chooseStorey() {
        String[] it = new String[floors.length];
        for (int i = 0; i < it.length; i++) it[i] = storeyName(i) + (IndoorPlan.file(p.dir, i).exists() ? " · mapa připravena" : "");
        new AlertDialog.Builder(this).setTitle("Patro").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            savePlan(); storey = w; loadPlan();
            if (plan == null) sliceDialog();
        } }).show();
    }

    private void sliceDialog() {
        final double[] cuts = { 0.10, 0.15, 0.20, 0.30, 0.50 };
        String[] it = { "10 cm – vysavač (LiDAR nízko)", "15 cm", "20 cm – podvozek Robot007 (doporučeno)", "30 cm", "50 cm – vyšší robot" };
        new AlertDialog.Builder(this).setTitle("Řez " + storeyName(storey) + " – výška LiDARu nad podlahou")
                .setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, final int w) {
                    if (plan != null && plan.map.count(NavMap.WALL) > 0)
                        Ui.confirm(IndoorActivity.this, "Nový řez", "Úpravy mapy tohoto patra se nahradí řezem z modelu (start a trasy zůstanou).", new Runnable() { public void run() { slice(cuts[w]); } });
                    else slice(cuts[w]);
                } }).show();
    }

    private void slice(double cut) {
        NavMap m = p.model.slice(floors[storey], cut, 0.05, p.model.storeys.isEmpty() ? -1 : storey);
        int removed = m.clean(6);
        if (plan == null) { plan = new IndoorPlan(); plan.storey = storey; }
        else pushUndo();
        plan.map = m; plan.cut = cut;
        changed(true);
        view.fit = true;
        int doors = 0;
        for (int i = 0; i < p.model.kind.length; i++) if (p.model.kind[i] == PropModel.K_DOOR) doors++;
        toast(String.format(Locale.US, "Řez ve výšce %.0f cm: %d buněk stěn, %.0f m² volna%s%s", cut * 100, m.count(NavMap.WALL), m.count(NavMap.FREE) * 0.0025,
                doors > 0 ? " · dveře vynechány" : " · model nemá dveře jako prvky (IFC) – průchody případně uvolni gumou", removed > 0 ? " · vyčištěno " + removed : ""));
        if (!plan.hasStart()) setTool(T_START);
    }

    private void cleanMap() {
        if (plan == null) return;
        pushUndo();
        int n = plan.map.clean(12);
        changed(true);
        toast(n == 0 ? "Mapa je čistá" : "Vyčištěno " + n + " buněk (šum, drobné kusy, díry)");
    }

    // ------------------------------------------------------------ trasy

    private void routesMenu() {
        if (plan == null) return;
        List<String> it = new ArrayList<String>();
        for (IndoorPlan.Route r : plan.routes) it.add((plan.routes.indexOf(r) == plan.active ? "● " : "○ ") + r.name + " · " + r.pts.size() + " bodů" + (r.loop ? " · hlídka" : ""));
        it.add("+ Nová trasa");
        if (plan.active >= 0) { it.add("Smazat poslední bod"); it.add(plan.routes.get(plan.active).loop ? "Vypnout hlídku (dokola)" : "Zapnout hlídku (dokola)"); it.add("Smazat trasu"); }
        final int n = plan.routes.size();
        new AlertDialog.Builder(this).setTitle("Trasy").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w < n) { plan.active = w; setTool(T_ROUTE); }
            else if (w == n) newRoute();
            else if (w == n + 1) { List<double[]> pt = plan.routes.get(plan.active).pts; if (!pt.isEmpty()) pt.remove(pt.size() - 1); }
            else if (w == n + 2) { IndoorPlan.Route r = plan.routes.get(plan.active); r.loop = !r.loop; }
            else if (w == n + 3) { plan.routes.remove(plan.active); plan.active = plan.routes.isEmpty() ? -1 : 0; }
            changed(false);
        } }).show();
    }

    private void newRoute() {
        IndoorPlan.Route r = new IndoorPlan.Route();
        r.name = "Trasa " + (plan.routes.size() + 1);
        plan.routes.add(r); plan.active = plan.routes.size() - 1;
        setTool(T_ROUTE);
    }

    // ------------------------------------------------------------ robot

    private double rot() { return p.placed() ? p.yaw : 0; }

    /** Model -> SLAM robota: podle navazani v nemovitosti (nastavi ho nahrani mapy), jinak podle startu planu. */
    private double[] toRobot(double x, double y) { return p.slamSet ? p.modelToSlam(x, y) : IndoorPlan.toSlam(x, y, plan.sx, plan.sy, rot()); }
    private double[] fromRobot(double x, double y) { return p.slamSet ? p.slamToModel(x, y) : IndoorPlan.toModel(x, y, plan.sx, plan.sy, rot()); }
    private double robotRot() { return p.slamSet ? p.slamRot : rot(); }

    private boolean needModule() {
        if (url.length() == 0) { toast("Není připojený modul robota (Operátor › Modul)"); return false; }
        return true;
    }

    private boolean needStart() {
        if (plan == null) { toast("Nejdřív udělej řez z modelu"); return false; }
        if (!plan.hasStart()) { toast("Nejdřív nastav start (klepni do místnosti)"); setTool(T_START); return false; }
        return true;
    }

    /** Pripravena mapa do robota: lokalizace (mode loc) nebo mapovani nad ni (map). */
    private void upload(final boolean mapping) { upload(mapping ? "map" : "loc", null); }

    private void upload(final String mode, final Runnable then) {
        if (!needModule() || !needStart()) return;
        savePlan();
        final double rot = rot();
        NavMap sm = plan.slamMap(rot);
        double ext = Math.max(Math.max(Math.abs(sm.x0), Math.abs(sm.x0 + sm.w * sm.res)), Math.max(Math.abs(sm.y0), Math.abs(sm.y0 + sm.h * sm.res)));
        if (ext > 25) toast(String.format(Locale.US, "Pozor: mapa sahá %.0f m od startu, SLAM pojme ±25 m – okraje se oříznou", ext));
        double hdg = Double.NaN, half = 180;
        if (!Double.isNaN(plan.shdg)) { hdg = HeadingCal.wrap360(plan.shdg + rot); half = 25; }
        else if (!Double.isNaN(chassisHdg) && SystemClock.uptimeMillis() - statusAt < 10000) { hdg = chassisHdg; half = 35; }
        try {
            JSONObject o = new JSONObject();
            o.put("map", sm.encode()); o.put("mode", mode);
            o.put("pose", new JSONArray().put(0).put(0).put(Double.isNaN(hdg) ? JSONObject.NULL : (Object) hdg).put(half));
            o.put("home", new JSONArray().put(0).put(0));
            o.put("name", p.name + " · " + storeyName(storey));
            final String why = Double.isNaN(hdg) ? "směr hledá v celém kruhu" : String.format(Locale.US, "směr %03.0f° ±%.0f°", hdg, half);
            status.setText("Nahrávám připravenou mapu do robota…");
            api.postJson("/api/slam/prior", o.toString(), new RemoteApi.Result() { public void done(JSONObject r, String err) {
                if (err != null) { toast("Nahrání do robota: " + err); return; }
                p.slamOx = plan.sx; p.slamOy = plan.sy; p.slamRot = rot; p.slamStorey = storey; p.slamSet = true;
                PropertyActivity.store(IndoorActivity.this).save(p);
                toast("Mapa je v robotu (" + ("map".equals(mode) ? "mapování nad ní" : "lokalizace") + "). Robot hledá polohu kolem startu – " + why + ".");
                slam = r; pngSeq = -1;
                if (then != null) then.run();
            } });
        } catch (Exception e) { toast(String.valueOf(e)); }
    }

    private void mappingMenu() {
        if (!needModule()) return;
        String[] it = { "Mapovat nad připravenou mapou – klíče automaticky (posun 30 cm / otočení 15°)",
                "Mapovat – klíče ručně (zastav robota a klepni „Klíč skenu“)",
                "Mapovat průběžně (bez klíčů, původní SLAM)",
                "Jen lokalizace v připravené mapě (mapa se nemění)",
                "Prozkoumat neznámé automaticky (robot sám jezdí k hranicím mapy)",
                "Smazat naučenou mapu v robotu (připravená zůstane)" };
        new AlertDialog.Builder(this).setTitle("Mapování podvozkem s LiDARem").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, final int w) {
            if (w == 5) { Ui.confirm(IndoorActivity.this, "Smazat naučenou mapu?", "Smažou se i klíče skenů. Připravená mapa v robotu zůstane.", new Runnable() { public void run() { slamCmd("reset", "1", "Naučená mapa smazána"); } }); return; }
            final String km = w == 0 ? "auto" : w == 1 ? "manual" : "cont";
            final String mm = w == 3 ? "loc" : "map";
            Runnable go = new Runnable() { public void run() {
                Map<String, String> q = new LinkedHashMap<String, String>();
                q.put("run", "1"); q.put("mapMode", mm); if (w < 3) q.put("keyMode", km);
                api.post("/api/slam", q, new RemoteApi.Result() { public void done(JSONObject r, String err) {
                    if (err != null) { toast("SLAM: " + err); return; }
                    slam = r;
                    toast(w == 1 ? "Ruční klíče: přejeď, zastav a klepni „Klíč skenu“" : w == 3 ? "Jen lokalizace" : "Mapuji");
                    if (w == 4) navCmd("explore", "1", "Průzkum spuštěn");
                } });
            } };
            boolean hasPrior = slam != null && slam.has("prior");
            if (plan != null && plan.hasStart() && !hasPrior) upload("map", go);     // pripravena mapa jeste neni v robotu
            else go.run();
        } }).show();
    }

    private void key() {
        if (!needModule()) return;
        slamCmd("key", "1", "Klíč: vloží se při příštím dobrém skenu (robot má stát)");
    }

    private void slamCmd(String k, String v, final String ok) {
        Map<String, String> q = new LinkedHashMap<String, String>();
        q.put(k, v);
        api.post("/api/slam", q, new RemoteApi.Result() { public void done(JSONObject r, String err) { if (err != null) toast("SLAM: " + err); else { slam = r; toast(ok); } } });
    }

    private void navCmd(String k, String v, final String ok) {
        if (!needModule()) return;
        Map<String, String> q = new LinkedHashMap<String, String>();
        q.put(k, v);
        api.post("/api/nav", q, new RemoteApi.Result() { public void done(JSONObject r, String err) { if (err != null) toast("Navigace: " + err); else { slam = r; nav = r.optJSONObject("nav"); toast(ok); } } });
    }

    private void mergeSlam() {
        if (!needModule() || !needStart()) return;
        api.get("/api/slam/grid", new RemoteApi.Result() { public void done(JSONObject r, String err) {
            if (err != null) { toast("Mapa z robota: " + err); return; }
            String m = r.optString("map", "");
            if (m.length() == 0 || "null".equals(m)) { toast("Robot zatím nemá naučenou mapu"); return; }
            try {
                NavMap g = NavMap.decode(m);
                pushUndo();
                if (!p.slamSet) { toast("Robot nemá navázanou mapu – nejdřív Do robota"); return; }
                int n = plan.merge(g, p.slamRot, p.slamOx, p.slamOy);
                int c = plan.map.clean(10);
                changed(true);
                toast("Převzato ze SLAM: " + n + " buněk změněno, vyčištěno " + c + ". Mapu pak znovu nahraj do robota.");
            } catch (Exception e) { toast("Mapa z robota: " + e.getMessage()); }
        } });
    }

    private void driveMenu() {
        if (!needModule()) return;
        final List<String> it = new ArrayList<String>();
        final List<Runnable> act = new ArrayList<Runnable>();
        it.add("Jeď na místo (klepni do mapy)"); act.add(new Runnable() { public void run() { setTool(T_GOTO); } });
        if (plan != null) for (final IndoorPlan.Route r : plan.routes) {
            if (r.pts.isEmpty()) continue;
            it.add("Trasa „" + r.name + "“ jednou"); act.add(new Runnable() { public void run() { route(r, false); } });
            it.add("Hlídka „" + r.name + "“ dokola"); act.add(new Runnable() { public void run() { route(r, true); } });
        }
        it.add("Domů na start"); act.add(new Runnable() { public void run() { navCmd("home", "1", "Jedu domů na start"); } });
        it.add("Prozkoumat neznámé (mapování)"); act.add(new Runnable() { public void run() { navCmd("explore", "1", "Průzkum spuštěn"); } });
        it.add("Robot teď stojí na startu – najít polohu znovu"); act.add(new Runnable() { public void run() { resetPose(); } });
        new AlertDialog.Builder(this).setTitle("Autonomní jízda").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { act.get(w).run(); } }).show();
    }

    private void route(IndoorPlan.Route r, boolean loop) {
        if (!needStart()) return;
        StringBuilder b = new StringBuilder();
        for (double[] q : r.pts) {
            double[] s = toRobot(q[0], q[1]);
            if (b.length() > 0) b.append(';');
            b.append(String.format(Locale.US, "%.2f,%.2f", s[0], s[1]));
        }
        Map<String, String> q = new LinkedHashMap<String, String>();
        q.put("route", b.toString()); q.put("loop", loop ? "1" : "0"); q.put("name", r.name);
        api.post("/api/nav", q, new RemoteApi.Result() { public void done(JSONObject o, String err) { if (err != null) toast("Trasa: " + err); else { slam = o; nav = o.optJSONObject("nav"); } } });
        toast((loop ? "Hlídka " : "Trasa ") + r.name + " (" + r.pts.size() + " bodů)");
    }

    private void resetPose() {
        if (!needStart()) return;
        double rot = robotRot();
        double[] st = toRobot(plan.sx, plan.sy);
        String hd = !Double.isNaN(plan.shdg) ? String.format(Locale.US, "%.1f,25", HeadingCal.wrap360(plan.shdg + rot))
                : !Double.isNaN(chassisHdg) ? String.format(Locale.US, "%.1f,35", chassisHdg) : ",180";
        slamCmd("pose", String.format(Locale.US, "%.2f,%.2f,", st[0], st[1]) + hd, "Robot hledá polohu kolem startu");
    }

    private void gotoModel(double x, double y) {
        if (!needStart()) return;
        double[] s = toRobot(x, y);
        navCmd("goto", String.format(Locale.US, "%.2f,%.2f", s[0], s[1]), "Jedu na místo");
        setTool(T_PAN);
    }

    // ------------------------------------------------------------ nalezeni robota, rucni poloha, klice, verze

    private void findMenu() {
        if (!needModule()) return;
        String[] it = { "Robot stojí v místnosti… (klepni do ní)", "Hledat v celé mapě", "Ručně: posunout a otočit robota v mapě", "Robot stojí na startu" };
        new AlertDialog.Builder(this).setTitle("Kde je robot?").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) setTool(T_FIND);
            else if (w == 1) withMap(new Runnable() { public void run() { slamCmd("find", "all", "Hledám robota v celé mapě (všechny směry)…"); } });
            else if (w == 2) withMap(new Runnable() { public void run() { setTool(T_POSE); } });
            else resetPose();
        } }).show();
    }

    /** Pripravena mapa musi byt v robotu (navazani SLAM <-> dum); kdyz neni, nahraje se a pak pokracuje. */
    private void withMap(Runnable r) {
        if (!needStart()) return;
        if (p.slamSet && slam != null && slam.has("prior")) r.run();
        else upload("map", r);                                     // mapovat nad planem: mapa se dal tvori (jen lokalizace by mapu nekreslila)
    }

    /** Hledani v mistnosti pod prstem (IFC mistnost, jinak ctverec 5 x 5 m). */
    private void findAt(final double x, final double y) {
        withMap(new Runnable() { public void run() {
            PropModel.Room r = p.roomAt(x, y, p.model.storeys.isEmpty() ? -1 : storey);
            double[] mx, my;
            if (r != null && r.x.length >= 3) { mx = r.x; my = r.y; }
            else { mx = new double[] { x - 2.5, x + 2.5, x + 2.5, x - 2.5 }; my = new double[] { y - 2.5, y - 2.5, y + 2.5, y + 2.5 }; }
            StringBuilder b = new StringBuilder();
            for (int i = 0; i < mx.length; i++) {
                double[] q = toRobot(mx[i], my[i]);
                if (b.length() > 0) b.append(';');
                b.append(String.format(Locale.US, "%.2f,%.2f", q[0], q[1]));
            }
            slamCmd("find", b.toString(), "Hledám robota " + (r != null ? "v místnosti " + (r.name.length() > 0 ? r.name : r.number) : "v okolí 5 × 5 m") + "…");
            setTool(T_PAN);
        } });
    }

    /** Duch robota pro rucni polohu: z aktualni polohy (SLAM), jinak ze startu. */
    private void startGhost() {
        JSONObject ps = slam == null ? null : slam.optJSONObject("pose");
        if (ps != null) { gx = ps.optDouble("x"); gy = ps.optDouble("y"); gth = ps.optDouble("th"); }
        else if (plan != null && plan.hasStart()) { double[] q = toRobot(plan.sx, plan.sy); gx = q[0]; gy = q[1]; gth = Double.isNaN(chassisHdg) ? 0 : chassisHdg; }
        if (view != null) view.invalidate();
    }

    private void confirmPose() {
        if (!needModule()) return;
        if (Double.isNaN(gx)) { setTool(T_POSE); return; }
        slamCmd("pose", String.format(Locale.US, "%.2f,%.2f,%.1f,8,0.3", gx, gy, HeadingCal.wrap360(gth)), "Poloha nastavena – robot ji upřesní podle mapy (±30 cm, ±8°)");
        gx = Double.NaN;
        setTool(T_PAN);
    }

    private void keyTap(final int id, double score) {
        new AlertDialog.Builder(this).setTitle("Klíč skenu #" + id).setMessage(String.format(Locale.US, "Shoda při vložení %.2f. Smazáním se mapa robota znovu sestaví ze zbylých klíčů (připravená mapa zůstane).", score))
                .setPositiveButton("Smazat klíč", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { keysN = -2; slamCmd("kfdel", String.valueOf(id), "Klíč #" + id + " smazán, mapa znovu sestavena"); } })
                .setNegativeButton("Nechat", null).show();
    }

    private void versionsMenu() {
        if (!needModule()) return;
        api.get("/api/slam/versions", new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (err != null) { toast("Verze map: " + err); return; }
            final JSONArray v = o.optJSONArray("versions");
            final int n = v == null ? 0 : v.length();
            String[] it = new String[n + 1];
            it[0] = "+ Uložit aktuální mapu jako novou verzi…";
            java.text.SimpleDateFormat df = new java.text.SimpleDateFormat("d.M. HH:mm", Locale.US);
            for (int i = 0; i < n; i++) {
                JSONObject e = v.optJSONObject(i);
                it[i + 1] = e.optString("name") + " · " + df.format(new java.util.Date(e.optLong("time"))) + " · " + e.optInt("keys") + " klíčů"
                        + (e.optDouble("areaM2", 0) > 0 ? String.format(Locale.US, " · %.0f m²", e.optDouble("areaM2")) : "") + (e.optString("prop").length() > 0 ? " · " + e.optString("prop") : "");
            }
            new AlertDialog.Builder(IndoorActivity.this).setTitle("Verze mapy v robotu (SD karta modulu: MAROS/slam)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                if (w == 0) saveVersion(); else versionItem(v.optJSONObject(w - 1));
            } }).show();
        } });
    }

    private void saveVersion() {
        final android.widget.EditText e = new android.widget.EditText(this);
        e.setText(p.name + " " + storeyName(storey) + " " + new java.text.SimpleDateFormat("d.M. HH.mm", Locale.US).format(new java.util.Date()));
        new AlertDialog.Builder(this).setTitle("Název verze").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            try {
                savePlan();
                JSONObject x = new JSONObject().put("propId", p.id).put("propName", p.name).put("storey", storey);
                if (plan != null) x.put("plan", plan.toJson());
                if (p.slamSet) x.put("binding", new JSONObject().put("ox", p.slamOx).put("oy", p.slamOy).put("rot", p.slamRot).put("storey", p.slamStorey));
                api.postJson("/api/slam/version?save=" + java.net.URLEncoder.encode(e.getText().toString(), "UTF-8"), x.toString(), new RemoteApi.Result() { public void done(JSONObject o, String err) {
                    if (err != null) toast("Uložení verze: " + err); else toast("Uloženo jako „" + o.optString("saved") + "“ (MAROS/slam na SD kartě modulu, i PNG a PGM/YAML pro ROS)");
                } });
            } catch (Exception ex) { toast(String.valueOf(ex)); }
        } }).setNegativeButton("Zrušit", null).show();
    }

    private void versionItem(final JSONObject v) {
        final String name = v.optString("name");
        String[] it = { "Načíst a pokračovat", "Stáhnout do tohoto telefonu (Stažené/MAROS/slam)", "Smazat" };
        new AlertDialog.Builder(this).setTitle(name).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) loadVersion(name);
            else if (w == 1) downloadVersion(v);
            else Ui.confirm(IndoorActivity.this, "Smazat verzi " + name + "?", "Smaže se ze SD karty modulu.", new Runnable() { public void run() {
                Map<String, String> q = new LinkedHashMap<String, String>(); q.put("delete", name);
                api.post("/api/slam/version", q, new RemoteApi.Result() { public void done(JSONObject o, String err) { toast(err != null ? "Smazání: " + err : "Verze smazána"); } });
            } });
        } }).show();
    }

    private void loadVersion(final String name) {
        Map<String, String> q = new LinkedHashMap<String, String>(); q.put("load", name);
        api.post("/api/slam/version", q, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (err != null) { toast("Načtení verze: " + err); return; }
            JSONObject ld = o.optJSONObject("loaded"), x = ld == null ? null : ld.optJSONObject("extra");
            String msg = "Načteno „" + name + "“ (" + (ld == null ? 0 : ld.optInt("keys")) + " klíčů).";
            if (x != null && p.id.equals(x.optString("propId"))) {
                try {
                    JSONObject b = x.optJSONObject("binding");
                    if (b != null) { p.slamOx = b.optDouble("ox"); p.slamOy = b.optDouble("oy"); p.slamRot = b.optDouble("rot"); p.slamStorey = b.optInt("storey"); p.slamSet = true; PropertyActivity.store(IndoorActivity.this).save(p); }
                    if (x.has("plan")) {
                        savePlan();
                        storey = x.optInt("storey", storey);
                        plan = IndoorPlan.fromJson(x.getJSONObject("plan"));
                        dirty = true; savePlan(); undo.clear(); view.mapBmp = null; view.fit = true;
                        msg += " Připravená mapa a trasy obnoveny.";
                    }
                } catch (Exception e) { msg += " Plán se nepodařilo obnovit: " + e.getMessage(); }
            } else if (x != null) msg += " Verze patří k nemovitosti " + x.optString("propName") + ".";
            toast(msg + " Teď ukaž, kde robot stojí.");
            pngSeq = -1; keysN = -2;
            findMenu();
        } });
    }

    private void downloadVersion(JSONObject v) {
        String path = v.optString("path"), name = v.optString("name");
        if (path.length() == 0) { toast("Modul neposlal cestu ke složce"); return; }
        try {
            android.app.DownloadManager dm = (android.app.DownloadManager) getSystemService(Context.DOWNLOAD_SERVICE);
            for (String f : new String[] { "session.json", "map.png", "map.pgm", "map.yaml" }) {
                android.app.DownloadManager.Request r = new android.app.DownloadManager.Request(android.net.Uri.parse(url + "/dl?path=" + java.net.URLEncoder.encode(path + "/" + f, "UTF-8")));
                r.setTitle("MAROS mapa " + name + " " + f);
                r.setDestinationInExternalPublicDir(android.os.Environment.DIRECTORY_DOWNLOADS, "MAROS/slam/" + name.replace('/', '_') + "/" + f);
                dm.enqueue(r);
            }
            toast("Stahuji do Stažené/MAROS/slam/" + name);
        } catch (Exception e) { toast("Stažení: " + e.getMessage()); }
    }

    // ------------------------------------------------------------ stav z modulu

    private final Runnable poll = new Runnable() { public void run() {
        h.postDelayed(this, 700);
        if (url.length() == 0 || pollBusy) { updateStatus(); return; }
        pollBusy = true;
        api.getFrom(url, "/api/slam", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            pollBusy = false;
            if (o != null) { slam = o; nav = o.optJSONObject("nav"); slamAt = SystemClock.uptimeMillis(); maybePng(); maybeKeys(); }
            updateStatus();
            view.invalidate();
        } });
        if (SystemClock.uptimeMillis() - statusAt > 3000) api.getFrom(url, "/api/status", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (o == null) return;
            statusAt = SystemClock.uptimeMillis();
            JSONObject ch = o.optJSONObject("chassis");
            chassisHdg = ch != null && ch.optLong("ageMs", 9999) < 3000 ? HeadingCal.chassisHdg(ch) : Double.NaN;
        } });
    } };

    private void maybeKeys() {
        int n = slam.optInt("keys", 0);
        if (n == keysN && SystemClock.uptimeMillis() - keysAt < 15000) return;
        keysN = n; keysAt = SystemClock.uptimeMillis();
        api.getFrom(url, "/api/slam/keys", 4000, new RemoteApi.Result() { public void done(JSONObject o, String err) { if (o != null) { keys = o.optJSONArray("keys"); view.invalidate(); } } });
    }

    private void maybePng() {
        if (slam == null || pngBusy) return;
        int seq = slam.optInt("mapSeq", -1);
        long now = SystemClock.uptimeMillis();
        if (seq == pngSeq || now - pngAt < 2500) return;
        JSONObject b = slam.optJSONObject("bounds");
        if (b == null) return;
        final double[] bb = { b.optDouble("x0"), b.optDouble("y0"), b.optDouble("x1"), b.optDouble("y1") };
        final int s2 = seq;
        pngBusy = true; pngAt = now;
        final String u = url;
        new Thread("indoor-png") { public void run() {
            Bitmap bm = null;
            try {
                java.net.HttpURLConnection c = (java.net.HttpURLConnection) new java.net.URL(u + "/api/slam/map.png?learned=1").openConnection();
                c.setConnectTimeout(3000); c.setReadTimeout(8000);
                try { bm = BitmapFactory.decodeStream(c.getInputStream()); } finally { c.disconnect(); }
            } catch (Throwable ignored) { }
            final Bitmap fb = bm;
            h.post(new Runnable() { public void run() {
                pngBusy = false;
                if (fb != null) { slamPng = fb; slamPngB = bb; pngSeq = s2; view.invalidate(); }
            } });
        } }.start();
    }

    private void updateStatus() {
        if (!advanced) { simpleStatus(); return; }
        StringBuilder b = new StringBuilder();
        b.append(p.name).append(" · ").append(storeyName(storey));
        if (plan != null) b.append(plan.hasStart() ? " · start: " + (plan.startName.length() > 0 ? plan.startName : "nastaven") : " · bez startu");
        if (!p.placed()) b.append(" · dům není umístěný na mapě (sever = nahoru v modelu)");
        if (url.length() == 0) b.append("\nModul nepřipojen");
        else if (slam == null || SystemClock.uptimeMillis() - slamAt > 5000) b.append("\n").append(modName.length() > 0 ? modName : url).append(": bez spojení");
        else {
            JSONObject pr = slam.optJSONObject("prior");
            String mm = slam.optString("mapMode");
            b.append("\nSLAM: ").append("loc".equals(mm) ? "lokalizace v připravené mapě" : "map+prior".equals(mm) ? "mapování nad připravenou mapou" : "mapování bez připravené mapy");
            if (!"loc".equals(mm)) {
                String km = slam.optString("keyMode");
                b.append(" · ").append("auto".equals(km) ? "klíče auto" : "manual".equals(km) ? "klíče ručně" : "průběžně");
                if (!"cont".equals(km)) b.append(" (").append(slam.optInt("keys")).append(slam.optBoolean("keyPending") ? ", čeká na klíč" : "").append(")");
            }
            JSONObject se = slam.optJSONObject("search");
            if (se != null) b.append(" · ").append(slam.optString("headingSrc").split(" · ")[0]);
            else if (slam.has("localized")) b.append(" · poloha nalezena");
            if (slam.optString("version").length() > 0) b.append(" · verze ").append(slam.optString("version"));
            b.append(String.format(Locale.US, " · shoda %.2f", slam.optDouble("score")));
            if (!slam.optBoolean("running", true)) b.append(" · SLAM pozastaven");
            if (nav != null) {
                String st = nav.optString("state"), msg = nav.optString("msg"), task = nav.optString("task");
                b.append("\nJízda: ").append(task.length() > 0 ? task + " – " : "").append(st);
                JSONObject rt = nav.optJSONObject("route");
                if (rt != null) b.append(String.format(Locale.US, " · bod %d/%d%s", rt.optInt("idx") + 1, rt.optInt("n"), rt.optBoolean("loop") ? " · kolo " + (rt.optInt("laps") + 1) : ""));
                if (msg.length() > 0 && "idle".equals(nav.optString("mode"))) b.append(" (").append(msg).append(")");
            }
        }
        status.setText(b.toString());
    }

    // ------------------------------------------------------------ mapa

    final class MapView extends View {
        final Paint pt = new Paint(Paint.ANTI_ALIAS_FLAG), tx = new Paint(Paint.ANTI_ALIAS_FLAG);
        Bitmap mapBmp;
        boolean fit = true;
        double sc = 40, ox, oy;                  // px/m, obrazovka = (ox + x*sc, oy - y*sc)
        final ScaleGestureDetector sg;
        float lx, ly, dx0, dy0;
        boolean multi, drag;
        long downT;
        double ax, ay, bx, by;                   // tah v m modelu

        MapView(Context c) {
            super(c);
            sg = new ScaleGestureDetector(c, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
                public boolean onScale(ScaleGestureDetector g) {
                    double f = g.getScaleFactor(), mx = (g.getFocusX() - ox) / sc, my = (oy - g.getFocusY()) / sc;
                    sc = Math.max(5, Math.min(600, sc * f));
                    ox = g.getFocusX() - mx * sc; oy = g.getFocusY() + my * sc;
                    invalidate();
                    return true;
                }
            });
        }

        float X(double x) { return (float) (ox + x * sc); }
        float Y(double y) { return (float) (oy - y * sc); }
        double mx(float px) { return (px - ox) / sc; }
        double my(float py) { return (oy - py) / sc; }

        void doFit() {
            if (plan == null || getWidth() == 0) return;
            NavMap m = plan.map;
            float left = 118 * d, top = 46 * d;
            double w = m.w * m.res, hh = m.h * m.res;
            sc = Math.min((getWidth() - left - 10 * d) / w, (getHeight() - top - 10 * d) / hh);
            ox = left + ((getWidth() - left) - w * sc) / 2 - m.x0 * sc;
            oy = top + ((getHeight() - top) + hh * sc) / 2 + m.y0 * sc;
            fit = false;
        }

        Bitmap bmp() {
            if (mapBmp != null) return mapBmp;
            NavMap m = plan.map;
            int[] px = new int[m.w * m.h];
            for (int j = 0; j < m.h; j++) for (int i = 0; i < m.w; i++) {
                byte v = m.c[j * m.w + i];
                px[(m.h - 1 - j) * m.w + i] = v == NavMap.WALL ? 0xFFE6ECF0 : v == NavMap.FREE ? 0xFF2A3239 : v == NavMap.FENCE ? 0xFF8E2A31 : 0x00000000;
            }
            mapBmp = Bitmap.createBitmap(px, m.w, m.h, Bitmap.Config.ARGB_8888);
            return mapBmp;
        }

        @Override
        protected void onDraw(Canvas c) {
            if (plan == null) {
                tx.setColor(0xFF90A4AE); tx.setTextSize(15 * d);
                c.drawText("Udělej řez patrem z modelu (tlačítko Řez z modelu)", 130 * d, 90 * d, tx);
                return;
            }
            if (fit) doFit();
            NavMap m = plan.map;
            // pudorys (plan) dole, naucena SLAM mapa robota navrch (azurove steny, pruhledne pozadi) - je videt, co robot namapoval
            RectF dst = new RectF(X(m.x0), Y(m.y0 + m.h * m.res), X(m.x0 + m.w * m.res), Y(m.y0));
            pt.setFilterBitmap(false);
            pt.setAlpha(slamPng != null && showSlam() ? 170 : 255);
            c.drawBitmap(bmp(), null, dst, pt);
            pt.setAlpha(255);
            if (slamPng != null && slamPngB != null && p.slamSet && showSlam()) {
                double[] a = fromRobot(slamPngB[0], slamPngB[3]), b = fromRobot(slamPngB[2], slamPngB[3]), e = fromRobot(slamPngB[0], slamPngB[1]);
                Matrix mt = new Matrix();
                mt.setPolyToPoly(new float[] { 0, 0, slamPng.getWidth(), 0, 0, slamPng.getHeight() }, 0,
                        new float[] { X(a[0]), Y(a[1]), X(b[0]), Y(b[1]), X(e[0]), Y(e[1]) }, 0, 3);
                c.drawBitmap(slamPng, mt, pt);
            }
            // mistnosti
            tx.setTextSize(11 * d); tx.setColor(0xFF90CAF9);
            for (PropModel.Room r : p.model.rooms) {
                if (!p.model.storeys.isEmpty() && r.storey != storey) continue;
                String n = r.name.length() > 0 ? r.name : r.number;
                c.drawText(n, X(r.cx) - tx.measureText(n) / 2, Y(r.cy), tx);
            }
            // trasy
            for (int k = 0; k < plan.routes.size(); k++) {
                IndoorPlan.Route r = plan.routes.get(k);
                boolean act = k == plan.active;
                pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth((act ? 3 : 2) * d); pt.setColor(act ? 0xFFFFC107 : 0xAAFFC107);
                Path pa = new Path();
                for (int i = 0; i < r.pts.size(); i++) { double[] q = r.pts.get(i); if (i == 0) pa.moveTo(X(q[0]), Y(q[1])); else pa.lineTo(X(q[0]), Y(q[1])); }
                if (r.loop && r.pts.size() > 2) pa.close();
                c.drawPath(pa, pt);
                pt.setStyle(Paint.Style.FILL);
                for (int i = 0; i < r.pts.size(); i++) {
                    double[] q = r.pts.get(i);
                    c.drawCircle(X(q[0]), Y(q[1]), 8 * d, pt);
                    tx.setColor(Color.BLACK); tx.setTextSize(10 * d); tx.setTypeface(Typeface.DEFAULT_BOLD);
                    String sN = String.valueOf(i + 1);
                    c.drawText(sN, X(q[0]) - tx.measureText(sN) / 2, Y(q[1]) + 3.5f * d, tx);
                    tx.setTypeface(Typeface.DEFAULT);
                }
            }
            // start
            if (plan.hasStart()) {
                float sx = X(plan.sx), sy = Y(plan.sy);
                pt.setStyle(Paint.Style.FILL); pt.setColor(0xFF43A047); c.drawCircle(sx, sy, 10 * d, pt);
                pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(2 * d); pt.setColor(Color.WHITE); c.drawCircle(sx, sy, 10 * d, pt);
                if (!Double.isNaN(plan.shdg)) {
                    double a = Math.toRadians(plan.shdg);
                    c.drawLine(sx, sy, sx + (float) Math.sin(a) * 26 * d, sy - (float) Math.cos(a) * 26 * d, pt);
                }
                tx.setColor(Color.WHITE); tx.setTextSize(11 * d); c.drawText("START", sx + 13 * d, sy - 10 * d, tx);
            }
            keysDraw(c);
            robot(c);
            ghost(c);
            // nahled tahu
            if (drag && (tool == T_WALL || tool == T_FENCE || tool == T_START)) {
                pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(2 * d);
                if (tool == T_FENCE) { pt.setColor(0xFFEF5350); c.drawRect(Math.min(X(ax), X(bx)), Math.min(Y(ay), Y(by)), Math.max(X(ax), X(bx)), Math.max(Y(ay), Y(by)), pt); }
                else { pt.setColor(tool == T_WALL ? Color.WHITE : 0xFF66BB6A); pt.setStrokeWidth((tool == T_WALL ? (float) Math.max(2, 0.10 * sc) : 2 * d)); c.drawLine(X(ax), Y(ay), X(bx), Y(by), pt); }
            }
            // meritko
            double step = sc > 120 ? 0.5 : sc > 50 ? 1 : sc > 20 ? 2 : 5;
            pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(2 * d); pt.setColor(0xFFB0BEC5);
            float y0 = getHeight() - 14 * d, x0 = getWidth() - 20 * d - (float) (step * sc);
            c.drawLine(x0, y0, x0 + (float) (step * sc), y0, pt);
            tx.setColor(0xFFB0BEC5); tx.setTextSize(11 * d);
            c.drawText((step < 1 ? "50 cm" : (int) step + " m"), x0, y0 - 5 * d, tx);
            tx.setColor(0xFF78909C);
            c.drawText("nástroj: " + TOOL_NAMES[tool] + " · bílá = stěna · tmavá = volno · červená = zákaz · žlutá = trasy", 120 * d, getHeight() - 8 * d, tx);
        }

        boolean showSlam() { return slam != null && SystemClock.uptimeMillis() - slamAt < 8000; }

        /** Robot, sken, trajektorie a planovana cesta (SLAM -> model). */
        void robot(Canvas c) {
            if (!showSlam() || !p.slamSet) return;
            double r = p.slamRot;
            JSONArray tr = slam.optJSONArray("traj");
            if (tr != null && tr.length() > 1) {
                Path pa = new Path();
                for (int i = 0; i < tr.length(); i++) {
                    JSONArray q = tr.optJSONArray(i);
                    double[] m = fromRobot(q.optDouble(0), q.optDouble(1));
                    if (i == 0) pa.moveTo(X(m[0]), Y(m[1])); else pa.lineTo(X(m[0]), Y(m[1]));
                }
                pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(1.5f * d); pt.setColor(0x9926C6DA); c.drawPath(pa, pt);
            }
            JSONArray bd2 = nav == null ? null : nav.optJSONArray("band");     // pas stopy sirky podvozku
            if (bd2 != null && bd2.length() > 1) {
                Path bp = new Path();
                for (int i = 0; i < bd2.length(); i++) { JSONArray q = bd2.optJSONArray(i); double[] m = fromRobot(q.optDouble(0), q.optDouble(1)); if (i == 0) bp.moveTo(X(m[0]), Y(m[1])); else bp.lineTo(X(m[0]), Y(m[1])); }
                for (int i = bd2.length() - 1; i >= 0; i--) { JSONArray q = bd2.optJSONArray(i); double[] m = fromRobot(q.optDouble(2), q.optDouble(3)); bp.lineTo(X(m[0]), Y(m[1])); }
                bp.close();
                pt.setStyle(Paint.Style.FILL); pt.setColor(0x3300E676); c.drawPath(bp, pt);
            }
            JSONArray th2 = nav == null ? null : nav.optJSONArray("threats");  // predpovezene hrozby kolize
            for (int i = 0; th2 != null && i < th2.length(); i++) {
                JSONArray q = th2.optJSONArray(i); double[] m = fromRobot(q.optDouble(0), q.optDouble(1)); boolean col = q.optInt(2) >= 2;
                pt.setStyle(Paint.Style.FILL); pt.setColor(col ? 0x99FF1744 : 0x66FFAB00); c.drawCircle(X(m[0]), Y(m[1]), (col ? 7 : 5) * d, pt);
            }
            JSONArray pa2 = nav == null ? null : nav.optJSONArray("path");
            if (pa2 != null && pa2.length() > 1) {
                Path pa = new Path();
                for (int i = 0; i < pa2.length(); i++) {
                    JSONArray q = pa2.optJSONArray(i);
                    double[] m = fromRobot(q.optDouble(0), q.optDouble(1));
                    if (i == 0) pa.moveTo(X(m[0]), Y(m[1])); else pa.lineTo(X(m[0]), Y(m[1]));
                }
                pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(3 * d); pt.setColor(0xFF00E676); c.drawPath(pa, pt);
            }
            JSONArray sn = slam.optJSONArray("scan");
            pt.setStyle(Paint.Style.FILL); pt.setColor(0xFFFF5252);
            for (int i = 0; sn != null && i < sn.length(); i++) {
                JSONArray q = sn.optJSONArray(i);
                double[] m = fromRobot(q.optDouble(0), q.optDouble(1));
                c.drawCircle(X(m[0]), Y(m[1]), 1.8f * d, pt);
            }
            JSONObject ps = slam.optJSONObject("pose");
            if (ps == null) return;
            double[] m = fromRobot(ps.optDouble("x"), ps.optDouble("y"));
            double az = Math.toRadians(ps.optDouble("th") - r);                // azimut SLAM -> azimut v modelu
            float x = X(m[0]), y = Y(m[1]);
            JSONObject pr = slam.optJSONObject("prior");
            boolean ok = pr == null || pr.optBoolean("localized");
            Path tri = new Path();
            float L = 16 * d;
            tri.moveTo(x + (float) Math.sin(az) * L, y - (float) Math.cos(az) * L);
            tri.lineTo(x + (float) Math.sin(az + 2.5) * L * 0.6f, y - (float) Math.cos(az + 2.5) * L * 0.6f);
            tri.lineTo(x + (float) Math.sin(az - 2.5) * L * 0.6f, y - (float) Math.cos(az - 2.5) * L * 0.6f);
            tri.close();
            pt.setStyle(Paint.Style.FILL); pt.setColor(ok ? 0xFF29B6F6 : 0xFFFFA726); c.drawPath(tri, pt);
            pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(1.5f * d); pt.setColor(Color.WHITE); c.drawPath(tri, pt);
        }

        @Override
        public boolean onTouchEvent(MotionEvent e) {
            sg.onTouchEvent(e);
            if (plan == null) return true;
            int a = e.getActionMasked();
            if (e.getPointerCount() > 1) {
                if (!multi) { multi = true; drag = false; lx = (e.getX(0) + e.getX(1)) / 2; ly = (e.getY(0) + e.getY(1)) / 2; }
                float cx = (e.getX(0) + e.getX(1)) / 2, cy = (e.getY(0) + e.getY(1)) / 2;
                ox += cx - lx; oy += cy - ly; lx = cx; ly = cy;
                invalidate();
                return true;
            }
            float x = e.getX(), y = e.getY();
            if (a == MotionEvent.ACTION_DOWN) {
                multi = false; drag = false; lx = x; ly = y; dx0 = x; dy0 = y; downT = SystemClock.uptimeMillis();
                ax = bx = mx(x); ay = by = my(y);
                if (tool == T_FREE) { pushUndo(); brush(ax, ay); }
                if (tool == T_POSE) {
                    if (Double.isNaN(gx)) startGhost();
                    if (!Double.isNaN(gx)) {
                        double[] gm = fromRobot(gx, gy);
                        ghostMove = Math.hypot(X(gm[0]) - x, Y(gm[1]) - y) < 40 * d;
                        if (!ghostMove) ghostRot(x, y);
                    }
                }
                return true;
            }
            if (multi) { if (a == MotionEvent.ACTION_UP) multi = false; return true; }
            if (a == MotionEvent.ACTION_MOVE) {
                if (Math.hypot(x - dx0, y - dy0) > 8 * d) drag = true;
                if (tool == T_PAN || tool == T_ROUTE || tool == T_GOTO || tool == T_FIND || tool == T_KEYS) { ox += x - lx; oy += y - ly; }
                else if (tool == T_POSE && !Double.isNaN(gx)) {
                    if (ghostMove) { double[] a0 = toRobot(mx(lx), my(ly)), a1 = toRobot(mx(x), my(y)); gx += a1[0] - a0[0]; gy += a1[1] - a0[1]; }
                    else ghostRot(x, y);
                }
                else if (tool == T_FREE) { plan.map.line(bx, by, mx(x), my(y), 0.30, NavMap.FREE, -1); changed(true); }
                bx = mx(x); by = my(y); lx = x; ly = y;
                invalidate();
                return true;
            }
            if (a == MotionEvent.ACTION_UP) {
                bx = mx(x); by = my(y);
                boolean tap = !drag;
                if (!advanced && tool == T_PAN && tap) {                 // jednoduchy rezim: klepnuti = jed sem / robot je tady, podrzeni = mistnost
                    if (SystemClock.uptimeMillis() - downT > 550) roomMenu(ax, ay); else simpleTap(ax, ay);
                    drag = false; invalidate(); return true;
                }
                switch (tool) {
                    case T_START:
                        if (tap) setStart(ax, ay);
                        else if (plan.hasStart() && Math.hypot(ax - plan.sx, ay - plan.sy) < 30 / sc + 0.3) {      // tah ze startu = smer robota
                            plan.shdg = HeadingCal.wrap360(Math.toDegrees(Math.atan2(bx - plan.sx, by - plan.sy)));
                            changed(false);
                            toast(String.format(Locale.US, "Směr startu %03.0f° (v modelu)", plan.shdg));
                        } else setStart(ax, ay);
                        break;
                    case T_WALL:
                        if (!tap) { pushUndo(); plan.map.line(ax, ay, bx, by, 0.10, NavMap.WALL, NavMap.FENCE); changed(true); }
                        break;
                    case T_FENCE:
                        if (!tap) { pushUndo(); plan.map.poly(new double[] { ax, ay, bx, ay, bx, by, ax, by }, NavMap.FENCE); changed(true); }
                        break;
                    case T_ROUTE:
                        if (tap) {
                            if (plan.active < 0) newRoute();
                            plan.routes.get(plan.active).pts.add(new double[] { ax, ay });
                            changed(false);
                        }
                        break;
                    case T_GOTO:
                        if (tap) gotoModel(ax, ay);
                        break;
                    case T_FIND:
                        if (tap) findAt(ax, ay);
                        break;
                    case T_KEYS:
                        if (tap && keys != null && p.slamSet) {
                            int bi = -1; double bd = 1e9;
                            for (int i = 0; i < keys.length(); i++) {
                                JSONArray k = keys.optJSONArray(i);
                                double[] m = fromRobot(k.optDouble(1), k.optDouble(2));
                                double dd = Math.hypot(X(m[0]) - x, Y(m[1]) - y);
                                if (dd < bd) { bd = dd; bi = i; }
                            }
                            if (bi >= 0 && bd < 28 * d) keyTap(keys.optJSONArray(bi).optInt(0), keys.optJSONArray(bi).optDouble(4));
                        }
                        break;
                    default: break;
                }
                drag = false;
                invalidate();
            }
            return true;
        }

        boolean ghostMove;

        /** Otoceni ducha tak, aby predek miril k prstu. */
        void ghostRot(float x, float y) {
            double[] gm = fromRobot(gx, gy);
            double az = Math.toDegrees(Math.atan2(mx(x) - gm[0], my(y) - gm[1]));           // azimut v modelu
            gth = HeadingCal.wrap360(az + robotRot());
        }

        /** Duch robota + sken prepocitany do jeho polohy (pro rucni srovnani se stenami). */
        void ghost(Canvas c) {
            if (tool != T_POSE || Double.isNaN(gx) || !p.slamSet) return;
            JSONObject ps = slam == null ? null : slam.optJSONObject("pose");
            JSONArray sn = slam == null ? null : slam.optJSONArray("scan");
            if (ps != null && sn != null) {
                double rx = ps.optDouble("x"), ry = ps.optDouble("y"), rt = Math.toRadians(ps.optDouble("th")), nt = Math.toRadians(gth);
                double s0 = Math.sin(rt), c0 = Math.cos(rt), s1 = Math.sin(nt), c1 = Math.cos(nt);
                pt.setStyle(Paint.Style.FILL); pt.setColor(0xFFFF1744);
                for (int i = 0; i < sn.length(); i++) {
                    JSONArray q = sn.optJSONArray(i);
                    double dx = q.optDouble(0) - rx, dy = q.optDouble(1) - ry;
                    double f = dx * s0 + dy * c0, r = dx * c0 - dy * s0;                     // vpred, vpravo
                    double[] m = fromRobot(gx + f * s1 + r * c1, gy + f * c1 - r * s1);
                    c.drawCircle(X(m[0]), Y(m[1]), 2.4f * d, pt);
                }
            }
            double[] gm = fromRobot(gx, gy);
            double az = Math.toRadians(gth - robotRot());
            float x = X(gm[0]), y = Y(gm[1]), L = 18 * d;
            pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(2 * d); pt.setColor(0xFFE040FB);
            c.drawCircle(x, y, 40 * d, pt);
            Path tri = new Path();
            tri.moveTo(x + (float) Math.sin(az) * L, y - (float) Math.cos(az) * L);
            tri.lineTo(x + (float) Math.sin(az + 2.5) * L * 0.6f, y - (float) Math.cos(az + 2.5) * L * 0.6f);
            tri.lineTo(x + (float) Math.sin(az - 2.5) * L * 0.6f, y - (float) Math.cos(az - 2.5) * L * 0.6f);
            tri.close();
            pt.setStyle(Paint.Style.FILL); c.drawPath(tri, pt);
        }

        /** Klice skenu jako ctverecky (barva podle shody). */
        void keysDraw(Canvas c) {
            if (keys == null || !p.slamSet || !showSlam()) return;
            for (int i = 0; i < keys.length(); i++) {
                JSONArray k = keys.optJSONArray(i);
                double[] m = fromRobot(k.optDouble(1), k.optDouble(2));
                double sc2 = k.optDouble(4);
                pt.setStyle(Paint.Style.FILL); pt.setColor(sc2 > 0.7 ? 0xFF66BB6A : sc2 > 0.5 ? 0xFFFFCA28 : 0xFFFF7043);
                float r = (tool == T_KEYS ? 6 : 3.5f) * d;
                c.drawRect(X(m[0]) - r, Y(m[1]) - r, X(m[0]) + r, Y(m[1]) + r, pt);
                if (tool == T_KEYS) { tx.setColor(Color.WHITE); tx.setTextSize(9 * d); c.drawText("#" + k.optInt(0), X(m[0]) + r + 2 * d, Y(m[1]) + 3 * d, tx); }
            }
        }

        void brush(double x, double y) { plan.map.disc(x, y, 0.15, NavMap.FREE, -1); changed(true); }
    }

    /** Rucni rizeni podvozku (joystick): povel 10x za s, po pusteni stop; autonomie se rucnim rizenim ukonci. */
    final class JoyView extends View {
        final Paint pj = new Paint(Paint.ANTI_ALIAS_FLAG);
        float jx, jy;
        boolean held;
        final Runnable send = new Runnable() { public void run() {
            if (!held) return;
            api.drive(jx * 0.7f, jy * 0.7f);
            h.postDelayed(this, 100);
        } };

        JoyView(Context c) { super(c); }

        @Override
        protected void onDraw(Canvas c) {
            float cx = getWidth() / 2f, cy = getHeight() / 2f, R = Math.min(cx, cy) - 4 * d;
            pj.setStyle(Paint.Style.FILL); pj.setColor(0x88263340); c.drawCircle(cx, cy, R, pj);
            pj.setStyle(Paint.Style.STROKE); pj.setStrokeWidth(2 * d); pj.setColor(0xAAB0BEC5); c.drawCircle(cx, cy, R, pj);
            pj.setStyle(Paint.Style.FILL); pj.setColor(held ? 0xFFE65100 : 0xCC90A4AE);
            c.drawCircle(cx + jx * R * 0.8f, cy - jy * R * 0.8f, R * 0.28f, pj);
        }

        @Override
        public boolean onTouchEvent(MotionEvent e) {
            float cx = getWidth() / 2f, cy = getHeight() / 2f, R = Math.min(cx, cy) * 0.8f;
            int a = e.getActionMasked();
            if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_CANCEL) {
                held = false; jx = jy = 0; h.removeCallbacks(send);
                api.drive(0, 0); h.postDelayed(new Runnable() { public void run() { api.drive(0, 0); } }, 150);
                invalidate();
                return true;
            }
            jx = Math.max(-1, Math.min(1, (e.getX() - cx) / R)); jy = Math.max(-1, Math.min(1, (cy - e.getY()) / R));
            if (Math.abs(jx) < 0.08f) jx = 0;
            if (Math.abs(jy) < 0.08f) jy = 0;
            if (!held) { held = true; h.post(send); }
            invalidate();
            return true;
        }
    }

    /** Start do stredu mistnosti (IFC), jinak do klepnuteho mista; smer zustava (nebo z kompasu). */
    private void setStart(double x, double y) {
        PropModel.Room r = p.roomAt(x, y, p.model.storeys.isEmpty() ? -1 : storey);
        if (r != null && plan.map.at(r.cx, r.cy) != NavMap.WALL) { plan.sx = r.cx; plan.sy = r.cy; plan.startName = r.name.length() > 0 ? r.name : r.number; }
        else { plan.sx = x; plan.sy = y; plan.startName = ""; }
        if (plan.map.at(plan.sx, plan.sy) == NavMap.WALL) toast("Start je ve stěně – posuň ho");
        changed(false);
        if (pendingPrep) { pendingPrep = false; setTool(T_PAN); h.post(new Runnable() { public void run() { prepare(); } }); }
        toast("Start: " + (plan.startName.length() > 0 ? "střed místnosti " + plan.startName : String.format(Locale.US, "%.1f, %.1f m", plan.sx, plan.sy))
                + (Double.isNaN(plan.shdg) ? " · směr robota se vezme z kompasu podvozku (nebo táhni ze startu)" : ""));
    }
}
