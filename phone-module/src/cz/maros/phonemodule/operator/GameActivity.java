package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.Bundle;
import android.os.Handler;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.HorizontalScrollView;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

/**
 * Režim Hra: lobby (svět, scénáře s hvězdami, výběr stroje s obrázky, kamarádi přes Wi-Fi) a herní ovládání
 * (páčka, velká tlačítka Akce / Nitro / Nástroj / Kamera). Svět a logika v {@link SimGamePlay} nad enginem simulace.
 */
public class GameActivity extends Activity {
    private SimView sim; private GlTerrain glv; private SimAudio audio; private SimMulti multi; private android.net.wifi.WifiManager.MulticastLock mpLock;
    private FrameLayout root, simBox; private View lobby; private FrameLayout hud; private LinearLayout rightPad; private JoystickView joyL, joyR;
    private SharedPreferences mp, gp; private float d; private boolean arena = true; private int lastScen = -1, lastVeh = SimView.CAR;
    private final Handler h = new Handler();
    private TextView bAct, bNitro, bTool, bBuild, bMp;
    private boolean overShown;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().setFlags(WindowManager.LayoutParams.FLAG_FULLSCREEN, WindowManager.LayoutParams.FLAG_FULLSCREEN);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        mp = getSharedPreferences("operator_map", MODE_PRIVATE); gp = getSharedPreferences("maros_game", MODE_PRIVATE);
        arena = gp.getBoolean("arena", true);
        root = new FrameLayout(this); root.setBackgroundColor(0xFF12082E);
        simBox = new FrameLayout(this); root.addView(simBox, new FrameLayout.LayoutParams(-1, -1));
        setContentView(root);
        makeSim();
        buildHud();
        showLobby();
        h.post(tick);
    }

    // ---------------------------------------------------------------- svět
    private void makeSim() {
        if (sim != null) { sim.savePrefs(); sim.shutdown(); simBox.removeAllViews(); sim = null; glv = null; }
        double lat = 55.2, lon = 4.1;                                                // ostrov: daleko od skutečné mapy (prázdné moře)
        if (!arena) {
            lat = Double.NaN; lon = Double.NaN;
            try { android.location.LocationManager lm = (android.location.LocationManager) getSystemService(LOCATION_SERVICE); android.location.Location l = lm.getLastKnownLocation(android.location.LocationManager.GPS_PROVIDER);
                if (l == null) l = lm.getLastKnownLocation(android.location.LocationManager.NETWORK_PROVIDER); if (l != null) { lat = l.getLatitude(); lon = l.getLongitude(); } } catch (Throwable ignored) { }
            if (Double.isNaN(lat) && mp.contains("lat")) { lat = mp.getFloat("lat", 50.0755f); lon = mp.getFloat("lon", 14.4378f); }
            if (Double.isNaN(lat)) { lat = 50.0755; lon = 14.4378; }
        }
        sim = new SimView(this, lat, lon);
        sim.detail = mp.getInt("sim.detail", 1);
        if (audio == null) { audio = new SimAudio(); audio.enabled = mp.getBoolean("sim.sound", true); audio.volume = mp.getInt("sim.vol", 80) / 100f; }
        sim.audio = audio;
        if (mp.getBoolean("sim.gl", true) && GlTerrain.supported(this)) {
            try { glv = new GlTerrain(this); simBox.addView(glv, new FrameLayout.LayoutParams(-1, -1)); sim.gl = glv; } catch (Throwable t) { glv = null; }
        }
        simBox.addView(sim, new FrameLayout.LayoutParams(-1, -1));
        sim.gameInit(arena);
        sim.view = 0;
        if (joyL != null) { sim.joyL = joyL; }
        if (multi != null && multi.on) sim.multi = multi;
        sim.startScenario(SimGame.S_FREE, SimView.CAR);
        sim.gRunning = false;
    }

    // ---------------------------------------------------------------- herní ovládání
    private TextView round(String s, int col, float sizeDp, float text) {
        TextView t = new TextView(this); t.setText(s); t.setTextSize(text); t.setTextColor(Color.WHITE); t.setGravity(Gravity.CENTER); t.setTypeface(Typeface.DEFAULT_BOLD);
        GradientDrawable g = new GradientDrawable(GradientDrawable.Orientation.TOP_BOTTOM, new int[] { lighten(col), col }); g.setShape(GradientDrawable.OVAL); g.setStroke((int) (3 * d), 0xCCFFFFFF);
        t.setBackgroundDrawable(g);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams((int) (sizeDp * d), (int) (sizeDp * d)); lp.setMargins((int) (5 * d), (int) (5 * d), (int) (5 * d), (int) (5 * d)); t.setLayoutParams(lp);
        return t;
    }
    static int lighten(int c) { return GameWorld.mix(c, 0xFFFFFFFF, 0.35); }
    private interface Hold { void set(boolean on); }
    private void hold(View v, final Hold hd) {
        v.setOnTouchListener(new View.OnTouchListener() { public boolean onTouch(View vv, MotionEvent e) {
            int a = e.getActionMasked();
            if (a == MotionEvent.ACTION_DOWN) { hd.set(true); vv.setPressed(true); vv.setPadding(0, (int) (4 * d), 0, 0); }
            else if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_CANCEL) { hd.set(false); vv.setPressed(false); vv.setPadding(0, 0, 0, 0); }
            return true;
        } });
    }
    private void tap(View v, final Runnable r) { v.setOnClickListener(new View.OnClickListener() { public void onClick(View vv) { r.run(); } }); }

    private void buildHud() {
        hud = new FrameLayout(this);
        FrameLayout hf = hud;
        int js = (int) (160 * d);
        joyL = new JoystickView(this); joyR = new JoystickView(this);
        FrameLayout.LayoutParams l1 = new FrameLayout.LayoutParams(js, js, Gravity.BOTTOM | Gravity.LEFT); l1.setMargins((int) (16 * d), 0, 0, (int) (16 * d));
        hf.addView(joyL, l1);
        FrameLayout.LayoutParams l2 = new FrameLayout.LayoutParams(js, js, Gravity.BOTTOM | Gravity.RIGHT); l2.setMargins(0, 0, (int) (16 * d), (int) (16 * d));
        hf.addView(joyR, l2);
        sim.joyL = joyL;
        // pravá strana: velká tlačítka
        rightPad = new LinearLayout(this); rightPad.setOrientation(LinearLayout.VERTICAL); rightPad.setGravity(Gravity.RIGHT);
        LinearLayout r1 = new LinearLayout(this), r2 = new LinearLayout(this); r1.setGravity(Gravity.RIGHT); r2.setGravity(Gravity.RIGHT | Gravity.BOTTOM);
        bTool = round("🔧", 0xFF7E57C2, 58, 22); tap(bTool, new Runnable() { public void run() { sim.nextTool(); upd(); } });
        bBuild = round("🧱", 0xFF8D6E63, 58, 20); tap(bBuild, new Runnable() { public void run() { sim.nextBuild(); } });
        TextView bCam = round("🎥", 0xFF26A69A, 58, 22); tap(bCam, new Runnable() { public void run() { sim.view = (sim.view + 1) % SimBase.VIEW_NAME.length; if (sim.view == 4) sim.view = 0; } });
        TextView bReset = round("↺", 0xFF546E7A, 58, 24); tap(bReset, new Runnable() { public void run() { sim.place(sim.airplane()); sim.air = false; } });
        r1.addView(bBuild); r1.addView(bTool); r1.addView(bCam); r1.addView(bReset);
        bNitro = round("⚡\nNITRO", 0xFF0091EA, 82, 13); hold(bNitro, new Hold() { public void set(boolean on) { sim.nitroOn = on; } });
        bAct = round("💥\nAKCE", 0xFFFF3D00, 104, 15); hold(bAct, new Hold() { public void set(boolean on) { sim.actionDown = on; if (!on) sim.toolCool = Math.min(sim.toolCool, 0); } });
        r2.addView(bNitro); r2.addView(bAct);
        rightPad.addView(r1); rightPad.addView(r2);
        FrameLayout.LayoutParams lr = new FrameLayout.LayoutParams(-2, -2, Gravity.BOTTOM | Gravity.RIGHT); lr.setMargins(0, 0, (int) (12 * d), (int) (12 * d));
        hf.addView(rightPad, lr);
        // vlevo nahoře: pauza, multiplayer
        LinearLayout tl = new LinearLayout(this);
        TextView bPause = round("⏸", 0xFF5E35B1, 52, 20); tap(bPause, new Runnable() { public void run() { pauseMenu(); } });
        bMp = round("👥", 0xFF00897B, 52, 20); tap(bMp, new Runnable() { public void run() { mpDialog(); } });
        tl.addView(bPause); tl.addView(bMp);
        FrameLayout.LayoutParams lt = new FrameLayout.LayoutParams(-2, -2, Gravity.TOP | Gravity.LEFT); lt.setMargins((int) (8 * d), (int) (8 * d), 0, 0);
        hf.addView(tl, lt);
        root.addView(hud, new FrameLayout.LayoutParams(-1, -1));
        hud.setVisibility(View.GONE);
    }
    /** Viditelnost ovládání podle stroje: létající = dvě páčky, pozemní = páčka + Nitro / Akce. */
    private void upd() {
        if (sim == null) return;
        int m = sim.mode;
        boolean fly = m == SimView.DRONE || m == SimView.HELI || m == SimView.JET || m == SimView.PLANE, walk = m == SimView.WALK;
        joyR.setVisibility(fly || walk ? View.VISIBLE : View.GONE);
        sim.joyR = fly || walk ? joyR : null;
        bNitro.setVisibility(m == SimView.CAR && sim.gVeh != SimGame.V_BAGR ? View.VISIBLE : View.GONE);
        int[] t = sim.tools();
        bTool.setVisibility(t.length > 1 ? View.VISIBLE : View.GONE);
        bBuild.setVisibility(sim.tool == SimGame.T_BUILD ? View.VISIBLE : View.GONE);
        bAct.setVisibility(sim.tool != SimGame.T_NONE ? View.VISIBLE : View.GONE);
        bAct.setText(SimGame.T_ICON[sim.tool] + "\n" + (sim.tool == SimGame.T_DIG ? "KOPAT" : sim.tool == SimGame.T_BUILD ? "POSTAVIT" : sim.tool == SimGame.T_WATER ? "VODA" : sim.tool == SimGame.T_FLAME ? "OHEŇ" : sim.tool == SimGame.T_MARBLE ? "PUSTIT" : "PAL"));
        FrameLayout.LayoutParams lr = (FrameLayout.LayoutParams) rightPad.getLayoutParams();
        int want = fly || walk ? (int) (186 * d) : (int) (12 * d);
        if (lr.bottomMargin != want) { lr.bottomMargin = want; rightPad.setLayoutParams(lr); }
        bMp.setText(multi != null && multi.on ? "👥✓" : "👥");
    }
    private final Runnable tick = new Runnable() { public void run() {
        if (sim != null && lobby == null) {
            upd();
            if (sim.gOver && !overShown) { overShown = true; h.postDelayed(new Runnable() { public void run() { if (sim != null && sim.gOver) overDialog(); } }, 2600); }
        }
        h.postDelayed(this, 250);
    } };

    // ---------------------------------------------------------------- lobby
    static final int[] S_COL = { 0xFF00897B, 0xFF1565C0, 0xFF283593, 0xFFD84315, 0xFF0277BD, 0xFFF9A825, 0xFF2E7D32, 0xFF6A1B9A, 0xFF388E3C, 0xFFAD1457, 0xFFC62828, 0xFF00838F, 0xFF4527A0 };
    private void showLobby() {
        if (sim != null) { sim.gRunning = false; sim.actionDown = false; sim.nitroOn = false; }
        hud.setVisibility(View.GONE);
        if (lobby != null) root.removeView(lobby);
        ScrollView sv = new ScrollView(this);
        GradientDrawable bg = new GradientDrawable(GradientDrawable.Orientation.TL_BR, new int[] { 0xF2311B92, 0xF21A237E, 0xF2004D40 }); sv.setBackgroundDrawable(bg);
        LinearLayout col = new LinearLayout(this); col.setOrientation(LinearLayout.VERTICAL); int pd = (int) (16 * d); col.setPadding(pd, pd, pd, pd);
        sv.addView(col);
        TextView title = new TextView(this); title.setText("🎮 MAROS Hra"); title.setTextSize(30); title.setTypeface(Typeface.DEFAULT_BOLD); title.setTextColor(0xFFFFEB3B); title.setShadowLayer(8, 0, 3, 0xFF000000);
        col.addView(title);
        int totalStars = 0; for (int s = 0; s < SimGame.S_NAME.length; s++) totalStars += gp.getInt("s" + s + (arena ? "a" : "r") + "_stars", 0);
        TextView sub = new TextView(this); sub.setText("⭐ " + totalStars + " / " + (3 * SimGame.S_NAME.length) + " hvězd   🪙 " + gp.getInt("coins", 0) + " mincí" + (multi != null && multi.on ? "   👥 " + multi.players(System.currentTimeMillis()).size() + " kamarádů online" : ""));
        sub.setTextColor(0xFFE1F5FE); sub.setTextSize(14); sub.setPadding(0, 0, 0, (int) (10 * d)); col.addView(sub);
        // svět
        LinearLayout wr = new LinearLayout(this);
        wr.addView(chip("🏝 Herní ostrov", arena, new Runnable() { public void run() { if (!arena) { arena = true; gp.edit().putBoolean("arena", true).apply(); makeSim(); } showLobby(); } }));
        wr.addView(chip("🗺 Moje okolí", !arena, new Runnable() { public void run() { if (arena) { arena = false; gp.edit().putBoolean("arena", false).apply(); makeSim(); } showLobby(); } }));
        wr.addView(chip(multi != null && multi.on ? "👥 Kamarádi ✓" : "👥 Hrát s kamarády", multi != null && multi.on, new Runnable() { public void run() { mpDialog(); } }));
        col.addView(wr);
        TextView wi = new TextView(this); wi.setTextColor(0xCCFFFFFF); wi.setTextSize(12);
        wi.setText(arena ? "Ostrov s městečkem, stadionem, parkem skoků, Kopcem, okružní silnicí s provozem a pláží." : "Skutečné okolí z mapy (terén, budovy, silnice). Hra přidá rampy, bedny a stromy kolem startu.");
        wi.setPadding(0, (int) (4 * d), 0, (int) (12 * d)); col.addView(wi);
        // scénáře
        int cols = getResources().getDisplayMetrics().widthPixels / d > 640 ? 4 : getResources().getDisplayMetrics().widthPixels / d > 420 ? 3 : 2;
        LinearLayout row = null;
        for (int s = 0; s < SimGame.S_NAME.length; s++) {
            if (s % cols == 0) { row = new LinearLayout(this); col.addView(row); }
            row.addView(card(s), new LinearLayout.LayoutParams(0, (int) (122 * d), 1));
        }
        if (SimGame.S_NAME.length % cols != 0) for (int k = SimGame.S_NAME.length % cols; k < cols; k++) row.addView(new View(this), new LinearLayout.LayoutParams(0, 1, 1));
        TextView back = new TextView(this); back.setText("← Zpět do aplikace"); back.setTextColor(0xFFB3E5FC); back.setTextSize(15); back.setPadding(0, (int) (16 * d), 0, (int) (8 * d));
        tap(back, new Runnable() { public void run() { finish(); } });
        col.addView(back);
        lobby = sv;
        root.addView(lobby, new FrameLayout.LayoutParams(-1, -1));
    }
    private TextView chip(String s, boolean on, Runnable r) {
        TextView t = new TextView(this); t.setText(s); t.setTextColor(on ? 0xFF1A237E : Color.WHITE); t.setTextSize(14); t.setTypeface(Typeface.DEFAULT_BOLD);
        int p = (int) (10 * d); t.setPadding(p + p / 2, p, p + p / 2, p);
        GradientDrawable g = new GradientDrawable(); g.setCornerRadius(22 * d); g.setColor(on ? 0xFFFFEB3B : 0x33FFFFFF); g.setStroke((int) (2 * d), 0x88FFFFFF); t.setBackgroundDrawable(g);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-2, -2); lp.setMargins(0, 0, (int) (8 * d), 0); t.setLayoutParams(lp);
        tap(t, r); return t;
    }
    private View card(final int s) {
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); c.setGravity(Gravity.CENTER);
        int col = S_COL[s % S_COL.length];
        GradientDrawable g = new GradientDrawable(GradientDrawable.Orientation.TOP_BOTTOM, new int[] { lighten(col), col }); g.setCornerRadius(18 * d); g.setStroke((int) (2 * d), 0x66FFFFFF);
        c.setBackgroundDrawable(g);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, -1, 1); c.setLayoutParams(lp);
        c.setPadding((int) (6 * d), (int) (6 * d), (int) (6 * d), (int) (6 * d));
        TextView ic = new TextView(this); ic.setText(SimGame.S_ICON[s]); ic.setTextSize(34); ic.setGravity(Gravity.CENTER); c.addView(ic);
        TextView nm = new TextView(this); nm.setText(SimGame.S_NAME[s]); nm.setTextSize(14); nm.setTextColor(Color.WHITE); nm.setTypeface(Typeface.DEFAULT_BOLD); nm.setGravity(Gravity.CENTER); c.addView(nm);
        String k = "s" + s + (arena ? "a" : "r"); int st = gp.getInt(k + "_stars", 0), best = gp.getInt(k + "_best", 0);
        TextView sv = new TextView(this); String stars = ""; for (int i = 0; i < 3; i++) stars += i < st ? "★" : "☆";
        sv.setText(stars + (best > 0 ? "  " + best : "") + (SimGame.party(s) ? "  👥" : "")); sv.setTextColor(0xFFFFD740); sv.setTextSize(13); sv.setGravity(Gravity.CENTER); c.addView(sv);
        FrameLayout wrap = new FrameLayout(this); int m = (int) (5 * d); wrap.setPadding(m, m, m, m);
        wrap.addView(c, new FrameLayout.LayoutParams(-1, -1));
        tap(c, new Runnable() { public void run() { vehDialog(s); } });
        return wrap;
    }
    /** Výběr stroje s obrázky (výchozí podle scénáře). */
    private void vehDialog(final int s) {
        final int[] vs = vehFor(s);
        final int[] sel = { vs[0] };
        if (s == lastScen) for (int v : vs) if (v == lastVeh) sel[0] = v;
        LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL); int pd = (int) (14 * d); box.setPadding(pd, pd, pd, 0);
        TextView ds = new TextView(this); ds.setText(SimGame.S_DESC[s]); ds.setTextSize(15); ds.setTextColor(0xFFECEFF1); box.addView(ds);
        HorizontalScrollView hs = new HorizontalScrollView(this); final LinearLayout strip = new LinearLayout(this); hs.addView(strip);
        hs.setPadding(0, (int) (12 * d), 0, (int) (4 * d)); box.addView(hs);
        final java.util.List<View> cards = new java.util.ArrayList<View>();
        for (final int v : vs) {
            LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); c.setGravity(Gravity.CENTER); c.setPadding((int) (6 * d), (int) (6 * d), (int) (6 * d), (int) (6 * d));
            ImageView iv = new ImageView(this); iv.setImageBitmap(thumb(v, (int) (78 * d))); c.addView(iv, new LinearLayout.LayoutParams((int) (78 * d), (int) (78 * d)));
            TextView t = new TextView(this); t.setText(shortName(v)); t.setTextColor(Color.WHITE); t.setTextSize(12); t.setGravity(Gravity.CENTER); c.addView(t, new LinearLayout.LayoutParams((int) (86 * d), -2));
            c.setTag(v); cards.add(c);
            tap(c, new Runnable() { public void run() { sel[0] = v; mark(cards, v); } });
            strip.addView(c);
        }
        mark(cards, sel[0]);
        box.setBackgroundColor(0xFF1A1440);
        AlertDialog dl = new AlertDialog.Builder(this).setTitle(SimGame.S_ICON[s] + " " + SimGame.S_NAME[s]).setView(box)
                .setPositiveButton("▶ Hrát", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { play(s, sel[0]); } })
                .setNegativeButton("Zpět", null).create();
        dl.show();
    }
    private void mark(java.util.List<View> cards, int v) {
        for (View c : cards) { GradientDrawable g = new GradientDrawable(); g.setCornerRadius(14 * d); boolean on = (Integer) c.getTag() == v; g.setColor(on ? 0xFF5E35B1 : 0xFF2A2260); g.setStroke((int) ((on ? 3 : 1) * d), on ? 0xFFFFEB3B : 0x55FFFFFF); c.setBackgroundDrawable(g); }
    }
    static String shortName(int v) { String s = SimGame.vehName(v); int k = s.indexOf(" ("); return k > 0 ? s.substring(0, k) : s; }
    private android.graphics.Bitmap thumb(int v, int px) {
        if (v == SimGame.V_BAGR) return SimThumbs.custom("bagr", new Model3D.Mesh[] { GameMeshes.bagr(), GameMeshes.bagrArm(5, false) }, px);
        if (v == SimGame.V_FIRE) return SimThumbs.custom("fire", new Model3D.Mesh[] { GameMeshes.fireTruck(true) }, px);
        if (v == SimGame.V_POLICE) return SimThumbs.custom("police", new Model3D.Mesh[] { Model3D.M_POLICE_A }, px);
        return SimThumbs.get(v, sim.prefs.getInt("sim.rcPlane", SimView.RC_BIXLER), sim.prefs.getInt("sim.rcHeli", SimView.RC_TREX450), px);
    }
    static int[] vehFor(int s) {
        switch (s) {
            case SimGame.S_COP: return new int[] { SimGame.V_POLICE, SimView.CAR };
            case SimGame.S_DERBY: case SimGame.S_SOCCER: case SimGame.S_TAG: return new int[] { SimView.CAR, SimGame.V_POLICE, SimGame.V_FIRE };
            case SimGame.S_ESCAPE: return new int[] { SimView.CAR, SimView.MOTO, SimView.BIKE, SimView.WALK, SimView.DRONE, SimView.HELI };
            case SimGame.S_DEFENSE: return new int[] { SimView.HELI, SimView.JET, SimView.DRONE, SimView.WALK, SimGame.V_FIRE };
            case SimGame.S_RACE: return new int[] { SimView.CAR, SimView.MOTO, SimView.BIKE, SimView.DRONE, SimView.FPV, SimView.HELI, SimView.PLANE, SimView.JET };
            case SimGame.S_COURIER: return new int[] { SimView.DRONE, SimView.CAR, SimView.MOTO, SimView.HELI, SimView.BIKE };
            case SimGame.S_STUNT: return new int[] { SimView.CAR, SimGame.V_POLICE, SimGame.V_FIRE };
            case SimGame.S_FIRE: return new int[] { SimGame.V_FIRE };
            case SimGame.S_RESCUE: return new int[] { SimView.HELI, SimView.DRONE };
            case SimGame.S_MARBLE: return new int[] { SimView.WALK, SimGame.V_BAGR, SimView.CAR, SimView.DRONE };
            default: return SimGame.GAME_VEH;
        }
    }
    private void play(int s, int v) {
        lastScen = s; lastVeh = v; overShown = false;
        if (lobby != null) { root.removeView(lobby); lobby = null; }
        hud.setVisibility(View.VISIBLE);
        sim.startScenario(s, v);
        upd();
    }

    // ---------------------------------------------------------------- pauza, konec
    private void pauseMenu() {
        boolean was = sim.gRunning; sim.gRunning = false;
        final boolean w = was;
        String[] it = sim.scen == SimGame.S_FREE ? new String[] { "▶ Pokračovat", "↻ Znovu", "🚗 Jiný stroj", "🧹 Obnovit svět (smazat stavby a díry)", "🏠 Lobby" } : new String[] { "▶ Pokračovat", "↻ Znovu", "🚗 Jiný stroj", "🏠 Lobby" };
        new AlertDialog.Builder(this).setTitle("Pauza").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int k) {
            if (k == 0) sim.gRunning = w && !sim.gOver;
            else if (k == 1) play(lastScen, lastVeh);
            else if (k == 2) vehDialog(lastScen);
            else if (k == 3 && sim.scen == SimGame.S_FREE) { sim.clearBuilt(); sim.gRunning = w; }
            else showLobby();
        } }).setOnCancelListener(new DialogInterface.OnCancelListener() { public void onCancel(DialogInterface di) { sim.gRunning = w && !sim.gOver; } }).show();
    }
    private void overDialog() {
        String stars = ""; for (int i = 0; i < 3; i++) stars += i < sim.gStars ? "★" : "☆";
        new AlertDialog.Builder(this).setTitle((sim.gWin ? "🏆 Výhra  " : "Konec  ") + stars)
                .setMessage(sim.gResult + "\n\nBody: " + sim.gScore + "   Mince: " + sim.coins)
                .setPositiveButton("↻ Znovu", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { play(lastScen, lastVeh); } })
                .setNeutralButton("🏠 Lobby", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { showLobby(); } })
                .setNegativeButton("Projet se", null).show();
    }
    @Override public void onBackPressed() { if (lobby != null) super.onBackPressed(); else pauseMenu(); }

    // ---------------------------------------------------------------- kamarádi (stejná Wi-Fi)
    private SimMulti multi() {
        if (multi == null) {
            long id = mp.getLong("mp.id", 0);
            if (id == 0) { id = new java.util.Random().nextLong(); mp.edit().putLong("mp.id", id).apply(); }
            multi = new SimMulti(id);
        }
        return multi;
    }
    private void mpDialog() {
        final SimMulti m = multi();
        LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL); int pd = (int) (16 * d); box.setPadding(pd, pd / 2, pd, 0);
        TextView info = new TextView(this); info.setText("Hrajte na stejné Wi-Fi nebo hotspotu, až 5 hráčů, se stejným kódem místnosti a stejným světem. Kdo spustí scénář první, je hostitel – ostatní spustí stejný scénář a připojí se (demolice, autofotbal, honěná, závody, útěk před policií, obrana základny)."); box.addView(info);
        final EditText nm = new EditText(this); nm.setHint("Tvoje jméno"); nm.setSingleLine(true); nm.setText(mp.getString("mp.name", android.os.Build.MODEL)); box.addView(nm);
        final EditText rm = new EditText(this); rm.setHint("Kód místnosti"); rm.setSingleLine(true); rm.setInputType(android.text.InputType.TYPE_CLASS_NUMBER); rm.setText(mp.getString("mp.room", "1234")); box.addView(rm);
        if (m.on) { StringBuilder sb = new StringBuilder("\nOnline:"); for (SimMulti.Player q : m.players(System.currentTimeMillis())) sb.append("\n• ").append(q.name).append(" – ").append(q.type < SimBase.MODE_NAME.length ? SimBase.MODE_NAME[q.type] : "?"); TextView st = new TextView(this); st.setText(sb.toString()); box.addView(st); }
        AlertDialog.Builder b = new AlertDialog.Builder(this).setTitle("👥 Hrát s kamarády").setView(box);
        b.setPositiveButton(m.on ? "Uložit" : "Připojit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            String n = nm.getText().toString().trim(), r = rm.getText().toString().trim(); if (r.isEmpty()) r = "0000";
            mp.edit().putString("mp.name", n).putString("mp.room", r).apply();
            if (m.on && !r.equals(m.room)) mpStop();
            try { android.net.wifi.WifiManager wm = (android.net.wifi.WifiManager) getApplicationContext().getSystemService(WIFI_SERVICE); if (mpLock == null) { mpLock = wm.createMulticastLock("maros-game"); mpLock.setReferenceCounted(false); } mpLock.acquire(); } catch (Throwable e) { }
            m.start(n, r); if (sim != null) sim.multi = m;
            if (lobby != null) showLobby();
        } });
        if (m.on) b.setNeutralButton("Odpojit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { mpStop(); if (lobby != null) showLobby(); } });
        b.setNegativeButton("Zavřít", null); b.show();
    }
    private void mpStop() { if (multi != null) multi.stop(); if (sim != null) sim.multi = null; try { if (mpLock != null && mpLock.isHeld()) mpLock.release(); } catch (Throwable e) { } }

    @Override protected void onResume() { super.onResume(); if (glv != null) glv.onResume(); if (audio != null) audio.start(); }
    @Override protected void onPause() { super.onPause(); if (glv != null) glv.onPause(); if (audio != null) audio.stop(); if (sim != null) { sim.actionDown = false; sim.nitroOn = false; } }
    @Override protected void onDestroy() { super.onDestroy(); h.removeCallbacksAndMessages(null); mpStop(); if (audio != null) audio.stop(); if (sim != null) sim.shutdown(); }
}
