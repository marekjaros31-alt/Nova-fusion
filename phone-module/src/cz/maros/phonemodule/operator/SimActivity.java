package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.text.InputType;
import android.widget.EditText;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.os.Bundle;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;

/**
 * Samostatny panel simulace: 3D mapa (teren, budovy, silnice, Slunce, Mesic, letadla) a vozidla – volna kamera, dron,
 * robot na podvozku, RC auto 1:10, auto, letadlo – z pohledu 3. osoby, z kokpitu nebo obihanim.
 * Vychozi misto: extra "lat"/"lon" (stred mapy operatora), jinak posledni misto mapy, jinak Praha.
 */
public class SimActivity extends Activity implements android.hardware.SensorEventListener, android.location.LocationListener {
    private SimView sim;
    private JoystickView joyL, joyR;
    private Button bUp, bDown, bAp, bAt;
    private ThrottleView lever;
    private Button bTarget;
    private View camBox;
    private String module;                   // http://ip:port vzdaleneho modulu (z Operatora), nebo null
    private RemoteApi api;
    private MjpegView pip;
    private android.hardware.SensorManager sm;
    private android.location.LocationManager lm;
    private final float[] rot = new float[9];
    private float d;

    private static boolean crashHook;
    /** Trasa z mapy operatora (extra "route"), jinak null. */
    private cz.maros.phonemodule.RoutePlan route;
    private android.widget.CheckBox cRoute;
    private Button bRouteAp;
    private SharedPreferences mp;
    private SimAudio audio;
    private boolean started;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        HeadingCal.init(this);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_FULLSCREEN | WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        mp = getSharedPreferences("operator_map", MODE_PRIVATE);
        module = getIntent().getStringExtra("module");
        try {
            String rj = getIntent().getStringExtra("route");
            if (rj != null) { route = cz.maros.phonemodule.RoutePlan.fromJson(new org.json.JSONObject(rj)); if (!route.ready()) route = null; }
        } catch (Throwable t) { route = null; }
        sm = (android.hardware.SensorManager) getSystemService(SENSOR_SERVICE);
        lm = (android.location.LocationManager) getSystemService(LOCATION_SERVICE);
        api = new RemoteApi(h);
        if (module != null) api.setBase(module);
        // pad simulace se zapise a ukaze v nastaveni pri dalsim spusteni (at se da poslat k oprave)
        if (!crashHook) { crashHook = true; final Thread.UncaughtExceptionHandler prev = Thread.getDefaultUncaughtExceptionHandler();
        Thread.setDefaultUncaughtExceptionHandler(new Thread.UncaughtExceptionHandler() {
            public void uncaughtException(Thread t, Throwable e) {
                try {
                    java.io.StringWriter sw = new java.io.StringWriter(); e.printStackTrace(new java.io.PrintWriter(sw));
                    String st = sw.toString();
                    mp.edit().putString("sim.crash", st.length() > 3000 ? st.substring(0, 3000) : st).commit();
                } catch (Throwable ignored) { }
                if (prev != null) prev.uncaughtException(t, e);
            }
        }); }
        try { String fj = b != null && b.containsKey("fplan") ? b.getString("fplan") : getIntent().getStringExtra("fplan"); if (fj != null) fplan = FlightPlan.fromJson(new org.json.JSONObject(fj)); } catch (Throwable t) { toast("Plán letu nejde přečíst"); }
        showSettings();
        if (fplan != null) {                                    // z planovace misi: rovnou do simulace se strojem z planu
            if (fplan.plane()) mp.edit().putInt("sim.rcPlane", fplan.veh).commit(); else if (fplan.veh == FlightPlan.V_TREX450 || fplan.veh == FlightPlan.V_TREX250) mp.edit().putInt("sim.rcHeli", fplan.veh).commit();
            mp.edit().putInt("sim.start", 0).putBoolean("sim.heli3d", false).commit();
            pick(fplan.plane() ? SimView.RCPLANE : fplan.ground() ? SimView.RC : fplan.veh == FlightPlan.V_RACE ? SimView.FPV : fplan.veh == FlightPlan.V_TREX450 || fplan.veh == FlightPlan.V_TREX250 ? SimView.RCHELI : SimView.DRONE); saveSettings(); startSim();
        }
    }
    @Override protected void onSaveInstanceState(Bundle o) { super.onSaveInstanceState(o); if (fplan != null) o.putString("fplan", fplan.toJson().toString()); }

    // ------------------------------------------------------------ planovac misi: let po trajektorii a uprava bodu ve 3D
    private FlightPlan fplan; private boolean fAdd, fMove, fDirty; private android.widget.TextView fInfo; private Button bFly, bFAdd, bFMove;
    private void planApply() { fDirty = true; int s = sim.planSel; sim.setPlan(fplan); sim.planSel = Math.min(s, fplan.pts.size() - 1); fLabels(); }
    private FlightPlan.P fSel() { int i = sim.planSel; if (i < 0 || i >= fplan.pts.size()) { toast("Nejdřív klepni na bod trajektorie"); return null; } return fplan.pts.get(i); }
    private void fLabels() {
        if (fInfo == null) return; int i = sim.planSel; FlightPlan.P p = i >= 0 && i < fplan.pts.size() ? fplan.pts.get(i) : null;
        fInfo.setText(p == null ? "Klepni na bod" : "Bod " + (i + 1) + (fplan.ground() ? "" : String.format(java.util.Locale.US, " · %.1f m", p.alt)));
        bFly.setText(sim.trajAp ? "⏸ Zastavit" : "▶ Letět"); bFAdd.setBackgroundColor(fAdd ? 0xCC1565C0 : 0x99101820); bFMove.setBackgroundColor(fMove ? 0xCC1565C0 : 0x99101820);
    }
    private void fAlt(double dA) { FlightPlan.P p = fSel(); if (p != null) { p.alt += dA; planApply(); } }
    private void buildPlanBar(FrameLayout root) {
        LinearLayout bar = new LinearLayout(this); bar.setBackgroundColor(0xCC0B2418);
        fInfo = new android.widget.TextView(this); fInfo.setTextColor(Color.WHITE); fInfo.setTextSize(13); fInfo.setGravity(Gravity.CENTER_VERTICAL); fInfo.setPadding((int) (8 * d), 0, (int) (8 * d), 0);
        bar.addView(fInfo, new LinearLayout.LayoutParams(-2, (int) (46 * d)));
        bFly = pbtn("▶ Letět", new Runnable() { public void run() { if (sim.trajT == null || sim.trajT.n < 2) { toast("Plán potřebuje aspoň dva body"); return; } sim.trajAp = !sim.trajAp; fLabels(); } });
        bFAdd = pbtn("+ Bod", new Runnable() { public void run() { fAdd = !fAdd; fMove = false; fLabels(); if (fAdd) toast("Klepni na zem: nový bod za vybraný, ve stejné výšce"); } });
        bFMove = pbtn("Přesunout", new Runnable() { public void run() { if (!fMove && fSel() == null) return; fMove = !fMove; fAdd = false; fLabels(); if (fMove) toast("Klepni na zem: vybraný bod se přesune nad to místo"); } });
        bar.addView(bFly);
        bar.addView(pbtn("↺ Na start", new Runnable() { public void run() { boolean on = sim.trajAp; sim.trajAp = false; sim.planToStart(); sim.trajAp = on || fplan.plane(); fLabels(); } }));
        if (!fplan.ground()) { bar.addView(pbtn("▲ 1 m", new Runnable() { public void run() { fAlt(1); } })); bar.addView(pbtn("▼ 1 m", new Runnable() { public void run() { fAlt(-1); } })); }
        bar.addView(bFMove); bar.addView(bFAdd);
        bar.addView(pbtn("Smazat", new Runnable() { public void run() { FlightPlan.P p = fSel(); if (p != null && fplan.pts.size() > 2) { fplan.pts.remove(p); planApply(); } } }));
        bar.addView(pbtn("Hotovo", new Runnable() { public void run() { planBack(); } }));
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(-2, -2, Gravity.BOTTOM | Gravity.CENTER_HORIZONTAL); lp.setMargins((int) (170 * d), 0, (int) (170 * d), (int) (8 * d)); root.addView(hscroll(bar), lp);
        ((View) bar.getParent()).setVisibility(View.VISIBLE);
        sim.planTap = new SimBase.PxTap() { public boolean px(float x, float y) { int i = sim.planAt(x, y); if (i < 0) return false; sim.planSel = i; fLabels(); sim.postInvalidate(); return true; } };
        sim.tapSink = new SimBase.TapSink() { public void tap(double e, double n, double la, double lo) {
            if (fMove && sim.planSel >= 0 && sim.planSel < fplan.pts.size()) { FlightPlan.P p = fplan.pts.get(sim.planSel); p.lat = la; p.lon = lo; fMove = false; planApply(); }
            else if (fAdd && fplan.pts.size() < 1000) { int i = sim.planSel < 0 ? fplan.pts.size() - 1 : Math.min(sim.planSel, fplan.pts.size() - 1); FlightPlan.P p = fplan.pts.get(i).copy(); p.lat = la; p.lon = lo; p.hold = 0; p.gate = false; p.hSet = false; fplan.pts.add(i + 1, p); sim.planSel = i + 1; planApply(); }
        } };
        sim.setPlan(fplan); sim.planToStart(); sim.trajAp = fplan.plane(); fLabels(); cueBar(root); final boolean auto = getIntent().getBooleanExtra("auto", false);
        h.postDelayed(new Runnable() { public void run() { if (!started || sim == null) return; if (!fplan.plane() && !sim.trajAp) sim.planToStart(); if (auto) { sim.trajAp = true; fLabels(); toast("Ukázka letí sama. Páčkou řízení převezmeš, po 3 s pokračuje."); } else toast(fplan.plane() ? "Letadlo letí po trajektorii. Páčkou ho převezmeš." : "▶ Letět spustí let po trajektorii. Páčkou řízení převezmeš."); } }, 2500);
    }
    /** Titulky lekce: "cislo bodu|text" se ukaze, kdyz stroj bodem proleti. */
    private void cueBar(FrameLayout root) {
        final String[] cue = getIntent().getStringArrayExtra("cues"); if (cue == null || cue.length == 0) return;
        final android.widget.TextView t = new android.widget.TextView(this); t.setTextColor(Color.WHITE); t.setTextSize(17); t.setTypeface(android.graphics.Typeface.DEFAULT_BOLD); t.setGravity(Gravity.CENTER); t.setBackgroundColor(0xAA0B2418); t.setPadding((int) (14 * d), (int) (5 * d), (int) (14 * d), (int) (5 * d)); t.setVisibility(View.GONE);
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(-2, -2, Gravity.TOP | Gravity.CENTER_HORIZONTAL); lp.setMargins((int) (90 * d), (int) (64 * d), (int) (90 * d), 0); root.addView(t, lp);
        h.postDelayed(new Runnable() { public void run() {
            if (!started || sim == null) return; Traj tr = sim.trajT; Traj.Guide g = sim.trajG; String s = null;
            if (tr != null && g != null && sim.trajAp && tr.ptS != null) { double best = -1; for (String q : cue) { int i = q.indexOf('|'), p = Integer.parseInt(q.substring(0, i)); if (p < tr.ptS.length && tr.ptS[p] <= g.s + 0.5 && tr.ptS[p] >= best) { best = tr.ptS[p]; s = q.substring(i + 1); } } }
            if (s == null) t.setVisibility(View.GONE); else { if (!s.equals(t.getText().toString())) t.setText(s); t.setVisibility(View.VISIBLE); } h.postDelayed(this, 250);
        } }, 1500);
    }
    private void planBack() { if (fDirty) setResult(RESULT_OK, new android.content.Intent().putExtra("fplan", fplan.toJson().toString())); finish(); }
    @Override public void onBackPressed() { if (fplan != null && started) planBack(); else super.onBackPressed(); }

    // ------------------------------------------------------------ panel nastaveni pred spustenim

    private android.widget.RadioGroup radios(LinearLayout parent, String title, String[] items, int sel) {
        android.widget.TextView t = new android.widget.TextView(this);
        t.setText(title); t.setTextColor(0xFF4FC3F7); t.setTextSize(15); t.setPadding(0, (int) (12 * d), 0, (int) (2 * d));
        parent.addView(t);
        android.widget.RadioGroup g = new android.widget.RadioGroup(this);
        for (int i = 0; i < items.length; i++) {
            android.widget.RadioButton r = new android.widget.RadioButton(this);
            r.setText(items[i]); r.setId(1000 + i); r.setTextColor(Color.WHITE);
            g.addView(r);
        }
        g.check(1000 + Math.max(0, Math.min(items.length - 1, sel)));
        parent.addView(g);
        return g;
    }

    private android.widget.CheckBox check(LinearLayout parent, String text, boolean on) {
        android.widget.CheckBox c = new android.widget.CheckBox(this);
        c.setText(text); c.setChecked(on); c.setTextColor(Color.WHITE);
        parent.addView(c);
        return c;
    }

    // ---- chytry vyber: co telefon umi a co je k dispozici
    private boolean hasGps, hasRot, online;
    private int recDetail;
    private int selMode;
    private int placePickIdx = -1;
    private LinearLayout optCol;
    private android.widget.RadioGroup gView, gStart, gPlace, gTarget, gDet;
    private android.widget.CheckBox cA, cR, cB, cT, cJ, cS, cTL, cTS, cGL;
    private GlTerrain glv;
    private android.widget.SeekBar vol;
    private final java.util.List<Button> modeBtns = new java.util.ArrayList<Button>();

    private void detect() {
        try { hasGps = lm.isProviderEnabled(android.location.LocationManager.GPS_PROVIDER); } catch (Throwable t) { hasGps = false; }
        hasRot = sm.getDefaultSensor(android.hardware.Sensor.TYPE_ROTATION_VECTOR) != null;
        try {
            android.net.NetworkInfo ni = ((android.net.ConnectivityManager) getSystemService(CONNECTIVITY_SERVICE)).getActiveNetworkInfo();
            online = ni != null && ni.isConnected();
        } catch (Throwable t) { online = true; }
        int cores = Runtime.getRuntime().availableProcessors();
        long memMb = Runtime.getRuntime().maxMemory() / (1024 * 1024);
        int sdk = android.os.Build.VERSION.SDK_INT;
        recDetail = cores >= 8 && memMb >= 256 && sdk >= 26 ? 2 : cores >= 4 && memMb >= 128 && sdk >= 19 ? 1 : 0;
    }

    /** Proc rezim nejde (null = jde). */
    private String unavailable(int m) {
        if (m == SimView.MODCAM && module == null) return "spusť simulaci z Operátora (chybí adresa modulu)";
        if (m == SimView.OPCAM && !hasGps) return "zapni GPS";
        if (m == SimView.OPCAM && !hasRot) return "telefon nemá senzor orientace";
        if ((m == SimView.SPOT || m == SimView.CHASE || m == SimView.AIRVIEW) && !online) return "letadla potřebují internet (ADS-B)";
        return null;
    }

    private static final String[] MODE_INFO = {
            "Let nad mapou bez vozidla – prohlídka terénu, budov a okolí.",
            "Kvadrokoptéra (typ DJI Mavic), ovládání jako dron v režimu 2.",
            "Robot MAROS 4×4, pomalá jízda, otáčení na místě.",
            "RC auto 1:10, rychlé (do ~65 km/h), dostane smyk.",
            "Sportovní liftback (~600 k, 0–100 km/h za ~3,6 s, až ~305 km/h), automat, postaví se na nejbližší silnici.",
            "Cessna 172 – startuje za letu směrem k nejbližšímu skutečnému letadlu; páka výkonu, autopilot.",
            "Stojíš 10 m nad zemí a díváš se na skutečné letadlo z radaru.",
            "Kamera letí za skutečným letadlem podle jeho trajektorie.",
            "Kamera nad a za skutečným letadlem, pohled přes letadlo na modul nebo operátora.",
            "Kamera jde s tímto telefonem: GPS + natočení (rozšířená realita).",
            "Pohled kamery vzdáleného modulu podle jeho GPS a senzorů, se skutečným obrazem v rohu.",
            "Procházka po mapě – postava jde krokem (až 7 km/h), otáčí se, vejde i do modelu domu; pohled zezadu nebo z očí.",
            "Jízdní kolo s cyklistou – šlape podle rychlosti (do ~32 km/h), v zatáčkách se naklání.",
            "Motorka s jezdcem v helmě – do ~200 km/h, naklání se v zatáčkách, zvuk motoru.",
            "Stíhačka typu F-22 – startuje za letu 600 m (nebo na zemi), až ~1150 km/h; 4 rakety a 2 bomby (jen efekt výbuchu), doplní se po přistání a zastavení.",
            "Bitevní vrtulník (vlastní model) – kolektiv a pedály vlevo, cyklika vpravo, do ~280 km/h; 38 neřízených raket a kanón 500 ran (jen efekt), doplní se po přistání a zastavení rotoru.",
            "RC letadlo ve skutečné velikosti, operátor s mobilem stojí za ním: Bixler 2 (cvičný motorizovaný kluzák, tlačná vrtule, start z ruky), Toro 300 (české EPP samokřídlo, silný brushless – visí na vrtuli, kolmé stoupání, plná akrobacie, bez směrovky, start z ruky) nebo F4U Corsair (warbird s podvozkem – vzlet z dráhy). Výkruty, přemety i let na zádech.",
            "RC vrtulník Align T-Rex 450 (rotor 71 cm) nebo T-Rex 250 (46 cm), operátor stojí za ním. Řízení se stabilizací (úhel páčkou, vyrovná se) nebo 3D (rate, kolektiv ± – let na zádech, přemety).",
            "FPV dron 5\" na freestyle (stejná fyzika jako v 3D památkách): akro bez vyrovnání, tah 5× hmotnost, rate 200–670 °/s, kamera skloněná 25° nahoru. Režim 2: levá páčka plyn (drží polohu, začíná dole) + bočení, pravá klopení a klonění. Náraz nad 7 m/s = havárie." };

    private android.widget.TextView label(LinearLayout parent, String text, int color, float size) {
        android.widget.TextView t = new android.widget.TextView(this);
        t.setText(text); t.setTextColor(color); t.setTextSize(size); t.setPadding(0, (int) (8 * d), 0, (int) (2 * d));
        parent.addView(t);
        return t;
    }

    private void showSettings() {
        detect();
        selMode = Math.max(0, Math.min(SimView.MODE_NAME.length - 1, mp.getInt("sim.mode", SimView.DRONE)));
        if (route != null) {                                   // trasa z mapy: vozidlo podle druhu trasy
            selMode = route.mode == cz.maros.phonemodule.RoutePlan.AIR ? (route.cruise > 30 ? SimView.PLANE : SimView.DRONE)
                    : "car".equals(route.profile) ? SimView.CAR : "bike".equals(route.profile) ? SimView.BIKE : SimView.WALK;
        }
        if (unavailable(selMode) != null) selMode = SimView.DRONE;
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.HORIZONTAL);
        root.setBackgroundColor(0xFF0E141A);
        int pad = (int) (10 * d);
        // vlevo: rezimy (dlazdice s dostupnosti)
        android.widget.ScrollView ls = new android.widget.ScrollView(this);
        LinearLayout left = new LinearLayout(this);
        left.setOrientation(LinearLayout.VERTICAL);
        left.setPadding(pad, pad, pad / 2, pad);
        ls.addView(left);
        label(left, "Simulace 3D", Color.WHITE, 20);
        String crash = mp.getString("sim.crash", null);
        cSafe = null;
        if (crash != null) {
            String first = crash.split("\n")[0]; for (String ln : crash.split("\n")) if (ln.contains("cz.maros")) { first = first + "\n" + ln.trim(); break; }
            android.widget.TextView ct = label(left, "Minulé spuštění spadlo – klepnutím zkopíruješ chybu (pošli mi ji):\n" + first, 0xFFFFAB91, 12);
            cSafe = new android.widget.CheckBox(this); cSafe.setText("Bezpečný start – bez vložených modelů, mračen a domů"); cSafe.setTextColor(0xFFFFAB91); cSafe.setChecked(true); left.addView(cSafe);
            final String crashText = crash;
            ct.setOnClickListener(new View.OnClickListener() { public void onClick(View v) {
                ((android.text.ClipboardManager) getSystemService(CLIPBOARD_SERVICE)).setText(crashText);
                android.widget.Toast.makeText(SimActivity.this, "Zkopírováno do schránky", android.widget.Toast.LENGTH_SHORT).show();
            } });
        }
        placesInfo(left);
        label(left, (online ? "Online" : "Offline – jen uložené mapy, bez letadel") + (module != null ? " · modul připojen" : " · bez modulu") + (hasGps ? " · GPS" : ""), 0xFF90A4AE, 12);
        modeBtns.clear();
        for (int mi = 0; mi < SimView.MENU.length; mi++) {
            int m = SimView.MENU[mi];
            if (mi == 0) label(left, "Vozidla", 0xFF4FC3F7, 14);
            if (m == SimView.SPOT) label(left, "Kamery a skutečný provoz", 0xFF4FC3F7, 14);
            final int mm = m;
            String why = unavailable(m);
            Button b = btn(SimView.MODE_NAME[m] + (why != null ? "\n(" + why + ")" : ""), new Runnable() { public void run() { pick(mm); } });
            b.setGravity(Gravity.LEFT | Gravity.CENTER_VERTICAL);
            b.setTextSize(why != null ? 12 : 14);
            b.setEnabled(why == null);
            b.setLayoutParams(new LinearLayout.LayoutParams(-1, -2));
            b.setPadding(pad, pad / 2, pad, pad / 2);
            left.addView(b);
            modeBtns.add(b);
        }
        // vpravo: volby jen pro vybrany rezim + spusteni
        LinearLayout right = new LinearLayout(this);
        right.setOrientation(LinearLayout.VERTICAL);
        android.widget.ScrollView rs = new android.widget.ScrollView(this);
        optCol = new LinearLayout(this);
        optCol.setOrientation(LinearLayout.VERTICAL);
        optCol.setPadding(pad / 2, pad, pad, pad);
        rs.addView(optCol);
        right.addView(rs, new LinearLayout.LayoutParams(-1, 0, 1));
        LinearLayout row = new LinearLayout(this);
        row.setPadding(pad / 2, 0, pad, pad);
        Button go = btn("▶ Spustit simulaci", new Runnable() { public void run() { saveSettings(); startSim(); } });
        go.setBackgroundColor(0xCC2E7D32);
        row.addView(go, new LinearLayout.LayoutParams(0, (int) (50 * d), 3));
        row.addView(btn("Zpět", new Runnable() { public void run() { finish(); } }), new LinearLayout.LayoutParams(0, (int) (50 * d), 1));
        right.addView(row);
        root.addView(ls, new LinearLayout.LayoutParams(0, -1, 4));
        root.addView(right, new LinearLayout.LayoutParams(0, -1, 6));
        setContentView(root);
        pick(selMode);
    }

    /** Vybrany rezim: zvyraznit a ukazat jen jeho volby s chytrymi vychozimi hodnotami. */
    private void pick(int m) {
        selMode = m;
        for (int i = 0; i < modeBtns.size(); i++) modeBtns.get(i).setBackgroundColor(SimView.MENU[i] == m ? 0xCC1565C0 : 0x99101820);
        optCol.removeAllViews();
        boolean veh = !SimView.camMode(m) && m != SimView.FREE, planes = m == SimView.SPOT || m == SimView.CHASE || m == SimView.AIRVIEW;
        label(optCol, SimView.MODE_NAME[m], Color.WHITE, 18);
        label(optCol, MODE_INFO[m], 0xFFB0BEC5, 13);
        gView = gStart = gPlace = gTarget = null;
        cRoute = null;
        if (route != null && veh) {
            label(optCol, "Trasa z mapy: " + route.summary(), 0xFFB388FF, 14);
            cRoute = check(optCol, "Autopilot po trase – vozidlo jede / letí samo od startu trasy (páčky ho přeruší, po 3 s pokračuje)", mp.getBoolean("sim.routeAp", true));
        }
        if (veh) gView = radios(optCol, "Pohled", SimView.VIEW_NAME, mp.getInt("sim.view", 0));
        if (m == SimView.PLANE) gStart = radios(optCol, "Start", new String[] { "Za letu 300 m směrem k nejbližšímu letadlu (doporučeno)", "Na zemi – vzlet" }, mp.getInt("sim.start", 0) == 2 ? 1 : 0);
        if (m == SimView.JET) gStart = radios(optCol, "Start", new String[] { "Za letu 600 m, 800 km/h (doporučeno)", "Na zemi – vzlet (rozjezd ~270 km/h)" }, mp.getInt("sim.start", 0) == 2 ? 1 : 0);
        if (m == SimView.DRONE) gStart = radios(optCol, "Start", new String[] { "Na zemi", "Ve vzduchu (30 m)" }, mp.getInt("sim.start", 0) == 1 ? 1 : 0);
        gRc = gHeli = null;
        if (m == SimView.RCPLANE) {
            gRc = radios(optCol, "Model", new String[] { "Bixler 2 – rozpětí 1,5 m, tlačná vrtule, klidný, start z ruky", "Toro 300 – české samokřídlo 0,92 m, silný brushless (tah > váha), 3D akrobacie, start z ruky",
                    "F4U Corsair – warbird 1,1 m, podvozek, vzlet z dráhy" }, Math.max(0, Math.min(2, mp.getInt("sim.rcPlane", SimView.RC_BIXLER) - 1)));
            gStart = radios(optCol, "Start", new String[] { "Na zemi u operátora (z ruky / z dráhy)", "Za letu 40 m nad operátorem" }, mp.getInt("sim.start", 0) == 1 ? 1 : 0);
        }
        if (m == SimView.RCHELI) {
            gRc = radios(optCol, "Model", new String[] { "Align T-Rex 450 – rotor 71 cm, 0,75 kg", "Align T-Rex 250 – rotor 46 cm, 0,37 kg, velmi hbitý" }, mp.getInt("sim.rcHeli", SimView.RC_TREX450) == SimView.RC_TREX250 ? 1 : 0);
            gHeli = radios(optCol, "Řízení", new String[] { "Stabilizace – úhel páčkou, sám se vyrovná, kolektiv = stoupání", "3D – rychlosti otáčení, kolektiv ± (let na zádech, přemety)" }, mp.getBoolean("sim.heli3d", false) ? 1 : 0);
        }
        if (m == SimView.CAR || m == SimView.RC) label(optCol, "Postaví se na nejbližší silnici (do 600 m), auto do pravého pruhu.", 0xFF90A4AE, 12);
        if (veh || m == SimView.FREE || m == SimView.SPOT) {
            boolean hasMap = !Double.isNaN(getIntent().getDoubleExtra("lat", Double.NaN));
            java.util.List<String> pl = new java.util.ArrayList<String>();
            pl.add(hasMap ? "Střed mapy operátora" : "Poslední místo mapy");
            if (hasGps) pl.add("Moje poloha (GPS telefonu)");
            pl.add("Bod zájmu / bod na mapě / adresa – vybrat po spuštění");
            placePickIdx = pl.size() - 1;
            gPlace = radios(optCol, "Místo", pl.toArray(new String[0]), Math.min(pl.size() - 1, mp.getBoolean("sim.placePick", false) ? placePickIdx : mp.getInt("sim.place", 0)));
        }
        if (m == SimView.AIRVIEW) gTarget = radios(optCol, "Dívat se na", module != null ? new String[] { "Modul", "Operátor (tento telefon)" } : new String[] { "Operátor (tento telefon)" },
                module != null ? mp.getInt("sim.target", 0) : 0);
        label(optCol, "Vrstvy", 0xFF4FC3F7, 14);
        cA = check(optCol, "Letecká mapa (jinak OSM)", mp.getBoolean("sim.aerial", true));
        cR = check(optCol, "Silnice a názvy ulic", mp.getBoolean("sim.roads", true));
        cB = check(optCol, "3D budovy" + (veh ? " (i srážky)" : ""), mp.getBoolean("sim.bld", true));
        cT = check(optCol, "Výškový terén", mp.getBoolean("sim.terrain", true));
        cJ = check(optCol, planes ? "Skutečný letecký provoz (nutný pro tento režim)" : "Skutečný letecký provoz (ADS-B)", planes || mp.getBoolean("sim.air", m == SimView.PLANE));
        if (planes) cJ.setEnabled(false);
        if (!online) { cJ.setChecked(false); cJ.setEnabled(false); }
        cTL = check(optCol, "Veřejná doprava IDS JMK – živé polohy", online && mp.getBoolean("transit", true));
        if (!online) cTL.setEnabled(false);
        cTS = check(optCol, "Simulované tramvaje, vlaky a autobusy (po kolejích a silnicích, přednost na trase)", mp.getBoolean("sim.transitSynth", true));
        String[] dn = { "Úsporný (20 snímků/s)", "Střední (30 snímků/s)", "Vysoký (60 snímků/s)" };
        gDet = radios(optCol, "Detail a výkon", new String[] { "Automaticky – pro tento telefon " + dn[recDetail].toLowerCase(java.util.Locale.ROOT), dn[0], dn[1], dn[2] }, mp.getInt("sim.detail", -1) + 1);
        cGL = check(optCol, "Vykreslování 3D přes OpenGL (beta) – terén, silnice, budovy, domy i vozidla na grafickém čipu; při chybě se samo vrátí", mp.getBoolean("sim.gl", true));
        if (!GlTerrain.supported(this)) { cGL.setChecked(false); cGL.setEnabled(false); }
        label(optCol, "Zvuk", 0xFF4FC3F7, 14);
        cS = check(optCol, "Zvuk vozidel a letadel (podle výkonu, rychlosti a vzdálenosti)", mp.getBoolean("sim.sound", true));
        vol = new android.widget.SeekBar(this);
        vol.setMax(100); vol.setProgress(mp.getInt("sim.vol", 80));
        optCol.addView(vol);
    }

    private android.widget.RadioGroup gRc, gHeli;
    private int sel(android.widget.RadioGroup g, int def) { return g == null ? def : Math.max(0, g.getCheckedRadioButtonId() - 1000); }

    private void saveSettings() {
        int m = selMode;
        int start = 0;
        if (m == SimView.PLANE || m == SimView.JET) start = sel(gStart, 0) == 1 ? 2 : 0;
        if (m == SimView.DRONE || m == SimView.RCPLANE) start = sel(gStart, 0) == 1 ? 1 : 0;
        if (m == SimView.RCPLANE && gRc != null) mp.edit().putInt("sim.rcPlane", sel(gRc, 0) + 1).commit();
        if (m == SimView.RCHELI && gRc != null) mp.edit().putInt("sim.rcHeli", sel(gRc, 0) == 1 ? SimView.RC_TREX250 : SimView.RC_TREX450).commit();
        if (gHeli != null) mp.edit().putBoolean("sim.heli3d", sel(gHeli, 0) == 1).commit();
        int target = gTarget == null ? mp.getInt("sim.target", 0) : module != null ? sel(gTarget, 0) : 1;
        mp.edit().putInt("sim.mode", m).putInt("sim.view", sel(gView, mp.getInt("sim.view", 0))).putInt("sim.start", start)
                .putInt("sim.place", sel(gPlace, 0) == placePickIdx ? 0 : sel(gPlace, 0)).putBoolean("sim.placePick", gPlace != null && sel(gPlace, 0) == placePickIdx).putInt("sim.target", target).putInt("sim.detail", sel(gDet, 0) - 1)
                .putBoolean("sim.aerial", cA.isChecked()).putBoolean("sim.roads", cR.isChecked()).putBoolean("sim.bld", cB.isChecked())
                .putBoolean("sim.terrain", cT.isChecked()).putBoolean("sim.air", cJ.isChecked() || SimView.camMode(m) && m <= SimView.AIRVIEW)
                .putBoolean("transit", cTL.isChecked()).putBoolean("sim.transitSynth", cTS.isChecked())
                .putBoolean("sim.sound", cS.isChecked()).putBoolean("sim.gl", cGL.isChecked()).putInt("sim.vol", vol.getProgress()).remove("sim.crash").commit();
        if (cRoute != null) mp.edit().putBoolean("sim.routeAp", cRoute.isChecked()).commit();
    }

    // ------------------------------------------------------------ spusteni simulace

    private android.widget.CheckBox cSafe;
    /** Co je vložené v simulaci (domy z Nemovitostí, mračna, modely) – a úklid jedním klepnutím, když to zatěžuje telefon. */
    private void placesInfo(LinearLayout left) {
        final Props st = PropertyActivity.store(this);
        int nd = 0, np = 0; for (Props.Prop q : st.all()) { nd++; if (q.placed()) np++; }
        int nc = 0; try { nc = new org.json.JSONArray(mp.getString("sim.clouds", "[]")).length(); } catch (Exception e) { }
        if (nd == 0 && nc == 0) return;
        android.widget.TextView t = label(left, String.format(java.util.Locale.US, "V simulaci: %d domů z Nemovitostí (%d v mapě, všechny v paměti), %d vložených mračen / modelů – klepni pro úklid", nd, np, nc), 0xFF90A4AE, 12);
        t.setOnClickListener(new View.OnClickListener() { public void onClick(View v) {
            String[] it = { "Odebrat všechna vložená mračna a modely ze simulace", "Odebrat všechny domy z mapy a simulace (v Nemovitostech zůstanou)", "Smazat všechny domy z Nemovitostí (uvolní paměť)" };
            new AlertDialog.Builder(SimActivity.this).setTitle("Úklid simulace").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, final int w) {
                new AlertDialog.Builder(SimActivity.this).setMessage(it_q(w)).setPositiveButton("Ano", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                    if (w == 0) {
                        try { org.json.JSONArray a = new org.json.JSONArray(mp.getString("sim.clouds", "[]")); for (int i = 0; i < a.length(); i++) PhoneSync.markGone(SyncActivity.prefs(SimActivity.this), "p:" + a.getJSONObject(i).optString("path")); } catch (Exception e) { }
                        mp.edit().putString("sim.clouds", "[]").commit();
                    } else for (Props.Prop q : st.all()) { if (w == 1) { if (q.placed()) { q.lat = Double.NaN; q.lon = Double.NaN; st.save(q); } } else st.remove(q); }
                    if (w == 2) synchronized (PropertyActivity.class) { PropertyActivity.store = null; }
                    toast("Hotovo"); showSettings();
                } }).setNegativeButton("Ne", null).show();
            } }).show();
        } });
    }
    private static String it_q(int w) { return w == 0 ? "Odebrat ze simulace všechna vložená mračna a modely? Soubory zůstanou." : w == 1 ? "Odebrat všechny domy z mapy a simulace?" : "Smazat všechny domy z Nemovitostí? Nejde vrátit (soubory modelů ve složkách zůstanou)."; }

    private void startSim() {
        double lat = getIntent().getDoubleExtra("lat", Double.NaN), lon = getIntent().getDoubleExtra("lon", Double.NaN);
        if (fplan == null && mp.getInt("sim.place", 0) == 1) {
            android.location.Location l = null;
            try { l = lm.getLastKnownLocation(android.location.LocationManager.GPS_PROVIDER); } catch (Throwable ignored) { }
            try { if (l == null) l = lm.getLastKnownLocation(android.location.LocationManager.NETWORK_PROVIDER); } catch (Throwable ignored) { }
            if (l != null) { lat = l.getLatitude(); lon = l.getLongitude(); }
            else android.widget.Toast.makeText(this, "Poloha telefonu zatím není – start ve středu mapy", android.widget.Toast.LENGTH_LONG).show();
        }
        if (Double.isNaN(lat) && mp.contains("lat")) { lat = mp.getFloat("lat", 0); lon = mp.getFloat("lon", 0); }
        if (Double.isNaN(lat)) { lat = 50.0755; lon = 14.4378; }
        boolean veh = !SimView.camMode(selMode) && selMode != SimView.FREE;
        boolean rAp = route != null && veh && cRoute != null && cRoute.isChecked();
        if (rAp) { lat = route.gLat[0]; lon = route.gLon[0]; }

        final boolean demoMap = fplan != null && fplan.world != 0; if (demoMap) { lat = DemoWorld.LAT; lon = DemoWorld.LON; }
        FrameLayout root = new FrameLayout(this);
        sim = new SimView(this, lat, lon);
        if (cSafe != null && cSafe.isChecked()) { sim.safe = true; sim.cloudPlaces.clear(); sim.detail = 0; }
        int det = mp.getInt("sim.detail", -1);
        sim.detail = det < 0 ? recDetail : det;
        if (sim.safe) sim.detail = 0;
        int stt = mp.getInt("sim.start", 0);
        if (stt == 2) sim.groundStart = true;
        if (stt != 0 || sim.mode == SimView.PLANE || sim.mode == SimView.JET) sim.reset(stt == 1);
        if (route != null) sim.setRoute(route, rAp);
        audio = new SimAudio();
        audio.enabled = mp.getBoolean("sim.sound", true) && !getIntent().getBooleanExtra("mute", false);   // z modulu bez zvuku
        audio.volume = mp.getInt("sim.vol", 80) / 100f;
        sim.audio = audio;
        if (mp.getBoolean("sim.gl", true) && GlTerrain.supported(this)) {
            try { glv = new GlTerrain(this); root.addView(glv, new FrameLayout.LayoutParams(-1, -1)); sim.gl = glv; }
            catch (Throwable t) { glv = null; }
        }
        root.addView(sim, new FrameLayout.LayoutParams(-1, -1));
        if (demoMap) sim.demoInit(fplan.world, fplan.ground());

        int js = (int) (150 * d);
        joyL = new JoystickView(this); joyR = new JoystickView(this);
        FrameLayout.LayoutParams l1 = new FrameLayout.LayoutParams(js, js, Gravity.BOTTOM | Gravity.LEFT); l1.setMargins((int) (12 * d), 0, 0, (int) (12 * d));
        FrameLayout.LayoutParams l2 = new FrameLayout.LayoutParams(js, js, Gravity.BOTTOM | Gravity.RIGHT); l2.setMargins(0, 0, (int) (12 * d), (int) (12 * d));
        root.addView(joyL, l1); root.addView(joyR, l2);
        sim.joyL = joyL; sim.joyR = joyR; if (resumed) sim.rcIn.open();

        // menu vpravo nahore: sbalene do jednoho tlacitka, at neprekryva pravou packu; po volbe se zase sbali
        final LinearLayout topBox = new LinearLayout(this);
        topBox.setOrientation(LinearLayout.VERTICAL);
        final LinearLayout top = new LinearLayout(this);
        top.setOrientation(LinearLayout.VERTICAL);
        final android.widget.ScrollView menuScroll = new android.widget.ScrollView(this);
        menuScroll.addView(top);
        menuScroll.setVisibility(View.GONE);
        topBox.addView(btn("☰ Menu", new Runnable() { public void run() { menuScroll.setVisibility(menuScroll.getVisibility() == View.VISIBLE ? View.GONE : View.VISIBLE); menuLayout(); } }));
        bModeTop = btn("Režim", new Runnable() { public void run() { menuScroll.setVisibility(View.GONE); menuLayout(); modeDialog(); } });   // režim na obrazovce, s náhledy strojů
        topBox.addView(bModeTop);
        bRealSw = btn("Robot: VIRTUÁLNÍ", new Runnable() { public void run() { toggleReal(); } });   // přepínač virtuální / reálný robot (v menu)
        int menuMaxH = (int) (getResources().getDisplayMetrics().heightPixels * 0.6);   // menu scrolluje, ať nepřeteče přes ovládání
        topBox.addView(menuScroll, new LinearLayout.LayoutParams(-1, menuMaxH));
        menuBox = menuScroll;
        sim.hudFull = mp.getBoolean("sim.hudFull", false);
        bData = btn(sim.hudFull ? "Data ✓" : "Data ✗", new Runnable() { public void run() {
            sim.hudFull = !sim.hudFull; mp.edit().putBoolean("sim.hudFull", sim.hudFull).commit();
            bData.setText(sim.hudFull ? "Data ✓" : "Data ✗");
        } });
        top.addView(bRealSw);
        top.addView(bData);
        top.addView(btn("Místo", new Runnable() { public void run() { placeDialog(false, moveHere); } }));
        top.addView(btn("Mise", new Runnable() { public void run() { missionWizard(); } }));
        bDrone = btn("Dron BARO", new Runnable() { public void run() {
            String[] it = { "ACRO – rychlosti otáčení, bez vyrovnání (přemety), plyn přímo", "LEVEL – náklon páčkou, samo se vyrovná, plyn přímo",
                "BARO – drží výšku, páčka plynu = stoupání", "GPS HOLD – páčky = rychlost, puštěné = drží místo", "RTH – návrat na místo vzletu (20 m) a přistání" };
            new AlertDialog.Builder(SimActivity.this).setTitle("Letový režim dronu").setSingleChoiceItems(it, sim.droneMode, new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                sim.setDroneMode(w); bDrone.setText("Dron " + SimView.DRONE_MODE[sim.droneMode]); di.dismiss();
            } }).show();
        } });
        top.addView(bDrone);
        bHand = btn("Z ruky", new Runnable() { public void run() { sim.handLaunch(Double.NaN); } });
        bHeli = btn("Heli: stab.", new Runnable() { public void run() {
            sim.heli3D = !sim.heli3D; mp.edit().putBoolean("sim.heli3d", sim.heli3D).commit();
            toast(sim.heli3D ? "3D: rychlosti otáčení, kolektiv ± (dolů = let na zádech)" : "Stabilizace: sám se vyrovná, kolektiv = stoupání"); } });
        bFig = btn("Řídit operátora", new Runnable() { public void run() {
            sim.figCtl = !sim.figCtl; sim.figRun = false;
            toast(sim.figCtl ? "Řídíš operátora: levá páčka chůze (nahoru naplno = běh), pravá do stran otáčení, Skok · prostředek drží povely nula · cílem náletu je teď operátor"
                    : "Řídíš prostředek – cílem náletu je on"); } });
        bJump = btn("Skok", new Runnable() { public void run() { sim.figJump(); } });
        bRun = btn("Běh", new Runnable() { public void run() { sim.figRun = !sim.figRun; } });
        bSprint = btn("🏃 Sprint", new Runnable() { public void run() { sim.walkSprint = !sim.walkSprint; bSprint.setBackgroundColor(sim.walkSprint ? 0xCC2E7D32 : 0x99101820); } });
        bRifle = btn("Puška", new Runnable() { public void run() { sim.figFire(0); } });
        bJav = btn("Javelin", new Runnable() { public void run() { sim.figFire(1); } });
        bPvo = btn("PVO", new Runnable() { public void run() { sim.figFire(2); } });
        top.addView(bHand); top.addView(bHeli); top.addView(bFig);
        actBox = new LinearLayout(this); actBox.setOrientation(LinearLayout.VERTICAL);   // akce chodce a zbraně: vlastní sloupec nad pravou páčkou, ne v menu
        actBox.addView(bJump); actBox.addView(bRun); actBox.addView(bSprint); actBox.addView(bRifle); actBox.addView(bJav); actBox.addView(bPvo);
        final android.widget.Button bCam = btn("Kamera", new Runnable() { public void run() {   // klepnutí = další kamera (jako V v GTA), podržení = výběr
            if (SimView.camMode(sim.mode) || sim.mode == SimView.FREE) { cameraDialog(); return; }
            sim.view = sim.nextView(); sim.viewChanged(); sim.savePrefs();
            android.widget.Toast.makeText(SimActivity.this, "Kamera: " + SimView.VIEW_NAME[sim.view] + (sim.view == 0 || sim.view == 3 ? "\nTah = obíhání i nahoru (za jízdy se vrátí za tebe), dva prsty = vzdálenost" : ""), android.widget.Toast.LENGTH_SHORT).show();
        } });
        bCam.setOnLongClickListener(new View.OnLongClickListener() { public boolean onLongClick(View v) { cameraDialog(); return true; } });
        top.addView(bCam);
        top.addView(btn("Reset", new Runnable() { public void run() { resetDialog(); } }));
        top.addView(btn("Vrstvy", new Runnable() { public void run() { layers(); } }));
        bPlayers = btn("Hráči", new Runnable() { public void run() { playersDialog(); } });
        top.addView(bPlayers);
        bSound = btn(audio.enabled ? "Zvuk ✓" : "Zvuk ✗", new Runnable() { public void run() {
            audio.enabled = !audio.enabled; mp.edit().putBoolean("sim.sound", audio.enabled).commit();
            bSound.setText(audio.enabled ? "Zvuk ✓" : "Zvuk ✗");
        } });
        top.addView(bSound);
        raidPrefs();
        bRaid = btn("Nálet", new Runnable() { public void run() {
            String rh = sim.raid ? null : sim.remoteGame(SimMulti.G_RAID);
            String[] it = { sim.raidGuest ? "Odpojit se od náletu" : sim.raid && !sim.train ? "Ukončit útok" : rh != null ? "Připojit se k náletu hráče " + rh : "Spustit útok", "Nastavení útoku…", sim.train ? "Ukončit cvičný režim" : "Cvičný režim – tutoriál (cíle krouží, neútočí)" };
            new AlertDialog.Builder(SimActivity.this).setTitle("Cvičný útok").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                if (w == 1) { raidSettings(); return; }
                if (w == 2) { sim.setTrain(!sim.train); bRaid.setBackgroundColor(sim.train ? 0xCC0277BD : 0x99101820); return; }
                sim.setRaid(!(sim.raid && !sim.train));
                bRaid.setBackgroundColor(sim.raid || sim.raidGuest ? 0xCCC62828 : 0x99101820);
            } }).show();
        } });
        top.addView(bRaid);
        sim.chaseCars = mp.getInt("chase.cars", 3); sim.chaseHeli = mp.getBoolean("chase.heli", true);
        bChase = btn("Honička", new Runnable() { public void run() {
            String ch = sim.chase ? null : sim.remoteGame(SimMulti.G_CHASE);
            String[] it = { sim.chaseGuest ? "Odpojit se od honičky" : sim.chase ? "Ukončit honičku" : ch != null ? "Připojit se k honičce hráče " + ch : "Spustit honičku", "Počet policejních aut: " + sim.chaseCars + "…", "Vrtulník s reflektorem: " + (sim.chaseHeli ? "ano" : "ne") };
            new AlertDialog.Builder(SimActivity.this).setTitle("Honička s policií").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                if (w == 1) {
                    final String[] n = { "1", "2", "3", "4", "5", "6" };
                    new AlertDialog.Builder(SimActivity.this).setTitle("Policejních aut").setSingleChoiceItems(n, sim.chaseCars - 1, new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int k) {
                        sim.chaseCars = k + 1; mp.edit().putInt("chase.cars", k + 1).commit(); d2.dismiss(); if (sim.chase) sim.setChase(true);
                    } }).show();
                    return;
                }
                if (w == 2) { sim.chaseHeli = !sim.chaseHeli; mp.edit().putBoolean("chase.heli", sim.chaseHeli).commit(); if (sim.chase) sim.setChase(true); return; }
                sim.setChase(!sim.chase);
                bChase.setBackgroundColor(sim.chase ? 0xCC1565C0 : 0x99101820);
            } }).show();
        } });
        top.addView(bChase);
        bModel = btn("Vložit model", new Runnable() { public void run() { pickModel(); } });
        top.addView(bModel);
        top.addView(btn("Spawnpointy", new Runnable() { public void run() { spawnDialog(); } }));
        top.addView(btn("Plánovač tras", new Runnable() { public void run() { planDialog(); } }));
        top.addView(btn("Synchronizace", new Runnable() { public void run() { startActivity(new android.content.Intent(SimActivity.this, SyncActivity.class)); } }));
        top.addView(btn("Obrana", new Runnable() { public void run() { defenseDialog(); } }));
        if (route != null) {
            bRouteAp = btn("Trasa AP", new Runnable() { public void run() { sim.toggleRouteAp(); bRouteAp.setBackgroundColor(sim.routeAp ? 0xCC6A1B9A : 0x99101820); } });
            bRouteAp.setBackgroundColor(rAp ? 0xCC6A1B9A : 0x99101820);
            top.addView(bRouteAp);
        }
        top.addView(btn("Laser body", new Runnable() { public void run() { placementStart(); } }));
        top.addView(btn("Zpět", new Runnable() { public void run() { finish(); } }));
        FrameLayout.LayoutParams tl = new FrameLayout.LayoutParams((int) (96 * d), -2, Gravity.TOP | Gravity.RIGHT);
        tl.setMargins(0, (int) (8 * d), (int) (8 * d), 0);
        root.addView(topBox, tl);
        buildPlaceBar(root);
        placeFromIntent();
        buildAlignBar(root);
        buildSyncBar(root);
        buildVrBar(root);
        buildClickBar(root);
        buildReplayBar(root);
        if (fplan != null) buildPlanBar(root);
        doorUiInit();

        LinearLayout ud = new LinearLayout(this);
        ud.setOrientation(LinearLayout.VERTICAL);
        bUp = holdBtn("▲ Nahoru", true); bDown = holdBtn("▼ Dolů", false);
        ud.addView(bUp); ud.addView(bDown);
        FrameLayout.LayoutParams ul = new FrameLayout.LayoutParams((int) (96 * d), -2, Gravity.BOTTOM | Gravity.RIGHT);
        ul.setMargins(0, 0, js + (int) (20 * d), (int) (20 * d));
        root.addView(ud, ul);

        // letadlo: paka vykonu vlevo nad levou packou, AP a A/T
        lever = new ThrottleView(this, sim);
        FrameLayout.LayoutParams ll = new FrameLayout.LayoutParams((int) (56 * d), (int) (170 * d), Gravity.BOTTOM | Gravity.LEFT);
        ll.setMargins(js + (int) (22 * d), 0, 0, (int) (12 * d));
        root.addView(lever, ll);
        LinearLayout ap = new LinearLayout(this);
        ap.setOrientation(LinearLayout.VERTICAL);
        bAp = btn("AP", new Runnable() { public void run() { sim.toggleAp(); colors(); } });
        bAt = btn("A/T", new Runnable() { public void run() { sim.toggleAt(); colors(); } });
        ap.addView(bAp); ap.addView(bAt);
        FrameLayout.LayoutParams al = new FrameLayout.LayoutParams((int) (64 * d), -2, Gravity.BOTTOM | Gravity.LEFT);
        al.setMargins(js + (int) (86 * d), 0, 0, (int) (12 * d));
        root.addView(ap, al);
        // stihacka: vyzbroj vpravo nad pravou packou
        weapons = new LinearLayout(this);
        weapons.setOrientation(LinearLayout.VERTICAL);
        bMsl = btn("Raketa", new Runnable() { public void run() { sim.fireMissile(); arms(); } });
        bBomb = btn("Bomba", new Runnable() { public void run() { sim.dropBomb(); arms(); } });
        bGuided = btn("Naváděná", new Runnable() { public void run() { sim.fireGuided(); arms(); } });
        bMsl.setBackgroundColor(0xCCB71C1C); bBomb.setBackgroundColor(0xCC5D4037); bGuided.setBackgroundColor(0xCCF57F17);
        weapons.addView(bGuided); weapons.addView(bMsl); weapons.addView(bBomb);
        FrameLayout.LayoutParams wl = new FrameLayout.LayoutParams((int) (104 * d), -2, Gravity.BOTTOM | Gravity.RIGHT);
        wl.setMargins(0, 0, (int) (124 * d), js + (int) (24 * d));                 // vedle sloupce akcí operátora (nepřekrývají se)
        root.addView(weapons, wl);
        FrameLayout.LayoutParams al2 = new FrameLayout.LayoutParams((int) (104 * d), -2, Gravity.BOTTOM | Gravity.RIGHT);
        al2.setMargins(0, 0, (int) (14 * d), js + (int) (24 * d));
        root.addView(actBox, al2);
        LinearLayout cm = new LinearLayout(this);
        cm.setOrientation(LinearLayout.VERTICAL);
        bTarget = btn("Cíl", new Runnable() { public void run() { sim.target = 1 - sim.target; sim.savePrefs(); help(); } });
        cm.addView(btn("Další letadlo", new Runnable() { public void run() {
            String s2 = sim.nextPlane();
            android.widget.Toast.makeText(SimActivity.this, s2 != null ? s2 : "Zatím žádná letadla (ADS-B se načítá)", android.widget.Toast.LENGTH_SHORT).show();
        } }));
        cm.addView(btn("Letadlo…", new Runnable() { public void run() { planeDialog(); } }));
        cm.addView(bTarget);
        camBox = cm;
        FrameLayout.LayoutParams cl = new FrameLayout.LayoutParams((int) (120 * d), -2, Gravity.BOTTOM | Gravity.LEFT);
        cl.setMargins((int) (12 * d), 0, 0, (int) (12 * d));
        root.addView(cm, cl);
        // skutecny obraz modulu v rohu (pri pohledu kamery modulu) – pro porovnani se simulaci
        pip = new MjpegView(this);
        FrameLayout.LayoutParams pl = new FrameLayout.LayoutParams((int) (200 * d), (int) (150 * d), Gravity.TOP | Gravity.LEFT);
        pl.setMargins((int) (8 * d), (int) (110 * d), 0, 0);
        root.addView(pip, pl);
        pip.setVisibility(View.GONE);
        setContentView(root);
        started = true;
        if (fplan == null && mp.getBoolean("sim.placePick", false)) h.postDelayed(new Runnable() { public void run() { placeDialog(false, moveHere); } }, 600);
        tick.run();
        help();
        audio.start();
    }

    private Button bSound, bMsl, bBomb, bGuided, bRaid, bChase, bData;
    private View menuBox;
    private LinearLayout weapons, actBox;
    /** Otevřené menu (vpravo nahoře) by se překrývalo se zbraněmi a akcemi nad pravou páčkou: ty se zatím schovají. */
    private void menuLayout() {
        boolean open = menuBox != null && menuBox.getVisibility() == View.VISIBLE;
        if (actBox != null) actBox.setVisibility(open ? View.GONE : View.VISIBLE);
        if (weapons != null) weapons.setVisibility(!open && (sim.mode == SimView.JET || sim.mode == SimView.HELI) && sim.rcK >= 0.99 ? View.VISIBLE : View.GONE);
    }
    private Button bDrone, bHand, bHeli, bFig, bJump, bRun, bRifle, bJav, bPvo, bSprint;

    /** Popisky tlacitek vyzbroje (pocty). */
    private void arms() {
        if (bMsl == null || sim == null) return;
        boolean heli = sim.mode == SimView.HELI;
        bMsl.setText((heli ? "Rakety ×" : "Raketa ×") + sim.missiles());
        bBomb.setText((heli ? "Kanón ×" : "Bomba ×") + sim.bombs());
        if (bGuided != null) bGuided.setText("Naváděná ×" + sim.guidedLeft());
    }

    // ---- Level 1: ruční křížový laser figury ----
    // ---- vkládání 3D modelu volnou kamerou (z Nemovitostí nebo souboru) ----
    private Button bModel;
    private LinearLayout modelBar;
    private void pickModel() {
        final Props st = PropertyActivity.store(this);
        if (!st.loaded) { toast("Modely se ještě načítají…"); return; }
        final java.util.List<Props.Prop> ps = st.all();
        final java.util.ArrayList<java.io.File> fs = new java.util.ArrayList<java.io.File>(), sp = new java.util.ArrayList<java.io.File>();
        for (java.io.File r : ModelsActivity.roots()) ModelsActivity.collectFiles(r, fs, 0);
        java.util.Iterator<java.io.File> itf = fs.iterator();
        while (itf.hasNext()) { java.io.File f = itf.next(); String nm = f.getName().toLowerCase(java.util.Locale.ROOT); if (!ModelsActivity.meshFile(nm)) { itf.remove(); if (nm.endsWith(".ply")) sp.add(f); } }
        final java.util.List<java.io.File> cl = CloudsActivity.listClouds();
        for (java.io.File f : sp) if (!cl.contains(f)) cl.add(f);                   // splaty (PLY) jako barevné body
        final java.util.List<CloudPlace0> placed = new java.util.ArrayList<CloudPlace0>();
        for (SimBase.CloudPlace c : sim.cloudPlaces) placed.add(new CloudPlace0(c));
        int nIt = ps.size() + fs.size() * 2 + cl.size() + placed.size() + 2;
        String[] it = new String[nIt]; int k = 0;
        it[k++] = "🏁 MAROS FPV park – závodní trať 12 bran, bando, power loop, dive věž (vestavěná)";
        for (Props.Prop p : ps) it[k++] = "🏠 " + p.name + (p.placed() ? "  (přesunout sem)" : "");
        for (java.io.File f : fs) it[k++] = "📦 " + ModelsActivity.niceName(f) + "  (model / dům)";
        for (java.io.File f : fs) it[k++] = "🗺 " + ModelsActivity.niceName(f) + "  (jako mapa – jezdit po něm, létat uvnitř)";
        for (java.io.File f : cl) it[k++] = "☁ " + f.getName() + "  (" + PointCloud.headerInfo(f) + ")";
        for (CloudPlace0 c : placed) it[k++] = "✎ " + c.c.name + "  (vložené mračno – upravit polohu)";
        it[k] = "Správce modelů s náhledy…";
        final int nP = ps.size(), nF = fs.size(), nC = cl.size();
        new AlertDialog.Builder(this).setTitle("Vložit model nebo mračno tam, kam se díváš").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            if (w == 0) {
                if (sim.mode != SimView.FREE) { sim.setMode(SimView.FREE); help(); }
                sim.addCloud("builtin:park", "MAROS FPV park"); showModelBar(true);
                toast("FPV park vložen – posuň / otoč ho tlačítky, pak Vstoupit… → FPV dron a leť branami (čas kola)"); return;
            }
            w--;
            if (w < nP) { placeProp(ps.get(w)); return; }
            w -= nP; if (w < nF) { placeFile(fs.get(w).getAbsolutePath(), ModelsActivity.niceName(fs.get(w))); return; }
            w -= nF;
            if (w < nF) {
                if (sim.mode != SimView.FREE) { sim.setMode(SimView.FREE); help(); }
                sim.addCloud("mesh:" + fs.get(w).getAbsolutePath(), ModelsActivity.niceName(fs.get(w))); showModelBar(true);
                toast("Model jako mapa – posuň / zvětši ho, pak Vstoupit… (autem, dronem, pěšky)"); return;
            }
            w -= nF;
            if (w < nC) {
                java.io.File f = cl.get(w);
                if (sim.mode != SimView.FREE) { sim.setMode(SimView.FREE); help(); }
                sim.addCloud(f.getAbsolutePath(), f.getName().replaceFirst("\\.[^.]+$", "")); showModelBar(true); return;
            }
            w -= nC;
            if (w < placed.size()) { sim.placingCloud = placed.get(w).c; sim.placing = null; if (sim.mode != SimView.FREE) { sim.setMode(SimView.FREE); help(); } showModelBar(true); return; }
            startActivity(new android.content.Intent(SimActivity.this, ModelsActivity.class));
        } }).show();
    }
    /** Správce míst: vložené modely, mračna a krajiny + uložené spawnpointy – teleport dovnitř / vedle, skrýt, upravit, smazat. */
    private void spawnDialog() {
        final java.util.List<SimBase.CloudPlace> cs = new java.util.ArrayList<SimBase.CloudPlace>(sim.cloudPlaces);
        final java.util.List<SimBase.Spawn> sp = new java.util.ArrayList<SimBase.Spawn>(sim.spawns);
        String[] it = new String[cs.size() + sp.size() + 1];
        int k = 0;
        it[k++] = "＋ Uložit spawnpoint tady (poloha, výška, směr, " + SimView.MODE_NAME[sim.mode == SimView.FREE ? SimView.CAR : sim.mode] + ")";
        for (SimBase.CloudPlace c : cs) {
            double[] o = sim.en(c.lat, c.lon); double dd = Math.hypot(o[0] - sim.e, o[1] - sim.n);
            String ic = c.isPark() ? "🏁" : c.isMesh() ? (SimBase.landscape(c.vox) ? "🏞" : "🗺") : "☁";
            it[k++] = ic + " " + c.name + (c.hidden ? "  (skryté)" : "") + (!Double.isNaN(c.spX) ? "  · má spawn uvnitř" : "") + String.format(java.util.Locale.US, "  · %s", dd < 1000 ? Math.round(dd) + " m" : String.format(java.util.Locale.US, "%.1f km", dd / 1000));
        }
        for (SimBase.Spawn s3 : sp) it[k++] = "📍 " + s3.name + "  (" + SimView.MODE_NAME[s3.mode] + ")";
        new AlertDialog.Builder(this).setTitle("Spawnpointy – modely, mračna, místa").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d0, int w) {
            if (w == 0) {
                final android.widget.EditText et = new android.widget.EditText(SimActivity.this); et.setText("Místo " + (sim.spawns.size() + 1));
                new AlertDialog.Builder(SimActivity.this).setTitle("Název spawnpointu").setView(cz.maros.phonemodule.compat.Look.pad(et)).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d1, int w1) {
                    sim.spawnHere(et.getText().toString().trim().length() > 0 ? et.getText().toString().trim() : "Místo"); toast("Spawnpoint uložen"); } }).setNegativeButton("Zrušit", null).show();
                return;
            }
            w--;
            if (w < cs.size()) { placeMenu(cs.get(w)); return; }
            spawnMenu(sp.get(w - cs.size()));
        } }).show();
    }
    static final int[] ENTER_MODES = { SimView.CAR, SimView.WALK, SimView.DRONE, SimView.FPV, SimView.RC, SimView.ROBOT, SimView.BIKE, SimView.MOTO };
    static final String[] ENTER_NAMES = { "Autem", "Pěšky", "Dron s kamerou", "FPV dron", "RC auto", "Robot (SLAM, lidar)", "Kolo", "Motorka" };
    private void placeMenu(final SimBase.CloudPlace c) {
        boolean land = SimBase.landscape(c.vox);
        final String[] it = { "Teleport dovnitř…" + (!Double.isNaN(c.spX) ? " (na spawnpoint)" : ""), "Teleport vedle – " + (land ? "a najet do krajiny" : "a vejít / vjet") + "…", "Nastavit spawn uvnitř sem (kde teď jsem)",
                c.hidden ? "Zobrazit" : "Skrýt (nekreslí se, nenaráží se)", "Sladit výšku s terénem (najet do něj bez schodu)", "Upravit polohu a velikost", "Odebrat ze simulace" };
        new AlertDialog.Builder(this).setTitle(c.name).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d0, int w) {
            if (w == 0 || w == 1) {
                if (c.st == null && !c.isPark()) { toast("Ještě se připravuje…"); return; }
                final boolean in = w == 0;
                new AlertDialog.Builder(SimActivity.this).setTitle(in ? "Dovnitř „" + c.name + "“" : "Vedle „" + c.name + "“").setItems(cz.maros.phonemodule.compat.Look.items(ENTER_NAMES), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d1, int w1) {
                    if (c.hidden) { c.hidden = false; sim.saveCloudPlaces(); }
                    if (in) sim.enterCloud(c, ENTER_MODES[w1]); else sim.besideCloud(c, ENTER_MODES[w1]);
                    showModelBar(false); help(); } }).show();
            } else if (w == 2) { sim.setCloudSpawn(c); toast("Spawn uvnitř „" + c.name + "“ uložen – Teleport dovnitř tě sem vrátí"); }
            else if (w == 3) { c.hidden = !c.hidden; sim.saveCloudPlaces(); sim.invalidate(); toast(c.hidden ? "Skryto" : "Zobrazeno"); }
            else if (w == 4) { sim.fitLand(c); sim.saveCloudPlaces(); sim.invalidate(); }
            else if (w == 5) { sim.placingCloud = c; sim.placing = null; if (sim.mode != SimView.FREE) { sim.setMode(SimView.FREE); help(); } showModelBar(true); }
            else { PhoneSync.markGone(SyncActivity.prefs(SimActivity.this), "p:" + c.path); sim.cloudPlaces.remove(c); if (c.st != null) c.st.release(); if (sim.placingCloud == c) sim.placingCloud = null; sim.saveCloudPlaces(); toast("Odebráno ze simulace"); }
        } }).show();
    }
    private void spawnMenu(final SimBase.Spawn s3) {
        String[] it = new String[ENTER_NAMES.length + 2];
        it[0] = "Teleport (" + SimView.MODE_NAME[s3.mode] + ")";
        for (int i = 0; i < ENTER_NAMES.length; i++) it[i + 1] = "Teleport – " + ENTER_NAMES[i];
        it[it.length - 1] = "Smazat";
        new AlertDialog.Builder(this).setTitle(s3.name).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d0, int w) {
            if (w == 0) sim.goSpawn(s3, s3.mode);
            else if (w <= ENTER_NAMES.length) sim.goSpawn(s3, ENTER_MODES[w - 1]);
            else { PhoneSync.markGone(SyncActivity.prefs(SimActivity.this), "s:" + s3.name + "@" + Math.round(s3.lat * 1e5) + "," + Math.round(s3.lon * 1e5)); sim.spawns.remove(s3); sim.saveSpawns(); toast("Smazáno"); return; }
            showModelBar(false); help();
        } }).show();
    }
    static final class CloudPlace0 { final SimBase.CloudPlace c; CloudPlace0(SimBase.CloudPlace c) { this.c = c; } }
    private static int it_len(java.util.List<?> a, java.util.List<?> b) { return a.size() + b.size(); }
    private void placeProp(Props.Prop p) {
        if (p.model == null) { toast("Model se ještě načítá"); return; }
        if (sim.mode != SimView.FREE) { sim.setMode(SimView.FREE); help(); }
        sim.placeAtCamera(p); showModelBar(true);
    }
    private void placeFile(final String path, final String name) {
        toast("Načítám model " + name + "…");
        new Thread(new Runnable() { public void run() {
            String err = null; Props.Prop made = null;
            try {
                java.io.File f = new java.io.File(path);
                long mx = Runtime.getRuntime().maxMemory();
                if (f.length() > mx / 3) throw new Exception(String.format(java.util.Locale.US, "soubor má %.0f MB, telefon na něj nemá paměť (max asi %.0f MB)", f.length() / 1048576.0, mx / 3 / 1048576.0));
                byte[] data = new byte[(int) f.length()];
                java.io.FileInputStream in = new java.io.FileInputStream(f); try { int o = 0, r; while (o < data.length && (r = in.read(data, o, data.length - o)) > 0) o += r; } finally { in.close(); }
                PropModel m = PropModel.load(f.getName(), data, PropertyActivity.TEX, 0, true); data = null;
                if (m.tris() > 150000) m = m.simplify(150000);                     // fotogrammetrie mívá miliony trojúhelníků – do simulace stačí 150 tisíc
                made = PropertyActivity.store(SimActivity.this).add(name, f.getName(), m);
            } catch (Throwable t) { err = t.getMessage() != null ? t.getMessage() : t.toString(); }
            final String e2 = err; final Props.Prop p2 = made;
            runOnUiThread(new Runnable() { public void run() { if (e2 != null) toast("Model nejde načíst: " + e2); else placeProp(p2); } });
        } }).start();
    }
    private void showModelBar(boolean on) {
        if (modelBar == null) {
            modelBar = new LinearLayout(this); modelBar.setOrientation(LinearLayout.HORIZONTAL); modelBar.setBackgroundColor(0xCC0B1220);
            modelBar.addView(pbtn("Sem (kam koukám)", new Runnable() { public void run() { if (sim.placingCloud != null) sim.cloudHere(); else if (sim.placing != null) sim.placeAtCamera(sim.placing); } }));
            modelBar.addView(pbtn("⟲ 15°", new Runnable() { public void run() { sim.nudgePlacing(-15, 0, 0, 0); } }));
            modelBar.addView(pbtn("⟳ 15°", new Runnable() { public void run() { sim.nudgePlacing(15, 0, 0, 0); } }));
            modelBar.addView(pbtn("⟳ 1°", new Runnable() { public void run() { sim.nudgePlacing(1, 0, 0, 0); } }));
            modelBar.addView(pbtn("Dál 1 m", new Runnable() { public void run() { sim.nudgePlacing(0, 1, 0, 0); } }));
            modelBar.addView(pbtn("Blíž 1 m", new Runnable() { public void run() { sim.nudgePlacing(0, -1, 0, 0); } }));
            modelBar.addView(pbtn("◀ 1 m", new Runnable() { public void run() { sim.nudgePlacing(0, 0, -1, 0); } }));
            modelBar.addView(pbtn("▶ 1 m", new Runnable() { public void run() { sim.nudgePlacing(0, 0, 1, 0); } }));
            modelBar.addView(pbtn("Výš 0,5", new Runnable() { public void run() { sim.nudgePlacing(0, 0, 0, 0.5); } }));
            modelBar.addView(pbtn("Níž 0,5", new Runnable() { public void run() { sim.nudgePlacing(0, 0, 0, -0.5); } }));
            modelBar.addView(pbtn("Větší ×1,25", new Runnable() { public void run() { scalePlacing(1.25); } }));
            modelBar.addView(pbtn("Menší", new Runnable() { public void run() { scalePlacing(0.8); } }));
            modelBar.addView(pbtn("×10", new Runnable() { public void run() { scalePlacing(10); } }));
            modelBar.addView(pbtn("Vstoupit…", new Runnable() { public void run() { enterDialog(); } }));
            modelBar.addView(pbtn("Odebrat", new Runnable() { public void run() {
                if (sim.placingCloud != null) { sim.removePlacingCloud(); showModelBar(false); toast("Mračno odebráno ze simulace"); return; }
                final Props.Prop p = sim.placing; if (p == null) return;
                p.lat = Double.NaN; p.lon = Double.NaN; PropertyActivity.store(SimActivity.this).save(p); sim.placing = null; showModelBar(false); toast("Model odebrán z mapy (zůstává v Nemovitostech)"); } }));
            modelBar.addView(pbtn("Hotovo", new Runnable() { public void run() { boolean cl = sim.placingCloud != null; sim.placing = null; sim.placingCloud = null; showModelBar(false); toast(cl ? "Mračno uloženo – zůstane v simulaci" : "Model uložen – je v mapě i v simulaci"); } }));
            FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(-1, -2, Gravity.TOP | Gravity.CENTER_HORIZONTAL);
            lp.setMargins((int) (8 * d), (int) (6 * d), (int) (170 * d), 0);
            ((FrameLayout) sim.getParent()).addView(hscroll(modelBar), lp);
        }
        ((View) modelBar.getParent()).setVisibility(on ? View.VISIBLE : View.GONE);
    }
    private void scalePlacing(double f) {
        SimBase.CloudPlace c = sim.placingCloud;
        if (c == null) { toast("Měřítko jde měnit u mračen bodů (modely domů mají skutečnou velikost)"); return; }
        c.scale = Math.max(0.01, Math.min(500, c.scale * f)); sim.saveCloudPlaces(); sim.invalidate();
        toast(String.format(java.util.Locale.US, "Měřítko ×%.2f%s", c.scale, c.rawH > 0 ? String.format(java.util.Locale.US, " · výška %.1f m", c.rawH * c.scale) : ""));
    }
    /** Vstoupit do vloženého mračna (sken budovy, památky) a spustit v něm simulaci. */
    private void enterDialog() {
        final SimBase.CloudPlace c = sim.placingCloud;
        if (c == null) { toast("Vstoupit jde do vloženého mračna (☁)"); return; }
        if (c.st == null) { toast("Ještě se připravuje…"); return; }
        final int[] modes = { SimView.CAR, SimView.WALK, SimView.DRONE, SimView.FPV, SimView.RC, SimView.ROBOT, SimView.BIKE, SimView.MOTO };
        String[] it = { "Autem", "Pěšky (chůze)", "Dron s kamerou", "FPV dron", "RC auto", "Robot (SLAM, lidar)", "Kolo", "Motorka" };
        new AlertDialog.Builder(this).setTitle("Vstoupit do „" + c.name + "“ – podlahy a zdi jsou z bodů").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            sim.enterCloud(c, modes[w]); showModelBar(false); help();
        } }).show();
    }
    private void placeFromIntent() {
        final String pc = getIntent().getStringExtra("placeCloud");
        if (pc != null) {
            getIntent().removeExtra("placeCloud");
            sim.postDelayed(new Runnable() { public void run() { if (sim.mode != SimView.FREE) { sim.setMode(SimView.FREE); help(); } sim.addCloud(pc, new java.io.File(pc).getName().replaceFirst("\\.[^.]+$", "")); showModelBar(true); toast("Posuň / zvětši, pak Vstoupit… – autem, dronem, pěšky"); } }, 800);
            return;
        }
        final String pid = getIntent().getStringExtra("placeProp"), pf = getIntent().getStringExtra("placeFile");
        if (pid == null && pf == null) return;
        final Props st = PropertyActivity.store(this);
        sim.postDelayed(new Runnable() { public void run() {
            if (!st.loaded) { sim.postDelayed(this, 300); return; }
            if (pid != null) { Props.Prop p = st.get(pid); if (p != null) placeProp(p); }
            else placeFile(pf, getIntent().getStringExtra("placeName") != null ? getIntent().getStringExtra("placeName") : new java.io.File(pf).getName());
            getIntent().removeExtra("placeProp"); getIntent().removeExtra("placeFile");
        } }, 600);
    }

    private LinearLayout placeBar;
    private Button pType, pVeh, pSide, pWall, pMeasure, pTri, pLidar;
    private LinearLayout alignBar;
    private Button aStep;
    private double aStepM = 0.05, aStepDeg = 0.5;

    private void buildPlaceBar(FrameLayout root) {
        placeBar = new LinearLayout(this);
        placeBar.setOrientation(LinearLayout.HORIZONTAL);
        placeBar.setBackgroundColor(0xCC0B1220);
        placeBar.setVisibility(View.GONE);
        pType = pbtn("RTK base", new Runnable() { public void run() { sim.placeType = (sim.placeType + 1) % MissionPoints.TYPE.length; } });
        pVeh = pbtn("Robot", new Runnable() { public void run() { sim.placeVehicle = (sim.placeVehicle + 1) % SimView.VEH_NAME.length; } });
        placeBar.addView(pType); placeBar.addView(pVeh);
        pTri = pbtn("Stativ", new Runnable() { public void run() { floatDialog("Výška stativu RTK base [m] (0 = na zemi)", sim.tripodH, new FSet() { public void set(double v) { sim.tripodH = clampD(v, 0, 5); updatePlaceLabels(); } }); } });
        placeBar.addView(pTri);
        placeBar.addView(pbtn("Velikost", new Runnable() { public void run() { sizeDialog(); } }));
        placeBar.addView(pbtn("Výška", new Runnable() { public void run() { floatDialog("Výška laseru nad podlahou [m]", sim.laserH, new FSet() { public void set(double v) { sim.laserH = clampD(v, 0.05, 3); } }); } }));
        pSide = pbtn("Vlevo", new Runnable() { public void run() { sim.laserSide = sim.laserSide >= 1 ? -1 : sim.laserSide + 1; } });
        placeBar.addView(pSide);
        placeBar.addView(pbtn("⟲", new Runnable() { public void run() { sim.laserRot = (sim.laserRot + 345) % 360; } }));
        placeBar.addView(pbtn("⟳", new Runnable() { public void run() { sim.laserRot = (sim.laserRot + 15) % 360; } }));
        pWall = pbtn("Stěny", new Runnable() { public void run() { sim.wallLine = !sim.wallLine; } });
        placeBar.addView(pWall);
        placeBar.addView(pbtn("Body", new Runnable() { public void run() { pointsDialog(); } }));
        placeBar.addView(pbtn("Synchronizace", new Runnable() { public void run() { syncStart(); } }));
        pLidar = pbtn("Lidar ✗", new Runnable() { public void run() {
            if (module == null) { toast("Modul není připojen – spusť simulaci z Operátora"); return; }
            sim.lidarShow = !sim.lidarShow; sim.loadGeo(); } });
        placeBar.addView(pLidar);
        placeBar.addView(pbtn("Zpět", new Runnable() { public void run() {
            MissionPoints mp = sim.points(); MissionPoints.P last = mp.get(mp.size() - 1);
            if (last != null) { mp.remove(last); toast("P" + last.id + " smazán"); } } }));
        placeBar.addView(pbtn("Konec", new Runnable() { public void run() { sim.placeActive = false; placeBar.setVisibility(View.GONE); pMeasure.setVisibility(View.GONE); } }));
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(-1, -2, Gravity.TOP | Gravity.CENTER_HORIZONTAL);
        lp.setMargins((int) (8 * d), (int) (6 * d), (int) (8 * d), 0);
        root.addView(hscroll(placeBar), lp);
        pMeasure = new cz.maros.phonemodule.compat.Btn(this); pMeasure.setText("ULOŽIT\nBOD"); pMeasure.setTextColor(Color.BLACK); pMeasure.setTextSize(16);
        pMeasure.setBackgroundColor(0xDD00E676); pMeasure.setVisibility(View.GONE);
        pMeasure.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { toast(sim.commitLaserPoint()); } });
        FrameLayout.LayoutParams mlp = new FrameLayout.LayoutParams((int) (110 * d), (int) (90 * d), Gravity.RIGHT | Gravity.CENTER_VERTICAL);
        mlp.setMargins(0, 0, (int) (16 * d), 0);
        root.addView(pMeasure, mlp);
    }
    private Button pbtn(String s, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(s); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(0x99101820);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); updatePlaceLabels(); sim.postInvalidate(); } });
        b.setMinWidth((int) (64 * d)); b.setPadding((int) (8 * d), 0, (int) (8 * d), 0);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-2, (int) (46 * d)); lp.setMargins((int) (2 * d), 0, (int) (2 * d), 0); b.setLayoutParams(lp); return b;
    }
    private void updatePlaceLabels() {
        if (pType != null) pType.setText(MissionPoints.TYPE[sim.placeType]);
        if (pSide != null) pSide.setText(sim.laserSide < 0 ? "Vlevo" : sim.laserSide > 0 ? "Vpravo" : "Na ose");
        if (pWall != null) pWall.setText(sim.wallLine ? "Stěny ✓" : "Stěny ✗");
        if (pVeh != null) { pVeh.setText(SimView.VEH_NAME[sim.placeVehicle]); pVeh.setVisibility(sim.placeType == 4 ? View.VISIBLE : View.GONE); }
        if (pLidar != null) pLidar.setText(sim.lidarShow ? "Lidar ✓" : "Lidar ✗");
        if (pTri != null) { pTri.setText(String.format(java.util.Locale.US, "Stativ %.2f", sim.tripodH)); pTri.setVisibility(sim.placeType == 1 ? View.VISIBLE : View.GONE); }
    }

    // ---- SLAM sync: robot stojí na bodu synchronizace/startu, živý sken se srovná se simulací
    private void alignPick() {
        final java.util.List<MissionPoints.P> all = sim.points().all(), l = new java.util.ArrayList<MissionPoints.P>();
        for (MissionPoints.P p : all) if (p.type == 3 || p.type == 4) l.add(p);
        if (l.isEmpty()) { toast("Nejdřív ulož bod Synchronizace nebo Start mise"); return; }
        if (module == null) { toast("Modul není připojen – spusť simulaci z Operátora"); return; }
        String[] it = new String[l.size()];
        for (int i = 0; i < it.length; i++) it[i] = label(l.get(i));
        new AlertDialog.Builder(this).setTitle("Na kterém bodu robot stojí?").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            MissionPoints.P p = l.get(w);
            if (!p.hasHdg()) toast("Bod nemá směr – počítám 0°");
            sim.alignStart(p); placeBar.setVisibility(View.GONE); pMeasure.setVisibility(View.GONE); alignBar.setVisibility(View.VISIBLE); updateAlignLabels();
            toast("Postav robota na P" + p.id + " směrem podle bodu. Sken (růžově) srovnej se stěnami a dej Potvrdit.");
        } }).show();
    }
    private Button abtn(String s, final Runnable r) { Button b = pbtn(s, r); return b; }
    private void buildAlignBar(FrameLayout root) {
        alignBar = new LinearLayout(this); alignBar.setOrientation(LinearLayout.HORIZONTAL); alignBar.setBackgroundColor(0xCC1A0B16); alignBar.setVisibility(View.GONE);
        alignBar.addView(abtn("▲ vpřed", new Runnable() { public void run() { sim.alignNudge(aStepM, 0); } }));
        alignBar.addView(abtn("▼ vzad", new Runnable() { public void run() { sim.alignNudge(-aStepM, 0); } }));
        alignBar.addView(abtn("◄ vlevo", new Runnable() { public void run() { sim.alignNudge(0, -aStepM); } }));
        alignBar.addView(abtn("► vpravo", new Runnable() { public void run() { sim.alignNudge(0, aStepM); } }));
        alignBar.addView(abtn("⟲", new Runnable() { public void run() { sim.alignRot -= aStepDeg; } }));
        alignBar.addView(abtn("⟳", new Runnable() { public void run() { sim.alignRot += aStepDeg; } }));
        aStep = abtn("5 cm", new Runnable() { public void run() {
            if (aStepM > 0.15) { aStepM = 0.01; aStepDeg = 0.1; } else if (aStepM > 0.03) { aStepM = 0.20; aStepDeg = 2; } else { aStepM = 0.05; aStepDeg = 0.5; } updateAlignLabels(); } });
        alignBar.addView(aStep);
        alignBar.addView(abtn("Znovu kotvit", new Runnable() { public void run() { sim.alignReanchor(); toast("Kotva = aktuální poloha SLAM (robot na bodu)"); } }));
        alignBar.addView(abtn("Potvrdit", new Runnable() { public void run() { alignConfirm(); } }));
        alignBar.addView(abtn("Zrušit", new Runnable() { public void run() { alignClose(); } }));
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(-1, -2, Gravity.TOP | Gravity.CENTER_HORIZONTAL);
        lp.setMargins((int) (8 * d), (int) (6 * d), (int) (8 * d), 0);
        root.addView(hscroll(alignBar), lp);
    }
    /** Lišta ve vodorovném posuvu; viditelnost řídí vnitřní lišta (posuv ji kopíruje). */
    private View hscroll(final LinearLayout bar) {
        final android.widget.HorizontalScrollView sv = new android.widget.HorizontalScrollView(this) {
            @Override protected void onMeasure(int w, int h) { setVisibility(bar.getVisibility()); super.onMeasure(w, h); }
        };
        sv.setHorizontalScrollBarEnabled(false); sv.addView(bar);
        bar.getViewTreeObserver().addOnGlobalLayoutListener(new android.view.ViewTreeObserver.OnGlobalLayoutListener() { public void onGlobalLayout() { if (sv.getVisibility() != bar.getVisibility()) sv.setVisibility(bar.getVisibility()); } });
        return sv;
    }
    private void updateAlignLabels() { if (aStep != null) aStep.setText(aStepM < 0.03 ? "1 cm/0,1°" : aStepM > 0.15 ? "20 cm/2°" : "5 cm/0,5°"); }
    private void alignClose() { sim.alignStop(); alignBar.setVisibility(View.GONE); if (sync != null && sync.active) { syncBar.setVisibility(View.VISIBLE); return; } if (sim.placeActive) { placeBar.setVisibility(View.VISIBLE); pMeasure.setVisibility(View.VISIBLE); } }
    private void alignConfirm() {
        String g = sim.geoJson();
        if (g == null) { toast("Zatím žádná data SLAM z modulu"); return; }
        api.postJson("/api/slam/geo", g, new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
            if (o == null) { toast("Odeslání do modulu selhalo: " + err); return; }
            getSharedPreferences("maros", 0).edit().putString("slamGeo", sim.geoJson()).commit();
            toast("SLAM srovnán s mapou a uložen v modulu"); sim.loadGeo(); alignClose();
        } });
    }
    private boolean slamPolling;
    private void pollSlam() {
        if (sim == null || !(sim.alignActive || sim.lidarShow) || sim.followReal || module == null || slamPolling) return;
        slamPolling = true;
        api.get("/api/slam", new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
            slamPolling = false;
            if (o == null || sim == null) return;
            org.json.JSONObject pz = o.optJSONObject("pose"); if (pz == null) return;
            org.json.JSONArray sc = o.optJSONArray("scan"); int n = sc == null ? 0 : sc.length();
            float[] pts = new float[n * 2]; int k = 0;
            for (int i = 0; i < n; i++) { org.json.JSONArray q = sc.optJSONArray(i); if (q == null) continue; pts[k++] = (float) q.optDouble(0); pts[k++] = (float) q.optDouble(1); }
            sim.feedSlam(pz.optDouble("x"), pz.optDouble("y"), pz.optDouble("th"), pts, k);
        } });
    }
    /** Rozměry obdélníku na podlaze: šířka × délka [m], např. 1.6 × 1.6. */
    private void sizeDialog() {
        final EditText w = new EditText(this), h = new EditText(this);
        w.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL); w.setHint("šířka [m]"); w.setText(String.valueOf(sim.rectW));
        h.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL); h.setHint("délka vpřed [m]"); h.setText(String.valueOf(sim.rectL));
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), (int) (8 * d), (int) (16 * d), 0);
        l.addView(w); l.addView(h);
        new AlertDialog.Builder(this).setTitle("Obdélník laseru [m]  (šířka / délka vpřed)").setView(l)
            .setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int i) {
                sim.rectW = clampD(parseF(w, sim.rectW), 0.1, 30); sim.rectL = clampD(parseF(h, sim.rectL), 0.1, 30); sim.postInvalidate(); } })
            .setNegativeButton("Zrušit", null).show();
    }
    private String label(MissionPoints.P p) {
        return String.format(java.util.Locale.US, "P%d %s  %.7f, %.7f  %s", p.id, MissionPoints.TYPE[p.type], p.lat, p.lon, p.hasHdg() ? Math.round(p.hdg) + "°" : "bez směru");
    }
    /** Seznam bodů: klepnutí = smazat. */
    private void pointsDialog() {
        final java.util.List<MissionPoints.P> l = sim.points().all();
        if (l.isEmpty()) { toast("Zatím žádné body"); return; }
        String[] it = new String[l.size()];
        for (int i = 0; i < it.length; i++) it[i] = label(l.get(i));
        new AlertDialog.Builder(this).setTitle("Body (" + l.size() + ")").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            final MissionPoints.P p = l.get(w);
            new AlertDialog.Builder(SimActivity.this).setTitle(label(p)).setItems(new String[] { "Smazat bod", "Smazat všechny body" }, new DialogInterface.OnClickListener() {
                public void onClick(DialogInterface d2, int k) { if (k == 0) sim.points().remove(p); else sim.points().clear(); sim.postInvalidate(); }
            }).show(); } }).show();
    }
    private interface FSet { void set(double v); }
    private void floatDialog(String title, final double cur, final FSet cb) {
        final EditText e = new EditText(this); e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL); e.setText(String.valueOf(cur));
        new AlertDialog.Builder(this).setTitle(title).setView(cz.maros.phonemodule.compat.Look.pad(e))
            .setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int i) { cb.set(parseF(e, cur)); sim.postInvalidate(); } })
            .setNegativeButton("Zrušit", null).show();
    }
    private double parseF(EditText e, double def) { try { return Double.parseDouble(e.getText().toString().trim().replace(',', '.')); } catch (Exception ex) { return def; } }
    private double clampD(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
    private void placementStart() {
        if (sim == null || placeBar == null) return;
        sim.placeActive = true; updatePlaceLabels();
        placeBar.setVisibility(View.VISIBLE); pMeasure.setVisibility(View.VISIBLE); sim.postInvalidate();
        toast("Figura drží laser: dojdi na místo a natoč se, obdélník se promítne na podlahu. ULOŽIT = střed kříže + směr.");
    }
    // ============================================================ synchronizace reálných komponent v bodu
    private SyncSession sync;
    private LinearLayout syncBar;
    private boolean syncPolling;

    /** 1) bod, ve kterém komponenty ve skutečnosti stojí (poloha + směr z mapy). */
    private void syncStart() {
        if (module == null) { toast("Modul není připojen – spusť simulaci z Operátora"); return; }
        final java.util.List<MissionPoints.P> l = new java.util.ArrayList<MissionPoints.P>();
        for (MissionPoints.P p : sim.points().all()) if (p.type != 2 && p.hasHdg()) l.add(p);
        if (l.isEmpty()) { toast("Nejdřív laserem ulož bod Synchronizace / Start / RTK base (se směrem)"); return; }
        java.util.Collections.sort(l, new java.util.Comparator<MissionPoints.P>() { public int compare(MissionPoints.P a, MissionPoints.P b) { return (a.type == 3 ? 0 : 1) - (b.type == 3 ? 0 : 1); } });   // bod Synchronizace první
        int nSync = 0; MissionPoints.P only = null; for (MissionPoints.P p : l) if (p.type == 3) { nSync++; only = p; }
        if (nSync == 1) { syncAt(only, false); return; }                 // jediný bod Synchronizace: rovnou v něm
        String[] it = new String[l.size()];
        for (int i = 0; i < it.length; i++) it[i] = label(l.get(i));
        new AlertDialog.Builder(this).setTitle("Bod synchronizace – kde komponenty stojí").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            syncAt(l.get(w), false);
        } }).show();
    }
    /** Synchronizace v bodu (typicky uložený bod Synchronizace); thenMission = po zápisu korekcí pokračovat průvodcem mise ze startu. */
    private boolean syncThenMission;
    private void syncAt(MissionPoints.P pt, boolean thenMission) {
        if (module == null) { if (thenMission) missionVehicle(); else toast("Modul není připojen – spusť simulaci z Operátora"); return; }
        if (sync == null) { sync = new SyncSession(SimActivity.this); sim.sync = sync; }
        sync.point = pt; sync.active = true; sync.odoAnch = false; syncThenMission = thenMission;
        sim.moveTo(pt.lat, pt.lon, pt.hasHdg() ? pt.hdg : Double.NaN);           // simulace stojí v bodu synchronizace
        placeBar.setVisibility(View.GONE); pMeasure.setVisibility(View.GONE); syncBar.setVisibility(View.VISIBLE);
        toast("Synchronizace v " + label(pt) + ": postav prostředek na bod ve směru " + (pt.hasHdg() ? Math.round(pt.hdg) + "°" : "–") + " · hledám komponenty…"
                + (thenMission ? " · po zápisu korekcí dej Konec – pokračuje start mise" : ""));
        h.postDelayed(new Runnable() { public void run() { syncChoose(); } }, 2500);
    }
    /** 2) výběr komponent, které se synchronizují (podle toho, co právě posílá data). */
    private void syncChoose() {
        if (sync == null || !sync.active) return;
        final java.util.List<SyncSession.Comp> l = sync.all();
        if (l.isEmpty()) { toast("Žádná komponenta zatím neposílá data (GPS / kurz). Zkus Komponenty za chvíli."); return; }
        long now = android.os.SystemClock.uptimeMillis();
        String[] it = new String[l.size()]; boolean[] on = new boolean[l.size()];
        for (int i = 0; i < it.length; i++) {
            SyncSession.Comp c = l.get(i);
            it[i] = c.title + " — " + (c.pos(now) ? "GPS " + sync.qText(c.q) : "bez GPS") + (c.hdg(now) ? String.format(java.util.Locale.US, " · kurz %.0f°", c.hdgTrue()) : "") + (c.odo(now) ? " · odometrie" : "");
            on[i] = sync.selected(c.key);
        }
        new AlertDialog.Builder(this).setTitle("Komponenty k synchronizaci v P" + sync.point.id).setMultiChoiceItems(it, on, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface di, int w, boolean v) { sync.select(l.get(w).key, v); }
        }).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { sim.postInvalidate(); } }).show();
    }
    /** Sever z mapy: v zařízení (podvozek, povel op 13), jinak korekce v telefonu (HeadingCal). */
    private void syncNorth() {
        final MissionPoints.P p = sync.point; long now = android.os.SystemClock.uptimeMillis();
        StringBuilder b = new StringBuilder(); int n = 0;
        for (SyncSession.Comp c : sync.chosen()) {
            if (c.kind == SyncSession.K_BASE) continue;
            if (!c.hdg(now)) { b.append(c.title).append(": bez kurzu\n"); continue; }
            double before = sync.dHdg(c);
            if (c.kind == SyncSession.K_CHASSIS) {
                java.util.Map<String, String> q = new java.util.HashMap<String, String>();
                q.put("op", "13"); q.put("h", String.format(java.util.Locale.US, "%.1f", p.hdg));
                api.postTo(c.url, "/api/chassis/imu", q);
                HeadingCal.clear(c.key);                                  // sever je teď přímo v zařízení
                sync.recordHdg(c, before, "v zařízení, bod P" + p.id);
                b.append(c.title).append(String.format(java.util.Locale.US, ": v zařízení na %.1f° (bylo %+.1f°)\n", p.hdg, before));
            } else {
                HeadingCal.set(c.key, HeadingCal.offsetFor(c.raw, p.hdg), "bod P" + p.id);
                sync.recordHdg(c, before, "korekce v telefonu, bod P" + p.id);
                b.append(c.title).append(String.format(java.util.Locale.US, ": korekce %+.1f° (v telefonu – zařízení ji neumí uložit)\n", HeadingCal.offset(c.key)));
            }
            n++;
        }
        new AlertDialog.Builder(this).setTitle("Sever z mapy – " + n + " komponent").setMessage(b.length() == 0 ? "Nic k nastavení." : b.toString()).setPositiveButton("OK", null).show();
    }
    private void syncGps() {
        long now = android.os.SystemClock.uptimeMillis(); StringBuilder b = new StringBuilder(); int n = 0;
        for (SyncSession.Comp c : sync.chosen()) {
            if (!sync.recordGps(c)) { b.append(c.title).append(": bez GPS\n"); continue; }
            double[] d = sync.dPos(c); n++;
            b.append(String.format(java.util.Locale.US, "%s: Δ %.2f m (V %+.2f, S %+.2f) · %s\n", c.title, d[2], d[0], d[1], sync.qText(c.q)));
        }
        new AlertDialog.Builder(this).setTitle("Korekce GPS zapsány – " + n).setMessage(b.toString()).setPositiveButton("OK", null).show();
    }
    private void syncOdo() {
        SyncSession.Comp ch = null;
        for (SyncSession.Comp c : sync.chosen()) if (c.kind == SyncSession.K_CHASSIS) { ch = c; break; }
        if (ch == null) { toast("Mezi vybranými komponentami není podvozek"); return; }
        api.postTo(ch.url, "/api/chassis/odo", new java.util.HashMap<String, String>());
        sync.odoKey = ch.key; sync.odoAnch = true; sync.odoAnchAt = System.currentTimeMillis();
        toast(ch.title + ": odometrie vynulována a ukotvena v P" + sync.point.id + " – pohyb robota se ukazuje v simulaci");
    }
    private void syncTable() {
        long now = android.os.SystemClock.uptimeMillis(); StringBuilder b = new StringBuilder();
        org.json.JSONObject corr = sync.corr();
        for (SyncSession.Comp c : sync.all()) {
            b.append(sync.selected(c.key) ? "● " : "○ ").append(c.title).append('\n');
            if (c.pos(now)) { double[] d = sync.dPos(c); b.append(String.format(java.util.Locale.US, "   teď: Δ %.2f m (V %+.2f, S %+.2f) · %s\n", d[2], d[0], d[1], sync.qText(c.q))); }
            if (c.hdg(now)) b.append(String.format(java.util.Locale.US, "   kurz %.1f° · Δ %+.1f° · korekce v telefonu %+.1f°\n", c.hdgTrue(), sync.dHdg(c), HeadingCal.offset(c.key)));
            org.json.JSONObject o = corr.optJSONObject(c.key);
            if (o != null) {
                org.json.JSONArray g = o.optJSONArray("gps");
                if (g != null) b.append(String.format(java.util.Locale.US, "   zapsáno GPS: V %+.2f, S %+.2f m (%.2f m)\n", g.optDouble(0), g.optDouble(1), g.optDouble(2)));
                if (o.has("hdg")) b.append(String.format(java.util.Locale.US, "   zapsáno kurz: %+.1f° · %s\n", o.optDouble("hdg"), o.optString("how")));
            }
        }
        new AlertDialog.Builder(this).setTitle("Synchronizace v P" + sync.point.id + String.format(java.util.Locale.US, " (směr %.0f°)", sync.point.hdg))
            .setMessage(b.length() == 0 ? "Zatím žádná data." : b.toString()).setPositiveButton("OK", null)
            .setNeutralButton("Smazat tabulku", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { sync.clearCorr(); } }).show();
    }
    private void syncStop() {
        if (syncThenMission) { syncThenMission = false; h.post(new Runnable() { public void run() { if (misPt != null) { toast("Korekce zapsány – start mise z " + label(misPt)); missionVehicle(); } } }); }
        if (sync != null) { sync.active = false; sync.odoAnch = false; }
        syncBar.setVisibility(View.GONE);
        if (sim.placeActive) { placeBar.setVisibility(View.VISIBLE); pMeasure.setVisibility(View.VISIBLE); }
        sim.postInvalidate();
    }
    /** Obrana a taktika přežití (staví se u chráněného: operátor nebo prostředek podle cíle útoku). */
    private void defenseDialog() {
        final String[] it = { "Postavit věžičku s kanónem (" + sim.defCount(0) + ")", "Postavit laser (" + sim.defCount(1) + ")",
                "Roj interceptorů na vzdušné cíle: " + (sim.swarmCount(0) > 0 ? "odvolat" : "vypustit 6"),
                "Úderný roj dronů na pěchotu a techniku: " + (sim.swarmCount(1) > 0 ? "odvolat" : "vypustit 6"),
                "Rušička (EW): " + (sim.jammer ? "vypnout" : "zapnout"), "Hodit dýmovnici (clona 40 s)", "Odstranit věžičky a lasery",
                "Pozorovací dron (krouží a hledá cíle): " + (sim.uavCount(0) > 0 ? "přistát" : "vzlétnout"),
                "Bojový dron (krouží a útočí): " + (sim.uavCount(1) > 0 ? "přistát" : "vzlétnout"),
                "Kamera pozorovacího dronu: " + (sim.reconCam ? "vypnout" : "zapnout"),
                "Operátor se brání sám (puška, Javelin, PVO): " + (sim.figAuto ? "vypnout" : "zapnout") };
        new AlertDialog.Builder(this).setTitle("Obrana a přežití").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            switch (w) {
                case 0: sim.defPlace(0); break;
                case 1: sim.defPlace(1); break;
                case 2: sim.setSwarm(0, sim.swarmCount(0) == 0); break;
                case 3: sim.setSwarm(1, sim.swarmCount(1) == 0); break;
                case 4: sim.setJammer(!sim.jammer); break;
                case 5: sim.throwSmoke(); break;
                case 6: sim.defClear(); break;
                case 7: sim.setUav(0, sim.uavCount(0) == 0); break;
                case 8: sim.setUav(1, sim.uavCount(1) == 0); break;
                case 9: if (sim.uavCount(0) == 0) toast("Nejdřív vypusť pozorovací dron"); else sim.reconCam = !sim.reconCam; break;
                default: sim.figAuto = !sim.figAuto; toast(sim.figAuto ? (sim.fig ? "Operátor se brání sám – pěchota puškou, technika Javelinem, vzdušné cíle PVO" : "Zapnuto – operátor je u dronu, robota, RC auta a RC modelů") : "Operátor se nebrání sám");
            }
        } }).show();
    }

    // ============================================================ nastavení cvičného útoku
    private void raidPrefs() {
        sim.rShahed = mp.getBoolean("raid.shahed", true); sim.rCruise = mp.getBoolean("raid.cruise", true); sim.rFpv = mp.getBoolean("raid.fpv", true);
        sim.rInf = mp.getBoolean("raid.inf", false); sim.rArmor = mp.getBoolean("raid.armor", false); sim.unlimited = mp.getBoolean("raid.unlimited", true); sim.immortal = mp.getBoolean("raid.immortal", false);
        sim.raidTarget = mp.getInt("raid.target", 0); sim.raidLevel = mp.getInt("raid.level", 1);
    }
    private void raidSettings() {
        final String[] it = { "Šáhidy (roje útočných dronů)", "Střely s plochými křídly", "FPV drony (loví cíl)", "Pěchota (skupiny vojáků s puškami)",
                "Vojenská technika (tanky, BVP)", "Neomezená munice (operátor i vrtulník / stíhačka)",
                "Nesmrtelnost – zásahy jen ubírají život, i do mínusu" };
        final boolean[] on = { sim.rShahed, sim.rCruise, sim.rFpv, sim.rInf, sim.rArmor, sim.unlimited, sim.immortal };
        new AlertDialog.Builder(this).setTitle("Útok – co útočí").setMultiChoiceItems(it, on, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface di, int w, boolean v) { on[w] = v; }
        }).setPositiveButton("Dál", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            sim.rShahed = on[0]; sim.rCruise = on[1]; sim.rFpv = on[2]; sim.rInf = on[3]; sim.rArmor = on[4]; sim.unlimited = on[5]; sim.immortal = on[6];
            final String[] tg = { "Co právě řídíš (prostředek, nebo operátor když ho řídíš)", "Vždy figurína operátora", "Vždy prostředek (vozidlo / model)" };
            new AlertDialog.Builder(SimActivity.this).setTitle("Útok – cíl").setSingleChoiceItems(tg, sim.raidTarget, new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int t) {
                sim.raidTarget = t; d2.dismiss();
                final String[] lv = { "Slabý", "Střední", "Silný" };
                new AlertDialog.Builder(SimActivity.this).setTitle("Útok – intenzita").setSingleChoiceItems(lv, sim.raidLevel, new DialogInterface.OnClickListener() { public void onClick(DialogInterface d3, int l) {
                    sim.raidLevel = l; d3.dismiss();
                    mp.edit().putBoolean("raid.shahed", sim.rShahed).putBoolean("raid.cruise", sim.rCruise).putBoolean("raid.fpv", sim.rFpv).putBoolean("raid.inf", sim.rInf)
                            .putBoolean("raid.armor", sim.rArmor).putBoolean("raid.unlimited", sim.unlimited).putBoolean("raid.immortal", sim.immortal).putInt("raid.target", sim.raidTarget).putInt("raid.level", sim.raidLevel).commit();
                    toast(sim.raid ? "Uloženo – platí hned" : "Uloženo – spusť tlačítkem Nálet");
                } }).show();
            } }).show();
        } }).setNegativeButton("Zrušit", null).show();
    }

    // ============================================================ virtuální robot: ovládání za běhu a panel operátora
    private LinearLayout vrBar;
    private Button vrSlamBtn;
    private void buildVrBar(FrameLayout root) {
        vrBar = new LinearLayout(this); vrBar.setOrientation(LinearLayout.HORIZONTAL); vrBar.setBackgroundColor(0xCC0B1424); vrBar.setVisibility(View.GONE);
        vrBar.addView(pbtn("Panel operátora", new Runnable() { public void run() { openVirtualPanel(); } }));
        vrBar.addView(pbtn("Mapovat", new Runnable() { public void run() { SimView.VRobot r = sim.vr; if (r != null) { r.explore(); toast("Automatické SLAM mapování"); } } }));
        vrBar.addView(pbtn("Na bod", new Runnable() { public void run() { SimView.VRobot r = sim.vr; if (r != null) vrTargets(r, true, false); } }));
        vrBar.addView(pbtn("Trasa", new Runnable() { public void run() { SimView.VRobot r = sim.vr; if (r != null) vrTargets(r, false, false); } }));
        vrBar.addView(pbtn("Hlídka", new Runnable() { public void run() { SimView.VRobot r = sim.vr; if (r != null) vrTargets(r, false, true); } }));
        vrBar.addView(pbtn("Domů", new Runnable() { public void run() { SimView.VRobot r = sim.vr; if (r != null) { r.home(); toast("Robot jede na start"); } } }));
        vrBar.addView(pbtn("STOP / ručně", new Runnable() { public void run() { SimView.VRobot r = sim.vr; if (r != null) { r.stop("ruční řízení"); r.task = "ruční řízení"; toast("Ruční řízení – páčky (SLAM mapuje dál)"); } } }));
        vrSlamBtn = pbtn("SLAM: běží", new Runnable() { public void run() {
            final SimView.VRobot r = sim.vr; if (r == null) return;
            String[] it = { r.slamRun ? "Pozastavit SLAM" : "Spustit SLAM", "Nová mapa (smazat SLAM mapu)" };
            new AlertDialog.Builder(SimActivity.this).setTitle("SLAM virtuálního robota").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                if (w == 0) r.slamRun = !r.slamRun; else { r.slamReset(); toast("SLAM: nová mapa od aktuální polohy"); }
                vrSlamBtn.setText(r.slamRun ? "SLAM: běží" : "SLAM: stojí");
            } }).show();
        } });
        vrBar.addView(vrSlamBtn);
        vrBar.addView(pbtn("Podvozek / rychlost", new Runnable() { public void run() {
            final SimView.VRobot r = sim.vr; if (r == null) return;
            try {
                org.json.JSONObject pr = new org.json.JSONObject().put("len", r.len).put("wid", r.wid).put("ovd", r.core.ovd).put("margin", r.core.margin);
                ChassisSpeedDialog.show(SimActivity.this, pr, r.car, r.car ? "virtuální RC auto" : "virtuální robot", new ChassisSpeedDialog.Done() { public void save(java.util.Map<String, String> q) {
                    r.setParams(q); toast(String.format(java.util.Locale.US, "Poloměr navigace %.2f m, rychlost autonomie %.0f %%", r.core.radius, r.core.ovd * 100));
                } });
            } catch (Exception ignored) { }
        } }));
        vrBar.addView(pbtn("Ukončit robota", new Runnable() { public void run() { sim.vr = null; VirtualModule.get().stop(); vrBar.setVisibility(View.GONE); toast("Virtuální robot ukončen"); } }));
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(-1, -2, Gravity.TOP | Gravity.CENTER_HORIZONTAL);
        lp.setMargins((int) (8 * d), (int) (52 * d), (int) (8 * d), 0);
        root.addView(hscroll(vrBar), lp);
        // reálný robot: autonomní režimy navigace modulu (stejné jako u virtuálního), SLAM z modulu
        realBar = new LinearLayout(this); realBar.setOrientation(LinearLayout.HORIZONTAL); realBar.setBackgroundColor(0xCC241A0B); realBar.setVisibility(View.GONE);
        realBar.addView(pbtn("Panel operátora", new Runnable() { public void run() { openRealPanel(); } }));
        realBar.addView(pbtn("Mapovat", new Runnable() { public void run() { realNav("explore", "1", "Automatické SLAM mapování – robot jede sám"); } }));
        realBar.addView(pbtn("Mapa + úklid", new Runnable() { public void run() { realNav("mission", "mapvacuum", "Zmapovat a uklidit"); } }));
        realBar.addView(pbtn("Na bod", new Runnable() { public void run() { realTargets(true, false); } }));
        realBar.addView(pbtn("Trasa", new Runnable() { public void run() { realTargets(false, false); } }));
        realBar.addView(pbtn("Hlídka", new Runnable() { public void run() { realTargets(false, true); } }));
        realBar.addView(pbtn("Domů", new Runnable() { public void run() { realNav("home", "1", "Robot jede na start"); } }));
        realBar.addView(pbtn("Záznamník trasy", new Runnable() { public void run() { teachSim(); } }));
        realBar.addView(pbtn("Plánovač tras", new Runnable() { public void run() { planDialog(); } }));
        realBar.addView(pbtn("STOP / ručně", new Runnable() { public void run() { realNav("stop", "1", "Stop – ruční řízení páčkami (SLAM mapuje dál)"); realManual = true; h.removeCallbacks(realDrive); h.post(realDrive); } }));
        realBar.addView(pbtn("Podvozek / rychlost", new Runnable() { public void run() {
            api.get("/api/nav", new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
                org.json.JSONObject pr = o != null ? o.optJSONObject("params") : null;
                if (pr == null) { toast("Modul neodpovídá"); return; }
                ChassisSpeedDialog.show(SimActivity.this, pr, pr.optBoolean("car", misVeh == 2), "reálný " + VEH[misVeh], new ChassisSpeedDialog.Done() { public void save(java.util.Map<String, String> q) {
                    api.post("/api/nav", q, new RemoteApi.Result() { public void done(org.json.JSONObject r, String e2) { toast(r != null ? "Podvozek a rychlost uloženy v modulu" : "Uložení selhalo: " + e2); } });
                } });
            } });
        } }));
        realBar.addView(pbtn("SLAM nová mapa", new Runnable() { public void run() {
            new AlertDialog.Builder(SimActivity.this).setTitle("Začít novou SLAM mapu v modulu?").setMessage("Stávající mapa v modulu se zahodí, georeference se ukotví znovu v bodu startu.")
                .setPositiveButton("Nová mapa", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w) {
                    java.util.Map<String, String> q = new java.util.HashMap<String, String>(); q.put("reset", "1"); q.put("run", "1");
                    api.post("/api/slam", q, new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) { toast(o != null ? "Nová SLAM mapa" : "Modul neodpověděl: " + err); } });
                    api.postJson("/api/slam/geo?clear=1", "{}", null); realGeo = null; realGeoSrc = ""; sim.setGeo(null);
                } }).setNegativeButton("Zrušit", null).show(); } }));
        realBar.addView(pbtn("Ukončit", new Runnable() { public void run() { realNav("stop", "1", "Synchronizace ukončena, robot stojí"); sim.followReal = false; realManual = false; realEnd(); realBar.setVisibility(View.GONE); } }));
        FrameLayout.LayoutParams lr = new FrameLayout.LayoutParams(-2, -2, Gravity.TOP | Gravity.CENTER_HORIZONTAL);
        lr.setMargins((int) (8 * d), (int) (6 * d), (int) (8 * d), 0);
        root.addView(hscroll(realBar), lr);
    }
    private LinearLayout realBar; private int realWait;
    private Button bRealSw;
    private double anchLat = Double.NaN, anchLon, anchHdg;      // ukotvení SLAM při přepnutí na reálného robota bez mise (poloha a směr vozidla v simulaci)
    private void realSwLabel() {
        if (bRealSw == null || sim == null) return;
        boolean real = sim.followReal && sim.realStatus != null;
        bRealSw.setText(real ? "Robot: REÁLNÝ ●" : "Robot: VIRTUÁLNÍ");
        bRealSw.setBackgroundColor(real ? 0xCCE65100 : 0xCC1565C0);
    }
    /** Hlavní přepínač: virtuální robot (simulace) ↔ reálný robot (SLAM, sken, odometrie a navigace z modulu). */
    private void toggleReal() {
        if (sim == null) return;
        boolean real = sim.followReal && sim.realStatus != null;
        if (real) {
            realNav("stop", "1", "Reálný robot zastaven – simulace zpět na virtuálního robota");
            sim.followReal = false; realManual = false; h.removeCallbacks(realDrive); realEnd(); realSwLabel(); return;
        }
        if (module == null || module.contains("127.0.0.1")) { toast("Reálný robot: v panelu operátora připoj reálný modul a otevři simulaci znovu"); return; }
        if (sim.mode != SimView.ROBOT && sim.mode != SimView.RC) sim.setMode(SimView.ROBOT);
        misVeh = sim.mode == SimView.RC ? 2 : 0; misReal = true;
        if (sim.vr != null) { sim.vr = null; VirtualModule.get().stop(); if (vrBar != null) vrBar.setVisibility(View.GONE); }
        if (misPt == null) { anchLat = sim.lat(sim.n); anchLon = sim.lon(sim.e); anchHdg = sim.yaw; } else anchLat = Double.NaN;
        realBegin(); realManual = true; h.removeCallbacks(realDrive); h.post(realDrive);
        realSwLabel();
        toast("Reálný robot: poloha, sken, SLAM mapa a odometrie z modulu. Páčky řídí skutečný robot, autonomie v liště nahoře.");
    }
    /** Povel navigaci reálného modulu (/api/nav). */
    /** Záznamník trasy reálného robota / auta: záznam, opakování, navázání, zobrazení trasy a změn z měření v simulaci. */
    private void teachSim() {
        api.get("/api/nav", new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
            final org.json.JSONObject t = o != null ? o.optJSONObject("teach") : null;
            if (t == null) { toast(o == null ? "Modul neodpovídá" : "Modul nemá záznamník – aktualizuj ho"); return; }
            final boolean rec = t.optBoolean("recording");
            final org.json.JSONArray routes = t.optJSONArray("routes");
            final String[] it = rec ? new String[] { "Bod měření tady", "Ukončit a uložit záznam" }
                    : new String[] { "Začít záznam trasy", "Opakovat trasu (měřit 3D a porovnat)…", "Navázat od nejbližšího bodu…", "Zobrazit trasu a změny v simulaci…" };
            String st = rec ? String.format(java.util.Locale.US, "Nahrávám: %.1f m, %d měření", t.optDouble("lenM", 0), t.optInt("marks")) : t.optString("msg", "Záznamník trasy");
            new AlertDialog.Builder(SimActivity.this).setTitle(st.length() > 0 ? st : "Záznamník trasy").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                java.util.Map<String, String> q = new java.util.HashMap<String, String>();
                if (rec) { q.put("rec", w == 0 ? "mark" : "stop"); api.post("/api/nav", q, new RemoteApi.Result() { public void done(org.json.JSONObject r, String e2) { toast(r != null ? (r.has("error") ? r.optString("error") : "OK") : "Modul neodpověděl: " + e2); } }); return; }
                if (w == 0) { q.put("rec", "start"); q.put("name", "trasa " + new java.text.SimpleDateFormat("d.M. HH.mm", java.util.Locale.US).format(new java.util.Date())); api.post("/api/nav", q, new RemoteApi.Result() { public void done(org.json.JSONObject r, String e2) { toast(r != null ? "Nahrávám trasu – jeď (ručně nebo autonomně)" : "Modul neodpověděl: " + e2); } }); return; }
                if (routes == null || routes.length() == 0) { toast("Zatím žádná uložená trasa"); return; }
                final String[] rn = new String[routes.length()]; for (int i = 0; i < rn.length; i++) rn[i] = routes.optString(i);
                final int mode = w;
                new AlertDialog.Builder(SimActivity.this).setTitle("Trasa").setItems(cz.maros.phonemodule.compat.Look.items(rn), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int k) {
                    if (mode == 3) { showTeach(rn[k]); return; }
                    java.util.Map<String, String> q2 = new java.util.HashMap<String, String>(); q2.put("repeat", rn[k]); q2.put("from", mode == 2 ? "near" : "start"); q2.put("scan", "1");
                    api.post("/api/nav", q2, new RemoteApi.Result() { public void done(org.json.JSONObject r, String e2) {
                        org.json.JSONObject nv = r != null ? r.optJSONObject("nav") : null, tt = nv != null ? nv.optJSONObject("teach") : null;
                        toast(r == null ? "Modul neodpověděl: " + e2 : r.has("error") ? r.optString("error") : tt != null ? tt.optString("msg") : "Jedu");
                    } });
                    showTeach(rn[k]);
                } }).show();
            } }).show();
        } });
    }
    // ============================================================ plánovač tras: jízdou v simulaci / z bodů na mapě → úpravy → telefon / modul robota
    private String planName = "plán"; private final java.util.List<double[]> plan = new java.util.ArrayList<double[]>(); private final java.util.List<String> planMk = new java.util.ArrayList<String>();
    private java.io.File planDir() { java.io.File d = new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/routes"); d.mkdirs(); return d; }
    private void planDialog() {
        if (sim.planRec) {
            new AlertDialog.Builder(this).setTitle(String.format(java.util.Locale.US, "Nahrávám trasu: %d bodů", sim.planRecPts.size())).setItems(new String[] { "Ukončit nahrávání a upravit", "Zahodit" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
                sim.planRec = false;
                if (w == 1) { synchronized (sim.planRecPts) { sim.planRecPts.clear(); } toast("Zahozeno"); return; }
                plan.clear(); planMk.clear();
                synchronized (sim.planRecPts) { java.util.List<double[]> raw = new java.util.ArrayList<double[]>(); for (double[] q : sim.planRecPts) raw.add(new double[] { q[2], q[3], q[0], q[1] });
                    for (double[] q : simplify(raw, 0.15)) { plan.add(new double[] { q[2], q[3] }); planMk.add(""); } sim.planRecPts.clear(); }
                planName = "jízda " + new java.text.SimpleDateFormat("d.M. HH.mm", java.util.Locale.US).format(new java.util.Date());
                planEdit();
            } }).show();
            return;
        }
        final String[] it = { "Nahrát trasu jízdou v simulaci (jeď prostředkem nebo operátorem)", "Klikáním na mapě shora (2D – klepni = bod)", "Klikáním na zem v simulaci (3D – klepni = bod)",
                "Sestavit trasu z uložených bodů…", "Otevřít trasu uloženou v telefonu…", "Stáhnout trasu z modulu robota…",
                plan.size() >= 2 ? "Upravit rozpracovanou „" + planName + "“ (" + plan.size() + " bodů)" : "Nová prázdná trasa (body přidáš ručně)",
                "⬡ Hranice oblasti (geofence)…", "▶ Záznamy jízd z modulu (černá skříňka)…" };
        new AlertDialog.Builder(this).setTitle("Plánovač tras").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
            if (w == 0) { synchronized (sim.planRecPts) { sim.planRecPts.clear(); } sim.planRec = true; toast("Nahrávám trasu – jeď. Konec: Plánovač tras → Ukončit"); }
            else if (w == 1 || w == 2) { plan.clear(); planMk.clear(); planName = "klikaná " + new java.text.SimpleDateFormat("d.M. HH.mm", java.util.Locale.US).format(new java.util.Date()); planClick(w == 1); }
            else if (w == 3) planFromPoints();
            else if (w == 4) planOpen();
            else if (w == 5) planFromModule();
            else if (w == 7) fenceDialog();
            else if (w == 8) logDialog();
            else { if (plan.size() < 2) { plan.clear(); planMk.clear(); planName = "plán"; } planEdit(); }
        } }).show();
    }

    // ---- černá skříňka: seznam záznamů jízd v modulu, stažení a přehrání (čára jízdy, značka, stav pojistek v HUD)
    private LinearLayout replayBar;
    private void buildReplayBar(FrameLayout root) {
        replayBar = new LinearLayout(this); replayBar.setOrientation(LinearLayout.HORIZONTAL); replayBar.setBackgroundColor(0xCC10202E); replayBar.setVisibility(View.GONE);
        replayBar.addView(pbtn("▶ / ❚❚", new Runnable() { public void run() { if (sim.rpT >= sim.replayLen()) sim.rpT = 0; sim.rpPlay = !sim.rpPlay; } }));
        replayBar.addView(pbtn("−10 s", new Runnable() { public void run() { sim.rpT = Math.max(0, sim.rpT - 10000); } }));
        replayBar.addView(pbtn("+10 s", new Runnable() { public void run() { sim.rpT = Math.min(sim.replayLen(), sim.rpT + 10000); } }));
        replayBar.addView(pbtn("Rychlost", new Runnable() { public void run() { sim.rpSpeed = sim.rpSpeed >= 16 ? 1 : sim.rpSpeed * 4; } }));
        replayBar.addView(pbtn("Další zastavení", new Runnable() { public void run() { replayNextStop(); } }));
        replayBar.addView(pbtn("Mapa / 3D", new Runnable() { public void run() { sim.mapPickOn(!sim.mapPick); } }));
        replayBar.addView(pbtn("Konec", new Runnable() { public void run() { sim.replayStop(); sim.mapPickOn(false); replayBar.setVisibility(View.GONE); } }));
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(-2, -2, Gravity.BOTTOM | Gravity.CENTER_HORIZONTAL);
        lp.setMargins((int) (8 * d), 0, (int) (8 * d), (int) (8 * d));
        root.addView(hscroll(replayBar), lp);
    }
    private void replayNextStop() {
        java.util.List<SimBase.RpS> l = sim.replay; if (l == null || l.isEmpty()) return;
        long t0 = l.get(0).t, now = t0 + (long) sim.rpT + 1500; boolean was = true;
        for (SimBase.RpS r : l) { if (r.t < now) { was = r.stop; continue; } if (r.stop && !was) { sim.rpT = Math.max(0, r.t - t0 - 2000); sim.rpPlay = false; toast("Pojistka zastavila: " + r.info); return; } was = r.stop; }
        toast("Další zastavení pojistkou v záznamu není");
    }
    private void logDialog() {
        api.get("/api/drivelog", new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
            if (err != null) { toast("Záznamy jízd: " + err); return; }
            final org.json.JSONArray a = o.optJSONArray("logs");
            if (a == null || a.length() == 0) { toast("V modulu zatím není žádný záznam jízdy – zapisuje se sám při každé jízdě"); return; }
            String[] it = new String[a.length()];
            for (int i = 0; i < a.length(); i++) {
                org.json.JSONObject e = a.optJSONObject(i); String n = e.optString("name");
                String nice = n.length() >= 21 ? n.substring(12, 14) + "." + n.substring(10, 12) + ". " + n.substring(15, 17) + ":" + n.substring(17, 19) : n;
                it[i] = nice + String.format(java.util.Locale.US, "  (%.0f kB)", e.optLong("size") / 1024.0) + (n.equals(o.optString("current")) ? "  ● právě zapisuje" : "");
            }
            new AlertDialog.Builder(SimActivity.this).setTitle("Záznamy jízd – přehrát").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                final String n = a.optJSONObject(w).optString("name");
                api.getBytes("/api/drivelog?name=" + android.net.Uri.encode(n), new RemoteApi.Bytes() { public void done(byte[] b, String e2) {
                    if (e2 != null || b == null) { toast("Stažení: " + e2); return; }
                    try { replayLoad(new String(b, "UTF-8"), n); } catch (Throwable t) { toast("Záznam: " + t.getMessage()); }
                } });
            } }).show();
        } });
    }
    private void replayLoad(String txt, String name) {
        java.util.List<SimBase.RpS> l = new java.util.ArrayList<SimBase.RpS>(); int stops = 0; double la0 = Double.NaN, lo0 = 0; boolean was = false;
        for (String line : txt.split("\n")) {
            line = line.trim(); if (line.length() < 2) continue;
            try {
                org.json.JSONObject r = new org.json.JSONObject(line); SimBase.RpS q = new SimBase.RpS();
                q.t = r.optLong("t"); if (r.has("lat")) { q.lat = r.optDouble("lat"); q.lon = r.optDouble("lon"); if (Double.isNaN(la0)) { la0 = q.lat; lo0 = q.lon; } }
                if (r.has("hdg")) q.hdg = r.optDouble("hdg");
                q.stop = cz.maros.phonemodule.DriveLog.stopped(r); q.info = cz.maros.phonemodule.DriveLog.describe(r);
                if (q.stop && !was) stops++; was = q.stop;
                l.add(q);
            } catch (Throwable ignored) { }
        }
        if (l.isEmpty()) { toast("Záznam je prázdný"); return; }
        if (Double.isNaN(la0)) toast("Záznam nemá polohu (jízda bez GPS / RTK) – ukážu jen stavy");
        sim.replayStart(l); sim.mapPickOn(true); sim.mapH = 60;
        ((View) replayBar.getParent()).setVisibility(View.VISIBLE); replayBar.setVisibility(View.VISIBLE);
        toast(String.format(java.util.Locale.US, "%s: %.0f s jízdy, %d× zastavila pojistka (červeně)", name, sim.replayLen() / 1000, stops));
    }

    // ---- hranice oblasti (geofence): povolené oblasti a zakázané zóny, jak si je nastavíš; hlídá je modul při jakékoli jízdě
    private final cz.maros.phonemodule.Geofence fence = new cz.maros.phonemodule.Geofence();
    private boolean fenceLoaded; private java.util.List<double[]> fenceNew; private boolean fenceNewAllow;
    private java.io.File fenceFile() { return new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/geofence_plan.json"); }
    private void fenceLoad() {
        if (fenceLoaded) return; fenceLoaded = true;
        try { java.io.File f = fenceFile(); if (f.exists()) fence.set(new org.json.JSONObject(new String(cz.maros.phonemodule.CloudDiff.readFile(f), "UTF-8"))); } catch (Throwable e) { toast("Hranice: " + e.getMessage()); }
        sim.simFence = fence;
    }
    private void fenceSaveLocal() {
        try { java.io.File f = fenceFile(); f.getParentFile().mkdirs(); java.io.FileOutputStream o = new java.io.FileOutputStream(f); try { o.write(fence.json().toString(1).getBytes("UTF-8")); } finally { o.close(); } }
        catch (Throwable e) { toast("Uložení hranic: " + e.getMessage()); }
        sim.simFence = fence; sim.postInvalidate();
    }
    private void fenceChange(int remove, String name, Boolean allow, java.util.List<double[]> pts) {
        try {
            org.json.JSONObject o = fence.json(); org.json.JSONArray zs = o.getJSONArray("zones"), nz = new org.json.JSONArray();
            for (int i = 0; i < zs.length(); i++) {
                if (i == remove && name == null && allow == null) continue;                         // smazat
                org.json.JSONObject z = zs.getJSONObject(i);
                if (i == remove) { if (name != null) z.put("name", name); if (allow != null) z.put("allow", allow.booleanValue()); }
                nz.put(z);
            }
            if (remove < 0 && pts != null) {
                org.json.JSONArray pa = new org.json.JSONArray(); for (double[] q : pts) pa.put(new org.json.JSONArray().put(q[0]).put(q[1]));
                nz.put(new org.json.JSONObject().put("name", name).put("allow", allow == null || allow.booleanValue()).put("pts", pa));
            }
            o.put("zones", nz); fence.set(o); fenceSaveLocal();
        } catch (Throwable e) { toast("Hranice: " + e.getMessage()); }
    }
    static double polyArea(java.util.List<double[]> ll) {
        if (ll.size() < 3) return 0; double la0 = ll.get(0)[0], k = 111320 * Math.cos(Math.toRadians(la0)), a = 0;
        for (int i = 0, j = ll.size() - 1; i < ll.size(); j = i++) a += ((ll.get(j)[1] - ll.get(0)[1]) * k) * ((ll.get(i)[0] - la0) * 111320) - ((ll.get(i)[1] - ll.get(0)[1]) * k) * ((ll.get(j)[0] - la0) * 111320);
        return Math.abs(a) / 2;
    }
    private void fenceDialog() {
        fenceLoad();
        final java.util.List<String> it = new java.util.ArrayList<String>();
        it.add("＋ Nová povolená oblast – klikáním"); it.add("＋ Nová zakázaná zóna – klikáním");
        for (cz.maros.phonemodule.Geofence.Zone z : fence.zones) it.add((z.allow ? "🟩 " : "🟥 ") + z.name + String.format(java.util.Locale.US, " · %d bodů · %.0f m²", z.ll.size(), polyArea(z.ll)));
        final int nz = fence.zones.size();
        it.add(String.format(java.util.Locale.US, "Rezerva od hranice: %.1f m…", fence.margin));
        it.add(sim.fenceTry ? "Zkoušet v simulaci: ZAPNUTO (vypnout)" : "Zkoušet v simulaci s vozidlem (zapnout)");
        it.add("Nahrát do modulu robota (hlídá každou jízdu)"); it.add("Stáhnout z modulu"); it.add("Vypnout hranici v modulu"); it.add("Zapnout hranici v modulu");
        new AlertDialog.Builder(this).setTitle("Hranice oblasti – " + nz + " zón").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w == 0 || w == 1) { fenceNew = new java.util.ArrayList<double[]>(); fenceNewAllow = w == 0; fenceClick(true); return; }
            if (w < 2 + nz) { fenceZone(w - 2); return; }
            int k = w - 2 - nz;
            if (k == 0) fenceMargin();
            else if (k == 1) { sim.fenceTry = !sim.fenceTry; toast(sim.fenceTry ? "Vozidlo v simulaci hlídá hranice (kód modulu)" : "Zkoušení hranic vypnuto"); }
            else if (k == 2) fenceUpload();
            else if (k == 3) fenceDownload();
            else fenceEnable(k == 5);
        } }).show();
    }
    private void fenceZone(final int i) {
        final cz.maros.phonemodule.Geofence.Zone z = fence.zones.get(i);
        new AlertDialog.Builder(this).setTitle(z.name).setItems(new String[] { "Přejmenovat…", z.allow ? "Změnit na zakázanou zónu" : "Změnit na povolenou oblast", "Překreslit klikáním", "Smazat" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w == 0) {
                final android.widget.EditText ed = new android.widget.EditText(SimActivity.this); ed.setText(z.name);
                new AlertDialog.Builder(SimActivity.this).setTitle("Název").setView(cz.maros.phonemodule.compat.Look.pad(ed)).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface a, int b) { fenceChange(i, ed.getText().toString().trim(), null, null); fenceDialog(); } }).show();
            } else if (w == 1) { fenceChange(i, null, !z.allow, null); fenceDialog(); }
            else if (w == 2) { fenceNew = new java.util.ArrayList<double[]>(); fenceNewAllow = z.allow; final String nm = z.name; fenceChange(i, null, null, null); fenceNewName = nm; fenceClick(true); }
            else { fenceChange(i, null, null, null); fenceDialog(); }
        } }).show();
    }
    private String fenceNewName;
    private void fenceClick(boolean map) {
        clickFence = true; sim.fenceEdit = fenceNew; sim.fenceEditAllow = fenceNewAllow;
        planClick(map);
        toast((fenceNewAllow ? "Povolená oblast" : "Zakázaná zóna") + ": klepej rohy po obvodu (aspoň 3), Hotovo uzavře");
    }
    private void fenceClickDone(boolean keep) {
        java.util.List<double[]> pts = fenceNew; sim.fenceEdit = null; clickFence = false; fenceNew = null;
        if (keep && pts != null) {
            if (pts.size() < 3) toast("Zóna potřebuje aspoň 3 body – zahozena");
            else { String nm = fenceNewName != null ? fenceNewName : (fenceNewAllow ? "oblast " : "zóna ") + (fence.zones.size() + 1); fenceChange(-1, nm, fenceNewAllow, pts); }
        }
        fenceNewName = null;
        fenceDialog();
    }
    private void fenceMargin() {
        final android.widget.EditText ed = new android.widget.EditText(this); ed.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL);
        ed.setText(String.format(java.util.Locale.US, "%.1f", fence.margin));
        new AlertDialog.Builder(this).setTitle("Rezerva od hranice [m]").setMessage("Robot zastaví tak daleko před hranicí (+ nejistota polohy). U RC auta počítej i s brzdnou dráhou.").setView(cz.maros.phonemodule.compat.Look.pad(ed))
            .setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface a, int b) {
                try { org.json.JSONObject o = fence.json(); o.put("margin", Double.parseDouble(ed.getText().toString().replace(',', '.'))); fence.set(o); fenceSaveLocal(); } catch (Throwable e) { toast("Neplatné číslo"); }
                fenceDialog();
            } }).show();
    }
    private void fenceUpload() {
        try {
            api.postJson("/api/fence", fence.json().toString(), new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
                if (err != null) { toast("Nahrání hranic: " + err); return; }
                toast("Hranice v modulu: " + fence.zones.size() + " zón · hlídá každou jízdu");
            } });
        } catch (Throwable e) { toast("Hranice: " + e.getMessage()); }
    }
    private void fenceDownload() {
        api.get("/api/fence", new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
            if (err != null) { toast("Stažení hranic: " + err); return; }
            try { o.remove("status"); fence.set(o); fenceSaveLocal(); toast("Staženo " + fence.zones.size() + " zón z modulu"); fenceDialog(); } catch (Throwable e) { toast("Hranice: " + e.getMessage()); }
        } });
    }
    private void fenceEnable(final boolean on) {
        java.util.Map<String, String> q = new java.util.HashMap<String, String>(); q.put("enable", on ? "1" : "0");
        api.post("/api/fence", q, new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) { toast(err != null ? "Hranice: " + err : on ? "Hranice v modulu zapnuta" : "Hranice v modulu vypnuta"); } });
    }
    /** Douglas–Peucker na místních metrech (q = {e, n, …}). */
    static java.util.List<double[]> simplify(java.util.List<double[]> p, double eps) {
        if (p.size() < 3) return new java.util.ArrayList<double[]>(p);
        boolean[] k = new boolean[p.size()]; k[0] = k[p.size() - 1] = true; dpS(p, 0, p.size() - 1, eps, k);
        java.util.List<double[]> o = new java.util.ArrayList<double[]>(); for (int i = 0; i < k.length; i++) if (k[i]) o.add(p.get(i)); return o;
    }
    static void dpS(java.util.List<double[]> p, int a, int b, double eps, boolean[] k) {
        if (b - a < 2) return; double[] A = p.get(a), B = p.get(b); double dx = B[0] - A[0], dy = B[1] - A[1], L = Math.max(1e-9, Math.hypot(dx, dy)); int m = -1; double md = eps;
        for (int i = a + 1; i < b; i++) { double[] q = p.get(i); double dd = Math.abs((q[0] - A[0]) * dy - (q[1] - A[1]) * dx) / L; if (dd > md) { md = dd; m = i; } }
        if (m < 0) return; k[m] = true; dpS(p, a, m, eps, k); dpS(p, m, b, eps, k);
    }
    private void planFromPoints() {
        final java.util.List<MissionPoints.P> l = new java.util.ArrayList<MissionPoints.P>(sim.points().all());
        if (l.size() < 2) { toast("Ulož aspoň 2 body (laserem nebo „Uložit bod zájmu“)"); return; }
        java.util.Collections.sort(l, new java.util.Comparator<MissionPoints.P>() { public int compare(MissionPoints.P a, MissionPoints.P b) { return (a.type == 4 ? 0 : 1) - (b.type == 4 ? 0 : 1); } });   // Start mise první
        final String[] it = new String[l.size()]; final boolean[] on = new boolean[l.size()];
        for (int i = 0; i < it.length; i++) it[i] = label(l.get(i));
        new AlertDialog.Builder(this).setTitle("Body trasy (v pořadí seznamu)").setMultiChoiceItems(it, on, new DialogInterface.OnMultiChoiceClickListener() { public void onClick(DialogInterface d, int w, boolean v) { on[w] = v; } })
            .setPositiveButton("Sestavit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
                plan.clear(); planMk.clear();
                for (int i = 0; i < on.length; i++) if (on[i]) { plan.add(new double[] { l.get(i).lat, l.get(i).lon }); planMk.add(l.get(i).type == 0 ? "mereni" : ""); }
                if (plan.size() < 2) { toast("Vyber aspoň 2 body"); return; }
                planName = "trasa z bodů"; planEdit();
            } }).setNegativeButton("Zrušit", null).show();
    }
    private int planNearest() {
        double[] h = sim.poiHere(); int bi = -1; double bd = 1e18;
        for (int i = 0; i < plan.size(); i++) { double dd = Math.hypot((plan.get(i)[0] - h[0]) * 111320, (plan.get(i)[1] - h[1]) * 111320 * Math.cos(Math.toRadians(h[0]))); if (dd < bd) { bd = dd; bi = i; } }
        return bi;
    }
    private double planLen() { double L = 0; for (int i = 1; i < plan.size(); i++) L += Math.hypot((plan.get(i)[0] - plan.get(i - 1)[0]) * 111320, (plan.get(i)[1] - plan.get(i - 1)[1]) * 111320 * Math.cos(Math.toRadians(plan.get(i)[0]))); return L; }
    private void planShow() {
        if (plan.size() < 2) return;
        cz.maros.phonemodule.RoutePlan r = new cz.maros.phonemodule.RoutePlan(); r.mode = cz.maros.phonemodule.RoutePlan.ROAD; r.profile = "foot"; r.cruise = 1;
        double[] la = new double[plan.size()], lo = new double[plan.size()], al = new double[plan.size()];
        for (int i = 0; i < la.length; i++) { la[i] = plan.get(i)[0]; lo[i] = plan.get(i)[1]; al[i] = Double.NaN; }
        for (int i = 0; i < la.length; i++) r.wps.add(new cz.maros.phonemodule.RoutePlan.Wp(la[i], lo[i], 0));
        r.setGeometry(la, lo, al); sim.setRoute(r, false);
    }
    private void planEdit() {
        planShow();
        int mk = 0; for (String m : planMk) if (m.length() > 0) mk++;
        final String[] it = { "＋ Přidat bod na konec tady (kde stojíš / kam se díváš)", "＋ Vložit bod tady před nejbližší", "↔ Přesunout nejbližší bod sem", "✕ Smazat nejbližší bod",
                "◎ Značka měření u nejbližšího bodu (zapnout / vypnout)", "Přejmenovat…", "Uložit do telefonu (MAROS/routes)", "Nahrát do modulu robota", "Nahrát do modulu a spustit (jet a měřit)",
                "Přidávat body klikáním na mapě (2D)", "Přidávat body klikáním na zem (3D)", "▶ Jet v simulaci podle polohy (kód modulu, bez SLAM)…" };
        new AlertDialog.Builder(this).setTitle(String.format(java.util.Locale.US, "%s: %d bodů, %.0f m, %d měření", planName, plan.size(), planLen(), mk)).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
            double[] h = sim.poiHere(); int ni = planNearest();
            if (w == 0) { plan.add(new double[] { h[0], h[1] }); planMk.add(""); }
            else if (w == 1) { int at = ni < 0 ? plan.size() : ni; plan.add(at, new double[] { h[0], h[1] }); planMk.add(at, ""); }
            else if (w == 2 && ni >= 0) plan.set(ni, new double[] { h[0], h[1] });
            else if (w == 3 && ni >= 0) { plan.remove(ni); planMk.remove(ni); }
            else if (w == 4 && ni >= 0) planMk.set(ni, planMk.get(ni).length() > 0 ? "" : "mereni");
            else if (w == 5) { final EditText ed = new EditText(SimActivity.this); ed.setText(planName);
                new AlertDialog.Builder(SimActivity.this).setTitle("Název trasy").setView(cz.maros.phonemodule.compat.Look.pad(ed)).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) { planName = ed.getText().toString().trim(); if (planName.isEmpty()) planName = "plán"; planEdit(); } }).show(); return; }
            else if (w == 6) { planSaveLocal(); }
            else if (w == 7 || w == 8) { planUpload(w == 8); return; }
            else if (w == 9 || w == 10) { planClick(w == 9); return; }
            else if (w == 11) { planGpsSim(); return; }
            planEdit();
        } }).setNegativeButton("Zavřít", null).show();
    }
    /** Trasa podle polohy v simulaci: stejný kód jako modul robota (GpsRoute + fúze RTK / tok / kola), simulované senzory. */
    private void planGpsSim() {
        if (plan.size() < 2) { toast("Trasa potřebuje aspoň 2 body"); return; }
        if (sim.mode != SimBase.ROBOT && sim.mode != SimBase.RC && sim.mode != SimBase.CAR) { toast("Přepni simulaci na robota, RC auto nebo auto"); return; }
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), (int) (6 * d), (int) (16 * d), 0);
        final android.widget.Spinner sens = new android.widget.Spinner(this);
        sens.setAdapter(new android.widget.ArrayAdapter<String>(this, android.R.layout.simple_spinner_dropdown_item, new String[] { "RTK + optický tok + kolové enkodéry", "RTK + kolové enkodéry (bez PMW3901)", "RTK + optický tok (bez enkodérů)", "Jen RTK" }));
        l.addView(sens);
        final android.widget.CheckBox out = new android.widget.CheckBox(this); out.setText("Výpadky RTK fixu (10 s každých 45 s, první po 25 s)"); out.setChecked(true); l.addView(out);
        final android.widget.CheckBox off = new android.widget.CheckBox(this); off.setText("IMU podvozku nemíří na sever (náhodně otočené gyro)"); off.setChecked(true); l.addView(off);
        android.widget.TextView t = new android.widget.TextView(this); t.setTextColor(0xFFB0BEC5); t.setTextSize(12);
        t.setText("Vozidlo jede samo kódem modulu: na začátku zaměří kurz krátkou rovnou jízdou, pak sleduje trasu. Tok měří o 13 % málo a kola o 4 % víc – fúze je kalibruje z RTK. Ruční řízení přeruší jízdu (Zastavit v plánovači).");
        l.addView(t);
        new AlertDialog.Builder(this).setTitle("Jet podle polohy v simulaci").setView(l)
            .setPositiveButton("Jet", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                java.util.List<Boolean> mk = new java.util.ArrayList<Boolean>(); for (String m : planMk) mk.add(m.length() > 0);
                double io = off.isChecked() ? 30 + new java.util.Random().nextInt(300) : 0;
                sim.gpsSimStart(new java.util.ArrayList<double[]>(plan), mk, sens.getSelectedItemPosition(), out.isChecked(), io);
                planShow();
            } })
            .setNeutralButton("Zastavit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) { sim.gpsSimStop(); } })
            .setNegativeButton("Zrušit", null).show();
    }
    // klikání bodů: 2D mapa shora (posun tahem, dva prsty výška) nebo 3D – klepnutí na zem = nový bod na konec trasy
    private LinearLayout clickBar; private android.widget.TextView clickInfo; private boolean clickMap, clickFence;
    private void buildClickBar(FrameLayout root) {
        clickBar = new LinearLayout(this); clickBar.setOrientation(LinearLayout.HORIZONTAL); clickBar.setBackgroundColor(0xCC0B2418); clickBar.setVisibility(View.GONE);
        clickInfo = new android.widget.TextView(this); clickInfo.setTextColor(Color.WHITE); clickInfo.setTextSize(12); clickInfo.setPadding((int) (8 * d), 0, (int) (8 * d), 0); clickInfo.setGravity(Gravity.CENTER_VERTICAL);
        clickBar.addView(clickInfo, new LinearLayout.LayoutParams(-2, (int) (46 * d)));
        clickBar.addView(pbtn("Hotovo – upravit", new Runnable() { public void run() { planClickEnd(true); } }));
        clickBar.addView(pbtn("↶ Zpět", new Runnable() { public void run() {
            if (clickFence) { if (fenceNew != null && !fenceNew.isEmpty()) fenceNew.remove(fenceNew.size() - 1); sim.postInvalidate(); clickLabel(); return; }
            if (!plan.isEmpty()) { plan.remove(plan.size() - 1); planMk.remove(planMk.size() - 1); } planShow(); clickLabel(); } }));
        clickBar.addView(pbtn("◎ Měření", new Runnable() { public void run() { if (clickFence) return; if (!plan.isEmpty()) { int i = plan.size() - 1; planMk.set(i, planMk.get(i).length() > 0 ? "" : "mereni"); } clickLabel(); } }));
        clickBar.addView(pbtn("2D / 3D", new Runnable() { public void run() { clickMap = !clickMap; sim.mapPickOn(clickMap); clickLabel(); } }));
        clickBar.addView(pbtn("Zrušit", new Runnable() { public void run() { planClickEnd(false); } }));
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(-2, -2, Gravity.BOTTOM | Gravity.CENTER_HORIZONTAL);
        lp.setMargins((int) (8 * d), 0, (int) (8 * d), (int) (8 * d));
        root.addView(hscroll(clickBar), lp);
    }
    private void clickLabel() {
        if (clickInfo == null) return;
        if (clickFence) { java.util.List<double[]> f = fenceNew; clickInfo.setText(String.format(java.util.Locale.US, "%s · %s · %d rohů · %.0f m²", clickMap ? "Mapa 2D" : "Zem 3D", fenceNewAllow ? "povolená oblast" : "zakázaná zóna", f == null ? 0 : f.size(), f == null ? 0 : polyArea(f))); return; }
        int mk = 0; for (String m : planMk) if (m.length() > 0) mk++;
        String last = planMk.isEmpty() ? "" : planMk.get(planMk.size() - 1).length() > 0 ? " · poslední = měření" : "";
        clickInfo.setText(String.format(java.util.Locale.US, "%s · %d bodů · %.0f m · %d měření%s", clickMap ? "Mapa 2D" : "Zem 3D", plan.size(), planLen(), mk, last));
    }
    private void planClick(boolean map) {
        clickMap = map;
        sim.tapSink = new SimBase.TapSink() { public void tap(double e, double n, double la, double lo) {
            if (clickFence) { if (fenceNew != null) fenceNew.add(new double[] { la, lo }); clickLabel(); sim.postInvalidate(); return; }
            plan.add(new double[] { la, lo }); planMk.add(""); planShow(); clickLabel(); sim.postInvalidate();
        } };
        sim.mapPickOn(map);
        ((View) clickBar.getParent()).setVisibility(View.VISIBLE); clickBar.setVisibility(View.VISIBLE); clickLabel();
        if (!clickFence) toast(map ? "Mapa shora: tah = posun, dva prsty = přiblížení, klepnutí = bod trasy" : "Klepni na zem = bod trasy (pohled ovládáš jako obvykle)");
    }
    private void planClickEnd(boolean edit) {
        sim.tapSink = null; sim.mapPickOn(false); clickBar.setVisibility(View.GONE);
        if (clickFence) { fenceClickDone(edit); return; }
        if (edit) { if (plan.size() < 2) toast("Trasa má zatím " + plan.size() + " bod(y) – přidej další v editoru"); planEdit(); }
    }
    private org.json.JSONObject planJson() throws org.json.JSONException {
        org.json.JSONArray a = new org.json.JSONArray();
        for (int i = 0; i < plan.size(); i++) a.put(new org.json.JSONArray().put(plan.get(i)[0]).put(plan.get(i)[1]).put(planMk.get(i)));
        return new org.json.JSONObject().put("name", planName).put("frame", "geo").put("pts", a);
    }
    private void planSaveLocal() {
        try {
            java.io.File f = new java.io.File(planDir(), planName.replaceAll("[^\\p{L}\\p{N}._-]+", "_") + ".json");
            java.io.FileOutputStream o = new java.io.FileOutputStream(f); try { o.write(planJson().toString().getBytes("UTF-8")); } finally { o.close(); }
            toast("Uloženo: MAROS/routes/" + f.getName());
        } catch (Exception e) { toast("Uložení: " + e.getMessage()); }
    }
    private void planOpen() {
        final java.io.File[] fs = planDir().listFiles(new java.io.FilenameFilter() { public boolean accept(java.io.File d, String n) { return n.endsWith(".json"); } });
        if (fs == null || fs.length == 0) { toast("V MAROS/routes zatím žádná trasa"); return; }
        java.util.Arrays.sort(fs); String[] it = new String[fs.length]; for (int i = 0; i < fs.length; i++) it[i] = fs[i].getName().replaceAll("\\.json$", "");
        new AlertDialog.Builder(this).setTitle("Trasy v telefonu").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
            try {
                java.io.FileInputStream in = new java.io.FileInputStream(fs[w]); byte[] b; try { b = new byte[(int) fs[w].length()]; int o = 0, r; while (o < b.length && (r = in.read(b, o, b.length - o)) > 0) o += r; } finally { in.close(); }
                org.json.JSONObject j = new org.json.JSONObject(new String(b, "UTF-8")); org.json.JSONArray a = j.getJSONArray("pts");
                plan.clear(); planMk.clear(); for (int i = 0; i < a.length(); i++) { org.json.JSONArray q = a.getJSONArray(i); plan.add(new double[] { q.getDouble(0), q.getDouble(1) }); planMk.add(q.optString(2, "")); }
                planName = j.optString("name", "plán"); planEdit();
            } catch (Exception e) { toast("Trasa: " + e.getMessage()); }
        } }).show();
    }
    private void planFromModule() {
        api.get("/api/teach", new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
            org.json.JSONArray rs = o != null ? o.optJSONArray("routes") : null;
            if (rs == null || rs.length() == 0) { toast(o == null ? "Modul neodpovídá: " + err : "V modulu zatím žádná trasa"); return; }
            final String[] it = new String[rs.length()]; for (int i = 0; i < it.length; i++) it[i] = rs.optString(i);
            new AlertDialog.Builder(SimActivity.this).setTitle("Trasy v modulu").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, final int w) {
                api.get("/api/teach?route=" + android.net.Uri.encode(it[w]), new RemoteApi.Result() { public void done(org.json.JSONObject r, String e2) {
                    org.json.JSONArray pa = r != null ? r.optJSONArray("pts") : null; if (pa == null) { toast("Trasa: " + e2); return; }
                    java.util.List<double[]> raw = new java.util.ArrayList<double[]>(); java.util.List<String> mks = new java.util.ArrayList<String>(); double[] wv = new double[2];
                    for (int i = 0; i < pa.length(); i++) { org.json.JSONArray q = pa.optJSONArray(i); if (q == null) continue;
                        double la, lo; if (!q.isNull(3) && !Double.isNaN(q.optDouble(3))) { la = q.optDouble(3); lo = q.optDouble(4); } else if (sim.lidar2w(q.optDouble(0), q.optDouble(1), wv)) { la = sim.lat(wv[1]); lo = sim.lon(wv[0]); } else continue;
                        double[] en = sim.en(la, lo); raw.add(new double[] { en[0], en[1], la, lo, i }); mks.add(q.optString(5, "")); }
                    if (raw.size() < 2) { toast("Trasa nemá GPS a SLAM mapa není srovnaná – nejde zobrazit"); return; }
                    plan.clear(); planMk.clear();
                    for (double[] q : simplify(raw, 0.1)) { plan.add(new double[] { q[2], q[3] }); planMk.add(mks.get(raw.indexOf(q))); }
                    planName = it[w]; planEdit();
                } });
            } }).show();
        } });
    }
    private void planUpload(final boolean run) {
        if (plan.size() < 2) { toast("Trasa potřebuje aspoň 2 body"); return; }
        if (module == null) { toast("Modul robota není připojen – trasa zůstává v telefonu (Uložit do telefonu)"); return; }
        String body; try { body = planJson().toString(); } catch (Exception e) { return; }
        api.postJson("/api/teach/upload", body, new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
            if (o == null || !o.optBoolean("ok")) { toast("Nahrání: " + (o != null && o.has("error") ? o.optString("error") : err)); return; }
            final String nm = o.optString("name");
            toast(String.format(java.util.Locale.US, "Trasa „%s“ v modulu: %.0f m%s", nm, o.optDouble("lenM", 0), o.optBoolean("gpsOnly") ? " – pojede podle polohy (RTK / fúze), bez SLAM" : ""));
            if (!run) return;
            java.util.Map<String, String> q = new java.util.HashMap<String, String>(); q.put("repeat", nm); q.put("from", "near"); q.put("scan", "1");
            api.post("/api/nav", q, new RemoteApi.Result() { public void done(org.json.JSONObject r, String e2) {
                org.json.JSONObject nv = r != null ? r.optJSONObject("nav") : null, tt = nv != null ? nv.optJSONObject("teach") : null;
                toast(r == null ? "Modul neodpověděl: " + e2 : r.has("error") ? r.optString("error") : tt != null ? tt.optString("msg") : "Jedu");
            } });
        } });
    }

    /** Trasa z modulu do simulace (podle GPS bodů) a mračno změn posledního průjezdu do MAROS/clouds. */
    private void showTeach(final String name) {
        api.get("/api/teach?route=" + android.net.Uri.encode(name), new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
            if (o == null) { toast("Trasa: " + err); return; }
            org.json.JSONArray pa = o.optJSONArray("pts"); if (pa == null) return;
            java.util.List<double[]> ll = new java.util.ArrayList<double[]>();
            int gpsN = 0, slamN = 0; double[] w = new double[2];
            for (int i = 0; i < pa.length(); i++) {
                org.json.JSONArray q = pa.optJSONArray(i); if (q == null) continue;
                if (!q.isNull(3) && !Double.isNaN(q.optDouble(3))) { ll.add(new double[] { q.optDouble(3), q.optDouble(4) }); gpsN++; }
                else if (sim.lidar2w(q.optDouble(0), q.optDouble(1), w)) { ll.add(new double[] { sim.lat(w[1]), sim.lon(w[0]) }); slamN++; }   // uvnitř bez GPS: přes georeferenci SLAM mapy
            }
            String info;
            if (ll.size() >= 2) {
                cz.maros.phonemodule.RoutePlan r = new cz.maros.phonemodule.RoutePlan(); r.mode = cz.maros.phonemodule.RoutePlan.ROAD; r.profile = "foot"; r.cruise = 1;
                double[] la = new double[ll.size()], lo = new double[ll.size()], al = new double[ll.size()];
                for (int i = 0; i < la.length; i++) { la[i] = ll.get(i)[0]; lo[i] = ll.get(i)[1]; al[i] = Double.NaN; }
                r.wps.add(new cz.maros.phonemodule.RoutePlan.Wp(la[0], lo[0], 0)); r.wps.add(new cz.maros.phonemodule.RoutePlan.Wp(la[la.length - 1], lo[lo.length - 1], 0));
                r.setGeometry(la, lo, al);
                sim.setRoute(r, false);
                info = String.format(java.util.Locale.US, "Trasa „%s“ v simulaci (%.0f m)%s", name, o.optDouble("lenM", 0), slamN > 0 ? (gpsN > 0 ? " · část bez GPS podle SLAM mapy" : " · podle SLAM mapy srovnané s mapou") : "");
            } else info = "Trasa „" + name + "“ nemá GPS body a SLAM mapa ještě není srovnaná s mapou – srovnej ji (Synchronizace → srovnat SLAM), pak se trasa ukáže v simulaci";
            org.json.JSONArray runs = o.optJSONArray("runs");
            if (runs != null && runs.length() > 0) {
                final org.json.JSONObject last = runs.optJSONObject(runs.length() - 1);
                info += "\n" + last.optString("summary");
                if (last.optBoolean("changes")) {
                    final String run = last.optString("run");
                    api.getBytes("/api/teach/ply?route=" + android.net.Uri.encode(name) + "&run=" + run + "&what=changes", new RemoteApi.Bytes() { public void done(byte[] b, String e3) {
                        if (b == null) return;
                        try {
                            java.io.File d = new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/clouds"); d.mkdirs();
                            java.io.File f = new java.io.File(d, name.replaceAll("[^\\p{L}\\p{N}._-]+", "_") + "_" + run + "_zmeny.ply");
                            java.io.FileOutputStream os = new java.io.FileOutputStream(f); try { os.write(b); } finally { os.close(); }
                            toast("Změny z měření uloženy: MAROS/clouds/" + f.getName() + " (zelená přibylo, červená ubylo)");
                        } catch (Exception ex) { toast("Uložení změn: " + ex.getMessage()); }
                    } });
                }
            }
            new AlertDialog.Builder(SimActivity.this).setTitle(name).setMessage(info).setPositiveButton("OK", null).show();
        } });
    }

    private void realNav(String k, String v, final String ok) {
        realManual = false;
        java.util.Map<String, String> q = new java.util.HashMap<String, String>(); q.put(k, v);
        api.post("/api/nav", q, new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) { toast(o != null ? ok : "Modul neodpověděl: " + err); } });
    }
    /** Body mise -> souřadnice SLAM modulu (přes georeferenci). */
    private String realXY(MissionPoints.P p) {
        if (realGeo == null) return null;
        double x0 = realGeo[0], y0 = realGeo[1], la0 = realGeo[2], lo0 = realGeo[3], rot = Math.toRadians(realGeo[4]);
        double de = (p.lon - lo0) * 111320 * Math.cos(Math.toRadians(la0)), dn = (p.lat - la0) * 111320;
        return String.format(java.util.Locale.US, "%.2f,%.2f", x0 + de * Math.cos(rot) - dn * Math.sin(rot), y0 + de * Math.sin(rot) + dn * Math.cos(rot));
    }
    private void realTargets(final boolean single, final boolean loop) {
        if (realGeo == null) {                                   // georeference se ukotví po první poloze SLAM z modulu
            if (++realWait > 12) { realWait = 0; toast("Modul neposílá polohu SLAM – " + (sim.realStatus != null ? sim.realStatus : "zkontroluj spojení")); return; }
            if (realWait == 1) toast("Čekám na polohu SLAM z modulu…");
            h.postDelayed(new Runnable() { public void run() { realTargets(single, loop); } }, 800); return;
        }
        realWait = 0;
        final java.util.List<MissionPoints.P> l = new java.util.ArrayList<MissionPoints.P>();
        for (MissionPoints.P p : sim.points().all()) if (p != misPt) l.add(p);
        if (l.isEmpty()) { toast("Ulož laserem další body (cíle)"); return; }
        String[] it = new String[l.size()]; final boolean[] on = new boolean[l.size()];
        for (int i = 0; i < it.length; i++) it[i] = label(l.get(i));
        if (single) {
            new AlertDialog.Builder(this).setTitle("Reálný robot – cíl").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                realNav("goto", realXY(l.get(w)), "Robot plánuje cestu po SLAM mapě k P" + l.get(w).id);
            } }).show();
            return;
        }
        new AlertDialog.Builder(this).setTitle(loop ? "Reálný robot – hlídka (body v pořadí)" : "Reálný robot – trasa (body v pořadí)").setMultiChoiceItems(it, on, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface di, int w, boolean v) { on[w] = v; }
        }).setPositiveButton("Spustit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            StringBuilder b = new StringBuilder();
            for (int i = 0; i < on.length; i++) if (on[i]) { if (b.length() > 0) b.append(';'); b.append(realXY(l.get(i))); }
            if (b.length() == 0) { toast("Vyber aspoň jeden bod"); return; }
            realManual = false;
            java.util.Map<String, String> q = new java.util.HashMap<String, String>(); q.put("route", b.toString()); q.put("name", (loop ? "Hlídka P" : "Trasa P") + misPt.id); if (loop) q.put("loop", "1");
            api.post("/api/nav", q, new RemoteApi.Result() { public void done(org.json.JSONObject r, String err) { toast(r != null ? (loop ? "Hlídka odeslána – jede navigace modulu" : "Trasa odeslána – jede navigace modulu") : "Odeslání selhalo: " + err); } });
        } }).setNegativeButton("Zrušit", null).show();
    }
    /** Panel operátora reálného modulu (obrazovka, ze které byla simulace otevřena) – simulace zůstává pod ním. */
    private void openRealPanel() {
        android.content.Intent it = new android.content.Intent(this, OperatorActivity.class);
        it.addFlags(android.content.Intent.FLAG_ACTIVITY_REORDER_TO_FRONT); startActivity(it);
    }
    /** Mapa SLAM z modulu -> body stěn / volna v souřadnicích SLAM; nejvýš jednou za 2 s. Mřížka /api/slam/grid, u staršího modulu PNG mapy. */
    private volatile boolean realMapBusy; private long realMapAt; private int realMapSeq = -1, realGridFail; private boolean realGridOld;
    private void realMapFetch(final org.json.JSONObject s) {
        if (realMapBusy || module == null || s == null || android.os.SystemClock.uptimeMillis() - realMapAt < 2000) return;
        realMapBusy = true; realMapAt = android.os.SystemClock.uptimeMillis();
        if (!realGridOld) {
            api.get("/api/slam/grid?cs=0.1", new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
                realMapBusy = false;
                if (o == null || !o.has("w")) { if (o != null || ++realGridFail >= 3) realGridOld = true; return; }                        // starší modul bez mřížky: PNG
                final int w = o.optInt("w"), hh = o.optInt("h"); final String g = o.optString("g", "");
                if (w <= 0 || hh <= 0 || g.length() != w * hh) return;
                if (o.optInt("seq", -2) == realMapSeq) return; realMapSeq = o.optInt("seq", -2);
                final double x0 = o.optDouble("x0"), y0 = o.optDouble("y0"), cs = o.optDouble("cs", 0.1);
                new Thread("sim-slam-grid") { public void run() {
                    int no = 0, nf = 0; for (int i = 0; i < g.length(); i++) { char ch = g.charAt(i); if (ch == '2') no++; else if (ch == '1') nf++; }
                    float[] ox = new float[no], oy = new float[no], fx = new float[(nf + 1) / 2 + 1], fy = new float[fx.length]; int a = 0, b = 0, kf = 0;
                    for (int j = 0; j < hh; j++) for (int i = 0; i < w; i++) { char ch = g.charAt(j * w + i);
                        if (ch == '2') { ox[a] = (float) (x0 + (i + 0.5) * cs); oy[a++] = (float) (y0 + (j + 0.5) * cs); }
                        else if (ch == '1' && (kf++ & 1) == 0 && b < fx.length) { fx[b] = (float) (x0 + (i + 0.5) * cs); fy[b++] = (float) (y0 + (j + 0.5) * cs); } }
                    if (sim != null) sim.setRealMap(ox, oy, java.util.Arrays.copyOf(fx, b), java.util.Arrays.copyOf(fy, b));
                } }.start();
            } });
            return;
        }
        final org.json.JSONObject bd = s.optJSONObject("bounds"); if (bd == null) { realMapBusy = false; return; }
        final double x0 = bd.optDouble("x0"), x1 = bd.optDouble("x1"), y0 = bd.optDouble("y0"), y1 = bd.optDouble("y1"); final String url = module + "/api/slam/map.png";
        new Thread("sim-slam-map") { public void run() {
            try {
                java.net.HttpURLConnection c = (java.net.HttpURLConnection) new java.net.URL(url).openConnection(); c.setConnectTimeout(3000); c.setReadTimeout(5000);
                android.graphics.Bitmap bm; try { bm = android.graphics.BitmapFactory.decodeStream(c.getInputStream()); } finally { c.disconnect(); }
                if (bm == null) return;
                int w = bm.getWidth(), hh = bm.getHeight(); if ((long) w * hh > 6000000) return;
                int[] px = new int[w * hh]; bm.getPixels(px, 0, w, 0, 0, w, hh); bm.recycle();
                double sx = (x1 - x0) / w, sy = (y1 - y0) / hh;                          // PNG je zvětšený a vyhlazený: měřítko z mezí mapy, barvy s tolerancí
                int step = Math.max(1, (int) Math.round(0.1 / Math.max(1e-3, sx))), no = 0, nf = 0;
                float[] ox = new float[px.length / (step * step) + 1], oy = new float[ox.length], fx = new float[ox.length], fy = new float[ox.length]; int kf = 0;
                for (int y = 0; y < hh; y += step) for (int x = 0; x < w; x += step) {
                    int p = px[y * w + x], r = (p >> 16) & 255, gg = (p >> 8) & 255, bb = p & 255;
                    float wx = (float) (x0 + (x + 0.5) * sx), wy = (float) (y1 - (y + 0.5) * sy);
                    boolean wall = (bb > 150 && gg > 110 && r < 90) || (Math.abs(r - 74) < 14 && Math.abs(gg - 83) < 14 && Math.abs(bb - 91) < 14);
                    boolean free = Math.abs(r - 39) < 10 && Math.abs(gg - 53) < 10 && Math.abs(bb - 47) < 10;
                    if (wall) { ox[no] = wx; oy[no++] = wy; } else if (free && (kf++ & 1) == 0) { fx[nf] = wx; fy[nf++] = wy; }
                }
                if (sim != null) sim.setRealMap(java.util.Arrays.copyOf(ox, no), java.util.Arrays.copyOf(oy, no), java.util.Arrays.copyOf(fx, nf), java.util.Arrays.copyOf(fy, nf));
            } catch (Throwable ignored) {
            } finally { realMapBusy = false; }
        } }.start();
    }
    private static float[] pts(org.json.JSONArray a) {
        if (a == null) return new float[0];
        float[] o = new float[a.length() * 2]; int k = 0;
        for (int i = 0; i < a.length(); i++) { org.json.JSONArray q = a.optJSONArray(i); if (q == null) continue; o[k++] = (float) q.optDouble(0); o[k++] = (float) q.optDouble(1); }
        return java.util.Arrays.copyOf(o, k);
    }
    private void vrBarShow() {
        boolean on = sim != null && sim.vr != null && (sim.mode == SimView.ROBOT || (sim.vr.car && sim.mode == SimView.RC));
        if (vrBar != null) vrBar.setVisibility(on ? View.VISIBLE : View.GONE);
    }
    /** Panel operátora (skutečná obrazovka Operátor) připojený na virtuální modul: simulovaná data, video kamery robota, řízení. */
    private boolean vpanel;
    private void openVirtualPanel() {
        if (sim.vr == null) { toast("Nejdřív spusť misi virtuálního robota"); return; }
        try { VirtualModule.get().start(sim); }
        catch (Exception e) { toast("Virtuální modul se nespustil: " + e.getMessage()); return; }
        vpanel = true; h.removeCallbacks(vmTick); h.post(vmTick);
        android.content.Intent it = new android.content.Intent(this, OperatorActivity.class); it.putExtra("virtual", true);
        startActivity(it);
    }
    /** 10× za s: stav virtuálního modulu; když je simulace schovaná pod panelem, běží fyzika a robot odsud. */
    private final Runnable vmTick = new Runnable() { public void run() {
        if (!started || sim == null) return;
        VirtualModule vm = VirtualModule.get();
        if (!vm.running()) return;
        try { if (!resumed) sim.tickHidden(); vm.tick(); } catch (Throwable ignored) { }
        h.postDelayed(this, resumed ? 100 : 40);
    } };

    private void buildSyncBar(FrameLayout root) {
        syncBar = new LinearLayout(this); syncBar.setOrientation(LinearLayout.HORIZONTAL); syncBar.setBackgroundColor(0xCC0B1A12); syncBar.setVisibility(View.GONE);
        syncBar.addView(pbtn("Komponenty", new Runnable() { public void run() { syncChoose(); } }));
        syncBar.addView(pbtn("Sever z mapy", new Runnable() { public void run() { syncNorth(); } }));
        syncBar.addView(pbtn("Zapsat GPS", new Runnable() { public void run() { syncGps(); } }));
        syncBar.addView(pbtn("Odometrie", new Runnable() { public void run() { syncOdo(); } }));
        syncBar.addView(pbtn("SLAM sync", new Runnable() { public void run() {
            if (sync.point.type != 3 && sync.point.type != 4) { toast("SLAM sync jen v bodu Synchronizace / Start"); return; }
            sim.alignStart(sync.point); syncBar.setVisibility(View.GONE); alignBar.setVisibility(View.VISIBLE); updateAlignLabels(); } }));
        syncBar.addView(pbtn("Tabulka", new Runnable() { public void run() { syncTable(); } }));
        syncBar.addView(pbtn("Konec", new Runnable() { public void run() { syncStop(); } }));
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(-1, -2, Gravity.TOP | Gravity.CENTER_HORIZONTAL);
        lp.setMargins((int) (8 * d), (int) (6 * d), (int) (8 * d), 0);
        root.addView(hscroll(syncBar), lp);
    }
    /** Živá data pro synchronizaci (každých 0,5 s): stav modulu, odometrie podvozku, telefon operátora. Uzly jdou z pollModule. */
    private void pollSync() {
        if (sync == null || !sync.active || module == null) return;
        sync.feedOperator(sim.opPos, sim.opLat, sim.opLon, sim.opValid, sim.opYaw);
        if (syncPolling) return;
        syncPolling = true;
        api.get("/api/status", new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
            if (o != null && sync != null) sync.feedStatus(module, "", o);
            api.get("/api/chassis", new RemoteApi.Result() { public void done(org.json.JSONObject c, String e2) {
                syncPolling = false;
                if (c != null && sync != null) sync.feedChassis(module, c);
            } });
        } });
    }
    // ---- dveře v modelu domu: klepnutí = otevřít / zavřít, podržení = nastavení (pant, směr, úhel)
    private void doorUiInit() {
        sim.doorUi = new SimView.DoorUi() { public void door(final Props.Prop q, final PropDoors.Door d, boolean longPress, final double vx, final double vy) {
            if (!longPress && d.set) { sim.doorToggle(q, d); toast(Math.abs(d.angle) > 0.5 ? String.format(java.util.Locale.US, "Dveře otevřeny na %.0f°", Math.abs(d.angle)) : "Dveře zavřeny"); return; }
            doorDialog(q, d, vx, vy);
        } };
    }
    private void doorDialog(final Props.Prop q, final PropDoors.Door d, final double vx, final double vy) {
        String[] it = { "Pravé – otvírat od sebe", "Pravé – otvírat k sobě", "Levé – otvírat od sebe", "Levé – otvírat k sobě",
            String.format(java.util.Locale.US, "Úhel otevření… (teď %.0f°)", d.openDeg), Math.abs(d.angle) > 0.5 ? "Zavřít" : "Otevřít" };
        new AlertDialog.Builder(this).setTitle(String.format(java.util.Locale.US, "Dveře %.2f × %.2f m", d.width(), d.z1 - d.z0)).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface di, int w) {
                if (w <= 3) { PropDoors.configure(d, w <= 1, w % 2 == 0, vx, vy); sim.doorSet(q, d, d.openDeg); toast("Nastaveno – klepnutím na dveře otevřeš / zavřeš"); }
                else if (w == 4) floatDialog("Úhel otevření [°] (0 = zavřeno, max 180)", d.openDeg, new FSet() { public void set(double v) {
                    d.openDeg = clampD(v, 0, 180); if (!d.set) PropDoors.configure(d, true, true, vx, vy); sim.doorSet(q, d, d.openDeg); } });
                else { if (!d.set) PropDoors.configure(d, true, true, vx, vy); sim.doorToggle(q, d); }
            }
        }).show();
    }
    // ============================================================ místo startu / přesunu: bod zájmu, mapa, adresa, GPS
    private interface LL { void at(double lat, double lon, double hdg); }
    /** Výběr místa; po výběru se zavolá cb (lat, lon, směr nebo NaN). keepHere = nabídnout „pokračovat zde“. */
    private void placeDialog(final boolean keepHere, final LL cb) {
        final java.util.List<String> it = new java.util.ArrayList<String>();
        if (keepHere) it.add("Pokračovat ve stejné pozici");
        it.add("Uložený bod zájmu…"); it.add("Vybrat bod na mapě"); it.add("Hledat ulici / adresu…");
        if (hasGps) it.add("Moje poloha (GPS telefonu)");
        it.add("Uložit toto místo jako bod zájmu");
        new AlertDialog.Builder(this).setTitle("Místo").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            String s = it.get(w);
            if (s.startsWith("Pokračovat")) { cb.at(Double.NaN, Double.NaN, Double.NaN); return; }
            if (s.startsWith("Uložený")) poiDialog(cb);
            else if (s.startsWith("Vybrat")) sim.pickStart(new SimView.PickUi() { public void picked(double la, double lo) { cb.at(la, lo, Double.NaN); } });
            else if (s.startsWith("Hledat")) addressDialog(cb);
            else if (s.startsWith("Moje")) {
                android.location.Location l = null;
                try { l = lm.getLastKnownLocation(android.location.LocationManager.GPS_PROVIDER); } catch (Throwable ignored) { }
                try { if (l == null) l = lm.getLastKnownLocation(android.location.LocationManager.NETWORK_PROVIDER); } catch (Throwable ignored) { }
                if (l == null) toast("Poloha telefonu zatím není"); else cb.at(l.getLatitude(), l.getLongitude(), Double.NaN);
            } else {
                final EditText e = new EditText(SimActivity.this); e.setHint("název bodu");
                new AlertDialog.Builder(SimActivity.this).setTitle("Uložit bod zájmu").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int k) {
                    double[] here = sim.poiHere(); MissionPoints.P p = sim.points().add(0, here[0], here[1], 0, 0, 0);
                    p.name = e.getText().toString().trim(); sim.points().setHeading(p, sim.fig && sim.figCtl ? sim.figYaw : sim.posHdg(), sim.slots());
                    toast("Uloženo P" + p.id + (p.name.length() > 0 ? " " + p.name : ""));
                } }).setNegativeButton("Zrušit", null).show();
            }
        } }).show();
    }
    /** Body zájmu: body mise (laser, uložená místa) a body v modelech domů. */
    private void poiDialog(final LL cb) {
        final java.util.List<double[]> ll = new java.util.ArrayList<double[]>(); final java.util.List<String> nm = new java.util.ArrayList<String>();
        for (MissionPoints.P p : sim.points().all()) { ll.add(new double[] { p.lat, p.lon, p.hasHdg() ? p.hdg : Double.NaN }); nm.add("P" + p.id + " " + MissionPoints.TYPE[p.type] + (p.name.length() > 0 ? " – " + p.name : "")); }
        try {
            for (Props.Prop q : sim.props()) {
                if (!q.placed()) continue;
                ll.add(new double[] { q.lat, q.lon, Double.NaN }); nm.add("Dům: " + q.name);
                for (Props.Poi pi : q.pois) { double[] g = q.toLL(pi.x, pi.y); ll.add(new double[] { g[0], g[1], Double.NaN }); nm.add("  " + q.name + ": " + pi.name); }
            }
        } catch (Throwable ignored) { }
        if (ll.isEmpty()) { toast("Zatím žádné body zájmu – ulož místo nebo bod laserem"); return; }
        new AlertDialog.Builder(this).setTitle("Bod zájmu").setItems(cz.maros.phonemodule.compat.Look.items(nm.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            double[] q = ll.get(w); cb.at(q[0], q[1], q[2]);
        } }).show();
    }
    private void addressDialog(final LL cb) {
        final EditText e = new EditText(this); e.setHint("ulice, číslo, obec"); e.setText(mp.getString("sim.lastAddr", ""));
        new AlertDialog.Builder(this).setTitle("Hledat ulici / adresu").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Hledat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            String q = e.getText().toString().trim(); if (q.length() == 0) return;
            mp.edit().putString("sim.lastAddr", q).apply();
            toast("Hledám…");
            Router.search(q, sim.posLat(), sim.posLon(), new Router.Found() { public void found(final java.util.List<Router.Place> l, final String err) {
                runOnUiThread(new Runnable() { public void run() {
                    if (l == null || l.isEmpty()) { toast(err != null ? "Hledání: " + err + " (potřebuje internet)" : "Nic nenalezeno"); return; }
                    String[] it = new String[l.size()];
                    for (int i = 0; i < it.length; i++) it[i] = l.get(i).name + (l.get(i).detail != null && l.get(i).detail.length() > 0 ? "\n" + l.get(i).detail : "");
                    new AlertDialog.Builder(SimActivity.this).setTitle("Nalezeno").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int k) {
                        cb.at(l.get(k).lat, l.get(k).lon, Double.NaN);
                    } }).show();
                } });
            } });
        } }).setNegativeButton("Zrušit", null).show();
    }
    private final LL moveHere = new LL() { public void at(double la, double lo, double h) { if (!Double.isNaN(la)) { sim.moveTo(la, lo, h); toast("Přesunuto"); } } };

    // ============================================================ Level 3: průvodce startem mise
    private static final String[] VEH = { "Robot", "Dron", "RC auto", "RC letadlo", "RC vrtulník" };
    private static final int[] VEH_MODE = { SimView.ROBOT, SimView.DRONE, SimView.RC, SimView.PLANE, SimView.HELI };
    private int vehRc(int v) { return v == 3 ? mp.getInt("sim.rcPlane", SimView.RC_BIXLER) : v == 4 ? mp.getInt("sim.rcHeli", SimView.RC_TREX450) : 0; }
    private static final String[] COMPS = { "LiDAR Bridge", "Phone modul", "Podvozek (chassis)" };
    private static final String[] COMPS_CAR = { "LiDAR Bridge", "Phone modul", "Podvozek RC auta (ESC + servo, IMU, optical flow)" };
    private MissionPoints.P misPt; private int misVeh; private boolean[] misComp = { true, true, true }; private boolean misReal;

    private void missionWizard() {
        final java.util.List<MissionPoints.P> l = new java.util.ArrayList<MissionPoints.P>();
        MissionPoints.P stP = null, syP = null;
        for (MissionPoints.P p : sim.points().all()) { if (p.type == 3 || p.type == 4) l.add(p); if (p.type == 4 && stP == null) stP = p; if (p.type == 3 && p.hasHdg() && syP == null) syP = p; }
        if (l.isEmpty()) { toast("Nejdřív laserem ulož bod Synchronizace nebo Start mise"); return; }
        final MissionPoints.P fStart = stP, fSync = syP;
        final boolean combo = fStart != null && fSync != null && module != null;     // reálný prostředek: nejdřív srovnat v bodu synchronizace, pak start
        final String[] it = new String[l.size() + (combo ? 1 : 0)];
        int k = 0;
        if (combo) it[k++] = "▶ Synchronizovat v " + label(fSync) + ", pak start z " + label(fStart);
        for (MissionPoints.P p : l) it[k++] = label(p);
        new AlertDialog.Builder(this).setTitle("Mise 1/5 – bod startu").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            if (combo && w == 0) { misPt = fStart; syncAt(fSync, true); return; }
            misPt = l.get(w - (combo ? 1 : 0)); missionVehicle();
        } }).show();
    }
    private void missionVehicle() {
        int def = misPt.type == 4 ? Math.max(0, java.util.Arrays.asList(SimView.VEH_NAME).indexOf(SimView.VEH_NAME[misPt.vehicle])) : 0;
        // VEH_NAME z bodu: Robot, RC auto, RC letadlo, RC vrtulník, Dron -> pořadí průvodce
        int[] map = { 0, 2, 3, 4, 1 };
        final int pre = misPt.type == 4 && misPt.vehicle >= 0 && misPt.vehicle < map.length ? map[misPt.vehicle] : 0;
        new AlertDialog.Builder(this).setTitle("Mise 2/5 – prostředek (bod: " + VEH[pre] + ")").setSingleChoiceItems(VEH, pre, null)
            .setPositiveButton("Dál", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                misVeh = ((AlertDialog) di).getListView().getCheckedItemPosition(); if (misVeh < 0) misVeh = pre;
                if (misVeh == 0 || misVeh == 2) missionComponents();
                else if (misVeh == 3 || misVeh == 4) missionModel();
                else missionPrepare();
            } }).setNegativeButton("Zrušit", null).show();
    }
    /** RC model: typ letadla / vrtulníku (uloží se jako výchozí i pro nastavení simulace). */
    private void missionModel() {
        final boolean pl = misVeh == 3;
        String[] it = pl ? new String[] { "Bixler 2 (start z ruky)", "Toro 300 – české samokřídlo, silný brushless (z ruky)", "F4U Corsair (z dráhy nebo z ruky)" }
                : new String[] { "T-Rex 450 – stabilizace", "T-Rex 450 – 3D", "T-Rex 250 – stabilizace", "T-Rex 250 – 3D" };
        new AlertDialog.Builder(this).setTitle(pl ? "Mise – RC letadlo" : "Mise – RC vrtulník").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            if (pl) mp.edit().putInt("sim.rcPlane", w + 1).commit();
            else { mp.edit().putInt("sim.rcHeli", w >= 2 ? SimView.RC_TREX250 : SimView.RC_TREX450).putBoolean("sim.heli3d", w % 2 == 1).commit(); sim.heli3D = w % 2 == 1; }
            missionPrepare();
        } }).show();
    }
    private void missionComponents() {
        new AlertDialog.Builder(this).setTitle(misVeh == 2 ? "Mise 3/5 – komponenty RC auta" : "Mise 3/5 – komponenty robota").setMultiChoiceItems(misVeh == 2 ? COMPS_CAR : COMPS, misComp, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface di, int w, boolean v) { misComp[w] = v; }
        }).setPositiveButton("Dál", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { missionPrepare(); } }).setNegativeButton("Zrušit", null).show();
    }
    /** Model na bod ve směru bodu, na zemi; letadlo: dráha / z ruky. */
    private void missionPrepare() {
        if (sim.placeActive) { sim.placeActive = false; placeBar.setVisibility(View.GONE); pMeasure.setVisibility(View.GONE); }
        sim.followReal = false; realManual = false; realEnd();
        sim.prepareAt(VEH_MODE[misVeh], vehRc(misVeh), misPt.lat, misPt.lon, misPt.hasHdg() ? misPt.hdg : Double.NaN, misPt.alt);   // na podlahu u bodu (i v domě)
        if (weapons != null) weapons.setVisibility(View.GONE);
        if (misVeh == 3 && !sim.rcHasGear()) { sim.runway = null; pendingHand = true; toast(sim.modeName() + " nemá podvozek – start z ruky operátora"); missionMode(); return; }
        if (misVeh == 3) {
            new AlertDialog.Builder(this).setTitle("RC letadlo – start").setItems(new String[] { "Ze startovací dráhy (vypočítat v terénu)", "Z ruky" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                if (w == 0) {
                    double[] rw = sim.planRunway(sim.posLonE(), sim.posLatN(), misPt.hasHdg() ? misPt.hdg : Double.NaN);
                    if (rw == null) { toast("Dráhu se nepodařilo spočítat"); missionMode(); return; }
                    sim.runwayStart(rw);
                    toast(String.format(java.util.Locale.US, rw[5] > 0 ? "Dráha %.0f m ve směru %.0f° je volná" : "Volná dráha není – nejlepší směr %.0f°… volných jen %.0f m", rw[5] > 0 ? rw[3] : rw[2], rw[5] > 0 ? rw[2] : rw[6]));
                } else sim.runway = null;
                pendingHand = w == 1;
                missionMode();
            } }).show();
            return;
        }
        missionMode();
    }
    private boolean pendingHand;
    private void missionMode() {
        String[] it = { "Jen simulace – plně virtuální, podle skutečného algoritmu", "Synchronizace s reálným prostředkem v reálném čase" };
        new AlertDialog.Builder(this).setTitle("Mise 4/5 – " + VEH[misVeh] + " připraven na P" + misPt.id).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            misReal = w == 1;
            if (misReal && module == null) { toast("Modul není připojen – synchronizace s reálným prostředkem nejde, pokračuji virtuálně"); misReal = false; }
            missionRun();
        } }).show();
    }
    private void missionRun() {
        if ((misVeh == 0 || misVeh == 2) && !misReal) { virtualRobotRun(); return; }
        if ((misVeh == 0 || misVeh == 2) && misReal) { realRobotRun(); return; }
        String[] it = { "Spustit misi / algoritmus (trasa přes body)", "Ruční řízení" };
        new AlertDialog.Builder(this).setTitle("Mise 5/5 – spuštění").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            if (w == 1) startManual(); else missionTargets();
        } }).show();
    }
    /** Reálný robot / auto přes modul: autonomní režimy navigace modulu, SLAM a sken z modulu v simulaci, panel operátora. */
    private void realRobotRun() {
        realBegin(); h.removeCallbacks(realDrive);
        String[] it = { "Automatické SLAM mapování (průzkum)", "Zmapovat a uklidit (vysavač)", "Na bod mise", "Trasa přes body", "Hlídka dokola přes body", "Ruční řízení (SLAM mapuje)", "Panel operátora (reálný modul)" };
        new AlertDialog.Builder(this).setTitle("Mise 5/5 – reálný " + VEH[misVeh] + " (SLAM + navigace modulu)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            if (w == 0) realNav("explore", "1", "Automatické SLAM mapování – SLAM mapa z modulu se kreslí živě");
            else if (w == 1) realNav("mission", "mapvacuum", "Zmapovat a uklidit – jede navigace modulu");
            else if (w == 2) realTargets(true, false);
            else if (w == 3) realTargets(false, false);
            else if (w == 4) realTargets(false, true);
            else if (w == 5) { realManual = true; h.post(realDrive); toast("Ruční řízení reálného robota – SLAM v modulu mapuje"); }
            else openRealPanel();
        } }).setNegativeButton("Později (lišta nahoře)", null).show();
    }
    /** Plně virtuální robot: skutečný SLAM a navigace modulu, simulovaný LiDAR Bridge a podvozek. */
    private void virtualRobotRun() {
        final SimView.VRobot r = sim.vrStart(misComp[0], misComp[1], misComp[2], misVeh == 2);
        vrBarShow();
        if (!misComp[0]) toast("Bez LiDAR Bridge nemá SLAM skeny – robot nebude vědět, kde je");
        if (!misComp[1]) toast("Bez Phone modulu neběží SLAM navigace – jen ruční řízení podvozku");
        String[] it = { "Automatické SLAM mapování (průzkum)", "Na bod mise", "Trasa přes body", "Hlídka dokola přes body", "Ruční řízení (SLAM mapuje)" };
        new AlertDialog.Builder(this).setTitle(misVeh == 2 ? "Mise 5/5 – virtuální RC auto (lidar, SLAM, navigace modulu, optical flow)" : "Mise 5/5 – virtuální robot (SLAM + navigace modulu)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            if (w == 0) { h.postDelayed(new Runnable() { public void run() { r.explore(); } }, 1200); toast("Průzkum začne po prvních skenech – SLAM mapa se kreslí živě (červeně stěny, zeleně volno)"); }
            else if (w == 4) { r.task = "ruční řízení"; toast("Ruční řízení – SLAM mapuje za jízdy"); }
            else vrTargets(r, w == 1, w == 3);
        } }).show();
    }
    private void vrTargets(final SimView.VRobot r, final boolean single, final boolean loop) {
        final java.util.List<MissionPoints.P> l = new java.util.ArrayList<MissionPoints.P>();
        for (MissionPoints.P p : sim.points().all()) if (p != misPt) l.add(p);
        if (l.isEmpty()) { toast("Ulož laserem další body (cíle)"); return; }
        String[] it = new String[l.size()]; final boolean[] on = new boolean[l.size()];
        for (int i = 0; i < it.length; i++) it[i] = label(l.get(i));
        if (single) {
            new AlertDialog.Builder(this).setTitle("Cíl").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                final double[] g = sim.world(l.get(w).lat, l.get(w).lon);
                h.postDelayed(new Runnable() { public void run() { r.goTo(g[0], g[1]); } }, 1200);
                toast("Robot plánuje cestu po SLAM mapě k P" + l.get(w).id);
            } }).show();
            return;
        }
        new AlertDialog.Builder(this).setTitle(loop ? "Hlídka – body (v pořadí)" : "Trasa – body (v pořadí)").setMultiChoiceItems(it, on, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface di, int w, boolean v) { on[w] = v; }
        }).setPositiveButton("Spustit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            final java.util.List<double[]> pts = new java.util.ArrayList<double[]>();
            for (int i = 0; i < on.length; i++) if (on[i]) pts.add(sim.world(l.get(i).lat, l.get(i).lon));
            if (pts.isEmpty()) { toast("Vyber aspoň jeden bod"); return; }
            h.postDelayed(new Runnable() { public void run() { r.route(pts, loop); } }, 1200);
        } }).setNegativeButton("Zrušit", null).show();
    }

    private void startManual() {
        if (misReal) { if (misVeh == 0 || misVeh == 2) realBegin(); sim.followReal = true; realManual = true; h.post(realDrive); toast(VEH[misVeh] + ": ruční řízení reálného prostředku – páčky jedou s ním, simulace ukazuje jeho skutečnou polohu"); }
        else { if (pendingHand) sim.handLaunch(misPt.hasHdg() ? misPt.hdg : Double.NaN); toast(VEH[misVeh] + ": ruční řízení v simulaci"); }
        pendingHand = false;
    }
    /** Mise = trasa přes vybrané body (v pořadí). Virtuálně: autopilot simulace s RouteFollower (sledování trasy jako v modulu); reálně: navigace modulu. */
    private void missionTargets() {
        final java.util.List<MissionPoints.P> l = new java.util.ArrayList<MissionPoints.P>();
        for (MissionPoints.P p : sim.points().all()) if (p != misPt) l.add(p);
        if (l.isEmpty()) { toast("Pro misi ulož další body (cíle) – zatím ruční řízení"); startManual(); return; }
        String[] it = new String[l.size()]; final boolean[] on = new boolean[l.size()];
        for (int i = 0; i < it.length; i++) it[i] = label(l.get(i));
        new AlertDialog.Builder(this).setTitle("Mise – body trasy (v pořadí seznamu)").setMultiChoiceItems(it, on, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface di, int w, boolean v) { on[w] = v; }
        }).setPositiveButton("Spustit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            java.util.List<double[]> pts = new java.util.ArrayList<double[]>();
            pts.add(new double[] { misPt.lat, misPt.lon });
            for (int i = 0; i < on.length; i++) if (on[i]) pts.add(new double[] { l.get(i).lat, l.get(i).lon });
            if (pts.size() < 2) { toast("Vyber aspoň jeden cíl"); return; }
            if (misReal) realMission(pts); else virtualMission(pts);
        } }).setNegativeButton("Zrušit", null).show();
    }
    private void virtualMission(java.util.List<double[]> pts) {
        boolean air = misVeh == 1 || misVeh == 3 || misVeh == 4;
        cz.maros.phonemodule.RoutePlan r = new cz.maros.phonemodule.RoutePlan();
        r.mode = air ? cz.maros.phonemodule.RoutePlan.AIR : cz.maros.phonemodule.RoutePlan.ROAD; r.profile = "foot";
        r.cruise = misVeh == 0 ? 0.5 : misVeh == 2 ? 4 : misVeh == 3 ? 14 : misVeh == 4 ? 6 : 5;
        double alt = misVeh == 3 ? 40 : air ? 20 : Double.NaN;
        int n = (pts.size() - 1) * 20 + 1;
        double[] la = new double[n], lo = new double[n], al = new double[n]; int k = 0;
        for (int i = 0; i + 1 < pts.size(); i++) for (int j = 0; j < 20; j++) { double t = j / 20.0; la[k] = pts.get(i)[0] + (pts.get(i + 1)[0] - pts.get(i)[0]) * t; lo[k] = pts.get(i)[1] + (pts.get(i + 1)[1] - pts.get(i)[1]) * t; al[k++] = alt; }
        la[k] = pts.get(pts.size() - 1)[0]; lo[k] = pts.get(pts.size() - 1)[1]; al[k] = alt;
        for (double[] q : pts) r.wps.add(new cz.maros.phonemodule.RoutePlan.Wp(q[0], q[1], Double.isNaN(alt) ? 0 : alt));
        r.setGeometry(la, lo, al);
        if (pendingHand) sim.handLaunch(misPt.hasHdg() ? misPt.hdg : Double.NaN);
        pendingHand = false;
        sim.setRoute(r, true);
        toast(String.format(java.util.Locale.US, "Mise: %d bodů, %.0f m – autopilot (páčky ho přeruší)", pts.size(), r.dist));
    }
    /** Reálný robot: body přes georeferenci SLAM (z modulu, jinak automaticky z bodu startu) do souřadnic SLAM a navigace modulu (/api/nav route). */
    private void realMission(final java.util.List<double[]> pts) {
        if (misVeh != 0) { toast("Reálná mise zatím jen pro robota – ruční řízení"); startManual(); return; }
        realBegin();
        realMissionSend(pts, 0);
    }
    private void realMissionSend(final java.util.List<double[]> pts, final int tries) {
        if (realGeo == null) {                                   // georeference ještě není: počkat na první polohu SLAM z modulu
            if (tries > 20) { toast("Robot neposílá polohu SLAM – misi nejde poslat (" + (sim != null && sim.realStatus != null ? sim.realStatus : "modul neodpovídá") + ")"); return; }
            h.postDelayed(new Runnable() { public void run() { realMissionSend(pts, tries + 1); } }, 500);
            return;
        }
        double x0 = realGeo[0], y0 = realGeo[1], la0 = realGeo[2], lo0 = realGeo[3], rot = Math.toRadians(realGeo[4]);
        StringBuilder b = new StringBuilder();
        for (int i = 1; i < pts.size(); i++) {
            double de = (pts.get(i)[1] - lo0) * 111320 * Math.cos(Math.toRadians(la0)), dn = (pts.get(i)[0] - la0) * 111320;
            double vx = de * Math.cos(rot) - dn * Math.sin(rot), vy = de * Math.sin(rot) + dn * Math.cos(rot);     // inverze SLAM -> svět
            if (b.length() > 0) b.append(';');
            b.append(String.format(java.util.Locale.US, "%.2f,%.2f", x0 + vx, y0 + vy));
        }
        java.util.Map<String, String> q = new java.util.HashMap<String, String>(); q.put("route", b.toString()); q.put("name", "Mise P" + misPt.id);
        api.post("/api/nav", q, new RemoteApi.Result() { public void done(org.json.JSONObject r, String err) { toast(r != null ? "Mise odeslána robotu – jede navigace modulu" : "Odeslání mise selhalo: " + err); } });
    }
    // ---- reálný robot: georeference, stav LiDAR Bridge / SLAM, živý sken v simulaci
    private double[] realGeo; private String realGeoSrc = ""; private boolean realSlamStarted;
    /** Start synchronizace s reálným robotem: živý sken lidaru v simulaci, georeference se najde sama (modul, jinak bod startu). */
    private void realBegin() {
        realTrailsReset();
        sim.followReal = true; realGeo = null; realGeoSrc = ""; realSlamStarted = false;
        if (realBar != null) realBar.setVisibility(View.VISIBLE);
        sim.lidarShow = true; sim.realStatus = module != null && module.contains("127.0.0.1") ? "Simulace je připojená k VIRTUÁLNÍMU modulu – připoj panel operátora k reálnému modulu" : "Čekám na modul…";
        sim.setGeo(null);
    }
    private void realEnd() {
        if (sim == null || sim.realStatus == null) { realSwLabel(); return; }
        realMapSeq = -1; sim.realStatus = null; sim.lidarShow = false; sim.setRealTrails(new float[0], new float[0]); sim.setRealInfo(new String[0]); realGeo = null; sim.loadGeo(); sim.setRealMap(new float[0], new float[0], new float[0], new float[0]); sim.setRealNav(new float[0], new float[0]);
        if (realBar != null) realBar.setVisibility(View.GONE);
        realSwLabel();
    }
    private static double[] geoArr(org.json.JSONObject o) {
        if (o == null || !o.has("x0") || !o.has("rot")) return null;
        return new double[] { o.optDouble("x0"), o.optDouble("y0"), o.optDouble("lat"), o.optDouble("lon"), o.optDouble("rot") };
    }
    /** Stav reálného spojení: modul, LiDAR Bridge (skeny do modulu), SLAM; SLAM se spustí sám, georeference se ukotví v bodu startu. */
    private void realLink(org.json.JSONObject s, org.json.JSONObject st) {
        if (sim == null) return;
        String m;
        if (module != null && module.contains("127.0.0.1")) m = "Simulace je připojená k VIRTUÁLNÍMU modulu – v panelu operátora připoj reálný modul a otevři simulaci znovu";
        else if (s == null && st == null) m = "Modul " + module + " neodpovídá";
        else {
            org.json.JSONObject li = st != null ? st.optJSONObject("lidar") : null;
            if (li == null) m = "LiDAR Bridge neposílá do modulu žádné skeny (UDP 4213) – bridge a modul musí být ve stejné Wi-Fi, bridge najde modul podle jeho beaconu (UDP 4210)";
            else if (li.optLong("ageMs") > 2000) m = String.format(java.util.Locale.US, "LiDAR Bridge: poslední sken před %.0f s (%s) – zkontroluj napájení / Wi-Fi bridge", li.optLong("ageMs") / 1000.0, li.optString("from"));
            else {
                m = String.format(java.util.Locale.US, "LiDAR %s %.1f Hz", li.optString("srcName", "Bridge"), li.optDouble("hz"));
                if (s != null && !s.optBoolean("running", true)) {
                    m += " · SLAM neběží";
                    if (!realSlamStarted) { realSlamStarted = true; java.util.Map<String, String> q = new java.util.HashMap<String, String>(); q.put("run", "1"); api.post("/api/slam", q, null); toast("SLAM v modulu spuštěn"); }
                } else if (s != null) m += String.format(java.util.Locale.US, " · SLAM %d skenů, přijato %.0f %%", s.optInt("scans"), s.optDouble("acceptPct"));
                if (realGeo != null) m += " · " + realGeoSrc;
            }
        }
        sim.realStatus = m;
        // georeference: z modulu (potvrzený SLAM sync reálného robota), jinak ukotvit polohu SLAM v bodu startu mise
        org.json.JSONObject pz = s != null ? s.optJSONObject("pose") : null;
        double[] mg = s != null ? geoArr(s.optJSONObject("geo")) : null;
        if (mg != null) { if (realGeo == null || !"podle SLAM sync".equals(realGeoSrc)) { realGeo = mg; realGeoSrc = "podle SLAM sync"; sim.setGeo(mg); } }
        else if (realGeo == null && pz != null && misPt == null && !Double.isNaN(anchLat)) {     // přepínač bez mise: SLAM ukotvit v poloze vozidla v simulaci
            realGeo = new double[] { pz.optDouble("x"), pz.optDouble("y"), anchLat, anchLon, ((anchHdg - pz.optDouble("th")) % 360 + 360) % 360 };
            realGeoSrc = "ukotveno v poloze robota v simulaci"; sim.setGeo(realGeo);
        }
        else if (realGeo == null && pz != null && misPt != null) {
            double hd = misPt.hasHdg() ? misPt.hdg : Double.NaN;
            if (Double.isNaN(hd) && st != null && st.optJSONObject("imu") != null) hd = st.optJSONObject("imu").optDouble("heading", Double.NaN);
            if (Double.isNaN(hd)) hd = 0;
            realGeo = new double[] { pz.optDouble("x"), pz.optDouble("y"), misPt.lat, misPt.lon, ((hd - pz.optDouble("th")) % 360 + 360) % 360 };
            realGeoSrc = "ukotveno v P" + misPt.id + (misPt.hasHdg() ? "" : " (bod bez směru)");
            sim.setGeo(realGeo);
            try {
                api.postJson("/api/slam/geo", new org.json.JSONObject().put("x0", realGeo[0]).put("y0", realGeo[1]).put("lat", realGeo[2]).put("lon", realGeo[3]).put("rot", realGeo[4])
                    .put("point", misPt.id).put("type", "auto").put("t", System.currentTimeMillis()).toString(), null);
            } catch (Exception ignored) { }
        }
        // navigace modulu (trasa, hranice průzkumu, stav) a SLAM mapa
        if (s != null) {
            org.json.JSONObject nv = s.optJSONObject("nav");
            if (nv != null) { sim.setRealNav(pts(nv.optJSONArray("path")), pts(nv.optJSONArray("frontiers")));
                String stt = nv.optString("state", ""), tk = nv.optString("task", nv.optString("mode", ""));
                if (stt.length() > 0 && sim.realStatus != null) sim.realStatus += " · navigace: " + stt + (tk.length() > 0 && !tk.equals(stt) ? " (" + tk + ")" : ""); }
            realMapFetch(s);
        }
        // živý sken do simulace
        if (s != null && pz != null) {
            org.json.JSONArray sc = s.optJSONArray("scan"); int n = sc == null ? 0 : sc.length();
            float[] pts = new float[n * 2]; int k = 0;
            for (int i = 0; i < n; i++) { org.json.JSONArray q = sc.optJSONArray(i); if (q == null) continue; pts[k++] = (float) q.optDouble(0); pts[k++] = (float) q.optDouble(1); }
            sim.feedSlam(pz.optDouble("x"), pz.optDouble("y"), pz.optDouble("th"), pts, k);
        }
        realTrailsAndInfo(s, st);
        realSwLabel();
    }

    // ---- reálný robot: stopa SLAM vs. odometrie podvozku (ukotvená v okamžiku prvního vzorku) a panel údajů
    private final java.util.ArrayList<float[]> trS = new java.util.ArrayList<float[]>(), trO = new java.util.ArrayList<float[]>();
    private double[] odoAnch, slamAnch;                          // {x, y, kurz} odometrie (x vpřed mm, y vlevo mm, th CCW) a SLAM v okamžiku ukotvení
    private void realTrailsReset() { trS.clear(); trO.clear(); odoAnch = null; slamAnch = null; }
    private void realTrailsAndInfo(org.json.JSONObject s, org.json.JSONObject st) {
        org.json.JSONObject pz = s != null ? s.optJSONObject("pose") : null, ch = st != null ? st.optJSONObject("chassis") : null;
        org.json.JSONArray od = ch != null ? ch.optJSONArray("odo") : null;
        double sx = pz != null ? pz.optDouble("x") : Double.NaN, sy = pz != null ? pz.optDouble("y") : Double.NaN, sth = pz != null ? pz.optDouble("th") : Double.NaN;
        double[] om = null;
        if (od != null && od.length() >= 3 && pz != null) {
            double ox = od.optDouble(0) / 1000.0, oy = od.optDouble(1) / 1000.0, oth = od.optDouble(2) / 10.0;
            if (odoAnch == null || (trO.size() > 0 && Math.hypot(ox - odoAnch[0], oy - odoAnch[1]) > 500)) { odoAnch = new double[] { ox, oy, oth }; slamAnch = new double[] { sx, sy, sth }; trO.clear(); }
            double fx = ox - odoAnch[0], fy = oy - odoAnch[1];
            double r0 = Math.toRadians(odoAnch[2]), fwd = fx * Math.cos(r0) + fy * Math.sin(r0), left = -fx * Math.sin(r0) + fy * Math.cos(r0);   // pohyb v rámci robota při ukotvení
            double h = Math.toRadians(slamAnch[2]);                                                                                                   // SLAM kurz po směru hodin
            om = new double[] { slamAnch[0] + fwd * Math.sin(h) - left * Math.cos(h), slamAnch[1] + fwd * Math.cos(h) + left * Math.sin(h), slamAnch[2] - (oth - odoAnch[2]) };
            addTr(trO, om[0], om[1]);
        }
        if (pz != null) addTr(trS, sx, sy);
        sim.setRealTrails(flat(trS), flat(trO));
        java.util.ArrayList<String> L = new java.util.ArrayList<String>();
        java.util.Locale U = java.util.Locale.US;
        if (s != null) {
            L.add(String.format(U, "REÁLNÝ ROBOT · SLAM %s · shoda %.2f (Ø %.2f) · přijato %.0f %%", s.optBoolean("running", true) ? "běží" : "stojí", s.optDouble("score"), s.optDouble("avgScore"), s.optDouble("acceptPct")));
            if (pz != null) L.add(String.format(U, "SLAM: x %.2f  y %.2f m · kurz %03.0f° · zmapováno %.1f m² · kurz z: %s", sx, sy, sth, s.optDouble("areaM2"), s.optString("headingSrc")));
        }
        if (od != null && od.length() >= 5) {
            String dev = om != null ? String.format(U, " · rozdíl proti SLAM %.2f m, %+.0f°", Math.hypot(om[0] - sx, om[1] - sy), ((om[2] - sth + 540) % 360) - 180) : "";
            L.add(String.format(U, "Odometrie: %.2f / %.2f m · %+.0f° · ujeto %.1f m · prokluz %d %%%s", od.optDouble(0) / 1000, od.optDouble(1) / 1000, od.optDouble(2) / 10, od.optDouble(3) / 1000, od.optInt(4), dev));
        } else if (ch == null) L.add("Odometrie: podvozek neposílá stav do modulu");
        if (ch != null) {
            org.json.JSONArray dc = ch.optJSONArray("dcfg");
            int used = dc != null && dc.length() > 18 ? dc.optInt(18) : -1;
            L.add(String.format(U, "Podvozek: kurz %03.0f°%s · natočení odometrie z %s", ch.optDouble("hdg"), ch.optBoolean("imu") ? " (IMU)" : "", used == 0 ? "IMU podvozku" : used == 1 ? "enkodérů" : used == 2 ? "IMU telefonu modulu" : "IMU / enkodérů"));
        }
        L.add("Mapa SLAM = poloprůhledná překážka 30 cm (červeně) · stopa SLAM oranžově · odometrie tyrkysově");
        sim.setRealInfo(L.toArray(new String[0]));
    }
    private static void addTr(java.util.ArrayList<float[]> t, double x, double y) {
        if (Double.isNaN(x)) return;
        if (!t.isEmpty()) { float[] l = t.get(t.size() - 1); if (Math.hypot(l[0] - x, l[1] - y) < 0.05) return; }
        t.add(new float[] { (float) x, (float) y }); if (t.size() > 3000) t.remove(0);
    }
    private static float[] flat(java.util.ArrayList<float[]> t) { float[] o = new float[t.size() * 2]; for (int i = 0; i < t.size(); i++) { o[2 * i] = t.get(i)[0]; o[2 * i + 1] = t.get(i)[1]; } return o; }
    // ---- reálný prostředek: poloha do simulace, páčky do robota
    private boolean realManual;
    private final Runnable realDrive = new Runnable() { public void run() {
        if (!realManual || sim == null) return;
        if (misVeh == 0 || misVeh == 2) api.drive(sim.stickRX() != 0 ? sim.stickRX() : sim.stickLX(), sim.stickLY());
        h.postDelayed(this, 100);
    } };
    private boolean realPolling;
    private void pollReal() {
        if (sim == null || !sim.followReal || realPolling) return;
        if (misVeh == 0 || misVeh == 2) {
            if (module == null) return;
            realPolling = true;                                          // robot / RC auto přes modul: SLAM + georeference, jinak GPS + kurz
            api.get("/api/slam", new RemoteApi.Result() { public void done(final org.json.JSONObject s, String err) {
                api.get("/api/status", new RemoteApi.Result() { public void done(org.json.JSONObject st, String e2) {
                    realPolling = false;
                    realLink(s, st);
                    double[] r = realPose(s, st);
                    if (r != null) sim.feedReal(r[0], r[1], r[2], Double.NaN);
                } });
            } });
        } else {                                                                     // dron / RC letadlo / vrtulník: GNSS uzel s polohou
            final RemoteApi.Result rr = new RemoteApi.Result() { public void done(org.json.JSONObject o0, String err) {
                realPolling = false;
                if (sim == null) return;
                org.json.JSONObject o = feed.nodes(o0);
                String key = misVeh == 1 ? "dron" : misVeh == 3 ? "plane" : "heli";
                for (Rovers.R r : Rovers.find(o, 5000)) if (r.node.toLowerCase(java.util.Locale.ROOT).contains(key) || misVeh == 1 && r.node.toLowerCase(java.util.Locale.ROOT).contains("drone")) {
                    double agl = Double.NaN;
                    sim.feedReal(r.lat, r.lon, r.hdg, agl); break;
                }
            } };
            if (module == null) rr.done(null, null); else { realPolling = true; api.get("/api/gnss/nodes", rr); }
        }
    }
    /** Poloha robota: SLAM přes georeferenci (přesné, i uvnitř), jinak GPS modulu + kurz podvozku / modulu. */
    private double[] realPose(org.json.JSONObject s, org.json.JSONObject st) {
        try {
            org.json.JSONObject pz = s != null ? s.optJSONObject("pose") : null;
            if (realGeo != null && pz != null) {          // georeference reálného robota (modul / bod startu), ne uložená z telefonu (mohla být z virtuálního robota)
                double x0 = realGeo[0], y0 = realGeo[1], la0 = realGeo[2], lo0 = realGeo[3], rot = realGeo[4], r = Math.toRadians(rot);
                double vx = pz.optDouble("x") - x0, vy = pz.optDouble("y") - y0;
                double de = vx * Math.cos(r) + vy * Math.sin(r), dn = -vx * Math.sin(r) + vy * Math.cos(r);
                return new double[] { la0 + dn / 111320.0, lo0 + de / (111320.0 * Math.cos(Math.toRadians(la0))), (pz.optDouble("th") + rot + 360) % 360 };
            }
            if (st != null) {
                org.json.JSONObject gp = st.optJSONObject("gps"), im = st.optJSONObject("imu"), ch = st.optJSONObject("chassis");
                if (gp != null && gp.optBoolean("fix")) {
                    double hd = ch != null && ch.optBoolean("imu") ? HeadingCal.apply(HeadingCal.chassisKey(ch), ch.optDouble("hdg")) : im != null ? im.optDouble("heading", Double.NaN) : Double.NaN;
                    return new double[] { gp.optDouble("lat"), gp.optDouble("lon"), hd };
                }
            }
        } catch (Exception ignored) { }
        return null;
    }
    private void toast(String s) { android.widget.Toast.makeText(this, s, android.widget.Toast.LENGTH_SHORT).show(); }

    // ---------------------------------------------------------------- multiplayer
    private Button bPlayers;
    private SimMulti multi;
    private android.net.wifi.WifiManager.MulticastLock mpLock;

    private SimMulti multi() {
        if (multi == null) {
            long id = mp.getLong("mp.id", 0);
            if (id == 0) { id = new java.util.Random().nextLong(); mp.edit().putLong("mp.id", id).apply(); }
            multi = new SimMulti(id);
        }
        return multi;
    }

    private void multiStart(String name, String room) {
        try { android.net.wifi.WifiManager wm = (android.net.wifi.WifiManager) getApplicationContext().getSystemService(android.content.Context.WIFI_SERVICE);
              if (mpLock == null) { mpLock = wm.createMulticastLock("maros-multiplayer"); mpLock.setReferenceCounted(false); }
              mpLock.acquire(); } catch (Throwable e) { }                         // bez zámku Android broadcasty často zahodí
        multi().start(name, room);
        if (sim != null) sim.multi = multi;
        if (bPlayers != null) bPlayers.setText("Hráči ✓");
    }

    private void multiStop() {
        if (multi != null) multi.stop();
        if (sim != null) sim.multi = null;
        try { if (mpLock != null && mpLock.isHeld()) mpLock.release(); } catch (Throwable e) { }
        if (bPlayers != null) bPlayers.setText("Hráči");
    }

    /** Multiplayer: jméno, kód místnosti, zapnout/vypnout, seznam hráčů. */
    private void playersDialog() {
        final SimMulti m = multi();
        LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL);
        int pad = (int) (16 * getResources().getDisplayMetrics().density); box.setPadding(pad, pad / 2, pad, 0);
        android.widget.TextView info = new android.widget.TextView(this);
        info.setText("Hra na stejné Wi-Fi nebo hotspotu jednoho z telefonů, až 5 hráčů. Všichni zadají stejný kód místnosti; každý vidí ostatní ve svém stroji s jmenovkou a vzdáleností.");
        box.addView(info);
        final EditText nm = new EditText(this); nm.setHint("Tvoje jméno"); nm.setSingleLine(true);
        nm.setText(mp.getString("mp.name", android.os.Build.MODEL)); box.addView(nm);
        final EditText rm = new EditText(this); rm.setHint("Kód místnosti (4 číslice)"); rm.setSingleLine(true);
        rm.setInputType(android.text.InputType.TYPE_CLASS_NUMBER);
        rm.setText(mp.getString("mp.room", "1234")); box.addView(rm);
        StringBuilder sb = new StringBuilder();
        if (m.on) {
            sb.append("\nStav: ").append(m.status);
            java.util.List<SimMulti.Player> pl = m.players(System.currentTimeMillis());
            for (SimMulti.Player q : pl) {
                double dist = sim != null ? Math.hypot(sim.en(q.lat, q.lon)[0] - sim.cx, sim.en(q.lat, q.lon)[1] - sim.cy) : 0;
                sb.append("\n• ").append(q.name).append(" – ").append(SimBase.MODE_NAME.length > q.type ? SimBase.MODE_NAME[q.type] : "?").append(", ").append(Math.round(dist)).append(" m (").append(q.ip).append(")");
            }
            if (pl.isEmpty()) sb.append("\nZatím nikdo. Zkontroluj, že jste na stejné síti a máte stejný kód.");
            sb.append("\nOdesláno ").append(m.txCount).append(" · přijato ").append(m.rxCount).append(m.foreign > 0 ? " · cizích " + m.foreign : "");
            if (m.lastError.length() > 0) sb.append("\nChyba: ").append(m.lastError);
        }
        android.widget.TextView st = new android.widget.TextView(this); st.setText(sb.toString()); box.addView(st);
        AlertDialog.Builder b = new AlertDialog.Builder(this).setTitle("Multiplayer").setView(box);
        b.setPositiveButton(m.on ? "Uložit" : "Připojit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            String n = nm.getText().toString().trim(), r = rm.getText().toString().trim();
            if (r.isEmpty()) r = "0000";
            mp.edit().putString("mp.name", n).putString("mp.room", r).apply();
            if (m.on && !r.equals(m.room)) multiStop();
            multiStart(n, r);
        } });
        if (m.on) b.setNeutralButton("Odpojit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { multiStop(); } });
        b.setNegativeButton("Zavřít", null);
        b.show();
    }

    private Button btn(String s, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this);
        b.setText(s); b.setTextColor(Color.WHITE); b.setTextSize(13); b.setBackgroundColor(0x99101820);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) {
            r.run();
            if (menuBox != null && (v.getParent() == menuBox || (v.getParent() != null && v.getParent().getParent() == menuBox))) menuBox.setVisibility(View.GONE);   // volba v menu: sbalit (tlačítka jsou ve scrollu)
        } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, (int) (42 * d));
        lp.setMargins(0, (int) (3 * d), 0, (int) (3 * d));
        b.setLayoutParams(lp);
        return b;
    }

    private Button holdBtn(String s, final boolean up) {
        Button b = btn(s, new Runnable() { public void run() { } });
        b.setOnTouchListener(new View.OnTouchListener() {
            public boolean onTouch(View v, MotionEvent e) {
                int a = e.getAction() & MotionEvent.ACTION_MASK;
                boolean on = a == MotionEvent.ACTION_DOWN || a == MotionEvent.ACTION_MOVE;
                if (up) sim.upHeld = on; else sim.downHeld = on;
                v.setBackgroundColor(on ? 0xCC4FC3F7 : 0x99101820);
                return true;
            }
        });
        return b;
    }

    private final android.os.Handler h = new android.os.Handler();
    private final Runnable tick = new Runnable() { public void run() { if (!started) return; try { colors(); arms(); pollModule(); pollSlam(); pollSync(); pollReal(); } catch (Throwable ignored) { } h.postDelayed(this, 500); } };
    private boolean polling;
    private int tickN;
    private final NodeFeed feed = new NodeFeed();

    /** Data vzdaleneho modulu z jeho web serveru (/api/status): GPS, IMU (kurz, sklon, naklon), hlava (pan/tilt). */
    private int baseN;

    private void pollModule() {
        if ((++baseN % 2) == 1) {                                        // RTK zakladna a rovery do simulace (kazdou ~1 s): primo z Wi-Fi, i bez modulu
            final RemoteApi.Result nr = new RemoteApi.Result() {
                public void done(org.json.JSONObject o0, String err) {
                    if (sim == null || !resumed) return;
                    org.json.JSONObject o = feed.nodes(o0);
                    String[] lb = new String[1];
                    double[] b = BaseStation.find(o, lb);
                    sim.setBase(b, lb[0]);
                    sim.setRovers(Rovers.find(o, 10000));
                    if (sync != null && sync.active) sync.feedNodes(o, module);
                }
            };
            if (module == null) nr.done(null, null); else api.get("/api/gnss/nodes", nr);
        }
        boolean want = module != null && (sim.mode == SimView.MODCAM || sim.mode == SimView.AIRVIEW || (++tickN & 3) == 0);       // jinak jen kazde 2 s (robot ve svete)
        if (!want || polling) { if (module == null) sim.modInfo = "modul není připojen (spusť simulaci z Operátora)"; return; }
        polling = true;
        api.get("/api/status", new RemoteApi.Result() {
            public void done(org.json.JSONObject o, String err) {
                polling = false;
                if (o == null) { sim.modInfo = "modul nedostupný: " + err; return; }
                org.json.JSONObject g = o.optJSONObject("gps"), imu = o.optJSONObject("imu"), ch = o.optJSONObject("chassis"), hd = o.optJSONObject("head");
                if (g == null || !g.optBoolean("fix")) { sim.modValid = false; sim.modInfo = "modul nemá GPS fix"; return; }
                double yaw = imu != null && imu.has("heading") ? imu.optDouble("heading") : ch != null && ch.optBoolean("imu") ? HeadingCal.chassisHdg(ch) : 0;
                double pt = imu != null ? imu.optDouble("pitch", 0) : 0, rl = imu != null ? imu.optDouble("roll", 0) : 0;
                String info = "kurz z " + (imu != null && imu.has("heading") ? "kompasu modulu" : "podvozku");
                if (hd != null && hd.optLong("ageMs", -1) >= 0 && hd.optLong("ageMs") < 3000) {
                    yaw += hd.optDouble("pan", 0); pt += hd.optDouble("tilt", 0);
                    info += String.format(java.util.Locale.US, " + hlava %.0f°/%.0f°", hd.optDouble("pan", 0), hd.optDouble("tilt", 0));
                }
                sim.modLat = g.optDouble("lat"); sim.modLon = g.optDouble("lon");
                sim.modYaw = (yaw + 360) % 360; sim.modPitch = Double.isNaN(pt) ? 0 : pt; sim.modRoll = Double.isNaN(rl) ? 0 : rl;
                sim.modAt = System.currentTimeMillis(); sim.modInfo = info; sim.modValid = true;
            }
        });
    }

    private void colors() {
        bAp.setBackgroundColor(sim.apOn ? 0xCC2E7D32 : 0x99101820);
        bAt.setBackgroundColor(sim.atOn ? 0xCC2E7D32 : 0x99101820);
        vrBarShow();
        if (bHand != null) {
            boolean rp = sim.isRcModel() && sim.mode == SimView.PLANE, rh = sim.isRcModel() && sim.mode == SimView.HELI;
            bHand.setVisibility(rp && sim.onGroundNow() ? View.VISIBLE : View.GONE);
            bHeli.setVisibility(rh ? View.VISIBLE : View.GONE); bHeli.setText(sim.heli3D ? "Heli: 3D" : "Heli: stab.");
            bFig.setVisibility(sim.fig && sim.mode != SimView.WALK ? View.VISIBLE : View.GONE); bFig.setText(sim.figCtl ? "Řídit model" : "Řídit operátora");
            bJump.setVisibility(sim.fig && sim.figCtl && sim.mode != SimView.WALK ? View.VISIBLE : View.GONE);
            bRun.setVisibility(sim.fig && sim.figCtl && sim.mode != SimView.WALK ? View.VISIBLE : View.GONE); bRun.setBackgroundColor(sim.figRun ? 0xCC2E7D32 : 0x99101820);
            bSprint.setVisibility(sim.mode == SimView.WALK ? View.VISIBLE : View.GONE); bSprint.setBackgroundColor(sim.walkSprint || sim.sprinting() ? 0xCC2E7D32 : 0x99101820);
            int wv = sim.fig ? View.VISIBLE : View.GONE;                          // zbraně operátora vždy, když je ve scéně (bez řízení se otočí k cíli sám)
            bRifle.setVisibility(wv); bJav.setVisibility(wv); bPvo.setVisibility(wv);
        }
        if (bDrone != null) { bDrone.setVisibility(sim.mode == SimView.DRONE && !sim.fpv ? View.VISIBLE : View.GONE); bDrone.setText("Dron " + SimView.DRONE_MODE[sim.droneMode]); }
    }

    private void help() {
        sensors();
        modeLabel();
        boolean free = sim.mode == SimView.FREE, plane = sim.mode == SimView.PLANE || sim.mode == SimView.JET, cam = SimView.camMode(sim.mode);
        boolean mOpen = menuBox != null && menuBox.getVisibility() == View.VISIBLE;
        if (weapons != null) weapons.setVisibility(!mOpen && (sim.mode == SimView.JET || sim.mode == SimView.HELI) && sim.rcK >= 0.99 ? View.VISIBLE : View.GONE);
        if (bDrone != null) { bDrone.setVisibility(sim.mode == SimView.DRONE && !sim.fpv ? View.VISIBLE : View.GONE); bDrone.setText("Dron " + SimView.DRONE_MODE[sim.droneMode]); }
        arms();
        joyL.setVisibility(cam ? View.GONE : View.VISIBLE); joyR.setVisibility(cam ? View.GONE : View.VISIBLE);
        boolean planeCam = sim.mode == SimView.SPOT || sim.mode == SimView.CHASE || sim.mode == SimView.AIRVIEW;
        camBox.setVisibility(planeCam ? View.VISIBLE : View.GONE);
        bTarget.setVisibility(sim.mode == SimView.AIRVIEW ? View.VISIBLE : View.GONE);
        bTarget.setText(sim.target == 0 ? "Cíl: modul" : "Cíl: operátor");
        boolean showPip = sim.mode == SimView.MODCAM && module != null;
        if (showPip && pip.getVisibility() != View.VISIBLE) { pip.setVisibility(View.VISIBLE); pip.start(module + "/stream?fps=10"); }
        if (!showPip && pip.getVisibility() == View.VISIBLE) { pip.stop(); pip.setVisibility(View.GONE); }
        lever.setVisibility(plane ? View.VISIBLE : View.GONE);
        ((View) bAp.getParent()).setVisibility(plane ? View.VISIBLE : View.GONE);
        bUp.setVisibility(free ? View.VISIBLE : View.GONE); bDown.setVisibility(free ? View.VISIBLE : View.GONE);
        String h;
        switch (sim.mode) {
            case SimView.FREE: h = "Levá páčka: pohyb · pravá: rozhled · ▲▼ výška · tažení prstem: rozhled"; break;
            case SimView.DRONE: h = sim.fpv ? "FPV akro: levá svisle = plyn (zůstane, kde ji pustíš; dole = vypnuto), vodorovně = bočení · pravá = klopení / klonění (rate)" : "Levá: stoupání / otáčení · pravá: dopředu-dozadu / do stran (režim 2)"; break;
            case SimView.SPOT: h = "Stojíš 10 m nad zemí v místě vozidla a díváš se na skutečné letadlo · Další letadlo / Letadlo…"; break;
            case SimView.CHASE: h = "Kamera letí za skutečným letadlem podle jeho filtrované trajektorie"; break;
            case SimView.AIRVIEW: h = "Kamera nad a za letadlem, pohled přes letadlo na modul nebo operátora · Cíl přepíná, Další letadlo mění letadlo"; break;
            case SimView.OPCAM: h = "Kamera jde s tímto telefonem: poloha z GPS, směr a sklon z IMU (natoč telefon)"; break;
            case SimView.MODCAM: h = module == null ? "Spusť simulaci z Operátora (je potřeba adresa modulu)" : "Pohled kamery modulu podle jeho GPS, IMU a hlavy; vlevo nahoře skutečný obraz"; break;
            case SimView.ROBOT: h = "Levá: jízda (vpřed/vzad) · pravá nebo levá do stran: otáčení na místě"; break;
            case SimView.PLANE: if (sim.isRcModel()) { h = "Levá nahoru/dolů: plyn (drží se) · pravá: výškovka a křidélka (výkrut, přemet, let na zádech) · levá do stran: směrovka" + (sim.rcHasGear() ? " · vzlet z dráhy" : " · start: Z ruky"); break; }
                h = "Páka výkonu vlevo · pravá: výškovka a křidélka (s AP mění cílový kurz a výšku) · levá do stran: směrovka · AP = kurz+výška, A/T = rychlost"; break;
            case SimView.JET: h = "Páka výkonu vlevo · pravá: výškovka a křidélka · Raketa / Bomba vpravo · po přistání a zastavení se výzbroj doplní"; break;
            case SimView.HELI: if (sim.isRcModel()) { h = sim.heli3D ? "3D: levá kolektiv ± (dolů = záporný tah, let na zádech) a vyrovnávací rotor · pravá: klopení a klonění (rychlosti otáčení, nevyrovná se)" : "Stabilizace: levá kolektiv (stoupání) a otáčení · pravá: náklon vpřed / do stran, po puštění se vyrovná"; break; }
                h = "Levá: kolektiv (nahoru/dolů) a pedály (otáčení) · pravá: cyklika (vpřed, do stran) · Rakety / Kanón vpravo · zelený kruh = kam míří zbraně"; break;
            case SimView.WALK: h = "Levá páčka: směr vůči kameře (jako v GTA) – trochu chůze, víc klus, na doraz chvíli = sprint (nebo tlačítko Sprint) · pravá: kamera kolem · z očí: levá vpřed / úkrok, pravá otáčení"; break;
            case SimView.BIKE: h = "Levá: šlapání / brzda · pravá do stran: řízení (kolo se v zatáčce nakloní)"; break;
            case SimView.MOTO: h = "Levá: plyn / brzda · pravá do stran: řízení (náklon v zatáčce)"; break;
            default: h = "Levá: plyn / brzda / couvání · pravá do stran: řízení";
        }
        android.widget.Toast.makeText(this, sim.modeName() + (cam ? "" : " · pohled " + SimView.VIEW_NAME[sim.view]) + "\n" + h + (cam ? "" : "\nTah po obrazovce = obíhání kolem (i nahoru), po puštění se za jízdy kamera vrátí za tebe; při stání sama obíhá. Dva prsty = vzdálenost. Kamera: klepnutí = další pohled, podržení = výběr"), android.widget.Toast.LENGTH_LONG).show();
    }

    private void cameraDialog() {
        if (SimView.camMode(sim.mode)) { planeDialog(); return; }
        String[] it = new String[SimView.VIEW_NAME.length + 1];
        for (int i = 0; i < SimView.VIEW_NAME.length; i++) it[i] = (i == sim.view ? "● " : "") + SimView.VIEW_NAME[i];
        it[SimView.VIEW_NAME.length] = "Vybrat skutečné letadlo (pro kamerové režimy)…";
        new AlertDialog.Builder(this).setTitle("Pohled").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dl, int w) {
                if (w == SimView.VIEW_NAME.length) { planeDialog(); return; }
                sim.view = w; sim.viewChanged(); sim.savePrefs(); help();
            }
        }).show();
    }

    private void planeDialog() {
        final java.util.List<String[]> l = sim.planeList();
        if (l.isEmpty()) { android.widget.Toast.makeText(this, "Zatím žádná letadla (data ADS-B se načítají každých 10 s)", android.widget.Toast.LENGTH_LONG).show(); return; }
        String[] it = new String[l.size()];
        for (int i = 0; i < it.length; i++) it[i] = l.get(i)[1];
        new AlertDialog.Builder(this).setTitle("Skutečná letadla (nejbližší nahoře)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dl, int w) {
                sim.selectPlane(l.get(w)[0]);
                if (!SimView.camMode(sim.mode)) { sim.setMode(SimView.CHASE); sim.savePrefs(); }
                help();
            }
        }).show();
    }

    private Button bModeTop;
    /** Položka nabídky Režim odpovídající běžícímu režimu (RC letadlo / vrtulník a FPV mají vlastní položku). */
    private int curMenuMode() {
        int m = sim.mode;
        if (m == SimView.DRONE && sim.fpv) return SimView.FPV;
        if (m == SimView.PLANE && sim.rcType != SimView.RC_NONE) return SimView.RCPLANE;
        if (m == SimView.HELI && sim.rcType != SimView.RC_NONE) return SimView.RCHELI;
        return m;
    }
    private static String shortName(int menuMode) {
        String s = SimView.MODE_NAME[menuMode]; int k = s.indexOf(" (");
        return k > 0 ? s.substring(0, k) : s;
    }
    private void modeLabel() {
        if (bModeTop != null && sim != null) bModeTop.setText("Režim: " + shortName(curMenuMode()));
    }
    /** Nabídka režimů s náhledy strojů (stejné 3D modely jako v simulaci; RC letadlo / vrtulník podle vybraného typu). */
    private void modeDialog() {
        final int n = SimView.MENU.length, cur = curMenuMode(), px = (int) (64 * d);
        final int rcP = sim.prefs.getInt("sim.rcPlane", SimView.RC_BIXLER), rcH = sim.prefs.getInt("sim.rcHeli", SimView.RC_TREX450);
        android.widget.BaseAdapter ad = new android.widget.BaseAdapter() {
            public int getCount() { return n; }
            public Object getItem(int i) { return SimView.MENU[i]; }
            public long getItemId(int i) { return i; }
            public View getView(int i, View cv, android.view.ViewGroup parent) {
                LinearLayout row = cv instanceof LinearLayout ? (LinearLayout) cv : null;
                android.widget.ImageView iv; android.widget.TextView tv;
                if (row == null) {
                    row = new LinearLayout(SimActivity.this); row.setOrientation(LinearLayout.HORIZONTAL); row.setGravity(Gravity.CENTER_VERTICAL);
                    row.setPadding((int) (10 * d), (int) (5 * d), (int) (10 * d), (int) (5 * d)); row.setBackgroundColor(0xFF101820);   // tmavě v každém motivu dialogu
                    iv = new android.widget.ImageView(SimActivity.this); row.addView(iv, new LinearLayout.LayoutParams(px, px));
                    tv = new android.widget.TextView(SimActivity.this); tv.setTextSize(15); tv.setPadding((int) (12 * d), 0, 0, 0);
                    row.addView(tv, new LinearLayout.LayoutParams(0, -2, 1));
                } else { iv = (android.widget.ImageView) row.getChildAt(0); tv = (android.widget.TextView) row.getChildAt(1); }
                int mm = SimView.MENU[i];
                iv.setImageBitmap(SimThumbs.get(mm, rcP, rcH, px));
                String t = SimView.MODE_NAME[mm];
                if (mm == SimView.RCPLANE || mm == SimView.RCHELI) {
                    int ty = mm == SimView.RCPLANE ? rcP : rcH;
                    String tn = ty == SimView.RC_BIXLER ? "Bixler" : ty == SimView.RC_TORO ? "Toro" : ty == SimView.RC_CORSAIR ? "Corsair" : ty == SimView.RC_TREX450 ? "T-Rex 450" : ty == SimView.RC_TREX250 ? "T-Rex 250" : "";
                    if (tn.length() > 0) t += " – " + tn;
                }
                tv.setText(mm == cur ? "● " + t : t);
                tv.setTextColor(mm == cur ? 0xFF4FC3F7 : 0xFFFFFFFF);
                row.setBackgroundColor(mm == cur ? 0xFF1B2B3A : 0xFF101820);
                return row;
            }
        };
        final AlertDialog[] dl = new AlertDialog[1];
        dl[0] = new AlertDialog.Builder(this).setTitle("Režim simulace").setAdapter(ad, new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface di, int w) {
                sim.setRcType(0); sim.followReal = false; realManual = false; realEnd(); sim.runway = null; sim.vr = null;
                sim.setMode(SimView.MENU[w]); sim.savePrefs(); help();
                placeDialog(true, moveHere);                                          // pokračovat ve stejné pozici, nebo nový bod
            }
        }).create();
        dl[0].show();
    }

    private void resetDialog() {
        new AlertDialog.Builder(this).setTitle("Reset").setItems(new String[] { "Na výchozí místo (letadlo za letu, auto na silnici)", "Ve vzduchu (dron 30 m, letadlo 300 m)", "Letadlo na zemi (vzlet)",
                        "Výškovka letadel: " + (sim.invPitch ? "páčka nahoru = nos NAHORU (jako hra)" : "páčka nahoru = nos dolů (jako v letadle)") + " – přepnout" },
                new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                    if (w == 3) { sim.invPitch = !sim.invPitch; mp.edit().putBoolean("sim.invPitch", sim.invPitch).commit(); toast(sim.invPitch ? "Páčka nahoru = stoupání" : "Páčka k sobě (dolů) = stoupání"); return; }
                    if (w == 2) sim.groundStart = true; sim.reset(w == 1); } }).show();
    }

    private String brnoInfo() {
        if (sim.brno == null) return "";
        long[] st = sim.brno.stored();
        return " · " + (sim.brno.status.length() > 0 ? sim.brno.status + " · " : "") + "uloženo " + st[0] + " čtverců, " + (st[1] >> 20) + " MB";
    }

    private void layers() {
        SimTrees tr = sim.trees;
        final String[] names = { "Letecká mapa (místo OSM)", "Silnice, chodníky, parkoviště, voda a koleje" + (sim.rnInfo.length() > 0 ? " (" + sim.rnInfo + ")" : "") + (SharedMaps.osm().upgradePending() > 0 ? " · doplňuje se voda/koleje u " + SharedMaps.osm().upgradePending() + " dlaždic" : ""), "Předpočítávat a ukládat mapu ve volné kapacitě (MAROS/cache)" + (sim.prefetchInfo.length() > 0 ? " · " + sim.prefetchInfo : ""), "3D budovy (i srážky)", "Výškový terén", "Skutečný letecký provoz (ADS-B)",
                "Stromy – přídavná vrstva (" + (tr == null ? "načítá se" : tr.n == 0 ? "žádný soubor" : tr.n + " stromů") + ")", "Názvy měst a obcí na horizontu",
                "Alternativní mapa: 3D model Brna z magistrátu (místo OSM budov, stahuje se po čtvercích 1×1 km kolem tebe)" + brnoInfo() };
        final boolean[] on = { sim.aerial, sim.roadsOn, sim.prefetchOn, sim.bldOn, sim.terrainOn, sim.airOn, sim.treesOn, sim.placeNamesOn, sim.brnoOn };
        new AlertDialog.Builder(this).setTitle("Vrstvy simulace").setMultiChoiceItems(names, on, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface dl, int w, boolean v) { on[w] = v; }
        }).setPositiveButton("OK", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dl, int w) {
                sim.aerial = on[0]; sim.roadsOn = on[1]; sim.prefetchOn = on[2]; sim.bldOn = on[3]; sim.terrainOn = on[4]; sim.airOn = on[5]; sim.treesOn = on[6]; sim.placeNamesOn = on[7]; sim.brnoOn = on[8];
                if (sim.brnoOn && sim.brno != null) sim.brno.retryFailed();
                mp.edit().putBoolean("sim.prefetch", sim.prefetchOn).putBoolean("sim.placeNames", sim.placeNamesOn).commit();
                sim.savePrefs(); sim.invalidate();
            }
        }).setNeutralButton("Stromy – pomocník…", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) { treeFiles(); } })
          .setNegativeButton("Zrušit", null).show();
    }
    static final int REQ_TREES = 52;
    private void treeFiles() {
        String info = sim.treesInfo == null || sim.treesInfo.isEmpty() ? "načítá se…" : sim.treesInfo;
        final String[] it = { "Najít stromy tady – pomocník (výšky ČÚZK + ortofoto)…", "Přidat soubor stromů (z PC / GeoJSON)…", "Načíst znovu", "Smazat vrstvy stromů…",
                "Automaticky kolem polohy: " + (sim.autoTrees ? "ZAPNUTO" : "vypnuto") + " (čtverce 500 m, ukládá se jako záloha)" + (sim.autoTreeInfo.length() > 0 ? " · " + sim.autoTreeInfo : "") };
        new AlertDialog.Builder(this).setTitle("Stromy: " + info).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w == 0) treeGenDialog();
            else if (w == 1) {
                android.content.Intent i = new android.content.Intent(android.content.Intent.ACTION_GET_CONTENT); i.setType("*/*"); i.addCategory(android.content.Intent.CATEGORY_OPENABLE);
                try { startActivityForResult(android.content.Intent.createChooser(i, "Vrstva stromů (.json / .geojson)"), REQ_TREES); } catch (Exception e) { toast("Zkopíruj soubor do MAROS/layers"); }
            } else if (w == 2) { sim.loadTrees(); toast("Načítám stromy…"); }
            else if (w == 4) { sim.autoTrees = !sim.autoTrees; mp.edit().putBoolean("sim.autoTrees", sim.autoTrees).commit(); toast(sim.autoTrees ? "Stromy se budou samy dopočítávat kolem tebe (MAROS/layers/stromy auto …)" : "Automatické stromy vypnuté"); }
            else deleteTreeFiles();
        } }).show();
    }
    private void deleteTreeFiles() {
        final java.util.List<java.io.File> fs = SimTrees.find(new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/layers"));
        if (fs.isEmpty()) { toast("V MAROS/layers nejsou žádné vrstvy stromů"); return; }
        String[] it = new String[fs.size()]; final boolean[] ch = new boolean[fs.size()];
        for (int i = 0; i < it.length; i++) it[i] = fs.get(i).getName();
        new AlertDialog.Builder(this).setTitle("Smazat vrstvy stromů").setMultiChoiceItems(it, ch, new DialogInterface.OnMultiChoiceClickListener() { public void onClick(DialogInterface d2, int w, boolean v) { ch[w] = v; } })
            .setPositiveButton("Smazat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w) { int k = 0; for (int i = 0; i < ch.length; i++) if (ch[i] && fs.get(i).delete()) k++; toast("Smazáno " + k); sim.loadTrees(); } })
            .setNegativeButton("Zrušit", null).show();
    }
    /** Pomocník: najde stromy kolem vozidla / kamery a uloží je jako vrstvu (MAROS/layers). Volby: okruh, zdroj, citlivost, nejnižší strom, hustota lesa. */
    private void treeGenDialog() {
        final double[] rad = { 250, 500, 1000, 1500 }; final float[] minH = { 2.0f, 2.5f, 4f, 6f }; final double[] sp = { 4, 6, 9 };
        LinearLayout col = new LinearLayout(this); col.setOrientation(LinearLayout.VERTICAL); col.setPadding((int) (16 * d), 0, (int) (16 * d), (int) (8 * d)); col.setBackgroundColor(0xFF1A2229);
        final android.widget.RadioGroup gR = radios(col, "Okruh kolem vozidla / kamery", new String[] { "250 m (rychlé)", "500 m", "1 km", "1,5 km (dlouho)" }, mp.getInt("tg.r", 1));
        final android.widget.RadioGroup gS = radios(col, "Zdroj", new String[] { "Výšky ČÚZK + ortofoto + lesy a stromy z OSM (nejlepší)", "Výšky ČÚZK + ortofoto", "Jen výšky ČÚZK (bez barev – i v zimě, ve stínu)",
                "Jen ortofoto (celý svět)", "Jen OpenStreetMap (stromy, aleje, lesy – celý svět)" }, mp.getInt("tg.s", 0));
        final android.widget.RadioGroup gC = radios(col, "Citlivost na zeleň", new String[] { "Nízká (jen jasně zelené)", "Střední", "Vysoká (i tmavé, stín, podzim)" }, mp.getInt("tg.c", 1));
        final android.widget.RadioGroup gH = radios(col, "Nejnižší strom", new String[] { "2 m (i keře)", "2,5 m", "4 m", "6 m" }, mp.getInt("tg.h", 1));
        final android.widget.RadioGroup gD = radios(col, "Hustota lesa z OSM", new String[] { "Hustý (4 m)", "Střední (6 m)", "Řídký (9 m)" }, mp.getInt("tg.d", 1));
        android.widget.ScrollView sv = new android.widget.ScrollView(this); sv.addView(col);
        new AlertDialog.Builder(this).setTitle("Pomocník – najít stromy tady").setView(sv).setPositiveButton("Najít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            final int iR = sel(gR, 1), iS = sel(gS, 0), iC = sel(gC, 1), iH = sel(gH, 1), iD = sel(gD, 1);
            mp.edit().putInt("tg.r", iR).putInt("tg.s", iS).putInt("tg.c", iC).putInt("tg.h", iH).putInt("tg.d", iD).commit();
            final TreeGen.Options op = new TreeGen.Options();
            op.source = new int[] { 4, 0, 1, 2, 3 }[iS]; op.sens = iC; op.minH = minH[iH]; op.forestSpacing = sp[iD];
            final double lat = sim.posLat(), lon = sim.posLon();
            final String name = String.format(java.util.Locale.US, "%.4f %.4f %.0f m", lat, lon, rad[iR]);
            final android.app.ProgressDialog pd = new android.app.ProgressDialog(SimActivity.this); pd.setTitle("Pomocník – stromy"); pd.setMessage("…"); pd.setCancelable(true);
            final boolean[] cancel = { false };
            pd.setOnCancelListener(new DialogInterface.OnCancelListener() { public void onCancel(DialogInterface x) { cancel[0] = true; } });
            pd.show();
            new Thread(new Runnable() { public void run() {
                String msg, title;
                try {
                    TreeGen.Result r = TreeGen.run(lat, lon, rad[iR], name, SharedMaps.tiles(), SharedMaps.osm(), op, new TreeGen.Progress() { public boolean step(final String s2) {
                        runOnUiThread(new Runnable() { public void run() { pd.setMessage(s2); } }); return !cancel[0]; } });
                    title = "Nalezeno " + r.trees + " stromů";
                    msg = r.conifers + " jehličnatých · zdroj: " + r.method + "\nUloženo: MAROS/layers/" + r.file + "\n\n" + r.report;
                } catch (Throwable t) { title = "Stromy nenalezeny"; msg = cancel[0] ? "Zrušeno" : t instanceof OutOfMemoryError ? "Málo paměti – zkus menší okruh" : t.getMessage(); }
                final String m2 = msg, t2 = title;
                runOnUiThread(new Runnable() { public void run() {
                    try { pd.dismiss(); } catch (Exception e) { }
                    new AlertDialog.Builder(SimActivity.this).setTitle(t2).setMessage(m2).setPositiveButton("OK", null).show();
                    sim.treesOn = true; sim.savePrefs(); sim.loadTrees();
                } });
            } }, "tree-gen").start();
        } }).setNegativeButton("Zrušit", null).show();
    }
    @Override protected void onActivityResult(int rq, int rs, android.content.Intent data) {
        super.onActivityResult(rq, rs, data);
        if (rq != REQ_TREES || rs != RESULT_OK || data == null || data.getData() == null) return;
        final android.net.Uri u = data.getData();
        new Thread(new Runnable() { public void run() {
            String msg;
            try {
                String nm = "stromy.json";
                try { android.database.Cursor c = getContentResolver().query(u, new String[] { "_display_name" }, null, null, null); if (c != null) { if (c.moveToFirst() && c.getString(0) != null) nm = c.getString(0); c.close(); } } catch (Exception e) { }
                java.io.File dir = new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/layers"); dir.mkdirs();
                java.io.InputStream in = getContentResolver().openInputStream(u);
                java.io.File out = new java.io.File(dir, nm.replaceAll("[^\\p{L}\\p{N} ._-]", "_"));
                try { CloudsActivity.copy(in, out, -1, new CloudsActivity.Prog() { public boolean step(String w2, double f) { return true; } }); } finally { in.close(); }
                msg = "Vrstva uložena do MAROS/layers: " + out.getName();
            } catch (Exception e) { msg = "Nejde uložit: " + e.getMessage(); }
            final String m2 = msg;
            runOnUiThread(new Runnable() { public void run() { toast(m2); sim.loadTrees(); } });
        } }).start();
    }

    @Override
    protected void onResume() {
        super.onResume();
        resumed = true; feed.start(this); if (sim != null) sim.rcIn.open();
        if (sim != null && started) sim.reloadCloudPlacesIfChanged();           // v panelu modelů / mračen mohlo být něco vyjmuto z mapy
        if (glv != null) glv.onResume();
        if (audio != null && started) audio.start();
        sensors();
    }

    private boolean resumed, sensOn, locOn;

    /** Senzor natoceni a GPS jen kdyz je rezim potrebuje (setri baterii). */
    private void sensors() {
        boolean wantS = resumed && started && sim != null && sim.mode == SimView.OPCAM;
        boolean wantL = resumed && started && sim != null;   // poloha operatora: znacka ve vsech rezimech, cil, kamera
        if (wantS && !sensOn) { android.hardware.Sensor rv = sm.getDefaultSensor(android.hardware.Sensor.TYPE_ROTATION_VECTOR); if (rv != null) sm.registerListener(this, rv, android.hardware.SensorManager.SENSOR_DELAY_GAME); sensOn = true; }
        if (!wantS && sensOn) { sm.unregisterListener(this); sensOn = false; }
        if (wantL && !locOn) { PhoneGps.get(this).acquire(this); locOn = true; }          // spolecna GPS aplikace
        if (!wantL && locOn) { PhoneGps.get(this).release(this, 120000); locOn = false; }
    }

    @Override
    protected void onPause() {
        resumed = false; feed.stop(); if (sim != null) sim.rcIn.close();
        if (glv != null) glv.onPause();
        if (audio != null) audio.stop();
        sensors();
        super.onPause();
    }

    private android.location.Location loc;

    public void onLocationChanged(android.location.Location l) {
        if (loc != null && android.location.LocationManager.NETWORK_PROVIDER.equals(l.getProvider()) && android.location.LocationManager.GPS_PROVIDER.equals(loc.getProvider())
                && l.getTime() - loc.getTime() < 10000) return;               // GPS ma prednost
        loc = l;
        if (sim == null) return;
        sim.opLat = l.getLatitude(); sim.opLon = l.getLongitude(); sim.opPos = true;
    }
    public void onStatusChanged(String p, int s, Bundle b) { }
    public void onProviderEnabled(String p) { }
    public void onProviderDisabled(String p) { }

    /** Natoceni zadni kamery telefonu ve svete: smer = -Z zarizeni, horni okraj obrazovky podle otoceni displeje. */
    public void onSensorChanged(android.hardware.SensorEvent ev) {
        if (sim == null) return;
        try {                                                              // nektere telefony posilaji 5 hodnot a starsi Android to neunese
            float[] v = ev.values.length > 4 ? java.util.Arrays.copyOf(ev.values, 4) : ev.values;
            android.hardware.SensorManager.getRotationMatrixFromVector(rot, v);
        } catch (Throwable t) { return; }
        double dx = -rot[2], dy = -rot[5], dz = -rot[8];                      // R * (0,0,-1): vychod, sever, nahoru
        int r = getWindowManager().getDefaultDisplay().getRotation();
        double ux, uy, uz;                                                    // horni okraj obrazovky ve svete
        switch (r) {
            case android.view.Surface.ROTATION_90: ux = rot[0]; uy = rot[3]; uz = rot[6]; break;
            case android.view.Surface.ROTATION_180: ux = -rot[1]; uy = -rot[4]; uz = -rot[7]; break;
            case android.view.Surface.ROTATION_270: ux = -rot[0]; uy = -rot[3]; uz = -rot[6]; break;
            default: ux = rot[1]; uy = rot[4]; uz = rot[7];
        }
        double yaw = Math.toDegrees(Math.atan2(dx, dy)), pitch = Math.toDegrees(Math.asin(Math.max(-1, Math.min(1, dz))));
        double sY = Math.sin(Math.toRadians(yaw)), cY = Math.cos(Math.toRadians(yaw)), sP = Math.sin(Math.toRadians(pitch)), cP = Math.cos(Math.toRadians(pitch));
        double rx = cY, ry = -sY, upx = -sY * sP, upy = -cY * sP, upz = cP;   // osy kamery bez naklonu (jako SimView)
        double roll = Math.toDegrees(Math.atan2(ux * rx + uy * ry, ux * upx + uy * upy + uz * upz));
        sim.opYaw = (yaw + 360) % 360; sim.opPitch = pitch; sim.opRoll = roll;
        sim.opValid = loc != null;
    }

    public void onAccuracyChanged(android.hardware.Sensor s, int a) { }

    @Override
    protected void onDestroy() {
        started = false;
        h.removeCallbacks(tick);
        h.removeCallbacks(vmTick); VirtualModule.get().stop();
        if (audio != null) audio.stop();
        if (pip != null) pip.stop();
        api.shutdown();
        if (sim != null) { sim.savePrefs(); sim.shutdown(); }
        multiStop();
        super.onDestroy();
    }
}
