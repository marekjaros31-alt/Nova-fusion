package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.app.DownloadManager;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.net.Uri;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.text.InputType;
import android.view.GestureDetector;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import cz.maros.phonemodule.MainActivity;
import cz.maros.phonemodule.compat.Bar;
import cz.maros.phonemodule.compat.Btn;
import cz.maros.phonemodule.compat.Grid;
import cz.maros.phonemodule.compat.Look;

import org.json.JSONObject;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Operator mode: this phone controls another MAROS module (e.g. Galaxy W)
 * over Wi-Fi. Finds it automatically from its UDP beacon.
 */
public class OperatorActivity extends Activity implements Discovery.Listener, RemoteApi.EventListener, android.location.LocationListener,
        android.location.GpsStatus.Listener, cz.maros.phonemodule.compat.SatSink,
        android.location.GpsStatus.NmeaListener, cz.maros.phonemodule.compat.Nmea.Sink {

    public static final String PREFS = "maros";

    private final Handler h = new Handler();
    private SharedPreferences prefs;
    private RemoteApi api;
    private Discovery discovery;
    private MjpegView video;
    private HudView hud;
    private JoystickView joy;
    private List<Discovery.Device> devices = new ArrayList<Discovery.Device>();
    private String currentUrl = "";
    private boolean virtual;
    private boolean torch;
    private boolean resumed;
    private float d;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        HeadingCal.init(this);                                   // kalibrace severu kompasu zarizeni (panel IMU)
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON
                | WindowManager.LayoutParams.FLAG_FULLSCREEN);
        d = getResources().getDisplayMetrics().density;
        prefs = getSharedPreferences(PREFS, Context.MODE_PRIVATE);
        api = new RemoteApi(h);
        // cookie s heslem pro vzdaleny pristup (ZeroTier) sdili vsechny HTTP pozadavky aplikace (API, obraz, mapa, SLAM)
        try { if (java.net.CookieHandler.getDefault() == null) java.net.CookieHandler.setDefault(new java.net.CookieManager(null, java.net.CookiePolicy.ACCEPT_ALL)); } catch (Throwable ignored) { }
        RemoteApi.auth = new RemoteApi.AuthListener() {
            public void needLogin(final String base, final String msg) { h.post(new Runnable() { public void run() { askPassword(base, msg); } }); }
        };

        FrameLayout root = new FrameLayout(this);
        root.setBackgroundColor(Color.BLACK);

        video = new MjpegView(this);
        video.setRotation90(prefs.getInt("op.rot", 0));
        video.setMirror(prefs.getBoolean("op.mirror", false));
        root.addView(video, new FrameLayout.LayoutParams(-1, -1));
        videoGestures();

        // nativni mapa operatora (nezavisla na webove mape modulu): GPS + IMU tohoto telefonu + data z modulu
        opImu = new OperatorSensors(this);
        map = new OperatorMapView(this, opImu);
        map.setOperatorFilter(opKf);
        map.onSimulate = new Runnable() { public void run() { simulate(true); } };
        map.onSendRoute = new Runnable() { public void run() {
            String js = map.routeJson();
            if (js == null) return;
            if (currentUrl.length() == 0) { hud.showToast("Modul není připojen"); return; }
            api.postJson("/api/route", js, new RemoteApi.Result() { public void done(org.json.JSONObject o, String err) {
                hud.showToast(err == null ? "Trasa odeslána do modulu (uložená pro podvozek / letový kontrolér)" : "Trasu se nepodařilo odeslat: " + err);
            } });
        } };
        map.leftInset = dp(RAIL + 4);
        map.onMiniTap = new Runnable() { public void run() { if (!mapOn) toggleMap(); } };

        // SLAM mapa z modulu: okno vedle nahledu, klepnuti = cela obrazovka a zpet
        slam = new SlamView(this);
        slam.setVisibility(View.GONE);
        slam.onTap = new Runnable() { public void run() { slamState = slamState == 1 ? 2 : 1; layoutMap(); } };
        slam.onCmd = new SlamView.Cmd() {
            public void send(String k, String v) {
                if ("reset".equals(k)) {
                    new AlertDialog.Builder(OperatorActivity.this).setTitle("Nová SLAM mapa").setMessage("Stávající mapa v modulu se zahodí (ulož ji dřív).")
                            .setPositiveButton("Začít novou", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { api.post("/api/slam", p("reset", "1"), toastResult("SLAM: nová mapa")); } })
                            .setNegativeButton("Zrušit", null).show();
                    return;
                }
                if ("tasks".equals(k)) { tasksDialog(); return; }
                if ("freeMap".equals(k)) {                  // volne mapovani lidarem bez pripravene mapy (plan domu zustane v panelu Domy)
                    new AlertDialog.Builder(OperatorActivity.this).setTitle("Mapovat bez plánu domu?").setMessage("Robot přestane používat plán domu a SLAM bude volně mapovat jen z lidaru (čtvercová síť). Plán v panelu Domy zůstane.")
                            .setPositiveButton("Mapovat bez plánu", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) { api.post("/api/slam/prior", p("clear", "1"), toastResult("SLAM mapuje bez plánu domu")); } })
                            .setNegativeButton("Zrušit", null).show();
                    return;
                }
                if (k.startsWith("nav.")) {                     // autonomni jizda (POST /api/nav)
                    final String nk = k.substring(4);
                    if (("goto".equals(nk) || "explore".equals(nk)) && !navArmed) {
                        final String fv = v;
                        new AlertDialog.Builder(OperatorActivity.this).setTitle("Autonomní jízda")
                                .setMessage("Robot se rozjede sám. Zastaví ho joystick, STOP, STOP JÍZDY nebo kokpit.\nPokračovat?")
                                .setPositiveButton("Jeď", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { navArmed = true; send("nav." + nk, fv); } })
                                .setNegativeButton("Zrušit", null).show();
                        return;
                    }
                    api.post("/api/nav", p(nk, v), new RemoteApi.Result() {
                        public void done(JSONObject o, String err) {
                            JSONObject nv = o != null ? o.optJSONObject("nav") : null;
                            hud.showToast(err != null ? "Jízda: " + err : nv != null ? "Jízda: " + nv.optString("state") : "Jízda: OK");
                        }
                    });
                    return;
                }
                api.post("/api/slam", p(k, v), new RemoteApi.Result() {
                    public void done(JSONObject o, String err) { hud.showToast(err != null ? "SLAM: " + err : o.has("removed") ? "Mapa zostřena: odstraněno " + o.optInt("removed") + " bodů rozmazaných stěn" : o.has("saved") ? "Uloženo v modulu: " + o.optString("saved") : "SLAM: " + (o.optBoolean("running") ? "běží" : "pozastaveno")); }
                });
            }
        };
        slamState = prefs.getInt("op.slam", 1);     // okno SLAM je videt (vypnout tlacitkem SLAM)
        root.addView(slam, new FrameLayout.LayoutParams(-1, -1));
        // 3D mapa na grafickem cipu: plocha hned pod mapou (stejna volba jako v simulaci)
        if (getSharedPreferences("operator_map", MODE_PRIVATE).getBoolean("sim.gl", true) && GlTerrain.supported(this)) {
            try { GlTerrain g = new GlTerrain(this); root.addView(g, new FrameLayout.LayoutParams(-1, -1)); map.setGl(g); } catch (Throwable t) { map.setGl(null); }
        }
        root.addView(map, new FrameLayout.LayoutParams(-1, -1));

        hud = new HudView(this);
        hud.video = video;
        // nula IMU = osa kamery (od 1.3); stare doladeni z drivejsich verzi (jiny vypocet) se zahodi
        prefs.edit().remove("op.zeroR").remove("op.zeroP").commit();
        hud.zeroRoll = prefs.getFloat("op.zeroR2", 0);
        hud.zeroPitch = prefs.getFloat("op.zeroP2", 0);
        hud.leftInset = dp(RAIL + 4);
        hud.device = "hledám modul…";
        root.addView(hud, new FrameLayout.LayoutParams(-1, -1));

        joy = new JoystickView(this);
        int js = dp(150);
        FrameLayout.LayoutParams jl = new FrameLayout.LayoutParams(js, js, Gravity.BOTTOM | Gravity.RIGHT);   // joystick vpravo (palec prave ruky)
        jl.setMargins(0, 0, dp(16), dp(34));
        root.addView(joy, jl);
        joy.setListener(new JoystickView.Listener() {
            public void onMove(float x, float y, boolean active) {
                if (!active) { api.drive(0, 0); h.postDelayed(stopAgain, 200); }
            }
        });

        // svislá lišta vlevo: STOP je vždy vidět, pod ním nejčastější věci, všechno ostatní je v přehledu Panely
        LinearLayout rail = new LinearLayout(this); rail.setOrientation(LinearLayout.VERTICAL); rail.setPadding(dp(4), dp(30), dp(4), 0);
        Btn stop = railBtn("stop", "STOP", new Runnable() { public void run() { stopChassis(); } });
        stop.setBackgroundColor(0xF0B71C1C); stop.setTextSize(12); rail.addView(stop);
        LinearLayout col = new LinearLayout(this); col.setOrientation(LinearLayout.VERTICAL); col.setPadding(0, 0, 0, dp(6));
        Btn pn = railBtn("grid", "Panely", new Runnable() { public void run() { panels(panelBox == null); } }); pn.setBackgroundColor(0xF01565C0); col.addView(pn);
        // prepinani mezi moduly: klepnuti = seznam se stavem, podrzeni = dalsi modul online
        modBtn = railBtn("module", "Modul", new Runnable() { public void run() { chooseDevice(); } });
        modBtn.setOnLongClickListener(new View.OnLongClickListener() { public boolean onLongClick(View v) { nextModule(); return true; } });
        col.addView(modBtn);
        col.addView(railBtn("photo", "Foto", new Runnable() { public void run() { photo(); } }));
        torchBtn = railBtn("light", "Světlo", new Runnable() { public void run() { torch(); } });
        col.addView(torchBtn);
        col.addView(railBtn("zoom", "Zoom", new Runnable() { public void run() { zoomMenu(); } }));
        mapBtn = railBtn("map", "Mapa", new Runnable() { public void run() { toggleMap(); } });
        col.addView(mapBtn);
        slamBtn = railBtn("slam", "SLAM", new Runnable() { public void run() { slamState = slamState == 0 ? 1 : 0; prefs.edit().putInt("op.slam", slamState == 0 ? 0 : 1).commit(); layoutMap(); } });
        col.addView(slamBtn);
        col.addView(railBtn("cube", "Simulace", new Runnable() { public void run() { simulate(false); } }));
        ScrollView sv = new ScrollView(this); sv.setVerticalScrollBarEnabled(false);
        sv.addView(col); rail.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        buttons = rail;
        root.addView(rail, new FrameLayout.LayoutParams(dp(RAIL), -1, Gravity.LEFT));
        root.post(new Runnable() { public void run() { layoutMap(); } });                                  // nahled mapy na hlavni obrazovce

        setContentView(root);

        virtual = getIntent() != null && getIntent().getBooleanExtra("virtual", false);
        discovery = new Discovery(this, h, this);
        if (virtual) {                                            // virtuální modul simulace: jen on, nic se neukládá jako poslední modul
            connect(VirtualModule.URL, false);
            hud.showToast("Virtuální robot ze simulace – data, video a řízení jdou do simulace. Zpět = návrat do simulace");
        } else {
            discovery.start();
            String last = prefs.getString("op.lastUrl", "");
            if (last.length() > 0) connect(last, false);
        }
    }

    private static final int RAIL = 76;
    private Btn railBtn(String icon, String label, Runnable r) {
        Btn b = Look.tile(this, icon, label, 20, r); b.setPadding(0, dp(9), 0, dp(4)); b.setBackgroundColor(0xD9101820);
        b.setLayoutParams(new LinearLayout.LayoutParams(-1, dp(56)));
        return b;
    }

    private int dp(int v) { return Math.round(v * d); }

    // ------------------------------------------------------------ přehled panelů (dlaždice po skupinách)
    private FrameLayout panelBox;
    private void tile(Grid g, String icon, String label, final Runnable r) {
        Btn b = Look.tile(this, icon, label, 28, new Runnable() { public void run() { panels(false); r.run(); } });
        b.setPadding(0, dp(12), 0, dp(6)); b.setBackgroundColor(0xFF263238); g.addView(b);
    }
    private Grid group(LinearLayout l, String title) { l.addView(Look.section(this, title)); Grid g = new Grid(this, 100, 84, 4); l.addView(g, new LinearLayout.LayoutParams(-1, -2)); return g; }

    private void panels(boolean on) {
        if (!on) { if (panelBox != null) { ((ViewGroup) panelBox.getParent()).removeView(panelBox); panelBox = null; } return; }
        panels(false);
        panelBox = new FrameLayout(this); panelBox.setBackgroundColor(Look.BG); panelBox.setClickable(true);
        LinearLayout v = new LinearLayout(this); v.setOrientation(LinearLayout.VERTICAL);
        Bar bar = new Bar(this); bar.title("Panely"); Btn bk = new Btn(this); bk.setText("Zpět"); bk.setOnClickListener(new View.OnClickListener() { public void onClick(View x) { panels(false); } }); bar.addView(bk); v.addView(bar);
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding(dp(10), 0, dp(10), dp(24));
        Grid g = group(l, "Létání a jízda");
        tile(g, "route", "Plánovač misí", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, MissionActivity.class)); } });
        tile(g, "drone", "INAV", new Runnable() { public void run() { inavPanel(); } });
        tile(g, "wheels", "Podvozek", new Runnable() { public void run() { chassisPanel(); } });
        tile(g, "blocks", "NAV PROG", new Runnable() { public void run() { String[][] dn = deviceLists(); Intent bi = new Intent(OperatorActivity.this, BlockProgActivity.class); bi.putExtra("urls", dn[0]); bi.putExtra("names", dn[1]); startActivity(bi); } });
        tile(g, "cube", "Simulace 3D", new Runnable() { public void run() { simulate(false); } });
        tile(g, "game", "Hra", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, GameActivity.class)); } });
        g = group(l, "Poloha a senzory");
        tile(g, "sat", "GPS a RTK", new Runnable() { public void run() { gnssDiag(); } });
        tile(g, "horizon", "IMU a kompasy", new Runnable() { public void run() { imuPanel(); } });
        tile(g, "lidar", "Lidary a ToF", new Runnable() { public void run() { sensorsPanel(); } });
        tile(g, "lidar3d", "3D lidar", new Runnable() { public void run() { String[][] dn = deviceLists(); Intent li = new Intent(OperatorActivity.this, Lidar3DActivity.class); li.putExtra("urls", dn[0]); li.putExtra("names", dn[1]); startActivity(li); } });
        tile(g, "diag", "Diagnostika", new Runnable() { public void run() { diagPanel(); } });
        g = group(l, "Obraz");
        tile(g, "eye", "Vize", new Runnable() { public void run() { visionPanel(); } });
        tile(g, "stereo", "Stereo hloubka", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, StereoActivity.class)); } });
        tile(g, "video", "Zdroj obrazu", new Runnable() { public void run() { menuAct(31); } });
        tile(g, "photo", "Kamera modulu", new Runnable() { public void run() { menuAct(15); } });
        tile(g, "quality", "Kvalita obrazu", new Runnable() { public void run() { menuAct(2); } });
        tile(g, "focus", "Zaostřit", new Runnable() { public void run() { menuAct(17); } });
        tile(g, "rotate", "Otočit o 90°", new Runnable() { public void run() { menuAct(3); } });
        tile(g, "mirror", video.getMirror() ? "Nezrcadlit" : "Zrcadlit", new Runnable() { public void run() { menuAct(4); } });
        tile(g, "data", "Uložit snímek", new Runnable() { public void run() { menuAct(18); } });
        g = group(l, "Rádio a spojení");
        tile(g, "radio", "Komunikace", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, RadioActivity.class)); } });
        tile(g, "chat", "Komunikační centrum", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, MeshActivity.class)); } });
        tile(g, "ble", "Mesh BLE", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, cz.maros.phonemodule.compat.MeshtasticActivity.class)); } });
        tile(g, "balloon", "Meteobalóny", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, SondeActivity.class)); } });
        g = group(l, "Modely a data");
        tile(g, "house", "Domy", new Runnable() { public void run() { properties(); } });
        tile(g, "model", "3D modely", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, ModelsActivity.class)); } });
        tile(g, "cloud", "Mračna bodů", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, CloudsActivity.class)); } });
        tile(g, "splat", "3D památky", new Runnable() { public void run() { menuAct(34); } });
        tile(g, "data", "Data a mapy", new Runnable() { public void run() { dataPanel(); } });
        tile(g, "sync", "Synchronizace telefonů", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, SyncActivity.class)); } });
        g = group(l, "Připojený modul" + (currentUrl.length() > 0 ? " – " + moduleName(currentUrl) : ""));
        tile(g, "module", "Vybrat modul", new Runnable() { public void run() { menuAct(0); } });
        tile(g, "ip", "Zadat IP", new Runnable() { public void run() { menuAct(1); } });
        tile(g, "diag", "Stav modulu", new Runnable() { public void run() { menuAct(21); } });
        tile(g, "file", "Soubory", new Runnable() { public void run() { menuAct(19); } });
        tile(g, "photo", "Fotky", new Runnable() { public void run() { menuAct(20); } });
        tile(g, "map", "Mapa modulu", new Runnable() { public void run() { menuAct(13); } });
        tile(g, "phone", "Displej modulu", new Runnable() { public void run() { menuAct(16); } });
        tile(g, "light", "Rozsvítit displej", new Runnable() { public void run() { menuAct(8); } });
        tile(g, "bell", "Pípnout", new Runnable() { public void run() { menuAct(7); } });
        tile(g, "phone", "Zavibrovat", new Runnable() { public void run() { menuAct(6); } });
        tile(g, "zero", "Nula IMU", new Runnable() { public void run() { menuAct(5); } });
        tile(g, "trash", "Smazat trasy", new Runnable() { public void run() { Ui.confirm(OperatorActivity.this, "Smazat trasy?", "Smažou se trasy na mapě i v modulu.", new Runnable() { public void run() { menuAct(14); } }); } });
        tile(g, "update", "Aktualizovat modul", new Runnable() { public void run() { menuAct(22); } });
        tile(g, "link", "Vzdálený přístup", new Runnable() { public void run() { menuAct(23); } });
        g = group(l, "Hlava");
        tile(g, "head", hud.headServo() ? "Vypnout serva" : "Zapnout serva", new Runnable() { public void run() { menuAct(10); } });
        tile(g, "zero", "Na střed", new Runnable() { public void run() { menuAct(11); } });
        tile(g, "lidar", hud.headScan() ? "Zastavit scan" : "Scan", new Runnable() { public void run() { menuAct(12); } });
        g = group(l, "Aplikace");
        tile(g, "settings", "Nastavení", new Runnable() { public void run() { startActivity(new Intent(OperatorActivity.this, SettingsActivity.class)); } });
        tile(g, "phone", "Přepnout na režim Modul", new Runnable() { public void run() { menuAct(9); } });
        ScrollView sv = new ScrollView(this); sv.addView(l); v.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        panelBox.addView(v); FrameLayout.LayoutParams pp = new FrameLayout.LayoutParams(-1, -1); pp.leftMargin = dp(RAIL); ((ViewGroup) video.getParent()).addView(panelBox, pp);   // lišta se STOP zůstane vidět
    }
    /** Otočení displeje: náhledy a údaje přes obraz přepočítat na novou šířku. */
    @Override public void onConfigurationChanged(android.content.res.Configuration c) { super.onConfigurationChanged(c); h.postDelayed(new Runnable() { public void run() { layoutMap(); } }, 120); }
    @Override public void onBackPressed() { if (panelBox != null) panels(false); else super.onBackPressed(); }

    // ------------------------------------------------------------ connection

    private Btn modBtn, torchBtn, mapBtn, slamBtn;
    private JSONObject camSt;
    private double pinchR = 1;
    private long zoomSentAt;

    // ------------------------------------------------------------ zoom kamery (prsty na videu) a svetlo

    private double zMin() { return camSt != null ? camSt.optDouble("zoomMin", 1) : 1; }
    private double zMax() { return camSt != null ? camSt.optDouble("zoomMax", 1) : 1; }
    private double zNow() { return camSt != null ? camSt.optDouble("zoomRatio", 1) : 1; }
    private double zNative() { return camSt != null ? camSt.optDouble("nativeZoom", 1) : 1; }

    private void sendZoom(double r, boolean fin) {
        r = Math.max(zMin(), Math.min(zMax(), r));
        long now = System.currentTimeMillis();
        if (!fin && now - zoomSentAt < 150) return;
        zoomSentAt = now;
        api.post("/api/camera", p("zoomRatio", String.format(Locale.US, "%.2f", r)), null);
        if (camSt != null) try { camSt.put("zoomRatio", r); } catch (Exception ignored) { }
        double n = zNative();
        hud.showToast(String.format(Locale.US, "Zoom %.1f×", r).replace('.', ',')
                + (n > 1.05 ? (r <= n * 1.02 ? String.format(Locale.US, "  ✓ bez ztráty (nativně do %.1f×)", n) : String.format(Locale.US, "  ⚠ jen zvětšuje (nativně do %.1f×)", n)).replace('.', ',') : ""));
    }

    private void videoGestures() {
        final ScaleGestureDetector sg = new ScaleGestureDetector(this, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            public boolean onScaleBegin(ScaleGestureDetector d) { pinchR = zNow(); return zMax() > zMin() + 0.01; }
            public boolean onScale(ScaleGestureDetector d) { pinchR = Math.max(zMin(), Math.min(zMax(), pinchR * d.getScaleFactor())); sendZoom(pinchR, false); return true; }
            public void onScaleEnd(ScaleGestureDetector d) { sendZoom(pinchR, true); }
        });
        final GestureDetector gd = new GestureDetector(this, new GestureDetector.SimpleOnGestureListener() {
            public boolean onDown(MotionEvent e) { return true; }
            public boolean onSingleTapConfirmed(MotionEvent e) { if (mapOn) toggleMap(); return true; }
            public boolean onDoubleTap(MotionEvent e) {                 // dvojklepnuti: 1x <-> nativni zoom
                if (zMax() <= zMin() + 0.01) { hud.showToast("Kamera zoom nemá"); return true; }
                double n = zNative() > 1.05 ? zNative() : Math.min(2, zMax());
                sendZoom(zNow() > 1.05 ? 1 : n, true);
                return true;
            }
        });
        video.setOnTouchListener(new View.OnTouchListener() {
            public boolean onTouch(View v, MotionEvent e) {
                sg.onTouchEvent(e);
                if (!sg.isInProgress()) gd.onTouchEvent(e);
                return true;
            }
        });
    }

    private void zoomMenu() {
        if (zMax() <= zMin() + 0.01) { hud.showToast("Kamera zoom nemá"); return; }
        final double n = zNative();
        final List<Double> vals = new ArrayList<Double>();
        List<String> names = new ArrayList<String>();
        vals.add(1.0); names.add("1× (bez zoomu)");
        if (n > 1.05) { vals.add(n); names.add(String.format(Locale.US, "Nativní %.1f× – nejvíc bez ztráty ostrosti", n).replace('.', ',')); }
        double[] steps = { 2, 4, 8 };
        for (double st : steps) if (st <= zMax() + 0.01 && Math.abs(st - n) > 0.2) { vals.add(st); names.add(String.format(Locale.US, "%.0f×%s", st, st > n * 1.02 ? " (zvětšuje)" : "")); }
        if (zMax() > 8.5) { vals.add(zMax()); names.add(String.format(Locale.US, "Max %.0f× (zvětšuje)", zMax())); }
        if (zMin() < 0.99) { vals.add(0, zMin()); names.add(0, String.format(Locale.US, "%.1f× (širokoúhlá)", zMin()).replace('.', ',')); }
        String info = camSt != null && camSt.has("sensorW") ? "Senzor " + camSt.optInt("sensorW") + "×" + camSt.optInt("sensorH") + " px, stream " + camSt.optInt("w") + "×" + camSt.optInt("h")
                + String.format(Locale.US, ", teď %.1f×", zNow()).replace('.', ',') + "\nNa videu: dva prsty = zoom, dvojklepnutí = 1× / nativní" : "Na videu: dva prsty = zoom, dvojklepnutí = 1× / nativní";
        new AlertDialog.Builder(this).setTitle("Zoom kamery").setMessage(null)
                .setItems(cz.maros.phonemodule.compat.Look.items(names.toArray(new String[0])), new DialogInterface.OnClickListener() {
                    public void onClick(DialogInterface d, int w) { sendZoom(vals.get(w), true); }
                }).setNegativeButton("Zavřít", null).show();
        hud.showToast(info);
    }

    private void updateTorchBtn() {
        if (torchBtn == null) return;
        boolean can = camSt == null || !camSt.optBoolean("running") || camSt.optBoolean("hasFlash");
        torchBtn.setBackgroundColor(torch ? 0xF0FFB300 : 0xD9101820);
        int tc = torch ? 0xFF1B1300 : can ? Look.TEXT : 0xFF6B7780; torchBtn.setTextColor(tc); torchBtn.icon("light", 20, tc);
    }

    /** Uzly slysene primo z Wi-Fi (i bez modulu Phone) + ty, ktere vidi modul. */
    private final NodeFeed feed = new NodeFeed();
    /** Podrzeni prstu na mape: anténa zakladny stoji presne tady. Vyska: dosavadni ze zakladny (GPS), jinak teren + 45 m (geoid v CR). */
    private void fixBase(final double lat, final double lon, double msl) {
        double[] b = map.basePos();
        if (b == null) { hud.showToast("RTK základna není slyšet – zapni ji ve stejné Wi-Fi"); return; }
        final double ht = !Double.isNaN(b[2]) ? b[2] : !Double.isNaN(msl) ? msl + 45 + 1.5 : Double.NaN;
        if (Double.isNaN(ht)) { hud.showToast("Neznám výšku – zadej polohu v GNSS › RTK › POLOHA"); return; }
        new AlertDialog.Builder(this).setTitle("Pevná poloha základny")
                .setMessage(String.format(Locale.US, "%.7f, %.7f\nvýška nad elipsoidem %.1f m\n\nTo je %.1f m od polohy, kterou základna vysílá teď. O tolik se posune i dron v mapě. Základna si polohu pamatuje i po restartu, a když ji přemístíš, musíš ji zadat znovu.",
                        lat, lon, ht, cz.maros.phonemodule.RoutePlan.distM(lat, lon, b[0], b[1])))
                .setPositiveButton("Nastavit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
                    hud.showToast(feed.fixBase(lat, lon, ht) ? "Posláno základně" : "Základnu telefon neslyší přímo – musí být ve stejné Wi-Fi");
                } }).setNegativeButton("Zrušit", null).show();
    }

    private void showNodes(JSONObject module) {
        if (map == null || !resumed) return;
        if (map.baseFix == null) map.baseFix = new OperatorMapView.BaseFix() { public void fix(double la, double lo, double msl) { fixBase(la, lo, msl); } };
        JSONObject o = feed.nodes(module);
        String[] lb = new String[1];
        map.setBase(BaseStation.find(o, lb), lb[0]);
        map.setRovers(Rovers.find(o, 10000));
    }

    /** Ostatni moduly v siti do mapy: stav kazde 2 s, trasa kazdych 30 s. */
    private long othersTick;
    private int baseTick;
    private final Runnable othersPoll = new Runnable() {
        public void run() {
            if (!resumed) return;
            if (map != null) { String[][] dn = deviceLists(); map.setDevices(dn[0], dn[1]); }
            final boolean trackToo = android.os.SystemClock.uptimeMillis() - othersTick > 30000;
            if (trackToo) othersTick = android.os.SystemClock.uptimeMillis();
            if (map != null && currentUrl.length() > 0) {                                  // RTK zakladna a rovery (Sensor Hub, dron) do mapy, kazde ~2 s
                api.getFrom(currentUrl, "/api/gnss/nodes", 2500, new RemoteApi.Result() {
                    public void done(JSONObject o, String err) { showNodes(o); }
                });
            } else showNodes(null);
            java.util.Set<String> alive = new java.util.HashSet<String>();
            for (final Discovery.Device dv : devices) {
                final String u = dv.url();
                if (u.equals(currentUrl)) { map.removeOther(u); continue; }
                alive.add(u);
                api.getFrom(u, "/api/status", 1500, new RemoteApi.Result() {
                    public void done(JSONObject o, String err) {
                        if (o == null || u.equals(currentUrl)) return;
                        map.updateOther(u, dv.name, o);
                        if (trackToo) api.getFrom(u, "/api/track", 3000, new RemoteApi.Result() {
                            public void done(JSONObject t, String e2) { if (t != null) map.seedOther(u, t); }
                        });
                    }
                });
            }
            h.postDelayed(this, 2000);
        }
    };

    private void connect(String url, boolean remember) {
        String prev = currentUrl;
        if (prev.length() > 0 && !prev.equals(url)) {
            // prepnuti na jiny modul: stary zastavit (joystick), data starého zahodit
            api.stopDrive(prev);
            hud.clearModule();
            if (map != null) map.resetModule();
            hud.showToast("Přepnuto na " + moduleName(url));
            if (map != null) map.removeOther(url);
        }
        currentUrl = url;
        if (!virtual) rememberModule(url, moduleName(url));
        updateModBtn();
        if (remember) prefs.edit().putString("op.lastUrl", url).commit();
        api.setBase(url);
        if (slam != null) slam.setModule(url);
        if (map != null) {
            map.setModule(url);
            api.get("/api/track", new RemoteApi.Result() {      // trasy zaznamenane v modulu
                public void done(JSONObject o, String err) { if (o != null && err == null) map.seedTracks(o); }
            });
        }
        hud.device = url.replace("http://", "");
        hud.link = false;
        if (resumed) startLive();
    }

    private void startLive() {
        if (currentUrl.length() == 0) return;
        video.start(videoUrl());
        api.startEvents(this);
    }

    /** Obraz: kamera modulu (vychozi), nebo vybrana ESP32-CAM (op.src = IP). */
    private String videoUrl() {
        String ip = prefs.getString("op.src", "");
        if (ip.length() > 0) return EspCams.streamUrl(ip);
        return currentUrl + "/stream?fps=" + prefs.getInt("op.fps", 15);
    }

    private void videoSource() {
        final List<String> cams = EspCams.known(this);
        List<String> it = new ArrayList<String>();
        String cur = prefs.getString("op.src", "");
        it.add((cur.length() == 0 ? "● " : "") + "Kamera modulu" + (currentUrl.length() > 0 ? " (" + currentUrl.replace("http://", "") + ")" : ""));
        for (int i = 0; i < cams.size(); i++) it.add((cams.get(i).equals(cur) ? "● " : "") + EspCams.label(i, cams.get(i)));
        it.add("Hledat kamery ESP32-CAM v síti…");
        new AlertDialog.Builder(this).setTitle("Obraz").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dlg, int w) {
                if (w == 0) prefs.edit().putString("op.src", "").commit();
                else if (w <= cams.size()) prefs.edit().putString("op.src", cams.get(w - 1)).commit();
                else {
                    hud.showToast("Hledám ESP32-CAM (port 8081)…");
                    EspCams.scan(OperatorActivity.this, new EspCams.Done() { public void found(final List<String> ips) {
                        h.post(new Runnable() { public void run() {
                            hud.showToast(ips.isEmpty() ? "Žádná ESP32-CAM nenalezena (stejná Wi-Fi? port 8081)" : "Nalezeno kamer ESP32-CAM: " + ips.size());
                            if (!ips.isEmpty() && !isFinishing()) videoSource();
                        } });
                    } });
                    return;
                }
                if (resumed) { video.stop(); video.start(videoUrl()); }
            }
        }).show();
    }

    private void stopLive() {
        video.stop();
        api.stopEvents();
    }

    public void onDevices(List<Discovery.Device> list) {
        devices = list;
        updateModBtn();
        if (list.isEmpty()) return;
        boolean known = false;
        for (Discovery.Device dv : list) if (dv.url().equals(currentUrl)) known = true;
        // automatic: no device yet, or the current one is gone and the link is down
        if (!virtual && (currentUrl.length() == 0 || (!known && !hud.link))) {
            connect(list.get(0).url(), true);
            hud.showToast("Připojeno k " + list.get(0).label());
        }
    }

    public void onEvent(JSONObject o) {
        hud.update(o);
        map.update(o);
        JSONObject cam = o.optJSONObject("cam");
        if (cam != null) { torch = cam.optBoolean("torch"); camSt = cam; updateTorchBtn(); }
        if (o.has("ver")) checkModuleVersion(o.optString("ver"));
        if (o.has("ver")) hud.device = o.optString("ver").length() > 0
                ? currentUrl.replace("http://", "") + "  v" + o.optString("ver") : hud.device;
    }

    public void onLink(boolean up) {
        hud.link = up;
        hud.invalidate();
        if (up && !virtual) prefs.edit().putString("op.lastUrl", currentUrl).commit();
    }

    // ------------------------------------------------------------ automaticke ulohy (mise modulu)

    private void tasksDialog() {
        final String[] it = { "Automatické mapování (prozkoumat, uložit mapu, domů)", "Vysávání celé mapy", "Vysávání okolí 4 × 4 m", "Zmapovat a vysát",
                "Sekání trávy (celá mapa)", "Sekání okolí 8 × 8 m", "Domů (na start)", "Zastavit úlohu", "Nastavení úloh…", "Mapovat bez plánu domu (smazat připravenou mapu z robota)", "Podvozek a rychlost autonomie (až 300 %)…", "Záznamník trasy – zaznamenat, přesně opakovat, porovnat měření…", "Fúze polohy: RTK + optický tok PMW3901 + lidar…", "Překážky: ToF záchranná brzda a objíždění (lidar)…" };
        new AlertDialog.Builder(this).setTitle("Automatické úlohy").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w == 8) { taskSettings(); return; }
            if (w == 10) { chassisSpeed(); return; }
            if (w == 11) { teachDialog(); return; }
            if (w == 12) { fusionDialog(); return; }
            if (w == 13) { bypassDialog(); return; }
            if (w == 9) {
                new AlertDialog.Builder(OperatorActivity.this).setTitle("Mapovat bez plánu domu?").setMessage("Připravená mapa (plán domu) se z robota smaže a SLAM začne volně mapovat od aktuální polohy. Plán v panelu Domy zůstane – můžeš ho kdykoli nahrát znovu.")
                        .setPositiveButton("Smazat plán z robota", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) { api.post("/api/slam/prior", p("clear", "1"), toastResult("SLAM mapuje bez plánu domu")); } })
                        .setNegativeButton("Zrušit", null).show();
                return;
            }
            if (w == 7) { api.post("/api/nav", p("stop", "1"), toastResult("Úloha zastavena")); return; }
            final Map<String, String> q = new HashMap<String, String>();
            if (w == 6) q.put("home", "1");
            else {
                String[] ms = { "automap", "vacuum", "vacuum", "mapvacuum", "mow", "mow" };
                q.put("mission", ms[w]);
                if (w == 2) q.put("around", "4,4");
                if (w == 5) q.put("around", "8,8");
            }
            new AlertDialog.Builder(OperatorActivity.this).setTitle(it[w])
                    .setMessage("Robot pojede sám podle lidarového SLAM. Úlohu ukončí joystick, STOP nebo „Zastavit úlohu“. Nástroj (vysavač, žací motor) zapni ručně – modul ho zatím neovládá.\nSpustit?")
                    .setPositiveButton("Spustit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                        navArmed = true;
                        api.post("/api/nav", q, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                            JSONObject nv = o != null ? o.optJSONObject("nav") : null;
                            hud.showToast(err != null ? "Úloha: " + err : o.has("error") ? "Úloha nejde spustit: " + o.optString("error") : "Úloha: " + (nv != null ? nv.optString("state") : "spuštěna"));
                        } });
                    } }).setNegativeButton("Zrušit", null).show();
        } }).show();
    }

    /** Záznamník trasy v modulu (Navigator / TeachRepeat): záznam jízdy, body měření, přesné opakování a navázání, porovnání průjezdů. */
    private void teachDialog() {
        api.get("/api/nav", new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (o == null) { hud.showToast("Modul nedostupný: " + err); return; }
            final JSONObject t = o.optJSONObject("teach");
            if (t == null) { hud.showToast("Modul má starší verzi bez záznamníku – aktualizuj MAROS Phone v modulu"); return; }
            final boolean rec = t.optBoolean("recording");
            final org.json.JSONArray routes = t.optJSONArray("routes");
            String st = rec ? String.format(java.util.Locale.US, "Nahrávám „%s“: %.1f m, %d bodů, %d měření", t.optString("name"), t.optDouble("lenM", 0), t.optInt("pts"), t.optInt("marks")) : t.optString("msg", "");
            final String[] it = rec ? new String[] { "Bod měření tady (značka)", "Ukončit a uložit záznam" }
                    : new String[] { "Začít záznam trasy (jeď ručně nebo autonomně)", "Opakovat trasu od začátku…", "Navázat na trasu od nejbližšího bodu…" };
            new AlertDialog.Builder(OperatorActivity.this).setTitle(st.length() > 0 ? st : "Záznamník trasy").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                if (rec) { api.post("/api/nav", w == 0 ? p("rec", "mark") : p("rec", "stop"), toastResult(w == 0 ? "Bod měření označen" : "Trasa uložena")); return; }
                if (w == 0) {
                    final android.widget.EditText ed = new android.widget.EditText(OperatorActivity.this); ed.setText("trasa " + new java.text.SimpleDateFormat("d.M. HH.mm", java.util.Locale.US).format(new java.util.Date()));
                    new AlertDialog.Builder(OperatorActivity.this).setTitle("Název trasy").setView(cz.maros.phonemodule.compat.Look.pad(ed)).setPositiveButton("Nahrávat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                        Map<String, String> q = new HashMap<String, String>(); q.put("rec", "start"); q.put("name", ed.getText().toString()); api.post("/api/nav", q, toastResult("Nahrávám trasu – jeď"));
                    } }).setNegativeButton("Zrušit", null).show();
                    return;
                }
                if (routes == null || routes.length() == 0) { hud.showToast("Zatím žádná uložená trasa"); return; }
                final String[] rn = new String[routes.length()]; for (int i = 0; i < rn.length; i++) rn[i] = routes.optString(i);
                final boolean near = w == 2;
                new AlertDialog.Builder(OperatorActivity.this).setTitle(near ? "Navázat na trasu" : "Opakovat trasu").setItems(cz.maros.phonemodule.compat.Look.items(rn), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, final int k) {
                    new AlertDialog.Builder(OperatorActivity.this).setTitle(rn[k]).setMessage("Robot pojede trasu sám (SLAM, překážky objede lidarem). Převezmeš ho joystickem nebo STOP.\n\nNahrát cestou nové 3D mračno (lidar D800) a po dojetí ho porovnat s minulým průjezdem?")
                        .setPositiveButton("Jet a měřit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d3, int w3) { goRepeat(rn[k], near, true); } })
                        .setNeutralButton("Jen jet", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d3, int w3) { goRepeat(rn[k], near, false); } })
                        .setNegativeButton("Zrušit", null).show();
                } }).show();
            } }).show();
        } });
    }
    /** Objíždění překážek při jízdě po trase podle polohy (Bypass v modulu): zapnout, jak daleko od trasy, jak dlouho čekat. */
    private void bypassDialog() {
        api.get("/api/nav", new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (err != null) { hud.showToast("Nastavení: " + err); return; }
            JSONObject nv = o.optJSONObject("nav"); if (nv == null) nv = o; JSONObject pr = nv.optJSONObject("params"); if (pr == null) pr = new JSONObject();
            LinearLayout l = new LinearLayout(OperatorActivity.this); l.setOrientation(LinearLayout.VERTICAL); int pd = (int) (16 * getResources().getDisplayMetrics().density); l.setPadding(pd, pd / 3, pd, 0);
            final android.widget.CheckBox tg = new android.widget.CheckBox(OperatorActivity.this); tg.setText("ToF záchranná brzda vpředu – zastaví každou jízdu (i ruční) podle rychlosti"); tg.setChecked(pr.optBoolean("tofGuard", true)); l.addView(tg);
            TextView tz = new TextView(OperatorActivity.this); tz.setText("Brzdné zpomalení vozidla [m/s²] (RC auto, které jen dobíhá, ~1; s brzdou 2–4)"); l.addView(tz);
            final android.widget.EditText dc = new android.widget.EditText(OperatorActivity.this); dc.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL); dc.setText(String.format(java.util.Locale.US, "%.1f", pr.optDouble("tofDecel", 2))); l.addView(dc);
            TextView tm = new TextView(OperatorActivity.this); tm.setText("Rezerva před překážkou [m]"); l.addView(tm);
            final android.widget.EditText mg = new android.widget.EditText(OperatorActivity.this); mg.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL); mg.setText(String.format(java.util.Locale.US, "%.2f", pr.optDouble("tofMargin", 0.3))); l.addView(mg);
            final android.widget.CheckBox en = new android.widget.CheckBox(OperatorActivity.this); en.setText("Objíždět překážky na trase (jen s lidarem; jinak stát a čekat)"); en.setChecked(pr.optBoolean("bypass", true)); l.addView(en);
            TextView t1 = new TextView(OperatorActivity.this); t1.setText("Nejdál od trasy [m] (objíždí jen uvnitř hranice oblasti)"); l.addView(t1);
            final android.widget.EditText mx = new android.widget.EditText(OperatorActivity.this); mx.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL); mx.setText(String.format(java.util.Locale.US, "%.1f", pr.optDouble("bypassMax", 3))); l.addView(mx);
            TextView t2 = new TextView(OperatorActivity.this); t2.setText("Čekat před objížděním [s] (člověk, zvíře může odejít)"); l.addView(t2);
            final android.widget.EditText wt = new android.widget.EditText(OperatorActivity.this); wt.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL); wt.setText(String.format(java.util.Locale.US, "%.0f", pr.optDouble("bypassWait", 2))); l.addView(wt);
            TextView t3 = new TextView(OperatorActivity.this); t3.setTextSize(12); t3.setText("ToF je jen orientační záchrana vpředu: brzdná dráha = rezerva + rychlost × 0,3 s + rychlost² / (2 × zpomalení). Couvání a otáčení nebrzdí. Objíždí jen robot s lidarem (volí stranu s volnem); bez lidaru zastaví a čeká."); l.addView(t3);
            new AlertDialog.Builder(OperatorActivity.this).setTitle("Překážky").setView(l)
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
                    Map<String, String> q = new HashMap<String, String>(); q.put("bypass", en.isChecked() ? "1" : "0");
                    q.put("tofGuard", tg.isChecked() ? "1" : "0"); q.put("tofDecel", dc.getText().toString().replace(',', '.')); q.put("tofMargin", mg.getText().toString().replace(',', '.'));
                    q.put("bypassMax", mx.getText().toString().replace(',', '.')); q.put("bypassWait", wt.getText().toString().replace(',', '.'));
                    api.post("/api/nav", q, toastResult("Překážky: nastavení uloženo"));
                } }).setNegativeButton("Zrušit", null).show();
        } });
    }
    /** Fúze polohy v modulu (FlowFusion): stav, výška PMW3901 nad zemí, montáž senzoru. */
    private void fusionDialog() {
        api.get("/api/fusion", new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (o == null) { hud.showToast("Modul nedostupný nebo starší verze: " + err); return; }
            android.widget.LinearLayout l = new android.widget.LinearLayout(OperatorActivity.this); l.setOrientation(android.widget.LinearLayout.VERTICAL); l.setPadding(40, 10, 40, 0);
            android.widget.TextView tv = new android.widget.TextView(OperatorActivity.this);
            tv.setText(String.format(java.util.Locale.US, "Poloha z: %s · přesnost %.2f m\nOd posledního RTK fixu ujeto %.1f m\nMěřítko toku %.3f (kalibrací z RTK: %d)%s",
                    o.optString("src"), o.optDouble("sigmaM", 0), o.optDouble("travelSinceFixM", 0), o.optDouble("scale", 1), o.optInt("calibrations"),
                    o.has("checkPct") ? String.format(java.util.Locale.US, "\nKontrola tok vs. RTK: %+.1f %%", o.optDouble("checkPct")) : "")
                    + String.format(java.util.Locale.US, "\nKola (enkodéry): %s · měřítko %.3f (kalibrací %d)%s", o.optBoolean("odoLive") ? "posílají" : "podvozek neposílá odometrii", o.optDouble("odoScale", 1), o.optInt("odoCal"),
                        o.has("odoCheckPct") ? String.format(java.util.Locale.US, " · kola vs. RTK %+.1f %%", o.optDouble("odoCheckPct")) : "")
                    + (o.isNull("imuNorth") || !o.has("imuNorth") ? "\nKurz IMU vůči severu: zatím nezaměřen (popojeď s RTK fixem rovně 2 m)" : String.format(java.util.Locale.US, "\nKurz IMU vůči severu: %+.1f° (zaměřeno %d×)", o.optDouble("imuNorth"), o.optInt("imuNorthN"))));
            l.addView(tv);
            final android.widget.EditText hH = new android.widget.EditText(OperatorActivity.this); hH.setHint("výška čočky PMW3901 nad zemí [cm]"); hH.setText(String.valueOf(Math.round(o.optDouble("height", 0.08) * 100)));
            hH.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL); l.addView(hH);
            final android.widget.Spinner rot = new android.widget.Spinner(OperatorActivity.this);
            rot.setAdapter(new android.widget.ArrayAdapter<String>(OperatorActivity.this, android.R.layout.simple_spinner_dropdown_item, new String[] { "Senzor X vpřed (0°)", "otočený 90°", "otočený 180°", "otočený 270°" }));
            rot.setSelection(((o.optInt("rot", 0) / 90) % 4 + 4) % 4); l.addView(rot);
            final android.widget.CheckBox mir = new android.widget.CheckBox(OperatorActivity.this); mir.setText("Zrcadlit (senzor obráceně)"); mir.setChecked(o.optBoolean("mirror")); l.addView(mir);
            final android.widget.CheckBox odo = new android.widget.CheckBox(OperatorActivity.this); odo.setText("Kolové enkodéry při výpadku RTK (když tok nestačí)"); odo.setChecked(o.optBoolean("useOdo", true)); l.addView(odo);
            // zdroj optického toku v sestavě: automaticky, podvozek, nebo Sensor Hub (podle toho, co právě posílá data)
            final java.util.List<String> ids = new java.util.ArrayList<String>(), names = new java.util.ArrayList<String>();
            ids.add("auto"); names.add("Zdroj toku: automaticky (podvozek, jinak hub)");
            org.json.JSONArray fs = o.optJSONArray("flowSources");
            if (fs != null) for (int i = 0; i < fs.length(); i++) { org.json.JSONObject x = fs.optJSONObject(i); if (x == null) continue; ids.add(x.optString("id")); names.add("Zdroj toku: " + x.optString("name") + (x.optLong("ageMs") < 2000 ? " (posílá)" : " (ticho)")); }
            String cur = o.optString("flowSrc", "auto"); if (!ids.contains(cur)) { ids.add(cur); names.add("Zdroj toku: " + cur + " (teď ticho)"); }
            if (!ids.contains("chassis")) { ids.add("chassis"); names.add("Zdroj toku: podvozek"); }
            final android.widget.Spinner src = new android.widget.Spinner(OperatorActivity.this);
            src.setAdapter(new android.widget.ArrayAdapter<String>(OperatorActivity.this, android.R.layout.simple_spinner_dropdown_item, names));
            src.setSelection(Math.max(0, ids.indexOf(cur))); l.addView(src);
            new AlertDialog.Builder(OperatorActivity.this).setTitle("Fúze polohy RTK + PMW3901 + kola").setView(l)
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                    Map<String, String> q = new HashMap<String, String>();
                    try { q.put("height", String.valueOf(Double.parseDouble(hH.getText().toString().replace(',', '.')) / 100.0)); } catch (Exception ignored) { }
                    q.put("rot", String.valueOf(rot.getSelectedItemPosition() * 90)); q.put("mirror", mir.isChecked() ? "1" : "0"); q.put("useOdo", odo.isChecked() ? "1" : "0");
                    q.put("flowSrc", ids.get(Math.max(0, src.getSelectedItemPosition())));
                    api.post("/api/fusion", q, toastResult("Fúze polohy uložena"));
                } })
                .setNeutralButton("Smazat kalibraci", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) { Map<String, String> q = p("scale", "1"); q.put("odoScale", "1"); api.post("/api/fusion", q, toastResult("Měřítko toku a kol vráceno na 1,0")); } })
                .setNegativeButton("Zavřít", null).show();
        } });
    }
    private void goRepeat(String name, boolean near, boolean scan) {
        Map<String, String> q = new HashMap<String, String>(); q.put("repeat", name); q.put("from", near ? "near" : "start"); if (scan) q.put("scan", "1");
        navArmed = true;
        api.post("/api/nav", q, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            JSONObject nv = o != null ? o.optJSONObject("nav") : null; JSONObject t = nv != null ? nv.optJSONObject("teach") : null;
            hud.showToast(err != null ? "Trasa: " + err : o.has("error") ? "Trasa: " + o.optString("error") : t != null ? t.optString("msg") : "Jedu");
        } });
    }

    /** Rozměr podvozku (průjezd navigací) a rychlost autonomie 10-300 % (overdrive). */
    private void chassisSpeed() {
        api.get("/api/nav", new RemoteApi.Result() { public void done(JSONObject o, String err) {
            final JSONObject pr = o != null ? o.optJSONObject("params") : null;
            if (pr == null) { hud.showToast("Modul neodpovídá"); return; }
            ChassisSpeedDialog.show(OperatorActivity.this, pr, pr.optBoolean("car"), pr.optBoolean("car") ? "RC auto" : "robot", new ChassisSpeedDialog.Done() { public void save(Map<String, String> q) {
                api.post("/api/nav", q, toastResult("Podvozek a rychlost uloženy"));
            } });
        } });
    }

    private void taskSettings() {
        api.get("/api/nav", new RemoteApi.Result() { public void done(JSONObject o, String err) {
            JSONObject pr = o != null ? o.optJSONObject("params") : null;
            if (pr == null) { hud.showToast("Modul neodpovídá"); return; }
            final String[] keys = { "speed", "radius", "vacW", "mowW", "overlap", "vacSpeed", "mowSpeed", "narrowSpeed" };
            final String[] lab = { "Nejvyšší rychlost (podíl výkonu 0,1–1)", "Poloměr podvozku [m] (350 mm → 0,175)", "Šířka vysávání [m]", "Šířka sekání [m]", "Překrytí pásů (0–0,5)", "Rychlost vysávání [m/s]", "Rychlost sekání [m/s]", "Rychlost v úzkém místě [m/s]" };
            final LinearLayout l = new LinearLayout(OperatorActivity.this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding(dp(16), 0, dp(16), 0);
            final android.widget.CheckBox sup = new android.widget.CheckBox(OperatorActivity.this);
            sup.setText("Pod dohledem – menší odstup od překážek, robot to hned nevzdá"); sup.setChecked(pr.optBoolean("sup", true)); l.addView(sup);
            final EditText[] ed = new EditText[keys.length];
            for (int i = 0; i < keys.length; i++) {
                TextView t = new TextView(OperatorActivity.this); t.setText(lab[i]); l.addView(t);
                ed[i] = new EditText(OperatorActivity.this); ed[i].setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL);
                ed[i].setText(String.valueOf(pr.optDouble(keys[i]))); l.addView(ed[i]);
            }
            android.widget.ScrollView sv = new android.widget.ScrollView(OperatorActivity.this); sv.addView(l);
            new AlertDialog.Builder(OperatorActivity.this).setTitle("Nastavení úloh").setView(sv).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                Map<String, String> q = new HashMap<String, String>();
                for (int i = 0; i < keys.length; i++) q.put(keys[i], ed[i].getText().toString().trim().replace(',', '.'));
                q.put("sup", sup.isChecked() ? "1" : "0");
                api.post("/api/nav", q, toastResult("Nastavení úloh uloženo"));
            } }).setNegativeButton("Zrušit", null).show();
        } });
    }

    // ------------------------------------------------------------ drive loop

    private final Runnable driveTick = new Runnable() {
        public void run() {
            if (joy.isActive()) api.drive(joy.getX1(), joy.getY1());
            h.postDelayed(this, 100);
        }
    };

    private final Runnable stopAgain = new Runnable() {
        public void run() { if (!joy.isActive()) api.drive(0, 0); }
    };

    // ------------------------------------------------------------ actions

    private Map<String, String> p(String k, String v) {
        Map<String, String> m = new HashMap<String, String>();
        m.put(k, v);
        return m;
    }

    private RemoteApi.Result toastResult(final String okMsg) {
        return new RemoteApi.Result() {
            public void done(JSONObject o, String err) {
                hud.showToast(err != null ? "Chyba: " + err : okMsg);
            }
        };
    }

    private void cam(String k, String v, String msg) {
        api.post("/api/camera", p(k, v), toastResult(msg));
    }

    private void stopChassis() {
        api.drive(0, 0);
        api.post("/api/cmd", p("c", "stop"), toastResult("STOP odeslán"));
    }

    private void torch() {
        if (camSt != null && camSt.optBoolean("running") && !camSt.optBoolean("hasFlash")) { hud.showToast("Tato kamera ani telefon modulu nemá LED"); return; }
        torch = !torch;
        updateTorchBtn();
        cam("torch", torch ? "1" : "0", torch ? "Světlo zapnuto" : "Světlo vypnuto");
    }

    private void photo() {
        hud.showToast("Fotím v plném rozlišení…");
        api.post("/api/photo", null, new RemoteApi.Result() {
            public void done(JSONObject o, String err) {
                if (err != null) hud.showToast("Foto selhalo: " + err);
                else hud.showToast("Uloženo v modulu: " + o.optString("name") + " (" + o.optLong("size") / 1024 + " kB)");
                // preview restarts after a full photo
                h.postDelayed(new Runnable() { public void run() { if (resumed) video.start(videoUrl()); } }, 800);
            }
        });
    }

    private void saveSnapshot() {
        if (currentUrl.length() == 0) return;
        try {
            String name = "snimek_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".jpg";
            DownloadManager dm = (DownloadManager) getSystemService(Context.DOWNLOAD_SERVICE);
            DownloadManager.Request r = new DownloadManager.Request(Uri.parse(currentUrl + "/snapshot.jpg"));
            r.setTitle("MAROS " + name);
            r.setDestinationInExternalPublicDir(Environment.DIRECTORY_DOWNLOADS, "MAROS/" + name);
            dm.enqueue(r);
            hud.showToast("Snímek se ukládá do Stažené/MAROS");
        } catch (Exception e) {
            hud.showToast("Snímek: " + e.getMessage());
        }
    }

    private void web(String tab) {
        if (currentUrl.length() == 0) { hud.showToast("Žádný modul"); return; }
        Intent i = new Intent(this, OperatorWebActivity.class);
        i.putExtra("url", currentUrl + "/#" + tab);
        startActivity(i);
    }

    // ------------------------------------------------------------ mapa

    private OperatorMapView map;
    private OperatorSensors opImu;
    private boolean mapOn;
    private View buttons;

    /**
     * Video na celou obrazovku + nahled mapy vpravo nahore (klepnuti = cela mapa),
     * nebo mapa na celou obrazovku + nahled videa (klepnuti = zpet na video). Joystick a tlacitka zustavaji.
     */
    private void toggleMap() { mapOn = !mapOn; if (mapOn && slamState == 2) slamState = 1; layoutMap(); }

    private SlamView slam;
    private boolean navArmed;
    private int slamState;      // 0 = skryto, 1 = okno, 2 = cela obrazovka

    private void layoutMap() {
        View root = (View) video.getParent();
        int w = Math.max(root.getWidth(), getResources().getDisplayMetrics().widthPixels);
        int pw = (int) (w * (w > video.getResources().getDisplayMetrics().heightPixels ? 0.24f : 0.29f)), ph = pw * 3 / 4;
        FrameLayout.LayoutParams pip = new FrameLayout.LayoutParams(pw, ph, Gravity.TOP | Gravity.RIGHT);
        pip.setMargins(0, dp(30), dp(8), 0);
        FrameLayout.LayoutParams full = new FrameLayout.LayoutParams(-1, -1);
        map.setVisibility(View.VISIBLE);
        if (lastLoc != null) map.setOperator(lastLoc);
        if (mapOn) {
            map.mini = false;
            map.btnTop = dp(30);
            map.btnRight = pw + dp(16);
            map.setLayoutParams(full);
            video.setLayoutParams(pip);
            map.front();
            video.bringToFront();
        } else {
            map.mini = true;
            map.setLayoutParams(pip);
            video.setLayoutParams(full);
            video.bringToFront();
            map.bringToFront();
        }
        // SLAM: okno vlevo od nahledu (mapy/videa), nebo cela obrazovka
        if (slamState == 0) {
            slam.setVisibility(View.GONE);
        } else {
            slam.setVisibility(View.VISIBLE);
            slam.mini = slamState == 1;
            if (slamState == 1) {
                FrameLayout.LayoutParams sp = new FrameLayout.LayoutParams(pw, ph, Gravity.TOP | Gravity.RIGHT);
                sp.setMargins(0, dp(30), pw + dp(16), 0);
                slam.setLayoutParams(sp);
            } else slam.setLayoutParams(new FrameLayout.LayoutParams(-1, -1));
            slam.bringToFront();
        }
        slam.setActive(slamState > 0 && resumed);
        hud.bringToFront();
        if (!mapOn) map.bringToFront();       // nahled mapy nad pruhem HUD
        if (slamState == 1) slam.bringToFront();
        joy.bringToFront();
        buttons.bringToFront();
        if (panelBox != null) panelBox.bringToFront();
        mapBtn.setBackgroundColor(mapOn ? 0xF01565C0 : 0xD9101820); slamBtn.setBackgroundColor(slamState > 0 ? 0xF01565C0 : 0xD9101820);
        hud.mapMode = mapOn;
        hud.infoTop = root.getHeight() > root.getWidth() ? dp(36) + ph : 0;
        hud.invalidate();
        map.invalidate();
    }

    // ------------------------------------------------------------ vyber kamery modulu

    /** Seznam kamer modulu (ultrasiroka, tele, makro, predni...) a prepnuti. */
    private void chooseCamera() {
        if (currentUrl.length() == 0) { hud.showToast("Žádný modul"); return; }
        api.get("/api/cameras", new RemoteApi.Result() {
            public void done(JSONObject o, String err) {
                if (err != null || o == null) { hud.showToast("Kamery: " + err); return; }
                final org.json.JSONArray a = o.optJSONArray("cameras");
                if (a == null || a.length() == 0) { hud.showToast("Modul nehlásí žádnou kameru"); return; }
                String sel = o.optString("selected");
                String[] labels = new String[a.length()];
                int checked = -1;
                for (int i = 0; i < a.length(); i++) {
                    labels[i] = a.optJSONObject(i).optString("label");
                    if (sel.equals(a.optJSONObject(i).optString("key"))) checked = i;
                }
                new AlertDialog.Builder(OperatorActivity.this).setTitle("Kamera modulu")
                        .setSingleChoiceItems(labels, checked, new DialogInterface.OnClickListener() {
                            public void onClick(DialogInterface dlg, int w) {
                                dlg.dismiss();
                                hud.showToast("Přepínám na: " + a.optJSONObject(w).optString("label"));
                                api.post("/api/camera", p("select", a.optJSONObject(w).optString("key")), null);
                            }
                        }).setNegativeButton("Zavřít", null).show();
            }
        });
    }

    // ------------------------------------------------------------ menu

    /** Povely modulu z přehledu panelů. */
    private void menuAct(int w) {
        switch (w) {
            case 0: chooseDevice(); break;
            case 1: manualIp(); break;
            case 2: quality(); break;
            case 3:
                video.setRotation90(video.getRotation90() + 90);
                prefs.edit().putInt("op.rot", video.getRotation90()).commit();
                break;
            case 4:
                video.setMirror(!video.getMirror());
                prefs.edit().putBoolean("op.mirror", video.getMirror()).commit();
                break;
            case 5:
                hud.zeroRoll = hud.roll();
                hud.zeroPitch = hud.pitch();
                prefs.edit().putFloat("op.zeroR2", hud.zeroRoll).putFloat("op.zeroP2", hud.zeroPitch).commit();
                hud.showToast("Nula IMU nastavena");
                break;
            case 6: api.post("/api/phone", p("vibrate", "400"), null); break;
            case 7: api.post("/api/phone", p("beep", "1"), null); break;
            case 8: api.post("/api/phone", p("wake", "1"), null); break;
            case 9: switchToModule(); break;
            case 10: api.post("/api/head", p("servo", hud.headServo() ? "0" : "1"), toastResult(hud.headServo() ? "Hlava: serva vypnuta" : "Hlava: serva zapnuta")); break;
            case 11: api.post("/api/head", p("center", "1"), toastResult("Hlava: střed")); break;
            case 12: api.post("/api/head", p("scan", hud.headScan() ? "0" : "1"), toastResult("Hlava: scan")); break;
            case 13: web("map"); break;
            case 14:
                map.clearTracks();
                api.post("/api/track", p("clear", "1"), toastResult("Trasy smazány"));
                break;
            case 15: chooseCamera(); break;
            case 17: cam("af", "1", "Ostřím…"); break;
            case 18: saveSnapshot(); break;
            case 19: web("files"); break;
            case 20: web("photos"); break;
            case 21: web("status"); break;
            case 22: updateModule(); break;
            case 23: zeroTier(); break;
            case 31: videoSource(); break;
            case 34: openSplats(); break;
            case 16: {
                final String[] modes = { "auto", "always", "system" };
                new AlertDialog.Builder(OperatorActivity.this).setTitle("Displej modulu")
                        .setItems(new String[] { "Při používání (kamera, stream) + 2 min", "Vždy zapnutý (ztlumený)", "Podle systému" }, new DialogInterface.OnClickListener() {
                            public void onClick(DialogInterface d2, int k) { api.post("/api/phone", p("screen", modes[k]), toastResult("Displej modulu nastaven")); }
                        }).show();
                break;
            }
        }
    }

    // ------------------------------------------------------------ vzdaleny pristup (ZeroTier)

    private long askedAt;
    private boolean asking;

    /** Modul mimo mistni sit chce heslo: zeptat se (nejvys jednou za 15 s) a prihlasit. */
    private void askPassword(final String base, String msg) {
        if (asking || android.os.SystemClock.uptimeMillis() - askedAt < 15000 || isFinishing()) return;
        asking = true;
        askedAt = android.os.SystemClock.uptimeMillis();
        final EditText e = new EditText(this);
        e.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_PASSWORD);
        e.setHint("heslo modulu");
        new AlertDialog.Builder(this).setTitle("Vzdálený přístup – " + moduleName(base))
                .setMessage((msg.length() > 0 ? msg + "\n\n" : "") + "Modul je připojený přes ZeroTier/VPN (ne přes místní Wi-Fi) a chce heslo. Nastavuje se ve webovém GUI modulu › Stav › Vzdálený přístup.")
                .setView(cz.maros.phonemodule.compat.Look.pad(e))
                .setPositiveButton("Přihlásit", new DialogInterface.OnClickListener() {
                    public void onClick(DialogInterface dd, int w) {
                        asking = false;
                        final String pw = e.getText().toString();
                        new Thread("login") {
                            public void run() {
                                String m;
                                try { RemoteApi.login(base, pw); m = "Přihlášeno k " + moduleName(base); }
                                catch (Exception ex) { m = "Přihlášení: " + ex.getMessage(); }
                                final String fm = m;
                                h.post(new Runnable() { public void run() { hud.showToast(fm); askedAt = 0; if (resumed && base.equals(currentUrl)) startLive(); } });
                            }
                        }.start();
                    }
                })
                .setNegativeButton("Zrušit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { asking = false; } })
                .setOnCancelListener(new DialogInterface.OnCancelListener() { public void onCancel(DialogInterface dd) { asking = false; } })
                .show();
    }

    /** Stav ZeroTier/VPN v tomto telefonu, adresy modulu v ZeroTier siti, ID site, otevreni aplikace ZeroTier One. */
    private void zeroTier() {
        final StringBuilder sb = new StringBuilder();
        boolean vpn = false;
        for (cz.maros.phonemodule.NetInfo.If f : cz.maros.phonemodule.NetInfo.list()) {
            sb.append(f.kind).append(": ").append(f.ip).append('/').append(f.prefix).append(" (").append(f.name).append(")\n");
            vpn |= f.vpn;
        }
        sb.insert(0, vpn ? "Tento telefon: ZeroTier/VPN připojen.\n" : "Tento telefon: ZeroTier/VPN NEběží – otevři ZeroTier One a připoj síť.\n");
        final String netId = prefs.getString("op.ztNet", "");
        if (currentUrl.length() == 0) { showZt(sb.toString(), null, netId); return; }
        api.getFrom(currentUrl, "/api/net", 3000, new RemoteApi.Result() {
            public void done(JSONObject o, String err) {
                String ztUrl = null;
                sb.append("\nModul ").append(moduleName(currentUrl)).append(":\n");
                if (o == null) sb.append("  nedostupný (").append(err).append(")\n");
                else {
                    org.json.JSONArray a = o.optJSONArray("ifaces");
                    for (int i = 0; a != null && i < a.length(); i++) {
                        JSONObject f = a.optJSONObject(i);
                        sb.append("  ").append(f.optString("kind")).append(": ").append(f.optString("ip")).append('\n');
                        if (f.optBoolean("vpn") && ztUrl == null) ztUrl = "http://" + f.optString("ip") + ":" + o.optInt("port", 8080);
                    }
                    String mode = o.optString("mode");
                    sb.append("  vzdálený přístup: ").append("open".equals(mode) ? "bez hesla" : "off".equals(mode) ? "vypnutý" : o.optBoolean("hasPassword") ? "s heslem" : "s heslem – heslo zatím NENÍ nastavené").append('\n');
                    if (ztUrl == null) sb.append("  modul nemá ZeroTier (starý Android) – použij bránu v síti robota (ZEROTIER-CZ.md)\n");
                }
                showZt(sb.toString(), ztUrl, netId);
            }
        });
    }

    private void showZt(String text, final String ztUrl, String netId) {
        final EditText id = new EditText(this);
        id.setHint("ID ZeroTier sítě (16 znaků z my.zerotier.com)");
        id.setText(netId);
        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        android.widget.TextView tv = new android.widget.TextView(this);
        tv.setText(text);
        tv.setPadding(dp(16), dp(8), dp(16), dp(8));
        box.addView(tv);
        box.addView(id);
        AlertDialog.Builder b = new AlertDialog.Builder(this).setTitle("Vzdálený přístup (ZeroTier)").setView(box)
                .setPositiveButton("Otevřít ZeroTier", new DialogInterface.OnClickListener() {
                    public void onClick(DialogInterface dd, int w) {
                        prefs.edit().putString("op.ztNet", id.getText().toString().trim()).commit();
                        copy(id.getText().toString().trim());
                        android.content.Intent i = getPackageManager().getLaunchIntentForPackage("com.zerotier.one");
                        if (i == null) i = new android.content.Intent(android.content.Intent.ACTION_VIEW, Uri.parse("market://details?id=com.zerotier.one"));
                        try { startActivity(i); } catch (Exception e) { hud.showToast("ZeroTier One: nainstaluj z Google Play"); }
                    }
                })
                .setNegativeButton("Zavřít", new DialogInterface.OnClickListener() {
                    public void onClick(DialogInterface dd, int w) { prefs.edit().putString("op.ztNet", id.getText().toString().trim()).commit(); }
                });
        if (ztUrl != null) b.setNeutralButton("Uložit ZT adresu modulu", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) { rememberModule(ztUrl, moduleName(currentUrl) + " (ZeroTier)"); hud.showToast("Uloženo: " + ztUrl + " – najdeš v ⇄ Modul"); }
        });
        b.show();
    }

    @SuppressWarnings("deprecation")
    private void copy(String t) {
        if (t.length() == 0) return;
        try {
            android.text.ClipboardManager cm = (android.text.ClipboardManager) getSystemService(Context.CLIPBOARD_SERVICE);
            cm.setText(t);
            hud.showToast("ID sítě zkopírováno – vlož ho v ZeroTier One (Join network)");
        } catch (Exception ignored) { }
    }

    // ------------------------------------------------------------ verze a aktualizace modulu

    private final java.util.Set<String> warnedVer = new java.util.HashSet<String>();

    private String myVersion() {
        try { return getPackageManager().getPackageInfo(getPackageName(), 0).versionName; } catch (Exception e) { return "?"; }
    }

    /** -1 a < b, 0 stejne, 1 a > b (cisla oddelena teckou). */
    static int cmpVer(String a, String b) {
        String[] x = a.split("\\."), y = b.split("\\.");
        for (int i = 0; i < Math.max(x.length, y.length); i++) {
            int p = 0, q = 0;
            try { p = i < x.length ? Integer.parseInt(x[i].replaceAll("[^0-9]", "")) : 0; } catch (Exception ignored) { }
            try { q = i < y.length ? Integer.parseInt(y[i].replaceAll("[^0-9]", "")) : 0; } catch (Exception ignored) { }
            if (p != q) return p < q ? -1 : 1;
        }
        return 0;
    }

    /** Modul ma starsi aplikaci nez tento telefon: upozornit (jednou na modul). */
    private void checkModuleVersion(String ver) {
        if (ver.length() == 0 || warnedVer.contains(currentUrl)) return;
        warnedVer.add(currentUrl);
        String mine = myVersion();
        if (cmpVer(ver, mine) < 0) {
            new AlertDialog.Builder(this).setTitle("Modul má starší verzi")
                    .setMessage("Modul " + moduleName(currentUrl) + " má MAROS Phone " + ver + ", tento telefon " + mine
                            + ".\nNové funkce (SLAM, výběr kamery, displej…) potřebují stejnou verzi i v modulu.\n\nNahrát aplikaci z tohoto telefonu do modulu a spustit instalaci?")
                    .setPositiveButton("Aktualizovat modul", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { updateModule(); } })
                    .setNegativeButton("Teď ne", null).show();
        }
    }

    /** Nahraje APK tohoto telefonu (stejna univerzalni aplikace) do modulu a spusti instalaci; potvrzeni je na displeji modulu. */
    private void updateModule() {
        if (currentUrl.length() == 0) { hud.showToast("Žádný modul"); return; }
        final String base = currentUrl;
        hud.showToast("Nahrávám aplikaci do modulu…");
        api.getFrom(base, "/api/status", 3000, new RemoteApi.Result() {
            public void done(JSONObject st, String err) {
                if (st == null) { hud.showToast("Modul nedostupný: " + err); return; }
                org.json.JSONArray roots = st.optJSONArray("storage");
                String dir = roots != null && roots.length() > 0 ? roots.optJSONObject(0).optString("path") : "";
                if (dir.length() == 0) { hud.showToast("Modul nehlásí úložiště"); return; }
                final String fdir = dir;
                new Thread("module-update") {
                    public void run() {
                        String msg;
                        try {
                            java.io.File apk = new java.io.File(getPackageCodePath());
                            String name = "MAROS_Phone_Module_" + myVersion() + ".apk";
                            java.net.HttpURLConnection c = (java.net.HttpURLConnection) new java.net.URL(base + "/api/upload?dir=" + java.net.URLEncoder.encode(fdir, "UTF-8")
                                    + "&name=" + java.net.URLEncoder.encode(name, "UTF-8")).openConnection();
                            c.setDoOutput(true); c.setRequestMethod("POST"); c.setConnectTimeout(5000); c.setReadTimeout(60000);
                            c.setFixedLengthStreamingMode((int) apk.length());
                            java.io.OutputStream o = c.getOutputStream();
                            java.io.FileInputStream in = new java.io.FileInputStream(apk);
                            try { byte[] b = new byte[32768]; int r; while ((r = in.read(b)) > 0) o.write(b, 0, r); } finally { in.close(); o.close(); }
                            int code = c.getResponseCode();
                            c.disconnect();
                            if (code != 200) throw new Exception("nahrání HTTP " + code);
                            c = (java.net.HttpURLConnection) new java.net.URL(base + "/api/install?path=" + java.net.URLEncoder.encode(fdir + "/" + name, "UTF-8")).openConnection();
                            c.setRequestMethod("POST"); c.setConnectTimeout(5000); c.setReadTimeout(15000);
                            code = c.getResponseCode();
                            c.disconnect();
                            msg = code == 200 ? "Potvrď instalaci na displeji modulu (" + name + ")" : "instalace HTTP " + code;
                        } catch (Exception e) {
                            msg = "Aktualizace modulu: " + e.getMessage();
                        }
                        final String m = msg;
                        h.post(new Runnable() { public void run() { hud.showToast(m); } });
                    }
                }.start();
            }
        });
    }

    // ------------------------------------------------------------ vice modulu

    /** Jmeno modulu: z beaconu, jinak zapamatovane, jinak IP. */
    private String moduleName(String url) {
        if (url.equals(VirtualModule.URL)) return "Virtuální robot (simulace)";
        for (Discovery.Device dv : devices) if (dv.url().equals(url)) return dv.name;
        try {
            org.json.JSONArray a = new org.json.JSONArray(prefs.getString("op.modules", "[]"));
            for (int i = 0; i < a.length(); i++) if (url.equals(a.getJSONObject(i).optString("url"))) return a.getJSONObject(i).optString("name");
        } catch (Exception ignored) { }
        return url.replace("http://", "").replace(":8080", "");
    }

    /** Zapamatovane moduly (i rucne zadane), nejnovejsi prvni, nejvys 12. */
    private void rememberModule(String url, String name) {
        try {
            org.json.JSONArray a = new org.json.JSONArray(prefs.getString("op.modules", "[]")), b = new org.json.JSONArray();
            b.put(new JSONObject().put("url", url).put("name", name));
            for (int i = 0; i < a.length() && b.length() < 12; i++) if (!url.equals(a.getJSONObject(i).optString("url"))) b.put(a.getJSONObject(i));
            prefs.edit().putString("op.modules", b.toString()).commit();
        } catch (Exception ignored) { }
    }

    /** Vsechny moduly: nalezene v siti (online) + zapamatovane. */
    private List<String[]> allModules() {
        List<String[]> out = new java.util.ArrayList<String[]>();     // {url, name, "1" = hlasi se v siti}
        for (Discovery.Device dv : devices) out.add(new String[] { dv.url(), dv.name, "1" });
        try {
            org.json.JSONArray a = new org.json.JSONArray(prefs.getString("op.modules", "[]"));
            for (int i = 0; i < a.length(); i++) {
                String u = a.getJSONObject(i).optString("url");
                boolean have = false;
                for (String[] m : out) if (m[0].equals(u)) have = true;
                if (!have) out.add(new String[] { u, a.getJSONObject(i).optString("name"), "0" });
            }
        } catch (Exception ignored) { }
        return out;
    }

    private void updateModBtn() {
        if (modBtn == null) return;
        String n = currentUrl.length() == 0 ? "Modul" : moduleName(currentUrl);
        if (n.length() > 9) n = n.substring(0, 9) + "…";
        int online = devices.size();
        modBtn.setText(n + (online > 1 ? " (" + online + ")" : ""));
    }

    /** Podrzeni tlacitka: dalsi modul, ktery se hlasi v siti. */
    private void nextModule() {
        if (devices.size() < 2) { hud.showToast(devices.isEmpty() ? "Žádný modul se v síti nehlásí" : "V síti je jen tento modul"); return; }
        int i = 0;
        for (int k = 0; k < devices.size(); k++) if (devices.get(k).url().equals(currentUrl)) i = k + 1;
        connect(devices.get(i % devices.size()).url(), true);
    }

    /** Seznam modulu se stavem (dotaz /api/status na vsechny, max 1,5 s) a prepnuti. */
    private void chooseDevice() {
        final List<String[]> list = allModules();
        if (list.isEmpty()) {
            new AlertDialog.Builder(this).setTitle("Moduly v síti")
                    .setMessage("Zatím žádný modul nehlásí. Je telefon modulu zapnutý a na stejné Wi-Fi?\n\nMůžeš zadat IP ručně.")
                    .setPositiveButton("Zadat IP", new DialogInterface.OnClickListener() {
                        public void onClick(DialogInterface dlg, int w) { manualIp(); }
                    }).setNegativeButton("Zavřít", null).show();
            return;
        }
        hud.showToast("Zjišťuji stav modulů…");
        final String[] info = new String[list.size()];
        final int[] left = { list.size() };
        for (int i = 0; i < list.size(); i++) {
            final int idx = i;
            api.getFrom(list.get(i)[0], "/api/status", 1500, new RemoteApi.Result() {
                public void done(JSONObject o, String err) {
                    if (o != null) {
                        JSONObject bt = o.optJSONObject("battery");
                        JSONObject cm = o.optJSONObject("cam");
                        info[idx] = "online" + (bt != null ? " · bat " + bt.optInt("pct") + " %" : "")
                                + (cm != null && cm.optBoolean("running") ? " · kamera" : "") + " · v" + o.optString("ver", "?");
                    } else info[idx] = "nedostupný";
                    if (--left[0] == 0) showModules(list, info);
                }
            });
        }
    }

    private void showModules(final List<String[]> list, String[] info) {
        if (isFinishing()) return;
        String[] names = new String[list.size() + 2];
        for (int i = 0; i < list.size(); i++) {
            String[] m = list.get(i);
            names[i] = (m[0].equals(currentUrl) ? "● " : "○ ") + m[1] + "  " + m[0].replace("http://", "") + "\n    " + info[i];
        }
        names[list.size()] = "+ Zadat IP ručně…";
        names[list.size() + 1] = "Zapomenout nedostupné";
        new AlertDialog.Builder(this).setTitle("Moduly (" + devices.size() + " v síti)").setItems(cz.maros.phonemodule.compat.Look.items(names), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dlg, int w) {
                if (w < list.size()) connect(list.get(w)[0], true);
                else if (w == list.size()) manualIp();
                else forgetOffline(list);
            }
        }).show();
    }

    private void forgetOffline(List<String[]> list) {
        try {
            org.json.JSONArray a = new org.json.JSONArray(prefs.getString("op.modules", "[]")), b = new org.json.JSONArray();
            for (int i = 0; i < a.length(); i++) {
                String u = a.getJSONObject(i).optString("url");
                boolean online = u.equals(currentUrl);
                for (Discovery.Device dv : devices) if (dv.url().equals(u)) online = true;
                if (online) b.put(a.getJSONObject(i));
            }
            prefs.edit().putString("op.modules", b.toString()).commit();
            hud.showToast("Zapomenuto " + (a.length() - b.length()) + " modulů");
        } catch (Exception ignored) { }
    }

    private void manualIp() {
        final EditText e = new EditText(this);
        e.setInputType(InputType.TYPE_CLASS_PHONE);
        String cur = currentUrl.replace("http://", "").replace(":8080", "");
        e.setText(cur.length() > 0 ? cur : "10.0.0.");
        e.setSelection(e.getText().length());
        new AlertDialog.Builder(this).setTitle("IP adresa modulu").setView(cz.maros.phonemodule.compat.Look.pad(e))
                .setPositiveButton("Připojit", new DialogInterface.OnClickListener() {
                    public void onClick(DialogInterface dlg, int w) {
                        String ip = e.getText().toString().trim();
                        if (ip.length() == 0) return;
                        connect("http://" + (ip.contains(":") ? ip : ip + ":8080"), true);
                    }
                }).setNegativeButton("Zrušit", null).show();
    }

    private void quality() {
        final String[] names = { "Úsporná – 320×240, 10 fps", "Standard – 640×480, 15 fps",
                "Vysoká – 800×480, 15 fps", "HD – 1280×720, 15 fps (nové telefony)" };
        final String[][] set = { { "320x240", "50", "10" }, { "640x480", "60", "15" },
                { "800x480", "70", "15" }, { "1280x720", "70", "15" } };
        new AlertDialog.Builder(this).setTitle("Kvalita obrazu").setItems(cz.maros.phonemodule.compat.Look.items(names), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dlg, int w) {
                Map<String, String> m = new HashMap<String, String>();
                m.put("size", set[w][0]);
                m.put("q", set[w][1]);
                m.put("fps", set[w][2]);
                prefs.edit().putInt("op.fps", Integer.parseInt(set[w][2])).commit();
                api.post("/api/camera", m, new RemoteApi.Result() {
                    public void done(JSONObject o, String err) {
                        if (err != null) { hud.showToast("Chyba: " + err); return; }
                        hud.showToast("Kvalita: " + o.optInt("w") + "×" + o.optInt("h"));
                        h.postDelayed(new Runnable() { public void run() { if (resumed) startLive(); } }, 700);
                    }
                });
            }
        }).show();
    }

    /** Prohlížeč gaussian splatů (OpenGL ES 3, třída v balíku ar – překládá se proti novějšímu Androidu). */
    private void openSplats() {
        boolean ok = false;
        try { ok = cz.maros.phonemodule.CompatAccess.sdk() >= 18 && (Boolean) Class.forName("cz.maros.phonemodule.ar.SplatActivity").getMethod("supported", android.content.Context.class).invoke(null, this); }
        catch (Throwable ignored) { }
        if (!ok) { hud.showToast("Gaussian splaty potřebují Android 4.3+ a OpenGL ES 3"); return; }
        startActivity(new Intent().setClassName(this, "cz.maros.phonemodule.ar.SplatActivity"));
    }

    private void switchToModule() {
        prefs.edit().putString("mode", "module").commit();
        startActivity(new Intent(this, MainActivity.class));
        finish();
    }

    // ------------------------------------------------------------ poloha operatora -> modul (mapa v GUI modulu)

    private android.location.LocationManager lm;
    private android.location.Location lastLoc;
    private long lastLocSent;

    private void startLocation() {
        try {
            if (!cz.maros.phonemodule.CompatAccess.granted(this, "android.permission.ACCESS_FINE_LOCATION")) {
                cz.maros.phonemodule.CompatAccess.request(this, new String[] { "android.permission.ACCESS_FINE_LOCATION", "android.permission.ACCESS_COARSE_LOCATION" });
                return;
            }
            lm = (android.location.LocationManager) getSystemService(Context.LOCATION_SERVICE);
            PhoneGps g = PhoneGps.get(this);                             // jedna GPS pro celou aplikaci (prechody mezi obrazovkami ji nevypnou)
            g.acquire(this);
            g.retry();
        } catch (Throwable ignored) { }
    }

    private void stopLocation() {
        PhoneGps.get(this).release(this, 120000);                       // jeste 2 min bezi (navrat z jine obrazovky bez noveho hledani)
    }

    private Object nmeaCb;
    private volatile double altMsl = Double.NaN;
    private volatile long altMslAt;

    /** Android 2.3-6. */
    public void onNmeaReceived(long timestamp, String nmea) { onNmea(nmea); }

    /** Nadmorska vyska tohoto telefonu z NMEA GGA (muze prijit z jineho vlakna). */
    public void onNmea(String msg) {
        double[] g = cz.maros.phonemodule.compat.Nmea.parseGga(msg);
        if (g == null) return;
        altMsl = g[0];
        altMslAt = android.os.SystemClock.uptimeMillis();
        if (map != null) map.setOperatorAlt(altMsl);
    }

    private Object gnssCb;
    private volatile int satsUsed = -1, satsSeen;

    /** Android 7+: GNSS callback (muze prijit z jineho vlakna). */
    public void setSats(final int used, final int seen) {
        satsUsed = used; satsSeen = seen;
        if (map != null) map.setOperatorSats(used, seen);
    }

    /** Android 2.3-6. */
    public void onGpsStatusChanged(int event) {
        if (event != android.location.GpsStatus.GPS_EVENT_SATELLITE_STATUS || lm == null) return;
        try {
            int used = 0, seen = 0;
            for (android.location.GpsSatellite st : lm.getGpsStatus(null).getSatellites()) { seen++; if (st.usedInFix()) used++; }
            setSats(used, seen);
        } catch (Throwable ignored) { }
    }

    /** No @Override: Android 6+ callback, compiled against Android 2.3. */
    public void onRequestPermissionsResult(int code, String[] perms, int[] results) {
        if (resumed) startLocation();
    }

    public void onLocationChanged(android.location.Location l) {
        if (lastLoc != null && "gps".equals(lastLoc.getProvider()) && !"gps".equals(l.getProvider())
                && System.currentTimeMillis() - lastLoc.getTime() < 10000) return;
        lastLoc = l;
        l = fuse(l);                                           // Kalman: plynula a presnejsi poloha operatora
        if (mapOn) map.setOperator(l);
        long now = android.os.SystemClock.uptimeMillis();
        if (now - lastLocSent < 1500 || currentUrl.length() == 0) return;
        lastLocSent = now;
        Map<String, String> m = new HashMap<String, String>();
        m.put("lat", String.valueOf(l.getLatitude()));
        m.put("lon", String.valueOf(l.getLongitude()));
        if (l.hasAccuracy()) m.put("acc", String.valueOf(l.getAccuracy()));
        if (l.hasSpeed()) m.put("kmh", String.valueOf(l.getSpeed() * 3.6f));
        if (l.hasBearing()) m.put("bearing", String.valueOf(l.getBearing()));
        if (satsUsed >= 0) { m.put("sats", String.valueOf(satsUsed)); m.put("satsSeen", String.valueOf(satsSeen)); }
        if (!Double.isNaN(altMsl) && android.os.SystemClock.uptimeMillis() - altMslAt < 5000) m.put("alt", String.valueOf(Math.round(altMsl * 10) / 10.0));
        m.put("name", "operátor " + android.os.Build.MODEL);
        api.post("/api/operator", m, null);
        for (Discovery.Device dv : devices) if (!dv.url().equals(currentUrl)) api.postTo(dv.url(), "/api/operator", m);   // i ostatnim modulum
    }

    /** Diagnostika GPS / IMU / RTK: tento telefon, aktualni modul a dalsi moduly v siti. */
    /** Adresy a jmena modulu (aktualni prvni) pro panely. */
    private String[][] deviceLists() {
        List<String> u = new ArrayList<String>(), n = new ArrayList<String>();
        if (currentUrl.length() > 0) { u.add(currentUrl); n.add(moduleName(currentUrl)); }
        for (Discovery.Device dv : devices) if (!u.contains(dv.url())) { u.add(dv.url()); n.add(dv.name); }
        return new String[][] { u.toArray(new String[0]), n.toArray(new String[0]) };
    }

    private void dataPanel() {
        Intent di = new Intent(OperatorActivity.this, DataActivity.class);
        double[] c = map != null ? map.center() : null;
        if (c != null) { di.putExtra("lat", c[0]); di.putExtra("lon", c[1]); }
        startActivity(di);
    }

    private void properties() {
        String[][] dn = deviceLists();
        Intent pi = new Intent(OperatorActivity.this, PropertyActivity.class);
        pi.putExtra("urls", dn[0]); pi.putExtra("names", dn[1]);
        startActivity(pi);
    }

    private void gnssDiag() {
        List<String> u = new ArrayList<String>(), n = new ArrayList<String>();
        if (currentUrl.length() > 0) { u.add(currentUrl); n.add(moduleName(currentUrl)); }
        for (Discovery.Device dv : devices) if (!u.contains(dv.url())) { u.add(dv.url()); n.add(dv.name); }
        Intent gi = new Intent(OperatorActivity.this, GnssActivity.class);
        gi.putExtra("urls", u.toArray(new String[0]));
        gi.putExtra("names", n.toArray(new String[0]));
        startActivity(gi);
    }

    /** Panel INAV: dron pres Sensor Hub Drone (MSP po Wi-Fi). */
    private void inavPanel() {
        String[][] dn = deviceLists();
        Intent ii = new Intent(OperatorActivity.this, InavActivity.class);
        ii.putExtra("urls", dn[0]); ii.putExtra("names", dn[1]);
        startActivity(ii);
    }

    /** Panel IMU: horizonty a kompasy vsech zarizeni, kalibrace severu. */
    private void visionPanel() {
        String[][] dn = deviceLists();
        Intent ii = new Intent(OperatorActivity.this, VisionActivity.class);
        ii.putExtra("urls", dn[0]); ii.putExtra("names", dn[1]);
        startActivity(ii);
    }

    private void sensorsPanel() {
        String[][] dn = deviceLists();
        Intent ii = new Intent(OperatorActivity.this, SensorsActivity.class);
        ii.putExtra("urls", dn[0]); ii.putExtra("names", dn[1]);
        startActivity(ii);
    }

    /** Panel Podvozek: odometrie 2D, rychlosti kol, diagnostika, rizeni, nastaveni a autotune jizdy. Aktualni modul prvni. */
    private void chassisPanel() {
        String[][] dn = deviceLists();
        Intent ii = new Intent(OperatorActivity.this, ChassisActivity.class);
        ii.putExtra("urls", dn[0]); ii.putExtra("names", dn[1]);
        startActivity(ii);
    }

    private void diagPanel() {
        String[][] dn = deviceLists();
        Intent ii = new Intent(OperatorActivity.this, DiagActivity.class);
        ii.putExtra("urls", dn[0]); ii.putExtra("names", dn[1]);
        startActivity(ii);
    }

    private void imuPanel() {
        String[][] dn = deviceLists();
        Intent ii = new Intent(OperatorActivity.this, ImuActivity.class);
        ii.putExtra("urls", dn[0]); ii.putExtra("names", dn[1]);
        startActivity(ii);
    }

    /** Simulace (s trasou z mapy, kdyz withRoute a trasa existuje). */
    private void simulate(boolean withRoute) {
        Intent si = new Intent(OperatorActivity.this, SimActivity.class);
        double[] mc = map.center();
        if (mc != null) { si.putExtra("lat", mc[0]); si.putExtra("lon", mc[1]); }
        if (currentUrl.length() > 0) si.putExtra("module", currentUrl);
        String js = withRoute ? map.routeJson() : null;
        if (js != null && js.length() < 400000) si.putExtra("route", js);
        startActivity(si);
    }

    /** Filtr polohy operatora (GPS + Doppler + klid z akcelerometru). */
    public final cz.maros.phonemodule.GeoKalman opKf = new cz.maros.phonemodule.GeoKalman();

    private android.location.Location fuse(android.location.Location l) {
        long now = android.os.SystemClock.uptimeMillis();
        Boolean st = opImu != null ? opImu.still.still(now) : null;
        if (st != null) opKf.setStill(st, now);
        boolean msl = !Double.isNaN(altMsl) && now - altMslAt < 5000;
        opKf.update(now, l.getLatitude(), l.getLongitude(), l.hasAccuracy() ? l.getAccuracy() : -1,
                l.hasSpeed() ? l.getSpeed() : Double.NaN, l.hasBearing() ? l.getBearing() : Double.NaN,
                satsUsed > 0 ? satsUsed : -1, "gps".equals(l.getProvider()), msl ? altMsl : l.hasAltitude() ? l.getAltitude() : Double.NaN, msl, Double.NaN);
        double[] f = opKf.get(now);
        if (f == null) return l;
        android.location.Location o = new android.location.Location(l);
        o.setLatitude(f[0]); o.setLongitude(f[1]); o.setAccuracy((float) f[2]); o.setSpeed((float) f[5]);
        if (!Double.isNaN(f[6])) o.setBearing((float) f[6]); else o.removeBearing();
        return o;
    }

    public void onStatusChanged(String p, int s, Bundle b) { }
    public void onProviderEnabled(String p) { }
    public void onProviderDisabled(String p) { }

    // ------------------------------------------------------------ lifecycle

    @Override
    protected void onResume() {
        super.onResume();
        resumed = true;
        startLive();
        h.post(driveTick);
        startLocation();
        opImu.start();    // kompas telefonu i pro nahled mapy
        feed.start(this);
        othersTick = 0;
        h.removeCallbacks(othersPoll);
        h.postDelayed(othersPoll, 1000);
        if (slam != null) slam.setActive(slamState > 0);
        if (map != null) { map.onResume(); map.reloadPrefs(); }
    }

    @Override
    protected void onPause() {
        super.onPause();
        resumed = false;
        h.removeCallbacks(driveTick);
        stopLocation();
        opImu.stop();
        slam.setActive(false);
        feed.stop();
        h.removeCallbacks(othersPoll);
        map.onPause();
        map.saveView();
        if (joy.isActive()) api.drive(0, 0);
        stopLive();
    }

    @Override
    protected void onDestroy() {
        discovery.quit();
        api.shutdown();
        map.shutdown();
        super.onDestroy();
    }
}
