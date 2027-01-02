package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.PointF;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.media.FaceDetector;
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
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;

import cz.maros.phonemodule.CompatAccess;
import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import cz.maros.phonemodule.vision.CamModel;
import cz.maros.phonemodule.vision.Detect;
import cz.maros.phonemodule.vision.Features;
import cz.maros.phonemodule.vision.GeoAr;
import cz.maros.phonemodule.vision.GoPoint;
import cz.maros.phonemodule.vision.Avoid;
import cz.maros.phonemodule.vision.Follow;
import cz.maros.phonemodule.vision.Img;
import cz.maros.phonemodule.vision.Model3d;
import cz.maros.phonemodule.vision.Tsdf;
import cz.maros.phonemodule.vision.VSlam;
import cz.maros.phonemodule.vision.Vision;

/**
 * Vize - zpracovani obrazu z kamer (modul MAROS Phone, ESP32-CAM 1/2/3, vlastni MJPEG adresa) primo v telefonu operatora:
 * body obrazu, opticka odometrie, vizualni SLAM (klicove snimky, uzavirani smycek), 3D sken z pohybu, mapa prostoru,
 * rozpoznani objektu (znacky MAROS, barvy, pohyb, sledovani vybraneho objektu, obliceje) a jejich vzdalenost, a v obraze
 * vykreslene trasy (trasa a cesta navigace modulu, vlastni ujeta trasa) - AR. Klepnutim do obrazu: jet sem / sledovat / naucit barvu / GPS bod.
 * Obraz na celou obrazovku (Max) s rizenim robota: joystick, STOP, jizda na klepnuty bod (navigace modulu nebo vlastni vizualni
 * jizda: odometrie + sledovani cile), body lidaru a GPS body (trasa, uzly GNSS, vlastni body) vykreslene do obrazu.
 */
public class VisionActivity extends Activity {

    private final Handler h = new Handler();
    private final Vision vision = new Vision();
    private SharedPreferences prefs;
    private RemoteApi api;
    private String[] urls = new String[0], names = new String[0];
    private float d;
    private VView view;
    private MapView map;
    private TextView status;
    private volatile boolean running;
    private Thread reader, worker;
    private final Object frameLock = new Object();
    private byte[] latestJpeg; private long latestAt;
    private volatile Bitmap shown;                       // posledni zpracovany snimek (v rozliseni zdroje)
    private volatile int shownW, shownH;                 // rozmery zpracovaneho snimku (souradnice prekryti)
    private volatile String srcErr = "";
    private boolean faces;
    private int tapMode;                                 // 0 naucit barvu, 1 sledovat objekt, 2 jet sem
    // modul: poloha SLAM, trasa a cesta navigace, kurz IMU
    private volatile double[] modPose;                   // {x, y, th}
    private volatile List<double[]> modRoute = new ArrayList<double[]>(), modPath = new ArrayList<double[]>();
    private volatile double[] modGoal;
    private volatile Double imuHdg;
    private boolean modBusy, slamBusy, navBusy, aligned;
    private volatile double liveHeight = -1;             // vyska nad terenem z MTF-01P dronu [m] (paket nav), -1 = neni
    private volatile HttpURLConnection conn;             // proud MJPEG (stop() ho zavre, at vlakno neceka na timeout)
    // rizeni robota z obrazu
    private final GoPoint go = new GoPoint();             // vlastni jizda na bod (bez lidaroveho SLAM modulu)
    private final Follow follow = new Follow();           // sledovani objektu (barva / vybrany objekt) s vyhybanim a hledanim
    private final Avoid avoidGo = new Avoid();
    private boolean followColor, followNav; private long navGoAt; private double navGx = Double.NaN, navGy;
    private volatile float[] goCmd = { 0, 0 }; private volatile long goCmdAt, goFrameAt;
    private volatile double goErr, goPow; private boolean hdgBusy, hdgUnavailable;
    private int camLatencyMs = 250;                       // zpozdeni kamery (snimek -> telefon) pro kurz podvozku v okamziku snimku
    private boolean goWas, manualWas, armed, maxMode;
    private volatile boolean modLocalized; private volatile String navState = ""; private volatile boolean modNavGoing;
    private LinearLayout bar, ovl; private FrameLayout vFrame; private JoystickView joy;
    // vrstvy v obraze: body lidaru, GPS body
    private boolean showLidar, showGps;
    // IR body (maják): z kamery (UDP 4280, firmware ir_spots) a hledané v telefonu v obraze kterékoli kamery
    private boolean showIrCam, showIrPhone;
    private volatile cz.maros.phonemodule.vision.IrSpots.Spot[] irPhone;
    private final java.util.Map<String, Object[]> irCam = new java.util.HashMap<String, Object[]>();   // IP → {Spot[], čas}
    private volatile java.net.DatagramSocket irSock;
    private double lidarH = 0.20, camFwd = 0.0;          // vyska lidaru nad zemi, kamera pred stredem lidaru [m]
    private volatile int[] lidarMm; private volatile long lidarAt; private boolean lidarBusy, gpsBusy, nodesBusy, routeBusy;
    private long gpsT, nodesT, routeT;
    private volatile double[] robotGeo;                  // {lat, lon, alt, presnost m}
    private volatile String robotGeoSrc = "";
    private volatile Double gpsBearing;
    // fuze: pohyb z vizualni odometrie do lidaroveho SLAM modulu, poloha lidaroveho SLAM drzi vizualni mapu
    private boolean fuseSend = true;
    private double voLE = Double.NaN, voLN, voLH, voAF, voAR, voATh; private long voSentAt, alignAt; private volatile boolean voReset;
    private volatile List<GeoAr.Pt> routePts = new ArrayList<GeoAr.Pt>(), nodePts = new ArrayList<GeoAr.Pt>(), myPts = new ArrayList<GeoAr.Pt>();

    static final String[] SRC_HINT = { "Kamera modulu", "ESP32-CAM", "Vlastní MJPEG adresa" };

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b); phoneImu = new PhoneImu(this);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        prefs = getSharedPreferences("vision", MODE_PRIVATE);
        api = new RemoteApi(h);
        String[] u = getIntent().getStringArrayExtra("urls"), n = getIntent().getStringArrayExtra("names");
        if (u != null) urls = u;
        if (n != null) names = n;
        loadSettings();

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xFF0B1015);
        bar = new LinearLayout(this);
        bar.setBackgroundColor(0xFF1B242C);
        bar.setGravity(Gravity.CENTER_VERTICAL);
        addBtn(bar, "Zpět", 0xFF263340, new Runnable() { public void run() { finish(); } });
        addBtn(bar, "⛶ Max", 0xFF00897B, new Runnable() { public void run() { setMax(true); } });
        addBtn(bar, "Náhledy", 0xFF263340, new Runnable() { public void run() { if (!maxMode) setMax(true); showGrid(true); } });
        addBtn(bar, "STOP", 0xFFB71C1C, new Runnable() { public void run() { stopAll("STOP"); } });
        addBtn(bar, "Vrstvy…", 0xFF263340, new Runnable() { public void run() { layersDialog(); } });
        addBtn(bar, "Sledovat…", 0xFFE65100, new Runnable() { public void run() { followDialog(); } });
        addBtn(bar, "Zdroj…", 0xFF263340, new Runnable() { public void run() { sourceDialog(); } });
        addBtn(bar, "Algoritmy…", 0xFF1565C0, new Runnable() { public void run() { algoDialog(); } });
        addBtn(bar, "Kamera…", 0xFF263340, new Runnable() { public void run() { camDialog(); } });
        addBtn(bar, "Klepnutí…", 0xFF263340, new Runnable() { public void run() { tapDialog(); } });
        addBtn(bar, "Reset", 0xFF6D4C41, new Runnable() { public void run() { vision.reset(); model.reset(); if (m3.on) new Thread(new Runnable() { public void run() { m3.reset(); } }).start(); aligned = false; toast("Mapa, trasa a 3D model vymazány"); } });
        addBtn(bar, "Uložit", 0xFF2E7D32, new Runnable() { public void run() { export(); } });
        addBtn(bar, "Značky", 0xFF263340, new Runnable() { public void run() { markerSheets(); } });
        root.addView(bar);
        LinearLayout body = new LinearLayout(this);
        view = new VView(this);
        map = new MapView(this);
        vFrame = new FrameLayout(this);
        vFrame.addView(view, new FrameLayout.LayoutParams(-1, -1));
        joy = new JoystickView(this);                               // rizeni v rezimu Max (vpravo dole, palec prave ruky)
        FrameLayout.LayoutParams jl = new FrameLayout.LayoutParams((int) (150 * d), (int) (150 * d), Gravity.BOTTOM | Gravity.RIGHT);
        jl.setMargins(0, 0, (int) (16 * d), (int) (20 * d));
        vFrame.addView(joy, jl);
        ovl = new LinearLayout(this); ovl.setOrientation(LinearLayout.VERTICAL); ovl.setPadding((int) (4 * d), (int) (4 * d), 0, 0);
        addOvlBtn("STOP", 0xE0B71C1C, new Runnable() { public void run() { stopAll("STOP"); } });
        addOvlBtn("Zmenšit", 0xC0263340, new Runnable() { public void run() { setMax(false); } });
        addOvlBtn("Náhledy", 0xC0263340, new Runnable() { public void run() { showGrid(true); } });
        addOvlBtn("Vrstvy", 0xC0263340, new Runnable() { public void run() { layersDialog(); } });
        addOvlBtn("Klepnutí", 0xC0263340, new Runnable() { public void run() { tapDialog(); } });
        addOvlBtn("Sledovat", 0xC0E65100, new Runnable() { public void run() { followDialog(); } });
        vFrame.addView(ovl, new FrameLayout.LayoutParams(-2, -2, Gravity.TOP | Gravity.LEFT));
        joy.setVisibility(View.GONE); ovl.setVisibility(View.GONE);
        body.addView(vFrame, new LinearLayout.LayoutParams(0, -1, 1.6f));
        body.addView(map, new LinearLayout.LayoutParams(0, -1, 1f));
        root.addView(body, new LinearLayout.LayoutParams(-1, 0, 1));
        status = new TextView(this);
        status.setTextColor(0xFFCFD8DC); status.setTextSize(11.5f);
        status.setPadding((int) (8 * d), (int) (2 * d), (int) (8 * d), (int) (3 * d));
        root.addView(status);
        setContentView(root);
        if (urls.length > 0) api.setBase(urls[0]);
        camLatencyMs = prefs.getInt("camLat", 250);
    }

    /** Obraz na celou obrazovku s rizenim robota (joystick, STOP, klepnuti = jet sem). */
    private void setMax(boolean on) {
        if (!on) showGrid(false);
        maxMode = on;
        bar.setVisibility(on ? View.GONE : View.VISIBLE);
        map.setVisibility(on ? View.GONE : View.VISIBLE);
        status.setVisibility(on ? View.GONE : View.VISIBLE);
        joy.setVisibility(on ? View.VISIBLE : View.GONE);
        ovl.setVisibility(on ? View.VISIBLE : View.GONE);
        if (on) getWindow().addFlags(WindowManager.LayoutParams.FLAG_FULLSCREEN); else getWindow().clearFlags(WindowManager.LayoutParams.FLAG_FULLSCREEN);
        if (on && urls.length == 0) toast("Není připojen modul – joystick a jízda na bod nebudou mít komu posílat");
        view.invalidate();
    }

    @Override
    public void onBackPressed() { if (gridOn) showGrid(false); else if (maxMode) setMax(false); else super.onBackPressed(); }

    // ------------------------------------------------------------ náhledy: 4 okna se všemi připojenými kamerami
    private FrameLayout grid; private boolean gridOn;
    private final List<MjpegView> gridViews = new ArrayList<MjpegView>();
    private final List<View> activeTiles = new ArrayList<View>();
    private final Runnable gridTick = new Runnable() { public void run() {
        if (!gridOn) return;
        for (View v : activeTiles) v.invalidate();                          // aktivní zdroj: snímky, které panel už přijímá
        h.postDelayed(this, 120);
    } };

    /** Zdroje pro náhledy: {klíč do prefs "src", adresa náhledu (null = aktivní zdroj), popis}. Nejvýš 4. */
    private List<String[]> gridSources() {
        List<String[]> l = new ArrayList<String[]>();
        String cur = prefs.getString("src", ""), curUrl = sourceUrl();
        for (int i = 0; i < urls.length; i++) {
            String key = "@module:" + i, full = urls[i] + "/stream?fps=15";
            boolean act = full.equals(curUrl);
            l.add(new String[] { key, act ? null : urls[i] + "/stream?fps=5", "Modul " + (i < names.length ? names[i] : urls[i]) });
        }
        List<String> esp = EspCams.known(this);
        for (int i = 0; i < esp.size(); i++) {
            String u = EspCams.streamUrl(esp.get(i));
            l.add(new String[] { u, u.equals(curUrl) ? null : u, EspCams.label(i, esp.get(i)) });
        }
        boolean curListed = false; for (String[] x : l) if (x[1] == null) curListed = true;
        if (!curListed && curUrl.length() > 0)                                    // aktivní zdroj mimo seznam (telefon, vlastní adresa)
            l.add(0, new String[] { cur, null, cur.startsWith("@local:") ? "Kamera tohoto telefonu" : "Vlastní zdroj" });
        // aktivní zdroj vždy mezi 4 okny
        while (l.size() > 4) { int k = l.size() - 1; if (l.get(k)[1] == null) k--; l.remove(k); }
        return l;
    }

    private void showGrid(boolean on) {
        if (on == gridOn) return;
        gridOn = on;
        if (!on) {
            for (MjpegView m : gridViews) m.stop();
            gridViews.clear(); activeTiles.clear();
            if (grid != null) { vFrame.removeView(grid); grid = null; }
            h.removeCallbacks(gridTick);
            return;
        }
        List<String[]> src = gridSources();
        if (src.isEmpty()) { gridOn = false; toast("Žádná kamera – připoj modul nebo najdi ESP32-CAM v Zdroj…"); return; }
        grid = new FrameLayout(this); grid.setBackgroundColor(0xFF000000);
        LinearLayout rows = new LinearLayout(this); rows.setOrientation(LinearLayout.VERTICAL);
        LinearLayout[] row = { new LinearLayout(this), new LinearLayout(this) };
        for (LinearLayout r : row) rows.addView(r, new LinearLayout.LayoutParams(-1, 0, 1));
        for (int i = 0; i < 4; i++) {
            FrameLayout tile = new FrameLayout(this);
            tile.setPadding((int) (1.5f * d), (int) (1.5f * d), (int) (1.5f * d), (int) (1.5f * d));
            if (i < src.size()) {
                final String[] sx = src.get(i);
                boolean act = sx[1] == null;
                tile.setBackgroundColor(act ? 0xFF00897B : 0xFF263340);           // aktivní zdroj zeleně orámovaný
                View v;
                if (act) { v = new ActiveTile(this); activeTiles.add(v); }
                else { MjpegView m = new MjpegView(this); m.start(sx[1]); gridViews.add(m); v = m; }
                tile.addView(v, new FrameLayout.LayoutParams(-1, -1));
                TextView lab = new TextView(this);
                lab.setText((act ? "● " : "") + sx[2]); lab.setTextColor(Color.WHITE); lab.setTextSize(12);
                lab.setBackgroundColor(0x99000000); lab.setPadding((int) (6 * d), (int) (2 * d), (int) (6 * d), (int) (2 * d));
                tile.addView(lab, new FrameLayout.LayoutParams(-2, -2, Gravity.TOP | Gravity.LEFT));
                View hit = new View(this);                                         // klepnutí = přepnout na tento zdroj a zpět do Max
                hit.setOnClickListener(new View.OnClickListener() { public void onClick(View vv) {
                    showGrid(false);
                    if (sx[1] != null) { prefs.edit().putString("src", sx[0]).commit(); restart(); toast("Zdroj: " + sx[2]); }
                } });
                tile.addView(hit, new FrameLayout.LayoutParams(-1, -1));
            } else {
                tile.setBackgroundColor(0xFF11161C);
                TextView e = new TextView(this); e.setText("—"); e.setTextColor(0xFF455A64); e.setGravity(Gravity.CENTER);
                tile.addView(e, new FrameLayout.LayoutParams(-1, -1));
            }
            row[i / 2].addView(tile, new LinearLayout.LayoutParams(0, -1, 1));
        }
        grid.addView(rows, new FrameLayout.LayoutParams(-1, -1));
        Button back = new cz.maros.phonemodule.compat.Btn(this);
        back.setText("Zpět"); back.setTextColor(Color.WHITE); back.setTextSize(12); back.setBackgroundColor(0xC0263340);
        back.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { showGrid(false); } });
        FrameLayout.LayoutParams bl = new FrameLayout.LayoutParams((int) (90 * d), (int) (40 * d), Gravity.TOP | Gravity.RIGHT);
        bl.setMargins(0, (int) (6 * d), (int) (6 * d), 0);
        grid.addView(back, bl);
        vFrame.addView(grid, new FrameLayout.LayoutParams(-1, -1));
        h.post(gridTick);
    }

    /** Dlaždice aktivního zdroje: kreslí poslední snímek panelu (ESP32-CAM obvykle nedovolí druhé spojení). */
    private final class ActiveTile extends View {
        private final Paint pp = new Paint(Paint.FILTER_BITMAP_FLAG); private final RectF r = new RectF();
        ActiveTile(Context c) { super(c); setBackgroundColor(0xFF000000); }
        @Override protected void onDraw(Canvas c) {
            Bitmap b = shown;
            if (b == null || b.isRecycled()) return;
            float sc = Math.min(getWidth() / (float) b.getWidth(), getHeight() / (float) b.getHeight());
            float w = b.getWidth() * sc, hh = b.getHeight() * sc;
            r.set((getWidth() - w) / 2, (getHeight() - hh) / 2, (getWidth() + w) / 2, (getHeight() + hh) / 2);
            c.drawBitmap(b, null, r, pp);
        }
    }

    // ------------------------------------------------------------ rizeni robota

    /** 10x za s: joystick ma vzdy prednost; jinak prikazy vlastni jizdy na bod (jen ze sveho snimku, jinak 0 = robot stoji). */
    private int tick;
    private final Runnable driveTick = new Runnable() { public void run() {
        h.postDelayed(this, 100);
        if (urls.length == 0) return;
        if (joy.isActive()) {
            if (go.active) go.stop("ruční řízení – jízda na bod zrušena");
            if (follow.active()) follow.stop("ruční řízení – sledování zrušeno");
            if (modNavGoing) navStop();
            api.drive(joy.getX1(), joy.getY1()); manualWas = true; return;
        }
        if (manualWas) { manualWas = false; api.drive(0, 0); return; }
        if (follow.active() && !(modNavGoing && followNav)) {      // sledovani: kurz + vykon (z posledniho snimku)
            long nowT = SystemClock.uptimeMillis(); boolean fresh = nowT - goCmdAt < 450;
            goWas = true;
            sendHeading(fresh ? goErr : 0, fresh ? goPow : 0, nowT);
            return;
        }
        if (go.active) {
            float[] c = goCmd; long nowT = SystemClock.uptimeMillis(); boolean fresh = nowT - goCmdAt < 450;       // bez cerstveho snimku nejet
            goWas = true;
            if (!hdgUnavailable && fresh) {                    // smer drzi podvozek svym IMU: kurz podvozku v okamziku snimku + odchylka ze snimku
                if (!hdgBusy && (tick++ % 2 == 0)) {
                    hdgBusy = true;
                    Map<String, String> q = new HashMap<String, String>();
                    q.put("rel", String.format(Locale.US, "%.1f", goErr)); q.put("p", String.format(Locale.US, "%.2f", goPow));
                    q.put("age", String.valueOf(Math.max(0, nowT - goFrameAt + camLatencyMs)));
                    api.postFast("/api/drive/hdg", q, 1200, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                        hdgBusy = false;
                        if (err != null && (err.contains("409") || err.contains("IMU"))) { hdgUnavailable = true; }   // podvozek bez IMU: zataceni jako drive
                    } });
                }
                return;
            }
            api.drive(fresh ? c[0] : 0, fresh ? c[1] : 0);
        } else if (goWas) { goWas = false; api.drive(0, 0); if (!follow.active()) toast(follow.msg.length() > 0 && !go.active ? follow.msg : go.state); }
    } };

    /** Povel podvozku: kurz (odchylka ze snimku k jeho kurzu v okamziku snimku) + vykon; bez IMU podvozku zataceni joystickem. */
    private void sendHeading(double err, double pw, long nowT) {
        if (!hdgUnavailable) {
            if (hdgBusy || (tick++ % 2) != 0) return;
            hdgBusy = true;
            Map<String, String> q = new HashMap<String, String>();
            q.put("rel", String.format(Locale.US, "%.1f", err)); q.put("p", String.format(Locale.US, "%.2f", pw));
            q.put("age", String.valueOf(Math.max(0, nowT - goFrameAt + camLatencyMs)));
            api.postFast("/api/drive/hdg", q, 1200, new RemoteApi.Result() { public void done(JSONObject o, String e) {
                hdgBusy = false;
                if (e != null && (e.contains("409") || e.contains("IMU"))) hdgUnavailable = true;
            } });
            return;
        }
        float x = (float) Math.max(-0.6, Math.min(0.6, err / 40.0)), y = (float) pw;
        if (Math.abs(err) > 30 || pw == 0) { y = 0; x = Math.abs(err) < 3 ? 0 : (float) (Math.signum(err) * 0.35); }
        api.drive(x, y);
    }

    /** Body lidaru (cerstve) v souradnicich robota: {pocet} a plni pole. */
    private final float[] lF = new float[360], lR = new float[360];
    private int lidarPts() {
        int[] m = lidarMm;
        if (m == null || SystemClock.uptimeMillis() - lidarAt > 1000) return 0;
        int n = 0;
        for (int i = 0; i < 360; i++) { if (m[i] <= 60) continue; double r = m[i] / 1000.0, a = Math.toRadians(i); lF[n] = (float) (r * Math.cos(a)); lR[n] = (float) (r * Math.sin(a)); n++; }
        return n;
    }

    private void followDialog() {
        final String[] it = { "Sledovat červený předmět", "Sledovat jinou barvu…", "Sledovat vybraný objekt (klepni na něj)", "Nastavení sledování…", "Zastavit sledování" };
        new AlertDialog.Builder(this).setTitle("Sledování").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w == 0) startColorFollow(prefs.getString("fCol", "red"));
            else if (w == 1) {
                final String[] ck = { "red", "orange", "yellow", "green", "blue", "learned" };
                new AlertDialog.Builder(VisionActivity.this).setTitle("Barva").setItems(new String[] { "Červená", "Oranžová", "Žlutá", "Zelená", "Modrá", "Naučená klepnutím" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                    if ("learned".equals(ck[w2]) && vision.colorModel == null) { tapMode = 0; toast("Nejdřív klepni do obrazu na barevný předmět (naučí se), pak znovu Sledovat"); return; }
                    prefs.edit().putString("fCol", ck[w2]).commit(); startColorFollow(ck[w2]);
                } }).show();
            }
            else if (w == 2) { tapMode = 4; toast("Klepni do obrazu na objekt, který má robot sledovat"); }
            else if (w == 3) followSettings();
            else stopAll("sledování zastaveno");
        } }).show();
    }

    private void startColorFollow(String key) {
        if (urls.length == 0) { toast("Není připojen modul"); return; }
        synchronized (vision) {
            Detect.ColorModel m = "learned".equals(key) && vision.colorModel != null ? vision.colorModel : Detect.ColorModel.preset(key);
            m.tolH = prefs.getFloat("fTol", m.tolH); m.minS = prefs.getFloat("fMinS", Float.isNaN(m.minS) ? 0.4f : m.minS); m.minV = prefs.getFloat("fMinV", Float.isNaN(m.minV) ? 0.2f : m.minV);
            vision.colorModel = m; vision.color = true;
            if (!vision.odo) { vision.odo = true; vision.vs.reset(); }
        }
        followColor = true; go.stop(""); follow.start(); armed = true;
        toast("Sleduji " + vision.colorModel.name.toLowerCase(Locale.ROOT) + " předmět · odstup " + follow.followDist + " m · zastaví STOP / joystick");
    }

    private void startObjectFollow(float u, float v) {
        synchronized (vision) { vision.startTrack((int) u, (int) v); if (!vision.odo) { vision.odo = true; vision.vs.reset(); } }
        followColor = false; go.stop(""); follow.start(); armed = true;
        toast("Sleduji vybraný objekt · odstup " + follow.followDist + " m");
    }

    private void followSettings() {
        Detect.ColorModel def = Detect.ColorModel.preset(prefs.getString("fCol", "red"));
        final String[] lab = { "Odstup od cíle [m]", "Max. výkon (0,1–1)", "Tolerance odstínu [°] (červená 15)", "Min. sytost barvy (0–1)", "Min. jas (0–1)", "Min. velikost předmětu [% obrazu]", "Vzdálený cíl objíždět přes SLAM modulu (1 = ano)" };
        final double[] val = { follow.followDist, follow.maxPow, prefs.getFloat("fTol", def.tolH), prefs.getFloat("fMinS", def.minS), prefs.getFloat("fMinV", def.minV), prefs.getFloat("fArea", 0.3f), followNav ? 1 : 0 };
        final LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        final EditText[] ed = new EditText[lab.length];
        for (int i = 0; i < lab.length; i++) {
            TextView t = new TextView(this); t.setText(lab[i]); l.addView(t);
            ed[i] = new EditText(this); ed[i].setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL);
            ed[i].setText(String.format(Locale.US, "%.2f", val[i])); l.addView(ed[i]);
        }
        android.widget.ScrollView sv = new android.widget.ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle("Nastavení sledování").setView(sv).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            try {
                double[] v = new double[lab.length];
                for (int i = 0; i < lab.length; i++) v[i] = Double.parseDouble(ed[i].getText().toString().trim().replace(',', '.'));
                follow.followDist = clamp(v[0], 0.3, 5); follow.maxPow = clamp(v[1], 0.1, 1); followNav = v[6] >= 0.5;
                prefs.edit().putFloat("fDist", (float) follow.followDist).putFloat("fPow", (float) follow.maxPow).putFloat("fTol", (float) clamp(v[2], 3, 60))
                        .putFloat("fMinS", (float) clamp(v[3], 0, 1)).putFloat("fMinV", (float) clamp(v[4], 0, 1)).putFloat("fArea", (float) clamp(v[5], 0.01, 30)).putBoolean("fNav", followNav).commit();
                if (followColor && follow.active()) startColorFollow(prefs.getString("fCol", "red"));
                toast("Uloženo");
            } catch (Exception e) { toast("Neplatné číslo"); }
        } }).setNegativeButton("Zrušit", null).show();
    }

    /** Cil sledovani z posledniho snimku: {vpred, vlevo} [m] v souradnicich robota, nebo null. */
    private double[] followTarget() {
        CamModel cm = vision.vs.cam;
        if (followColor) {
            Detect.Obj best = null; float minA = prefs.getFloat("fArea", 0.3f) / 100f * cm.w * cm.h;
            for (Detect.Obj o : vision.objs) if ("color".equals(o.kind) && (o.x1 - o.x0) * (o.y1 - o.y0) >= minA && (best == null || (o.x1 - o.x0) * (o.y1 - o.y0) > (best.x1 - best.x0) * (best.y1 - best.y0))) best = o;
            if (best == null) return null;
            double[] g = cm.ground(best.cx(), Math.min(cm.h - 1, best.y1), 15);      // spodni okraj predmetu = misto na zemi
            return g == null ? null : new double[] { g[0] + camFwd, g[1] };
        }
        Detect.Template tp = vision.tpl;
        if (!vision.track || tp == null || tp.lost) return null;
        double[] g = cm.ground(tp.x, tp.y, 15);
        return g == null ? null : new double[] { g[0] + camFwd, g[1] };
    }

    private void navStop() {
        modNavGoing = false;
        Map<String, String> q = new HashMap<String, String>(); q.put("stop", "1");
        api.postTo(urls[0], "/api/nav", q);
    }

    private void stopAll(String why) {
        go.stop(why); follow.stop(why);
        if (urls.length > 0) { navStop(); api.drive(0, 0); h.postDelayed(new Runnable() { public void run() { api.drive(0, 0); } }, 250); }
        goWas = false;
        toast("Zastaveno");
    }

    /** Tlačítko svislého sloupce v Max: pevná šířka (addBtn má šířku 0 s váhou pro vodorovnou lištu – ve sloupci bylo neviditelné). */
    private void addOvlBtn(String t, int col, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this);
        b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams((int) (96 * d), (int) (40 * d));
        lp.bottomMargin = (int) (4 * d);
        ovl.addView(b, lp);
    }

    private void addBtn(LinearLayout bar, String t, int col, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this);
        b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, (int) (42 * d), 1);
        lp.leftMargin = (int) (2 * d);
        bar.addView(b, lp);
    }

    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }

    // ------------------------------------------------------------ nastaveni

    private void loadSettings() {
        CamModel c = vision.vs.cam;
        c.hfovDeg = prefs.getFloat("hfov", 62); c.heightM = prefs.getFloat("height", 0.30f); c.pitchDeg = prefs.getFloat("pitch", 20);
        c.yawDeg = prefs.getFloat("yaw", 0); c.rollDeg = prefs.getFloat("roll", 0); c.update();
        vision.odo = prefs.getBoolean("odo", true); vision.slam = prefs.getBoolean("slam", true); vision.scan3d = prefs.getBoolean("scan3d", true);
        vision.markers = prefs.getBoolean("markers", true); vision.motion = prefs.getBoolean("motion", false); vision.showFeatures = prefs.getBoolean("feat", true);
        vision.vs.imuFuse = prefs.getBoolean("imu", true); phoneImuOn = prefs.getBoolean("phoneImu", false); faces = prefs.getBoolean("faces", false);
        vision.markerSizeM = prefs.getFloat("markerSize", 0.15f);
        vision.procWidth = prefs.getInt("procW", 320);
        showLidar = prefs.getBoolean("lyLidar", true); showGps = prefs.getBoolean("lyGps", true); showIrCam = prefs.getBoolean("lyIrCam", false); showIrPhone = prefs.getBoolean("lyIrPh", false);
        lidarH = prefs.getFloat("lidarH", 0.20f); camFwd = prefs.getFloat("camFwd", 0f);
        tapMode = prefs.getInt("tap", 2);                   // vychozi: klepnuti = jet sem
        fuseSend = prefs.getBoolean("fuseSend", true); model3d = prefs.getBoolean("model3d", false); meshView = prefs.getBoolean("meshView", true); m3.url = prefs.getString("m3url", ""); m3.on = prefs.getBoolean("m3on", false) && m3.url.length() > 0;
        follow.followDist = prefs.getFloat("fDist", 1.0f); follow.maxPow = prefs.getFloat("fPow", 0.55f); followNav = prefs.getBoolean("fNav", true);
        myPts = loadMyPts();
    }

    private void saveSettings() {
        CamModel c = vision.vs.cam;
        prefs.edit().putFloat("hfov", (float) c.hfovDeg).putFloat("height", (float) c.heightM).putFloat("pitch", (float) c.pitchDeg)
                .putFloat("yaw", (float) c.yawDeg).putFloat("roll", (float) c.rollDeg)
                .putBoolean("odo", vision.odo).putBoolean("slam", vision.slam).putBoolean("scan3d", vision.scan3d).putBoolean("markers", vision.markers)
                .putBoolean("motion", vision.motion).putBoolean("feat", vision.showFeatures).putBoolean("imu", vision.vs.imuFuse).putBoolean("phoneImu", phoneImuOn).putBoolean("faces", faces)
                .putFloat("markerSize", (float) vision.markerSizeM).putInt("procW", vision.procWidth)
                .putBoolean("lyLidar", showLidar).putBoolean("lyGps", showGps).putBoolean("lyIrCam", showIrCam).putBoolean("lyIrPh", showIrPhone).putFloat("lidarH", (float) lidarH).putFloat("camFwd", (float) camFwd).putInt("tap", tapMode).putBoolean("fuseSend", fuseSend).putBoolean("model3d", model3d).putBoolean("m3on", m3.on).putString("m3url", m3.url).commit();
    }

    private String sourceUrl() {
        String s = prefs.getString("src", "");
        if (s.startsWith("@local:")) return s;            // kamera tohoto telefonu (klíč čipu z Camera2)
        if (s.startsWith("@module")) {                     // kamera aktualniho modulu (po prepnuti modulu se nepripojuje ke staremu)
            int i = 0; try { i = Integer.parseInt(s.substring(s.indexOf(':') + 1)); } catch (Exception ignored) { }
            if (urls.length > 0) return urls[Math.min(i, urls.length - 1)] + "/stream?fps=15";
            s = "";
        } else if (s.endsWith("/stream?fps=15") && urls.length > 0) {   // stara pevna adresa kamery modulu: prevest na "aktualni modul"
            boolean known = false; for (String u : urls) if (s.startsWith(u)) known = true;
            if (!known) { prefs.edit().putString("src", "@module:0").commit(); return urls[0] + "/stream?fps=15"; }
        }
        if (s.length() > 0) return s;
        if (urls.length > 0) return urls[0] + "/stream?fps=15";
        List<String> esp = EspCams.known(this);
        return esp.isEmpty() ? "" : EspCams.streamUrl(esp.get(0));
    }

    private void sourceDialog() {
        final List<String> us = new ArrayList<String>();
        List<String> it = new ArrayList<String>();
        for (int i = 0; i < urls.length; i++) { us.add(urls[i] + "/stream?fps=15"); it.add("Kamera modulu " + (i < names.length ? names[i] : urls[i])); }
        List<String> esp = EspCams.known(this);
        for (int i = 0; i < esp.size(); i++) { us.add(EspCams.streamUrl(esp.get(i))); it.add(EspCams.label(i, esp.get(i))); }
        final int nModCam = urls.length > 0 ? 1 : 0;
        it.add("Kamera tohoto telefonu (operátor) – vybrat čip…");
        if (nModCam > 0) it.add("Kamera modulu – vybrat čip / senzor…");
        it.add("Rozlišení obrazu…");
        it.add("Hledat ESP32-CAM v síti…");
        it.add("Vlastní MJPEG adresa…");
        new AlertDialog.Builder(this).setTitle("Zdroj obrazu").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w < us.size()) { prefs.edit().putString("src", w < urls.length ? "@module:" + w : us.get(w)).commit(); restart(); return; }
            if (w == us.size()) { localCamDialog(); return; }
            if (nModCam > 0 && w == us.size() + 1) { moduleCamDialog(); return; }
            if (w == us.size() + 1 + nModCam) { resolutionDialog(); return; }
            if (w == us.size() + 2 + nModCam) {
                toast("Hledám ESP32-CAM…");
                EspCams.scan(VisionActivity.this, new EspCams.Done() { public void found(final List<String> ips) { h.post(new Runnable() { public void run() { toast("Nalezeno ESP32-CAM: " + ips.size()); if (!isFinishing()) sourceDialog(); } }); } });
                return;
            }
            final EditText e = new EditText(VisionActivity.this);
            e.setText(sourceUrl());
            new AlertDialog.Builder(VisionActivity.this).setTitle("MJPEG adresa").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                prefs.edit().putString("src", e.getText().toString().trim()).commit(); restart(); } }).show();
        } }).show();
    }

    /** Zorný úhel vodorovně z ekvivalentu ohniska [mm] (kinofilm, úhlopříčka 43,27 mm, snímač 4:3 = šířka 34,6 mm). */
    static double hfovFromMm(double mm, boolean portrait, double aspectHW) { double wmm = portrait ? 34.62 * Math.min(0.75, aspectHW) : 34.62; /* výřez proudu ze snímače 4:3 */ return Math.toDegrees(2 * Math.atan(wmm / (2 * mm))); }

    private void applyLensFov(JSONObject o, boolean portrait) {
        int mm = o != null ? o.optInt("mm", 0) : 0;
        if (mm <= 0) return;
        double fov = hfovFromMm(mm, portrait, prefs.getInt("localH", 720) / (double) prefs.getInt("localW", 1280));
        synchronized (vision) { CamModel c = vision.vs.cam; c.hfovDeg = fov; c.update(); }
        saveSettings();
        toast(String.format(Locale.US, "Zorný úhel nastaven z objektivu %d mm: %.0f° (Kamera… pro úpravu)", mm, fov));
    }

    /** Čipy kamery telefonu operátora (zadní, ultraširoká, tele, makro, přední, fyzické čipy logické kamery). */
    private void localCamDialog() {
        if (CompatAccess.sdk() < 21) { toast("Kamera telefonu jako zdroj potřebuje Android 5 nebo novější"); return; }
        if (!CompatAccess.granted(this, "android.permission.CAMERA")) { CompatAccess.request(this, new String[] { "android.permission.CAMERA" }); toast("Povol kameru a pak znovu Zdroj…"); return; }
        final JSONArray a = CompatAccess.cameras(this);
        if (a.length() == 0) { toast("Telefon nehlásí žádnou kameru"); return; }
        final String cur = prefs.getString("src", "");
        String[] it = new String[a.length()];
        for (int i = 0; i < a.length(); i++) { JSONObject o = a.optJSONObject(i); it[i] = o.optString("label") + (cur.equals("@local:" + o.optString("key")) ? "  ✓" : ""); }
        new AlertDialog.Builder(this).setTitle("Kamera tohoto telefonu").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, final int w) {
            final JSONObject o = a.optJSONObject(w);
            new AlertDialog.Builder(VisionActivity.this).setTitle("Jak je telefon držený / upevněný?").setItems(new String[] { "Na šířku (obraz beze změny)", "Na výšku (otočit o 90°)", "Na výšku obráceně (270°)", "Vzhůru nohama (180°)" },
                new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int r) {
                    int rot = r == 1 ? 90 : r == 2 ? 270 : r == 3 ? 180 : 0;
                    prefs.edit().putString("src", "@local:" + o.optString("key")).putInt("localRot", rot).putInt("localSo", o.optInt("so", 90)).putBoolean("localFront", "front".equals(o.optString("facing"))).commit();
                    if (!phoneImuOn && phoneImu.available()) { phoneImuOn = true; saveSettings(); toast("Zapnuto IMU tohoto telefonu (kurz, sklon a náklon kamery) – vypnout v Algoritmy…"); }
                    applyLensFov(o, rot == 90 || rot == 270);
                    restart();
                } }).show();
        } }).show();
    }

    /** Čipy kamery modulu (/api/cameras na modulu) – výběr se pošle modulu (/api/camera?select=) a modul si ho pamatuje. */
    private void moduleCamDialog() {
        String s0 = prefs.getString("src", ""); int mi = 0;
        if (s0.startsWith("@module")) try { mi = Integer.parseInt(s0.substring(s0.indexOf(':') + 1)); } catch (Exception ignored) { }
        final String base = urls[Math.min(mi, urls.length - 1)]; final int fmi = Math.min(mi, urls.length - 1);
        toast("Načítám kamery modulu…");
        new Thread(new Runnable() { public void run() {
            try {
                final JSONObject r = new JSONObject(httpGet(base + "/api/cameras", 5000));
                final JSONArray a = r.optJSONArray("cameras"); final String sel = r.optString("selected");
                h.post(new Runnable() { public void run() {
                    if (a == null || a.length() == 0) { toast("Modul nehlásí žádnou kameru"); return; }
                    String[] it = new String[a.length()];
                    for (int i = 0; i < a.length(); i++) { JSONObject o = a.optJSONObject(i); it[i] = o.optString("label") + (o.optString("key").equals(sel) ? "  ✓" : ""); }
                    new AlertDialog.Builder(VisionActivity.this).setTitle("Kamera modulu").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                        final JSONObject o = a.optJSONObject(w);
                        new Thread(new Runnable() { public void run() {
                            String err = null;
                            try { httpPost(base + "/api/camera?select=" + java.net.URLEncoder.encode(o.optString("key"), "UTF-8"), 6000); } catch (Exception e) { err = e.getClass().getSimpleName() + " " + e.getMessage(); }
                            final String e2 = err;
                            h.post(new Runnable() { public void run() {
                                if (e2 != null) { toast("Modul kameru nepřepnul: " + e2); return; }
                                prefs.edit().putString("src", "@module:" + fmi).commit();
                                applyLensFov(o, false); toast("Kamera modulu: " + o.optString("label")); restart();
                            } });
                        } }).start();
                    } }).show();
                } });
            } catch (final Exception e) { h.post(new Runnable() { public void run() { toast("Kamery modulu nejdou načíst: " + e.getMessage()); } }); }
        } }).start();
    }

    private static String httpPost(String u, int timeout) throws java.io.IOException {
        HttpURLConnection c = (HttpURLConnection) new URL(u).openConnection(); c.setConnectTimeout(4000); c.setReadTimeout(timeout);
        c.setRequestMethod("POST"); c.setDoOutput(true); c.setFixedLengthStreamingMode(0);
        try {
            c.getOutputStream().close();
            int code = c.getResponseCode();
            if (code >= 400) throw new java.io.IOException("HTTP " + code);
            InputStream in = c.getInputStream(); java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream(); byte[] b = new byte[8192]; int n;
            while ((n = in.read(b)) > 0) bo.write(b, 0, n);
            in.close(); return new String(bo.toByteArray(), "UTF-8");
        } finally { c.disconnect(); }
    }

    /** Rozlišení obrazu: kamera tohoto telefonu (Camera2, znovu otevřít) nebo kamera modulu (/api/camera?size=). */
    private void resolutionDialog() {
        final boolean local = isLocalSrc();
        if (!local && urls.length == 0) { toast("Rozlišení jde měnit u kamery tohoto telefonu nebo kamery modulu"); return; }
        final int[][] rs = { { 640, 480 }, { 960, 540 }, { 1280, 720 }, { 1920, 1080 } };
        final String[] it = { "640 × 480 (rychlé, slabší síť)", "960 × 540", "1280 × 720 (doporučeno)", "1920 × 1080 (nejvíc detailu, pomalejší)" };
        String s0 = prefs.getString("src", ""); int mi0 = 0;
        if (s0.startsWith("@module")) try { mi0 = Integer.parseInt(s0.substring(s0.indexOf(':') + 1)); } catch (Exception ignored) { }
        final String base = urls.length > 0 ? urls[Math.min(mi0, urls.length - 1)] : "";
        new AlertDialog.Builder(this).setTitle(local ? "Rozlišení – kamera tohoto telefonu" : "Rozlišení – kamera modulu").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, final int w) {
            if (local) { prefs.edit().putInt("localW", rs[w][0]).putInt("localH", rs[w][1]).commit(); toast("Rozlišení " + rs[w][0] + " × " + rs[w][1]); restart(); return; }
            new Thread(new Runnable() { public void run() {
                String err = null;
                try { httpPost(base + "/api/camera?size=" + rs[w][0] + "x" + rs[w][1], 6000); } catch (Exception e) { err = e.getClass().getSimpleName() + " " + e.getMessage(); }
                final String e2 = err;
                h.post(new Runnable() { public void run() { toast(e2 != null ? "Modul rozlišení nezměnil: " + e2 : "Kamera modulu: " + rs[w][0] + " × " + rs[w][1] + " (modul vybere nejbližší, které čip umí)"); if (e2 == null) restart(); } });
            } }).start();
        } }).show();
    }

    private static String httpGet(String u, int timeout) throws java.io.IOException {
        HttpURLConnection c = (HttpURLConnection) new URL(u).openConnection(); c.setConnectTimeout(4000); c.setReadTimeout(timeout);
        try {
            InputStream in = c.getInputStream(); java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream(); byte[] b = new byte[8192]; int n;
            while ((n = in.read(b)) > 0) bo.write(b, 0, n);
            in.close(); return new String(bo.toByteArray(), "UTF-8");
        } finally { c.disconnect(); }
    }

    // ---- 3D model z obrazu (TSDF a Surface Nets z VoxelMap): vlastní vlákno, bere vždy nejnovější snímek se známou polohou
    final Model3d model = new Model3d();
    boolean model3d, meshView = true;        // meshView: síť přes obraz (jinak body)
    private volatile Object[] modelJob; private Thread modelTh; private volatile boolean modelAlive = true;
    @Override protected void onDestroy() { modelAlive = false; m3.stop(); super.onDestroy(); }

    // ---- 3D model MASt3R-SLAM: snímky jdou na server na PC s GPU (pc-tools/mast3r), zpět husté mračno zarovnané do souřadnic MAROS
    final Mast3rLink m3 = new Mast3rLink();
    private void m3Submit(byte[] jpeg, long at) {
        double[] c = null, R = null;
        synchronized (vision) {
            CamModel s0 = vision.vs.cam;
            if (vision.odo && vision.vs.frames > 2 && vision.vs.lostFrames <= 2) { c = new double[] { vision.vs.e, vision.vs.n, s0.heightM }; R = s0.camToWorld(vision.vs.hdg); }
        }
        m3.offer(jpeg, at, c, R);
    }
    private void m3Dialog(final Runnable done) {
        final EditText ed = new EditText(this); ed.setText(m3.url.length() > 0 ? m3.url : "http://192.168.1.10:8787"); ed.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_URI);
        new AlertDialog.Builder(this).setTitle("MASt3R-SLAM – adresa serveru").setMessage("PC s NVIDIA GPU (Linux), v MASt3R-SLAM spuštěný maros_mast3r_server.py (návod pc-tools/mast3r/README-CZ.md). Zarovnání do mapy MAROS potřebuje Optickou odometrii nebo fúzi s lidarovým SLAM a pohyb aspoň 25 cm.")
            .setView(cz.maros.phonemodule.compat.Look.pad(ed)).setPositiveButton("Připojit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                String u = ed.getText().toString().trim(); while (u.endsWith("/")) u = u.substring(0, u.length() - 1);
                if (u.length() > 0 && !u.startsWith("http")) u = "http://" + u;
                m3.url = u; m3.on = u.length() > 0; saveSettings(); if (done != null) done.run();
            } }).setNegativeButton("Zrušit", null).show();
    }
    private void modelSubmit(Img im, long at) {
        CamModel c = new CamModel(); double e, n, hh;
        synchronized (vision) {
            CamModel s0 = vision.vs.cam; if (!vision.odo || vision.vs.frames <= 2 || vision.vs.lostFrames > 2) return;
            c.hfovDeg = s0.hfovDeg; c.heightM = s0.heightM; c.pitchDeg = s0.pitchDeg; c.yawDeg = s0.yawDeg; c.rollDeg = s0.rollDeg; c.set(im.w, im.h);
            e = vision.vs.e; n = vision.vs.n; hh = vision.vs.hdg;
        }
        modelJob = new Object[] { im, c, e, n, hh, at };
        if (modelTh == null) {
            modelTh = new Thread("vize-3d-model") { public void run() {
                while (modelAlive) {
                    Object[] j = modelJob; modelJob = null;
                    if (j == null) { try { Thread.sleep(30); } catch (InterruptedException ex) { return; } continue; }
                    try { model.add((Img) j[0], (CamModel) j[1], (Double) j[2], (Double) j[3], (Double) j[4], (Long) j[5]); } catch (Throwable ignored) { }
                }
            } };
            modelTh.setPriority(Thread.MIN_PRIORITY); modelTh.start();
        }
    }

    /** 3D model: A = ARCore v tomto telefonu (hloubka a poloha ze ARCore, síť přes obraz jako VoxelMap), B = stereo z pohybu z tohoto zdroje. */
    /** Stav ARCore v tomto telefonu (třída ar.* se načte jen na Androidu 7+). */
    private int arSupport() {
        if (CompatAccess.sdk() < 24) return 2;
        try { return (Integer) Class.forName("cz.maros.phonemodule.ar.ArScanActivity").getMethod("support", android.content.Context.class).invoke(null, this); }
        catch (Throwable e) { return 2; }
    }
    private void model3dModeDialog() {
        final int ar = arSupport();
        String aTxt = ar == 2 ? "A – ARCore: TENTO TELEFON NEPODPORUJE (není na seznamu Google)"
                : ar == 1 ? "A – ARCore v tomto telefonu (nejdřív se nainstaluje „Google Play Services for AR“)"
                : "A – ARCore v tomto telefonu (jako VoxelMap: hloubka a poloha z ARCore, síť přes obraz)";
        String[] it = { aTxt,
                "B – z obrazu tohoto zdroje, síť přes obraz (kamera robota / modulu / ESP32-CAM / tento telefon)",
                "B – z obrazu tohoto zdroje, jen body" };
        new AlertDialog.Builder(this).setTitle("3D model z obrazu – režim").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w == 0) {
                if (ar == 2) { toast("ARCore běží jen na certifikovaných telefonech (developers.google.com/ar/devices). Použij B, nebo MASt3R-SLAM na PC – ten zvládne kameru jakéhokoli telefonu."); h.post(new Runnable() { public void run() { model3dModeDialog(); } }); return; }
                openArScan(); return;
            }
            model3d = true; meshView = w == 1; prefs.edit().putBoolean("meshView", meshView).commit(); saveSettings();
            toast("3D model B: jeď / choď pomalu (do 0,3 m/s), objížděj předměty z víc stran. Síť se ukáže po pár sekundách, Uložit = model.glb + model.ply");
        } }).setNegativeButton("Zrušit", null).show();
    }
    private void openArScan() {
        if (CompatAccess.sdk() < 24) { toast("ARCore potřebuje Android 7 nebo novější – použij režim B"); return; }
        try {
            android.content.Intent i = new android.content.Intent(); i.setClassName(this, "cz.maros.phonemodule.ar.ArScanActivity");
            if (localCam != null) stop();                       // kamera tohoto telefonu: ARCore ji potřebuje pro sebe
            startActivity(i);
        } catch (Throwable e) { toast("Skener ARCore nejde otevřít: " + e.getMessage()); }
    }

    private void algoDialog() {
        final String[] it = { "Body obrazu (zobrazit)", "Optická odometrie", "Vizuální SLAM (klíčové snímky, smyčky)", "3D skenování z pohybu",
                "Značky MAROS (číslo, vzdálenost)", "Barevný objekt (naučený klepnutím)", "Pohyb v obraze (kamera stojí)", "Sledování vybraného objektu",
                "Obličeje (Android)", "Kurz z IMU robota (spojit s odometrií)", "Fúze s lidarovým SLAM modulu (pohyb z kamery ↔ poloha z lidaru)",
                "3D model z obrazu – A: ARCore v tomto telefonu (jako VoxelMap) / B: stereo z pohybu…", "3D model MASt3R-SLAM (server na PC s NVIDIA GPU)", "IMU tohoto telefonu (kurz, sklon a náklon jeho kamery – telefon v ruce / na robotu)" };
        final boolean[] on = { vision.showFeatures, vision.odo, vision.slam, vision.scan3d, vision.markers, vision.color, vision.motion, vision.track, faces, vision.vs.imuFuse, fuseSend, model3d, m3.on, phoneImuOn };
        new AlertDialog.Builder(this).setTitle("Algoritmy").setMultiChoiceItems(it, on, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface dl, int w, boolean v) { on[w] = v; }
        }).setPositiveButton("Použít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            synchronized (vision) {
                vision.showFeatures = on[0]; vision.odo = on[1]; vision.slam = on[2]; vision.scan3d = on[3]; vision.markers = on[4];
                vision.color = on[5] && vision.colorModel != null; vision.motion = on[6]; vision.track = on[7] && vision.tpl != null; faces = on[8]; vision.vs.imuFuse = on[9]; fuseSend = on[10];
            }
            boolean ask3d = on[11] && !model3d;
            if (on[11] && !on[1]) toast("3D model B potřebuje polohu kamery – zapni Optickou odometrii (nebo fúzi s lidarovým SLAM)");
            model3d = on[11];
            if (ask3d) { model3d = false; h.post(new Runnable() { public void run() { model3dModeDialog(); } }); }
            if (on[13] && !phoneImuOn) {
                if (isLocalSrc()) toast("IMU telefonu: kurz pro odometrii a sklon i náklon kamery se berou z telefonu (Kamera… je přepsáno živě). Nulování a sever: panel IMU → Já (telefon operátora)");
                else h.post(new Runnable() { public void run() {
                    new AlertDialog.Builder(VisionActivity.this).setTitle("IMU tohoto telefonu").setMessage("IMU telefonu popisuje jeho vlastní kameru. Teď je zdrojem jiná kamera (modul / ESP32-CAM), u ní by kurz a náklon nesouhlasily. Přepnout zdroj na kameru tohoto telefonu?")
                        .setPositiveButton("Přepnout", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int x) { localCamDialog(); } })
                        .setNegativeButton("Nechat", null).show();
                } });
            }
            phoneImuOn = on[13]; phoneImuApply();
            if (on[12] && !m3.on) m3Dialog(new Runnable() { public void run() { toast("MASt3R-SLAM: snímky jdou na " + m3.url + " – mračno se ukáže v obraze i mapě, Uložit = mast3r.ply + mast3r.glb"); } });
            else if (!on[12]) m3.on = false;
            if (on[5] && vision.colorModel == null) { tapMode = 0; toast("Klepni do obrazu na barevný objekt, který se má hledat"); }
            if (on[7] && vision.tpl == null) { tapMode = 1; toast("Klepni do obrazu na objekt, který se má sledovat"); }
            saveSettings();
        } }).setNegativeButton("Zrušit", null).show();
    }

    private void camDialog() {
        final CamModel c = vision.vs.cam;
        final String[] lab = { "Zorný úhel vodorovně [°]", "Výška kamery nad zemí [m]", "Sklon dolů [°] (dron dolů = 90)", "Natočení vůči předku [° vpravo]", "Náklon [°]", "Velikost značky MAROS [m]", "Šířka zpracování [px] (240–640)",
                "Výška lidaru nad zemí [m]", "Kamera před středem lidaru [m] (za ním záporně)" };
        final double[] val = { c.hfovDeg, c.heightM, c.pitchDeg, c.yawDeg, c.rollDeg, vision.markerSizeM, vision.procWidth, lidarH, camFwd };
        final LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        final EditText[] ed = new EditText[lab.length];
        for (int i = 0; i < lab.length; i++) {
            TextView t = new TextView(this); t.setText(lab[i]); l.addView(t);
            ed[i] = new EditText(this); ed[i].setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
            ed[i].setText(String.format(Locale.US, i == 6 ? "%.0f" : "%.2f", val[i])); l.addView(ed[i]);
        }
        android.widget.ScrollView sv = new android.widget.ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle("Kamera a montáž").setView(sv)
                .setMessage("Odometrie bere měřítko z výšky kamery: změř ji co nejpřesněji. Sklon a natočení podle držáku.")
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                    try {
                        double[] v = new double[lab.length];
                        for (int i = 0; i < lab.length; i++) v[i] = Double.parseDouble(ed[i].getText().toString().trim().replace(',', '.'));
                        synchronized (vision) {
                            c.hfovDeg = clamp(v[0], 20, 170); c.heightM = clamp(v[1], 0.03, 50); c.pitchDeg = clamp(v[2], -10, 90); c.yawDeg = v[3]; c.rollDeg = clamp(v[4], -45, 45);
                            c.update(); vision.markerSizeM = clamp(v[5], 0.02, 3); vision.procWidth = (int) clamp(v[6], 240, 640);
                            lidarH = clamp(v[7], 0, 3); camFwd = clamp(v[8], -2, 2);
                        }
                        saveSettings(); toast("Uloženo. Pro novou mapu dej Reset.");
                    } catch (Exception e) { toast("Neplatné číslo"); }
                } }).setNegativeButton("Zrušit", null).show();
    }

    static double clamp(double v, double a, double b) { return Math.max(a, Math.min(b, v)); }

    private void tapDialog() {
        new AlertDialog.Builder(this).setTitle("Klepnutí do obrazu").setSingleChoiceItems(new String[] {
                "Naučit barvu objektu (hledat ji v obraze)", "Sledovat objekt (klepnout na něj)", "Jet sem (bod na zemi)", "Uložit GPS bod sem (bod na zemi)" }, tapMode,
                new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) { tapMode = w; dl.dismiss(); saveSettings();
                    toast(w == 2 ? "Klepni na místo na zemi – robot tam dojede (podržení = sledovat objekt)" : w == 3 ? "Klepni na místo na zemi – uloží se jako GPS bod" : "Klepni do obrazu na objekt"); } }).show();
    }

    private void layersDialog() {
        final String[] it = { "Body lidaru v obraze (barva = vzdálenost)", "GPS body v obraze (trasa, uzly GNSS, moje body)", "Body obrazu a jejich pohyb", "Smazat moje GPS body",
                "IR body z kamery (ESP32-CAM hledá maják sama, záměrný kříž)", "Jasné body – hledá telefon (v obraze kterékoli kamery)" };
        final boolean[] on = { showLidar, showGps, vision.showFeatures, false, showIrCam, showIrPhone };
        new AlertDialog.Builder(this).setTitle("Vrstvy v obraze").setMultiChoiceItems(it, on, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface dl, int w, boolean v) { on[w] = v; }
        }).setPositiveButton("Použít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            showLidar = on[0]; showGps = on[1]; synchronized (vision) { vision.showFeatures = on[2]; }
            if (on[3]) { myPts = new ArrayList<GeoAr.Pt>(); saveMyPts(); }
            showIrCam = on[4]; showIrPhone = on[5]; if (!showIrPhone) irPhone = null;
            irListen(showIrCam);
            saveSettings(); view.invalidate();
        } }).setNegativeButton("Zrušit", null).show();
    }

    private List<GeoAr.Pt> loadMyPts() {
        List<GeoAr.Pt> l = new ArrayList<GeoAr.Pt>();
        try {
            JSONArray a = new JSONArray(prefs.getString("myPts", "[]"));
            for (int i = 0; i < a.length(); i++) { JSONObject o = a.getJSONObject(i); l.add(new GeoAr.Pt(o.optString("name"), o.getDouble("lat"), o.getDouble("lon"), Double.NaN, 0xFFFF80AB, 2)); }
        } catch (Exception ignored) { }
        return l;
    }

    private void saveMyPts() {
        JSONArray a = new JSONArray();
        try { for (GeoAr.Pt p : myPts) a.put(new JSONObject().put("name", p.name).put("lat", p.lat).put("lon", p.lon)); } catch (Exception ignored) { }
        prefs.edit().putString("myPts", a.toString()).commit();
    }

    /** Kurz robota pro GPS vrstvu: kompas podvozku / modulu, jinak smer pohybu z GPS. */
    private Double absHeading() { Double a = imuHdg; return a != null ? a : gpsBearing; }

    // ------------------------------------------------------------ zivot a vlakna

    @Override
    protected void onResume() { super.onResume(); start(); h.post(poll); h.post(driveTick); h.post(lidarPoll); irListen(showIrCam); }

    @Override
    protected void onPause() {
        h.removeCallbacks(poll); h.removeCallbacks(driveTick); h.removeCallbacks(lidarPoll);
        if (go.active || modNavGoing || manualWas) stopAll("panel opuštěn");
        showGrid(false); irListen(false); stop(); super.onPause();
    }

    private void restart() { stop(); start(); }

    /** Příjem IR bodů z kamer (UDP 4280, broadcast z firmwaru ir_spots). */
    private void irListen(boolean on) {
        if (!on) { java.net.DatagramSocket s = irSock; irSock = null; if (s != null) s.close(); synchronized (irCam) { irCam.clear(); } return; }
        if (irSock != null) return;
        new Thread(new Runnable() { public void run() {
            java.net.DatagramSocket s = null;
            try {
                s = new java.net.DatagramSocket(null); s.setReuseAddress(true); s.setBroadcast(true); s.bind(new java.net.InetSocketAddress(4280));
                irSock = s; byte[] b = new byte[2048];
                while (irSock == s) {
                    java.net.DatagramPacket dp = new java.net.DatagramPacket(b, b.length);
                    s.receive(dp);
                    cz.maros.phonemodule.vision.IrSpots.Spot[] sp = cz.maros.phonemodule.vision.IrSpots.parse(new String(dp.getData(), 0, dp.getLength(), "UTF-8"));
                    if (sp == null) continue;
                    synchronized (irCam) { irCam.put(dp.getAddress().getHostAddress(), new Object[] { sp, SystemClock.uptimeMillis() }); }
                    h.post(redraw);
                }
            } catch (Exception e) { if (irSock == s) srcErr = "IR body: port 4280 – " + e.getClass().getSimpleName(); }
            finally { if (s != null) s.close(); if (irSock == s) irSock = null; }
        } }, "ir-udp").start();
    }

    /** IR body z kamery, která je právě zdrojem (podle IP v adrese zdroje); null = nejsou / staré (> 1 s). */
    private cz.maros.phonemodule.vision.IrSpots.Spot[] irOfSource() {
        String u = sourceUrl(), host;
        try { host = new URL(u).getHost(); } catch (Exception e) { return null; }
        Object[] o; synchronized (irCam) { o = irCam.get(host); }
        if (o == null || SystemClock.uptimeMillis() - (Long) o[1] > 1000) return null;
        return (cz.maros.phonemodule.vision.IrSpots.Spot[]) o[0];
    }

    private void start() {
        final String url = sourceUrl();
        if (urls.length > 0) api.setBase(urls[0]);
        if (url.length() == 0) { srcErr = "Není zdroj obrazu – vyber Zdroj…"; return; }
        running = true;
        if (url.startsWith("@local:")) {                    // kamera tohoto telefonu
            if (!CompatAccess.granted(this, "android.permission.CAMERA")) { srcErr = "Chybí oprávnění Kamera – Zdroj… → Kamera tohoto telefonu"; running = false; return; }
            srcErr = "";
            localCam = new LocalCam(this, url.substring(7), prefs.getInt("localRot", 0), 15, prefs.getInt("localW", 1280), prefs.getInt("localH", 720), new LocalCam.Out() {
                public void jpeg(byte[] j) { synchronized (frameLock) { latestJpeg = j; latestAt = SystemClock.uptimeMillis(); frameLock.notifyAll(); } }
                public void state(String err) { srcErr = err; }
            });
            localCam.start(); phoneImuApply();
            worker = new Thread(new Runnable() { public void run() { workLoop(); } }, "vision-work"); worker.start();
            return;
        }
        reader = new Thread(new Runnable() { public void run() { readLoop(url); } }, "vision-mjpeg");
        worker = new Thread(new Runnable() { public void run() { workLoop(); } }, "vision-work");
        reader.start(); worker.start();
    }

    private LocalCam localCam;
    // ---- IMU tohoto telefonu (když je zdrojem jeho kamera): kurz do odometrie, sklon a náklon do modelu kamery
    private PhoneImu phoneImu; boolean phoneImuOn; private boolean phoneImuRun;
    private boolean isLocalSrc() { return prefs.getString("src", "").startsWith("@local:"); }
    private boolean phoneImuActive() { return phoneImuOn && phoneImuRun && phoneImu.fresh(); }
    private void phoneImuApply() {
        boolean want = phoneImuOn && running && isLocalSrc() && phoneImu.available();
        if (want && !phoneImuRun) { phoneImu.setCamera(prefs.getInt("localSo", 90), prefs.getInt("localRot", 0), prefs.getBoolean("localFront", false)); phoneImu.start(); phoneImuRun = true; }
        else if (!want && phoneImuRun) { phoneImu.stop(); phoneImuRun = false; }
    }

    private void stop() {
        running = false;
        if (localCam != null) { localCam.stop(); localCam = null; }
        if (phoneImuRun) { phoneImu.stop(); phoneImuRun = false; }
        if (reader != null) reader.interrupt();
        if (worker != null) { synchronized (frameLock) { frameLock.notifyAll(); } }
        final HttpURLConnection c = conn; conn = null;
        if (c != null) new Thread(new Runnable() { public void run() { try { c.disconnect(); } catch (Exception ignored) { } } }).start();
        reader = null; worker = null;
    }

    /** MJPEG (multipart) -> posledni JPEG; starsi snimky se zahazuji (zpracovani je pomalejsi nez proud). */
    private void readLoop(String url) {
        byte[] buf = new byte[0];
        while (running) {
            HttpURLConnection c = null;
            try {
                c = (HttpURLConnection) new URL(url).openConnection();
                c.setConnectTimeout(4000); c.setReadTimeout(6000);
                conn = c;
                InputStream in = new java.io.BufferedInputStream(c.getInputStream(), 32768);
                srcErr = "";
                while (running) {
                    int len = MjpegView.nextPart(in);
                    if (len < 0) break;
                    if (len > 4000000) break;
                    if (buf.length < len) buf = new byte[len];
                    int got = 0;
                    while (got < len) { int r = in.read(buf, got, len - got); if (r < 0) break; got += r; }
                    if (got < len) break;
                    byte[] j = new byte[len]; System.arraycopy(buf, 0, j, 0, len);
                    synchronized (frameLock) { latestJpeg = j; latestAt = SystemClock.uptimeMillis(); frameLock.notifyAll(); }
                }
            } catch (Exception e) {
                srcErr = "Zdroj neodpovídá: " + e.getClass().getSimpleName();
            } finally { if (c != null) c.disconnect(); }
            if (running) try { Thread.sleep(1500); } catch (InterruptedException e) { return; }
        }
    }

    private int[] pxBuf = new int[0];

    private void workLoop() {
        int n = 0;
        while (running) {
            byte[] j; long at;
            synchronized (frameLock) {
                while (running && latestJpeg == null) { try { frameLock.wait(500); } catch (InterruptedException e) { return; } }
                if (!running) return;
                j = latestJpeg; at = latestAt; latestJpeg = null;
            }
            try {
                BitmapFactory.Options o = new BitmapFactory.Options();
                o.inJustDecodeBounds = true; BitmapFactory.decodeByteArray(j, 0, j.length, o);
                int s = 1; while (o.outWidth / (s * 2) >= vision.procWidth) s *= 2;
                o = new BitmapFactory.Options(); o.inSampleSize = s;
                Bitmap bm = BitmapFactory.decodeByteArray(j, 0, j.length, o);
                if (bm == null) continue;
                int bw = bm.getWidth(), bh = bm.getHeight();
                if (pxBuf.length < bw * bh) pxBuf = new int[bw * bh];
                int[] px = pxBuf;
                bm.getPixels(px, 0, bw, 0, 0, bw, bh);
                Img im = Img.fromArgb(px, bw, bh, vision.procWidth);
                if (showIrPhone) irPhone = cz.maros.phonemodule.vision.IrSpots.detect(im.gray, im.w, im.h, 200, 40, 0.02, 8);
                List<Detect.Obj> extra = null;
                if (faces && (n++ % 3) == 0) extra = faces(bm, im.w / (float) bw);
                double lh = liveHeight;
                if (lh > 0.05 && vision.vs.cam.pitchDeg >= 60) synchronized (vision) {          // vyska dronu se meni: meritko odometrie z MTF-01P
                    CamModel cm = vision.vs.cam; cm.heightM = cm.heightM * 0.7 + lh * 0.3; cm.update();
                }
                if (phoneImuActive()) {                                // telefon v ruce: kurz, sklon a náklon kamery živě z jeho IMU
                    imuHdg = phoneImu.hdg;
                    synchronized (vision) { CamModel cm = vision.vs.cam; cm.pitchDeg = phoneImu.pitchDown; cm.rollDeg = phoneImu.roll; cm.yawDeg = 0; cm.update(); }
                }
                vision.process(im, at, vision.vs.imuFuse ? imuHdg : null, extra);
                if (model3d) modelSubmit(im, at);
                if (m3.on) m3Submit(j, at);
                if (go.active) synchronized (vision) {                 // jizda na bod: poloha z odometrie, cil zpresnuje sledovac
                    Detect.Template tp = vision.tpl; double[] meas = null;
                    if (vision.track && tp != null && !tp.lost) meas = vision.vs.cam.ground(tp.x, tp.y, 15);
                    boolean pok = vision.odo && vision.vs.frames > 2 && vision.vs.lostFrames <= 2;
                    goCmd = go.update(at, pok, vision.vs.e, vision.vs.n, vision.vs.hdg, meas);
                    goCmdAt = SystemClock.uptimeMillis(); goFrameAt = at; goErr = go.hdgErr; goPow = go.pow;
                }
                if (follow.active()) {
                    double[] meas; double[] pose;
                    synchronized (vision) { meas = followTarget(); pose = vision.odo && vision.vs.frames > 2 && vision.vs.lostFrames <= 2 ? new double[] { vision.vs.e, vision.vs.n, vision.vs.hdg } : null; }
                    int ln = lidarPts();
                    follow.update(at, meas, pose, ln > 0 ? lF : null, lR, ln);
                    goErr = follow.hdgErr; goPow = follow.pow; goCmdAt = SystemClock.uptimeMillis(); goFrameAt = at;
                    // vzdaleny cil a lidarovy SLAM modulu zna polohu: jet navigaci modulu (planuje kolem prekazek), blizko zase primo
                    double[] mp = modPose;
                    if (followNav && meas != null && mp != null && modLocalized) {
                        double dd = Math.hypot(meas[0], meas[1]);
                        if (dd > 2.5) {
                            double hh = Math.toRadians(mp[2]), ss = Math.sin(hh), cc = Math.cos(hh);
                            final double gx = mp[0] + meas[0] * ss - meas[1] * cc, gy = mp[1] + meas[0] * cc + meas[1] * ss;
                            long nowT = SystemClock.uptimeMillis();
                            if (Double.isNaN(navGx) || Math.hypot(gx - navGx, gy - navGy) > 0.4 && nowT - navGoAt > 1500) {
                                navGx = gx; navGy = gy; navGoAt = nowT; modNavGoing = true;
                                final Map<String, String> q = new HashMap<String, String>(); q.put("goto", String.format(Locale.US, "%.2f,%.2f", gx, gy));
                                h.post(new Runnable() { public void run() { api.postTo(urls[0], "/api/nav", q); } });
                            }
                        } else if (modNavGoing && dd < 2.0) { navGx = Double.NaN; h.post(new Runnable() { public void run() { navStop(); } }); }
                    }
                }
                if (go.active && !hdgUnavailable) {                  // jizda na bod: lidar uhne od prekazky
                    int ln = lidarPts();
                    if (ln > 0 && go.pow > 0) { double want = avoidGo.choose(goErr, Double.isNaN(go.dist) ? 2 : go.dist, lF, lR, ln); if (avoidGo.blocked) goPow = 0; else goErr = want; }
                }
                if (fuseSend && urls.length > 0 && vision.odo) voStep();
                final Bitmap old = shown;
                shown = bm; shownW = im.w; shownH = im.h;
                h.post(redraw);
                if (old != null && old != bm) h.post(new Runnable() { public void run() { if (shown != old) old.recycle(); } });   // uvolnit az na vlakne UI (onDraw ho uz nekresli)
            } catch (Throwable t) {
                srcErr = "Chyba zpracování: " + t.getClass().getSimpleName();
            }
        }
    }

    private final Runnable redraw = new Runnable() { public void run() { view.invalidate(); map.invalidate(); updateStatus(); } };

    /** Obliceje z Androidu (android.media.FaceDetector potrebuje RGB_565 a sudou sirku). */
    private List<Detect.Obj> faces(Bitmap bm, float scale) {
        List<Detect.Obj> out = new ArrayList<Detect.Obj>();
        try {
            int w = bm.getWidth() & ~1, hh = bm.getHeight();
            Bitmap b565 = bm.copy(Bitmap.Config.RGB_565, false);
            if (b565.getWidth() != w) { Bitmap t = Bitmap.createBitmap(b565, 0, 0, w, hh); b565.recycle(); b565 = t; }
            FaceDetector fd = new FaceDetector(w, hh, 4);
            FaceDetector.Face[] fs = new FaceDetector.Face[4];
            int n = fd.findFaces(b565, fs);
            for (int i = 0; i < n; i++) {
                if (fs[i] == null || fs[i].confidence() < 0.3f) continue;
                PointF m = new PointF(); fs[i].getMidPoint(m); float e = fs[i].eyesDistance();
                Detect.Obj o = new Detect.Obj(); o.kind = "face"; o.label = "Obličej"; o.color = 0xFFEC407A; o.score = fs[i].confidence();
                o.x0 = (m.x - e * 1.2f) * scale; o.x1 = (m.x + e * 1.2f) * scale; o.y0 = (m.y - e) * scale; o.y1 = (m.y + e * 1.8f) * scale;
                out.add(o);
            }
            b565.recycle();
        } catch (Throwable ignored) { }
        return out;
    }

    // ------------------------------------------------------------ modul: SLAM poloha, trasa, IMU

    private final Runnable poll = new Runnable() { public void run() {
        h.postDelayed(this, 400);
        if (urls.length == 0 || modBusy) return;
        modBusy = true;
        final String url = urls[0];
        api.getFrom(url, "/api/status", 1200, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            modBusy = false;
            if (o == null) return;
            JSONObject ch = o.optJSONObject("chassis"), im = o.optJSONObject("imu");
            if (phoneImuActive()) return;                       // kurz z IMU tohoto telefonu (jeho kamera je zdrojem)
            if (ch != null && ch.has("hdg") && ch.optLong("ageMs", 9999) < 2000) imuHdg = ch.optDouble("hdg");
            else if (im != null && im.has("heading")) imuHdg = im.optDouble("heading");
        } });
        if (!navBusy && vision.vs.cam.pitchDeg >= 60) {                 // kamera dolu (dron): meritko z dalkomeru MTF-01P, ne z rucne zadane vysky
            navBusy = true;
            api.getFrom(url, "/api/navsens", 1000, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                navBusy = false;
                double hgt = -1;
                JSONArray a = o == null ? null : o.optJSONArray("nav");
                for (int i = 0; a != null && i < a.length(); i++) {
                    JSONObject q = a.optJSONObject(i);
                    if (q != null && q.optLong("age", 99999) < 1000 && q.optInt("rf", -1) > 5) hgt = q.optInt("rf") / 100.0;
                }
                liveHeight = hgt;
            } });
        }
        if (showGps) pollGps(url);
        if (slamBusy) return;
        slamBusy = true;
        api.getFrom(url, "/api/slam", 1500, new RemoteApi.Result() { public void done(JSONObject o, String err) {     // lidarovy SLAM modulu: poloha + navigace
            slamBusy = false;
            if (o == null) return;
            JSONObject pose = o.optJSONObject("pose");
            modPose = pose != null && o.optBoolean("running", false) ? new double[] { pose.optDouble("x"), pose.optDouble("y"), pose.optDouble("th") } : null;
            modLocalized = o.optBoolean("localized", true) && o.optInt("lost", 0) < 5;
            JSONObject nav = o.optJSONObject("nav");
            if (nav != null) {
                parseNav(nav);
                navState = nav.optString("state", "");
                if (modNavGoing && "idle".equals(nav.optString("mode", ""))) modNavGoing = false;
            }
        } });
    } };

    /** Fuze: prirustky pohybu z odometrie kamery v souradnicich robota -> modul (5x za s). Pri ztrate / zarovnani se zaklad nastavi znovu. */
    private void voStep() {
        double e, n, hh; boolean ok;
        synchronized (vision) { e = vision.vs.e; n = vision.vs.n; hh = vision.vs.hdg; ok = vision.vs.frames > 2 && vision.vs.lostFrames == 0 && vision.vs.lastInliers >= 12; }
        if (!ok || voReset || Double.isNaN(voLE)) { voLE = e; voLN = n; voLH = hh; voReset = false; voAF = voAR = voATh = 0; return; }
        double h0 = Math.toRadians(voLH), dE = e - voLE, dN = n - voLN;
        voAF += dE * Math.sin(h0) + dN * Math.cos(h0); voAR += dE * Math.cos(h0) - dN * Math.sin(h0); voATh += VSlam.wrap180(hh - voLH);
        voLE = e; voLN = n; voLH = hh;
        long now = SystemClock.uptimeMillis();
        if (now - voSentAt < 200) return;
        voSentAt = now;
        Map<String, String> q = new HashMap<String, String>();
        q.put("voF", String.format(Locale.US, "%.4f", voAF)); q.put("voR", String.format(Locale.US, "%.4f", voAR)); q.put("voTh", String.format(Locale.US, "%.2f", voATh));
        q.put("voQ", String.valueOf(vision.vs.lastInliers));
        voAF = voAR = voATh = 0;
        api.postTo(urls[0], "/api/slam", q);
    }

    /** Body lidaru do obrazu (5x za s, jen kdyz je vrstva zapnuta). */
    private final Runnable lidarPoll = new Runnable() { public void run() {
        h.postDelayed(this, 200);
        if (!(showLidar || follow.active() || go.active) || urls.length == 0 || lidarBusy) return;
        lidarBusy = true;
        api.getFrom(urls[0], "/api/lidar", 900, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            lidarBusy = false;
            JSONArray r = o == null ? null : o.optJSONArray("r");
            if (r == null || r.length() < 360) return;
            int[] m = new int[360];
            for (int i = 0; i < 360; i++) m[i] = r.optInt(i, 0);
            lidarMm = m; lidarAt = SystemClock.uptimeMillis();
            if (maxMode || !vision.odo) view.invalidate();
        } });
    } };

    /** GPS: poloha robota (RTK uzel na robotu, jinak GPS telefonu modulu), uzly GNSS a body trasy. */
    private void pollGps(String url) {
        long now = SystemClock.uptimeMillis();
        if (!gpsBusy && now - gpsT > 1000) {
            gpsBusy = true; gpsT = now;
            api.getFrom(url, "/api/gnss", 1200, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                gpsBusy = false;
                JSONObject g = o == null ? null : o.optJSONObject("gps");
                if (g == null || !g.has("lat")) return;
                if (!robotGeoSrc.startsWith("RTK") || SystemClock.uptimeMillis() - nodesT > 5000) {
                    robotGeo = new double[] { g.optDouble("lat"), g.optDouble("lon"), g.optDouble("altMsl", g.optDouble("alt", Double.NaN)), g.optDouble("acc", 99) };
                    robotGeoSrc = "GPS modulu ±" + Math.round(g.optDouble("acc", 99)) + " m";
                }
                gpsBearing = g.has("bearing") && g.optDouble("kmh", 0) > 1.5 ? g.optDouble("bearing") : null;
            } });
        }
        if (!nodesBusy && now - nodesT > 2000) {
            nodesBusy = true;
            api.getFrom(url, "/api/gnss/nodes", 1500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                nodesBusy = false;
                JSONArray rx = o == null ? null : o.optJSONArray("rx");
                if (rx == null) return;
                nodesT = SystemClock.uptimeMillis();
                List<GeoAr.Pt> l = new ArrayList<GeoAr.Pt>();
                for (int i = 0; i < rx.length(); i++) {
                    JSONObject e = rx.optJSONObject(i); JSONObject t = e == null ? null : e.optJSONObject("tlm");
                    if (t == null || !t.has("lat") || !e.optBoolean("fresh")) continue;
                    String dev = e.optString("dev", e.optString("node", "uzel")); int q = t.optInt("q", 0);
                    String dl = dev.toLowerCase(Locale.US);
                    if ((dl.contains("lidar") || dl.contains("bridge") || dl.contains("robot") || dl.contains("chassis")) && (q == 4 || q == 5)) {
                        robotGeo = new double[] { t.optDouble("lat"), t.optDouble("lon"), t.optDouble("alt", Double.NaN), q == 4 ? 0.03 : 0.3 };
                        robotGeoSrc = (q == 4 ? "RTK FIX" : "RTK FLOAT") + " (" + dev + ")";
                        continue;                                  // uzel na robotu = poloha robota, ne bod
                    }
                    String lab = (dl.contains("base") ? "Základna RTK" : dl.contains("drone") || dl.contains("dron") ? "Dron" : dev) + (q == 4 ? " · FIX" : q == 5 ? " · FLOAT" : "");
                    l.add(new GeoAr.Pt(lab, t.optDouble("lat"), t.optDouble("lon"), t.optDouble("alt", Double.NaN), 0xFF26C6DA, 1));
                }
                nodePts = l;
            } });
        }
        if (!routeBusy && now - routeT > 15000) {
            routeBusy = true; routeT = now;
            api.getFrom(url, "/api/route", 2000, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                routeBusy = false;
                JSONObject r = o == null ? null : o.optJSONObject("route");
                JSONArray w = r == null ? null : r.optJSONArray("wps");
                List<GeoAr.Pt> l = new ArrayList<GeoAr.Pt>();
                for (int i = 0; w != null && i < w.length(); i++) {
                    JSONObject p = w.optJSONObject(i); if (p == null) continue;
                    String nm = p.optString("name", ""); 
                    l.add(new GeoAr.Pt((i + 1) + (nm.length() > 0 ? " " + nm : ""), p.optDouble("lat"), p.optDouble("lon"), Double.NaN, 0xFFFFB74D, 0));
                }
                routePts = l;
            } });
        }
    }

    private void parseNav(JSONObject nav) {
        List<double[]> r = new ArrayList<double[]>(), p = new ArrayList<double[]>();
        JSONObject ro = nav.optJSONObject("route");
        JSONArray rp = ro != null ? ro.optJSONArray("pts") : null;
        for (int i = 0; rp != null && i < rp.length(); i++) { JSONArray q = rp.optJSONArray(i); if (q != null) r.add(new double[] { q.optDouble(0), q.optDouble(1) }); }
        JSONArray pa = nav.optJSONArray("path");
        for (int i = 0; pa != null && i < pa.length(); i++) { JSONArray q = pa.optJSONArray(i); if (q != null) p.add(new double[] { q.optDouble(0), q.optDouble(1) }); }
        JSONArray g = nav.optJSONArray("goal");
        modRoute = r; modPath = p; modGoal = g != null ? new double[] { g.optDouble(0), g.optDouble(1) } : null;
    }

    /** Poloha pro AR trasy modulu: poloha lidaroveho SLAM modulu (trasy jsou v jeho souradnicich), jinak vlastni odometrie. */
    private double[] arPose() { double[] m = modPose; return m != null ? m : new double[] { vision.vs.e, vision.vs.n, vision.vs.hdg }; }

    private void updateStatus() {
        String s = srcErr.length() > 0 ? srcErr + " · " : "";
        s += vision.status();
        if (model3d) s += " · " + model.summary();
        if (m3.on) s += " · " + m3.status;
        if (phoneImuActive()) s += String.format(Locale.US, " · IMU telefonu: kurz %03.0f°, sklon %.0f°, náklon %.0f°", phoneImu.hdg, phoneImu.pitchDown, phoneImu.roll);
        else if (phoneImuOn && isLocalSrc()) s += " · IMU telefonu: čekám na data";
        if (modPose != null) s += String.format(Locale.US, " · SLAM modulu %.2f, %.2f m, %03.0f°", modPose[0], modPose[1], modPose[2]);
        if (liveHeight > 0 && vision.vs.cam.pitchDeg >= 60) s += String.format(Locale.US, " · výška z MTF-01P %.2f m", liveHeight);
        status.setText(s);
        // zarovnat vizualni mapu se SLAM modulu, jakmile modul hlasi polohu (spolecne souradnice pro trasy, cile a mapu; trasa neskoci)
        if (modPose != null) {
            double[] mp = modPose; long now = SystemClock.uptimeMillis();
            boolean far;
            synchronized (vision) { far = Math.hypot(vision.vs.e - mp[0], vision.vs.n - mp[1]) > 0.25 || Math.abs(VSlam.wrap180(vision.vs.hdg - mp[2])) > 5; }
            if (!aligned || (fuseSend && modLocalized && far && now - alignAt > 5000)) {      // lidarovy SLAM drzi vizualni mapu (neujede)
                synchronized (vision) { vision.vs.align(mp[0], mp[1], mp[2]); }
                aligned = true; alignAt = now; voReset = true;
            }
        }
    }

    // ------------------------------------------------------------ export

    private File dir(String sub) {
        File f = new File(Environment.getExternalStorageDirectory(), "MAROS/vision/" + sub);
        f.mkdirs();
        return f;
    }

    private static void write(File f, String s) throws Exception { FileOutputStream o = new FileOutputStream(f); o.write(s.getBytes("UTF-8")); o.close(); }

    private void export() {
        final String ts = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        final String ply, csv, obj, sum;
        synchronized (vision) {
            ply = vision.vs.ply(); csv = vision.vs.trajectoryCsv(); obj = vision.objectsCsv();
            CamModel c = vision.vs.cam;
            sum = String.format(Locale.US, "{\"zdroj\":\"%s\",\"kamera\":{\"hfov\":%.1f,\"vyska\":%.3f,\"sklon\":%.1f,\"natoceni\":%.1f},\"ujeto_m\":%.2f,\"klicoveSnimky\":%d,\"smycky\":%d,\"body3d\":%d,\"poloha\":[%.3f,%.3f,%.1f]}",
                    sourceUrl().replace("\"", ""), c.hfovDeg, c.heightM, c.pitchDeg, c.yawDeg, vision.vs.dist, vision.vs.kfs.size(), vision.vs.loops, vision.vs.pts.size(), vision.vs.e, vision.vs.n, vision.vs.hdg);
        }
        new Thread(new Runnable() { public void run() {
            try {
                File d0 = dir(ts);
                write(new File(d0, "sken.ply"), ply); write(new File(d0, "trajektorie.csv"), csv); write(new File(d0, "objekty.csv"), obj); write(new File(d0, "souhrn.json"), sum);
                String mdl = "";
                if (model.frames > 0) {                                // 3D model z obrazu: síť Surface Nets (GLB pro prohlížeče / VoxelMap / MAROS, PLY pro MeshLab)
                    Tsdf.Mesh me = model.mesh();
                    if (me.triangles() > 0) {
                        FileOutputStream fo = new FileOutputStream(new File(d0, "model.glb")); fo.write(Tsdf.glb(me)); fo.close();
                        fo = new FileOutputStream(new File(d0, "model.ply")); fo.write(Tsdf.ply(me)); fo.close();
                        mdl = String.format(Locale.US, ", model.glb + model.ply = 3D model (%d trojúhelníků)", me.triangles());
                    } else mdl = ", 3D model zatím prázdný (málo hloubky – víc pohybu a textury)";
                }
                if (m3.on) try {                                   // MASt3R-SLAM: celé mračno ze serveru + síť z klíčových snímků
                    write3(new File(d0, "mast3r.ply"), m3.ply());
                    Tsdf.Mesh mm = m3.mesh();
                    if (mm != null && mm.triangles() > 0) { write3(new File(d0, "mast3r.glb"), Tsdf.glb(mm)); mdl += String.format(Locale.US, ", mast3r.ply + mast3r.glb (MASt3R-SLAM, %d trojúhelníků)", mm.triangles()); }
                    else mdl += ", mast3r.ply (MASt3R-SLAM, zatím nezarovnáno – síť až po zarovnání)";
                } catch (Exception ex) { mdl += ", MASt3R-SLAM server neodpověděl (" + ex.getMessage() + ")"; }
                final String p = d0.getAbsolutePath(), m2 = mdl;
                h.post(new Runnable() { public void run() { toast("Uloženo: " + p + " (sken.ply = mračno bodů, trajektorie.csv, objekty.csv" + m2 + ")"); } });
            } catch (final Exception e) { h.post(new Runnable() { public void run() { toast("Uložení selhalo: " + e.getMessage()); } }); }
        } }).start();
    }

    /** Znacky MAROS k tisku (PNG 600 x 700 px, bila okraj a cislo); tisknout tak, aby cerny ctverec mel velikost z Kamera… */
    private void markerSheets() {
        new Thread(new Runnable() { public void run() {
            try {
                File d0 = dir("znacky");
                for (int id = 0; id < Detect.CODES.length; id++) {
                    boolean[][] b = Detect.bits(id);
                    Bitmap bm = Bitmap.createBitmap(600, 700, Bitmap.Config.ARGB_8888);
                    Canvas c = new Canvas(bm); c.drawColor(Color.WHITE);
                    Paint p = new Paint(); p.setColor(Color.BLACK);
                    for (int r = 0; r < 6; r++) for (int k = 0; k < 6; k++) if (!b[r][k]) c.drawRect(60 + k * 80, 60 + r * 80, 60 + (k + 1) * 80, 60 + (r + 1) * 80, p);
                    p.setTextSize(40); p.setAntiAlias(true);
                    c.drawText("MAROS značka " + id, 60, 600, p);
                    FileOutputStream o = new FileOutputStream(new File(d0, String.format(Locale.US, "znacka_%02d.png", id)));
                    bm.compress(Bitmap.CompressFormat.PNG, 100, o); o.close(); bm.recycle();
                }
                final String p = d0.getAbsolutePath();
                h.post(new Runnable() { public void run() { toast("Značky 0–" + (Detect.CODES.length - 1) + " uloženy v " + p + ". Vytiskni je tak, aby černý čtverec měl stranu " + String.format(Locale.US, "%.0f cm", vision.markerSizeM * 100) + "."); } });
            } catch (final Exception e) { h.post(new Runnable() { public void run() { toast("Uložení značek selhalo: " + e.getMessage()); } }); }
        } }).start();
    }

    // ------------------------------------------------------------ obraz s prekrytim

    final class VView extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), t = new Paint(Paint.ANTI_ALIAS_FLAG);
        float sc = 1, ox, oy;
        VView(Context c) { super(c); }

        PointF toImg(float x, float y) { return new PointF((x - ox) / sc, (y - oy) / sc); }
        /** Záměrné kříže IR / jasných bodů (x, y 0..1 v obraze). */
        void crosses(Canvas c, cz.maros.phonemodule.vision.IrSpots.Spot[] sp, int iw, int ih, int col, String tag) {
            if (sp == null) return;
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(col);
            for (int i = 0; i < sp.length; i++) {
                float x = ox + sp[i].x * iw * sc, y = oy + sp[i].y * ih * sc, r = 11 * d;
                c.drawLine(x - r * 1.6f, y, x - r * 0.45f, y, p); c.drawLine(x + r * 0.45f, y, x + r * 1.6f, y, p);
                c.drawLine(x, y - r * 1.6f, x, y - r * 0.45f, p); c.drawLine(x, y + r * 0.45f, x, y + r * 1.6f, p);
                c.drawCircle(x, y, r, p);
                p.setStyle(Paint.Style.FILL); p.setTextSize(11 * d);
                c.drawText(tag + (i + 1) + String.format(Locale.US, " %.1f %.1f %%", sp[i].x * 100, sp[i].y * 100), x + r * 1.2f, y - r * 1.2f, p);
                p.setStyle(Paint.Style.STROKE);
            }
        }

        void line(Canvas c, double[] a, double[] b) { c.drawLine(ox + (float) a[0] * sc, oy + (float) a[1] * sc, ox + (float) b[0] * sc, oy + (float) b[1] * sc, p); }

        /** Lomena cara po zemi (svetove souradnice) promitnuta do obrazu; useky se vzorkuji po 10 cm, za kamerou se prerusi. */
        private float[] mv = new float[0]; private int[] mc = new int[0]; private short[] mi = new short[0];
        /** Síť 3D modelu promítnutá do obrazu: trojúhelníky poloprůhledně, barva z kamery stínovaná podle úhlu k pohledu. */
        void drawMesh(Canvas c, Tsdf.Mesh m, CamModel cam, double[] me, float iw, float ih) {
            int nv = Math.min(m.nv, 32000);
            if (mv.length < nv * 2) { mv = new float[nv * 2]; mc = new int[nv]; }
            boolean[] ok = new boolean[nv];
            double ce = me[0], cn = me[1], cu = cam.heightM;
            for (int i = 0; i < nv; i++) {
                double E = m.pos[3 * i], N = m.pos[3 * i + 1], U = m.pos[3 * i + 2];
                double[] q = cam.projectWorld(E, N, U, me[0], me[1], me[2]);
                if (q == null || q[0] < -iw * 0.2 || q[1] < -ih * 0.2 || q[0] > iw * 1.2 || q[1] > ih * 1.2) continue;
                ok[i] = true; mv[2 * i] = ox + (float) q[0] * sc; mv[2 * i + 1] = oy + (float) q[1] * sc;
                double vx = E - ce, vy = N - cn, vz = U - cu, l = Math.sqrt(vx * vx + vy * vy + vz * vz) + 1e-6;
                double sh = 0.35 + 0.65 * Math.abs((m.nrm[3 * i] * vx + m.nrm[3 * i + 1] * vy + m.nrm[3 * i + 2] * vz) / l);
                int r = (int) ((m.col[4 * i] & 255) * sh), g = (int) ((m.col[4 * i + 1] & 255) * sh), b = (int) ((m.col[4 * i + 2] & 255) * sh);   // barva RGBA = 4 bajty
                mc[i] = 0xB4000000 | (r << 16) | (g << 8) | b;
            }
            if (mi.length < m.ni) mi = new short[m.ni];
            int k = 0;
            for (int t3 = 0; t3 + 2 < m.ni; t3 += 3) {
                int a0 = m.idx[t3], a1 = m.idx[t3 + 1], a2 = m.idx[t3 + 2];
                if (a0 >= nv || a1 >= nv || a2 >= nv || !ok[a0] || !ok[a1] || !ok[a2]) continue;
                mi[k++] = (short) a0; mi[k++] = (short) a1; mi[k++] = (short) a2;
            }
            if (k == 0) return;
            Paint pp = new Paint(); pp.setAntiAlias(false);
            c.drawVertices(Canvas.VertexMode.TRIANGLES, nv * 2, mv, 0, null, 0, mc, 0, mi, 0, k, pp);
        }

        void groundPath(Canvas c, CamModel cam, List<double[]> pts, double[] pose, int col, float wDp) {
            p.setColor(col); p.setStrokeWidth(wDp * d); p.setStyle(Paint.Style.STROKE);
            double[] prev = null;
            for (int i = 0; i + 1 < pts.size(); i++) {
                double[] a = pts.get(i), b = pts.get(i + 1); double L = Math.hypot(b[0] - a[0], b[1] - a[1]); int n = Math.max(1, (int) (L / 0.1));
                for (int k = 0; k <= n; k++) {
                    double f = (double) k / n, ex = a[0] + (b[0] - a[0]) * f, ny = a[1] + (b[1] - a[1]) * f;
                    double dd = Math.hypot(ex - pose[0], ny - pose[1]);
                    double[] q = dd < 25 ? cam.projectWorld(ex, ny, 0, pose[0], pose[1], pose[2]) : null;
                    if (q != null && prev != null && Math.abs(q[0] - prev[0]) < cam.w && Math.abs(q[1] - prev[1]) < cam.h) line(c, prev, q);
                    prev = q;
                }
            }
        }

        void marker(Canvas c, CamModel cam, double e, double n, double[] pose, int col, String lab) {
            double[] q = cam.projectWorld(e, n, 0, pose[0], pose[1], pose[2]);
            if (q == null) return;
            float x = ox + (float) q[0] * sc, y = oy + (float) q[1] * sc;
            p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawCircle(x, y, 7 * d, p);
            if (lab != null) { t.setColor(col); t.setTextSize(12 * d); t.setShadowLayer(3 * d, 0, 0, Color.BLACK); c.drawText(lab, x + 9 * d, y - 6 * d, t); }
        }

        @Override
        protected void onDraw(Canvas c) {
            c.drawColor(Color.BLACK);
            Bitmap bm = shown; int iw = shownW, ih = shownH;
            if (bm == null || bm.isRecycled() || iw == 0) {
                t.setColor(0xFF90A4AE); t.setTextSize(15 * d);
                c.drawText(srcErr.length() > 0 ? srcErr : "Čekám na obraz… (" + sourceUrl() + ")", 16 * d, 40 * d, t);
                return;
            }
            float W = getWidth(), H = getHeight();
            sc = Math.min(W / iw, H / ih); ox = (W - iw * sc) / 2; oy = (H - ih * sc) / 2;
            c.drawBitmap(bm, null, new RectF(ox, oy, ox + iw * sc, oy + ih * sc), null);
            CamModel cam; List<Features.Kp> kps; boolean[] inl; int[] mp; List<Features.Kp> prev; List<Detect.Obj> objs; double[] me; List<double[]> mine = new ArrayList<double[]>();
            synchronized (vision) {
                cam = new CamModel(); CamModel src = vision.vs.cam;
                cam.hfovDeg = src.hfovDeg; cam.heightM = src.heightM; cam.pitchDeg = src.pitchDeg; cam.yawDeg = src.yawDeg; cam.rollDeg = src.rollDeg; cam.set(src.w, src.h);
                kps = vision.kps; inl = vision.vs.inlier; mp = vision.vs.matchPrev; prev = vision.vs.prev; objs = vision.objs;
                me = new double[] { vision.vs.e, vision.vs.n, vision.vs.hdg };
                List<VSlam.Pose> pth = vision.vs.path;
                for (int i = Math.max(0, pth.size() - 400); i < pth.size(); i += 3) mine.add(new double[] { pth.get(i).e, pth.get(i).n });
            }
            Tsdf.Mesh lm = model3d && meshView ? model.live : null;
            if (lm != null && lm.ni > 0) drawMesh(c, lm, cam, me, iw, ih);       // 3D model: síť přes obraz (jako VoxelMap)
            for (int src3 = 0; src3 < 2; src3++) if (src3 == 0 ? model3d && (lm == null || lm.ni == 0) : m3.on && m3.aligned) {   // body povrchu promítnuté do obrazu
                float[] pv = src3 == 0 ? model.preview : m3.pts; Paint mp3 = t; int st = Math.max(1, pv.length / 4 / 3000);
                for (int i = 0; i + 3 < pv.length; i += 4 * st) {
                    double[] q = cam.projectWorld(pv[i], pv[i + 1], pv[i + 2], me[0], me[1], me[2]);
                    if (q == null || q[0] < 0 || q[1] < 0 || q[0] >= iw || q[1] >= ih) continue;
                    mp3.setColor(0xB0000000 | Float.floatToRawIntBits(pv[i + 3]));
                    c.drawRect(ox + (float) q[0] * sc - 1.4f * d, oy + (float) q[1] * sc - 1.4f * d, ox + (float) q[0] * sc + 1.4f * d, oy + (float) q[1] * sc + 1.4f * d, mp3);
                }
            }
            // horizont
            float hv = oy + (float) cam.horizonV() * sc;
            if (hv > oy && hv < oy + ih * sc) { p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0x6690CAF9); c.drawLine(ox, hv, ox + iw * sc, hv, p); }
            // trasy v obraze: navigace modulu (trasa modre, cesta zelene, cil), vlastni ujeta trasa (zlute)
            double[] ap = arPose();
            if (!modRoute.isEmpty()) groundPath(c, cam, modRoute, ap, 0xCC42A5F5, 4);
            if (!modPath.isEmpty()) { List<double[]> pp = new ArrayList<double[]>(); pp.add(new double[] { ap[0], ap[1] }); pp.addAll(modPath); groundPath(c, cam, pp, ap, 0xDD66BB6A, 5); }
            if (modGoal != null) marker(c, cam, modGoal[0], modGoal[1], ap, 0xFF66BB6A, "cíl");
            if (mine.size() > 1) groundPath(c, cam, mine, me, 0xAAFFEE58, 2.5f);
            for (int i = 0; i < modRoute.size(); i++) marker(c, cam, modRoute.get(i)[0], modRoute.get(i)[1], ap, 0xFF42A5F5, String.valueOf(i + 1));
            if (showLidar) drawLidar(c, cam);
            if (showGps) drawGps(c, cam);
            if (showIrCam) crosses(c, irOfSource(), iw, ih, 0xFF00E5FF, "IR");          // z kamery (azurově)
            if (showIrPhone) crosses(c, irPhone, iw, ih, 0xFFFF40FF, "T");               // hledá telefon (fialově)
            // cil vlastni jizdy na bod
            if (go.active) { marker(c, cam, go.te, go.tn, me, 0xFFFF4081, String.format(Locale.US, "cíl %.1f m", go.dist)); }
            // body obrazu a jejich pohyb
            if (vision.showFeatures && kps != null) {
                p.setStyle(Paint.Style.FILL);
                for (int i = 0; i < kps.size(); i++) {
                    Features.Kp k = kps.get(i);
                    boolean in = inl != null && i < inl.length && inl[i];
                    boolean tr = mp != null && i < mp.length && mp[i] >= 0;
                    p.setColor(in ? 0xFF66BB6A : tr ? 0xFFFFEE58 : 0x99B0BEC5);
                    float x = ox + k.x * sc, y = oy + k.y * sc;
                    c.drawCircle(x, y, (in ? 2.4f : 1.8f) * d, p);
                    if (tr && prev != null && mp[i] < prev.size()) {
                        Features.Kp q = prev.get(mp[i]);
                        p.setStrokeWidth(1.2f * d); c.drawLine(x, y, ox + q.x * sc, oy + q.y * sc, p);
                    }
                }
            }
            // objekty
            t.setTextSize(12.5f * d); t.setShadowLayer(3 * d, 0, 0, Color.BLACK); t.setTypeface(Typeface.DEFAULT_BOLD);
            for (Detect.Obj o : objs) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2.2f * d); p.setColor(o.color);
                if (o.corners != null) {
                    Path pa = new Path();
                    for (int i = 0; i < 4; i++) { float x = ox + o.corners[2 * i] * sc, y = oy + o.corners[2 * i + 1] * sc; if (i == 0) pa.moveTo(x, y); else pa.lineTo(x, y); }
                    pa.close(); c.drawPath(pa, p);
                    p.setStyle(Paint.Style.FILL); c.drawCircle(ox + o.corners[0] * sc, oy + o.corners[1] * sc, 3.5f * d, p);
                } else c.drawRect(ox + o.x0 * sc, oy + o.y0 * sc, ox + o.x1 * sc, oy + o.y1 * sc, p);
                t.setColor(o.color);
                c.drawText(o.text() + (o.kind.equals("marker") ? "" : " #" + o.id), ox + o.x0 * sc, oy + o.y0 * sc - 4 * d, t);
            }
            // stav rizeni (v rezimu Max neni stavovy radek)
            String st = follow.active() || follow.state == Follow.LOST && SystemClock.uptimeMillis() - goCmdAt < 4000 ? "sledování: " + follow.msg + (Double.isNaN(follow.dist) ? "" : String.format(Locale.US, " · %.1f m", follow.dist)) + (modNavGoing ? " · přes SLAM modulu" : "")
                    : go.active || go.state.length() > 0 && SystemClock.uptimeMillis() - goCmdAt < 4000 ? go.state : modNavGoing ? "navigace modulu: " + navState : "";
            if (maxMode) {
                String s2 = vision.status();
                if (st.length() > 0) s2 = st + " · " + s2;
                t.setTextSize(12 * d); t.setColor(0xFFE0F2F1); t.setShadowLayer(3 * d, 0, 0, Color.BLACK); t.setTypeface(Typeface.DEFAULT);
                c.drawText(s2, 96 * d, 18 * d, t);
                if (tapMode == 2) c.drawText("klepni na zem = jeď sem · podrž = sleduj", 96 * d, 36 * d, t);
            } else if (st.length() > 0) {
                t.setTextSize(13 * d); t.setColor(0xFFFF80AB); t.setShadowLayer(3 * d, 0, 0, Color.BLACK); c.drawText(st, 8 * d, H - 10 * d, t);
            }
            t.setShadowLayer(0, 0, 0, 0);
        }

        /** Body posledniho skenu lidaru promitnute do obrazu: barva podle vzdalenosti, blizke prekazky se svislou carou k zemi. */
        void drawLidar(Canvas c, CamModel cam) {
            int[] m = lidarMm;
            if (m == null || SystemClock.uptimeMillis() - lidarAt > 2000) return;
            p.setStyle(Paint.Style.FILL);
            double Dl = cam.heightM - lidarH;
            float minX = ox, maxX = ox + cam.w * sc, minY = oy, maxY = oy + cam.h * sc;
            for (int i = 0; i < 360; i++) {
                int mm = m[i]; if (mm <= 0) continue;
                double r = mm / 1000.0, a = Math.toRadians(i), F = r * Math.cos(a) - camFwd, R = r * Math.sin(a);
                double[] q = cam.projectBody(F, R, Dl);
                if (q == null) continue;
                float x = ox + (float) q[0] * sc, y = oy + (float) q[1] * sc;
                if (x < minX || x > maxX || y < minY || y > maxY) continue;
                int col = r < 0.5 ? 0xFFFF1744 : r < 1.0 ? 0xFFFF9100 : r < 2.0 ? 0xFFFFEA00 : r < 4.0 ? 0xFF76FF03 : 0xFF00B0FF;
                p.setColor(col);
                if (r < 1.5) {                                         // blizko: cara k zemi (prekazka je videt jako "plot")
                    double[] g = cam.projectBody(F, R, cam.heightM);
                    if (g != null) { p.setStrokeWidth(1.5f * d); p.setAlpha(140); c.drawLine(x, y, ox + (float) g[0] * sc, oy + (float) g[1] * sc, p); p.setAlpha(255); }
                }
                c.drawCircle(x, y, (r < 1 ? 3.2f : 2.4f) * d, p);
            }
            // nejblizsi prekazka vpredu (+-30 st)
            int best = 0; int bi = -1;
            for (int i = -30; i <= 30; i++) { int v = m[(i + 360) % 360]; if (v > 0 && (bi < 0 || v < best)) { best = v; bi = i; } }
            if (bi >= 0) { t.setTextSize(12 * d); t.setColor(best < 500 ? 0xFFFF1744 : 0xFFE0E0E0); t.setShadowLayer(3 * d, 0, 0, Color.BLACK);
                c.drawText(String.format(Locale.US, "lidar: vpředu %.2f m", best / 1000.0), maxX - 150 * d, maxY - 8 * d, t); }
        }

        /** GPS body: v zornem poli spendlik se jmenem a vzdalenosti, mimo nej sipka u okraje; trasa jako cara po zemi. */
        void drawGps(Canvas c, CamModel cam) {
            double[] rg = robotGeo; Double hd = absHeading();
            t.setTextSize(11.5f * d); t.setShadowLayer(3 * d, 0, 0, Color.BLACK); t.setTypeface(Typeface.DEFAULT_BOLD);
            if (rg == null) return;
            if (hd == null) { t.setColor(0xFFFFB74D); c.drawText("GPS body: chybí kurz robota (kompas)", ox + 8 * d, oy + cam.h * sc - 26 * d, t); return; }
            List<GeoAr.Pt> all = new ArrayList<GeoAr.Pt>(routePts); all.addAll(nodePts); all.addAll(myPts);
            // trasa po zemi (body v ENU vuci robotu)
            List<GeoAr.Pt> rp = routePts;
            if (rp.size() > 1) {
                List<double[]> en = new ArrayList<double[]>();
                for (GeoAr.Pt q : rp) en.add(GeoAr.enu(rg[0], rg[1], q.lat, q.lon));
                groundPath(c, cam, en, new double[] { 0, 0, hd }, 0xAAFFB74D, 3);
            }
            float W = cam.w * sc, Hh = cam.h * sc; int edgeL = 0, edgeR = 0;
            for (GeoAr.Pt q : all) {
                double[] pl = GeoAr.place(cam, rg[0], rg[1], rg[2], hd, q);
                String lab = q.name + " · " + GeoAr.distText(pl[2]);
                p.setColor(q.color); t.setColor(q.color);
                if (pl[4] == 1) {
                    float x = ox + (float) pl[0] * sc, y = oy + (float) pl[1] * sc, top = y - 30 * d;
                    p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); c.drawLine(x, y, x, top, p);
                    p.setStyle(Paint.Style.FILL); c.drawCircle(x, top, 5 * d, p); c.drawCircle(x, y, 2.5f * d, p);
                    c.drawText(lab, x + 7 * d, top + 4 * d, t);
                } else {                                                 // mimo zorne pole: sipka u okraje (vlevo / vpravo)
                    boolean right = pl[3] > 0;
                    int k = right ? edgeR++ : edgeL++;
                    float y = oy + Hh * 0.35f + k * 16 * d;
                    String arrow = right ? lab + String.format(Locale.US, " %+.0f° ▶", pl[3]) : String.format(Locale.US, "◀ %+.0f° ", pl[3]) + lab;
                    float tw = t.measureText(arrow);
                    c.drawText(arrow, right ? ox + W - tw - 6 * d : ox + 6 * d, y, t);
                }
            }
            t.setTypeface(Typeface.DEFAULT); t.setColor(0xFF80CBC4);
            c.drawText(String.format(Locale.US, "GPS: %s · kurz %03.0f°%s", robotGeoSrc, hd, imuHdg != null ? " (kompas)" : " (pohyb)"), ox + 8 * d, oy + Hh - 10 * d, t);
        }

        float dx0, dy0; long t0;

        @Override
        public boolean onTouchEvent(MotionEvent e) {
            if (e.getAction() == MotionEvent.ACTION_DOWN) { dx0 = e.getX(); dy0 = e.getY(); t0 = SystemClock.uptimeMillis(); return true; }
            if (e.getAction() != MotionEvent.ACTION_UP || Math.hypot(e.getX() - dx0, e.getY() - dy0) > 14 * d) return true;
            PointF q = toImg(e.getX(), e.getY());
            if (q.x < 0 || q.y < 0 || q.x >= shownW || q.y >= shownH) return true;
            int mode = SystemClock.uptimeMillis() - t0 > 600 ? 1 : tapMode;          // podrzeni = sledovat
            if (mode == 0) { vision.learnColor((int) q.x, (int) q.y); toast("Barva naučena – hledám ji v obraze (Algoritmy… ji vypnou)"); }
            else if (mode == 1) { vision.startTrack((int) q.x, (int) q.y); toast("Sleduji vybraný objekt"); }
            else if (mode == 3) gpsPointHere(q.x, q.y);
            else if (mode == 4) { startObjectFollow(q.x, q.y); tapMode = 2; }
            else goHere(q.x, q.y);
            return true;
        }
    }

    /**
     * Jet na bod na zemi pod klepnutim. S lidarovym SLAM modulu (bezi a zna polohu) jede navigace modulu (objede prekazky z mapy),
     * jinak vlastni vizualni jizda: odometrie kamery + sledovani klepnuteho mista (zpresnuje cil). Prvni jizda se potvrzuje.
     */
    private void goHere(final float u, final float v) {
        if (urls.length == 0) { toast("Není připojen modul – není komu poslat jízdu"); return; }
        double[] g; synchronized (vision) { g = vision.vs.cam.ground(u, v, 15); }
        if (g == null) { toast("Klepni na zem pod horizontem (do 15 m) – nad horizontem cíl na zemi určit nejde"); return; }
        final double F = g[0], L = g[1];
        final boolean nav = modPose != null && modLocalized;
        if (armed) { startGo(F, L, u, v, nav); return; }
        new AlertDialog.Builder(this).setTitle("Jízda na bod v obraze")
                .setMessage(String.format(Locale.US, "Cíl %.1f m před robotem, %.1f m %s.\n\n%s\n\nZastaví joystick, STOP nebo Zpět. Další klepnutí už se nepotvrzují.",
                        F, Math.abs(L), L >= 0 ? "vlevo" : "vpravo",
                        nav ? "Pojede navigace modulu podle lidarového SLAM (objede překážky z mapy)."
                            : "Lidarový SLAM modulu neběží – pojedu sám podle kamery (odometrie + sledování místa), max. 12 m, pomalu. Překážky nehlídám, dívej se."))
                .setPositiveButton("Jet", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) { armed = true; startGo(F, L, u, v, nav); } })
                .setNegativeButton("Zrušit", null).show();
    }

    private void startGo(double F, double L, float u, float v, boolean nav) {
        if (nav) {
            double[] mp = modPose;
            double hdg = Math.toRadians(mp[2]), s = Math.sin(hdg), co = Math.cos(hdg);
            double x = mp[0] + F * s - L * co, y = mp[1] + F * co + L * s;
            go.stop("");
            Map<String, String> q = new HashMap<String, String>();
            q.put("goto", String.format(Locale.US, "%.2f,%.2f", x, y));
            modNavGoing = true;
            api.post("/api/nav", q, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                JSONObject nv = o != null ? o.optJSONObject("nav") : null;
                if (err != null) { modNavGoing = false; toast("Navigace modulu: " + err); }
                else toast("Navigace modulu: " + (nv != null ? nv.optString("state") : "cíl odeslán"));
            } });
            return;
        }
        if (modNavGoing) navStop();
        synchronized (vision) {
            if (!vision.odo) { vision.odo = true; vision.vs.reset(); }        // jizda potrebuje odometrii
            vision.startTrack((int) u, (int) v);
            go.start(F, L, vision.vs.e, vision.vs.n, vision.vs.hdg, SystemClock.uptimeMillis());
        }
        goCmd = new float[] { 0, 0 }; goCmdAt = 0;
        toast(String.format(Locale.US, "Jedu na bod %.1f m (kamera)", Math.hypot(F, L)));
    }

    /** Ulozit GPS bod na zemi pod klepnutim (poloha robota z GPS/RTK + kurz z kompasu). */
    private void gpsPointHere(float u, float v) {
        double[] g; synchronized (vision) { g = vision.vs.cam.ground(u, v, 30); }
        final double[] rg = robotGeo; Double hd = absHeading();
        if (g == null) { toast("Klepni na zem pod horizontem"); return; }
        if (rg == null || hd == null) { toast(rg == null ? "Modul nehlásí polohu GPS" : "Chybí kurz robota (kompas podvozku nebo modulu)"); return; }
        double h0 = Math.toRadians(hd), s = Math.sin(h0), c = Math.cos(h0);
        double E = g[0] * s - g[1] * c, N = g[0] * c + g[1] * s;
        final double[] ll = GeoAr.offset(rg[0], rg[1], E, N);
        final EditText e = new EditText(this); e.setText("Bod " + (myPts.size() + 1));
        new AlertDialog.Builder(this).setTitle(String.format(Locale.US, "GPS bod %.7f, %.7f", ll[0], ll[1])).setView(cz.maros.phonemodule.compat.Look.pad(e))
                .setMessage(String.format(Locale.US, "%.1f m od robota · poloha robota: %s", Math.hypot(E, N), robotGeoSrc))
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                    List<GeoAr.Pt> l = new ArrayList<GeoAr.Pt>(myPts); l.add(new GeoAr.Pt(e.getText().toString().trim(), ll[0], ll[1], Double.NaN, 0xFFFF80AB, 2));
                    myPts = l; saveMyPts(); view.invalidate();
                } }).setNegativeButton("Zrušit", null).show();
    }

    // ------------------------------------------------------------ mapa prostoru (pohled shora)

    final class MapView extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), t = new Paint(Paint.ANTI_ALIAS_FLAG);
        float zoom = 40;                                   // px / m
        MapView(Context c) { super(c); }

        @Override
        protected void onDraw(Canvas c) {
            c.drawColor(0xFF0E151C);
            float W = getWidth(), H = getHeight(), cx = W / 2, cy = H / 2;
            double ce, cn; List<double[]> path = new ArrayList<double[]>(); List<float[]> p3 = new ArrayList<float[]>(); List<double[]> kf = new ArrayList<double[]>(); List<double[]> gnd = new ArrayList<double[]>();
            List<Detect.Obj> objs; double hdg;
            synchronized (vision) {
                VSlam v = vision.vs; ce = v.e; cn = v.n; hdg = v.hdg;
                for (int i = 0; i < v.path.size(); i += Math.max(1, v.path.size() / 1500)) path.add(new double[] { v.path.get(i).e, v.path.get(i).n });
                for (int i = 0; i < v.pts.size(); i += Math.max(1, v.pts.size() / 4000)) { VSlam.P3 q = v.pts.get(i); p3.add(new float[] { q.e, q.n, q.u, q.rgb }); }
                for (VSlam.Kf k : v.kfs) { kf.add(new double[] { k.e, k.n, k.hdg }); for (int i = 0; i < k.size(); i += 4) gnd.add(k.world(i)); }
                objs = vision.objs;
            }
            // mrizka 1 m
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF1E2A35);
            double gx0 = Math.floor(ce - W / 2 / zoom), gy0 = Math.floor(cn - H / 2 / zoom);
            for (double gx = gx0; gx < ce + W / 2 / zoom + 1; gx += 1) { float x = cx + (float) ((gx - ce) * zoom); c.drawLine(x, 0, x, H, p); }
            for (double gy = gy0; gy < cn + H / 2 / zoom + 1; gy += 1) { float y = cy - (float) ((gy - cn) * zoom); c.drawLine(0, y, W, y, p); }
            // body na zemi (sede), 3D body (barva podle vysky), prekazky
            p.setStyle(Paint.Style.FILL);
            p.setColor(0x5590A4AE);
            for (double[] g : gnd) c.drawRect(cx + (float) ((g[0] - ce) * zoom) - 1, cy - (float) ((g[1] - cn) * zoom) - 1, cx + (float) ((g[0] - ce) * zoom) + 1, cy - (float) ((g[1] - cn) * zoom) + 1, p);
            for (float[] q : p3) {
                float u = q[2]; int col = u < 0.1f ? 0xFF8D6E63 : u < 0.6f ? 0xFFFFCA28 : u < 1.4f ? 0xFFFF7043 : 0xFFAB47BC;
                p.setColor(col);
                c.drawCircle(cx + (float) ((q[0] - ce) * zoom), cy - (float) ((q[1] - cn) * zoom), 1.6f * d, p);
            }
            for (int src3 = 0; src3 < 2; src3++) if (src3 == 0 ? model3d : m3.on && m3.aligned) {   // 3D model / MASt3R-SLAM shora: povrchy do 2 m
                float[] pv = src3 == 0 ? model.preview : m3.pts;
                for (int i = 0; i + 3 < pv.length; i += 4) { if (pv[i + 2] > 2.0f) continue; p.setColor(0xFF000000 | Float.floatToRawIntBits(pv[i + 3]));
                    c.drawRect(cx + (float) ((pv[i] - ce) * zoom) - 1.2f * d, cy - (float) ((pv[i + 1] - cn) * zoom) - 1.2f * d, cx + (float) ((pv[i] - ce) * zoom) + 1.2f * d, cy - (float) ((pv[i + 1] - cn) * zoom) + 1.2f * d, p); }
            }
            // trajektorie a klicove snimky
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFFEE58);
            for (int i = 1; i < path.size(); i++) c.drawLine(cx + (float) ((path.get(i - 1)[0] - ce) * zoom), cy - (float) ((path.get(i - 1)[1] - cn) * zoom), cx + (float) ((path.get(i)[0] - ce) * zoom), cy - (float) ((path.get(i)[1] - cn) * zoom), p);
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF29B6F6);
            for (double[] k : kf) c.drawCircle(cx + (float) ((k[0] - ce) * zoom), cy - (float) ((k[1] - cn) * zoom), 2.2f * d, p);
            // trasa navigace modulu (v jeho souradnicich; po zarovnani na startu sedi s vizualni mapou)
            if (!modRoute.isEmpty()) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xAA42A5F5);
                List<double[]> r = modRoute;
                for (int i = 1; i < r.size(); i++) c.drawLine(cx + (float) ((r.get(i - 1)[0] - ce) * zoom), cy - (float) ((r.get(i - 1)[1] - cn) * zoom), cx + (float) ((r.get(i)[0] - ce) * zoom), cy - (float) ((r.get(i)[1] - cn) * zoom), p);
            }
            if (modPose != null) { p.setStyle(Paint.Style.STROKE); p.setColor(0xFF66BB6A); c.drawCircle(cx + (float) ((modPose[0] - ce) * zoom), cy - (float) ((modPose[1] - cn) * zoom), 7 * d, p); }
            // objekty
            t.setTextSize(11 * d);
            for (Detect.Obj o : objs) {
                if (Double.isNaN(o.e)) continue;
                float x = cx + (float) ((o.e - ce) * zoom), y = cy - (float) ((o.n - cn) * zoom);
                p.setStyle(Paint.Style.FILL); p.setColor(o.color); c.drawCircle(x, y, 4 * d, p);
                t.setColor(o.color); c.drawText(o.label, x + 6 * d, y - 4 * d, t);
            }
            // robot
            Path tri = new Path(); double hh = Math.toRadians(hdg); float s = (float) Math.sin(hh), co = (float) Math.cos(hh);
            tri.moveTo(cx + 10 * d * s, cy - 10 * d * co); tri.lineTo(cx - 6 * d * co - 6 * d * s, cy - 6 * d * s + 6 * d * co); tri.lineTo(cx + 6 * d * co - 6 * d * s, cy + 6 * d * s + 6 * d * co); tri.close();
            p.setStyle(Paint.Style.FILL); p.setColor(Color.WHITE); c.drawPath(tri, p);
            t.setColor(0xFF90A4AE); t.setTextSize(11 * d);
            c.drawText(String.format(Locale.US, "Mapa prostoru · 1 dílek = 1 m · %.0f px/m (klepni: přiblížit / oddálit)", zoom), 8 * d, H - 8 * d, t);
        }

        @Override
        public boolean onTouchEvent(MotionEvent e) {
            if (e.getAction() == MotionEvent.ACTION_UP) { zoom = e.getY() < getHeight() / 2 ? Math.min(400, zoom * 1.6f) : Math.max(5, zoom / 1.6f); invalidate(); }
            return true;
        }
    }

    private static void write3(File f, byte[] b) throws java.io.IOException { FileOutputStream fo = new FileOutputStream(f); try { fo.write(b); } finally { fo.close(); } }
}
