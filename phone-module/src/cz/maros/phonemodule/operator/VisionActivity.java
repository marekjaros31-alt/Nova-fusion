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
import cz.maros.phonemodule.vision.Img;
import cz.maros.phonemodule.vision.VSlam;
import cz.maros.phonemodule.vision.Vision;

/**
 * Vize - zpracovani obrazu z kamer (modul MAROS Phone, ESP32-CAM 1/2/3, vlastni MJPEG adresa) primo v telefonu operatora:
 * body obrazu, opticka odometrie, vizualni SLAM (klicove snimky, uzavirani smycek), 3D sken z pohybu, mapa prostoru,
 * rozpoznani objektu (znacky MAROS, barvy, pohyb, sledovani vybraneho objektu, obliceje) a jejich vzdalenost, a v obraze
 * vykreslene trasy (trasa a cesta navigace modulu, vlastni ujeta trasa) - AR. Klepnutim do obrazu: naucit barvu / sledovat / jet sem.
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

    static final String[] SRC_HINT = { "Kamera modulu", "ESP32-CAM", "Vlastní MJPEG adresa" };

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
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
        LinearLayout bar = new LinearLayout(this);
        bar.setBackgroundColor(0xFF1B242C);
        bar.setGravity(Gravity.CENTER_VERTICAL);
        addBtn(bar, "Zpět", 0xFF263340, new Runnable() { public void run() { finish(); } });
        addBtn(bar, "Zdroj…", 0xFF263340, new Runnable() { public void run() { sourceDialog(); } });
        addBtn(bar, "Algoritmy…", 0xFF1565C0, new Runnable() { public void run() { algoDialog(); } });
        addBtn(bar, "Kamera…", 0xFF263340, new Runnable() { public void run() { camDialog(); } });
        addBtn(bar, "Klepnutí…", 0xFF263340, new Runnable() { public void run() { tapDialog(); } });
        addBtn(bar, "Reset", 0xFF6D4C41, new Runnable() { public void run() { vision.reset(); aligned = false; toast("Mapa a trasa vymazány"); } });
        addBtn(bar, "Uložit", 0xFF2E7D32, new Runnable() { public void run() { export(); } });
        addBtn(bar, "Značky", 0xFF263340, new Runnable() { public void run() { markerSheets(); } });
        root.addView(bar);
        LinearLayout body = new LinearLayout(this);
        view = new VView(this);
        map = new MapView(this);
        body.addView(view, new LinearLayout.LayoutParams(0, -1, 1.6f));
        body.addView(map, new LinearLayout.LayoutParams(0, -1, 1f));
        root.addView(body, new LinearLayout.LayoutParams(-1, 0, 1));
        status = new TextView(this);
        status.setTextColor(0xFFCFD8DC); status.setTextSize(11.5f);
        status.setPadding((int) (8 * d), (int) (2 * d), (int) (8 * d), (int) (3 * d));
        root.addView(status);
        setContentView(root);
    }

    private void addBtn(LinearLayout bar, String t, int col, final Runnable r) {
        Button b = new Button(this);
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
        vision.vs.imuFuse = prefs.getBoolean("imu", true); faces = prefs.getBoolean("faces", false);
        vision.markerSizeM = prefs.getFloat("markerSize", 0.15f);
        vision.procWidth = prefs.getInt("procW", 320);
    }

    private void saveSettings() {
        CamModel c = vision.vs.cam;
        prefs.edit().putFloat("hfov", (float) c.hfovDeg).putFloat("height", (float) c.heightM).putFloat("pitch", (float) c.pitchDeg)
                .putFloat("yaw", (float) c.yawDeg).putFloat("roll", (float) c.rollDeg)
                .putBoolean("odo", vision.odo).putBoolean("slam", vision.slam).putBoolean("scan3d", vision.scan3d).putBoolean("markers", vision.markers)
                .putBoolean("motion", vision.motion).putBoolean("feat", vision.showFeatures).putBoolean("imu", vision.vs.imuFuse).putBoolean("faces", faces)
                .putFloat("markerSize", (float) vision.markerSizeM).putInt("procW", vision.procWidth).commit();
    }

    private String sourceUrl() {
        String s = prefs.getString("src", "");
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
        it.add("Hledat ESP32-CAM v síti…");
        it.add("Vlastní MJPEG adresa…");
        new AlertDialog.Builder(this).setTitle("Zdroj obrazu").setItems(it.toArray(new String[0]), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w < us.size()) { prefs.edit().putString("src", us.get(w)).commit(); restart(); return; }
            if (w == us.size()) {
                toast("Hledám ESP32-CAM…");
                EspCams.scan(VisionActivity.this, new EspCams.Done() { public void found(final List<String> ips) { h.post(new Runnable() { public void run() { toast("Nalezeno ESP32-CAM: " + ips.size()); if (!isFinishing()) sourceDialog(); } }); } });
                return;
            }
            final EditText e = new EditText(VisionActivity.this);
            e.setText(sourceUrl());
            new AlertDialog.Builder(VisionActivity.this).setTitle("MJPEG adresa").setView(e).setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                prefs.edit().putString("src", e.getText().toString().trim()).commit(); restart(); } }).show();
        } }).show();
    }

    private void algoDialog() {
        final String[] it = { "Body obrazu (zobrazit)", "Optická odometrie", "Vizuální SLAM (klíčové snímky, smyčky)", "3D skenování z pohybu",
                "Značky MAROS (číslo, vzdálenost)", "Barevný objekt (naučený klepnutím)", "Pohyb v obraze (kamera stojí)", "Sledování vybraného objektu",
                "Obličeje (Android)", "Kurz z IMU robota (spojit s odometrií)" };
        final boolean[] on = { vision.showFeatures, vision.odo, vision.slam, vision.scan3d, vision.markers, vision.color, vision.motion, vision.track, faces, vision.vs.imuFuse };
        new AlertDialog.Builder(this).setTitle("Algoritmy").setMultiChoiceItems(it, on, new DialogInterface.OnMultiChoiceClickListener() {
            public void onClick(DialogInterface dl, int w, boolean v) { on[w] = v; }
        }).setPositiveButton("Použít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            synchronized (vision) {
                vision.showFeatures = on[0]; vision.odo = on[1]; vision.slam = on[2]; vision.scan3d = on[3]; vision.markers = on[4];
                vision.color = on[5] && vision.colorModel != null; vision.motion = on[6]; vision.track = on[7] && vision.tpl != null; faces = on[8]; vision.vs.imuFuse = on[9];
            }
            if (on[5] && vision.colorModel == null) { tapMode = 0; toast("Klepni do obrazu na barevný objekt, který se má hledat"); }
            if (on[7] && vision.tpl == null) { tapMode = 1; toast("Klepni do obrazu na objekt, který se má sledovat"); }
            saveSettings();
        } }).setNegativeButton("Zrušit", null).show();
    }

    private void camDialog() {
        final CamModel c = vision.vs.cam;
        final String[] lab = { "Zorný úhel vodorovně [°]", "Výška kamery nad zemí [m]", "Sklon dolů [°] (dron dolů = 90)", "Natočení vůči předku [° vpravo]", "Náklon [°]", "Velikost značky MAROS [m]", "Šířka zpracování [px] (240–640)" };
        final double[] val = { c.hfovDeg, c.heightM, c.pitchDeg, c.yawDeg, c.rollDeg, vision.markerSizeM, vision.procWidth };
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
                        }
                        saveSettings(); toast("Uloženo. Pro novou mapu dej Reset.");
                    } catch (Exception e) { toast("Neplatné číslo"); }
                } }).setNegativeButton("Zrušit", null).show();
    }

    static double clamp(double v, double a, double b) { return Math.max(a, Math.min(b, v)); }

    private void tapDialog() {
        new AlertDialog.Builder(this).setTitle("Klepnutí do obrazu").setSingleChoiceItems(new String[] {
                "Naučit barvu objektu (hledat ji v obraze)", "Sledovat objekt (klepnout na něj)", "Jet sem (podvozek, cíl na zemi → navigace modulu)" }, tapMode,
                new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) { tapMode = w; dl.dismiss();
                    toast(w == 2 ? "Klepni na místo na zemi – modul tam pošle robota (potřebuje lidarový SLAM)" : "Klepni do obrazu na objekt"); } }).show();
    }

    // ------------------------------------------------------------ zivot a vlakna

    @Override
    protected void onResume() { super.onResume(); start(); h.post(poll); }

    @Override
    protected void onPause() { h.removeCallbacks(poll); stop(); super.onPause(); }

    private void restart() { stop(); start(); }

    private void start() {
        final String url = sourceUrl();
        if (url.length() == 0) { srcErr = "Není zdroj obrazu – vyber Zdroj…"; return; }
        running = true;
        reader = new Thread(new Runnable() { public void run() { readLoop(url); } }, "vision-mjpeg");
        worker = new Thread(new Runnable() { public void run() { workLoop(); } }, "vision-work");
        reader.start(); worker.start();
    }

    private void stop() {
        running = false;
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
                List<Detect.Obj> extra = null;
                if (faces && (n++ % 3) == 0) extra = faces(bm, im.w / (float) bw);
                double lh = liveHeight;
                if (lh > 0.05 && vision.vs.cam.pitchDeg >= 60) synchronized (vision) {          // vyska dronu se meni: meritko odometrie z MTF-01P
                    CamModel cm = vision.vs.cam; cm.heightM = cm.heightM * 0.7 + lh * 0.3; cm.update();
                }
                vision.process(im, at, vision.vs.imuFuse ? imuHdg : null, extra);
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
        if (slamBusy) return;
        slamBusy = true;
        api.getFrom(url, "/api/slam", 1500, new RemoteApi.Result() { public void done(JSONObject o, String err) {     // lidarovy SLAM modulu: poloha + navigace
            slamBusy = false;
            if (o == null) return;
            JSONObject pose = o.optJSONObject("pose");
            modPose = pose != null && o.optBoolean("running", false) ? new double[] { pose.optDouble("x"), pose.optDouble("y"), pose.optDouble("th") } : null;
            JSONObject nav = o.optJSONObject("nav");
            if (nav != null) parseNav(nav);
        } });
    } };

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
        if (modPose != null) s += String.format(Locale.US, " · SLAM modulu %.2f, %.2f m, %03.0f°", modPose[0], modPose[1], modPose[2]);
        if (liveHeight > 0 && vision.vs.cam.pitchDeg >= 60) s += String.format(Locale.US, " · výška z MTF-01P %.2f m", liveHeight);
        status.setText(s);
        // zarovnat vizualni mapu se SLAM modulu, jakmile modul hlasi polohu (spolecne souradnice pro trasy, cile a mapu; trasa neskoci)
        if (!aligned && modPose != null) {
            double[] mp = modPose;
            synchronized (vision) { vision.vs.align(mp[0], mp[1], mp[2]); }
            aligned = true;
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
                final String p = d0.getAbsolutePath();
                h.post(new Runnable() { public void run() { toast("Uloženo: " + p + " (sken.ply = mračno bodů, trajektorie.csv, objekty.csv)"); } });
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

        void line(Canvas c, double[] a, double[] b) { c.drawLine(ox + (float) a[0] * sc, oy + (float) a[1] * sc, ox + (float) b[0] * sc, oy + (float) b[1] * sc, p); }

        /** Lomena cara po zemi (svetove souradnice) promitnuta do obrazu; useky se vzorkuji po 10 cm, za kamerou se prerusi. */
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
            t.setShadowLayer(0, 0, 0, 0);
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
            else goHere(q.x, q.y);
            return true;
        }
    }

    /** Cil na zemi pod klepnutim -> souradnice SLAM modulu -> /api/nav goto. */
    private void goHere(float u, float v) {
        double[] g; CamModel cam = vision.vs.cam;
        synchronized (vision) { g = cam.ground(u, v, 15); }
        if (g == null) { toast("Klepni na zem (pod horizont, do 15 m)"); return; }
        final double[] mp = modPose;
        if (mp == null || urls.length == 0) { toast("Modul nehlásí polohu SLAM – jet sem jde jen s lidarovým SLAM v modulu"); return; }
        double hdg = Math.toRadians(mp[2]), s = Math.sin(hdg), co = Math.cos(hdg);
        final double x = mp[0] + g[0] * s - g[1] * co, y = mp[1] + g[0] * co + g[1] * s;
        new AlertDialog.Builder(this).setTitle("Jet sem?").setMessage(String.format(Locale.US, "Cíl %.1f m před robotem, %.1f m %s.\nSLAM: %.2f, %.2f m. Navigace modulu objede překážky z mapy.", g[0], Math.abs(g[1]), g[1] >= 0 ? "vlevo" : "vpravo", x, y))
                .setPositiveButton("Jet", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                    Map<String, String> q = new HashMap<String, String>();
                    q.put("goto", String.format(Locale.US, "%.2f,%.2f", x, y));
                    api.postTo(urls[0], "/api/nav", q);
                    toast("Cíl odeslán navigaci modulu");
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
}
