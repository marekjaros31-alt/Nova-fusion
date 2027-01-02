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
import android.graphics.Rect;
import android.graphics.RectF;
import android.os.Bundle;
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

import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.List;

/**
 * Stereo hloubka ze dvou krajních ESP32-CAM (firmware esp32-cam-left.yaml / esp32-cam-right.yaml), na pravítku 270 mm
 * na ose LiDARu, koukají dopředu. Telefon stáhne L i R JPEG (port 8081), převede na grayscale, srovná je podle
 * kalibrace šachovnicí (StereoCalib, tlačítko Kalibrace), spočítá posun bodů a z něj hloubku (ohnisko_px * báze_mm / posun_px). Výsledek je barevná hloubková mapa; klepnutím
 * změří vzdálenost v bodě. Kamery se rozliší podle text senzoru "Stereo Side" (R/L, web_server port 80), bázi vezme
 * z "Baseline mm". Pro shodu L/R musí mít obě kamery zamčenou expozici (viz yaml). Výpočet běží v nízkém rozlišení
 * (procWidth), aby telefon stíhal pár FPS.
 */
public class StereoActivity extends Activity {
    private SharedPreferences prefs;
    private final Handler h = new Handler();
    private DepthView view;
    private TextView info;
    private volatile boolean running = false;
    private volatile Thread worker;
    private volatile Bitmap depth;        // poslední hloubková mapa (pseudobarva)
    private volatile String note = "";
    private volatile float lastFps = 0;

    // konfigurace (prefs)
    private String leftIp = "", rightIp = "";
    private int baselineMm = 270;
    private float focalPx = 0;            // ručně zadané ohnisko v px pro procW (0 = odhad z běžného objektivu 66°); s kalibrací se nepoužije
    private static final float NEAR_MM = 500;   // nejbližší měřená vzdálenost (určuje rozsah hledání posunu)
    private int blockR = 3;               // poloměr bloku (blok = 2r+1)
    private int procW = 160;              // šířka výpočtu (výška dopočtena dle poměru)
    private boolean showRaw = false;      // true = vedle sebe L/R náhled místo hloubky

    // kalibrace šachovnicí
    private volatile StereoCalib.Result cal;
    private StereoCalib.Rect rect; private StereoCalib.Result rectOf; private int rectW, rectH;
    private volatile boolean calMode, calBusy, calWant; private float squareMm = 25;
    private final java.util.ArrayList<double[]> calL = new java.util.ArrayList<double[]>(), calR = new java.util.ArrayList<double[]>(), calF = new java.util.ArrayList<double[]>();
    private double[] prevL, prevR; private volatile double[] seeL, seeR; private int calW, calH; private volatile long savedAt; private volatile String calHint = "";
    private LinearLayout colMain, colCal;

    // měření klepnutím
    private volatile int tapX = -1, tapY = -1;
    private volatile float tapDepthM = -1;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        prefs = getSharedPreferences("maros", Context.MODE_PRIVATE);
        leftIp = prefs.getString("stereo.left", "");
        rightIp = prefs.getString("stereo.right", "");
        baselineMm = prefs.getInt("stereo.base", 270);
        focalPx = prefs.getFloat("stereo.focal", 0); if (focalPx == 700f) focalPx = 0;       // 700 bylo chybné výchozí číslo (hloubka 5× větší)
        cal = StereoCalib.Result.load(prefs.getString("stereo.calib", "")); squareMm = prefs.getFloat("stereo.square", 25);
        blockR = prefs.getInt("stereo.blockr", 3);
        procW = prefs.getInt("stereo.procw", 160);

        FrameLayout root = new FrameLayout(this);
        view = new DepthView(this);
        root.addView(view, new FrameLayout.LayoutParams(-1, -1));

        info = new TextView(this);
        info.setTextColor(0xFFFFFFFF);
        info.setTextSize(13);
        info.setPadding(dp(10), dp(8), dp(10), dp(8));
        info.setBackgroundDrawable(Ui.round(0xB30B1015, 0, dp(10), 0));
        FrameLayout.LayoutParams ip = new FrameLayout.LayoutParams(-2, -2);
        ip.gravity = Gravity.TOP | Gravity.LEFT;
        ip.rightMargin = dp(104); root.addView(info, ip);

        colMain = new LinearLayout(this); colMain.setOrientation(LinearLayout.VERTICAL);
        colMain.addView(btn("Kamery", new Runnable() { public void run() { assignDialog(); } }));
        colMain.addView(btn("Hledat", new Runnable() { public void run() { scan(); } }));
        colMain.addView(btn("Kalibrace", new Runnable() { public void run() { calDialog(); } }));
        colMain.addView(btn("Detail", new Runnable() { public void run() { detailDialog(); } }));
        colMain.addView(btn("L/R", new Runnable() { public void run() { showRaw = !showRaw; } }));
        colMain.addView(btn("Zpět", new Runnable() { public void run() { finish(); } }));
        colCal = new LinearLayout(this); colCal.setOrientation(LinearLayout.VERTICAL); colCal.setVisibility(View.GONE);
        colCal.addView(btn("Spočítat", new Runnable() { public void run() { if (calF.size() < 8) toast("Zatím " + calF.size() + " záběrů, potřeba je aspoň 8"); else calWant = true; } }));
        colCal.addView(btn("Smazat poslední", new Runnable() { public void run() { synchronized (calF) { int n = calF.size() - 1; if (n >= 0) { calL.remove(n); calR.remove(n); calF.remove(n); } } } }));
        colCal.addView(btn("Ukončit", new Runnable() { public void run() { calEnd(); } }));
        FrameLayout.LayoutParams cp = new FrameLayout.LayoutParams(-2, -1);
        cp.gravity = Gravity.TOP | Gravity.RIGHT;
        LinearLayout both = new LinearLayout(this); both.setOrientation(LinearLayout.VERTICAL); both.addView(colMain); both.addView(colCal);
        android.widget.ScrollView sv = new android.widget.ScrollView(this); sv.addView(both);
        root.addView(sv, cp);

        setContentView(root);

        if (leftIp.isEmpty() || rightIp.isEmpty()) h.postDelayed(new Runnable() { public void run() { autoIdentify(); } }, 300);
    }

    @Override protected void onResume() { super.onResume(); start(); }
    @Override protected void onPause() { super.onPause(); stop(); }

    // ---------------------------------------------------------------- výpočetní smyčka
    private void start() {
        if (running) return;
        running = true;
        worker = new Thread(new Runnable() { public void run() { loop(); } }, "stereo");
        worker.start();
    }
    private void stop() {
        running = false;
        Thread w = worker; worker = null;
        if (w != null) w.interrupt();
    }

    private void loop() {
        while (running) {
            long t0 = SystemClock.uptimeMillis();
            try {
                if (leftIp.isEmpty() || rightIp.isEmpty()) { note = "Přiřaď levou a pravou kameru (tlačítko Kamery / Hledat)"; sleep(600); continue; }
                final String rUrl = EspCams.snapUrl(rightIp); final byte[][] rb = new byte[1][];                     // obě najednou, ať jsou snímky co nejblíž u sebe
                Thread rt = new Thread(new Runnable() { public void run() { rb[0] = fetch(rUrl, 3000); } }, "stereo-r"); rt.start();
                byte[] lj = fetch(EspCams.snapUrl(leftIp), 3000); rt.join(6500); byte[] rj = rb[0];
                if (lj == null || rj == null) { note = "Kamera neodpovídá (L=" + (lj != null) + " R=" + (rj != null) + ")"; sleep(700); continue; }
                int[] dimL = new int[2]; int[] dimR = new int[2];
                final boolean cm = calMode; int want = cm ? 640 : procW;
                int[] gl = gray(lj, want, dimL);
                int[] gr = gray(rj, want, dimR);
                if (gl == null || gr == null || dimL[0] != dimR[0] || dimL[1] != dimR[1]) { note = "Snímky nejdou zpracovat / různé rozlišení"; sleep(700); continue; }
                final int w = dimL[0], ht = dimL[1];
                Bitmap bmp;
                String msg = "";
                if (cm) { calStep(gl, gr, w, ht); bmp = sideBySide(gl, gr, w, ht); }
                else if (showRaw) bmp = sideBySide(gl, gr, w, ht);
                else {
                    bmp = depthMap(gl, gr, w, ht);
                    if (cal == null) msg = "Bez kalibrace je vzdálenost jen přibližná – tlačítko Kalibrace"; else if (rect == null) msg = "Kalibrace je pro jiný poměr stran snímku, použít ji nejde";
                }
                if (cm != calMode) continue;
                depth = bmp;
                lastFps = 1000f / Math.max(1, SystemClock.uptimeMillis() - t0);
                note = msg;
                postInvalidate();
            } catch (Throwable t) {
                note = "Chyba: " + t;
                sleep(700);
            }
        }
    }

    /** Ohnisko bez kalibrace: ručně zadané, jinak běžný objektiv OV2640 (66° vodorovně). */
    private float focalFor(int w) { return focalPx > 0 ? focalPx * w / procW : 0.77f * w; }

    /** Srovnání podle kalibrace + posun bodů → pseudobarevná hloubka. */
    private Bitmap depthMap(int[] gl, int[] gr, int w, int ht) {
        StereoCalib.Result c = cal; float fb = focalFor(w) * baselineMm;
        if (c == null || Math.abs(c.w / (double) c.h - w / (double) ht) > 0.02) rect = null;
        else {
            if (rect == null || rectOf != c || rectW != w || rectH != ht) { rect = c.maps(w, ht, w, ht); rectOf = c; rectW = w; rectH = ht; }
            gl = StereoCalib.Rect.apply(gl, w, ht, rect.l, w, ht); gr = StereoCalib.Rect.apply(gr, w, ht, rect.r, w, ht); fb = (float) (rect.f * rect.baseMm);
        }
        float[] d = StereoCalib.disparity(gl, gr, w, ht, Math.min(w / 2, (int) Math.ceil(fb / NEAR_MM)), blockR);
        int[] out = new int[w * ht];
        for (int i = 0; i < out.length; i++) out[i] = d[i] > 0 ? depthColor(fb / d[i] / 1000f) : 0xFF101014;
        int tx = tapX, ty = tapY; float m = -1;
        if (tx >= 0) {                                                            // prostřední hodnota z okolí 5 × 5
            float[] v = new float[25]; int k = 0;
            for (int y = Math.max(0, ty - 2); y <= Math.min(ht - 1, ty + 2); y++) for (int x = Math.max(0, tx - 2); x <= Math.min(w - 1, tx + 2); x++) if (d[y * w + x] > 0) v[k++] = d[y * w + x];
            if (k >= 5) { java.util.Arrays.sort(v, 0, k); m = fb / v[k / 2] / 1000f; }
        }
        tapDepthM = m;
        return Bitmap.createBitmap(out, w, ht, Bitmap.Config.ARGB_8888);
    }

    // ---------------------------------------------------------------- kalibrace
    private void calDialog() {
        if (leftIp.isEmpty() || rightIp.isEmpty()) { toast("Nejdřív přiřaď levou a pravou kameru"); return; }
        final EditText e = new EditText(this); e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL); e.setText(squareMm == (int) squareMm ? String.valueOf((int) squareMm) : String.valueOf(squareMm));
        StereoCalib.Result c = cal;
        AlertDialog.Builder b = new AlertDialog.Builder(this).setTitle("Kalibrace šachovnicí")
            .setMessage((c != null ? "Teď platí: " + quality(c) + "\n\n" : "") + "Vytiskni kalibracni-sachovnice-A4.pdf (9 × 6 rohů) na 100 % a nalep na rovnou desku. Ukazuj ji oběma kamerám v různých polohách a vždy chvíli drž v klidu. Snímky se ukládají samy, pípnou.\n\nStrana jednoho pole [mm], přeměř pravítkem:")
            .setView(cz.maros.phonemodule.compat.Look.pad(e))
            .setPositiveButton("Začít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
                try { float v = Float.parseFloat(e.getText().toString().trim().replace(',', '.')); if (!(v >= 5 && v <= 200)) throw new NumberFormatException(); squareMm = v; prefs.edit().putFloat("stereo.square", v).commit(); calStart(); } catch (Exception ex) { toast("Strana pole musí být 5 až 200 mm"); }
            } })
            .setNegativeButton("Zrušit", null);
        if (c != null) b.setNeutralButton("Smazat kalibraci", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) { setCal(null); toast("Kalibrace smazaná"); } });
        b.show();
    }
    private void setCal(StereoCalib.Result c) { cal = c; if (c == null) prefs.edit().remove("stereo.calib").commit(); else prefs.edit().putString("stereo.calib", c.save()).commit(); tapX = tapY = -1; }
    private void calStart() {
        synchronized (calF) { calL.clear(); calR.clear(); calF.clear(); } prevL = prevR = seeL = seeR = null; calW = 0; calWant = false; calMore = 0; calHint = "Hledám šachovnici…"; calMode = true; depth = null;
        colMain.setVisibility(View.GONE); colCal.setVisibility(View.VISIBLE);
    }
    private void calEnd() { calMode = false; depth = null; tapX = tapY = -1; colMain.setVisibility(View.VISIBLE); colCal.setVisibility(View.GONE); }
    @Override public void onBackPressed() { if (calMode) calEnd(); else super.onBackPressed(); }

    /** Jeden snímek kalibrace (vlákno stereo): najít šachovnici, v klidu a v nové poloze uložit, po dostatku poloh spočítat. */
    private void calStep(int[] gl, int[] gr, int w, int ht) {
        if (calBusy) return;
        if (w < 600) { calHint = "Snímek má jen " + w + " × " + ht + ". Nastav v esp32-cam-left / right.yaml cam_resolution: 640x480"; seeL = seeR = null; return; }
        if (calW != w || calH != ht) { synchronized (calF) { calL.clear(); calR.clear(); calF.clear(); } calW = w; calH = ht; prevL = prevR = null; }
        double[] a = StereoCalib.find(gl, w, ht), b = StereoCalib.find(gr, w, ht); seeL = a; seeR = b;
        boolean still = a != null && b != null && prevL != null && prevR != null && StereoCalib.motion(a, prevL) < 0.8 * w / 640 && StereoCalib.motion(b, prevR) < 0.8 * w / 640;
        prevL = a; prevR = b; String hint; int n;
        synchronized (calF) {
            boolean nova = true; double[] f = null;
            if (a != null && b != null) { f = StereoCalib.feature(StereoCalib.mean(a, b), w, ht); for (double[] q : calF) if (StereoCalib.diff(f, q) < 0.13) nova = false; }
            if (still && nova) { calL.add(a); calR.add(b); calF.add(f); savedAt = SystemClock.uptimeMillis(); beep(); }
            hint = StereoCalib.hint(calF); n = calF.size();
            if (a == null && b == null) calHint = (hint == null ? "" : hint + "\n") + "Šachovnici nevidí žádná kamera";
            else if (a == null || b == null) calHint = (hint == null ? "" : hint + "\n") + (a == null ? "Levá" : "Pravá") + " kamera nevidí celou šachovnici";
            else if (still && nova) calHint = "Uloženo. " + (hint == null ? "" : hint);
            else if (!nova) calHint = (hint == null ? "" : hint + "\n") + "Tuhle polohu už mám";
            else calHint = (hint == null ? "" : hint + "\n") + "Drž v klidu…";
        }
        if (calWant || (hint == null || n >= 40) && n >= calMore) { calMore = 0; calSolve(w, ht); }
    }

    private void calSolve(final int w, final int ht) {
        calBusy = true; calWant = false; calHint = "Počítám…"; postInvalidate();
        final java.util.ArrayList<double[]> l, rr; synchronized (calF) { l = new java.util.ArrayList<double[]>(calL); rr = new java.util.ArrayList<double[]>(calR); }
        StereoCalib.Result q = null; boolean sw = false;
        try {
            q = StereoCalib.solve(l, rr, w, ht, squareMm);
            if (q != null && q.maps(16, 12, 16, 12).sign < 0) { sw = true; q = StereoCalib.solve(rr, l, w, ht, squareMm); }
        } catch (Throwable t) { q = null; }
        final StereoCalib.Result res = q; final boolean swapped = sw;
        h.post(new Runnable() { public void run() {
            if (isFinishing() || !calMode) { calBusy = false; return; }
            AlertDialog.Builder b = new AlertDialog.Builder(StereoActivity.this).setTitle("Výsledek kalibrace").setCancelable(false);
            if (res == null) { b.setMessage("Nepodařilo se spočítat. Přidej záběry s větším náklonem šachovnice."); }
            else {
                double base = res.base(); String m = quality(res) + "\nPoužito " + res.views + " záběrů" + (res.dropped > 0 ? ", " + res.dropped + " rozmazaných vyřazeno" : "");
                if (Math.abs(base / baselineMm - 1) > 0.04) m += "\n\nRozestup nesedí s nastavenými " + baselineMm + " mm. Přeměř pole šachovnice a vzdálenost objektivů, jinak bude vzdálenost o tolik mimo.";
                if (swapped) m += "\n\nLevá a pravá kamera byly prohozené, opravím to.";
                if (res.rms > 0.8) m += "\n\nChyba je velká. Doporučuji zopakovat: papír úplně rovný, víc světla, šachovnici držet v klidu.";
                b.setMessage(m).setPositiveButton("Použít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int x) {
                    if (swapped) { String t = leftIp; leftIp = rightIp; rightIp = t; prefs.edit().putString("stereo.left", leftIp).putString("stereo.right", rightIp).commit(); }
                    setCal(res); calBusy = false; calEnd(); toast("Kalibrace uložená. Klepni do obrazu a změř vzdálenost.");
                } });
            }
            b.setNeutralButton("Přidat záběry", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int x) { if (calF.size() >= 30) synchronized (calF) { for (int i = 0; i < 10; i++) { calL.remove(0); calR.remove(0); calF.remove(0); } } calMore = calF.size() + 6; calBusy = false; } });
            b.setNegativeButton("Zahodit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int x) { calBusy = false; calEnd(); } });
            b.show();
        } });
    }
    private volatile int calMore = 0;     // po "Přidat záběry" počkat ještě na pár dalších

    private static String quality(StereoCalib.Result c) {
        return String.format(java.util.Locale.US, "%s (chyba %.2f px)\nRozestup kamer %.1f mm, natočení %.1f°\nOhnisko L %.0f / R %.0f px", c.rms < 0.4 ? "Výborná" : c.rms <= 0.8 ? "Dobrá" : "Slabá", c.rms, c.base(), c.angle(), c.l[0], c.r[0]);
    }
    private void beep() {
        try { final android.media.ToneGenerator t = new android.media.ToneGenerator(android.media.AudioManager.STREAM_MUSIC, 60); t.startTone(android.media.ToneGenerator.TONE_PROP_BEEP, 120); h.postDelayed(new Runnable() { public void run() { t.release(); } }, 400); } catch (Throwable ignored) { }
    }

    private Bitmap sideBySide(int[] gl, int[] gr, int w, int ht) {
        int[] out = new int[(w * 2) * ht];
        for (int y = 0; y < ht; y++) {
            for (int x = 0; x < w; x++) {
                int l = gl[y * w + x], rr = gr[y * w + x];
                out[y * (w * 2) + x] = 0xFF000000 | (l << 16) | (l << 8) | l;
                out[y * (w * 2) + w + x] = 0xFF000000 | (rr << 16) | (rr << 8) | rr;
            }
        }
        return Bitmap.createBitmap(out, w * 2, ht, Bitmap.Config.ARGB_8888);
    }

    /** Pseudobarva: blízko = červená, daleko = modrá (0.2 m .. 6 m). */
    private int depthColor(float m) {
        float lo = 0.2f, hi = 6.0f;
        float t = (m - lo) / (hi - lo); if (t < 0) t = 0; if (t > 1) t = 1;
        float hue = 240f * t;                 // 0=červená ... 240=modrá
        return Color.HSVToColor(new float[] { hue, 0.9f, 1.0f });
    }

    // ---------------------------------------------------------------- obraz: fetch + grayscale
    private byte[] fetch(String url, int timeoutMs) {
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) new URL(url).openConnection();
            c.setConnectTimeout(timeoutMs); c.setReadTimeout(timeoutMs);
            if (c.getResponseCode() != 200) return null;
            InputStream in = new BufferedInputStream(c.getInputStream(), 32768);
            ByteArrayOutputStream bo = new ByteArrayOutputStream(32768);
            byte[] buf = new byte[8192]; int n;
            while ((n = in.read(buf)) > 0) bo.write(buf, 0, n);
            return bo.toByteArray();
        } catch (Exception e) {
            return null;
        } finally {
            if (c != null) try { c.disconnect(); } catch (Exception ignored) { }
        }
    }

    /** JPEG → grayscale (0..255) o šířce ~targetW; dim[0]=w, dim[1]=h. */
    private int[] gray(byte[] jpeg, int targetW, int[] dim) {
        try {
            BitmapFactory.Options o = new BitmapFactory.Options();
            o.inJustDecodeBounds = true; BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length, o);
            if (o.outWidth <= 0) return null;
            int s = 1; while (o.outWidth / (s * 2) >= targetW) s *= 2;
            BitmapFactory.Options o2 = new BitmapFactory.Options(); o2.inSampleSize = s;
            Bitmap bm = BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length, o2);
            if (bm == null) return null;
            int w = bm.getWidth(), ht = bm.getHeight();
            int[] px = new int[w * ht]; bm.getPixels(px, 0, w, 0, 0, w, ht); bm.recycle();
            int[] g = new int[w * ht];
            for (int i = 0; i < px.length; i++) {
                int p = px[i];
                g[i] = (77 * ((p >> 16) & 0xFF) + 150 * ((p >> 8) & 0xFF) + 29 * (p & 0xFF)) >> 8;
            }
            dim[0] = w; dim[1] = ht;
            return g;
        } catch (Throwable t) { return null; }
    }

    // ---------------------------------------------------------------- identifikace L/R
    private void autoIdentify() {
        final List<String> known = EspCams.known(this);
        if (known.isEmpty()) { toast("Nejdřív najdi kamery (Hledat)"); return; }
        new Thread(new Runnable() { public void run() {
            final String[] found = new String[2];   // [0]=L, [1]=R
            for (String ip : known) {
                String side = readSide(ip);
                if ("L".equalsIgnoreCase(side)) found[0] = ip;
                else if ("R".equalsIgnoreCase(side)) found[1] = ip;
            }
            h.post(new Runnable() { public void run() {
                boolean any = false;
                if (found[0] != null) { leftIp = found[0]; prefs.edit().putString("stereo.left", leftIp).commit(); any = true; }
                if (found[1] != null) { rightIp = found[1]; prefs.edit().putString("stereo.right", rightIp).commit(); any = true; }
                int bm = readBaseline(leftIp.isEmpty() ? rightIp : leftIp);
                if (bm > 0) { baselineMm = bm; prefs.edit().putInt("stereo.base", bm).commit(); }
                toast(any ? ("Rozpoznáno L=" + leftIp + " R=" + rightIp) : "Kamery nehlásí stranu – přiřaď ručně (Kamery)");
            } });
        } }, "stereo-id").start();
    }

    /** Přečte text senzor "Stereo Side" z ESPHome web_serveru (port 80): GET /text_sensor/stereo_side → value R/L. */
    private String readSide(String ip) {
        byte[] b = fetch("http://" + ip + "/text_sensor/stereo_side", 1500);
        return jsonValue(b);
    }
    private int readBaseline(String ip) {
        if (ip == null || ip.isEmpty()) return 0;
        byte[] b = fetch("http://" + ip + "/text_sensor/baseline_mm", 1500);
        String v = jsonValue(b);
        try { return v == null ? 0 : (int) Float.parseFloat(v.trim()); } catch (Exception e) { return 0; }
    }
    private String jsonValue(byte[] b) {
        if (b == null) return null;
        try { JSONObject o = new JSONObject(new String(b, "UTF-8")); String v = o.optString("value", null); return v != null ? v : o.optString("state", null); }
        catch (Exception e) { return null; }
    }

    // ---------------------------------------------------------------- dialogy / UI
    private void assignDialog() {
        final List<String> known = EspCams.known(this);
        if (known.size() < 2) { toast("Potřebuju aspoň 2 kamery – dej Hledat"); if (known.isEmpty()) return; }
        final String[] items = new String[known.size()];
        for (int i = 0; i < known.size(); i++) items[i] = EspCams.label(i, known.get(i));
        new AlertDialog.Builder(this).setTitle("Levá kamera (L)").setItems(cz.maros.phonemodule.compat.Look.items(items), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface d, final int li) {
                if (known.get(li).equals(rightIp) && cal != null) setCal(null);      // prohození stran: kalibrace už neplatí
                leftIp = known.get(li); prefs.edit().putString("stereo.left", leftIp).commit();
                new AlertDialog.Builder(StereoActivity.this).setTitle("Pravá kamera (R)").setItems(cz.maros.phonemodule.compat.Look.items(items), new DialogInterface.OnClickListener() {
                    public void onClick(DialogInterface d2, int ri) {
                        rightIp = known.get(ri); prefs.edit().putString("stereo.right", rightIp).commit();
                        int bm = readBaseline(rightIp); if (bm > 0) { baselineMm = bm; prefs.edit().putInt("stereo.base", bm).commit(); }
                        toast("L=" + leftIp + "  R=" + rightIp);
                    }
                }).show();
            }
        }).show();
    }

    private void scan() {
        toast("Hledám ESP32-CAM…");
        EspCams.scan(this, new EspCams.Done() { public void found(final List<String> ips) {
            h.post(new Runnable() { public void run() { toast("Nalezeno: " + ips.size()); autoIdentify(); } });
        } });
    }

    private void detailDialog() {
        final String[] it = { "Šířka výpočtu: " + procW + " (víc = podrobnější, pomalejší)", "Vyhlazení (poloměr bloku): " + blockR, "Báze kamer: " + baselineMm + " mm", "Ohnisko bez kalibrace: " + (int) focalFor(procW) + " px" };
        new AlertDialog.Builder(this).setTitle("Detail / výkon").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface d, int w) {
                if (w == 0) numDialog("Šířka výpočtu (96..320)", procW, new IntSet() { public void set(int v) { float f = focalPx / procW; procW = Math.max(96, Math.min(320, v)); if (focalPx > 0) focalPx = f * procW; prefs.edit().putInt("stereo.procw", procW).putFloat("stereo.focal", focalPx).commit(); tapX = tapY = -1; } });
                else if (w == 1) numDialog("Blok – poloměr (1..6)", blockR, new IntSet() { public void set(int v) { blockR = Math.max(1, Math.min(6, v)); prefs.edit().putInt("stereo.blockr", blockR).commit(); } });
                else if (w == 2) numDialog("Báze kamer [mm]", baselineMm, new IntSet() { public void set(int v) { baselineMm = Math.max(10, v); prefs.edit().putInt("stereo.base", baselineMm).commit(); } });
                else numDialog("Ohnisko [px při šířce " + procW + "], 0 = odhad", (int) focalPx, new IntSet() { public void set(int v) { focalPx = Math.max(0, v); prefs.edit().putFloat("stereo.focal", focalPx).commit(); } });
            }
        }).show();
    }

    private interface IntSet { void set(int v); }
    private void numDialog(String title, int cur, final IntSet cb) {
        final EditText e = new EditText(this);
        e.setInputType(InputType.TYPE_CLASS_NUMBER); e.setText(String.valueOf(cur));
        new AlertDialog.Builder(this).setTitle(title).setView(cz.maros.phonemodule.compat.Look.pad(e))
            .setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
                try { cb.set(Integer.parseInt(e.getText().toString().trim())); } catch (Exception ex) { toast("Neplatné číslo"); }
            } })
            .setNegativeButton("Zrušit", null).show();
    }

    private Button btn(String label, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(label);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(dp(100), dp(44)); lp.topMargin = dp(4);
        b.setLayoutParams(lp);
        return b;
    }

    private void postInvalidate() { if (view != null) view.postInvalidate(); }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_SHORT).show(); }
    private int dp(int v) { return (int) (v * getResources().getDisplayMetrics().density + 0.5f); }
    private static int clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
    private void sleep(long ms) { try { Thread.sleep(ms); } catch (InterruptedException e) { } }

    // ---------------------------------------------------------------- View
    private final class DepthView extends View {
        private final Paint pt = new Paint(Paint.ANTI_ALIAS_FLAG);
        DepthView(Context c) { super(c); }
        @Override public boolean onTouchEvent(MotionEvent e) {
            if (e.getAction() == MotionEvent.ACTION_DOWN && depth != null && !calMode) {
                Bitmap d = depth; int w = getWidth(), ht = getHeight();
                float sc = Math.min(w / (float) d.getWidth(), ht / (float) d.getHeight());
                float ox = (w - d.getWidth() * sc) / 2f, oy = (ht - d.getHeight() * sc) / 2f;
                int bx = (int) ((e.getX() - ox) / sc), by = (int) ((e.getY() - oy) / sc);
                if (bx >= 0 && by >= 0 && bx < d.getWidth() && by < d.getHeight()) { tapX = bx; tapY = by; }
            }
            return true;
        }
        @Override protected void onDraw(Canvas cv) {
            cv.drawColor(0xFF000000);
            Bitmap d = depth;
            if (d != null) {
                float sc = Math.min(getWidth() / (float) d.getWidth(), getHeight() / (float) d.getHeight());
                float ox = (getWidth() - d.getWidth() * sc) / 2f, oy = (getHeight() - d.getHeight() * sc) / 2f;
                pt.setFilterBitmap(false);
                cv.drawBitmap(d, new Rect(0, 0, d.getWidth(), d.getHeight()),
                        new RectF(ox, oy, ox + d.getWidth() * sc, oy + d.getHeight() * sc), pt);
                if (calMode) drawCal(cv, ox, oy, sc, d.getWidth() / 2);
                if (tapX >= 0 && !showRaw && !calMode) {
                    pt.setColor(0xFFFFFF00); pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(dp(2));
                    float cx = ox + tapX * sc, cy = oy + tapY * sc; cv.drawCircle(cx, cy, dp(7), pt);
                    pt.setStyle(Paint.Style.FILL); pt.setTextSize(dp(14));
                    String m = tapDepthM > 0 ? String.format(java.util.Locale.US, "%.2f m", tapDepthM) : "–";
                    cv.drawText(m, cx + dp(10), cy, pt);
                }
            }
            info.setText(buildInfo());
        }
        private void drawCal(Canvas cv, float ox, float oy, float sc, int w) {
            for (int k = 0; k < 2; k++) {
                double[] p = k == 0 ? seeL : seeR; if (p == null) continue; float x0 = ox + k * w * sc;
                pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(dp(2)); pt.setColor(SystemClock.uptimeMillis() - savedAt < 900 ? 0xFF66FF66 : 0xFFFFC107);
                for (int i = 0; i + 1 < StereoCalib.N; i++) cv.drawLine(x0 + (float) p[i * 2] * sc, oy + (float) p[i * 2 + 1] * sc, x0 + (float) p[i * 2 + 2] * sc, oy + (float) p[i * 2 + 3] * sc, pt);
                pt.setStyle(Paint.Style.FILL); pt.setColor(0xFFFF5252); cv.drawCircle(x0 + (float) p[0] * sc, oy + (float) p[1] * sc, dp(4), pt);
            }
            pt.setStyle(Paint.Style.FILL); pt.setColor(0xAA66FF66);                // kde už šachovnice byla
            synchronized (calF) { for (double[] f : calF) cv.drawCircle(ox + (float) f[0] * w * sc, oy + (float) f[1] * d2(sc), dp(3), pt); }
            pt.setTextSize(dp(18)); pt.setColor(0xFFFFFFFF); String[] t = calHint.split("\n"); float y = getHeight() - dp(14) - (t.length - 1) * dp(23);
            for (String s : t) { pt.setShadowLayer(dp(3), 0, 0, 0xFF000000); cv.drawText(s, dp(12), y, pt); y += dp(23); } pt.clearShadowLayer();
        }
        private float d2(float sc) { Bitmap d = depth; return d == null ? 0 : d.getHeight() * sc; }
    }

    private String buildInfo() {
        StringBuilder s = new StringBuilder();
        s.append("STEREO HLOUBKA   ").append(String.format(java.util.Locale.US, "%.1f fps", lastFps)).append('\n');
        s.append("L ").append(leftIp.isEmpty() ? "–" : leftIp).append("   R ").append(rightIp.isEmpty() ? "–" : rightIp).append('\n');
        StereoCalib.Result c = cal;
        if (calMode) { s.append("kalibrace: ").append(calF.size()).append(" záběrů z asi 20, pole ").append(squareMm).append(" mm"); return s.toString(); }
        if (c != null) s.append(String.format(java.util.Locale.US, "kalibrováno: rozestup %.0f mm, chyba %.2f px", c.base(), c.rms)); else s.append("báze ").append(baselineMm).append(" mm, bez kalibrace");
        if (showRaw) s.append("\n[náhled L | R]");
        if (note.length() > 0) s.append('\n').append(note);
        return s.toString();
    }
}
