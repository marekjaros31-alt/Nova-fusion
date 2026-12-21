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
 * na ose LiDARu, koukají dopředu. Telefon stáhne L i R JPEG (port 8081), převede na grayscale, spočítá block-matching
 * disparitu a z ní hloubku (depth = ohnisko_px * báze_mm / disparita_px). Výsledek je barevná hloubková mapa; klepnutím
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
    private float focalPx = 700f;         // ohnisko v px pro procWidth; kalibrace tlačítkem
    private int maxDisp = 48;             // rozsah hledání disparity
    private int blockR = 3;               // poloměr bloku (blok = 2r+1)
    private int procW = 160;              // šířka výpočtu (výška dopočtena dle poměru)
    private boolean showRaw = false;      // true = vedle sebe L/R náhled místo hloubky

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
        focalPx = prefs.getFloat("stereo.focal", 700f);
        maxDisp = prefs.getInt("stereo.maxdisp", 48);
        blockR = prefs.getInt("stereo.blockr", 3);
        procW = prefs.getInt("stereo.procw", 160);

        FrameLayout root = new FrameLayout(this);
        view = new DepthView(this);
        root.addView(view, new FrameLayout.LayoutParams(-1, -1));

        info = new TextView(this);
        info.setTextColor(0xFFFFFFFF);
        info.setTextSize(13);
        info.setPadding(dp(10), dp(8), dp(10), dp(8));
        info.setBackgroundColor(0x88000000);
        FrameLayout.LayoutParams ip = new FrameLayout.LayoutParams(-2, -2);
        ip.gravity = Gravity.TOP | Gravity.LEFT;
        root.addView(info, ip);

        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        FrameLayout.LayoutParams cp = new FrameLayout.LayoutParams(-2, -2);
        cp.gravity = Gravity.TOP | Gravity.RIGHT;
        col.addView(btn("Kamery", new Runnable() { public void run() { assignDialog(); } }));
        col.addView(btn("Hledat", new Runnable() { public void run() { scan(); } }));
        col.addView(btn("Báze", new Runnable() { public void run() { numDialog("Báze kamer [mm]", baselineMm, new IntSet() { public void set(int v) { baselineMm = Math.max(10, v); prefs.edit().putInt("stereo.base", baselineMm).commit(); } }); } }));
        col.addView(btn("Ohnisko", new Runnable() { public void run() { numDialog("Ohnisko [px @ procW]", (int) focalPx, new IntSet() { public void set(int v) { focalPx = Math.max(50, v); prefs.edit().putFloat("stereo.focal", focalPx).commit(); } }); } }));
        col.addView(btn("Detail", new Runnable() { public void run() { detailDialog(); } }));
        col.addView(btn("L/R", new Runnable() { public void run() { showRaw = !showRaw; } }));
        col.addView(btn("Zpět", new Runnable() { public void run() { finish(); } }));
        root.addView(col, cp);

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
                byte[] lj = fetch(EspCams.snapUrl(leftIp), 3000);
                byte[] rj = fetch(EspCams.snapUrl(rightIp), 3000);
                if (lj == null || rj == null) { note = "Kamera neodpovídá (L=" + (lj != null) + " R=" + (rj != null) + ")"; sleep(700); continue; }
                int[] dimL = new int[2]; int[] dimR = new int[2];
                int[] gl = gray(lj, procW, dimL);
                int[] gr = gray(rj, procW, dimR);
                if (gl == null || gr == null || dimL[0] != dimR[0] || dimL[1] != dimR[1]) { note = "Snímky nejdou zpracovat / různé rozlišení"; sleep(700); continue; }
                final int w = dimL[0], ht = dimL[1];
                Bitmap bmp;
                if (showRaw) bmp = sideBySide(gl, gr, w, ht);
                else bmp = depthMap(gl, gr, w, ht);
                depth = bmp;
                lastFps = 1000f / Math.max(1, SystemClock.uptimeMillis() - t0);
                note = "";
                postInvalidate();
            } catch (Throwable t) {
                note = "Chyba: " + t;
                sleep(700);
            }
        }
    }

    /** Block-matching disparita (reference = levý obraz, hledá se posun vpravo) → pseudobarevná hloubka. */
    private Bitmap depthMap(int[] gl, int[] gr, int w, int ht) {
        int[] out = new int[w * ht];
        final int r = blockR, md = maxDisp;
        float tapM = -1; int tx = tapX, ty = tapY;
        for (int y = 0; y < ht; y++) {
            for (int x = 0; x < w; x++) {
                int bestD = 0; long bestC = Long.MAX_VALUE; long second = Long.MAX_VALUE;
                int dmax = Math.min(md, x);                    // disparita nemůže přesáhnout polohu
                for (int d = 0; d <= dmax; d++) {
                    long c = 0;
                    for (int dy = -r; dy <= r; dy++) {
                        int yy = clamp(y + dy, 0, ht - 1);
                        int base = yy * w;
                        for (int dx = -r; dx <= r; dx++) {
                            int xx = clamp(x + dx, 0, w - 1);
                            int xr = clamp(x + dx - d, 0, w - 1);
                            int diff = gl[base + xx] - gr[yy * w + xr];
                            c += diff < 0 ? -diff : diff;
                        }
                    }
                    if (c < bestC) { second = bestC; bestC = c; bestD = d; }
                    else if (c < second) second = c;
                }
                // slabá shoda (uniformní plocha / okraj) → neznámo
                boolean weak = bestC > (long) (2 * r + 1) * (2 * r + 1) * 40 || (second < Long.MAX_VALUE && bestC * 100 > second * 92);
                int color;
                if (bestD <= 0 || weak) color = 0xFF101014;
                else {
                    float depthM = focalPx * baselineMm / (bestD * 1000f);   // mm→m
                    color = depthColor(depthM);
                    if (tx >= 0 && Math.abs(x - tx) <= 2 && Math.abs(y - ty) <= 2) tapM = depthM;
                }
                out[y * w + x] = color;
            }
        }
        tapDepthM = tapM;
        return Bitmap.createBitmap(out, w, ht, Bitmap.Config.ARGB_8888);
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
        return Color.HSVToColor(new float[] { 360f - hue, 0.9f, 1.0f });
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
        new AlertDialog.Builder(this).setTitle("Levá kamera (L)").setItems(items, new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface d, final int li) {
                leftIp = known.get(li); prefs.edit().putString("stereo.left", leftIp).commit();
                new AlertDialog.Builder(StereoActivity.this).setTitle("Pravá kamera (R)").setItems(items, new DialogInterface.OnClickListener() {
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
        final String[] it = { "Rozsah disparity: " + maxDisp, "Blok (poloměr): " + blockR, "Šířka výpočtu: " + procW };
        new AlertDialog.Builder(this).setTitle("Detail / výkon").setItems(it, new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface d, int w) {
                if (w == 0) numDialog("Rozsah disparity (16..96)", maxDisp, new IntSet() { public void set(int v) { maxDisp = Math.max(8, Math.min(96, v)); prefs.edit().putInt("stereo.maxdisp", maxDisp).commit(); } });
                else if (w == 1) numDialog("Blok – poloměr (1..6)", blockR, new IntSet() { public void set(int v) { blockR = Math.max(1, Math.min(6, v)); prefs.edit().putInt("stereo.blockr", blockR).commit(); } });
                else numDialog("Šířka výpočtu (96..320)", procW, new IntSet() { public void set(int v) { procW = Math.max(96, Math.min(320, v)); prefs.edit().putInt("stereo.procw", procW).commit(); } });
            }
        }).show();
    }

    private interface IntSet { void set(int v); }
    private void numDialog(String title, int cur, final IntSet cb) {
        final EditText e = new EditText(this);
        e.setInputType(InputType.TYPE_CLASS_NUMBER); e.setText(String.valueOf(cur));
        new AlertDialog.Builder(this).setTitle(title).setView(e)
            .setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) {
                try { cb.set(Integer.parseInt(e.getText().toString().trim())); } catch (Exception ex) { toast("Neplatné číslo"); }
            } })
            .setNegativeButton("Zrušit", null).show();
    }

    private Button btn(String label, final Runnable r) {
        Button b = new Button(this); b.setText(label);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(dp(92), -2); lp.topMargin = dp(4);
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
            if (e.getAction() == MotionEvent.ACTION_DOWN && depth != null) {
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
                if (tapX >= 0 && !showRaw) {
                    pt.setColor(0xFFFFFF00); pt.setStyle(Paint.Style.STROKE); pt.setStrokeWidth(dp(2));
                    float cx = ox + tapX * sc, cy = oy + tapY * sc; cv.drawCircle(cx, cy, dp(7), pt);
                    pt.setStyle(Paint.Style.FILL); pt.setTextSize(dp(14));
                    String m = tapDepthM > 0 ? String.format(java.util.Locale.US, "%.2f m", tapDepthM) : "–";
                    cv.drawText(m, cx + dp(10), cy, pt);
                }
            }
            info.setText(buildInfo());
        }
    }

    private String buildInfo() {
        StringBuilder s = new StringBuilder();
        s.append("STEREO HLOUBKA   ").append(String.format(java.util.Locale.US, "%.1f fps", lastFps)).append('\n');
        s.append("L ").append(leftIp.isEmpty() ? "–" : leftIp).append("   R ").append(rightIp.isEmpty() ? "–" : rightIp).append('\n');
        s.append("báze ").append(baselineMm).append(" mm   ohnisko ").append((int) focalPx).append(" px   disp ").append(maxDisp).append("   procW ").append(procW);
        if (showRaw) s.append("\n[náhled L | R]");
        if (note.length() > 0) s.append('\n').append(note);
        return s.toString();
    }
}
