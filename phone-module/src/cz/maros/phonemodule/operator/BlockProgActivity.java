package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.InputType;
import android.view.Gravity;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.HorizontalScrollView;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;

/**
 * Blokové programování robota (NAV PROG z kokpitu) v operátorské aplikaci. Program = sekvence dlaždic: VPŘED / VZAD
 * o X cm, OTOČ VLEVO / VPRAVO 90°. Náhled kreslí dráhu, SIM ji jen animuje, RUN ji provede na robotovi: každou dlaždici
 * pošle jako POST /api/chassis/move (a=° po směru hodin, d=mm vpřed, enc=1) a počká na dokončení ze stavu "mv"
 * [stav,výsledek,id] v /api/chassis; STOP pošle abort. Sekvence se ukládá do nastavení (přežije restart).
 * Adresu robota (modulu) dostane přes Intent extra "urls" (stejně jako Vize).
 */
public class BlockProgActivity extends Activity {
    private static final int FWD = 0, BACK = 1, LEFT90 = 2, RIGHT90 = 3, MAXN = 16;
    private static final String[] GLYPH = { "↑", "↓", "↰", "↱" };

    private SharedPreferences prefs;
    private final Handler h = new Handler();
    private String base = "";
    private final byte[] blocks = new byte[MAXN];
    private final int[] cm = new int[MAXN];
    private int count = 0, sel = -1, stepCm = 25;
    private volatile boolean runningSeq = false, stopReq = false;
    private volatile int runCursor = -1;
    private volatile String note = "";
    private PathView path;
    private LinearLayout strip;
    private TextView info;
    // simulace
    private volatile boolean simOn = false; private volatile float simFrac = 0; private volatile int simIdx = 0;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        prefs = getSharedPreferences("maros", Context.MODE_PRIVATE);
        String[] urls = getIntent().getStringArrayExtra("urls");
        if (urls != null && urls.length > 0) base = urls[0];
        stepCm = prefs.getInt("bp.step", 25);
        load();

        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);

        info = new TextView(this); info.setTextColor(0xFFCfe3ff); info.setTextSize(13); info.setPadding(dp(10), dp(8), dp(10), dp(6));
        root.addView(info);

        path = new PathView(this);
        root.addView(path, new LinearLayout.LayoutParams(-1, 0, 1f));

        HorizontalScrollView hs = new HorizontalScrollView(this); hs.setBackgroundColor(0xFF121922);
        strip = new LinearLayout(this); strip.setOrientation(LinearLayout.HORIZONTAL); strip.setPadding(dp(6), dp(6), dp(6), dp(6));
        hs.addView(strip); root.addView(hs, new LinearLayout.LayoutParams(-1, dp(64)));

        LinearLayout r1 = row();
        r1.addView(btn("↑ Vpřed", 0xFF2E7D32, new Runnable() { public void run() { add(FWD); } }));
        r1.addView(btn("↓ Vzad", 0xFF2E7D32, new Runnable() { public void run() { add(BACK); } }));
        r1.addView(btn("↰ Vlevo", 0xFF1565C0, new Runnable() { public void run() { add(LEFT90); } }));
        r1.addView(btn("↱ Vpravo", 0xFF1565C0, new Runnable() { public void run() { add(RIGHT90); } }));
        root.addView(r1);

        LinearLayout r2 = row();
        r2.addView(btn("Krok " + stepCm, 0xFF455A64, new Runnable() { public void run() { stepDialog(); } }));
        r2.addView(btn("Uprav", 0xFF455A64, new Runnable() { public void run() { editSel(); } }));
        r2.addView(btn("Smaž", 0xFF5D4037, new Runnable() { public void run() { delSel(); } }));
        r2.addView(btn("Vyčisti", 0xFF5D4037, new Runnable() { public void run() { clearAll(); } }));
        root.addView(r2);

        LinearLayout r3 = row();
        r3.addView(btn("SIM", 0xFF00838F, new Runnable() { public void run() { startSim(); } }));
        r3.addView(btn("RUN", 0xFFEF6C00, new Runnable() { public void run() { confirmRun(); } }));
        r3.addView(btn("STOP", 0xFFC62828, new Runnable() { public void run() { stopRun(); } }));
        r3.addView(btn("Zpět", 0xFF263340, new Runnable() { public void run() { finish(); } }));
        root.addView(r3);

        setContentView(root);
        rebuildStrip();
        refresh();
    }

    @Override protected void onPause() { super.onPause(); stopReq = true; }

    // ------------------------------------------------------------ editace
    private void add(int type) {
        if (count >= MAXN) { toast("Max " + MAXN + " bloků"); return; }
        int at = (sel >= 0 && sel < count) ? sel + 1 : count;
        for (int i = count; i > at; i--) { blocks[i] = blocks[i - 1]; cm[i] = cm[i - 1]; }
        blocks[at] = (byte) type; cm[at] = (type == FWD || type == BACK) ? stepCm : 0; count++;
        sel = at; save(); rebuildStrip(); refresh();
    }
    private void delSel() {
        if (sel < 0 || sel >= count) { toast("Vyber dlaždici"); return; }
        for (int i = sel; i < count - 1; i++) { blocks[i] = blocks[i + 1]; cm[i] = cm[i + 1]; }
        count--; if (sel >= count) sel = count - 1; save(); rebuildStrip(); refresh();
    }
    private void clearAll() {
        new AlertDialog.Builder(this).setTitle("Vyčistit program?").setPositiveButton("Ano", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface d, int w) { count = 0; sel = -1; save(); rebuildStrip(); refresh(); }
        }).setNegativeButton("Ne", null).show();
    }
    private void editSel() {
        if (sel < 0 || sel >= count) { toast("Vyber dlaždici"); return; }
        if (blocks[sel] != FWD && blocks[sel] != BACK) { toast("Otočka nemá vzdálenost"); return; }
        numDialog("Vzdálenost [cm]", cm[sel], new IntSet() { public void set(int v) { cm[sel] = Math.max(1, Math.min(2000, v)); save(); rebuildStrip(); refresh(); } });
    }
    private void stepDialog() {
        numDialog("Výchozí krok [cm]", stepCm, new IntSet() { public void set(int v) { stepCm = Math.max(1, Math.min(2000, v)); prefs.edit().putInt("bp.step", stepCm).commit(); rebuildStrip(); refresh(); } });
    }

    // ------------------------------------------------------------ simulace
    private void startSim() {
        if (count == 0) { toast("Prázdný program"); return; }
        simOn = true; simIdx = 0; simFrac = 0;
        h.removeCallbacks(simTick); h.post(simTick);
    }
    private final Runnable simTick = new Runnable() { public void run() {
        if (!simOn) return;
        simFrac += 0.08f;
        if (simFrac >= 1f) { simFrac = 0; simIdx++; if (simIdx >= count) { simOn = false; path.postInvalidate(); return; } }
        path.postInvalidate();
        h.postDelayed(this, 40);
    } };

    // ------------------------------------------------------------ provádění na robotovi
    private void confirmRun() {
        if (count == 0) { toast("Prázdný program"); return; }
        if (base.length() == 0) { toast("Není vybraný modul robota"); return; }
        if (runningSeq) { toast("Už běží"); return; }
        new AlertDialog.Builder(this).setTitle("Spustit na robotovi?")
            .setMessage(count + " bloků. Robot se opravdu rozjede. STOP ho kdykoli zastaví.")
            .setPositiveButton("RUN", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) { runSeq(); } })
            .setNegativeButton("Zrušit", null).show();
    }
    private void stopRun() {
        stopReq = true;
        if (base.length() > 0) new Thread(new Runnable() { public void run() { postSync(base, "/api/chassis/move", "abort=1", 3000); } }, "bp-abort").start();
        note = "STOP"; refresh();
    }
    private void runSeq() {
        runningSeq = true; stopReq = false;
        new Thread(new Runnable() { public void run() {
            try {
                for (int i = 0; i < count && !stopReq; i++) {
                    runCursor = i; postUi();
                    int type = blocks[i]; int dcm = cm[i];
                    double a = 0, d = 0;
                    if (type == FWD) d = dcm * 10.0;
                    else if (type == BACK) d = -dcm * 10.0;
                    else if (type == LEFT90) a = -90.0;
                    else if (type == RIGHT90) a = 90.0;
                    note = "Blok " + (i + 1) + "/" + count + ": " + GLYPH[type] + (d != 0 ? " " + dcm + " cm" : " 90°"); postUi();
                    String resp = postSync(base, "/api/chassis/move", "a=" + a + "&d=" + d + "&v=200&enc=1", 8000);
                    if (resp == null) { note = "Chyba: modul neodpovídá"; break; }
                    int id = -1; try { id = new JSONObject(resp).optInt("id", -1); } catch (Exception e) { }
                    if (!waitMove(id, estMs(a, d))) { if (!stopReq) note = "Blok " + (i + 1) + " nedokončen"; break; }
                }
            } catch (Throwable t) { note = "Chyba: " + t; }
            runningSeq = false; runCursor = -1; postUi();
        } }, "bp-run").start();
    }
    /** Čeká na dokončení pohybu: stav "mv" [stav,výsledek,id] v /api/chassis; stav 0 = hotovo. Fallback: čas. */
    private boolean waitMove(int id, long estMs) {
        long t0 = SystemClock.uptimeMillis(); long deadline = t0 + Math.max(2500, estMs + 4000);
        boolean sawMvField = false;
        while (!stopReq && SystemClock.uptimeMillis() < deadline) {
            String s = getSync(base, "/api/chassis", 2500);
            if (s != null) {
                try {
                    JSONObject o = new JSONObject(s);
                    JSONObject ch = o.optJSONObject("chassis"); if (ch == null) ch = o;
                    JSONArray mv = ch.optJSONArray("mv");
                    if (mv != null && mv.length() >= 3) {
                        sawMvField = true;
                        int st = mv.optInt(0), mid = mv.optInt(2);
                        if (mid == id && st == 0 && SystemClock.uptimeMillis() - t0 > 400) return true;   // hotovo
                    }
                } catch (Exception e) { }
            }
            sleep(250);
        }
        if (stopReq) return false;
        // fallback bez pole "mv": když robot stav pohybu nehlásí, počkej odhadovaný čas a ber jako hotovo
        return !sawMvField;
    }
    private long estMs(double a, double d) {
        long t = 0; if (d != 0) t += (long) (Math.abs(d) / 200.0 * 1000);   // v=200 mm/s
        if (a != 0) t += (long) (Math.abs(a) / 90.0 * 2500);               // ~2,5 s / 90°
        return t;
    }

    // ------------------------------------------------------------ HTTP (synchronní, ve vlákně)
    private String postSync(String b, String path, String query, int timeoutMs) { return http(b + path, "POST", query, timeoutMs); }
    private String getSync(String b, String path, int timeoutMs) { return http(b + path, "GET", null, timeoutMs); }
    private String http(String url, String method, String query, int timeoutMs) {
        HttpURLConnection c = null;
        try {
            String u = url; if ("POST".equals(method) && query != null) u = url + "?" + query;
            c = (HttpURLConnection) new URL(u).openConnection();
            c.setRequestMethod(method); c.setConnectTimeout(timeoutMs); c.setReadTimeout(timeoutMs);
            if ("POST".equals(method)) { c.setDoOutput(true); OutputStream os = c.getOutputStream(); os.write(new byte[0]); os.close(); }
            int code = c.getResponseCode(); if (code != 200) return null;
            InputStream in = new BufferedInputStream(c.getInputStream(), 8192);
            ByteArrayOutputStream bo = new ByteArrayOutputStream(); byte[] buf = new byte[4096]; int n;
            while ((n = in.read(buf)) > 0) bo.write(buf, 0, n);
            return new String(bo.toByteArray(), "UTF-8");
        } catch (Exception e) { return null; } finally { if (c != null) try { c.disconnect(); } catch (Exception ignored) { } }
    }

    // ------------------------------------------------------------ persistence
    private void load() {
        try {
            JSONArray a = new JSONArray(prefs.getString("bp.prog", "[]"));
            count = 0;
            for (int i = 0; i < a.length() && count < MAXN; i++) { JSONObject o = a.getJSONObject(i); blocks[count] = (byte) o.optInt("t", FWD); cm[count] = o.optInt("cm", stepCm); count++; }
        } catch (Exception e) { count = 0; }
    }
    private void save() {
        try {
            JSONArray a = new JSONArray();
            for (int i = 0; i < count; i++) { JSONObject o = new JSONObject(); o.put("t", blocks[i]); o.put("cm", cm[i]); a.put(o); }
            prefs.edit().putString("bp.prog", a.toString()).commit();
        } catch (Exception e) { }
    }

    // ------------------------------------------------------------ UI
    private void rebuildStrip() {
        strip.removeAllViews();
        for (int i = 0; i < count; i++) {
            final int idx = i;
            TextView t = new TextView(this);
            String lab = GLYPH[blocks[i]] + ((blocks[i] == FWD || blocks[i] == BACK) ? "\n" + cm[i] : "\n90°");
            t.setText(lab); t.setGravity(Gravity.CENTER); t.setTextColor(0xFFFFFFFF); t.setTextSize(15);
            t.setBackgroundColor(i == sel ? 0xFF0E639C : 0xFF26333F);
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(dp(48), dp(48)); lp.rightMargin = dp(5); t.setLayoutParams(lp);
            t.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { sel = idx; rebuildStrip(); refresh(); } });
            strip.addView(t);
        }
    }
    private void refresh() { info.setText(infoText()); path.postInvalidate(); }
    private void postUi() { h.post(new Runnable() { public void run() { rebuildStrip(); refresh(); } }); }
    private String infoText() {
        StringBuilder s = new StringBuilder("BLOKOVÝ PROGRAM (NAV PROG)   bloků ").append(count).append("/").append(MAXN);
        s.append("\nrobot: ").append(base.length() == 0 ? "– (vyber modul v operátoru)" : base);
        if (runningSeq) s.append("\n▶ běží blok ").append(runCursor + 1);
        if (note.length() > 0) s.append("\n").append(note);
        return s.toString();
    }

    private interface IntSet { void set(int v); }
    private void numDialog(String title, int cur, final IntSet cb) {
        final EditText e = new EditText(this); e.setInputType(InputType.TYPE_CLASS_NUMBER); e.setText(String.valueOf(cur));
        new AlertDialog.Builder(this).setTitle(title).setView(cz.maros.phonemodule.compat.Look.pad(e))
            .setPositiveButton("OK", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) { try { cb.set(Integer.parseInt(e.getText().toString().trim())); } catch (Exception ex) { toast("Neplatné číslo"); } } })
            .setNegativeButton("Zrušit", null).show();
    }
    private LinearLayout row() { LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.HORIZONTAL); l.setPadding(dp(4), dp(2), dp(4), dp(2)); return l; }
    private Button btn(String label, int color, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(label); b.setTextColor(0xFFFFFFFF); b.setBackgroundColor(color);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, -2, 1f); lp.leftMargin = dp(3); lp.rightMargin = dp(3); b.setLayoutParams(lp);
        return b;
    }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_SHORT).show(); }
    private int dp(int v) { return (int) (v * getResources().getDisplayMetrics().density + 0.5f); }
    private void sleep(long ms) { try { Thread.sleep(ms); } catch (InterruptedException e) { } }

    // ------------------------------------------------------------ náhled dráhy
    private final class PathView extends View {
        private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        PathView(Context c) { super(c); }
        @Override protected void onDraw(Canvas cv) {
            cv.drawColor(0xFF0B1015);
            if (count == 0) { p.setColor(0xFF607D8B); p.setTextSize(dp(15)); cv.drawText("Přidej bloky tlačítky níže", dp(16), getHeight() / 2f, p); return; }
            // spočítej dráhu (x vpřed+, mapuj do canvasu), najdi rozsah
            int steps = simOn ? simIdx + 1 : count;
            float x = 0, y = 0, yaw = 0; float minx = 0, maxx = 0, miny = 0, maxy = 0;
            float[] xs = new float[count + 1], ys = new float[count + 1]; xs[0] = 0; ys[0] = 0;
            for (int i = 0; i < count; i++) {
                float frac = (simOn && i == simIdx) ? simFrac : 1f;
                if (simOn && i > simIdx) frac = 0f;
                if (blocks[i] == LEFT90) yaw -= 1.5707963f * frac;
                else if (blocks[i] == RIGHT90) yaw += 1.5707963f * frac;
                else { float dd = cm[i] * 0.01f * frac * (blocks[i] == BACK ? -1 : 1); x += (float) Math.sin(yaw) * dd; y += (float) Math.cos(yaw) * dd; }
                xs[i + 1] = x; ys[i + 1] = y;
                if (x < minx) minx = x; if (x > maxx) maxx = x; if (y < miny) miny = y; if (y > maxy) maxy = y;
            }
            float spanx = Math.max(0.5f, maxx - minx), spany = Math.max(0.5f, maxy - miny);
            float pad = dp(30); float sc = Math.min((getWidth() - 2 * pad) / spanx, (getHeight() - 2 * pad) / spany);
            float ox = getWidth() / 2f - (minx + maxx) / 2f * sc, oy = getHeight() / 2f + (miny + maxy) / 2f * sc;
            // čára dráhy (y nahoru = -)
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(dp(3));
            for (int i = 0; i < count; i++) {
                p.setColor(i < (runCursor < 0 ? -1 : runCursor) ? 0xFF4CAF50 : (i == runCursor ? 0xFFFFB300 : 0xFF2196F3));
                cv.drawLine(ox + xs[i] * sc, oy - ys[i] * sc, ox + xs[i + 1] * sc, oy - ys[i + 1] * sc, p);
            }
            // start
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF4CAF50); cv.drawCircle(ox, oy, dp(5), p);
            // aktuální pozice (konec vykreslené části)
            int end = simOn ? Math.min(steps, count) : count;
            p.setColor(0xFFFFEB3B); cv.drawCircle(ox + xs[end] * sc, oy - ys[end] * sc, dp(6), p);
        }
    }
}
