package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.InputType;
import android.view.View;
import android.view.Window;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.TextView;

import org.json.JSONObject;

import java.util.Locale;

/**
 * Panel Spektrum: spektrální skener slotu base station (SPI modul měří sílu signálu po krocích). Kreslí spektrum a vodopád.
 * Perioda, rozsah a krok se nastaví z panelu; data chodí z UDP 4220 (op "spec"/"scan"), hodnota = -dBm (0..200).
 */
public class SpecActivity extends Activity implements RadioNet.Listener {
    private final Handler h = new Handler();
    private RadioNet net; private float d; private String ip, node; private int slot;
    private TextView head; private Spectrum view;
    private float start = 433, step = 0.025f; private int n = 0, chip = 0; private float rbw = 0;
    private byte[] cur = new byte[0];
    static final int WF = 90; private final byte[][] wf = new byte[WF][]; private int wfHead = 0;
    private long lastRx;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(android.view.WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        ip = getIntent().getStringExtra("ip"); node = getIntent().getStringExtra("node"); slot = getIntent().getIntExtra("slot", 0);
        net = new RadioNet(h, this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = RadioNet.bar(this, "Spektrum · " + (node != null ? node : "?"));
        bar.addView(RadioNet.btn(this, "Rozsah", 0xFF2E7D32, new Runnable() { public void run() { range(); } }), RadioNet.fixed(this, 72));
        bar.addView(RadioNet.btn(this, "Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), RadioNet.fixed(this, 62));
        root.addView(bar);
        head = RadioNet.tv(this, "Měřím…", 0xFFB0BEC5, 12, false); head.setPadding((int) (10 * d), (int) (4 * d), (int) (10 * d), (int) (4 * d)); root.addView(head);
        view = new Spectrum(this); root.addView(view, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
    }
    @Override protected void onResume() { super.onResume(); net.start(); h.post(tick); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(tick); net.stop(); }

    private final Runnable tick = new Runnable() { public void run() { net.send(ip, "spec", RadioNet.slot(slot)); if (SystemClock.uptimeMillis() - lastRx > 4000 && lastRx > 0) head.setText("Base neodpovídá"); h.postDelayed(this, 700); } };

    @Override public void onMsg(String from, JSONObject o) {
        if (!"spec".equals(o.optString("maros")) || o.optInt("slot", -1) != slot) return;
        lastRx = SystemClock.uptimeMillis();
        if (o.has("err")) { head.setText(o.optString("err")); return; }
        start = (float) o.optDouble("start"); step = (float) o.optDouble("step"); n = o.optInt("n"); chip = o.optInt("chip"); rbw = (float) o.optDouble("rbw");
        String v = o.optString("v"); byte[] a = new byte[v.length() / 2];
        for (int i = 0; i < a.length; i++) a[i] = (byte) ((hex(v.charAt(2 * i)) << 4) | hex(v.charAt(2 * i + 1)));
        cur = a; wf[wfHead] = a; wfHead = (wfHead + 1) % WF;
        int peak = 0; for (int i = 1; i < a.length; i++) if ((a[i] & 0xFF) < (a[peak] & 0xFF)) peak = i;   // nejmensi -dBm = nejsilnejsi
        float pf = start + step * peak; double pd = -(a.length > 0 ? a[peak] & 0xFF : 120);
        head.setText(String.format(Locale.US, "%s · %.3f–%.3f MHz · krok %.0f kHz · RBW %.0f kHz · vrchol %.3f MHz %.0f dBm · %d sweepů/s?", chip == 1 ? "SX128x 2,4G" : chip == 2 ? "LR11xx" : "SX126x",
                start, start + step * (n - 1), step * 1000, rbw, pf, pd, o.optInt("sweeps") % 1000));
        view.invalidate();
    }
    private static int hex(char c) { return c <= '9' ? c - '0' : (c | 32) - 'a' + 10; }

    private void range() {
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (14 * d), (int) (8 * d), (int) (14 * d), 0);
        final EditText a = ed(String.format(Locale.US, "%.3f", start)), b = ed(String.format(Locale.US, "%.3f", start + step * Math.max(0, n - 1))), st = ed(String.format(Locale.US, "%.0f", step * 1000));
        l.addView(RadioNet.tv(this, "Od [MHz]", 0xFFB0BEC5, 13, false)); l.addView(a);
        l.addView(RadioNet.tv(this, "Do [MHz]", 0xFFB0BEC5, 13, false)); l.addView(b);
        l.addView(RadioNet.tv(this, "Krok [kHz]", 0xFFB0BEC5, 13, false)); l.addView(st);
        new AlertDialog.Builder(this).setTitle("Rozsah skeneru").setView(l).setPositiveButton("Měřit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            try { JSONObject o = RadioNet.slot(slot); o.put("start", Double.parseDouble(a.getText().toString().replace(',', '.'))); o.put("stop", Double.parseDouble(b.getText().toString().replace(',', '.'))); o.put("step", Double.parseDouble(st.getText().toString().replace(',', '.'))); net.send(ip, "scan", o); for (int i = 0; i < WF; i++) wf[i] = null; } catch (Exception ignored) { }
        } }).setNegativeButton("Zrušit", null).show();
    }
    private EditText ed(String v) { EditText e = new EditText(this); e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL); e.setText(v); return e; }

    static int heat(int neg) {   // -dBm (0 silne .. 200 slabe) -> barva vodopadu
        float t = 1f - Math.min(1f, Math.max(0f, (neg - 40) / 90f));             // 40 dBm siln, 130 slab
        int r = (int) (t > 0.5 ? 255 : t * 510), g = (int) (t < 0.5 ? t * 510 : (1 - t) * 510), bl = (int) ((1 - t) * 200);
        return 0xFF000000 | (clamp(r) << 16) | (clamp(g) << 8) | clamp(bl);
    }
    static int clamp(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }

    final class Spectrum extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        Spectrum(Context c) { super(c); }
        @Override protected void onDraw(Canvas cv) {
            int w = getWidth(), hh = getHeight(); cv.drawColor(0xFF0F161D);
            if (cur.length < 2) { p.setColor(0xFF607D8B); p.setTextSize(13 * d); cv.drawText("Čekám na data skeneru…", 16 * d, 30 * d, p); return; }
            int specH = (int) (hh * 0.45f), wfH = hh - specH; float bw = (float) w / cur.length;
            // spektrum (nahore): -40 dBm nahore, -130 dBm dole
            p.setColor(0xFF1E2A33); p.setStrokeWidth(1); for (int db = 50; db <= 120; db += 10) { float y = specH * (db - 40) / 90f; cv.drawLine(0, y, w, y, p); }
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF4FC3F7);
            float px = 0, py = 0;
            for (int i = 0; i < cur.length; i++) {
                int neg = cur[i] & 0xFF; float x = i * bw, y = specH * Math.min(1f, Math.max(0f, (neg - 40) / 90f));
                if (i > 0) { p.setStrokeWidth(1.5f * d); cv.drawLine(px, py, x, y, p); } px = x; py = y;
            }
            // vodopad (dole): nejnovejsi nahore
            for (int row = 0; row < WF; row++) {
                byte[] a = wf[(wfHead - 1 - row + WF * 2) % WF]; if (a == null) continue; float y = specH + row * (float) wfH / WF;
                for (int i = 0; i < a.length; i++) { p.setColor(heat(a[i] & 0xFF)); cv.drawRect(i * bw, y, i * bw + bw + 1, y + wfH / (float) WF + 1, p); }
            }
            p.setColor(0xFF90A4AE); p.setTextSize(11 * d); cv.drawText(String.format(Locale.US, "%.1f", start), 2, specH - 2, p);
            cv.drawText(String.format(Locale.US, "%.1f MHz", start + step * (cur.length - 1)), w - 70 * d, specH - 2, p);
        }
    }
}
