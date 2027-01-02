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
import android.view.MotionEvent;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.Locale;

/**
 * Ovladac ExpressLRS: telefon -> base station (UDP 4220, op "elrs", 25 Hz) -> CRSF -> modul ELRS TX -> letadlo / auto / lod.
 * Kanaly AETR (1 kridelka / roll, 2 vyskovka / pitch, 3 plyn, 4 smerovka / yaw), 5 = AUX1 zapnuti (ARM), 6-8 = prepinace AUX2-4.
 * Leva packa: plyn (zustava, kde ji nechas) + yaw (vraci se), prava packa: pitch + roll (vraci se).
 * Bezpecnost: zapnuti jen s potvrzenim a plynem dole (kontroluje i base), po odchodu z panelu se posle vypnuti a kanaly prestanou chodit
 * -> base je za 400 ms prestane posilat a prijimac prejde do failsafe. Telemetrie z modulu: spojeni, baterie, GPS, postoj, rezim.
 */
public class ElrsActivity extends Activity implements RadioNet.Listener {
    private final Handler h = new Handler();
    private RadioNet net; private String ip, node; private int slot;
    private float d;
    private final int[] ch = new int[16];
    private boolean arm, active = true; private final int[] aux = { 1000, 1000, 1000 };
    private Stick left, right; private TextView tel, state; private Button armBtn; private final Button[] auxBtn = new Button[3];
    private long lastRx;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        ip = getIntent().getStringExtra("ip"); node = getIntent().getStringExtra("node"); slot = getIntent().getIntExtra("slot", 0);
        for (int i = 0; i < 16; i++) ch[i] = 1500; ch[2] = 988; ch[4] = 988;
        net = new RadioNet(h, this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = RadioNet.bar(this, "ExpressLRS · " + (node != null ? node : "?") + " · slot " + (slot + 1));
        bar.addView(RadioNet.btn(this, "Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), RadioNet.fixed(this, 70));
        root.addView(bar);
        state = RadioNet.tv(this, "Připojuji…", 0xFFFFB74D, 13, true); state.setPadding((int) (10 * d), (int) (4 * d), (int) (10 * d), 0); root.addView(state);
        tel = RadioNet.tv(this, "", 0xFFCFD8DC, 12, false); tel.setPadding((int) (10 * d), 0, (int) (10 * d), (int) (4 * d)); root.addView(tel);
        LinearLayout sw = new LinearLayout(this);
        armBtn = RadioNet.btn(this, "ZAPNOUT (ARM)", 0xFF37474F, new Runnable() { public void run() { toggleArm(); } });
        sw.addView(armBtn, RadioNet.wl(this));
        for (int i = 0; i < 3; i++) {
            final int k = i;
            auxBtn[i] = RadioNet.btn(this, "AUX" + (i + 2) + ": 1000", 0xFF263340, new Runnable() { public void run() { aux[k] = aux[k] >= 2000 ? 1000 : aux[k] + 500; auxBtn[k].setText("AUX" + (k + 2) + ": " + aux[k]); } });
            sw.addView(auxBtn[i], RadioNet.wl(this));
        }
        root.addView(sw, new LinearLayout.LayoutParams(-1, (int) (50 * d)));
        LinearLayout sticks = new LinearLayout(this);
        left = new Stick(this, true); right = new Stick(this, false);
        LinearLayout.LayoutParams sp = new LinearLayout.LayoutParams(0, -1, 1); sp.setMargins((int) (6 * d), (int) (6 * d), (int) (6 * d), (int) (6 * d));
        sticks.addView(left, sp); sticks.addView(right, new LinearLayout.LayoutParams(sp));
        root.addView(sticks, new LinearLayout.LayoutParams(-1, 0, 1));
        root.addView(RadioNet.tv(this, "Levá: plyn (zůstává) + směrovka · pravá: výškovka + křidélka. Bez telefonu base kanály neposílá (failsafe přijímače).", 0xFF607D8B, 11, false));
        setContentView(root);
    }

    @Override protected void onResume() { super.onResume(); active = true; net.start(); h.post(tick); }
    @Override protected void onPause() {
        super.onPause(); arm = false; send();                                     // vypnout a prestat posilat (base -> failsafe za 400 ms)
        active = false; h.removeCallbacks(tick); h.postDelayed(new Runnable() { public void run() { net.stop(); } }, 300);
    }

    private final Runnable tick = new Runnable() { public void run() { if (!active) return; send(); updateState(); h.postDelayed(this, 40); } };

    private void send() {
        ch[0] = us(right.x); ch[1] = us(-right.y); ch[2] = (int) Math.round(988 + (1 - (left.y + 1) / 2) * 1024); ch[3] = us(left.x);
        ch[4] = arm ? 2012 : 988; for (int i = 0; i < 3; i++) ch[5 + i] = aux[i];
        try {
            JSONObject o = RadioNet.slot(slot); JSONArray a = new JSONArray(); for (int v : ch) a.put(v); o.put("ch", a).put("arm", arm ? 1 : 0);
            net.send(ip, "elrs", o);
        } catch (Exception ignored) { }
    }
    private static int us(float v) { return (int) Math.round(1500 + Math.max(-1, Math.min(1, v)) * 512); }

    private void toggleArm() {
        if (arm) { arm = false; armBtn.setText("ZAPNOUT (ARM)"); armBtn.setBackgroundColor(0xFF37474F); return; }
        if (ch[2] > 1050) { Toast.makeText(this, "Nejdřív stáhni plyn úplně dolů", Toast.LENGTH_LONG).show(); return; }
        new AlertDialog.Builder(this).setTitle("Zapnout motory?").setMessage("AUX1 přejde na 2012 µs. Ověř, že je model zajištěný, vrtule volné a nikdo v jejich dosahu.")
                .setPositiveButton("Zapnout", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { arm = true; armBtn.setText("VYPNOUT"); armBtn.setBackgroundColor(0xFFC62828); } })
                .setNegativeButton("Zrušit", null).show();
    }

    private void updateState() {
        if (SystemClock.uptimeMillis() - lastRx > 1500) { state.setText("Base neodpovídá (Wi-Fi, IP " + ip + ")"); state.setTextColor(0xFFEF5350); }
    }

    @Override public void onMsg(String from, JSONObject o) {
        if (!"elrs".equals(o.optString("maros")) || o.optInt("slot", -1) != slot) return;
        lastRx = SystemClock.uptimeMillis();
        if (o.has("err")) { state.setText(o.optString("err")); return; }
        boolean armed = o.optBoolean("armed");
        if (arm && !armed) { arm = false; armBtn.setText("ZAPNOUT (ARM)"); armBtn.setBackgroundColor(0xFF37474F); }
        state.setText((armed ? "ZAPNUTO · " : "") + o.optString("note") + String.format(Locale.US, " · odesláno %d rámců (%d Hz)", o.optLong("sent"), o.optInt("rate")));
        state.setTextColor(armed ? 0xFFEF5350 : 0xFFA5D6A7);
        StringBuilder s = new StringBuilder();
        JSONObject l = o.optJSONObject("link"), bt = o.optJSONObject("bat"), g = o.optJSONObject("gps"), at = o.optJSONObject("att");
        if (l != null && l.optLong("age", -1) >= 0 && l.optLong("age") < 3000)
            s.append(String.format(Locale.US, "Spojení: LQ %d %% · RSSI %d / %d dBm · SNR %d · výkon %d mW · zpět LQ %d %%, RSSI %d dBm", l.optInt("lq"), l.optInt("r1"), l.optInt("r2"), l.optInt("snr"), l.optInt("pw"), l.optInt("dlq"), l.optInt("dr")));
        else s.append("Spojení: modul nehlásí telemetrii (zkontroluj CRSF, rychlost a vazbu)");
        if (bt != null && bt.optLong("age", -1) >= 0) s.append(String.format(Locale.US, "\nBaterie: %.1f V · %.1f A · %d mAh · %d %%", bt.optDouble("v"), bt.optDouble("a"), bt.optLong("mah"), bt.optInt("pct")));
        if (g != null && g.optLong("age", -1) >= 0) s.append(String.format(Locale.US, "\nGPS: %.6f, %.6f · %.1f km/h · kurz %.0f° · %d m · %d družic", g.optDouble("lat"), g.optDouble("lon"), g.optDouble("kmh"), g.optDouble("hdg"), g.optInt("alt"), g.optInt("sats")));
        if (at != null && at.optLong("age", -1) >= 0) s.append(String.format(Locale.US, "\nPostoj: klopení %.1f° · náklon %.1f° · kurz %.0f°", at.optDouble("p"), at.optDouble("r"), at.optDouble("y")));
        if (o.optString("fm").length() > 0) s.append("\nRežim: ").append(o.optString("fm"));
        JSONArray c = o.optJSONArray("ch"); if (c != null) { s.append("\nKanály:"); for (int i = 0; i < c.length(); i++) s.append(' ').append(c.optInt(i)); }
        tel.setText(s.toString());
    }

    /** Virtualni packa: x, y -1..1; throttle = svisla osa leve packy se nevraci. */
    static final class Stick extends View {
        float x, y; final boolean throttle; final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG); int pid = -1;
        Stick(Context c, boolean throttle) { super(c); this.throttle = throttle; if (throttle) y = 1; }
        @Override protected void onDraw(Canvas cv) {
            int w = getWidth(), hh = getHeight(); float r = Math.min(w, hh) / 2f - 8, cx = w / 2f, cy = hh / 2f;
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF15202A); cv.drawCircle(cx, cy, r, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2); p.setColor(0xFF37474F); cv.drawCircle(cx, cy, r, p); cv.drawLine(cx - r, cy, cx + r, cy, p); cv.drawLine(cx, cy - r, cx, cy + r, p);
            p.setStyle(Paint.Style.FILL); p.setColor(throttle ? 0xFFFFB74D : 0xFF4FC3F7); cv.drawCircle(cx + x * r, cy + y * r, r * 0.18f, p);
            p.setColor(0xFF90A4AE); p.setTextSize(r * 0.12f); cv.drawText(throttle ? "plyn / směrovka" : "výškovka / křidélka", cx - p.measureText(throttle ? "plyn / směrovka" : "výškovka / křidélka") / 2, cy - r - r * 0.06f, p);
        }
        @Override public boolean onTouchEvent(MotionEvent e) {
            int a = e.getAction() & MotionEvent.ACTION_MASK, idx = (e.getAction() & MotionEvent.ACTION_POINTER_INDEX_MASK) >> MotionEvent.ACTION_POINTER_INDEX_SHIFT;
            if (a == MotionEvent.ACTION_DOWN || a == MotionEvent.ACTION_POINTER_DOWN) { pid = e.getPointerId(idx); }
            int i = pid >= 0 ? e.findPointerIndex(pid) : -1;
            if (i >= 0 && (a == MotionEvent.ACTION_DOWN || a == MotionEvent.ACTION_POINTER_DOWN || a == MotionEvent.ACTION_MOVE)) {
                float r = Math.min(getWidth(), getHeight()) / 2f - 8;
                x = Math.max(-1, Math.min(1, (e.getX(i) - getWidth() / 2f) / r)); y = Math.max(-1, Math.min(1, (e.getY(i) - getHeight() / 2f) / r)); invalidate();
            }
            if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_CANCEL || (a == MotionEvent.ACTION_POINTER_UP && e.getPointerId(idx) == pid)) { pid = -1; x = 0; if (!throttle) y = 0; invalidate(); }
            return true;
        }
    }
}
