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
import android.view.View;
import android.view.Window;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * GPS / telemetrie logger: zobrazi zaznam, ktery na pozadi stahuje RadioLogSync (ModuleService) z base station a uklada do
 * MAROS/logs/<uzel>_<datum>.csv. Trasa po zdrojich (base, dron ESP-NOW / radio, ELRS, Meshtastic, MeshCore, NMEA z UART) s meritkem,
 * export GPX, vymazani zaznamu v base. Pri otevrenem panelu se stahuje kazde 2 s.
 */
public class LogActivity extends Activity {
    private final Handler h = new Handler();
    private float d; private TextView head; private Track track; private RadioLogSync sync; private String ip;
    private List<RadioLogSync.P> pts = new ArrayList<RadioLogSync.P>(); private List<String> srcs = new ArrayList<String>();

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        d = getResources().getDisplayMetrics().density;
        ip = getIntent().getStringExtra("ip");
        sync = RadioLogSync.get(this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = RadioNet.bar(this, "GPS logger");
        bar.addView(RadioNet.btn(this, "GPX", 0xFF2E7D32, new Runnable() { public void run() { gpx(); } }), RadioNet.fixed(this, 60));
        bar.addView(RadioNet.btn(this, "Vymazat", 0xFF8E2424, new Runnable() { public void run() { clear(); } }), RadioNet.fixed(this, 76));
        bar.addView(RadioNet.btn(this, "Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), RadioNet.fixed(this, 60));
        root.addView(bar);
        head = RadioNet.tv(this, "Hledám base station se zapnutým loggerem…", 0xFFB0BEC5, 12, false); head.setPadding((int) (10 * d), (int) (4 * d), (int) (10 * d), (int) (4 * d));
        root.addView(head);
        track = new Track(this); root.addView(track, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
    }

    @Override protected void onResume() {
        super.onResume(); sync.start(); sync.setFast(true);
        sync.onChange = new Runnable() { public void run() { h.post(refresh); } };
        h.post(refresh); h.post(tick);
    }
    @Override protected void onPause() { super.onPause(); sync.setFast(false); sync.onChange = null; h.removeCallbacks(tick); }

    private final Runnable tick = new Runnable() { public void run() { refresh.run(); h.postDelayed(this, 3000); } };

    private RadioLogSync.Base base() { if (ip != null) { RadioLogSync.Base b = sync.bases.get(ip); if (b != null) return b; } return sync.first(); }

    private final Runnable refresh = new Runnable() { public void run() {
        RadioLogSync.Base b = base();
        if (b == null) { head.setText("Hledám base station se zapnutým loggerem… (v panelu Komunikace přidej slot GPS logger)"); return; }
        pts = b.snapshot(); synchronized (b) { srcs = new ArrayList<String>(b.srcs); }
        StringBuilder s = new StringBuilder();
        long ago = (System.currentTimeMillis() - b.lastRx) / 1000;
        s.append(b.on ? "Záznam běží" : "Logger v base vypnutý").append(" · ").append(b.node).append(" · v base ").append(b.total).append(" bodů · v telefonu ").append(pts.size())
                .append(b.lastRx > 0 && ago > 30 ? " · base neodpovídá " + RadioNet.age(ago) : "");
        File f = b.csvFile(); if (f != null) s.append("\nUkládá se na pozadí do ").append(f.getAbsolutePath());
        int[] cnt = new int[srcs.size()]; for (RadioLogSync.P p : pts) if (p.src < cnt.length) cnt[p.src]++;
        for (int i = 0; i < srcs.size(); i++) s.append(i == 0 ? "\n" : " · ").append(srcs.get(i)).append(": ").append(cnt[i]);
        head.setText(s.toString()); track.invalidate();
    } };

    private void gpx() {
        RadioLogSync.Base b = base(); if (b == null || b.pts.isEmpty()) { Toast.makeText(this, "Žádné body", Toast.LENGTH_SHORT).show(); return; }
        try { File f = sync.gpx(b); Toast.makeText(this, "GPX uložen: " + f.getAbsolutePath(), Toast.LENGTH_LONG).show(); }
        catch (Exception e) { Toast.makeText(this, "GPX: " + e.getMessage(), Toast.LENGTH_LONG).show(); }
    }

    private void clear() {
        final RadioLogSync.Base b = base(); if (b == null) return;
        new AlertDialog.Builder(this).setTitle("Vymazat záznam v base?").setMessage("Body uložené v telefonu (CSV) zůstanou.")
                .setPositiveButton("Vymazat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { sync.clear(b.ip); refresh.run(); } })
                .setNegativeButton("Zrušit", null).show();
    }

    static final int[] COL = { 0xFFFFB74D, 0xFF4FC3F7, 0xFFE57373, 0xFF81C784, 0xFFBA68C8, 0xFFFFF176, 0xFF4DB6AC, 0xFFF06292, 0xFF90A4AE };
    final class Track extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        Track(Context c) { super(c); }
        @Override protected void onDraw(Canvas cv) {
            int w = getWidth(), hh = getHeight(); cv.drawColor(0xFF0F161D);
            p.setColor(0xFF607D8B); p.setTextSize(12 * d);
            if (pts.isEmpty()) { cv.drawText("Trasa se zobrazí po prvních bodech.", 16 * d, 30 * d, p); return; }
            double la0 = 90, la1 = -90, lo0 = 180, lo1 = -180;
            for (RadioLogSync.P q : pts) { la0 = Math.min(la0, q.lat); la1 = Math.max(la1, q.lat); lo0 = Math.min(lo0, q.lon); lo1 = Math.max(lo1, q.lon); }
            double kx = Math.cos(Math.toRadians((la0 + la1) / 2)) * 111320, ky = 110540;
            double wm = Math.max(20, (lo1 - lo0) * kx), hm = Math.max(20, (la1 - la0) * ky), sc = Math.min((w - 40 * d) / wm, (hh - 50 * d) / hm);
            double cx = (lo0 + lo1) / 2, cy = (la0 + la1) / 2;
            float[] last = new float[64]; boolean[] has = new boolean[32];
            int step = Math.max(1, pts.size() / 4000);                                    // velky zaznam: kreslit kazdy n-ty bod (plynule)
            for (int i = 0; i < pts.size(); i += step) {
                RadioLogSync.P q = pts.get(i);
                float x = (float) (w / 2 + (q.lon - cx) * kx * sc), y = (float) (hh / 2 - (q.lat - cy) * ky * sc); int s = Math.min(31, q.src);
                p.setColor(COL[s % COL.length]); p.setStrokeWidth(2 * d);
                if (has[s]) cv.drawLine(last[2 * s], last[2 * s + 1], x, y, p);
                cv.drawCircle(x, y, 2.2f * d, p); last[2 * s] = x; last[2 * s + 1] = y; has[s] = true;
            }
            for (int s = 0; s < srcs.size() && s < 32; s++) if (has[s]) { p.setColor(COL[s % COL.length]); cv.drawCircle(last[2 * s], last[2 * s + 1], 5 * d, p); }
            double bar = Math.pow(10, Math.floor(Math.log10(wm / 3))); float bl = (float) (bar * sc);
            p.setColor(Color.WHITE); p.setStrokeWidth(2 * d); cv.drawLine(16 * d, hh - 16 * d, 16 * d + bl, hh - 16 * d, p);
            cv.drawText(bar >= 1000 ? String.format(Locale.US, "%.0f km", bar / 1000) : String.format(Locale.US, "%.0f m", bar), 16 * d, hh - 22 * d, p);
            float ly = 18 * d; for (int s = 0; s < srcs.size(); s++) { p.setColor(COL[s % COL.length]); cv.drawText("● " + srcs.get(s), w - 150 * d, ly, p); ly += 16 * d; }
        }
    }
}
