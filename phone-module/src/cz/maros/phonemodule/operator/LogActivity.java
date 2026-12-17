package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.os.SystemClock;
import android.view.View;
import android.view.Window;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.TimeZone;

/**
 * GPS / telemetrie logger: stahuje body ze zaznamu base station (op "log" od poradoveho cisla; base drzi v RAM poslednich 1500 bodu)
 * a hned je uklada trvale do telefonu: MAROS/logs/<uzel>_<datum>.csv. Zobrazi trasu po zdrojich (base, dron ESP-NOW / radio, ELRS,
 * Meshtastic, MeshCore, NMEA z UART), export GPX, vymazani zaznamu v base.
 */
public class LogActivity extends Activity implements RadioNet.Listener {
    private final Handler h = new Handler();
    private RadioNet net; private float d; private String ip, node;
    private TextView head; private Track track;
    static final class P { long t, seq; double lat, lon, alt, spd; int src, sats; }
    private final List<P> pts = new ArrayList<P>(); private final List<String> srcs = new ArrayList<String>();
    private long next = 0, total = 0, lastRx; private boolean on; private File csv;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        d = getResources().getDisplayMetrics().density;
        ip = getIntent().getStringExtra("ip"); node = getIntent().getStringExtra("node");
        net = new RadioNet(h, this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = RadioNet.bar(this, "GPS logger");
        bar.addView(RadioNet.btn(this, "GPX", 0xFF2E7D32, new Runnable() { public void run() { gpx(); } }), RadioNet.fixed(this, 60));
        bar.addView(RadioNet.btn(this, "Vymazat", 0xFF8E2424, new Runnable() { public void run() { clear(); } }), RadioNet.fixed(this, 76));
        bar.addView(RadioNet.btn(this, "Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), RadioNet.fixed(this, 60));
        root.addView(bar);
        head = RadioNet.tv(this, ip == null ? "Hledám base station…" : "Stahuji záznam z " + node + "…", 0xFFB0BEC5, 12, false); head.setPadding((int) (10 * d), (int) (4 * d), (int) (10 * d), (int) (4 * d));
        root.addView(head);
        track = new Track(this); root.addView(track, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
    }

    @Override protected void onResume() { super.onResume(); net.start(); h.post(tick); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(tick); net.stop(); }

    private final Runnable tick = new Runnable() {
        public void run() {
            if (ip == null) net.send(null, "get");
            else { JSONObject o = new JSONObject(); try { o.put("since", next); } catch (Exception ignored) { } net.send(ip, "log", o); }
            if (ip != null && SystemClock.uptimeMillis() - lastRx > 5000 && lastRx > 0) head.setText("Base neodpovídá · v telefonu " + pts.size() + " bodů");
            h.postDelayed(this, 2000);
        }
    };

    @Override public void onMsg(String from, JSONObject o) {
        String m = o.optString("maros");
        if (ip == null && "radioNode".equals(m) && o.optBoolean("base")) { ip = from; node = o.optString("node"); return; }
        if (!"glog".equals(m) || (ip != null && !ip.equals(from))) return;
        lastRx = SystemClock.uptimeMillis(); on = o.optBoolean("on"); total = o.optLong("total");
        JSONArray s = o.optJSONArray("srcs"); if (s != null) { srcs.clear(); for (int i = 0; i < s.length(); i++) srcs.add(s.optString(i)); }
        if (total < next) { next = 0; pts.clear(); }                               // base restart / vymazano
        JSONArray a = o.optJSONArray("pts"); long from0 = o.optLong("from"); int added = 0;
        if (a != null) for (int i = 0; i < a.length(); i++) {
            JSONArray q = a.optJSONArray(i); if (q == null) continue;
            P p = new P(); p.seq = from0 + i; p.t = q.optLong(0); p.lat = q.optLong(1) * 1e-7; p.lon = q.optLong(2) * 1e-7; p.alt = q.optLong(3) / 100.0; p.spd = q.optInt(4) / 100.0; p.src = q.optInt(5); p.sats = q.optInt(6);
            pts.add(p); save(p); added++;
        }
        long nx = o.optLong("next", next); if (nx > next) next = nx;
        if (added > 0 && next < total) { JSONObject r = new JSONObject(); try { r.put("since", next); } catch (Exception ignored) { } net.send(ip, "log", r); }
        while (pts.size() > 20000) pts.remove(0);
        StringBuilder b = new StringBuilder();
        b.append(on ? "Záznam běží" : "Logger v base vypnutý (přidej slot GPS logger)").append(" · base ").append(total).append(" bodů · v telefonu ").append(pts.size());
        if (csv != null) b.append("\nUkládám do ").append(csv.getAbsolutePath());
        int[] cnt = new int[srcs.size()]; for (P p : pts) if (p.src < cnt.length) cnt[p.src]++;
        for (int i = 0; i < srcs.size(); i++) b.append(i == 0 ? "\n" : " · ").append(srcs.get(i)).append(": ").append(cnt[i]);
        head.setText(b.toString());
        track.invalidate();
    }

    private File dir() {
        File f = new File(Environment.getExternalStorageDirectory(), "MAROS/logs"); if (f.isDirectory() || f.mkdirs()) return f;
        File g = getExternalFilesDir("logs"); return g != null ? g : getFilesDir();
    }
    private void save(P p) {
        try {
            if (csv == null) {
                String day = new SimpleDateFormat("yyyyMMdd", Locale.US).format(new Date());
                csv = new File(dir(), (node != null ? node : "base") + "_" + day + ".csv");
                if (!csv.exists()) { FileWriter w = new FileWriter(csv, true); w.write("cas_unix,zdroj,lat,lon,vyska_m,rychlost_ms,druzice\n"); w.close(); }
            }
            FileWriter w = new FileWriter(csv, true);
            w.write(String.format(Locale.US, "%d,%s,%.7f,%.7f,%.2f,%.2f,%d\n", p.t, p.src < srcs.size() ? srcs.get(p.src) : "?", p.lat, p.lon, p.alt, p.spd, p.sats)); w.close();
        } catch (Exception e) { csv = null; }
    }

    private void gpx() {
        if (pts.isEmpty()) { Toast.makeText(this, "Žádné body", Toast.LENGTH_SHORT).show(); return; }
        try {
            SimpleDateFormat iso = new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US); iso.setTimeZone(TimeZone.getTimeZone("UTC"));
            File f = new File(dir(), (node != null ? node : "base") + "_" + new SimpleDateFormat("yyyyMMdd_HHmm", Locale.US).format(new Date()) + ".gpx");
            FileWriter w = new FileWriter(f);
            w.write("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"MAROS Phone\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n");
            for (int s = 0; s < Math.max(1, srcs.size()); s++) {
                boolean any = false; for (P p : pts) if (p.src == s) { any = true; break; } if (!any) continue;
                w.write("<trk><name>" + (s < srcs.size() ? srcs.get(s) : "?") + "</name><trkseg>\n");
                for (P p : pts) if (p.src == s) w.write(String.format(Locale.US, "<trkpt lat=\"%.7f\" lon=\"%.7f\"><ele>%.2f</ele>%s</trkpt>\n", p.lat, p.lon, p.alt, p.t > 1600000000L ? "<time>" + iso.format(new Date(p.t * 1000)) + "</time>" : ""));
                w.write("</trkseg></trk>\n");
            }
            w.write("</gpx>\n"); w.close();
            Toast.makeText(this, "GPX uložen: " + f.getAbsolutePath(), Toast.LENGTH_LONG).show();
        } catch (Exception e) { Toast.makeText(this, "GPX: " + e.getMessage(), Toast.LENGTH_LONG).show(); }
    }

    private void clear() {
        if (ip == null) return;
        new AlertDialog.Builder(this).setTitle("Vymazat záznam v base?").setMessage("Body uložené v telefonu (CSV) zůstanou.")
                .setPositiveButton("Vymazat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { net.send(ip, "logClear"); next = 0; pts.clear(); track.invalidate(); } })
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
            for (P q : pts) { la0 = Math.min(la0, q.lat); la1 = Math.max(la1, q.lat); lo0 = Math.min(lo0, q.lon); lo1 = Math.max(lo1, q.lon); }
            double kx = Math.cos(Math.toRadians((la0 + la1) / 2)) * 111320, ky = 110540;                     // m na stupen
            double wm = Math.max(20, (lo1 - lo0) * kx), hm = Math.max(20, (la1 - la0) * ky), sc = Math.min((w - 40 * d) / wm, (hh - 50 * d) / hm);
            double cx = (lo0 + lo1) / 2, cy = (la0 + la1) / 2;
            float[] last = new float[2 * 32]; boolean[] has = new boolean[32];
            for (P q : pts) {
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
