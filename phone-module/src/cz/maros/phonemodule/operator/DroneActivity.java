package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.view.View;
import android.view.Window;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Panel Drony (Remote ID): drony v okolí base station z Bluetooth a Wi-Fi (ASTM F3411 / EU 2019/945). Seznam s ID, typem, polohou,
 * výškou, rychlostí, polohou pilota a signálem; mapka s polohou dronu, pilota a base. Data z UDP 4220 (op "rid", stránkováno).
 */
public class DroneActivity extends Activity implements RadioNet.Listener {
    private final Handler h = new Handler();
    private RadioNet net; private float d; private String ip, node;
    private TextView head; private Map map; private ScrollView sv; private LinearLayout list;
    private final List<JSONObject> drones = new ArrayList<JSONObject>();
    private double baseLat = 0, baseLon = 0; private boolean basePos = false; private long now = 0, lastRx = 0; private boolean on;
    private int pages = 1;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(android.view.WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        ip = getIntent().getStringExtra("ip"); node = getIntent().getStringExtra("node");
        net = new RadioNet(h, this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = RadioNet.bar(this, "Drony (Remote ID)");
        bar.addView(RadioNet.btn(this, "Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), RadioNet.fixed(this, 62));
        root.addView(bar);
        head = RadioNet.tv(this, ip == null ? "Hledám base…" : "Poslouchám drony…", 0xFFB0BEC5, 12, false); head.setPadding((int) (10 * d), (int) (4 * d), (int) (10 * d), (int) (4 * d)); root.addView(head);
        map = new Map(this); root.addView(map, new LinearLayout.LayoutParams(-1, 0, 1.1f));
        sv = new ScrollView(this); list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL); list.setPadding((int) (8 * d), 0, (int) (8 * d), (int) (6 * d)); sv.addView(list);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1f));
        setContentView(root);
    }
    @Override protected void onResume() { super.onResume(); net.start(); h.post(tick); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(tick); net.stop(); }

    private final Runnable tick = new Runnable() { public void run() {
        if (ip == null) net.send(null, "get");
        else for (int p = 0; p < pages; p++) { JSONObject o = new JSONObject(); try { o.put("page", p); } catch (Exception ignored) { } net.send(ip, "rid", o); }
        if (ip != null && SystemClock.uptimeMillis() - lastRx > 5000 && lastRx > 0) head.setText("Base neodpovídá");
        h.postDelayed(this, 1500);
    } };

    @Override public void onMsg(String from, JSONObject o) {
        String m = o.optString("maros");
        if (ip == null && "radioNode".equals(m) && o.optBoolean("base")) { ip = from; node = o.optString("node"); return; }
        if (!"rid".equals(m) || (ip != null && !ip.equals(from))) return;
        lastRx = SystemClock.uptimeMillis(); on = o.optBoolean("on"); now = o.optLong("now");
        int total = o.optInt("total"); pages = Math.max(1, (total + 3) / 4);
        JSONArray pos = o.optJSONArray("pos"); if (pos != null && pos.length() == 2) { baseLat = pos.optDouble(0); baseLon = pos.optDouble(1); basePos = true; }
        JSONArray a = o.optJSONArray("drones"); if (a == null) return;
        int page = o.optInt("page");
        if (page == 0) drones.clear();
        for (int i = 0; i < a.length(); i++) { JSONObject x = a.optJSONObject(i); if (x != null) merge(x); }
        render();
    }
    private void merge(JSONObject x) { String mac = x.optString("mac"); for (int i = 0; i < drones.size(); i++) if (drones.get(i).optString("mac").equals(mac)) { drones.set(i, x); return; } drones.add(x); }

    private void render() {
        head.setText((on ? "Poslouchám " : "Slot Remote ID vypnutý · ") + "dronů v dosahu: " + drones.size() + (basePos ? "" : " · base nezná svou polohu (vzdálenosti nelze spočítat)"));
        list.removeAllViews();
        for (JSONObject x : drones) {
            LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); cz.maros.phonemodule.compat.Look.card(c); c.setPadding((int) (8 * d), (int) (5 * d), (int) (8 * d), (int) (5 * d));
            String id = x.optString("id"); if (id.length() == 0) id = x.optString("mac");
            c.addView(RadioNet.tv(this, "✈ " + id + " · " + x.optString("ua") + (x.optString("st").length() > 0 ? " · " + x.optString("st") : ""), 0xFFECEFF1, 14, true));
            StringBuilder s = new StringBuilder();
            if (x.optBoolean("pos")) {
                s.append(String.format(Locale.US, "%.6f, %.6f · %.0f m MSL · %.1f m/s · %.0f°", x.optDouble("lat"), x.optDouble("lon"), x.optDouble("alt"), x.optDouble("spd"), x.optDouble("dir")));
                if (basePos) s.append(" · ").append(dist(baseLat, baseLon, x.optDouble("lat"), x.optDouble("lon")));
            } else s.append("bez polohy");
            c.addView(RadioNet.tv(this, s.toString(), 0xFFB0BEC5, 12, false));
            StringBuilder s2 = new StringBuilder();
            if (x.optBoolean("opPos")) s2.append(String.format(Locale.US, "pilot %.6f, %.6f", x.optDouble("oplat"), x.optDouble("oplon")));
            if (x.optString("op").length() > 0) s2.append(s2.length() > 0 ? " · " : "").append("operátor ").append(x.optString("op"));
            s2.append(s2.length() > 0 ? " · " : "").append(x.optString("via")).append(" ").append(x.optInt("rssi")).append(" dBm · před ").append(x.optLong("age") / 1000).append(" s");
            c.addView(RadioNet.tv(this, s2.toString(), 0xFF80CBC4, 12, false));
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.topMargin = (int) (5 * d); list.addView(c, lp);
        }
        map.invalidate();
    }
    private String dist(double la1, double lo1, double la2, double lo2) {
        double kx = Math.cos(Math.toRadians(la1)) * 111320, dy = (la2 - la1) * 110540, dx = (lo2 - lo1) * kx, m = Math.sqrt(dx * dx + dy * dy);
        double br = (Math.toDegrees(Math.atan2(dx, dy)) + 360) % 360;
        return (m >= 1000 ? String.format(Locale.US, "%.1f km", m / 1000) : String.format(Locale.US, "%.0f m", m)) + String.format(Locale.US, " %.0f° od base", br);
    }

    final class Map extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        Map(Context c) { super(c); }
        @Override protected void onDraw(Canvas cv) {
            int w = getWidth(), hh = getHeight(); cv.drawColor(0xFF0F161D);
            List<double[]> pts = new ArrayList<double[]>();
            if (basePos) pts.add(new double[] { baseLat, baseLon });
            for (JSONObject x : drones) { if (x.optBoolean("pos")) pts.add(new double[] { x.optDouble("lat"), x.optDouble("lon") }); if (x.optBoolean("opPos")) pts.add(new double[] { x.optDouble("oplat"), x.optDouble("oplon") }); }
            if (pts.isEmpty()) { p.setColor(0xFF607D8B); p.setTextSize(13 * d); cv.drawText("Žádná poloha k zobrazení.", 16 * d, 30 * d, p); return; }
            double la0 = 90, la1 = -90, lo0 = 180, lo1 = -180;
            for (double[] q : pts) { la0 = Math.min(la0, q[0]); la1 = Math.max(la1, q[0]); lo0 = Math.min(lo0, q[1]); lo1 = Math.max(lo1, q[1]); }
            double cla = (la0 + la1) / 2, clo = (lo0 + lo1) / 2, kx = Math.cos(Math.toRadians(cla)) * 111320, ky = 110540;
            double wm = Math.max(50, (lo1 - lo0) * kx), hm = Math.max(50, (la1 - la0) * ky), sc = Math.min((w - 50 * d) / wm, (hh - 40 * d) / hm);
            if (basePos) { float bx = (float) (w / 2 + (baseLon - clo) * kx * sc), by = (float) (hh / 2 - (baseLat - cla) * ky * sc); p.setColor(0xFF4FC3F7); cv.drawRect(bx - 5 * d, by - 5 * d, bx + 5 * d, by + 5 * d, p); p.setTextSize(11 * d); cv.drawText("base", bx + 6 * d, by, p); }
            for (JSONObject x : drones) {
                if (x.optBoolean("pos")) {
                    float dx = (float) (w / 2 + (x.optDouble("lon") - clo) * kx * sc), dyy = (float) (hh / 2 - (x.optDouble("lat") - cla) * ky * sc);
                    if (x.optBoolean("opPos")) { float ox = (float) (w / 2 + (x.optDouble("oplon") - clo) * kx * sc), oy = (float) (hh / 2 - (x.optDouble("oplat") - cla) * ky * sc); p.setColor(0xFF66BB6A); cv.drawCircle(ox, oy, 4 * d, p); p.setStrokeWidth(1); cv.drawLine(ox, oy, dx, dyy, p); }
                    p.setColor(0xFFE57373); cv.drawCircle(dx, dyy, 6 * d, p); p.setColor(Color.WHITE); p.setTextSize(11 * d);
                    String id = x.optString("id"); cv.drawText(id.length() > 0 ? id.substring(0, Math.min(10, id.length())) : x.optString("mac"), dx + 7 * d, dyy, p);
                }
            }
        }
    }
}
