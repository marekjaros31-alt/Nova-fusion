package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Typeface;
import android.os.SystemClock;
import android.view.View;

import org.json.JSONObject;

import java.util.Locale;

/** Transparent overlay over the video: attitude line, heading, GPS, link and battery. */
public class HudView extends View {

    private final Paint txt = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint big = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint line = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint warn = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint bg = new Paint();
    private final float d;

    // data
    public volatile boolean link;
    public volatile String device = "";
    private JSONObject imu, gps, bat, wifi, cam, chassis, lidar, head, guard; private long guardAt;
    private long lidarAt;
    private final Paint dot = new Paint();
    public float leftInset, infoTop;      // infoTop = kde začínají řádky s údaji (na výšku až pod náhledy)
    public boolean mapMode;           // nativni mapa: bez horizontu a mini radaru (jsou v mape)           // misto pro sloupec tlacitek vlevo
    public float zeroRoll, zeroPitch;
    public MjpegView video;
    public volatile String toast = "";
    private long toastUntil;

    public HudView(Context c) {
        super(c);
        d = c.getResources().getDisplayMetrics().density;
        txt.setColor(Color.WHITE);
        txt.setTextSize(13 * d);
        txt.setTypeface(cz.maros.phonemodule.compat.Look.medium());
        txt.setShadowLayer(2 * d, 0, 0, Color.BLACK);
        big.set(txt);
        big.setTextSize(20 * d);
        big.setTypeface(Typeface.DEFAULT_BOLD);
        big.setTextAlign(Paint.Align.CENTER);
        line.setColor(0xCCFFB300);
        line.setStrokeWidth(2 * d);
        line.setStyle(Paint.Style.STROKE);
        warn.set(big);
        warn.setColor(0xFFEF5350);
        bg.setColor(PILL); bg.setAntiAlias(true);
    }
    private static final int PILL = 0xB30B1015;
    private final android.graphics.RectF rr = new android.graphics.RectF();
    /** Zaoblený podklad textu. */
    private void pill(Canvas c, float l, float t, float r, float b) { rr.set(l, t, r, b); c.drawRoundRect(rr, 10 * d, 10 * d, bg); }
    /** Řádek údajů na podkladu (čitelný i přes světlý obraz); vrací y dalšího řádku. */
    private float info(Canvas c, String s, float x, float y, float lh) {
        pill(c, x - 6 * d, y - 13.5f * d, x + txt.measureText(s) + 6 * d, y + 5 * d); c.drawText(s, x, y, txt); return y + lh + 4 * d;
    }
    /** Uprostřed obrazu: nadpis a nápověda na kartě (ztracené spojení, stojící obraz). */
    private void notice(Canvas c, float cx, float cy, String t, String sub, int col) {
        big.setTextSize(18 * d); big.setColor(col); float ts = txt.getTextSize(); txt.setTextSize(12.5f * d);
        float w = Math.max(big.measureText(t), txt.measureText(sub)) / 2 + 20 * d;
        pill(c, cx - w, cy - 34 * d, cx + w, cy + 32 * d); c.drawText(t, cx, cy - 4 * d, big);
        txt.setColor(0xFFB0BEC5); c.drawText(sub, cx - txt.measureText(sub) / 2, cy + 17 * d, txt);
        txt.setColor(Color.WHITE); txt.setTextSize(ts); big.setTextSize(20 * d); big.setColor(Color.WHITE);
    }

    public void update(JSONObject ev) {
        JSONObject x;
        if ((x = ev.optJSONObject("imu")) != null) imu = x;
        if ((x = ev.optJSONObject("gps")) != null) gps = x;
        if ((x = ev.optJSONObject("battery")) != null) bat = x;
        if ((x = ev.optJSONObject("wifi")) != null) wifi = x;
        if ((x = ev.optJSONObject("cam")) != null) cam = x;
        if ((x = ev.optJSONObject("chassis")) != null) chassis = x;
        if ((x = ev.optJSONObject("head")) != null) head = x;
        if ((x = ev.optJSONObject("guard")) != null) { guard = x; guardAt = SystemClock.uptimeMillis(); }
        if ((x = ev.optJSONObject("lidar")) != null && x.optJSONArray("r") != null) { lidar = x; lidarAt = SystemClock.uptimeMillis(); }
        postInvalidate();
    }

    private void drawGuard(Canvas c, float w, float h, float lh, float pad) {
        java.util.List<String> t = new java.util.ArrayList<String>(); java.util.List<Integer> col = new java.util.ArrayList<Integer>();
        final int G = 0xFF69F0AE, O = 0xFFFFB300, R = 0xFFFF5252, W = 0xFFE0E0E0;
        JSONObject p = guard.optJSONObject("pos");
        if (p != null) {
            int q = p.optInt("q"); double sg = p.optDouble("sig", Double.NaN);
            t.add("Poloha " + p.optString("src") + (Double.isNaN(sg) ? "" : (sg < 0.1 ? String.format(Locale.US, " ±%.0f cm", sg * 100) : String.format(Locale.US, " ±%.1f m", sg))));
            col.add(q == 1 ? G : q == 0 && Double.isNaN(sg) ? R : (!Double.isNaN(sg) && sg > 1.5) ? R : O);
        }
        JSONObject fe = guard.optJSONObject("fence");
        if (fe != null) {
            String st = fe.optString("state"); double cl = fe.optDouble("clear", Double.NaN);
            t.add(st.startsWith("STOP") ? st : "Hranice " + (Double.isNaN(cl) ? st : String.format(Locale.US, "%.1f m", cl)));
            col.add(st.startsWith("STOP") ? R : fe.optDouble("scale", 1) < 1 ? O : G);
        }
        JSONObject tf = guard.optJSONObject("tof");
        if (tf != null) {
            double dd = tf.optDouble("d"), sc = tf.optDouble("scale", 1);
            t.add(sc == 0 ? String.format(Locale.US, "ToF STOP %.2f m", dd) : String.format(Locale.US, "ToF %.1f m", dd));
            col.add(sc == 0 ? R : sc < 1 ? O : W);
        }
        if (guard.has("bypass")) { t.add(guard.optString("bypass")); col.add(O); }
        JSONObject rt = guard.optJSONObject("route");
        if (rt != null) { t.add(rt.has("len") ? String.format(Locale.US, "Trasa %s %d/%d m", rt.optString("name"), rt.optInt("along"), rt.optInt("len")) : "Úloha " + rt.optString("name")); col.add(W); }
        if (guard.has("log")) { t.add("● záznam"); col.add(R); }
        if (t.isEmpty()) return;
        float tot = 0, sep = txt.measureText("  ·  "); for (String s : t) tot += txt.measureText(s); tot += sep * (t.size() - 1);
        float mw = (h > w ? w - leftInset : w) - 4 * pad, sc = tot > mw ? mw / tot : 1, ts = txt.getTextSize(); txt.setTextSize(ts * sc); tot *= sc; sep *= sc;
        float y = h - lh * 2 - pad * 2 - (h > w ? 160 * d : 0), x = h > w ? leftInset + (w - leftInset - tot) / 2 : w / 2f - tot / 2;   // na výšku nad joystickem
        pill(c, x - pad, y - lh, x + tot + pad, y + pad);
        for (int i = 0; i < t.size(); i++) {
            txt.setColor(col.get(i)); c.drawText(t.get(i), x, y, txt); x += txt.measureText(t.get(i));
            if (i < t.size() - 1) { txt.setColor(0xFF9E9E9E); c.drawText("  ·  ", x, y, txt); x += sep; }
        }
        txt.setColor(Color.WHITE); txt.setTextSize(ts);
    }

    public boolean headServo() { JSONObject c = head != null ? head.optJSONObject("cmd") : null; return c != null && c.optBoolean("servo"); }
    public boolean headScan() { JSONObject c = head != null ? head.optJSONObject("cmd") : null; return c != null && c.optBoolean("scan"); }

    public float roll() { return imu == null ? 0 : (float) imu.optDouble("roll", 0); }
    public float pitch() { return imu == null ? 0 : (float) imu.optDouble("pitch", 0); }

    private void drawRadar(Canvas c, float cx, float cy, float r) {
        final float range = 4f, k = r / range;
        bg.setColor(0x66000000);
        c.drawCircle(cx, cy, r, bg);
        bg.setColor(PILL);
        Paint ring = new Paint(Paint.ANTI_ALIAS_FLAG);
        ring.setStyle(Paint.Style.STROKE); ring.setColor(0x778A949E); ring.setStrokeWidth(d);
        c.drawCircle(cx, cy, r, ring); c.drawCircle(cx, cy, r / 2, ring);
        org.json.JSONArray a = lidar.optJSONArray("r");
        float ps = 1.5f * d;
        for (int i = 0; a != null && i < a.length(); i++) {
            int mm = a.optInt(i);
            if (mm <= 0) continue;
            float m = mm / 1000f;
            if (m > range) continue;
            double rad = Math.toRadians(i);
            float x = cx + (float) Math.sin(rad) * m * k, y = cy - (float) Math.cos(rad) * m * k;
            dot.setColor(m < 0.35f ? 0xFFEF5350 : m < 0.9f ? 0xFFFFB300 : 0xFF66BB6A);
            c.drawRect(x - ps, y - ps, x + ps, y + ps, dot);
        }
        dot.setColor(Color.WHITE);
        c.drawRect(cx - 2 * d, cy - 4 * d, cx + 2 * d, cy + 4 * d, dot);
        int front = lidar.optInt("frontMm");
        String t = front > 0 ? String.format(Locale.US, "LDS %.2f m", front / 1000f) : "LDS --";
        txt.setColor(front > 0 && front < 350 ? 0xFFEF5350 : Color.WHITE);
        c.drawText(t, cx - txt.measureText(t) / 2, cy + r + 14 * d, txt);
        txt.setColor(Color.WHITE);
    }

    /** Prepnuto na jiny modul: zahodit data predchoziho. */
    public void clearModule() {
        imu = gps = bat = cam = chassis = lidar = head = null;
        wifi = null;
        postInvalidate();
    }

    public void showToast(String t) {
        toast = t;
        toastUntil = SystemClock.uptimeMillis() + 3500;
        postInvalidate();
        postDelayed(new Runnable() { public void run() { invalidate(); } }, 3600);
    }

    @Override
    protected void onDraw(Canvas c) {
        int w = getWidth(), h = getHeight();
        float pad = 8 * d, lh = 17 * d;

        // ---- attitude line (drone-HUD style)
        if (!mapMode && imu != null && imu.has("roll")) {
            float r = roll() - zeroRoll, p = pitch() - zeroPitch;
            c.save();
            c.translate(w / 2f, h / 2f + p * (h / 90f));
            c.rotate(-r);
            float L = Math.min(w, h) * 0.35f;
            c.drawLine(-L, 0, -L * 0.25f, 0, line);
            c.drawLine(L * 0.25f, 0, L, 0, line);
            c.restore();
            // fixed center mark
            c.drawLine(w / 2f - 12 * d, h / 2f, w / 2f - 4 * d, h / 2f + 6 * d, line);
            c.drawLine(w / 2f - 4 * d, h / 2f + 6 * d, w / 2f + 4 * d, h / 2f + 6 * d, line);
            c.drawLine(w / 2f + 4 * d, h / 2f + 6 * d, w / 2f + 12 * d, h / 2f, line);
        }

        // ---- top line: device, link, heading
        c.drawRect(0, 0, w, lh + pad, bg);
        String top = (link ? "● " : "○ ") + device;
        txt.setColor(link ? 0xFF66BB6A : 0xFFEF5350);
        final float lx = leftInset + pad;
        c.drawText(top, lx, lh, txt);
        txt.setColor(Color.WHITE);
        final boolean tall = h > w;
        if (!tall && imu != null && imu.has("heading")) {
            c.drawText(String.format(Locale.US, "%03.0f°", imu.optDouble("heading")), w / 2f, lh + 2 * d, big);
        }
        StringBuilder r = new StringBuilder();
        if (bat != null) r.append("bat ").append(bat.optInt("pct")).append("%").append(bat.optBoolean("charging") ? "+" : "")
                .append(' ').append(Math.round(bat.optDouble("tempC"))).append("°C  ");
        if (wifi != null) r.append(wifi.optInt("rssi")).append(" dBm");
        float tw = txt.measureText(r.toString());
        c.drawText(r.toString(), w - tw - pad, lh, txt);

        // ---- second line: video info
        StringBuilder v = new StringBuilder();
        if (video != null && video.frameW > 0) {
            v.append(video.frameW).append('×').append(video.frameH).append("  ")
                    .append(String.format(Locale.US, "%.1f fps  %d kB", video.fps, video.frameBytes / 1024));
            if (cam != null && cam.optBoolean("torch")) v.append("  SVĚTLO");
            if (cam != null && cam.optDouble("zoomRatio", 1) > 1.01 || cam != null && cam.optDouble("zoomRatio", 1) < 0.99)
                v.append(String.format(Locale.US, "  ZOOM %.1f×", cam.optDouble("zoomRatio", 1))).append(cam.optDouble("zoomRatio", 1) > cam.optDouble("nativeZoom", 99) * 1.02 ? " (zvětšuje)" : "");
        } else if (cam != null && cam.optString("error").length() > 0) {
            v.append("kamera: ").append(cam.optString("error"));
        }
        float iy = Math.max(lh + pad, infoTop) + lh; if (v.length() > 0) iy = info(c, v.toString(), lx, iy, lh);
        if (imu != null && imu.has("roll")) {
            iy = info(c, String.format(Locale.US, "R %+.0f°  P %+.0f°  %s", roll() - zeroRoll, pitch() - zeroPitch,
                    imu.optString("mount", "")) + (tall && imu.has("heading") ? String.format(Locale.US, "  kurz %03.0f°", imu.optDouble("heading")) : ""), lx, iy, lh);
        }
        // LiDAR z LiDAR Bridge (UDP 4213): mini radar vlevo dole, dosah 4 m, vpred nahoru
        if (!mapMode && lidar != null && SystemClock.uptimeMillis() - lidarAt < 2000) drawRadar(c, leftInset + pad + 58 * d, h - lh * 2 - pad - 62 * d, 56 * d);
        // podvozek (odpoved na UDP 4212)
        if (chassis != null) {
            final long age = chassis.optLong("ageMs", 99999);
            String cs;
            if (age > 1500) { txt.setColor(0xFFFFB300); cs = "podvozek: bez spojení"; }
            else if (chassis.optBoolean("cockpit")) { txt.setColor(0xFFFFB300); cs = chassis.optString("name") + ": jede kokpit (má přednost)"; }
            else { txt.setColor(0xFF9FF0A5); cs = chassis.optString("name") + "  L " + chassis.optInt("l") + "  R " + chassis.optInt("r"); }
            if (age <= 1500 && chassis.optInt("tofMm", -1) >= 0) cs += String.format(Locale.US, "  ToF %.2f m", chassis.optInt("tofMm") / 1000f);
            iy = info(c, cs, lx, iy, lh);
            txt.setColor(Color.WHITE);
        }
        // Pan-Tilt hlava (C8 po Wi-Fi)
        if (head != null && head.optLong("ageMs", -1) >= 0 && head.optLong("ageMs") < 1500) {
            String hs = String.format(Locale.US, "HLAVA P %+.0f° T %+.0f°", head.optDouble("pan"), head.optDouble("tilt"));
            if (head.has("tofMm")) hs += String.format(Locale.US, "  ToF %.2f m", head.optInt("tofMm") / 1000f);
            org.json.JSONArray r1 = head.optJSONArray("radar1");
            if (r1 != null && r1.length() > 0) hs += "  radar " + r1.optJSONObject(0).optInt("m") + " m";
            JSONObject cmd = head.optJSONObject("cmd");
            if (cmd != null && cmd.optBoolean("servo")) hs += cmd.optBoolean("mine") ? "  (řídím)" : "  (čeká)";
            txt.setColor(head.optBoolean("failsafe") ? 0xFFFFB300 : 0xFF9BE7FF);
            iy = info(c, hs, lx, iy, lh);
            txt.setColor(Color.WHITE);
        }
        if (imu != null && imu.optBoolean("near")) {
            c.drawText("BLÍZKOST: NĚCO U DISPLEJE MODULU", w / 2f, h / 2f + 60 * d, warn);
        }

        // ---- bottom: GPS
        if (gps != null) {
            String g;
            if (gps.optBoolean("fix")) {
                g = String.format(Locale.US, "%.6f %.6f  %.1f km/h  ±%.0f m  sat %d/%d",
                        gps.optDouble("lat"), gps.optDouble("lon"), gps.optDouble("kmh", 0),
                        gps.optDouble("acc", 0), gps.optInt("satsUsed"), gps.optInt("satsSeen"));
            } else if (!gps.optBoolean("enabled")) {
                g = "GPS vypnuté";
            } else {
                g = "GPS hledá… sat " + gps.optInt("satsUsed") + "/" + gps.optInt("satsSeen");
            }
            float gw = txt.measureText(g);
            pill(c, w / 2f - gw / 2 - pad, h - lh - pad * 1.5f, w / 2f + gw / 2 + pad, h - 2 * d);
            c.drawText(g, w / 2f - gw / 2, h - pad, txt);
        }

        // ---- stavový pruh pojistek nad GPS: poloha · hranice · ToF · objíždění · trasa · záznam
        if (guard != null && SystemClock.uptimeMillis() - guardAt < 3000) drawGuard(c, w, h, lh, pad);

        // ---- link lost / stalled video
        if (!link) {
            if (!mapMode) notice(c, (leftInset + w) / 2f, h / 2f - 30 * d, bat == null && imu == null ? "Modul není připojený" : "Spojení ztraceno", bat == null && imu == null ? "Hledám na Wi-Fi… nebo klepni na Modul" : "Zkouším se znovu připojit…", 0xFFFF7A78);
        } else if (video != null && video.lastFrameAt > 0 && SystemClock.uptimeMillis() - video.lastFrameAt > 3000) {
            notice(c, (leftInset + w) / 2f, h / 2f - 30 * d, "Obraz stojí", "Modul žije, ale neposílá snímky", 0xFFFFB300);
        }

        // ---- toast
        if (SystemClock.uptimeMillis() < toastUntil && toast.length() > 0) {
            float room = w - leftInset - 4 * pad; android.text.TextPaint tp = new android.text.TextPaint(txt); tp.setColor(Color.WHITE);
            android.text.StaticLayout sl = new android.text.StaticLayout(toast, tp, (int) Math.min(room, tp.measureText(toast) + 2), android.text.Layout.Alignment.ALIGN_CENTER, 1, 0, false);
            float x = leftInset + (w - leftInset - sl.getWidth()) / 2f, y = h - lh * 2.5f - sl.getHeight() - (h > w ? 205 * d : 0);   // na výšku nad joystickem
            bg.setColor(0xE61B2530); pill(c, x - 1.6f * pad, y - pad, x + sl.getWidth() + 1.6f * pad, y + sl.getHeight() + pad); bg.setColor(PILL);
            c.save(); c.translate(x, y); sl.draw(c); c.restore();
        }

        // keep "image stalled" detection alive
        if (link) postInvalidateDelayed(500);
    }
}
