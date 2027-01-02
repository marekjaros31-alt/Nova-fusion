package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.os.Bundle;
import android.os.Handler;
import android.view.Gravity;
import android.view.View;
import android.view.Window;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Sledování meteorologických balónů (radiosond) v mapě – online přes {@link SondeHub} (SondeHub v2).
 * Nahoře jednoduchá mapa: moje poloha uprostřed, kruhy vzdálenosti, sondy jako body (zelená stoupá, oranžová klesá,
 * šedá dosedá) a odhad místa dopadu (lokální dead-reckoning z klesání/rychlosti/kurzu). Dole seznam s výškou,
 * stoupáním, vzdáleností a azimutem a odpočet příštích startů (Praha-Libuš ~05:30/11:15/23:15 UTC, Prostějov).
 */
public class SondeActivity extends Activity implements SondeHub.Listener, LocationListener {
    private final Handler h = new Handler();
    private float d;
    private SondeHub hub;
    private LocationManager lm;
    private double myLat = 49.84, myLon = 18.29; private boolean haveFix;  // výchozí: Ostravsko
    private final List<SondeHub.Sonde> sondes = new ArrayList<SondeHub.Sonde>();
    private String note = "";
    private int rangeKm = 300;
    private SondeMap mapView; private LinearLayout list; private TextView head, launch;

    private static final double[] LIBUS_UTC = { 5.5, 11.25, 23.25 }; // 05:30, 11:15, 23:15

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        d = getResources().getDisplayMetrics().density;

        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = RadioNet.bar(this, "Meteobalóny");
        bar.addView(RadioNet.btn(this, "Zpět", 0, new Runnable() { public void run() { finish(); } }));
        bar.addView(RadioNet.btn(this, "150 km", 0xFF37474F, new Runnable() { public void run() { setRange(150); } }), RadioNet.fixed(this, 64));
        bar.addView(RadioNet.btn(this, "300 km", 0xFF37474F, new Runnable() { public void run() { setRange(300); } }), RadioNet.fixed(this, 64));
        bar.addView(RadioNet.btn(this, "600 km", 0xFF37474F, new Runnable() { public void run() { setRange(600); } }), RadioNet.fixed(this, 64));
        bar.addView(RadioNet.btn(this, "Teď", 0xFF2E7D32, new Runnable() { public void run() { if (hub != null) hub.pollNow(); } }), RadioNet.fixed(this, 52));
        root.addView(bar);

        launch = RadioNet.tv(this, "", 0xFFFFE082, 13, true); launch.setPadding((int) (8 * d), (int) (4 * d), 0, 0); root.addView(launch);
        head = RadioNet.tv(this, "Načítám…", 0xFF90A4AE, 12, false); head.setPadding((int) (8 * d), (int) (2 * d), 0, (int) (2 * d)); root.addView(head);

        mapView = new SondeMap(this);
        root.addView(mapView, new LinearLayout.LayoutParams(-1, (int) (260 * d)));

        ScrollView sv = new ScrollView(this); list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL); list.setPadding((int) (8 * d), (int) (4 * d), (int) (8 * d), (int) (8 * d));
        sv.addView(list); root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);

        try {
            lm = (LocationManager) getSystemService(Context.LOCATION_SERVICE);
            Location last = null;
            try { last = lm.getLastKnownLocation(LocationManager.GPS_PROVIDER); } catch (Exception ignored) { }
            if (last == null) try { last = lm.getLastKnownLocation(LocationManager.NETWORK_PROVIDER); } catch (Exception ignored) { }
            if (last != null) { myLat = last.getLatitude(); myLon = last.getLongitude(); haveFix = true; }
            try { lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 5000, 50, this); } catch (Exception ignored) { }
            try { lm.requestLocationUpdates(LocationManager.NETWORK_PROVIDER, 5000, 50, this); } catch (Exception ignored) { }
        } catch (Exception ignored) { }

        hub = new SondeHub(h, this); hub.setCenter(myLat, myLon); hub.setRange(rangeKm); hub.start();
        tick();
    }

    @Override protected void onDestroy() {
        super.onDestroy();
        if (hub != null) hub.stop();
        if (lm != null) try { lm.removeUpdates(this); } catch (Exception ignored) { }
        h.removeCallbacksAndMessages(null);
    }

    private void setRange(int km) { rangeKm = km; if (hub != null) { hub.setRange(km); hub.pollNow(); } mapView.invalidate(); }

    private void tick() {
        launch.setText(nextLaunch());
        h.postDelayed(new Runnable() { public void run() { tick(); } }, 1000);
    }

    private String nextLaunch() {
        long now = System.currentTimeMillis();
        double best = Double.MAX_VALUE;
        java.util.Calendar c = java.util.Calendar.getInstance(java.util.TimeZone.getTimeZone("UTC"));
        for (int day = 0; day <= 1; day++) {
            for (double hUtc : LIBUS_UTC) {
                c.setTimeInMillis(now);
                c.add(java.util.Calendar.DAY_OF_YEAR, day);
                c.set(java.util.Calendar.HOUR_OF_DAY, (int) hUtc);
                c.set(java.util.Calendar.MINUTE, (int) Math.round((hUtc - (int) hUtc) * 60));
                c.set(java.util.Calendar.SECOND, 0); c.set(java.util.Calendar.MILLISECOND, 0);
                double dt = (c.getTimeInMillis() - now) / 60000.0;
                if (dt > 0 && dt < best) best = dt;
            }
        }
        if (best == Double.MAX_VALUE) return "";
        int mins = (int) best; int hh = mins / 60, mm = mins % 60;
        return "Příští start Praha-Libuš za " + (hh > 0 ? hh + " h " : "") + mm + " min  (Vaisala RS41 · také Prostějov)";
    }

    // ---- SondeHub.Listener ---------------------------------------------------

    public void onSondes(List<SondeHub.Sonde> l, String nt) {
        sondes.clear(); sondes.addAll(l); note = nt == null ? "" : nt;
        head.setText("Sond v okolí " + rangeKm + " km: " + sondes.size() + (note.length() > 0 ? "  · " + note : ""));
        renderList(); mapView.invalidate();
    }

    // ---- LocationListener ----------------------------------------------------

    public void onLocationChanged(Location loc) {
        if (loc == null) return; myLat = loc.getLatitude(); myLon = loc.getLongitude(); haveFix = true;
        if (hub != null) hub.setCenter(myLat, myLon); mapView.invalidate();
    }
    public void onStatusChanged(String p, int s, Bundle e) { } public void onProviderEnabled(String p) { } public void onProviderDisabled(String p) { }

    // ---- výpočty -------------------------------------------------------------

    private static double distKm(double la1, double lo1, double la2, double lo2) {
        double R = 6371.0, dLa = Math.toRadians(la2 - la1), dLo = Math.toRadians(lo2 - lo1);
        double a = Math.sin(dLa / 2) * Math.sin(dLa / 2) + Math.cos(Math.toRadians(la1)) * Math.cos(Math.toRadians(la2)) * Math.sin(dLo / 2) * Math.sin(dLo / 2);
        return R * 2 * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a));
    }
    private static double bearing(double la1, double lo1, double la2, double lo2) {
        double y = Math.sin(Math.toRadians(lo2 - lo1)) * Math.cos(Math.toRadians(la2));
        double x = Math.cos(Math.toRadians(la1)) * Math.sin(Math.toRadians(la2)) - Math.sin(Math.toRadians(la1)) * Math.cos(Math.toRadians(la2)) * Math.cos(Math.toRadians(lo2 - lo1));
        double b = Math.toDegrees(Math.atan2(y, x)); return (b + 360) % 360;
    }
    private static String compass(double b) {
        String[] c = { "S", "SV", "V", "JV", "J", "JZ", "Z", "SZ" }; return c[(int) Math.round(b / 45) % 8];
    }
    /** Lokální odhad místa dopadu klesající sondy (dead-reckoning). Vrací [lat,lon] nebo null. */
    private static double[] landing(SondeHub.Sonde s) {
        if (!(s.velV < -0.3) || s.alt < 100) return null;
        double tSec = s.alt / (-s.velV);               // čas do země při aktuálním klesání
        double driftM = s.velH * tSec;                 // vodorovný posun
        double hd = Math.toRadians(s.heading);
        double dLat = driftM * Math.cos(hd) / 111320.0;
        double dLon = driftM * Math.sin(hd) / (111320.0 * Math.cos(Math.toRadians(s.lat)));
        return new double[] { s.lat + dLat, s.lon + dLon };
    }

    private void renderList() {
        list.removeAllViews();
        if (sondes.isEmpty()) { list.addView(RadioNet.tv(this, "Žádné sondy v dosahu (nejblíž start Libuš/Prostějov).", 0xFF607D8B, 13, false)); return; }
        // seřadit podle vzdálenosti
        java.util.Collections.sort(sondes, new java.util.Comparator<SondeHub.Sonde>() {
            public int compare(SondeHub.Sonde a, SondeHub.Sonde b) { return Double.compare(distKm(myLat, myLon, a.lat, a.lon), distKm(myLat, myLon, b.lat, b.lon)); }
        });
        for (SondeHub.Sonde s : sondes) {
            double dk = distKm(myLat, myLon, s.lat, s.lon), br = bearing(myLat, myLon, s.lat, s.lon);
            StringBuilder sb = new StringBuilder();
            sb.append(s.serial);
            if (s.subtype.length() > 0) sb.append(" (").append(s.subtype).append(")"); else if (s.type.length() > 0) sb.append(" (").append(s.type).append(")");
            sb.append("\n  ").append((int) s.alt).append(" m");
            sb.append(s.velV >= 0 ? "  ↑" : "  ↓").append(String.format(Locale.US, "%.1f m/s", Math.abs(s.velV)));
            sb.append("  ").append(String.format(Locale.US, "%.0f km %s", dk, compass(br)));
            if (s.freq > 0) sb.append("  ").append(String.format(Locale.US, "%.3f MHz", s.freq));
            double[] land = landing(s);
            if (land != null) sb.append(String.format(Locale.US, "\n  odhad dopadu %.4f, %.4f  (%.0f km %s odtud)", land[0], land[1], distKm(myLat, myLon, land[0], land[1]), compass(bearing(myLat, myLon, land[0], land[1]))));
            int col = s.landed() ? 0xFFB0BEC5 : (s.descending() ? 0xFFFFB74D : 0xFF81C784);
            list.addView(RadioNet.tv(this, sb.toString(), col, 13, false));
        }
    }

    // ---- mapa ----------------------------------------------------------------

    private final class SondeMap extends View {
        private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        SondeMap(Context c) { super(c); setBackgroundColor(0xFF0E1620); }
        @Override protected void onDraw(Canvas cv) {
            int w = getWidth(), hgt = getHeight(); float cx = w / 2f, cy = hgt / 2f;
            float rad = Math.min(w, hgt) * 0.46f;
            double maxKm = rangeKm;
            // kruhy
            p.setStyle(Paint.Style.STROKE); p.setColor(0xFF24303A); p.setStrokeWidth(1);
            for (int i = 1; i <= 3; i++) cv.drawCircle(cx, cy, rad * i / 3f, p);
            p.setColor(0xFF37474F); p.setStyle(Paint.Style.FILL); p.setTextSize(10 * d);
            for (int i = 1; i <= 3; i++) cv.drawText((int) (maxKm * i / 3) + " km", cx + 2 * d, cy - rad * i / 3f - 2 * d, p);
            // sever
            p.setColor(0xFF607D8B); cv.drawText("S", cx - 3 * d, cy - rad - 4 * d, p);
            // já
            p.setColor(0xFF42A5F5); cv.drawCircle(cx, cy, 5 * d, p);
            if (!haveFix) { p.setColor(0xFF607D8B); cv.drawText("(bez GPS – výchozí střed)", 4 * d, hgt - 6 * d, p); }
            // sondy
            p.setTextSize(10 * d);
            for (SondeHub.Sonde s : sondes) {
                double dk = distKm(myLat, myLon, s.lat, s.lon); if (dk > maxKm) continue;
                double br = Math.toRadians(bearing(myLat, myLon, s.lat, s.lon));
                float px = cx + (float) (rad * dk / maxKm * Math.sin(br));
                float py = cy - (float) (rad * dk / maxKm * Math.cos(br));
                int col = s.landed() ? 0xFFB0BEC5 : (s.descending() ? 0xFFFFB74D : 0xFF81C784);
                double[] land = landing(s);
                if (land != null) {
                    double ldk = distKm(myLat, myLon, land[0], land[1]);
                    if (ldk <= maxKm) {
                        double lbr = Math.toRadians(bearing(myLat, myLon, land[0], land[1]));
                        float lx = cx + (float) (rad * ldk / maxKm * Math.sin(lbr));
                        float ly = cy - (float) (rad * ldk / maxKm * Math.cos(lbr));
                        p.setColor(0x66FFB74D); p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); cv.drawLine(px, py, lx, ly, p);
                        p.setStyle(Paint.Style.STROKE); p.setColor(0xFFFFCC80); cv.drawCircle(lx, ly, 4 * d, p);
                    }
                }
                p.setStyle(Paint.Style.FILL); p.setColor(col); cv.drawCircle(px, py, 4 * d, p);
                String tail = s.serial.length() > 4 ? s.serial.substring(s.serial.length() - 4) : s.serial;
                cv.drawText(tail, px + 5 * d, py + 3 * d, p);
            }
        }
    }
}
