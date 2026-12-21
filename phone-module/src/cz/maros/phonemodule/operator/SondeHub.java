package cz.maros.phonemodule.operator;

import android.os.Handler;

import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Online sledování meteorologických balónů (radiosond) přes SondeHub v2.
 * REST poll https://api.v2.sondehub.org/sondes?lat&lon&distance&last – vrací poslední stav každé sondy v okolí.
 * Pracuje na vlastním vlákně a výsledky předává na UI přes Handler. Parsování je defenzivní (snese obě možné
 * podoby odpovědi: serial→telemetrie i serial→{čas→telemetrie}). Nízká frekvence dotazů kvůli limitům služby.
 */
public final class SondeHub {
    public static final class Sonde {
        public String serial = "", type = "", subtype = "";
        public double lat, lon, alt, velV, velH, heading, freq, temp, hum;
        public long frame; public String datetime = ""; public long seen;
        public boolean descending() { return velV < -0.3; }
        public boolean landed() { return alt > 0 && alt < 1500 && Math.abs(velV) < 0.5; }
    }

    public interface Listener { void onSondes(List<Sonde> list, String note); }

    private final Handler ui; private final Listener lsn;
    private final AtomicBoolean run = new AtomicBoolean(false);
    private Thread th;
    private volatile double lat, lon; private volatile int distanceKm = 300, lastSec = 7200, periodMs = 30000;

    public SondeHub(Handler ui, Listener lsn) { this.ui = ui; this.lsn = lsn; }

    public void setCenter(double la, double lo) { lat = la; lon = lo; }
    public void setRange(int km) { if (km > 0) distanceKm = km; }

    public void start() {
        if (run.getAndSet(true)) return;
        th = new Thread(new Runnable() { public void run() { loop(); } }, "sondehub");
        th.setDaemon(true); th.start();
    }
    public void stop() { run.set(false); if (th != null) th.interrupt(); }
    public void pollNow() { Thread t = th; if (t != null) t.interrupt(); }

    private void loop() {
        while (run.get()) {
            String note = null; List<Sonde> out = null;
            try { out = fetch(); } catch (Exception e) { note = "Chyba sítě: " + e.getMessage(); }
            final List<Sonde> f = out != null ? out : new ArrayList<Sonde>(); final String fn = note;
            if (ui != null) ui.post(new Runnable() { public void run() { lsn.onSondes(f, fn); } });
            try { Thread.sleep(periodMs); } catch (InterruptedException ignored) { if (!run.get()) break; }
        }
    }

    private List<Sonde> fetch() throws Exception {
        double dist = distanceKm * 1000.0;
        String u = "https://api.v2.sondehub.org/sondes?lat=" + lat + "&lon=" + lon + "&distance=" + (long) dist + "&last=" + lastSec;
        HttpURLConnection c = (HttpURLConnection) new URL(u).openConnection();
        c.setRequestProperty("User-Agent", "MAROS-PhoneModule");
        c.setRequestProperty("Accept", "application/json");
        c.setConnectTimeout(8000); c.setReadTimeout(12000);
        StringBuilder sb = new StringBuilder();
        BufferedReader r = null;
        try {
            r = new BufferedReader(new InputStreamReader(c.getInputStream(), "UTF-8"));
            char[] buf = new char[4096]; int n; while ((n = r.read(buf)) > 0) sb.append(buf, 0, n);
        } finally { if (r != null) try { r.close(); } catch (Exception ignored) { } c.disconnect(); }

        JSONObject root = new JSONObject(sb.toString());
        List<Sonde> list = new ArrayList<Sonde>();
        Iterator<String> it = root.keys();
        while (it.hasNext()) {
            String serial = it.next();
            JSONObject o = root.optJSONObject(serial); if (o == null) continue;
            JSONObject tel = latestFrame(o);
            Sonde s = new Sonde(); s.serial = serial;
            s.type = tel.optString("type", o.optString("type", ""));
            s.subtype = tel.optString("subtype", o.optString("subtype", ""));
            s.lat = tel.optDouble("lat", Double.NaN); s.lon = tel.optDouble("lon", Double.NaN);
            if (Double.isNaN(s.lat) || Double.isNaN(s.lon)) continue;
            s.alt = tel.optDouble("alt", 0);
            s.velV = tel.optDouble("vel_v", 0); s.velH = tel.optDouble("vel_h", 0);
            s.heading = tel.optDouble("heading", 0); s.freq = tel.optDouble("frequency", 0);
            s.temp = tel.optDouble("temp", Double.NaN); s.hum = tel.optDouble("humidity", Double.NaN);
            s.frame = tel.optLong("frame", 0); s.datetime = tel.optString("datetime", "");
            s.seen = System.currentTimeMillis();
            list.add(s);
        }
        return list;
    }

    /** Vrátí nejnovější telemetrii: buď je {@code o} rovnou telemetrie (má lat/lon), nebo je mapou čas→telemetrie. */
    private JSONObject latestFrame(JSONObject o) {
        if (o.has("lat") && o.has("lon")) return o;
        JSONObject best = null; String bestKey = null;
        Iterator<String> it = o.keys();
        while (it.hasNext()) {
            String k = it.next(); JSONObject v = o.optJSONObject(k); if (v == null) continue;
            if (bestKey == null || k.compareTo(bestKey) > 0) { bestKey = k; best = v; }
        }
        return best != null ? best : o;
    }
}
