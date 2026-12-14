package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Letecky provoz (ADS-B) z verejnych API ve formatu readsb v2 (bez klice) – stejne zdroje a logika jako kokpit
 * (adsb.h) a PC (maros/airtraffic.py): dotaz kazdych 10 s, pri chybe / 429 se zdroj prepne a odstup prodlouzi,
 * poloha mezi dotazy se dopocitava z rychlosti a kurzu.
 */
public class AirTraffic {
    public static final double FT_M = 0.3048, KT_MS = 0.514444, ALERT_KM = 3.0;
    public static final int ALERT_ALT_FT = 4900, RADIUS_NM = 40;
    private static final String[][] SOURCES = {
            { "adsb.lol", "https://api.adsb.lol/v2/point/%.4f/%.4f/%d" },
            { "airplanes.live", "https://api.airplanes.live/v2/point/%.4f/%.4f/%d" },
            { "adsb.fi", "https://opendata.adsb.fi/api/v2/lat/%.4f/lon/%.4f/dist/%d" },
            { "adsb.one", "https://api.adsb.one/v2/point/%.4f/%.4f/%d" },
    };
    private static final long POLL_MS = 10000, MAX_BACKOFF_MS = 300000;

    public static final class Plane {
        public String hex = "", call = "", type = "";
        public double lat, lon;
        public int altFt = Integer.MIN_VALUE;       // MIN_VALUE = nezname
        public boolean ground;
        public double gsKt, track = Double.NaN;
        public int vrateFpm;
        public long t;                                // cas polohy (System.currentTimeMillis)

        /** Poloha v case now (nejvys 20 s dopredu). */
        public double[] pos(long now) {
            if (Double.isNaN(track) || gsKt < 5 || ground) return new double[] { lat, lon };
            double dt = Math.max(0, Math.min(20, (now - t) / 1000.0)), d = gsKt * KT_MS * dt, a = Math.toRadians(track);
            double la = lat + d * Math.cos(a) / 111320.0;
            return new double[] { la, lon + d * Math.sin(a) / (111320.0 * Math.cos(Math.toRadians(la))) };
        }
        public double altM() { return altFt == Integer.MIN_VALUE ? Double.NaN : altFt * FT_M; }
        public String label() { return call.length() > 0 ? call : hex.toUpperCase(Locale.US); }
        public boolean low() { return !ground && altFt != Integer.MIN_VALUE && altFt < ALERT_ALT_FT; }
    }

    private volatile List<Plane> planes = new ArrayList<Plane>();

    /**
     * Filtrovana trajektorie letadla: alfa-beta filtr polohy a rychlosti (mereni ADS-B po ~10 s) s odhadem rychlosti zataceni,
     * vyska s rychlosti stoupani; mezi merenimi se poloha plynule predpovida po oblouku. Stopa = filtrovane body (20 min).
     */
    public static final class Track {
        public final String hex;
        public Plane last;
        public double lat, lon, alt = Double.NaN, ve, vn, vz, turn;      // stav v case t (m/s, st/s)
        public long t;
        public final List<double[]> trail = new ArrayList<double[]>();   // {cas, lat, lon, vyska}
        Track(String h) { hex = h; }

        /** Predpoved {lat, lon, vyska, kurz, rychlost m/s, stoupani m/s, rychlost zataceni} v case now (nejvys 40 s dopredu). */
        public synchronized double[] state(long now) {
            double dt = Math.max(0, Math.min(40, (now - t) / 1000.0)), la = lat, lo = lon, e = ve, n = vn;
            int steps = (int) Math.ceil(dt / 2);
            double h = steps > 0 ? dt / steps : 0, w = Math.toRadians(turn);
            for (int i = 0; i < steps; i++) {                // po oblouku
                double c = Math.cos(w * h), s = Math.sin(w * h), e2 = e * c + n * s, n2 = -e * s + n * c;
                la += (n + n2) / 2 * h / 111320.0;
                lo += (e + e2) / 2 * h / (111320.0 * Math.cos(Math.toRadians(la)));
                e = e2; n = n2;
            }
            double a = Double.isNaN(alt) ? Double.NaN : alt + vz * dt;
            if (last != null && last.ground) a = Double.NaN;
            return new double[] { la, lo, a, (Math.toDegrees(Math.atan2(e, n)) + 360) % 360, Math.hypot(e, n), vz, turn };
        }

        synchronized void update(Plane p) {
            double mE = Double.isNaN(p.track) ? 0 : p.gsKt * KT_MS * Math.sin(Math.toRadians(p.track));
            double mN = Double.isNaN(p.track) ? 0 : p.gsKt * KT_MS * Math.cos(Math.toRadians(p.track));
            double mA = p.altM(), mZ = p.vrateFpm * 0.00508;
            if (last == null || p.t - t > 120000) {
                lat = p.lat; lon = p.lon; ve = mE; vn = mN; alt = mA; vz = mZ; turn = 0; t = p.t; last = p;
                trail.clear(); trail.add(new double[] { t, lat, lon, alt });
                return;
            }
            if (p.t <= t + 200) { last = p; return; }        // bez nove polohy
            double dt = (p.t - t) / 1000.0;
            double[] pr = state(p.t);
            double rn = (p.lat - pr[0]) * 111320.0, re = (p.lon - pr[1]) * 111320.0 * Math.cos(Math.toRadians(p.lat));
            double pe = pr[4] * Math.sin(Math.toRadians(pr[3])), pn = pr[4] * Math.cos(Math.toRadians(pr[3]));
            final double A = 0.55, B = 0.25;
            lat = pr[0] + A * rn / 111320.0;
            lon = pr[1] + A * re / (111320.0 * Math.cos(Math.toRadians(lat)));
            double fe = pe + B * re / dt, fn = pn + B * rn / dt;
            if (!Double.isNaN(p.track) && p.gsKt > 5) { fe = 0.5 * fe + 0.5 * mE; fn = 0.5 * fn + 0.5 * mN; }
            double oldTrk = Math.toDegrees(Math.atan2(ve, vn)), newTrk = Math.toDegrees(Math.atan2(fe, fn));
            double tr = ((newTrk - oldTrk + 540) % 360) - 180;
            if (Math.hypot(fe, fn) > 15) turn = Math.max(-5, Math.min(5, 0.6 * turn + 0.4 * tr / dt));
            ve = fe; vn = fn;
            if (!Double.isNaN(mA)) {
                if (Double.isNaN(alt)) { alt = mA; vz = mZ; }
                else { double ap = alt + vz * dt; double old = alt; alt = ap + 0.5 * (mA - ap); vz = 0.6 * mZ + 0.4 * (alt - old) / dt; }
            }
            t = p.t; last = p;
            trail.add(new double[] { t, lat, lon, alt });
            while (trail.size() > 2 && (t - trail.get(0)[0] > 1200000 || trail.size() > 200)) trail.remove(0);
        }

        public String label() { return last != null ? last.label() : hex; }
        public synchronized List<double[]> trailCopy() { return new ArrayList<double[]>(trail); }
    }

    private final java.util.Map<String, Track> tracks = new java.util.LinkedHashMap<String, Track>();
    /** Vybrane letadlo (sledovani v mape a simulaci), hex nebo null. */
    public volatile String selected;

    public List<Track> tracks() { synchronized (tracks) { return new ArrayList<Track>(tracks.values()); } }
    public Track track(String hex) { if (hex == null) return null; synchronized (tracks) { return tracks.get(hex); } }

    private void updateTracks(List<Plane> ps) {
        long now = System.currentTimeMillis();
        synchronized (tracks) {
            for (Plane p : ps) {
                if (p.hex.length() == 0) continue;
                Track t = tracks.get(p.hex);
                if (t == null) { t = new Track(p.hex); tracks.put(p.hex, t); }
                t.update(p);
            }
            java.util.Iterator<Track> it = tracks.values().iterator();
            while (it.hasNext()) { Track t = it.next(); if (now - t.t > 180000 && !t.hex.equals(selected)) it.remove(); }
        }
    }

    /** Nejblizsi letadlo ve vzduchu jako trajektorie (na zemi jen, kdyz nic neleti). */
    public Track nearestTrack(double lat, double lon, long now) {
        Track best = null; double bd = 1e18;
        for (Track t : tracks()) {
            if (now - t.t > 90000) continue;
            double[] s = t.state(now);
            double dd = distM(lat, lon, s[0], s[1]) + (t.last != null && t.last.ground ? 1e9 : 0);
            if (dd < bd) { bd = dd; best = t; }
        }
        return best;
    }
    private volatile double refLat = Double.NaN, refLon;
    private volatile boolean alive = true, enabled;
    private int src, errors;
    public volatile String status = "vypnuto", source = SOURCES[0][0];
    public volatile long updatedAt;
    private final TileCache.Listener listener;
    private Thread th;

    public AirTraffic(TileCache.Listener l) { listener = l; }

    public void setCenter(double lat, double lon) {
        boolean first = Double.isNaN(refLat);
        refLat = lat; refLon = lon;
        if (first) synchronized (this) { notifyAll(); }
    }
    public List<Plane> planes() { return planes; }

    public synchronized void setEnabled(boolean on) {
        enabled = on;
        if (on && th == null) {
            th = new Thread("adsb") { public void run() { loop(); } };
            th.setDaemon(true);
            th.start();
        }
        if (!on) status = "vypnuto";
        notifyAll();
    }

    public void shutdown() { alive = false; synchronized (this) { notifyAll(); } }

    public static double distM(double la1, double lo1, double la2, double lo2) {
        double dn = (la2 - la1) * 111320.0, de = (lo2 - lo1) * 111320.0 * Math.cos(Math.toRadians((la1 + la2) / 2));
        return Math.hypot(de, dn);
    }

    /** Nejblizsi letadlo ve vzduchu (stojici na zemi jen, kdyz nic neleti), nebo null. */
    public Plane nearest(double lat, double lon, long now) {
        Plane best = null; double bd = 1e18;
        for (Plane p : planes) {
            if (now - p.t > 60000) continue;
            double[] q = p.pos(now);
            double d = distM(lat, lon, q[0], q[1]) + (p.ground ? 1e9 : 0);          // na zemi jen kdyz nic nelita
            if (d < bd) { bd = d; best = p; }
        }
        return best;
    }

    /** Zmena vzdalenosti [m/s]: zaporna = priblizuje se. */
    public static double rangeRate(Plane p, double e, double n) {
        double d = Math.hypot(e, n);
        if (d < 1 || p.ground || Double.isNaN(p.track)) return 0;
        double v = p.gsKt * KT_MS, a = Math.toRadians(p.track);
        return (e * v * Math.sin(a) + n * v * Math.cos(a)) / d;
    }

    private void loop() {
        long wait = 0;
        while (alive) {
            synchronized (this) {
                try { while (alive && (!enabled || Double.isNaN(refLat))) wait(); if (wait > 0) wait(wait); } catch (InterruptedException e) { return; }
            }
            if (!alive) return;
            if (!enabled || Double.isNaN(refLat)) { wait = 0; continue; }
            int code = 0; long retry = 0;
            String[] s = SOURCES[src % SOURCES.length];
            source = s[0];
            HttpURLConnection c = null;
            try {
                c = (HttpURLConnection) new URL(String.format(Locale.US, s[1], refLat, refLon, RADIUS_NM)).openConnection();
                c.setConnectTimeout(8000); c.setReadTimeout(12000);
                c.setRequestProperty("Accept", "application/json");
                c.setRequestProperty("User-Agent", "MAROS-operator/1");
                code = c.getResponseCode();
                if (code == 429) { try { retry = Long.parseLong(c.getHeaderField("Retry-After")) * 1000; } catch (Exception ignored) { } throw new Exception("429"); }
                if (code != 200) throw new Exception("HTTP " + code);
                InputStream in = c.getInputStream();
                ByteArrayOutputStream bo = new ByteArrayOutputStream(32768);
                byte[] b = new byte[8192];
                for (int r; (r = in.read(b)) > 0; ) bo.write(b, 0, r);
                in.close();
                planes = parse(new JSONObject(bo.toString("UTF-8")), System.currentTimeMillis(), refLat, refLon);
                updateTracks(planes);
                updatedAt = System.currentTimeMillis();
                errors = 0;
                status = planes.size() + " letadel · " + s[0];
                wait = POLL_MS;
                if (listener != null) listener.onTile();
            } catch (Throwable e) {
                errors++;
                src++;                                          // dalsi zdroj
                status = "chyba " + (e.getMessage() == null ? "sítě" : e.getMessage()) + " · " + s[0];
                long t = Math.min(POLL_MS * (1L << Math.min(errors, 5)), MAX_BACKOFF_MS);
                if (code == 429) t = Math.max(t, Math.max(30000, retry));
                wait = Math.min(Math.max(t, retry), MAX_BACKOFF_MS);
            } finally {
                if (c != null) c.disconnect();
            }
        }
    }

    static List<Plane> parse(JSONObject o, long now, double rl, double ro) {
        List<Plane> out = new ArrayList<Plane>();
        JSONArray a = o.optJSONArray("ac");
        if (a == null) a = o.optJSONArray("aircraft");
        if (a == null) return out;
        for (int i = 0; i < a.length(); i++) {
            JSONObject j = a.optJSONObject(i);
            if (j == null || !j.has("lat") || !j.has("lon")) continue;
            Plane p = new Plane();
            p.lat = j.optDouble("lat"); p.lon = j.optDouble("lon");
            if (Double.isNaN(p.lat) || Math.abs(p.lat) > 90 || Math.abs(p.lon) > 180) continue;
            p.hex = j.optString("hex", "").trim(); p.call = j.optString("flight", "").trim(); p.type = j.optString("t", "").trim();
            Object alt = j.opt("alt_baro");
            if (alt instanceof String) { p.ground = "ground".equalsIgnoreCase((String) alt); if (p.ground) p.altFt = 0; }
            else if (alt instanceof Number) p.altFt = (int) Math.max(-1500, Math.min(60000, ((Number) alt).doubleValue()));
            if (p.altFt == Integer.MIN_VALUE && j.opt("alt_geom") instanceof Number) p.altFt = j.optInt("alt_geom");
            p.gsKt = Math.max(0, Math.min(2000, j.optDouble("gs", 0)));
            p.track = j.has("track") ? j.optDouble("track") % 360 : j.has("true_heading") ? j.optDouble("true_heading") % 360 : Double.NaN;
            p.vrateFpm = j.optInt("baro_rate", 0);
            double seen = j.optDouble("seen_pos", 0);
            p.t = now - (long) (Math.max(0, Math.min(60, Double.isNaN(seen) ? 0 : seen)) * 1000);
            out.add(p);
        }
        final double fl = rl, fo = ro;
        Collections.sort(out, new Comparator<Plane>() {
            public int compare(Plane x, Plane y) { return Double.compare(distM(fl, fo, x.lat, x.lon), distM(fl, fo, y.lat, y.lon)); }
        });
        return out.size() > 60 ? new ArrayList<Plane>(out.subList(0, 60)) : out;
    }
}
