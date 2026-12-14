package cz.maros.phonemodule;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.ArrayList;
import java.util.List;

/**
 * Zaznam trasy v modulu: robot (GPS modulu) a operator (poloha z POST /api/operator).
 * Bod [lat, lon, cas, nadmorska vyska] se prida po posunu o 1 m (operator 2 m), nejvys 5000 bodu na trasu. Uklada se do filesDir/track.json,
 * takze trasa vydrzi i restart. GET /api/track ji vrati mape (web GUI, MAROS Mobile, rezim Operator).
 */
public class TrackLog {

    private static final int MAX = 5000;
    private final File file;
    private final List<double[]> robot = new ArrayList<double[]>(), operator = new ArrayList<double[]>();
    private boolean dirty;
    private long savedAt;

    public TrackLog(File dir) {
        file = new File(dir, "track.json");
        load();
    }

    private static double dist(double a, double b, double c, double e) {
        double p1 = Math.toRadians(a), p2 = Math.toRadians(c), dp = Math.toRadians(c - a), dl = Math.toRadians(e - b);
        double h = Math.sin(dp / 2) * Math.sin(dp / 2) + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) * Math.sin(dl / 2);
        return 2 * 6371000 * Math.asin(Math.sqrt(h));
    }

    private void add(List<double[]> l, double lat, double lon, double alt, double minM) {
        if (Double.isNaN(lat) || Double.isNaN(lon) || (lat == 0 && lon == 0)) return;
        synchronized (this) {
            double[] last = l.isEmpty() ? null : l.get(l.size() - 1);
            if (last != null && dist(last[0], last[1], lat, lon) < minM) return;
            l.add(new double[] { lat, lon, System.currentTimeMillis() / 1000, alt });
            if (l.size() > MAX) l.remove(0);
            dirty = true;
        }
    }

    /** GPS modulu (presnost v m, nebo <= 0 = neznama). */
    /** GPS modulu (presnost v m, nebo <= 0 = neznama; nadmorska vyska nebo NaN). */
    public void robot(double lat, double lon, double acc, double alt) { if (acc <= 0 || acc < 30) add(robot, lat, lon, alt, 1); }

    public void operator(double lat, double lon, double acc, double alt) { if (acc <= 0 || acc < 30) add(operator, lat, lon, alt, 2); }

    public synchronized void clear() { robot.clear(); operator.clear(); dirty = true; save(); }

    public synchronized JSONObject json() {
        JSONObject o = new JSONObject();
        try { o.put("robot", arr(robot)); o.put("operator", arr(operator)); } catch (Exception ignored) { }
        return o;
    }

    private static JSONArray arr(List<double[]> l) throws Exception {
        JSONArray a = new JSONArray();
        for (double[] p : l) {
            JSONArray q = new JSONArray();
            q.put(Math.round(p[0] * 1e7) / 1e7); q.put(Math.round(p[1] * 1e7) / 1e7); q.put((long) p[2]);
            if (p.length > 3 && !Double.isNaN(p[3])) q.put(Math.round(p[3] * 10) / 10.0);   // nadmorska vyska
            a.put(q);
        }
        return a;
    }

    /** Ulozit nejvys jednou za 30 s (nebo hned s force). */
    public synchronized void maybeSave(boolean force) {
        if (!dirty || (!force && System.currentTimeMillis() - savedAt < 30000)) return;
        save();
    }

    private void save() {
        try {
            File tmp = new File(file.getPath() + ".tmp");
            FileOutputStream o = new FileOutputStream(tmp);
            try { o.write(json().toString().getBytes("UTF-8")); } finally { o.close(); }
            if (file.exists()) file.delete();
            tmp.renameTo(file);
            dirty = false;
            savedAt = System.currentTimeMillis();
        } catch (Exception ignored) { }
    }

    private void load() {
        if (!file.isFile()) return;
        try {
            byte[] b = new byte[(int) file.length()];
            FileInputStream in = new FileInputStream(file);
            try { int off = 0, r; while (off < b.length && (r = in.read(b, off, b.length - off)) > 0) off += r; } finally { in.close(); }
            JSONObject o = new JSONObject(new String(b, "UTF-8"));
            read(robot, o.optJSONArray("robot"));
            read(operator, o.optJSONArray("operator"));
        } catch (Exception ignored) { }
    }

    private static void read(List<double[]> l, JSONArray a) {
        for (int i = 0; a != null && i < a.length(); i++) {
            JSONArray p = a.optJSONArray(i);
            if (p != null && p.length() >= 2) l.add(new double[] { p.optDouble(0), p.optDouble(1), p.optDouble(2, 0), p.optDouble(3, Double.NaN) });
        }
    }
}
