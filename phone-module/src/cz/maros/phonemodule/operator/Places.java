package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.net.URLEncoder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Nazvy mest, obci a casti obci z OpenStreetMap (uzly place=*) po dlazdicich:
 * hruba uroven z8 (~100 km) jen mesta, jemna z11 (~12 km) vse. Ulozene v telefonu (filesDir/places), offline.
 */
public class Places {
    public static final int LC = 8, LF = 11;
    /** Druh: 0 velkomesto/mesto (city), 1 mesto (town), 2 obec (village), 3 cast (suburb/quarter), 4 osada (hamlet), 5 ctvrt (neighbourhood). */
    public static final class Place {
        public double lat, lon, wx, wy;                  // wx, wy = svetove px pri z20
        public int rank, pop;
        public String name;
    }

    private static final String[] ENDPOINTS = { "https://overpass-api.de/api/interpreter", "https://overpass.kumi.systems/api/interpreter" };
    private final File dir;
    private final TileCache.Listener listener;
    private final LinkedHashMap<Long, List<Place>> mem = new LinkedHashMap<Long, List<Place>>(64, 0.75f, true);
    private final Map<Long, Double> pending = new HashMap<Long, Double>();
    private final Set<Long> failed = new HashSet<Long>();
    private volatile boolean alive = true;
    private volatile long backoffUntil;
    public volatile String lastError = "";
    private volatile int rev;
    /** Zvýší se při každé nově načtené dlaždici – volající podle toho obnoví svou mezipaměť. */
    public int rev() { return rev; }

    public Places(File filesDir, TileCache.Listener l) {
        dir = new File(filesDir, "places");
        dir.mkdirs();
        listener = l;
        Thread t = new Thread("places") { public void run() { work(); } };
        t.setPriority(Thread.MIN_PRIORITY + 1);
        t.setDaemon(true);
        t.start();
    }

    public void shutdown() { alive = false; synchronized (mem) { mem.notifyAll(); } }

    private static long key(int lvl, int x, int y) { return ((long) lvl << 56) | ((long) (x & 0xFFFFFFF) << 28) | (y & 0xFFFFFFF); }

    /** Mista v obdelniku (svetove px z20); uroven podle zoomu mapy. Chybejici dlazdice se zaradi (bliz stredu drive). */
    public List<Place> in(double wx0, double wy0, double wx1, double wy1, double zoom, double cwx, double cwy) {
        int lvl = zoom < 10.5 ? LC : LF;
        double tw = 256.0 * (1 << (20 - lvl));
        int x0 = (int) Math.floor(wx0 / tw), x1 = (int) Math.floor(wx1 / tw), y0 = (int) Math.floor(wy0 / tw), y1 = (int) Math.floor(wy1 / tw);
        int n = 1 << lvl;
        y0 = Math.max(0, y0); y1 = Math.min(n - 1, y1);
        List<Place> out = new ArrayList<Place>();
        if ((long) (x1 - x0 + 1) * (y1 - y0 + 1) > 48) {          // moc siroko (3D k horizontu): jen okoli stredu
            int cx = (int) Math.floor(cwx / tw), cy = (int) Math.floor(cwy / tw);
            x0 = Math.max(x0, cx - 3); x1 = Math.min(x1, cx + 3); y0 = Math.max(y0, cy - 3); y1 = Math.min(y1, cy + 3);
        }
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) {
            int xx = ((x % n) + n) % n;
            long k = key(lvl, xx, y);
            synchronized (mem) {
                List<Place> l = mem.get(k);
                if (l != null) { out.addAll(l); continue; }
                if (!failed.contains(k)) {
                    double pr = Math.hypot((x + 0.5) * tw - cwx, (y + 0.5) * tw - cwy);
                    Double p = pending.get(k);
                    if (p == null || pr < p) { pending.put(k, pr); mem.notifyAll(); }
                }
            }
        }
        return out;
    }

    private void work() {
        while (alive) {
            long k;
            synchronized (mem) {
                while (alive && (pending.isEmpty() || System.currentTimeMillis() < backoffUntil)) {
                    try { mem.wait(pending.isEmpty() ? 0 : Math.max(50, backoffUntil - System.currentTimeMillis())); } catch (InterruptedException e) { return; }
                }
                if (!alive) return;
                k = -1; double best = Double.MAX_VALUE;
                for (Map.Entry<Long, Double> e : pending.entrySet()) if (e.getValue() < best) { best = e.getValue(); k = e.getKey(); }
                pending.remove(k);
                if (mem.containsKey(k)) continue;
            }
            int lvl = (int) (k >>> 56), x = (int) ((k >> 28) & 0xFFFFFFF), y = (int) (k & 0xFFFFFFF);
            File f = new File(dir, lvl + "_" + x + "_" + y + ".bin");
            List<Place> l = null;
            try { if (f.exists()) l = read(f); } catch (Throwable e) { f.delete(); }
            if (l == null) {
                try { l = download(lvl, x, y); write(f, l); }
                catch (Throwable e) {
                    lastError = String.valueOf(e.getMessage());
                    backoffUntil = System.currentTimeMillis() + (lastError.contains("429") || lastError.contains("504") ? 30000 : 8000);
                    synchronized (mem) { failed.add(k); }
                    final long fk = k;
                    new Thread() { public void run() { try { Thread.sleep(60000); } catch (InterruptedException ignored) { } synchronized (mem) { failed.remove(fk); } } }.start();
                    continue;
                }
            }
            synchronized (mem) {
                mem.put(k, l); rev++;
                while (mem.size() > 80) { Iterator<Long> it = mem.keySet().iterator(); it.next(); it.remove(); }
            }
            if (listener != null) listener.onTile();
        }
    }

    private static double lon(double wx) { return wx / (256.0 * (1 << 20)) * 360 - 180; }
    private static double lat(double wy) { double n = Math.PI - 2 * Math.PI * wy / (256.0 * (1 << 20)); return Math.toDegrees(Math.atan(Math.sinh(n))); }

    private List<Place> download(int lvl, int x, int y) throws Exception {
        double tw = 256.0 * (1 << (20 - lvl));
        double w = lon(x * tw), e = lon((x + 1) * tw), n = lat(y * tw), s = lat((y + 1) * tw);
        String bb = String.format(java.util.Locale.US, "%.5f,%.5f,%.5f,%.5f", s, w, n, e);
        String kinds = lvl == LC ? "^(city|town)$" : "^(city|town|village|suburb|quarter|hamlet|neighbourhood)$";
        String q = "[out:json][timeout:60];node[\"place\"~\"" + kinds + "\"][\"name\"](" + bb + ");out qt;";
        Exception last = null;
        for (String ep : ENDPOINTS) {
            HttpURLConnection c = null;
            try {
                c = (HttpURLConnection) new URL(ep).openConnection();
                c.setConnectTimeout(15000); c.setReadTimeout(90000);
                c.setDoOutput(true);
                c.setRequestProperty("User-Agent", "MAROS-Operator/1 (robot map)");
                c.setRequestProperty("Content-Type", "application/x-www-form-urlencoded");
                OutputStream os = c.getOutputStream();
                os.write(("data=" + URLEncoder.encode(q, "UTF-8")).getBytes("UTF-8"));
                os.close();
                int code = c.getResponseCode();
                if (code != 200) throw new Exception("Overpass HTTP " + code);
                InputStream in = new BufferedInputStream(c.getInputStream());
                ByteArrayOutputStream bo = new ByteArrayOutputStream(1 << 14);
                byte[] buf = new byte[8192];
                for (int r; (r = in.read(buf)) > 0; ) bo.write(buf, 0, r);
                in.close();
                return parse(new JSONObject(bo.toString("UTF-8")));
            } catch (Exception ex) { last = ex; } finally { if (c != null) c.disconnect(); }
        }
        throw last != null ? last : new Exception("Overpass nedostupný");
    }

    static int rank(String p) {
        if ("city".equals(p)) return 0;
        if ("town".equals(p)) return 1;
        if ("village".equals(p)) return 2;
        if ("suburb".equals(p) || "quarter".equals(p)) return 3;
        if ("hamlet".equals(p)) return 4;
        return 5;
    }

    static List<Place> parse(JSONObject o) {
        List<Place> out = new ArrayList<Place>();
        JSONArray el = o.optJSONArray("elements");
        if (el == null) return out;
        for (int i = 0; i < el.length(); i++) {
            JSONObject e = el.optJSONObject(i);
            if (e == null) continue;
            JSONObject t = e.optJSONObject("tags");
            if (t == null) continue;
            String nm = t.optString("name:cs", "");
            if (nm.length() == 0) nm = t.optString("name", "");
            if (nm.length() == 0) continue;
            Place p = new Place();
            p.lat = e.optDouble("lat"); p.lon = e.optDouble("lon");
            p.rank = rank(t.optString("place"));
            String pop = t.optString("population", "").replaceAll("[^0-9]", "");
            try { p.pop = pop.length() > 0 && pop.length() < 10 ? Integer.parseInt(pop) : 0; } catch (Exception ex) { p.pop = 0; }
            p.name = nm;
            double[] w = OsmLayer.w20(p.lat, p.lon);
            p.wx = w[0]; p.wy = w[1];
            out.add(p);
        }
        return out;
    }

    private static void write(File f, List<Place> l) throws Exception {
        File tmp = new File(f.getPath() + ".tmp");
        DataOutputStream o = new DataOutputStream(new BufferedOutputStream(new FileOutputStream(tmp)));
        try {
            o.writeInt(0x504C4331);
            o.writeInt(l.size());
            for (Place p : l) { o.writeDouble(p.lat); o.writeDouble(p.lon); o.writeByte(p.rank); o.writeInt(p.pop); o.writeUTF(p.name); }
        } finally { o.close(); }
        if (!tmp.renameTo(f)) { f.delete(); tmp.renameTo(f); }
    }

    private static List<Place> read(File f) throws Exception {
        DataInputStream in = new DataInputStream(new BufferedInputStream(new FileInputStream(f)));
        try {
            if (in.readInt() != 0x504C4331) throw new Exception("format");
            int n = in.readInt();
            List<Place> l = new ArrayList<Place>(n);
            for (int i = 0; i < n; i++) {
                Place p = new Place();
                p.lat = in.readDouble(); p.lon = in.readDouble(); p.rank = in.readByte(); p.pop = in.readInt(); p.name = in.readUTF();
                double[] w = OsmLayer.w20(p.lat, p.lon);
                p.wx = w[0]; p.wy = w[1];
                l.add(p);
            }
            return l;
        } finally { in.close(); }
    }

    /** Je misto pri tomto zoomu videt? (velka mesta drive, osady az zblizka) */
    public static boolean visible(Place p, double z) {
        switch (p.rank) {
            case 0: return z >= (p.pop >= 200000 ? 5 : p.pop >= 50000 ? 6.5 : 7.5);
            case 1: return z >= (p.pop >= 20000 ? 8.5 : 9.5);
            case 2: return z >= 11.5;
            case 3: return z >= 12.5;
            case 4: return z >= 13.5;
            default: return z >= 14.5;
        }
    }
}
