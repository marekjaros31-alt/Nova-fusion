package cz.maros.phonemodule.operator;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.os.SystemClock;

import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;

/**
 * Vyskova data pro 3D teren mapy operatora: dlazdice Terrarium (AWS elevation-tiles-prod, cely svet, z15 = ~3 m/px v Cesku;
 * stejny zdroj jako PC aplikace). Vyska [m n. m.] = R*256 + G + B/256 - 32768.
 * Ukladaji se trvale do telefonu (filesDir/tiles/terr/15/x/y.img) a do mezipameti modulu (bez internetu se berou odtud).
 */
public class DemCache {

    public static final int Z = 15;
    private static final int MEM = 120;                  // ~30 MB: okruh ~6 km kolem kamery
    /** Jen z pameti, nic nenacitat (vzdaleny teren 3D simulace – jinak by se stovky dlazdic stridaly dokola). */
    public boolean peekOnly;
    private final File dir;
    private final TileCache.Listener listener;
    private final Map<String, float[]> mem = new LinkedHashMap<String, float[]>(MEM, 0.75f, true) {
        @Override protected boolean removeEldestEntry(Map.Entry<String, float[]> e) { return size() > MEM; }
    };
    private final Set<String> pending = new HashSet<String>(), failed = new HashSet<String>();
    private final java.util.LinkedList<int[]> queue = new java.util.LinkedList<int[]>();
    private volatile String module;
    private volatile boolean alive = true;
    private long lastClear;

    /** Zvysi se s kazdou nove nactenou dlazdici (mezipameti odvozenych vysek se podle toho obnovi). */
    public volatile int version;

    public DemCache(File filesDir, TileCache.Listener l) {
        dir = new File(filesDir, "tiles/terr/" + Z);
        listener = l;
        for (int i = 0; i < 2; i++) {
            Thread t = new Thread("dem-" + i) { public void run() { work(); } };
            t.setPriority(Thread.MIN_PRIORITY + 1);
            t.start();
        }
    }

    public void setModule(String url) { module = url == null || url.length() == 0 ? null : url; clearFailed(true); }

    public void clearFailed(boolean now) {
        long t = SystemClock.uptimeMillis();
        if (!now && t - lastClear < 20000) return;
        lastClear = t;
        synchronized (mem) { failed.clear(); }
    }

    public void shutdown() { alive = false; synchronized (mem) { mem.notifyAll(); } }

    public int pendingCount() { synchronized (mem) { return pending.size(); } }
    public int failedCount() { synchronized (mem) { return failed.size(); } }
    public void retryFailed() { synchronized (mem) { failed.clear(); } }
    /** Zrusit cekajici stahovani (panel Data › Zastavit). */
    public void cancelPending() { synchronized (mem) { queue.clear(); pending.clear(); } }

    /** Vyska [m n. m.] v bode zadanem ve svetovych pixelech pri zoomu Z, nebo NaN (data se nacitaji). */
    public double heightWorld(double wx, double wy) {
        int n = 1 << Z;
        double px = wx - 0.5, py = wy - 0.5;
        int x0 = (int) Math.floor(px), y0 = (int) Math.floor(py);
        double fx = px - x0, fy = py - y0;
        double h00 = sample(x0, y0, n), h10 = sample(x0 + 1, y0, n), h01 = sample(x0, y0 + 1, n), h11 = sample(x0 + 1, y0 + 1, n);
        if (Double.isNaN(h00) || Double.isNaN(h10) || Double.isNaN(h01) || Double.isNaN(h11)) return Double.isNaN(h00) ? Double.NaN : h00;
        return (h00 * (1 - fx) + h10 * fx) * (1 - fy) + (h01 * (1 - fx) + h11 * fx) * fy;
    }

    public double height(double lat, double lon) {
        double[] w = OperatorMapView.world(lat, lon, Z);
        return heightWorld(w[0], w[1]);
    }

    /** Čtení výšek z jiného vlákna (vlastní poslední dlaždice – nesdílí {@link #last} s kreslením). */
    public static final class Sampler {
        private final DemCache d; public Sampler(DemCache d) { this.d = d; }
        private float[] lt; private int ltx = -1, lty = -1;
        public double heightWorld(double wx, double wy) {
            int n = 1 << Z;
            double px = wx - 0.5, py = wy - 0.5;
            int x0 = (int) Math.floor(px), y0 = (int) Math.floor(py);
            double fx = px - x0, fy = py - y0;
            double h00 = s(x0, y0, n), h10 = s(x0 + 1, y0, n), h01 = s(x0, y0 + 1, n), h11 = s(x0 + 1, y0 + 1, n);
            if (Double.isNaN(h00) || Double.isNaN(h10) || Double.isNaN(h01) || Double.isNaN(h11)) return Double.isNaN(h00) ? Double.NaN : h00;
            return (h00 * (1 - fx) + h10 * fx) * (1 - fy) + (h01 * (1 - fx) + h11 * fx) * fy;
        }
        private double s(int px, int py, int ntiles) {
            int tx = px >> 8, ty = py >> 8;
            if (ty < 0 || ty >= ntiles) return Double.NaN;
            float[] t;
            if (tx == ltx && ty == lty && lt != null) t = lt;
            else { t = d.tile(((tx % ntiles) + ntiles) % ntiles, ty); if (t == null) return Double.NaN; lt = t; ltx = tx; lty = ty; }
            return t[(py - ty * 256) * 256 + (px - tx * 256)];
        }
    }

    private float[] last;
    private int lastTx = -1, lastTy = -1;

    private double sample(int px, int py, int ntiles) {
        int tx = px >> 8, ty = py >> 8;     // = floor(px / 256) i pro zaporne
        if (ty < 0 || ty >= ntiles) return Double.NaN;
        float[] t;
        if (tx == lastTx && ty == lastTy && last != null) t = last;
        else {
            t = tile(((tx % ntiles) + ntiles) % ntiles, ty);
            if (t == null) return Double.NaN;
            last = t; lastTx = tx; lastTy = ty;
        }
        return t[(py - ty * 256) * 256 + (px - tx * 256)];
    }

    private float[] tile(int x, int y) {
        String k = x + "/" + y;
        synchronized (mem) {
            float[] t = mem.get(k);
            if (t != null) return t;
            if (!peekOnly && !pending.contains(k) && !failed.contains(k)) {
                pending.add(k);
                queue.addFirst(new int[] { x, y });
                mem.notifyAll();
            }
        }
        return null;
    }

    /** Stahnout vyskove dlazdice v obdelniku (co jeste neni v telefonu); vrati pocet. */
    public int prefetchArea(double lat0, double lon0, double lat1, double lon1) {
        double[] a = OperatorMapView.world(Math.max(lat0, lat1), Math.min(lon0, lon1), Z), b = OperatorMapView.world(Math.min(lat0, lat1), Math.max(lon0, lon1), Z);
        int n = 0;
        synchronized (mem) {
            for (int y = (int) (a[1] / 256); y <= (int) (b[1] / 256); y++) for (int x = (int) (a[0] / 256); x <= (int) (b[0] / 256); x++) {
                String k = x + "/" + y;
                if (mem.containsKey(k) || pending.contains(k) || new File(dir, k + ".img").exists()) continue;
                failed.remove(k);
                pending.add(k); queue.addLast(new int[] { x, y }); n++;
            }
            mem.notifyAll();
        }
        return n;
    }

    /** Statistika oblasti {vsech, stazenych, bajtu}. */
    public long[] areaStats(double lat0, double lon0, double lat1, double lon1) {
        double[] a = OperatorMapView.world(Math.max(lat0, lat1), Math.min(lon0, lon1), Z), b = OperatorMapView.world(Math.min(lat0, lat1), Math.max(lon0, lon1), Z);
        long all = 0, have = 0, bytes = 0;
        for (int y = (int) (a[1] / 256); y <= (int) (b[1] / 256); y++) for (int x = (int) (a[0] / 256); x <= (int) (b[0] / 256); x++) {
            long l = new File(dir, x + "/" + y + ".img").length();
            all++; if (l > 0) { have++; bytes += l; }
        }
        return new long[] { all, have, bytes };
    }

    /** Po smazani v panelu Data. */
    public void forget() { synchronized (mem) { mem.clear(); failed.clear(); } last = null; lastTx = -1; version++; }

    private void work() {
        while (alive) {
            int[] j;
            synchronized (mem) {
                while (alive && queue.isEmpty()) { try { mem.wait(1000); } catch (InterruptedException e) { return; } }
                if (!alive) return;
                j = queue.removeFirst();
            }
            float[] h = null;
            try { h = load(j[0], j[1]); } catch (Throwable ignored) { }
            String k = j[0] + "/" + j[1];
            synchronized (mem) {
                pending.remove(k);
                if (h != null) mem.put(k, h); else failed.add(k);
            }
            if (h != null) version++;
            if (h != null && listener != null) listener.onTile();
        }
    }

    private float[] load(int x, int y) throws Exception {
        File f = new File(dir, x + "/" + y + ".img");
        byte[] d = null;
        if (f.exists()) {
            d = readFile(f);
        }
        String mod = module, q = "/tiles?s=terr&z=" + Z + "&x=" + x + "&y=" + y;
        boolean fromNet = false;
        if (d == null) {
            try { d = TileCache.fetch("https://s3.amazonaws.com/elevation-tiles-prod/terrarium/" + Z + "/" + x + "/" + y + ".png"); fromNet = d != null; }
            catch (Throwable ignored) { }
        }
        if (d == null && mod != null) {
            try { d = TileCache.fetch(mod + q, 1500, 4000); } catch (Throwable ignored) { }
        }
        if (d == null) return null;
        BitmapFactory.Options o = new BitmapFactory.Options();
        o.inPreferredConfig = Bitmap.Config.ARGB_8888;
        o.inScaled = false;
        Bitmap b = BitmapFactory.decodeByteArray(d, 0, d.length, o);
        if (b == null || b.getWidth() != 256 || b.getHeight() != 256) return null;
        int[] px = new int[256 * 256];
        b.getPixels(px, 0, 256, 0, 0, 256, 256);
        b.recycle();
        float[] h = new float[256 * 256];
        for (int i = 0; i < px.length; i++) {
            int c = px[i];
            h[i] = ((c >> 16) & 0xFF) * 256f + ((c >> 8) & 0xFF) + (c & 0xFF) / 256f - 32768f;
        }
        if (!f.exists()) {
            f.getParentFile().mkdirs();
            FileOutputStream fo = new FileOutputStream(f);
            try { fo.write(d); } finally { fo.close(); }
        }
        if (fromNet && mod != null) upload(mod + q.replace("/tiles?", "/api/tile?"), d);
        return h;
    }

    private static byte[] readFile(File f) {
        try {
            byte[] b = new byte[(int) f.length()];
            java.io.FileInputStream in = new java.io.FileInputStream(f);
            try { int off = 0, r; while (off < b.length && (r = in.read(b, off, b.length - off)) > 0) off += r; } finally { in.close(); }
            return b;
        } catch (Throwable t) { return null; }
    }

    private static void upload(String u, byte[] d) {
        try {
            HttpURLConnection c = (HttpURLConnection) new URL(u).openConnection();
            c.setConnectTimeout(1500); c.setReadTimeout(4000);
            c.setDoOutput(true); c.setRequestMethod("POST");
            c.setFixedLengthStreamingMode(d.length);
            OutputStream o = c.getOutputStream();
            try { o.write(d); } finally { o.close(); }
            c.getResponseCode();
            c.disconnect();
        } catch (Throwable ignored) { }
    }
}
