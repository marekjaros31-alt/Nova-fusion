package cz.maros.phonemodule.operator;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Rect;
import android.os.SystemClock;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Dlazdice pro mapu operatora. Stahuji a ukladaji se JEN v nejvyssim rozliseni zdroje (maxZoom);
 * oddaleny pohled (az o 2 urovne) se sklada jejich zmensenim v telefonu, priblizeni nad maxZoom je zvetseni.
 * Poradi nacitani: od aktualni polohy (setFocus) - nejdriv dlazdice pod polohou, pak nejblizsi kolem a ve smeru jizdy;
 * priorita cekajicich se prepocitava pri kazdem vyberu, takze se fronta preradi hned, jak se poloha nebo smer zmeni.
 * Zdroj: pamet (LRU) -> trvale ulozeni v telefonu (filesDir/tiles, limit 500 MB) -> internet (online)
 * nebo mezipamet modulu (GET /tiles, bez internetu). Stazene z internetu se na pozadi ulozi i do modulu.
 * Zdroje: OpenStreetMap, ortofoto CUZK (Cesko), Esri World Imagery (letecke mimo Cesko).
 * Mapa tak funguje nezavisle na modulu a uz navstivena mista ukaze i bez signalu.
 */
public class TileCache {

    public interface Listener { void onTile(); }

    /** Zdroj dlazdic v XYZ (Web Mercator). */
    public static abstract class Source {
        public final String id, attribution;
        public volatile int maxZoom;
        Source(String id, String attribution, int maxZoom) { this.id = id; this.attribution = attribution; this.maxZoom = maxZoom; }
        abstract String url(int z, int x, int y) throws Exception;
    }

    public static final Source OSM = new Source("osm", "© OpenStreetMap", 19) {
        String url(int z, int x, int y) { return "https://tile.openstreetmap.org/" + z + "/" + x + "/" + y + ".png"; }
    };

    public static final Source ESRI = new Source("esri", "Letecké © Esri World Imagery", 19) {
        String url(int z, int x, int y) {
            return "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/" + z + "/" + y + "/" + x;
        }
    };

    /** Ortofoto CUZK (sluzba ORTOFOTO_WM). Urovne a pocatek mrizky se nactou ze sluzby (?f=pjson), stejne jako v PC aplikaci. */
    public static final Source CUZK = new Source("cuzk", "Ortofoto © ČÚZK", 20) {
        static final String SVC = "https://ags.cuzk.gov.cz/arcgis1/rest/services/ORTOFOTO_WM/MapServer";
        double ox = Double.NaN, oy, tw = 256, th = 256;
        int[] lvl; double[] res;

        synchronized void init() throws Exception {
            if (!Double.isNaN(ox)) return;
            JSONObject ti = new JSONObject(new String(fetch(SVC + "?f=pjson"), "UTF-8")).getJSONObject("tileInfo");
            JSONArray l = ti.getJSONArray("lods");
            int[] lv = new int[l.length()]; double[] rs = new double[l.length()];
            int mz = 0;
            for (int i = 0; i < l.length(); i++) {
                lv[i] = l.getJSONObject(i).getInt("level");
                rs[i] = l.getJSONObject(i).getDouble("resolution");
                for (int z = 0; z <= 22; z++) if (Math.abs(Math.log(rs[i] / zres(z))) < 0.015) mz = Math.max(mz, z);
            }
            tw = ti.optInt("cols", 256); th = ti.optInt("rows", 256);
            oy = ti.getJSONObject("origin").getDouble("y");
            lvl = lv; res = rs;
            maxZoom = Math.max(14, Math.min(20, mz));
            ox = ti.getJSONObject("origin").getDouble("x");
        }

        double zres(int z) { return 2 * Math.PI * 6378137.0 / (256 * Math.pow(2, z)); }

        String url(int z, int x, int y) throws Exception {
            init();
            double target = zres(z), mx = -Math.PI * 6378137.0 + (x + 0.5) * 256 * target, my = Math.PI * 6378137.0 - (y + 0.5) * 256 * target;
            int bi = -1; double best = 1e9;
            for (int i = 0; i < res.length; i++) { double e = Math.abs(Math.log(res[i] / target)); if (e < best) { best = e; bi = i; } }
            if (bi < 0 || best > 0.015) return null;
            long col = (long) Math.floor((mx - ox) / (tw * res[bi])), row = (long) Math.floor((oy - my) / (th * res[bi]));
            return SVC + "/tile/" + lvl[bi] + "/" + row + "/" + col;
        }
    };

    /** Ortofoto CUZK pokryva Cesko, jinde Esri. */
    /** Vsechny zdroje (poradi = cislo ve fronte stahovani; slozka v uložišti = id). */
    public static final Source[] SOURCES = { OSM, ESRI, CUZK };

    public static Source byId(String id) { for (Source s : SOURCES) if (s.id.equals(id)) return s; return null; }

    public static Source aerialFor(double lat, double lon) {
        return lat > 48.5 && lat < 51.1 && lon > 12.0 && lon < 18.9 ? CUZK : ESRI;
    }

    /** Nejhrubsi zobrazovana uroven: o 2 mene nez nejvyssi rozliseni (slozena z 16 dlazdic). */
    public static final int OVERVIEW_LEVELS = 2;

    public static int minLevel(Source s) { return s.maxZoom - OVERVIEW_LEVELS; }

    /** Nejhrubsi uroven velkeho oddaleni: pod minLevel se dlazdice stahuji primo v dane urovni (cela Evropa). */
    public static final int FAR_MIN = 4;

    /** Pocet dlazdic v RAM podle pameti aplikace (POCO stovky, stary Samsung ~100). */
    public static final int MEM = (int) Math.max(100, Math.min(450, Runtime.getRuntime().maxMemory() / 4 / (256 * 256 * 2)));   // max ~75 MB obrazku (+ textury v GPU)
    /** Mez offline uloziste: az 4 GB, nejvys polovina volneho mista (pocita se pri startu). */
    private volatile long MAX_DISK = 1024L * 1024 * 1024;
    private static final int WORKERS = 5;
    private static final long STALE_MS = 4000;

    private final File dir, ovDir;
    /** Hotove oddalene (slozene) dlazdice ulozene v telefonu – oddaleni je pak okamzite i offline. */
    private final Set<String> ovOnDisk = Collections.synchronizedSet(new HashSet<String>());
    private final Set<String> ovLoading = new HashSet<String>();
    private final LinkedBlockingQueue<Object[]> ovQueue = new LinkedBlockingQueue<Object[]>(400);
    private final Listener listener;
    private final Object lock = new Object();
    private final Map<String, Bitmap> mem = new LinkedHashMap<String, Bitmap>(MEM, 0.75f, true) {
        @Override
        protected boolean removeEldestEntry(Map.Entry<String, Bitmap> e) { return size() > MEM; }
    };

    /** Cekajici nacteni dlazdice nejvyssiho rozliseni. */
    private static final class Job {
        Source s; int x, y, z; String k;
        double prio; long wantedAt;
        boolean direct;                       // chce ji mapa primo (ulozit do RAM), ne jen pro slozeni
        boolean bg;                           // prednacteni (dopredu / okoli): az po vsem, co je na obrazovce
    }

    /** Slozena (oddalena) dlazdice, ktera se postupne doplnuje. */
    private static final class Comp {
        String k; Bitmap bmp; Canvas cv; int m, x0, y0, left; long wantedAt; Source s;
        boolean dropped;                      // cast odjela z obrazovky driv, nez se nacetla
    }

    private final Map<String, Job> jobs = new HashMap<String, Job>();             // cekajici (vybira se podle priority)
    private final Set<String> running = new HashSet<String>();
    private final Set<String> failed = new HashSet<String>();
    private final Map<String, Comp> comps = new HashMap<String, Comp>();
    private final Map<String, List<Comp>> waiters = new HashMap<String, List<Comp>>();
    private final Set<String> partial = new HashSet<String>();      // rozpracovane / doplnit, az budou zase videt
    private final Set<String> incomplete = new HashSet<String>();   // nektere casti nejsou k dispozici (do clearFailed)
    private final Paint scalePaint = new Paint(Paint.FILTER_BITMAP_FLAG);
    private final List<Thread> threads = new ArrayList<Thread>();
    private final LinkedBlockingQueue<Object[]> uploads = new LinkedBlockingQueue<Object[]>(300);
    private volatile boolean online = true, alive = true;
    private volatile String module;
    private volatile long offlineUntil;
    private int netFails;
    private long lastClear;

    // ---- stav pro zobrazeni (prubeh stahovani a pamet)
    private final AtomicInteger batchDone = new AtomicInteger(), batchFail = new AtomicInteger();
    private final AtomicInteger fromNet = new AtomicInteger(), fromModule = new AtomicInteger(), toModule = new AtomicInteger();
    private volatile long diskBytes = -1, diskCount;

    public TileCache(final File filesDir, final File cacheDir, Listener l) {
        this.dir = new File(filesDir, "tiles");
        this.ovDir = new File(dir, "ov");
        this.listener = l;
        for (int i = 0; i < WORKERS; i++) {
            Thread t = new Thread("tiles-" + i) { public void run() { work(); } };
            t.setPriority(Thread.MIN_PRIORITY + 1);
            t.start();
            threads.add(t);
        }
        Thread up = new Thread("tiles-upload") { public void run() { uploadLoop(); } };
        up.setPriority(Thread.MIN_PRIORITY);
        up.start();
        threads.add(up);
        new Thread("tiles-disk") { public void run() {
            migrate(new File(cacheDir, "tiles"));
            try {                                                   // mez uloziste podle mista v telefonu
                List<File> all = new ArrayList<File>(); collect(dir, all, 0);
                long used = 0; for (File f : all) used += f.length();
                long free = freeBytes();
                if (free > 0 && userMax <= 0) MAX_DISK = Math.max(300L << 20, Math.min(16384L << 20, (used + free) / 2));   // nejvys 16 GB
                List<File> ov = new ArrayList<File>(); collect(ovDir, ov, 0);
                String base = ovDir.getPath() + "/";
                for (File f : ov) { String p = f.getPath(); if (p.endsWith(".jpg") && p.startsWith(base)) ovOnDisk.add(p.substring(base.length(), p.length() - 4)); }
            } catch (Throwable ignored) { }
            trim();
        } }.start();
        Thread ov = new Thread("tiles-ov") { public void run() { ovLoop(); } };
        ov.setPriority(Thread.MIN_PRIORITY + 1);
        ov.start();
        threads.add(ov);
    }

    public void setOnline(boolean on) { online = on; }

    /** Adresa modulu (http://ip:port) nebo null: bez internetu se dlazdice berou z jeho mezipameti, stazene se do ni ukladaji. */
    public void setModule(String url) {
        module = url == null || url.length() == 0 ? null : url;
        clearFailedNow();
    }

    // ------------------------------------------------------------ stav

    /** Prubeh: {hotovo, celkem v teto davce, nedostupne}; celkem 0 = nic se nestahuje. */
    // ---- fronta offline oblasti: zabalene (zdroj, z, x, y), stahuje se, kdyz mapa nic nechce
    private final LongQueue pre = new LongQueue();
    private int preDone;

    /** Kompaktni fronta cisel long (statisice dlazdic = par MB). */
    static final class LongQueue {
        private long[] a = new long[1024];
        private int h, n;
        int size() { return n; }
        void add(long v) {
            if (n == a.length) { long[] b = new long[a.length * 2]; for (int i = 0; i < n; i++) b[i] = a[(h + i) % a.length]; a = b; h = 0; }
            a[(h + n) % a.length] = v; n++;
        }
        long poll() { long v = a[h]; h = (h + 1) % a.length; n--; return v; }
        void clear() { h = 0; n = 0; if (a.length > 1024) a = new long[1024]; }
    }

    private static int srcIdx(Source s) { for (int i = 0; i < SOURCES.length; i++) if (SOURCES[i] == s) return i; return 0; }

    /** Cekajici dlazdice offline oblasti (stahuji se na pozadi). */
    public int prefetchPending() { synchronized (lock) { return pre.size(); } }

    public void prefetchCancel() { synchronized (lock) { pre.clear(); } }

    /** Zaradit chybejici dlazdice obdelniku urovne z od stredu ven (nejdriv cely vnitrni kruh); vraci pocet. */
    private int enqueueArea(Source s, int z, double lat0, double lon0, double lat1, double lon1, int max) {
        int n = 1 << z;
        double[] a = OperatorMapView.world(Math.max(lat0, lat1), Math.min(lon0, lon1), z), b = OperatorMapView.world(Math.min(lat0, lat1), Math.max(lon0, lon1), z);
        int x0 = (int) (a[0] / 256), y0 = Math.max(0, (int) (a[1] / 256)), x1 = (int) (b[0] / 256), y1 = Math.min(n - 1, (int) (b[1] / 256));
        double cx = (x0 + x1) / 2.0, cy = (y0 + y1) / 2.0;
        int w = x1 - x0 + 1, hh = y1 - y0 + 1;
        long total = (long) w * hh;
        if (total <= 0) return 0;
        // poradi podle vzdalenosti od stredu: ctvercove prstence kolem stredni dlazdice (jen obvod, ne cela plocha)
        int ci = (int) Math.floor(cx), cj = (int) Math.floor(cy);
        int rmax = Math.max(Math.max(ci - x0, x1 - ci), Math.max(cj - y0, y1 - cj));
        int added = 0, si = srcIdx(s);
        for (int r = 0; r <= rmax && added < max; r++) {
            int len = r == 0 ? 1 : 8 * r;
            for (int q = 0; q < len && added < max; q++) {
                int x, y;
                if (r == 0) { x = ci; y = cj; }
                else if (q < 2 * r) { x = ci - r + q; y = cj - r; }                 // horni strana
                else if (q < 4 * r) { x = ci + r; y = cj - r + (q - 2 * r); }       // prava
                else if (q < 6 * r) { x = ci + r - (q - 4 * r); y = cj + r; }       // dolni
                else { x = ci - r; y = cj + r - (q - 6 * r); }                      // leva
                if (x < x0 || x > x1 || y < y0 || y > y1) continue;
                int xx = ((x % n) + n) % n;
                if (new File(dir, key(s, z, xx, y) + ".img").exists()) continue;
                synchronized (lock) { failed.remove(key(s, z, xx, y)); pre.add(((long) si << 58) | ((long) z << 52) | ((long) xx << 26) | y); lock.notifyAll(); }
                added++;
            }
        }
        return added;
    }

    public int[] progress() {
        int q;
        synchronized (lock) { q = jobs.size() + running.size() + pre.size(); }
        int d = batchDone.get();
        return new int[] { d, q > 0 ? d + q : 0, batchFail.get() };
    }

    public boolean offline() { return SystemClock.uptimeMillis() < offlineUntil; }
    public long diskBytes() { return diskBytes; }
    /** Po smazani v panelu Data: znovu spocitat obsah a zapomenout seznam prehledovych dlazdic. */
    public void rescan() {
        synchronized (lock) { mem.clear(); }
        ovOnDisk.clear();
        new Thread("tiles-rescan") { public void run() {
            List<File> ov = new ArrayList<File>(); collect(ovDir, ov, 0);
            String base = ovDir.getPath() + "/";
            for (File f : ov) { String p = f.getPath(); if (p.endsWith(".jpg") && p.startsWith(base)) ovOnDisk.add(p.substring(base.length(), p.length() - 4)); }
            trim();
        } }.start();
    }
    public long diskCount() { return diskCount; }
    public long maxDiskBytes() { return MAX_DISK; }
    public int memCount() { synchronized (lock) { return mem.size(); } }
    public int memMax() { return MEM; }
    public int fromNet() { return fromNet.get(); }
    public int fromModule() { return fromModule.get(); }
    public int toModule() { return toModule.get(); }
    public long freeBytes() {
        try { android.os.StatFs st = new android.os.StatFs(dir.getParentFile().getPath()); return (long) st.getAvailableBlocks() * st.getBlockSize(); }
        catch (Throwable t) { return -1; }
    }

    // ------------------------------------------------------------ disk

    /** Verze 1.8-1.9 ukladaly do cacheDir (system ji muze smazat): presunout do trvaleho ulozeni. */
    private void migrate(File old) {
        File[] fs = old.listFiles();
        if (fs == null) return;
        dir.mkdirs();
        for (File f : fs) {
            boolean numeric = f.getName().matches("\\d+");     // 1.8: tiles/z/x/y.png = OSM
            File t = new File(numeric ? new File(dir, "osm") : dir, f.getName());
            if (numeric) { t.getParentFile().mkdirs(); renameTiles(f, t); }
            else if (!t.exists()) f.renameTo(t);
        }
    }

    private static void renameTiles(File from, File to) {
        if (from.isDirectory()) {
            File[] fs = from.listFiles();
            to.mkdirs();
            if (fs != null) for (File f : fs) renameTiles(f, new File(to, f.getName().replace(".png", ".img")));
            from.delete();
        } else if (!to.exists()) from.renameTo(to);
    }

    /** Spocita obsah; nad limitem smaze nejdele nepouzite dlazdice. */
    private final java.util.concurrent.atomic.AtomicBoolean trimming = new java.util.concurrent.atomic.AtomicBoolean();

    private void trim() {
        if (!trimming.compareAndSet(false, true)) return;               // jen jedno cisteni najednou
        try { trimNow(); } catch (Throwable ignored) { } finally { trimming.set(false); }    // cisteni disku nesmi shodit aplikaci
    }

    private void trimNow() {
        List<File> all = new ArrayList<File>();
        collect(dir, all, 0);
        long sum = 0;
        for (File f : all) sum += f.length();
        if (sum > MAX_DISK) {
            // casy pouziti se behem razeni meni (cteni dlazdic) -> nejdriv zachytit, pak radit podle zachycenych hodnot
            final int n = all.size();
            final long[] tm = new long[n];
            Integer[] idx = new Integer[n];
            for (int i = 0; i < n; i++) { tm[i] = all.get(i).lastModified(); idx[i] = i; }
            java.util.Arrays.sort(idx, new Comparator<Integer>() {
                public int compare(Integer a, Integer b) { long x = tm[a], y = tm[b]; return x < y ? -1 : x > y ? 1 : 0; }
            });
            for (int i = 0; i < n && sum > MAX_DISK * 8 / 10; i++) { File f = all.get(idx[i]); if (pinned(f)) continue; long l = f.length(); if (f.delete()) sum -= l; }
        }
        long n = 0;
        for (File f : all) if (f.exists()) n++;
        diskCount = n;
        diskBytes = sum;
    }

    private static void collect(File d, List<File> out, int depth) {
        File[] fs = d.listFiles();
        if (fs == null || depth > 5) return;
        for (File f : fs) if (f.isDirectory()) collect(f, out, depth + 1); else out.add(f);
    }

    private void save(File f, byte[] d) {
        try {
            f.getParentFile().mkdirs();
            boolean had = f.exists();
            FileOutputStream fo = new FileOutputStream(f);
            try { fo.write(d); } finally { fo.close(); }
            if (!had && diskBytes >= 0) {
                diskBytes += d.length; diskCount++;
                if (diskBytes > MAX_DISK) new Thread("tiles-trim") { public void run() { trim(); } }.start();
            }
        } catch (Throwable ignored) { }
    }

    // ------------------------------------------------------------ sit

    static byte[] fetch(String u) throws Exception { return fetch(u, 4000, 8000); }

    /** Stazeno ze site/modulu celkem (bajty, pozadavky) – rychlost stahovani v panelu Data. */
    public static final java.util.concurrent.atomic.AtomicLong NET_BYTES = new java.util.concurrent.atomic.AtomicLong(), NET_COUNT = new java.util.concurrent.atomic.AtomicLong();
    public static volatile String lastNetError = "";

    static byte[] fetch(String u, int connectMs, int readMs) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(u).openConnection();
        c.setRequestProperty("User-Agent", "MAROS-Phone-Operator/1.11 (robot map)");
        c.setConnectTimeout(connectMs);
        c.setReadTimeout(readMs);
        try {
            int code = c.getResponseCode();
            if (code != 200) { lastNetError = "HTTP " + code + " " + host(u); return null; }
            InputStream in = c.getInputStream();
            ByteArrayOutputStream bo = new ByteArrayOutputStream();
            byte[] buf = new byte[8192];
            int r;
            while ((r = in.read(buf)) > 0) bo.write(buf, 0, r);
            in.close();
            NET_BYTES.addAndGet(bo.size()); NET_COUNT.incrementAndGet();
            return bo.toByteArray();
        } catch (Exception e) { lastNetError = e.getClass().getSimpleName() + " " + host(u); throw e; }
        finally { c.disconnect(); }
    }

    private static String host(String u) { try { return new URL(u).getHost(); } catch (Exception e) { return ""; } }

    public int failedCount() { synchronized (lock) { return failed.size(); } }

    /** Ukladani do modulu bezi zvlast a nebrzdi nacitani mapy. */
    private void uploadLoop() {
        while (alive) {
            Object[] u;
            try { u = uploads.take(); } catch (InterruptedException e) { return; }
            try {
                byte[] d = (byte[]) u[1];
                HttpURLConnection c = (HttpURLConnection) new URL((String) u[0]).openConnection();
                c.setConnectTimeout(1500);
                c.setReadTimeout(4000);
                c.setDoOutput(true);
                c.setRequestMethod("POST");
                c.setFixedLengthStreamingMode(d.length);
                c.setRequestProperty("Content-Type", "application/octet-stream");
                OutputStream o = c.getOutputStream();
                try { o.write(d); } finally { o.close(); }
                if (c.getResponseCode() == 200) toModule.incrementAndGet();
                c.disconnect();
            } catch (Throwable ignored) { }
        }
    }

    private static Bitmap decode(byte[] d) {
        BitmapFactory.Options o = new BitmapFactory.Options();
        o.inPreferredConfig = Bitmap.Config.RGB_565;
        return BitmapFactory.decodeByteArray(d, 0, d.length, o);
    }

    private static String key(Source s, int z, int x, int y) { return s.id + "/" + z + "/" + x + "/" + y; }

    private Bitmap fromModule(String mod, String q, File f) {
        if (mod == null) return null;
        byte[] d = null;
        try { d = fetch(mod + q, 1500, 4000); } catch (Throwable ignored) { }
        Bitmap b = d != null ? decode(d) : null;
        if (b != null) { save(f, d); fromModule.incrementAndGet(); }
        return b;
    }

    /** Dlazdice nejvyssiho rozliseni: disk -> internet (online) / modul (offline). Bezi ve vlakne. */
    /** Dlazdice urovne z primo ze zdroje (maxZoom, nebo hrubsi pri velkem oddaleni); disk, sit, modul. */
    private Bitmap loadMax(Source s, final int z, int x, int y) {
        String k = key(s, z, x, y);
        Bitmap b = null;
        File f = new File(dir, k + ".img");
        String mod = module, q = "/tiles?s=" + s.id + "&z=" + z + "&x=" + x + "&y=" + y;
        try {
            if (f.exists()) {
                BitmapFactory.Options o = new BitmapFactory.Options();
                o.inPreferredConfig = Bitmap.Config.RGB_565;
                b = BitmapFactory.decodeFile(f.getPath(), o);
                if (b != null) { f.setLastModified(System.currentTimeMillis()); return b; }
            }
            boolean off = !online || offline();
            if (off && (b = fromModule(mod, q, f)) != null) return b;        // bez internetu: nejdriv modul
            if (online) {
                byte[] d = null;
                try {
                    String u = s.url(z, x, y);
                    if (u == null && s == CUZK && z < s.maxZoom) u = ESRI.url(z, x, y);   // ortofoto CUZK nema hrube urovne
                    d = u == null ? null : fetch(u);
                } catch (Throwable ignored) { }
                if (d != null && (b = decode(d)) != null) {
                    synchronized (lock) { netFails = 0; offlineUntil = 0; }
                    save(f, d);
                    fromNet.incrementAndGet();
                    if (mod != null) uploads.offer(new Object[] { mod + q.replace("/tiles?", "/api/tile?"), d });
                    return b;
                }
                synchronized (lock) { if (++netFails >= 3) offlineUntil = SystemClock.uptimeMillis() + 30000; }
            }
            if (!off) b = fromModule(mod, q, f);                              // internet selhal: zkusit modul
        } catch (Throwable ignored) { }
        return b;
    }

    // ------------------------------------------------------------ ohnisko: poradi nacitani
    // Mapa / 3D pohled kazdy snimek posle aktualni polohu (robot, operator nebo stred) a smer jizdy.
    // Priorita kazde cekajici dlazdice se z nich POCITA ZNOVU pri kazdem vyberu, takze kdyz se poloha
    // nebo smer zmeni, fronta se hned preradi: nejdriv dlazdice, na ktere poloha primo ukazuje,
    // pak nejblizsi kolem ni, pred vozidlem drive nez za nim.
    private volatile double fX = Double.NaN, fY, fDx, fDy, fMpu;   // svet 0..1 (x vychod, y jih), smer, m na jednotku
    private volatile long fAt;
    private static final long FOCUS_MS = 3000;
    /** Ve smeru jizdy se vzdalenost pocita jen 0,4x, za zady 1,6x. */
    private static final double AHEAD = 0.6;

    /** Aktualni poloha pro poradi nacitani; headingDeg NaN = smer neznamy. */
    public void setFocus(double lat, double lon, double headingDeg) {
        if (Double.isNaN(lat) || Double.isNaN(lon)) { fAt = 0; return; }
        double s = Math.sin(Math.toRadians(Math.max(-85, Math.min(85, lat))));
        fY = 0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI);
        fMpu = 40075016.686 * Math.cos(Math.toRadians(lat));
        if (Double.isNaN(headingDeg)) { fDx = 0; fDy = 0; }
        else { double h = Math.toRadians(headingDeg); fDx = Math.sin(h); fDy = -Math.cos(h); }
        fX = (lon + 180) / 360;
        fAt = SystemClock.uptimeMillis();
    }

    private boolean focusOn() { return !Double.isNaN(fX) && SystemClock.uptimeMillis() - fAt < FOCUS_MS; }

    /** Priorita dlazdice (z, x, y) od ohniska [m]; -1 = ohnisko neni. Mensi = driv. */
    private double prioOf(int z, int x, int y) {
        if (!focusOn()) return -1;
        double n = 1 << z, x0 = x / n, y0 = y / n, w = 1 / n;
        double dx = Math.max(x0 - fX, Math.max(0, fX - (x0 + w))), dy = Math.max(y0 - fY, Math.max(0, fY - (y0 + w)));
        double cx = x0 + w / 2 - fX, cy = y0 + w / 2 - fY;
        if (cx > 0.5) cx -= 1; else if (cx < -0.5) cx += 1;
        double edge = Math.hypot(dx, dy) * fMpu, cen = Math.hypot(cx, cy) * fMpu;
        double d = edge + 0.25 * cen;                        // dlazdice pod polohou = 0 + kousek, pak prstence kolem
        if ((fDx != 0 || fDy != 0) && cen > 1e-3) d *= 1 - AHEAD * (cx * fDx + cy * fDy) * fMpu / cen;
        return d;
    }

    /** Okoli polohy: dlazdice nejvyssiho rozliseni v polomeru r (od stredu ven), aby byly pripravene drive, nez na ne mapa najede. */
    private String lastAround;

    public void prefetchAround(Source s, int r) {
        if (!focusOn()) return;
        int z = s.maxZoom, n = 1 << z, ci = (int) Math.floor(fX * n), cj = (int) Math.floor(fY * n);
        String tag = s.id + "/" + ci + "/" + cj + "/" + r;
        if (tag.equals(lastAround)) return;                    // stejna dlazdice jako minule: nic noveho
        lastAround = tag;
        long now = SystemClock.uptimeMillis();
        for (int ring = 0; ring <= r; ring++) for (int j = cj - ring; j <= cj + ring; j++) for (int i = ci - ring; i <= ci + ring; i++) {
            if (Math.max(Math.abs(i - ci), Math.abs(j - cj)) != ring || j < 0 || j >= n) continue;
            int x = ((i % n) + n) % n;
            String k = key(s, z, x, j);
            synchronized (lock) { if (mem.containsKey(k) || running.contains(k) || jobs.containsKey(k)) continue; }
            if (new File(dir, k + ".img").exists()) continue;
            double p = prioOf(z, x, j);
            synchronized (lock) { want(s, x, j, 1e6 + Math.max(0, p), false, now); }
        }
    }

    // ------------------------------------------------------------ fronta podle priority

    /** Nejdulezitejsi cekajici dlazdice (nejmensi priorita); zastarale (mapa je 2 s nechtela) se zahodi. */
    private Job take() throws InterruptedException {
        synchronized (lock) {
            while (alive) {
                long now = SystemClock.uptimeMillis();
                boolean foc = focusOn();
                Job best = null;
                for (Iterator<Job> it = jobs.values().iterator(); it.hasNext(); ) {
                    Job j = it.next();
                    if (now - j.wantedAt > STALE_MS) { it.remove(); dropWaiter(j.k); continue; }
                    if (foc) { double p = prioOf(j.z, j.x, j.y); if (p >= 0) j.prio = j.bg ? 1e6 + p : p; }   // poloha se mohla posunout
                    if (best == null || j.prio < best.prio) best = j;
                }
                if (best != null) { jobs.remove(best.k); running.add(best.k); return best; }
                while (pre.size() > 0 && !offline()) {                       // nic pro obrazovku: offline oblasti (bez site ceka, nezahodi se)
                    long q = pre.poll();
                    Source s = SOURCES[(int) (q >>> 58)];
                    int z = (int) ((q >>> 52) & 63), x = (int) ((q >>> 26) & 0x3FFFFFF), y = (int) (q & 0x3FFFFFF);
                    String k = key(s, z, x, y);
                    if (failed.contains(k) || running.contains(k) || jobs.containsKey(k) || mem.containsKey(k)) continue;
                    Job j = new Job(); j.s = s; j.z = z; j.x = x; j.y = y; j.k = k; j.prio = 1e9; j.wantedAt = now;
                    running.add(k);
                    preDone++;
                    return j;
                }
                lock.wait(500);
            }
        }
        return null;
    }

    private void dropWaiter(String k) {
        List<Comp> w = waiters.remove(k);
        if (w != null) for (Comp c : w) { c.dropped = true; if (--c.left <= 0) finish(c); }
    }

    private void work() {
        while (alive) {
            Job j;
            try { j = take(); } catch (InterruptedException e) { return; }
            if (j == null) return;
            Bitmap b = null;
            try { b = loadMax(j.s, j.z, j.x, j.y); } catch (Throwable ignored) { }
            List<Comp> w;
            boolean stored = false;
            synchronized (lock) {
                running.remove(j.k);
                batchDone.incrementAndGet();
                if (b == null) { batchFail.incrementAndGet(); failed.add(j.k); }
                else if (j.direct || peekDirectWanted(j.k)) { mem.put(j.k, b); stored = true; }
                w = waiters.remove(j.k);
                if (w != null) for (Comp c : w) c.left--;
                if (jobs.isEmpty() && running.isEmpty()) { /* davka hotova, pocitadla zustanou do dalsi */ }
            }
            if (b != null && w != null) for (Comp c : w) paint(c, j.x, j.y, b);
            if (w != null) synchronized (lock) { for (Comp c : w) if (c.left <= 0) finish(c); }
            if (b != null && !stored && w == null) b.recycle();                   // jen na disk (offline oblast): RAM hned uvolnit
            if (listener != null && (stored || w != null)) listener.onTile();     // stahovani oblasti neprekresluje mapu
        }
    }

    private final Set<String> directWanted = new HashSet<String>();

    private boolean peekDirectWanted(String k) { return directWanted.remove(k); }

    private void paint(Comp c, int x, int y, Bitmap b) {
        int i = x - c.x0, j = y - c.y0, m = c.m;
        synchronized (c.bmp) { c.cv.drawBitmap(b, null, new Rect(i * 256 / m, j * 256 / m, (i + 1) * 256 / m, (j + 1) * 256 / m), scalePaint); }
    }

    /** Slozena hotova (nebo uz nic necekame): uz neni "rozpracovana". */
    private void finish(Comp c) {
        if (comps.get(c.k) == c) comps.remove(c.k);
        if (c.dropped) return;                           // zustava k doplneni, az bude zase na obrazovce
        partial.remove(c.k);
        for (int j = 0; j < c.m; j++) for (int i = 0; i < c.m; i++)
            if (failed.contains(key(c.s, c.s.maxZoom, c.x0 + i, c.y0 + j))) { incomplete.add(c.k); return; }
        if (!ovOnDisk.contains(c.k)) ovQueue.offer(new Object[] { c.k, c.bmp });     // kompletni: ulozit do telefonu
    }

    /** Vlakno oddalenych dlazdic: ukladani hotovych (JPEG) a nacitani ulozenych. */
    private void ovLoop() {
        while (alive) {
            Object[] o;
            try { o = ovQueue.take(); } catch (InterruptedException e) { return; }
            String k = (String) o[0];
            File f = new File(ovDir, k + ".jpg");
            try {
                if (o[1] != null) {                                // ulozit
                    ByteArrayOutputStream bo = new ByteArrayOutputStream(24000);
                    Bitmap b = (Bitmap) o[1];
                    synchronized (b) { b.compress(Bitmap.CompressFormat.JPEG, 88, bo); }
                    save(f, bo.toByteArray());
                    ovOnDisk.add(k);
                } else {                                           // nacist
                    BitmapFactory.Options op = new BitmapFactory.Options();
                    op.inPreferredConfig = Bitmap.Config.RGB_565;
                    Bitmap b = f.exists() ? BitmapFactory.decodeFile(f.getPath(), op) : null;
                    synchronized (lock) {
                        ovLoading.remove(k);
                        if (b == null) ovOnDisk.remove(k);
                        else if (!mem.containsKey(k) || partial.contains(k)) {
                            mem.put(k, b); partial.remove(k); comps.remove(k); incomplete.remove(k);
                        }
                    }
                    if (b != null) { f.setLastModified(System.currentTimeMillis()); if (listener != null) listener.onTile(); }
                }
            } catch (Throwable t) { synchronized (lock) { ovLoading.remove(k); } }
        }
    }

    /** Zaradit (nebo obnovit) nacteni dlazdice nejvyssiho rozliseni s prioritou. Volat pod zamkem. */
    private boolean want(Source s, int x, int y, double prio, boolean direct, long now) { return want(s, s.maxZoom, x, y, prio, direct, now); }

    private boolean want(Source s, int z, int x, int y, double prio, boolean direct, long now) {
        String k = key(s, z, x, y);
        if (failed.contains(k)) return false;
        if (running.contains(k)) { if (direct) directWanted.add(k); return true; }
        Job j = jobs.get(k);
        if (j == null) {
            if (jobs.isEmpty() && running.isEmpty() && pre.size() == 0) { batchDone.set(0); batchFail.set(0); }
            j = new Job(); j.s = s; j.z = z; j.x = x; j.y = y; j.k = k; j.prio = prio; j.bg = !direct && prio >= 1e6;
            jobs.put(k, j);
            lock.notifyAll();
        } else if (prio < j.prio || now - j.wantedAt > 300) {
            j.prio = prio;
            if (prio < 1e6) j.bg = false;              // uz ji chce i obrazovka
        }
        j.wantedAt = now;
        j.direct |= direct;
        return true;
    }

    // ------------------------------------------------------------ verejne

    /** Jen z pameti (pro nahradni zobrazeni z hrubsi urovne). */
    /** Je dlazdice v RAM jen rozpracovana (cast chybi)? */
    public boolean isPartial(Source s, int z, int x, int y) {
        int n = 1 << z;
        synchronized (lock) { return partial.contains(key(s, z, ((x % n) + n) % n, y)); }
    }

    public Bitmap peek(Source s, int z, int x, int y) {
        int n = 1 << z;
        if (y < 0 || y >= n) return null;
        synchronized (lock) { return mem.get(key(s, z, ((x % n) + n) % n, y)); }
    }

    /**
     * Dlazdice urovne z (minLevel..maxZoom) nebo null (pak se nacte a zavola se listener).
     * prio: mensi = dulezitejsi (mapa posila vzdalenost od robota/operatora zvyhodnenou ve smeru jizdy).
     * z = maxZoom: primo; nizsi z: slozena zmensenim dlazdic nejvyssiho rozliseni, doplnuje se postupne.
     */
    public Bitmap get(Source s, int z, int x, int y, double prio) {
        if (z > s.maxZoom || z < FAR_MIN) return null;
        int n = 1 << z;
        if (y < 0 || y >= n) return null;
        x = ((x % n) + n) % n;
        String k = key(s, z, x, y);
        long now = SystemClock.uptimeMillis();
        double fp = prioOf(z, x, y);
        if (fp >= 0) prio = fp;                            // poradi od aktualni polohy a smeru jizdy
        synchronized (lock) {
            Bitmap b = mem.get(k);
            if (z < minLevel(s)) {                         // velke oddaleni: primo stazena hruba dlazdice
                if (b == null) want(s, z, x, y, prio, true, now);
                return b;
            }
            if (z == s.maxZoom) {
                if (b == null) want(s, x, y, prio, true, now);
                return b;
            }
            Comp c = comps.get(k);
            if (c != null && c.left <= 0) { finish(c); c = null; }
            if (c != null) {                               // rozpracovana: obnovit zajem o chybejici casti
                c.wantedAt = now;
                for (int j = 0; j < c.m; j++) for (int i = 0; i < c.m; i++) {
                    String ck = key(s, s.maxZoom, c.x0 + i, c.y0 + j);
                    Job jb = jobs.get(ck);
                    if (jb != null) { jb.wantedAt = now; double cp = childPrio(s, c.x0 + i, c.y0 + j, prio); if (cp < jb.prio) jb.prio = cp; jb.bg = false; }
                }
                return b;
            }
            if (b != null && !partial.contains(k)) return b;
            if (ovOnDisk.contains(k)) {                        // ulozena v telefonu: nacist na pozadi, zatim nahrada
                if (ovLoading.add(k) && !ovQueue.offer(new Object[] { k, null })) ovLoading.remove(k);
                return b;
            }
            // nova (nebo doplneni neuplne) slozena dlazdice
            c = new Comp();
            c.k = k; c.s = s; c.m = 1 << (s.maxZoom - z); c.x0 = x * c.m; c.y0 = y * c.m; c.wantedAt = now;
            c.bmp = b != null ? b : Bitmap.createBitmap(256, 256, Bitmap.Config.RGB_565);
            c.cv = new Canvas(c.bmp);
            if (b == null) {                                  // podklad: hrubsi nebo jemnejsi uroven z pameti, jinak tmava
                c.cv.drawColor(Color.rgb(16, 20, 24));
                boolean bg = false;
                for (int up = 1; up <= 4 && z - up >= FAR_MIN && !bg; up++) {
                    Bitmap pb = mem.get(key(s, z - up, x >> up, y >> up));
                    if (pb == null) continue;
                    int q = 256 >> up, sl = (x & ((1 << up) - 1)) * q, st = (y & ((1 << up) - 1)) * q;
                    c.cv.drawBitmap(pb, new Rect(sl, st, sl + q, st + q), new Rect(0, 0, 256, 256), scalePaint); bg = true;
                }
                if (!bg && z + 1 <= s.maxZoom) for (int j = 0; j < 2; j++) for (int i = 0; i < 2; i++) {
                    Bitmap cb = mem.get(key(s, z + 1, x * 2 + i, y * 2 + j));
                    if (cb != null) c.cv.drawBitmap(cb, null, new Rect(i * 128, j * 128, i * 128 + 128, j * 128 + 128), scalePaint);
                }
            }
            List<int[]> ready = new ArrayList<int[]>();
            for (int j = 0; j < c.m; j++) for (int i = 0; i < c.m; i++) {
                int cx = c.x0 + i, cy = c.y0 + j;
                String ck = key(s, s.maxZoom, cx, cy);
                Bitmap cb = mem.get(ck);
                if (cb != null) { ready.add(new int[] { cx, cy }); continue; }
                if (want(s, cx, cy, childPrio(s, cx, cy, prio), false, now)) {
                    List<Comp> w = waiters.get(ck);
                    if (w == null) { w = new ArrayList<Comp>(2); waiters.put(ck, w); }
                    w.add(c);
                    c.left++;
                }
            }
            mem.put(k, c.bmp);
            partial.add(k);
            if (c.left > 0) comps.put(k, c); else finish(c);
            for (int[] r : ready) paint(c, r[0], r[1], mem.get(key(s, s.maxZoom, r[0], r[1])));
            return b != null ? b : (ready.isEmpty() ? null : c.bmp);
        }
    }

    /** Cast slozene dlazdice: vlastni vzdalenost od polohy (cast pod polohou drive nez vzdalenejsi casti teze dlazdice). */
    private double childPrio(Source s, int x, int y, double parent) {
        double p = prioOf(s.maxZoom, x, y);
        return p >= 0 ? p + 1 : parent + 1;
    }

    /** Prednacteni dlazdice nejvyssiho rozliseni dopredu (ve smeru jizdy), s nizsi prioritou; nic se nekresli. */
    public void prefetch(Source s, int x, int y, double prio) {
        int n = 1 << s.maxZoom;
        if (y < 0 || y >= n) return;
        x = ((x % n) + n) % n;
        long now = SystemClock.uptimeMillis();
        synchronized (lock) {
            String k = key(s, s.maxZoom, x, y);
            if (mem.containsKey(k)) return;
            if (new File(dir, k + ".img").exists()) return;     // uz je v telefonu
            double p = prioOf(s.maxZoom, x, y);
            want(s, x, y, p >= 0 ? 1e6 + p : prio, false, now);
        }
    }

    // ------------------------------------------------------------ oblasti pro offline (panel Data)

    /** Oblasti {lat0, lon0, lat1, lon1}, jejichz dlazdice cisteni nemaze. */
    private volatile List<double[]> pins = new ArrayList<double[]>();
    private volatile long userMax = -1;

    public void setPins(List<double[]> p) { pins = new ArrayList<double[]>(p); }

    /** Mez uloziste dlazdic [B] nastavena uzivatelem (-1 = automaticky podle volneho mista). */
    public void setMaxDisk(long bytes) {
        userMax = bytes;
        if (bytes > 0) { MAX_DISK = bytes; new Thread("tiles-trim") { public void run() { trim(); } }.start(); }
    }

    /** Zaradit vsechny dlazdice nejvyssiho rozliseni v obdelniku (nizka priorita); vrati pocet novych. */
    public int prefetchArea(Source s, double lat0, double lon0, double lat1, double lon1, int max) {
        return enqueueArea(s, s.maxZoom, lat0, lon0, lat1, lon1, max);
    }

    /** Stahnout uroven z v obdelniku (z < minLevel: prime hrube dlazdice). */
    public int prefetchLevel(Source s, int z, double lat0, double lon0, double lat1, double lon1, int max) {
        if (z >= minLevel(s) || z < FAR_MIN) return 0;
        return enqueueArea(s, z, lat0, lon0, lat1, lon1, max);
    }

    /**
     * Hrube urovne pro oddaleni a dohled 3D simulace: z10–12 v okoli +30 km, z13 az minLevel−1 v oblasti.
     * (Urovne minLevel..maxZoom−1 se skladaji z nejpodrobnejsich v telefonu.)
     */
    public int prefetchCoarse(Source s, double lat0, double lon0, double lat1, double lon1) {
        double la = (lat0 + lat1) / 2, dla = 30000 / 111320.0, dlo = 30000 / (111320.0 * Math.cos(Math.toRadians(la)));
        int n = 0;
        for (int z = 10; z <= 12; z++) n += prefetchLevel(s, z, Math.min(lat0, lat1) - dla, Math.min(lon0, lon1) - dlo, Math.max(lat0, lat1) + dla, Math.max(lon0, lon1) + dlo, 4000);
        for (int z = 13; z < minLevel(s); z++) n += prefetchLevel(s, z, lat0, lon0, lat1, lon1, 20000);
        return n;
    }

    /** Soubor dlazdice v telefonu (pro nahledy a statistiky). */
    public File tileFile(Source s, int z, int x, int y) { return new File(dir, key(s, z, x, y) + ".img"); }

    /** Statistika oblasti: {vsech, stazenych, bajtu} nejpodrobnejsi urovne + bajty hrubych urovni. */
    public long[] areaStats(Source s, double lat0, double lon0, double lat1, double lon1) {
        long all = 0, have = 0, bytes = 0;
        for (int z = 13; z <= s.maxZoom; z++) {
            if (z >= minLevel(s) && z < s.maxZoom) continue;
            int n = 1 << z;
            double[] a = OperatorMapView.world(Math.max(lat0, lat1), Math.min(lon0, lon1), z), b = OperatorMapView.world(Math.min(lat0, lat1), Math.max(lon0, lon1), z);
            int x0 = (int) (a[0] / 256), y0 = (int) (a[1] / 256), x1 = (int) (b[0] / 256), y1 = (int) (b[1] / 256);
            for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) {
                File f = new File(dir, key(s, z, ((x % n) + n) % n, y) + ".img");
                long l = f.length();
                if (z == s.maxZoom) { all++; if (l > 0) have++; }
                bytes += l;
            }
        }
        return new long[] { all, have, bytes };
    }

    /** Smazat dlazdice zdroje v obdelniku (z >= 13), krome tech v jinych chranenych oblastech; vraci {souboru, bajtu}. */
    public long[] deleteArea(Source s, double lat0, double lon0, double lat1, double lon1, List<double[]> keep) {
        long cnt = 0, bytes = 0;
        for (int z = 13; z <= s.maxZoom; z++) {
            int n = 1 << z;
            double[] a = OperatorMapView.world(Math.max(lat0, lat1), Math.min(lon0, lon1), z), b = OperatorMapView.world(Math.min(lat0, lat1), Math.max(lon0, lon1), z);
            int x0 = (int) (a[0] / 256), y0 = (int) (a[1] / 256), x1 = (int) (b[0] / 256), y1 = (int) (b[1] / 256);
            for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) {
                int xx = ((x % n) + n) % n;
                File f = new File(dir, key(s, z, xx, y) + ".img");
                if (!f.exists()) continue;
                double lon = (xx + 0.5) / n * 360 - 180, lat = Math.toDegrees(Math.atan(Math.sinh(Math.PI * (1 - 2 * (y + 0.5) / n))));
                boolean kept = false;
                for (double[] k : keep) if (lat >= Math.min(k[0], k[2]) && lat <= Math.max(k[0], k[2]) && lon >= Math.min(k[1], k[3]) && lon <= Math.max(k[1], k[3])) kept = true;
                if (kept) continue;
                long l = f.length();
                if (f.delete()) { cnt++; bytes += l; }
                synchronized (lock) { mem.remove(key(s, z, xx, y)); }
            }
        }
        return new long[] { cnt, bytes };
    }

    /** Pocet dlazdic v obdelniku a kolik uz jich je v telefonu. */
    public int[] areaCount(Source s, double lat0, double lon0, double lat1, double lon1) {
        int z = s.maxZoom;
        double[] a = OperatorMapView.world(Math.max(lat0, lat1), Math.min(lon0, lon1), z), b = OperatorMapView.world(Math.min(lat0, lat1), Math.max(lon0, lon1), z);
        int x0 = (int) (a[0] / 256), y0 = (int) (a[1] / 256), x1 = (int) (b[0] / 256), y1 = (int) (b[1] / 256);
        int all = (x1 - x0 + 1) * (y1 - y0 + 1), have = 0, n = 1 << z;
        if (all > 200000) return new int[] { all, -1 };
        for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) if (new File(dir, key(s, z, ((x % n) + n) % n, y) + ".img").exists()) have++;
        return new int[] { all, have };
    }

    /** Je soubor dlazdice (cesta pod tiles/) v chranene oblasti? */
    private boolean pinned(File f) {
        List<double[]> ps = pins;
        String rel = f.getPath().substring(dir.getPath().length() + 1);
        String[] q = rel.split("/");
        if (q.length < 4) return false;
        try {
            if (Integer.parseInt(q[q.length - 3]) <= 12) return true;             // hrube urovne (oddaleni, dohled 3D): male, nemazat
            if (ps.isEmpty()) return false;
            int z = Integer.parseInt(q[q.length - 3]), x = Integer.parseInt(q[q.length - 2]), y = Integer.parseInt(q[q.length - 1].substring(0, q[q.length - 1].indexOf('.')));
            double n = 1 << z;
            double lon = (x + 0.5) / n * 360 - 180, lat = Math.toDegrees(Math.atan(Math.sinh(Math.PI * (1 - 2 * (y + 0.5) / n))));
            for (double[] b : ps) if (lat >= Math.min(b[0], b[2]) && lat <= Math.max(b[0], b[2]) && lon >= Math.min(b[1], b[3]) && lon <= Math.max(b[1], b[3])) return true;
        } catch (Exception ignored) { }
        return false;
    }

    public void clearFailedNow() {
        lastClear = System.currentTimeMillis();
        synchronized (lock) {
            failed.clear();
            for (String k : incomplete) mem.remove(k);    // neuplne slozene poskladat znovu
            incomplete.clear();
            offlineUntil = 0; netFails = 0;
            lock.notifyAll();
        }
    }

    /** Nestazene dlazdice zkusit znovu (nejvys jednou za 20 s, napr. po navratu signalu). */
    public void clearFailed() {
        if (System.currentTimeMillis() - lastClear < 20000) return;
        clearFailedNow();
    }

    public void shutdown() {
        alive = false;
        synchronized (lock) { lock.notifyAll(); }
        for (Thread t : threads) t.interrupt();
    }
}
