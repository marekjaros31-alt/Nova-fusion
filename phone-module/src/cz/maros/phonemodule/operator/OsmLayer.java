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
 * Budovy (3D modely z obrysu a vysky) a silnice z OpenStreetMap (Overpass API) po dlazdicich z15 (~0,8 km).
 * Stazene se ukladaji do filesDir/osm (binarne), takze podruhe funguji i bez internetu. Souradnice = svetove px pri z20.
 */
public class OsmLayer {
    public static final int Z = 15, ZW = 20;
    private static final int TILE_W = 256 << (ZW - Z);      // 8192 px z20 na dlazdici z15
    private static final String[] ENDPOINTS = { "https://overpass-api.de/api/interpreter", "https://overpass.kumi.systems/api/interpreter" };
    private static final int MEM = 48;

    /** Budova: obrys (px z20), vyska strechy a spodku [m], barva sten, obalovy obdelnik. */
    public static final class Bld {
        public double[] x, y;
        public float h, minH;
        public int color;
        public double x0, y0, x1, y1, cx, cy;
        public boolean ccw;                                  // obrys proti smeru hodin (v E/N)
        public float base = Float.NaN;                       // teren pod budovou [m n. m.] (z vyskovych dat, jednou)
        public int[] roof;                                   // trojúhelníky střechy (OpenGL), spočítané jednou
        public int roofCol;                                  // barva střechy z ortofota (0 = zatím neznámá)
        /** Tvar střechy z ortofota: 0 neznámý (valba), 1 sedlová s hřebenem podél hrany 0, 2 podél hrany 1, 3 plochá. */
        public byte ridge;
        /** Velká plochá střecha: mřížka barev z ortofota (fotografická textura), krok texStep [px z20] od (x0, y0); null = jen roofCol. */
        public int[] roofTex; public int texW, texH; public double texStep;
    }

    /** Silnice: lomena cara (px z20), sirka [m], druh (0 dalnice .. 6 pesina), most. */
    public static final class Road {
        public double[] x, y;
        public float w;
        public int kind;
        public boolean bridge;
        public String name = "";                             // nazev ulice / silnice, jinak cislo (ref)
        public double x0, y0, x1, y1;
        /** Zhustena osa (body po <= 15 m, px z20) a teren pod ni [m n. m.] – aby cara ve 3D lezela na terenu. */
        public double[] sx, sy;
        public float[] sh;
        public int shVer = -1;
        /** Mezipaměť pro OpenGL: zhuštěná osa po ~8 m v (e, n) a terén pod ní; obnovuje se jen občas (terén se donačítá). */
        public double[] gE, gN, gG; public int gK = -1; public long gAt; public boolean gTer; public double gOx = Double.NaN;
        public boolean shDone;
        /** Chodník podle OSM: -1 = neuvedeno (dopočítá se podle zástavby), jinak bity 1 vlevo, 2 vpravo, 8 = zakreslený zvlášť. */
        public int sidewalk = -1;
        /** service: 1 = ulička parkoviště, 2 = vjezd, 3 = průchod/alej. */
        public int service, layer;
        public boolean tunnel, track, unpaved, footSidewalk;
        private long key;
        /** Klíč podle souřadnic (stejná cesta z více dlaždic má stejný). */
        public long key() { if (key == 0) key = RoadNet.wayKey(x, y) | 1; return key; }
    }
    /** Plocha: 1 = parkoviště, 2 = pěší zóna / náměstí (px z20, uzavřený obrys bez opakování prvního bodu). */
    public static final class Area {
        public double[] x, y; public int type; public double x0, y0, x1, y1;
        /** Voda (type 3): začátky kruhů v x/y (vnější i ostrovy, sudá-lichá), null = jeden kruh; sub 0 rybník / jezero, 1 řeka, 2 nádrž. */
        public int[] ring; public int sub; public long id;
    }

    /** Teren pod budovou (uklada se, az jsou vyskova data). */
    public static double base(Bld b, DemCache dem) {
        if (Float.isNaN(b.base)) { double h = dem.heightWorld(b.cx / 32, b.cy / 32); if (!Double.isNaN(h)) b.base = (float) h; return h; }
        return b.base;
    }

    /** Zhustena osa silnice s vyskami terenu (dopocitava se, dokud vsechna vyskova data nejsou nactena). */
    public static void prep(Road r, DemCache dem) {
        if (r.sx == null) {
            double k = 1 / (156543.03392 * Math.cos(Math.toRadians(lat(r.y[0]))) / (1 << ZW));    // px z20 na metr
            double step = 15 * k;
            ArrayList<Double> xs = new ArrayList<Double>(), ys = new ArrayList<Double>();
            for (int i = 0; i < r.x.length; i++) {
                if (i > 0) {
                    double dx = r.x[i] - r.x[i - 1], dy = r.y[i] - r.y[i - 1];
                    int n = (int) Math.min(40, Math.floor(Math.hypot(dx, dy) / step));
                    for (int j = 1; j <= n; j++) { xs.add(r.x[i - 1] + dx * j / (n + 1)); ys.add(r.y[i - 1] + dy * j / (n + 1)); }
                }
                xs.add(r.x[i]); ys.add(r.y[i]);
            }
            r.sx = new double[xs.size()]; r.sy = new double[ys.size()];
            for (int i = 0; i < r.sx.length; i++) { r.sx[i] = xs.get(i); r.sy[i] = ys.get(i); }
            r.sh = new float[r.sx.length];
        }
        if (r.shDone || r.shVer == dem.version) return;
        r.shVer = dem.version;
        boolean all = true;
        for (int i = 0; i < r.sx.length; i++) {
            double h = dem.heightWorld(r.sx[i] / 32, r.sy[i] / 32);
            r.sh[i] = (float) h;
            if (Double.isNaN(h)) all = false;
        }
        r.shDone = all;
    }

    public static final class Tile {
        public final int tx, ty;
        public final List<Bld> b = new ArrayList<Bld>();
        public final List<Road> r = new ArrayList<Road>();
        public final List<Road> rail = new ArrayList<Road>();     // koleje: kind RAIL / TRAM (odděleně, silnice se nemění)
        public boolean old;                                      // ze starsiho formatu (prepocita se z ulozene odpovedi / dostahne)
        public boolean noPark;                                   // zpracováno ze staré odpovědi bez parkovišť (na pozadí se stáhne znovu)
        public final List<Area> area = new ArrayList<Area>();   // parkoviště, náměstí, vodní plochy
        public final List<Road> water = new ArrayList<Road>();  // vodní toky: kind 20 řeka, 21 kanál, 22 potok, 23 strouha
        public volatile int roofVer; public volatile boolean roofTried;    // barvy střech z ortofota (SimBase.RoofSampler)
        Tile(int x, int y) { tx = x; ty = y; }
        private volatile BldGrid grid;
        /** Prostorový index budov (buňky ~32 m): dotaz „je tu budova?“ projde jen pár budov místo všech v dlaždici. */
        public BldGrid grid(double cell) {
            BldGrid g = grid; int n = b.size();
            if (g != null && g.n == n && g.cell == cell) return g;
            g = new BldGrid(cell);
            for (int i = 0; i < n; i++) {
                Bld q = b.get(i);
                int i0 = (int) Math.floor(q.x0 / cell), i1 = (int) Math.floor(q.x1 / cell), j0 = (int) Math.floor(q.y0 / cell), j1 = (int) Math.floor(q.y1 / cell);
                if ((long) (i1 - i0 + 1) * (j1 - j0 + 1) > 400) { i1 = i0 + 19; j1 = j0 + 19; }   // obří plocha (areál): stačí okraj indexu
                for (int ii = i0; ii <= i1; ii++) for (int jj = j0; jj <= j1; jj++) g.add(ii, jj, i);
            }
            g.n = n; grid = g; return g;
        }
    }
    /** Mřížka indexů budov jedné dlaždice. */
    public static final class BldGrid {
        final double cell; int n;
        final java.util.HashMap<Long, int[]> cells = new java.util.HashMap<Long, int[]>();
        BldGrid(double cell) { this.cell = cell; }
        void add(int i, int j, int idx) {
            long k = ((long) i << 32) ^ (j & 0xFFFFFFFFL); int[] a = cells.get(k);
            if (a == null) a = new int[] { 1, idx, 0, 0 }; else { if (a[0] + 1 >= a.length) a = java.util.Arrays.copyOf(a, a.length * 2); a[++a[0]] = idx; }
            cells.put(k, a);
        }
        /** Indexy budov v buňce (první prvek = počet) nebo null. */
        public int[] at(int i, int j) { return cells.get(((long) i << 32) ^ (j & 0xFFFFFFFFL)); }
    }

    private final File dir;
    private final TileCache.Listener listener;
    private final LinkedHashMap<Long, Tile> mem = new LinkedHashMap<Long, Tile>(64, 0.75f, true);
    private final Map<Long, Double> pending = new HashMap<Long, Double>();
    private final Set<Long> failed = new HashSet<Long>();
    private volatile boolean alive = true;
    private volatile long backoffUntil;
    public volatile int loaded, downloaded, fails;
    public volatile String lastError = "";

    public OsmLayer(File filesDir, TileCache.Listener l) {
        dir = new File(filesDir, "osm");
        dir.mkdirs();
        listener = l;
        Thread t = new Thread("osm") { public void run() { work(); } };
        t.setPriority(Thread.MIN_PRIORITY + 1);
        t.setDaemon(true);
        t.start();
    }

    public void shutdown() { alive = false; synchronized (mem) { mem.notifyAll(); } }

    private static long key(int x, int y) { return ((long) x << 32) | (y & 0xFFFFFFFFL); }

    public int pendingCount() { synchronized (mem) { return pending.size(); } }
    public int failedCount() { synchronized (mem) { return failed.size(); } }
    /** Zrusit stahovani oblasti (fronta s prioritou >= 1e9), to pro obrazovku zustane. */
    public void cancelPrefetch() { synchronized (mem) { for (Iterator<Map.Entry<Long, Double>> it = pending.entrySet().iterator(); it.hasNext(); ) if (it.next().getValue() >= 1e9) it.remove(); } }

    /** Dlazdice, kdyz je v pameti; jinak null a zaradi se do nacitani (mensi prio = drive). */
    public Tile get(int tx, int ty, double prio) {
        long k = key(tx, ty);
        synchronized (mem) {
            Tile t = mem.get(k);
            if (t != null) return t;
            if (!failed.contains(k)) {
                Double p = pending.get(k);
                if (p == null || prio < p) { pending.put(k, prio); mem.notifyAll(); }
            }
        }
        return null;
    }

    /** Vsechny nactene dlazdice v okoli bodu (px z20) do polomeru (px z20); chybejici zaradi (nejblizsi prvni). */
    public List<Tile> around(double wx, double wy, double rad) {
        List<Tile> out = new ArrayList<Tile>();
        int x0 = (int) Math.floor((wx - rad) / TILE_W), x1 = (int) Math.floor((wx + rad) / TILE_W);
        int y0 = (int) Math.floor((wy - rad) / TILE_W), y1 = (int) Math.floor((wy + rad) / TILE_W);
        if ((x1 - x0 + 1) * (y1 - y0 + 1) > 64) {           // moc daleko: jen stred
            int c = (int) Math.floor(wx / TILE_W), r = (int) Math.floor(wy / TILE_W);
            x0 = c - 3; x1 = c + 3; y0 = r - 3; y1 = r + 3;
        }
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) {
            double cx = (x + 0.5) * TILE_W, cy = (y + 0.5) * TILE_W;
            Tile t = get(x, y, Math.hypot(cx - wx, cy - wy));
            if (t != null) out.add(t);
        }
        return out;
    }

    /**
     * Dlazdice v obdelniku (px z20) pro vypocet trasy bez internetu: z pameti, jinak primo z telefonu (bez stahovani;
     * chybejici se zaradi ke stazeni). Vola se na pozadi. Nejvys 400 dlazdic (~20 x 20 km).
     */
    public List<Tile> loaded(double wx0, double wy0, double wx1, double wy1) {
        List<Tile> out = new ArrayList<Tile>();
        int x0 = (int) Math.floor(wx0 / TILE_W), x1 = (int) Math.floor(wx1 / TILE_W), y0 = (int) Math.floor(wy0 / TILE_W), y1 = (int) Math.floor(wy1 / TILE_W);
        if ((long) (x1 - x0 + 1) * (y1 - y0 + 1) > 400) return out;
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) {
            Tile t;
            synchronized (mem) { t = mem.get(key(x, y)); }
            if (t == null) {
                File f = new File(dir, Z + "_" + x + "_" + y + ".bin");
                try { if (f.exists()) t = read(f, x, y); } catch (Throwable ignored) { }
                if (t == null) get(x, y, 1e9);
            }
            if (t != null) out.add(t);
        }
        return out;
    }

    /** Stahnout budovy, silnice a koleje v obdelniku (co jeste neni v telefonu); vrati pocet dlazdic. */
    public int prefetchArea(double lat0, double lon0, double lat1, double lon1) {
        double[] a = OperatorMapView.world(Math.max(lat0, lat1), Math.min(lon0, lon1), Z), b = OperatorMapView.world(Math.min(lat0, lat1), Math.max(lon0, lon1), Z);
        int n = 0;
        double cxT = (a[0] + b[0]) / 512.0, cyT = (a[1] + b[1]) / 512.0;
        synchronized (mem) {
            for (int y = (int) (a[1] / 256); y <= (int) (b[1] / 256); y++) for (int x = (int) (a[0] / 256); x <= (int) (b[0] / 256); x++) {
                long k = key(x, y);
                if (mem.containsKey(k) || pending.containsKey(k) || new File(dir, Z + "_" + x + "_" + y + ".bin").exists()) continue;
                failed.remove(k);
                pending.put(k, 1e9 + Math.hypot(x + 0.5 - cxT, y + 0.5 - cyT)); n++;           // od středu ven (dřív po řádcích)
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
            long l = new File(dir, Z + "_" + x + "_" + y + ".bin").length();
            all++; if (l > 0) { have++; bytes += l; }
        }
        return new long[] { all, have, bytes };
    }

    /** Po smazani v panelu Data. */
    public void forget() { synchronized (mem) { mem.clear(); failed.clear(); upgrade.clear(); } }

    public void retryFailed() { synchronized (mem) { failed.clear(); } backoffUntil = 0; }

    // ------------------------------------------------------------ nacitani

    private void work() {
        while (alive) {
            long k, up = -1;
            synchronized (mem) {
                while (alive && (pending.isEmpty() && upgrade.isEmpty() || System.currentTimeMillis() < backoffUntil)) {
                    try { mem.wait(pending.isEmpty() && upgrade.isEmpty() ? 0 : Math.max(50, backoffUntil - System.currentTimeMillis())); } catch (InterruptedException e) { return; }
                }
                if (!alive) return;
                if (pending.isEmpty()) up = upgrade.remove(upgrade.size() - 1);   // volno: dlazdice ze stareho formatu (bez kolejí) stahnout znovu
                k = -1; double best = Double.MAX_VALUE;
                if (up < 0) {
                for (Map.Entry<Long, Double> e : pending.entrySet()) if (e.getValue() < best) { best = e.getValue(); k = e.getKey(); }
                pending.remove(k);
                if (mem.containsKey(k)) continue;
                }
            }
            if (up >= 0) { upgradeOne(up); continue; }
            int tx = (int) (k >> 32), ty = (int) k;
            Tile t = null;
            File f = new File(dir, Z + "_" + tx + "_" + ty + ".bin");
            try {
                if (f.exists()) t = read(f, tx, ty);
            } catch (Throwable e) { f.delete(); }
            if (t == null || t.old) {                                             // starsi/jiny format: z puvodni odpovedi, bez site
                Tile r = fromRaw(tx, ty);
                if (r != null) { t = r; try { write(f, t); } catch (Throwable ignored) { } }
            }
            if (t == null) {
                try {
                    t = download(tx, ty);
                    write(f, t);
                    downloaded++;
                } catch (Throwable e) {
                    fails++;
                    lastError = String.valueOf(e.getMessage());
                    backoffUntil = System.currentTimeMillis() + (lastError.contains("429") || lastError.contains("504") ? 30000 : 8000);
                    synchronized (mem) { if (fails % 3 == 0) failed.add(k); else pending.put(k, 1e12); }
                    continue;
                }
            }
            if (t.old || t.noPark) synchronized (mem) { if (!upgrade.contains(k) && upgrade.size() < 400) upgrade.add(k); }
            synchronized (mem) {
                mem.put(k, t);
                while (mem.size() > MEM) { Iterator<Long> it = mem.keySet().iterator(); it.next(); it.remove(); }
            }
            loaded++;
            if (listener != null) listener.onTile();
        }
    }

    private static double lon(double wx) { return wx / (256.0 * (1 << ZW)) * 360 - 180; }
    private static double lat(double wy) { double n = Math.PI - 2 * Math.PI * wy / (256.0 * (1 << ZW)); return Math.toDegrees(Math.atan(Math.sinh(n))); }

    private File rawFile(int tx, int ty) { return new File(dir, "raw/" + Z + "_" + tx + "_" + ty + ".json.gz"); }
    /** Odpověď novějšího dotazu (i parkoviště a náměstí). */
    private File rawFile2(int tx, int ty) { return new File(dir, "raw2/" + Z + "_" + tx + "_" + ty + ".json.gz"); }
    /** Odpověď dotazu i s vodou (řeky, potoky, rybníky, nádrže). */
    private File rawFile3(int tx, int ty) { return new File(dir, "raw3/" + Z + "_" + tx + "_" + ty + ".json.gz"); }

    private void saveRaw(int tx, int ty, byte[] raw) {
        File f = rawFile3(tx, ty), tmp = new File(f.getPath() + ".tmp");
        try {
            f.getParentFile().mkdirs();
            java.util.zip.GZIPOutputStream o = new java.util.zip.GZIPOutputStream(new FileOutputStream(tmp));
            try { o.write(raw); } finally { o.close(); }
            tmp.renameTo(f);
        } catch (Throwable ignored) { tmp.delete(); }
    }

    /** Dlazdice z ulozene puvodni odpovedi Overpass (po zmene formatu nebo zpracovani v kodu); null = neni. */
    private Tile fromRaw(int tx, int ty) {
        File f = rawFile3(tx, ty); boolean v2 = f.exists();
        if (!v2) f = rawFile2(tx, ty);
        if (!f.exists()) f = rawFile(tx, ty);
        if (!f.exists()) return null;
        try {
            java.util.zip.GZIPInputStream in = new java.util.zip.GZIPInputStream(new BufferedInputStream(new FileInputStream(f)));
            ByteArrayOutputStream bo = new ByteArrayOutputStream(1 << 16);
            byte[] buf = new byte[16384];
            try { for (int r; (r = in.read(buf)) > 0; ) bo.write(buf, 0, r); } finally { in.close(); }
            Tile t = parse(new JSONObject(bo.toString("UTF-8")), tx, ty);
            t.noPark = !v2;
            return t;
        } catch (Throwable t) { return null; }
    }

    private Tile download(int tx, int ty) throws Exception {
        double w = lon(tx * (double) TILE_W), e = lon((tx + 1) * (double) TILE_W), n = lat(ty * (double) TILE_W), s = lat((ty + 1) * (double) TILE_W);
        String bb = String.format(java.util.Locale.US, "%.6f,%.6f,%.6f,%.6f", s, w, n, e);
        String q = "[out:json][timeout:60];(way[\"building\"](" + bb + ");way[\"highway\"](" + bb + ");way[\"amenity\"=\"parking\"](" + bb + ");way[\"natural\"=\"water\"](" + bb + ");relation[\"natural\"=\"water\"](" + bb + ");way[\"landuse\"=\"reservoir\"](" + bb + ");relation[\"landuse\"=\"reservoir\"](" + bb + ");way[\"waterway\"~\"^(river|stream|canal|ditch|drain|riverbank)$\"](" + bb + ");way[\"railway\"~\"^(rail|tram|light_rail|narrow_gauge)$\"](" + bb + "););out geom qt;";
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
                ByteArrayOutputStream bo = new ByteArrayOutputStream(1 << 16);
                byte[] buf = new byte[16384];
                for (int r; (r = in.read(buf)) > 0; ) bo.write(buf, 0, r);
                in.close();
                byte[] raw = bo.toByteArray();
                TileCache.NET_BYTES.addAndGet(raw.length); TileCache.NET_COUNT.incrementAndGet();
                saveRaw(tx, ty, raw);                                            // puvodni odpoved: novy kod ji prepocita bez stahovani
                return parse(new JSONObject(new String(raw, "UTF-8")), tx, ty);
            } catch (Exception ex) {
                last = ex;
            } finally {
                if (c != null) c.disconnect();
            }
        }
        throw last != null ? last : new Exception("Overpass nedostupný");
    }

    static double[] w20(double la, double lo) {
        double n = 256.0 * (1 << ZW), s = Math.sin(Math.toRadians(la));
        return new double[] { (lo + 180) / 360 * n, (0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)) * n };
    }

    private static float num(String v, float def) {
        if (v == null) return def;
        try {
            String t = v.trim().replace(',', '.');
            int i = 0;
            while (i < t.length() && (Character.isDigit(t.charAt(i)) || t.charAt(i) == '.')) i++;
            return i == 0 ? def : Float.parseFloat(t.substring(0, i));
        } catch (Exception e) { return def; }
    }

    /** Most: každý druh (estakáda, viadukt, kolejový most, lávka…), ne jen bridge=yes; bridge=no ne. */
    static boolean isBridge(JSONObject tg) {
        String b = tg.optString("bridge", "").trim();
        return b.length() > 0 && !b.equals("no") || tg.optString("bridge:structure", "").length() > 0 && !b.equals("no");
    }
    /** Tunel podle názvu („Pisárecký tunel“, „Husovický tunel“), když chybí tunnel=yes; tunnel=no má přednost. */
    static boolean tunnelByName(JSONObject tg) {
        if ("no".equals(tg.optString("tunnel"))) return false;
        String n = (tg.optString("name", "") + " " + tg.optString("tunnel:name", "")).toLowerCase(java.util.Locale.ROOT);
        return n.contains("tunel") || n.contains("tunnel") || tg.has("tunnel:name");
    }

    private static int roadKind(String h) {
        if (h.startsWith("motorway") || h.startsWith("trunk")) return 0;
        if (h.startsWith("primary")) return 1;
        if (h.startsWith("secondary")) return 2;
        if (h.startsWith("tertiary")) return 3;
        if (h.equals("residential") || h.equals("unclassified") || h.equals("living_street") || h.equals("road")) return 4;
        if (h.equals("service") || h.equals("track")) return 5;
        return 6;                                            // pesi, cyklo, schody
    }

    static Area water(double[] x, double[] y, int[] ring, JSONObject tg) {
        Area a = new Area(); a.type = 3; a.x = x; a.y = y; a.ring = ring;
        String w = tg.optString("water", "");
        a.sub = w.equals("river") || w.equals("canal") || w.equals("stream") || "riverbank".equals(tg.optString("waterway")) ? 1 : w.equals("reservoir") || "reservoir".equals(tg.optString("landuse")) ? 2 : 0;
        a.x0 = a.y0 = Double.MAX_VALUE; a.x1 = a.y1 = -Double.MAX_VALUE;
        for (int q = 0; q < x.length; q++) { a.x0 = Math.min(a.x0, x[q]); a.x1 = Math.max(a.x1, x[q]); a.y0 = Math.min(a.y0, y[q]); a.y1 = Math.max(a.y1, y[q]); }
        return a;
    }
    /** Vodní plocha z relace (velké nádrže, řeky s ostrovy): úseky obrysu se pospojují do kruhů. */
    static void waterRel(Tile t, JSONObject e, JSONObject tg) {
        if (!"water".equals(tg.optString("natural")) && !"reservoir".equals(tg.optString("landuse")) && !"riverbank".equals(tg.optString("waterway"))) return;
        JSONArray ms = e.optJSONArray("members"); if (ms == null) return;
        List<double[][]> segs = new ArrayList<double[][]>();
        for (int i = 0; i < ms.length(); i++) {
            JSONObject mb = ms.optJSONObject(i); if (mb == null || !"way".equals(mb.optString("type"))) continue;
            JSONArray g = mb.optJSONArray("geometry"); if (g == null || g.length() < 2) continue;
            double[] xs = new double[g.length()], ys = new double[g.length()]; int m = 0;
            for (int j = 0; j < g.length(); j++) { JSONObject p = g.optJSONObject(j); if (p == null) continue; double[] w = w20(p.optDouble("lat"), p.optDouble("lon")); xs[m] = w[0]; ys[m] = w[1]; m++; }
            if (m >= 2) segs.add(new double[][] { java.util.Arrays.copyOf(xs, m), java.util.Arrays.copyOf(ys, m) });
        }
        List<double[]> rx = new ArrayList<double[]>(), ry = new ArrayList<double[]>();
        boolean[] used = new boolean[segs.size()];
        for (int s0 = 0; s0 < segs.size(); s0++) {
            if (used[s0]) continue; used[s0] = true;
            ArrayList<Double> X = new ArrayList<Double>(), Y = new ArrayList<Double>();
            for (double v : segs.get(s0)[0]) X.add(v); for (double v : segs.get(s0)[1]) Y.add(v);
            boolean grew = true;
            while (grew && !(X.size() > 3 && Math.abs(X.get(0) - X.get(X.size() - 1)) < 0.5 && Math.abs(Y.get(0) - Y.get(Y.size() - 1)) < 0.5)) {
                grew = false;
                double ex = X.get(X.size() - 1), ey = Y.get(Y.size() - 1);
                for (int k = 0; k < segs.size(); k++) {
                    if (used[k]) continue;
                    double[] sx = segs.get(k)[0], sy = segs.get(k)[1]; int n = sx.length;
                    boolean fw = Math.abs(sx[0] - ex) < 0.5 && Math.abs(sy[0] - ey) < 0.5, bw = Math.abs(sx[n - 1] - ex) < 0.5 && Math.abs(sy[n - 1] - ey) < 0.5;
                    if (!fw && !bw) continue;
                    for (int q = 1; q < n; q++) { int ix = fw ? q : n - 1 - q; X.add(sx[ix]); Y.add(sy[ix]); }
                    used[k] = true; grew = true; break;
                }
            }
            boolean closed = X.size() >= 4 && Math.abs(X.get(0) - X.get(X.size() - 1)) < 0.5 && Math.abs(Y.get(0) - Y.get(Y.size() - 1)) < 0.5;
            if (!closed) continue;                                             // neuzavřený kruh (část relace mimo stažené okolí): nespojovat přes souš – voda by se rozlila
            int n = X.size() - 1;
            double[] ax = new double[n], ay = new double[n]; for (int q = 0; q < n; q++) { ax[q] = X.get(q); ay[q] = Y.get(q); }
            rx.add(ax); ry.add(ay);
        }
        if (rx.isEmpty()) return;
        int tot = 0; for (double[] a : rx) tot += a.length;
        double[] x = new double[tot], y = new double[tot]; int[] ring = new int[rx.size()]; int o = 0;
        for (int k = 0; k < rx.size(); k++) { ring[k] = o; System.arraycopy(rx.get(k), 0, x, o, rx.get(k).length); System.arraycopy(ry.get(k), 0, y, o, ry.get(k).length); o += rx.get(k).length; }
        Area a = water(x, y, rx.size() > 1 ? ring : null, tg); a.id = e.optLong("id") * 2 + 1;
        t.area.add(a);
    }
    /** building:colour (#rrggbb nebo název) → decentní pastelová barva fasády; 0 = neuvedeno. */
    static int colour(String v) {
        v = v.trim().toLowerCase(java.util.Locale.ROOT);
        if (v.length() == 0) return 0;
        int c;
        if (v.startsWith("#") && (v.length() == 7 || v.length() == 4)) {
            try { if (v.length() == 4) v = "#" + v.charAt(1) + v.charAt(1) + v.charAt(2) + v.charAt(2) + v.charAt(3) + v.charAt(3); c = Integer.parseInt(v.substring(1), 16); } catch (Exception e) { return 0; }
        } else {
            String[] nm = { "white", "beige", "yellow", "cream", "orange", "red", "pink", "brown", "grey", "gray", "green", "blue", "lightgrey", "lightgray", "darkgrey", "darkgray", "ivory", "tan", "salmon", "maroon", "olive", "khaki", "black" };
            int[] cv = { 0xEFEDE8, 0xE6D7B8, 0xEEDC9A, 0xF0E6C8, 0xE8B37A, 0xC8756A, 0xE8C4C0, 0xA98466, 0xC9C9C6, 0xC9C9C6, 0xBFD0B0, 0xB8C8D8, 0xD8D8D5, 0xD8D8D5, 0x8E8E8C, 0x8E8E8C, 0xF1EEDC, 0xD2B48C, 0xE3A893, 0x9C5A50, 0xB5B27A, 0xD8CC96, 0x5A5A5A };
            c = -1; for (int i = 0; i < nm.length; i++) if (v.equals(nm[i])) { c = cv[i]; break; }
            if (c < 0) return 0;
        }
        int r = (c >> 16) & 255, g = (c >> 8) & 255, b = c & 255;
        r = (r * 3 + 255) / 4; g = (g * 3 + 255) / 4; b = (b * 3 + 255) / 4;                  // pastelově, ne křiklavě
        return 0xFF000000 | r << 16 | g << 8 | b;
    }
    /** Chodník z OSM: sidewalk=both/left/right/no/separate (i sidewalk:left/right/both=yes/no/separate); -1 = neuvedeno. */
    static int sidewalk(JSONObject tg) {
        String v = tg.optString("sidewalk", "");
        int s = -1;
        if (v.equals("both") || v.equals("yes")) s = 3; else if (v.equals("left")) s = 1; else if (v.equals("right")) s = 2; else if (v.equals("no") || v.equals("none")) s = 0; else if (v.equals("separate")) s = 8;
        String b = tg.optString("sidewalk:both", ""), l = tg.optString("sidewalk:left", ""), r = tg.optString("sidewalk:right", "");
        if (b.length() > 0) s = b.equals("yes") ? 3 : b.equals("separate") ? 8 : 0;
        if (l.length() > 0 || r.length() > 0) {
            int q = s < 0 || s == 8 ? 0 : s; boolean sep = false;
            if (l.equals("yes")) q |= 1; else if (l.equals("no")) q &= ~1; else if (l.equals("separate")) { q &= ~1; sep = true; }
            if (r.equals("yes")) q |= 2; else if (r.equals("no")) q &= ~2; else if (r.equals("separate")) { q &= ~2; sep = true; }
            s = q | (sep ? 8 : 0);
        }
        return s;
    }
    private static final float[] KIND_W = { 14, 10, 8, 7, 6, 3.5f, 2 };
    public static final int RAIL = 7, TRAM = 8;

    private static Tile parse(JSONObject o, int tx, int ty) {
        Tile t = new Tile(tx, ty);
        JSONArray el = o.optJSONArray("elements");
        if (el == null) return t;
        for (int i = 0; i < el.length(); i++) {
            JSONObject e = el.optJSONObject(i);
            if (e == null) continue;
            JSONObject tg = e.optJSONObject("tags");
            if (tg != null && "relation".equals(e.optString("type")) && e.has("members")) { waterRel(t, e, tg); continue; }
            JSONArray g = e.optJSONArray("geometry");
            if (tg == null || g == null || g.length() < 2) continue;
            int n = g.length();
            double[] xs = new double[n], ys = new double[n];
            int m = 0;
            for (int j = 0; j < n; j++) {
                JSONObject p = g.optJSONObject(j);
                if (p == null) continue;
                double[] w = w20(p.optDouble("lat"), p.optDouble("lon"));
                xs[m] = w[0]; ys[m] = w[1]; m++;
            }
            if (m < 2) continue;
            boolean closed = m >= 4 && xs[0] == xs[m - 1] && ys[0] == ys[m - 1];
            String hw0 = tg.optString("highway", ""), ww = tg.optString("waterway", "");
            if (closed && !tg.has("building") && ("water".equals(tg.optString("natural")) || "reservoir".equals(tg.optString("landuse")) || ww.equals("riverbank"))) {
                Area a = water(java.util.Arrays.copyOf(xs, m - 1), java.util.Arrays.copyOf(ys, m - 1), null, tg); a.id = e.optLong("id") * 2; t.area.add(a); continue;
            }
            if (ww.length() > 0 && !ww.equals("riverbank") && !tg.has("highway") && !tg.has("building")) {
                Road r = new Road(); r.x = java.util.Arrays.copyOf(xs, m); r.y = java.util.Arrays.copyOf(ys, m);
                r.kind = ww.equals("river") ? 20 : ww.equals("canal") ? 21 : ww.equals("stream") ? 22 : 23;
                float[] dw = { 14, 8, 2.5f, 1.2f };
                r.w = num(tg.optString("width", null), dw[r.kind - 20]);
                String tu = tg.optString("tunnel", ""); r.tunnel = tu.equals("yes") || tu.equals("culvert") || "yes".equals(tg.optString("covered"));
                r.layer = (int) num(tg.optString("layer", null), 0) * (tg.optString("layer", "").trim().startsWith("-") ? -1 : 1);
                r.name = tg.optString("name", "").trim();
                finish(r); t.water.add(r); continue;
            }
            if (!tg.has("building") && closed && ("parking".equals(tg.optString("amenity")) && !"underground".equals(tg.optString("parking")) && !"multi-storey".equals(tg.optString("parking")) && !"rooftop".equals(tg.optString("parking"))
                    || "yes".equals(tg.optString("area")) && (hw0.equals("pedestrian") || hw0.equals("footway")))) {
                Area a = new Area(); a.type = tg.has("amenity") ? 1 : 2;
                a.x = java.util.Arrays.copyOf(xs, m - 1); a.y = java.util.Arrays.copyOf(ys, m - 1);
                a.x0 = a.y0 = Double.MAX_VALUE; a.x1 = a.y1 = -Double.MAX_VALUE;
                for (int q = 0; q < a.x.length; q++) { a.x0 = Math.min(a.x0, a.x[q]); a.x1 = Math.max(a.x1, a.x[q]); a.y0 = Math.min(a.y0, a.y[q]); a.y1 = Math.max(a.y1, a.y[q]); }
                t.area.add(a);
                continue;
            }
            if (tg.has("building")) {
                if (m >= 4 && xs[0] == xs[m - 1] && ys[0] == ys[m - 1]) m--;     // uzavreny: posledni = prvni
                if (m < 3) continue;
                Bld b = new Bld();
                b.x = java.util.Arrays.copyOf(xs, m); b.y = java.util.Arrays.copyOf(ys, m);
                String bt = tg.optString("building");
                float lv = num(tg.optString("building:levels", null), -1);
                float def = bt.equals("garage") || bt.equals("garages") || bt.equals("shed") || bt.equals("carport") || bt.equals("hut") ? 3
                        : bt.equals("house") || bt.equals("detached") || bt.equals("bungalow") ? 7.5f
                        : bt.equals("church") || bt.equals("cathedral") ? 20 : bt.equals("apartments") || bt.equals("residential") ? 15 : 9;
                b.h = num(tg.optString("height", null), lv > 0 ? lv * 3 + 1.5f : def);
                b.minH = num(tg.optString("min_height", null), 0);
                if (!(b.h > 0.5f) || b.h > 260) b.h = def;                       // chybná značka (stopy, překlep): nejvyšší budova v ČR má ~135 m
                if (!(b.minH >= 0) || b.minH >= b.h) b.minH = 0;
                b.color = bt.equals("church") || bt.equals("cathedral") ? 0xFFD9CBB0 : bt.equals("industrial") || bt.equals("warehouse") ? 0xFFB8BCC2
                        : bt.equals("garage") || bt.equals("garages") || bt.equals("shed") ? 0xFFB0A898 : 0xFFE3D6C2;
                int oc = colour(tg.optString("building:colour", ""));
                if (oc != 0) b.color = oc;
                finish(b);
                t.b.add(b);
            } else if (tg.has("railway") && !tg.has("highway")) {
                String rw = tg.optString("railway");
                if ("yes".equals(tg.optString("disused")) || tg.has("abandoned")) continue;
                Road r = new Road();
                r.x = java.util.Arrays.copyOf(xs, m); r.y = java.util.Arrays.copyOf(ys, m);
                r.kind = rw.equals("tram") || rw.equals("light_rail") ? TRAM : RAIL;
                r.w = 1.435f;
                r.bridge = isBridge(tg);
                String tu = tg.optString("tunnel", ""); r.tunnel = tu.equals("yes") || tu.equals("building_passage") || tunnelByName(tg);
                r.layer = (int) num(tg.optString("layer", null), 0) * (tg.optString("layer", "").trim().startsWith("-") ? -1 : 1);
                String sv = tg.optString("service", ""); r.service = sv.equals("yard") ? 4 : sv.equals("siding") ? 5 : sv.equals("spur") ? 6 : 0;
                String nm = tg.optString("name", "").trim(), ref = tg.optString("ref", "").trim();
                r.name = nm.length() > 0 ? nm : ref;
                finish(r);
                t.rail.add(r);
            } else if (tg.has("highway")) {
                String h = tg.optString("highway");
                if (h.equals("proposed") || h.equals("construction") || h.equals("platform") || "yes".equals(tg.optString("area"))) continue;
                Road r = new Road();
                r.x = java.util.Arrays.copyOf(xs, m); r.y = java.util.Arrays.copyOf(ys, m);
                r.kind = roadKind(h);
                float lanes = num(tg.optString("lanes", null), -1);
                r.w = num(tg.optString("width", null), lanes > 0 && r.kind <= 4 ? Math.max(KIND_W[r.kind] * 0.6f, lanes * 3.25f) : KIND_W[r.kind]);
                r.bridge = isBridge(tg);
                String nm = tg.optString("name", "").trim(), ref = tg.optString("ref", "").trim();
                r.name = nm.length() > 0 ? nm : ref;
                String tu = tg.optString("tunnel", "");
                r.tunnel = tu.equals("yes") || tu.equals("building_passage") || tunnelByName(tg);
                r.layer = (int) num(tg.optString("layer", null), 0) * (tg.optString("layer", "").trim().startsWith("-") ? -1 : 1);
                r.track = h.equals("track");
                String sf = tg.optString("surface", "");
                r.unpaved = r.track && !sf.equals("asphalt") && !sf.equals("paved") && !sf.equals("concrete") || sf.equals("unpaved") || sf.equals("gravel") || sf.equals("fine_gravel") || sf.equals("dirt") || sf.equals("ground") || sf.equals("grass") || sf.equals("compacted") || sf.equals("earth") || sf.equals("mud") || sf.equals("sand");
                String sv = tg.optString("service", "");
                r.service = sv.equals("parking_aisle") ? 1 : sv.equals("driveway") ? 2 : sv.equals("alley") ? 3 : 0;
                r.footSidewalk = "sidewalk".equals(tg.optString("footway"));
                r.sidewalk = sidewalk(tg);
                finish(r);
                t.r.add(r);
            }
        }
        return t;
    }

    private static void finish(Bld b) {
        b.x0 = b.y0 = Double.MAX_VALUE; b.x1 = b.y1 = -Double.MAX_VALUE;
        double a = 0, sx = 0, sy = 0;
        for (int i = 0; i < b.x.length; i++) {
            b.x0 = Math.min(b.x0, b.x[i]); b.x1 = Math.max(b.x1, b.x[i]); b.y0 = Math.min(b.y0, b.y[i]); b.y1 = Math.max(b.y1, b.y[i]);
            int j = (i + 1) % b.x.length;
            a += b.x[i] * b.y[j] - b.x[j] * b.y[i];
            sx += b.x[i]; sy += b.y[i];
        }
        b.cx = sx / b.x.length; b.cy = sy / b.x.length;
        b.ccw = a < 0;      // y px roste na jih: zaporna plocha v px = proti smeru hodin v E/N
    }

    private static void finish(Road r) {
        r.x0 = r.y0 = Double.MAX_VALUE; r.x1 = r.y1 = -Double.MAX_VALUE;
        for (int i = 0; i < r.x.length; i++) { r.x0 = Math.min(r.x0, r.x[i]); r.x1 = Math.max(r.x1, r.x[i]); r.y0 = Math.min(r.y0, r.y[i]); r.y1 = Math.max(r.y1, r.y[i]); }
    }

    /**
     * Popisky silnic: nazev se kresli podel nejdelsiho viditelneho useku (text vzdy citelny, ne vzhuru nohama),
     * stejny nazev nejvys jednou na ~180 px. Volajici da projekci bodu osy na obrazovku (sx, sy; NaN = neviditelny).
     */
    public static final class Labels {
        private final List<float[]> placed = new ArrayList<float[]>();
        private final List<String> names = new ArrayList<String>();
        public int max = 45;
        public void clear() { placed.clear(); names.clear(); }

        public void label(android.graphics.Canvas c, android.graphics.Paint t, String name, float[] sx, float[] sy, int n, int W, int H, float minGap) {
            if (name == null || name.length() == 0 || placed.size() >= max) return;
            int bi = -1; double bl = 0;
            for (int i = 1; i < n; i++) {
                if (Float.isNaN(sx[i]) || Float.isNaN(sx[i - 1])) continue;
                float mx = (sx[i] + sx[i - 1]) / 2, my = (sy[i] + sy[i - 1]) / 2;
                if (mx < 0 || my < 0 || mx > W || my > H) continue;
                double l = Math.hypot(sx[i] - sx[i - 1], sy[i] - sy[i - 1]);
                if (l > bl) { bl = l; bi = i; }
            }
            if (bi < 0) return;
            float tw = t.measureText(name);
            if (bl < Math.min(tw * 0.8, 160)) return;
            float mx = (sx[bi] + sx[bi - 1]) / 2, my = (sy[bi] + sy[bi - 1]) / 2;
            for (int k = 0; k < placed.size(); k++) {
                float[] q = placed.get(k);
                double dd = Math.hypot(q[0] - mx, q[1] - my);
                if (dd < minGap * 0.35 || names.get(k).equals(name) && dd < minGap) return;
            }
            float ang = (float) Math.toDegrees(Math.atan2(sy[bi] - sy[bi - 1], sx[bi] - sx[bi - 1]));
            if (ang > 90) ang -= 180; else if (ang < -90) ang += 180;
            c.save(); c.translate(mx, my); c.rotate(ang); c.translate(-mx, -my);
            c.drawText(name, mx - tw / 2, my - 3, t);
            c.restore();
            placed.add(new float[] { mx, my }); names.add(name);
        }
    }

    /** Je bod (px z20) uvnitr obrysu? */
    public static boolean inside(Bld b, double x, double y) {
        if (x < b.x0 || x > b.x1 || y < b.y0 || y > b.y1) return false;
        boolean in = false;
        for (int i = 0, j = b.x.length - 1; i < b.x.length; j = i++) {
            if ((b.y[i] > y) != (b.y[j] > y) && x < (b.x[j] - b.x[i]) * (y - b.y[i]) / (b.y[j] - b.y[i]) + b.x[i]) in = !in;
        }
        return in;
    }

    private final List<Long> upgrade = new ArrayList<Long>();       // naposledy zobrazene posledni (stahuje se odzadu)
    private final java.util.HashMap<Long, Integer> upTries = new java.util.HashMap<Long, Integer>();
    /** Kolik dlaždic ještě čeká na doplnění (voda, koleje) ze serveru. */
    public int upgradePending() { synchronized (mem) { return upgrade.size(); } }

    private void upgradeOne(long k) {
        int tx = (int) (k >> 32), ty = (int) k;
        boolean wasOld;
        synchronized (mem) { Tile cur = mem.get(k); if (cur == null || !cur.old && !cur.noPark) return; wasOld = cur.old; }      // mezitim vypadla z pameti
        try {
            Tile t = wasOld ? fromRaw(tx, ty) : null;
            if (t != null && t.noPark) { Tile d2 = null; try { d2 = download(tx, ty); downloaded++; } catch (Throwable ignored) { } if (d2 != null) t = d2; }
            else if (t == null) { t = download(tx, ty); downloaded++; }
            write(new File(dir, Z + "_" + tx + "_" + ty + ".bin"), t);
            synchronized (mem) { if (mem.containsKey(k)) mem.put(k, t); }
            if (listener != null) listener.onTile();
            backoffUntil = System.currentTimeMillis() + 1500;                                    // setrne k Overpass
        } catch (Throwable e) {
            fails++;
            lastError = String.valueOf(e.getMessage());
            backoffUntil = System.currentTimeMillis() + (lastError.contains("429") || lastError.contains("504") ? 60000 : 15000);
            synchronized (mem) {                                                                  // server nedal: zkusit znovu později (dřív se na dlaždici zapomnělo a voda nepřišla)
                Integer n = upTries.get(k); int nn = n == null ? 1 : n + 1; upTries.put(k, nn);
                if (nn <= 6 && !upgrade.contains(k)) upgrade.add(0, k);
            }
        }
    }

    // ------------------------------------------------------------ disk (offsety od rohu dlazdice jako float)

    private static void write(File f, Tile t) throws Exception {
        File tmp = new File(f.getPath() + ".tmp");
        DataOutputStream o = new DataOutputStream(new BufferedOutputStream(new FileOutputStream(tmp)));
        try {
            double ox = t.tx * (double) TILE_W, oy = t.ty * (double) TILE_W;
            o.writeInt(0x4F534D37);
            o.writeInt(t.b.size());
            for (Bld b : t.b) {
                o.writeFloat(b.h); o.writeFloat(b.minH); o.writeInt(b.color); o.writeShort(b.x.length);
                for (int i = 0; i < b.x.length; i++) { o.writeFloat((float) (b.x[i] - ox)); o.writeFloat((float) (b.y[i] - oy)); }
            }
            o.writeInt(t.r.size());
            for (Road r : t.r) {
                o.writeFloat(r.w); o.writeByte(r.kind); o.writeBoolean(r.bridge); o.writeUTF(r.name.length() > 200 ? r.name.substring(0, 200) : r.name);
                o.writeByte((r.tunnel ? 1 : 0) | (r.track ? 2 : 0) | (r.unpaved ? 4 : 0) | (r.footSidewalk ? 8 : 0)); o.writeByte(r.sidewalk); o.writeByte(r.service); o.writeByte(r.layer);
                o.writeShort(r.x.length);
                for (int i = 0; i < r.x.length; i++) { o.writeFloat((float) (r.x[i] - ox)); o.writeFloat((float) (r.y[i] - oy)); }
            }
            o.writeInt(t.rail.size());
            for (Road r : t.rail) {
                o.writeByte(r.kind); o.writeBoolean(r.bridge); o.writeUTF(r.name.length() > 200 ? r.name.substring(0, 200) : r.name);
                o.writeBoolean(r.tunnel); o.writeByte(r.layer); o.writeByte(r.service); o.writeShort(r.x.length);
                for (int i = 0; i < r.x.length; i++) { o.writeFloat((float) (r.x[i] - ox)); o.writeFloat((float) (r.y[i] - oy)); }
            }
            o.writeInt(t.area.size());
            for (Area a : t.area) {
                o.writeByte(a.type); o.writeInt(a.x.length);
                for (int i = 0; i < a.x.length; i++) { o.writeFloat((float) (a.x[i] - ox)); o.writeFloat((float) (a.y[i] - oy)); }
                o.writeByte(a.sub); o.writeLong(a.id); o.writeShort(a.ring == null ? 0 : a.ring.length); if (a.ring != null) for (int r : a.ring) o.writeInt(r);
            }
            o.writeBoolean(t.noPark);
            o.writeInt(t.water.size());
            for (Road r : t.water) {
                o.writeFloat(r.w); o.writeByte(r.kind); o.writeBoolean(r.tunnel); o.writeByte(r.layer); o.writeUTF(r.name.length() > 200 ? r.name.substring(0, 200) : r.name); o.writeInt(r.x.length);
                for (int i = 0; i < r.x.length; i++) { o.writeFloat((float) (r.x[i] - ox)); o.writeFloat((float) (r.y[i] - oy)); }
            }
        } finally { o.close(); }
        tmp.renameTo(f);
    }

    private static Tile read(File f, int tx, int ty) throws Exception {
        DataInputStream in = new DataInputStream(new BufferedInputStream(new FileInputStream(f), 65536));
        try {
            int magic = in.readInt();
            if (magic < 0x4F534D32 || magic > 0x4F534D37) throw new Exception("format");   // starsi format (bez nazvu) se stahne znovu
            Tile t = new Tile(tx, ty);
            boolean v4 = magic >= 0x4F534D34, noRail = magic == 0x4F534D32;
            boolean v6 = magic >= 0x4F534D36, v7 = magic == 0x4F534D37;
            t.old = !v7;                                           // starší: přepočítá se z uložené odpovědi (barvy fasád…)                                                           // starsi: pouzije se a prepocita z ulozene odpovedi / dostahne
            double ox = tx * (double) TILE_W, oy = ty * (double) TILE_W;
            int nb = in.readInt();
            for (int k = 0; k < nb; k++) {
                Bld b = new Bld();
                b.h = in.readFloat(); b.minH = in.readFloat(); b.color = in.readInt();
                int n = in.readShort() & 0xFFFF;
                b.x = new double[n]; b.y = new double[n];
                for (int i = 0; i < n; i++) { b.x[i] = ox + in.readFloat(); b.y[i] = oy + in.readFloat(); }
                finish(b);
                t.b.add(b);
            }
            int nr = in.readInt();
            for (int k = 0; k < nr; k++) {
                Road r = new Road();
                r.w = in.readFloat(); r.kind = in.readByte(); r.bridge = in.readBoolean(); r.name = in.readUTF();
                if (v4) { int fl = in.readByte(); r.tunnel = (fl & 1) != 0; r.track = (fl & 2) != 0; r.unpaved = (fl & 4) != 0; r.footSidewalk = (fl & 8) != 0; r.sidewalk = in.readByte(); r.service = in.readByte(); r.layer = in.readByte(); }
                int n = in.readShort() & 0xFFFF;
                r.x = new double[n]; r.y = new double[n];
                for (int i = 0; i < n; i++) { r.x[i] = ox + in.readFloat(); r.y[i] = oy + in.readFloat(); }
                finish(r);
                t.r.add(r);
            }
            if (!noRail) {
                int nl = in.readInt();
                for (int k = 0; k < nl; k++) {
                    Road r = new Road();
                    r.kind = in.readByte(); r.w = 1.435f; r.bridge = in.readBoolean(); r.name = in.readUTF();
                    if (v7) { r.tunnel = in.readBoolean(); r.layer = in.readByte(); r.service = in.readByte(); }
                    int n = in.readShort() & 0xFFFF;
                    r.x = new double[n]; r.y = new double[n];
                    for (int i = 0; i < n; i++) { r.x[i] = ox + in.readFloat(); r.y[i] = oy + in.readFloat(); }
                    finish(r);
                    t.rail.add(r);
                }
            }
            if (v4) {
                int na = in.readInt();
                for (int k = 0; k < na; k++) {
                    Area a = new Area(); a.type = in.readByte(); int n = v6 ? in.readInt() : in.readShort() & 0xFFFF;
                    a.x = new double[n]; a.y = new double[n]; a.x0 = a.y0 = Double.MAX_VALUE; a.x1 = a.y1 = -Double.MAX_VALUE;
                    for (int i = 0; i < n; i++) { a.x[i] = ox + in.readFloat(); a.y[i] = oy + in.readFloat(); a.x0 = Math.min(a.x0, a.x[i]); a.x1 = Math.max(a.x1, a.x[i]); a.y0 = Math.min(a.y0, a.y[i]); a.y1 = Math.max(a.y1, a.y[i]); }
                    if (v6) { a.sub = in.readByte(); a.id = in.readLong(); int nrg = in.readShort() & 0xFFFF; if (nrg > 0) { a.ring = new int[nrg]; for (int q = 0; q < nrg; q++) a.ring[q] = in.readInt(); } }
                    t.area.add(a);
                }
                t.noPark = in.readBoolean();
                if (v6) {
                    int nw = in.readInt();
                    for (int k = 0; k < nw; k++) {
                        Road r = new Road(); r.w = in.readFloat(); r.kind = in.readByte(); r.tunnel = in.readBoolean(); r.layer = in.readByte(); r.name = in.readUTF();
                        int n = in.readInt(); r.x = new double[n]; r.y = new double[n];
                        for (int i = 0; i < n; i++) { r.x[i] = ox + in.readFloat(); r.y[i] = oy + in.readFloat(); }
                        finish(r); t.water.add(r);
                    }
                }
            }
            return t;
        } finally { in.close(); }
    }
}
