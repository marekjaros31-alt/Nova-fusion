package cz.maros.phonemodule.operator;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.os.Environment;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Pomocník přímo v telefonu: najde stromy kolem místa a uloží vrstvu „MAROS stromy 1“ do MAROS/layers.
 *  - výšky: povrch DMP 1G a terén DMR 5G z ČÚZK (ArcGIS ImageServer, GeoTIFF) → výška vegetace (jen v ČR),
 *  - ortofoto: dlaždice ČÚZK (v ČR) nebo Esri z19/z18 → zeleň (ExG) a barva pro druh,
 *  - budovy: obrysy z OSM vrstvy simulace (aby střechy nebyly stromy).
 * Bez výšek (mimo ČR, služba nedostupná) jen podle zeleně v ortofotu s odhadem výšky z koruny.
 */
public final class TreeGen {
    public interface Progress { boolean step(String what); }
    static final String DMR = "https://ags.cuzk.gov.cz/arcgis/rest/services/3D/dmr5g_wm/ImageServer", DMR2 = "https://ags.cuzk.gov.cz/arcgis2/rest/services/dmr5g/ImageServer";
    static final String DMP = "https://ags.cuzk.gov.cz/arcgis/rest/services/3D/dmp_wm/ImageServer", DMP2 = "https://ags.cuzk.gov.cz/arcgis2/rest/services/dmp1g/ImageServer";

    public static final class Result { public int trees, conifers; public String method, file, note = ""; }

    static boolean inCz(double lat, double lon) { return lat > 48.5 && lat < 51.1 && lon > 12.0 && lon < 18.9; }

    public static Result run(double lat0, double lon0, double radius, String name, TileCache tc, OsmLayer osm, Progress pr) throws Exception {
        double res = Math.max(1.0, 2 * radius / 1400);
        int n = (int) Math.round(2 * radius / res);
        double mLon = 111320.0 * Math.cos(Math.toRadians(lat0)), mLat = 111320.0;
        double west = lon0 - radius / mLon, east = lon0 + radius / mLon, south = lat0 - radius / mLat, north = lat0 + radius / mLat;
        Result r = new Result();
        // ---------------------------------------------------------------- výšky vegetace (ČÚZK)
        float[] chm = null;
        if (inCz(lat0, lon0)) {
            step(pr, "Stahuji výšky povrchu a terénu (ČÚZK)…");
            try {
                float[] dmp = height(DMP, DMP2, west, south, east, north, n), dmr = height(DMR, DMR2, west, south, east, north, n);
                chm = new float[n * n]; int bad = 0;
                for (int i = 0; i < n * n; i++) {
                    float a = dmp[i], b = dmr[i];
                    if (Float.isNaN(a) || Float.isNaN(b) || a < -500 || b < -500 || a > 9000 || b > 9000) { chm[i] = 0; bad++; } else chm[i] = Math.max(0, Math.min(60, a - b));
                }
                if (bad > n * n / 2) { chm = null; r.note = "výšky ČÚZK tu chybí – jen ortofoto"; }
            } catch (Exception e) { chm = null; r.note = "výšky ČÚZK nejdou (" + e.getMessage() + ") – jen ortofoto"; }
        }
        // ---------------------------------------------------------------- ortofoto
        step(pr, "Stahuji ortofoto…");
        int[] rgb = ortho(lat0, lon0, radius, res, n, tc, pr);
        // ---------------------------------------------------------------- budovy z OSM
        boolean[] bld = new boolean[n * n];
        if (osm != null) {
            double[] cw = OsmLayer.w20(lat0, lon0); double k20 = 1 / (156543.03392 * Math.cos(Math.toRadians(lat0)) / (1 << 20));
            List<OsmLayer.Tile> ts = null;
            for (int t = 0; t < 12; t++) { ts = osm.around(cw[0], cw[1], radius * k20); if (!ts.isEmpty() && t > 3) break; Thread.sleep(500); }
            double[] xs = new double[64], ys = new double[64];
            for (OsmLayer.Tile t : ts) for (OsmLayer.Bld b : t.b) {
                int m = b.x.length; if (xs.length < m) { xs = new double[m]; ys = new double[m]; }
                for (int i = 0; i < m; i++) { double X = (b.x[i] - cw[0]) / k20, Y = -(b.y[i] - cw[1]) / k20; xs[i] = (X + radius) / res; ys[i] = (radius - Y) / res; }
                TreeFinder.fillPoly(bld, n, xs, ys, m);
            }
            bld = TreeFinder.dilate(bld, n, (int) Math.max(1, Math.round(1.0 / res)));
        }
        if (chm == null && rgb == null) throw new Exception("nemám výšky ani ortofoto (jsi online?)");
        step(pr, "Hledám stromy" + (chm != null ? " (výška vegetace + ortofoto)" : " (jen ortofoto)") + "…");
        List<float[]> t = TreeFinder.find(n, res, chm, rgb, bld, TreeFinder.MAX_TREES);
        r.method = chm != null ? (rgb != null ? "DMP − DMR + ortofoto" : "DMP − DMR") : "ortofoto";
        // ---------------------------------------------------------------- uložení vrstvy
        JSONArray rows = new JSONArray();
        for (float[] q : t) {
            double Y = radius - (q[0] + 0.5) * res, X = -radius + (q[1] + 0.5) * res;
            JSONArray a = new JSONArray(); a.put(Math.round((lat0 + Y / mLat) * 1e7) / 1e7).put(Math.round((lon0 + X / mLon) * 1e7) / 1e7)
                    .put(Math.round(q[2] * 10) / 10.0).put(Math.round(q[3] * 10) / 10.0).put((int) q[4]);
            rows.put(a); if (q[4] == 1) r.conifers++;
        }
        r.trees = t.size();
        JSONObject doc = new JSONObject();
        doc.put("format", SimTrees.FORMAT).put("name", name).put("method", r.method).put("center", new JSONArray().put(lat0).put(lon0)).put("radius_m", radius)
           .put("fields", new JSONArray().put("lat").put("lon").put("vyska_m").put("koruna_m").put("druh 0 listnaty 1 jehlicnaty")).put("trees", rows);
        File dir = new File(Environment.getExternalStorageDirectory(), "MAROS/layers"); dir.mkdirs();
        File f = new File(dir, "stromy " + name.replaceAll("[^\\p{L}\\p{N} ._-]", "_") + ".json"), tmp = new File(f.getPath() + ".part");
        FileOutputStream o = new FileOutputStream(tmp); try { o.write(doc.toString().getBytes("UTF-8")); } finally { o.close(); }
        if (f.exists()) f.delete();
        if (!tmp.renameTo(f)) throw new Exception("nejde uložit " + f.getName());
        r.file = f.getName();
        return r;
    }
    static void step(Progress p, String w) throws Exception { if (p != null && !p.step(w)) throw new Exception("zrušeno"); }

    /** Výškový model n × n v obdélníku (WGS84) z ImageServeru (exportImage, float32 GeoTIFF); druhá adresa jako záloha. */
    static float[] height(String url, String alt, double w, double s, double e, double nn, int n) throws Exception {
        Exception last = null;
        for (String u : new String[] { url, alt }) {
            try {
                String q = u + "/exportImage?bbox=" + String.format(Locale.US, "%.7f,%.7f,%.7f,%.7f", w, s, e, nn) + "&bboxSR=4326&imageSR=4326&size=" + n + "," + n
                        + "&format=tiff&pixelType=F32&interpolation=RSP_BilinearInterpolation&f=image";
                byte[] b = TileCache.fetch(q, 15000, 90000);
                if (b == null) throw new Exception(TileCache.lastNetError != null ? TileCache.lastNetError : "bez odpovědi");
                TiffReader t = TiffReader.read(b);
                if (t.w == n && t.h == n) return t.data;
                float[] o = new float[n * n];                                   // jiná velikost: převzorkovat
                for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) o[y * n + x] = t.data[Math.min(t.h - 1, y * t.h / n) * t.w + Math.min(t.w - 1, x * t.w / n)];
                return o;
            } catch (Exception ex) { last = ex; }
        }
        throw last;
    }

    /** Barva ortofota v každé buňce mřížky (0xRRGGBB); dlaždice z telefonu, jinak ze sítě (uloží se i pro mapu). */
    static int[] ortho(final double lat0, final double lon0, final double radius, final double res, final int n, final TileCache tc, final Progress pr) throws Exception {
        final TileCache.Source src = inCz(lat0, lon0) ? TileCache.CUZK : TileCache.ESRI;
        final int z = res <= 1.2 ? 18 : 17;
        final double mLon = 111320.0 * Math.cos(Math.toRadians(lat0));
        double[] a = tileXY(lat0 + radius / 111320.0, lon0 - radius / mLon, z), b = tileXY(lat0 - radius / 111320.0, lon0 + radius / mLon, z);
        final int x0 = (int) Math.floor(a[0]), x1 = (int) Math.floor(b[0]), y0 = (int) Math.floor(a[1]), y1 = (int) Math.floor(b[1]);
        final int tw = x1 - x0 + 1, th = y1 - y0 + 1;
        if (tw * th > 900) throw new Exception("oblast je moc velká na ortofoto");
        final int[] rgb = new int[n * n]; final boolean[] have = new boolean[n * n];
        final double[] rowT = new double[n], colT = new double[n];           // poloha buněk v dlaždicích (spočítat jednou)
        for (int r = 0; r < n; r++) rowT[r] = tileXY(lat0 + (radius - (r + 0.5) * res) / 111320.0, lon0, z)[1];
        for (int c = 0; c < n; c++) colT[c] = (lon0 + (-radius + (c + 0.5) * res) / mLon + 180) / 360 * (1 << z);
        final AtomicInteger done = new AtomicInteger(), ok = new AtomicInteger();
        ExecutorService ex = Executors.newFixedThreadPool(4);
        for (int ty = y0; ty <= y1; ty++) for (int tx = x0; tx <= x1; tx++) {
            final int fx = tx, fy = ty;
            ex.execute(new Runnable() { public void run() {
                try {
                    Bitmap bm = tile(src, z, fx, fy, tc);
                    if (bm == null && src != TileCache.ESRI) bm = tile(TileCache.ESRI, z, fx, fy, tc);
                    if (bm == null) return;
                    ok.incrementAndGet();
                    int bw = bm.getWidth(), bh = bm.getHeight(); int[] px = new int[bw * bh]; bm.getPixels(px, 0, bw, 0, 0, bw, bh); bm.recycle();
                    // buňky mřížky, které padnou do této dlaždice
                    for (int r = 0; r < n; r++) {
                        double fyy = rowT[r] - fy; if (fyy < 0 || fyy >= 1) continue;
                        for (int c = 0; c < n; c++) {
                            double fxx = colT[c] - fx; if (fxx < 0 || fxx >= 1) continue;
                            int p = px[Math.min(bh - 1, (int) (fyy * bh)) * bw + Math.min(bw - 1, (int) (fxx * bw))];
                            rgb[r * n + c] = p & 0xFFFFFF; have[r * n + c] = true;
                        }
                    }
                } catch (Throwable t) { }
                finally { done.incrementAndGet(); }
            } });
        }
        ex.shutdown();
        while (!ex.awaitTermination(400, TimeUnit.MILLISECONDS)) {
            if (pr != null && !pr.step(String.format(Locale.US, "Ortofoto %d / %d dlaždic…", done.get(), tw * th))) { ex.shutdownNow(); throw new Exception("zrušeno"); }
        }
        if (ok.get() == 0) return null;
        return rgb;
    }
    static double[] tileXY(double lat, double lon, int z) {
        double s = Math.sin(Math.toRadians(lat)), k = 1 << z;
        return new double[] { (lon + 180) / 360 * k, (0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)) * k };
    }
    static Bitmap tile(TileCache.Source s, int z, int x, int y, TileCache tc) {
        try {
            File f = tc != null ? tc.tileFile(s, z, x, y) : null;
            byte[] b = null;
            if (f != null && f.isFile()) b = PointCloud.readAll(new java.io.FileInputStream(f));
            if (b == null) {
                b = TileCache.fetch(s.url(z, x, y), 8000, 20000);
                if (b != null && f != null) { f.getParentFile().mkdirs(); File t2 = new File(f.getPath() + ".part"); FileOutputStream o = new FileOutputStream(t2); o.write(b); o.close(); t2.renameTo(f); }
            }
            return b != null ? BitmapFactory.decodeByteArray(b, 0, b.length) : null;
        } catch (Throwable e) { return null; }
    }
}
