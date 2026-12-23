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

    public static final class Result { public int trees, conifers, fromOsm; public String method, file, note = "", report = ""; }
    /** Volby pomocníka. source: 0 auto (výšky + ortofoto), 1 jen výšky, 2 jen ortofoto, 3 jen OSM, 4 výšky + ortofoto + OSM lesy a stromy. */
    public static final class Options { public int source = 4, sens = 1; public float minH = 2.5f; public double forestSpacing = 6; }

    static boolean inCz(double lat, double lon) { return lat > 48.5 && lat < 51.1 && lon > 12.0 && lon < 18.9; }

    public static Result run(double lat0, double lon0, double radius, String name, TileCache tc, OsmLayer osm, Progress pr) throws Exception { return run(lat0, lon0, radius, name, tc, osm, new Options(), pr); }
    public static Result run(double lat0, double lon0, double radius, String name, TileCache tc, OsmLayer osm, Options op, Progress pr) throws Exception {
        double res = Math.max(1.0, 2 * radius / 1400);
        int n = (int) Math.round(2 * radius / res);
        double mLon = 111320.0 * Math.cos(Math.toRadians(lat0)), mLat = 111320.0;
        double west = lon0 - radius / mLon, east = lon0 + radius / mLon, south = lat0 - radius / mLat, north = lat0 + radius / mLat;
        Result r = new Result(); StringBuilder rep = new StringBuilder();
        rep.append(String.format(Locale.US, "Oblast %.0f × %.0f m, buňka %.1f m\n", 2 * radius, 2 * radius, res));
        boolean wantH = op.source == 0 || op.source == 1 || op.source == 4, wantO = op.source == 0 || op.source == 2 || op.source == 4, wantOsm = op.source == 3 || op.source == 4;
        // ---------------------------------------------------------------- výšky vegetace (ČÚZK)
        float[] chm = null;
        if (wantH && !inCz(lat0, lon0)) rep.append("Výšky: mimo ČR nejsou (ČÚZK)\n");
        if (wantH && inCz(lat0, lon0)) {
            step(pr, "Stahuji výšky povrchu a terénu (ČÚZK)…");
            try {
                float[] dmp = height(DMP, DMP2, west, south, east, north, n), dmr = height(DMR, DMR2, west, south, east, north, n);
                chm = new float[n * n]; int bad = 0; float mx = 0; int hi = 0;
                for (int i = 0; i < n * n; i++) {
                    float a = dmp[i], b = dmr[i];
                    if (Float.isNaN(a) || Float.isNaN(b) || a < -500 || b < -500 || a > 9000 || b > 9000) { chm[i] = 0; bad++; } else { chm[i] = Math.max(0, Math.min(60, a - b)); mx = Math.max(mx, chm[i]); if (chm[i] > 2) hi++; }
                }
                rep.append(String.format(Locale.US, "Výšky ČÚZK: OK, nejvyšší objekt %.0f m, nad 2 m %.0f %% plochy%s\n", mx, 100.0 * hi / (n * n), bad > 0 ? String.format(Locale.US, ", bez dat %.0f %%", 100.0 * bad / (n * n)) : ""));
                if (bad > n * n / 2 || mx < 1) { chm = null; r.note = "výšky ČÚZK tu chybí"; rep.append("→ výšky nepoužité\n"); }
            } catch (Exception e) { chm = null; r.note = "výšky ČÚZK nejdou"; rep.append("Výšky ČÚZK: chyba – ").append(e.getMessage()).append('\n'); }
        }
        // ---------------------------------------------------------------- ortofoto
        int[] rgb = null;
        if (wantO) {
            step(pr, "Stahuji ortofoto…");
            int[] st = new int[2];
            rgb = ortho(lat0, lon0, radius, res, n, tc, pr, st);
            rep.append("Ortofoto: ").append(st[0]).append(" / ").append(st[1]).append(" dlaždic\n");
            if (rgb != null) { float[][] ci = TreeFinder.colorIndex(rgb); int g = 0, k = 0; for (int i = 0; i < n * n; i += 7) { if (Float.isNaN(ci[0][i])) continue; k++; if (ci[0][i] >= exgO(op)) g++; } rep.append(String.format(Locale.US, "Zelené plochy: %.0f %%\n", 100.0 * g / Math.max(1, k))); }
        }
        // ---------------------------------------------------------------- budovy z OSM
        boolean[] bld = new boolean[n * n]; int nb = 0;
        if (osm != null) {
            double[] cw = OsmLayer.w20(lat0, lon0); double k20 = 1 / (156543.03392 * Math.cos(Math.toRadians(lat0)) / (1 << 20));
            List<OsmLayer.Tile> ts = null;
            for (int t = 0; t < 12; t++) { ts = osm.around(cw[0], cw[1], radius * k20); if (!ts.isEmpty() && t > 3) break; Thread.sleep(500); }
            double[] xs = new double[64], ys = new double[64];
            for (OsmLayer.Tile t : ts) for (OsmLayer.Bld b : t.b) {
                int m = b.x.length; if (xs.length < m) { xs = new double[m]; ys = new double[m]; }
                for (int i = 0; i < m; i++) { double X = (b.x[i] - cw[0]) / k20, Y = -(b.y[i] - cw[1]) / k20; xs[i] = (X + radius) / res; ys[i] = (radius - Y) / res; }
                TreeFinder.fillPoly(bld, n, xs, ys, m); nb++;
            }
            bld = TreeFinder.dilate(bld, n, (int) Math.max(1, Math.round(1.0 / res)));
        }
        rep.append("Budovy z OSM vynechané: ").append(nb).append('\n');
        // ---------------------------------------------------------------- hledání
        java.util.ArrayList<float[]> t = new java.util.ArrayList<float[]>();
        if (chm != null || rgb != null) {
            step(pr, "Hledám stromy" + (chm != null ? " (výška vegetace" + (rgb != null ? " + ortofoto)" : ")") : " (jen ortofoto)") + "…");
            t.addAll(TreeFinder.find(n, res, chm, rgb, bld, TreeFinder.MAX_TREES, exgC(op), exgO(op), op.minH));
        }
        r.method = chm != null ? (rgb != null ? "výšky + ortofoto" : "výšky") : rgb != null ? "ortofoto" : "";
        rep.append("Z výšek / ortofota: ").append(t.size()).append(" stromů\n");
        if (wantOsm) {
            step(pr, "Stahuji stromy a lesy z OpenStreetMap…");
            try {
                int k0 = t.size();
                osmTrees(west, south, east, north, lat0, lon0, radius, res, n, chm, bld, op, t);
                r.fromOsm = t.size() - k0; r.method += (r.method.isEmpty() ? "" : " + ") + "OSM";
                rep.append("Z OSM (stromy, aleje, lesy): +").append(r.fromOsm).append('\n');
            } catch (Exception e) { rep.append("OSM: chyba – ").append(e.getMessage()).append('\n'); }
        }
        if (t.isEmpty()) {
            r.report = rep.toString();
            throw new Exception("žádný strom nenalezen.\n\n" + r.report + "\nZkus vyšší citlivost, jiný zdroj nebo stromy z OSM.");
        }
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
        r.file = f.getName(); r.report = rep.toString();
        return r;
    }
    static float exgC(Options o) { return o.sens == 0 ? 0.045f : o.sens == 1 ? 0.027f : 0.01f; }
    static float exgO(Options o) { return o.sens == 0 ? 0.07f : o.sens == 1 ? 0.045f : 0.025f; }

    /** Stromy z OSM: body natural=tree, aleje natural=tree_row (po 7 m), lesy landuse=forest / natural=wood vyplněné po forestSpacing m. */
    static void osmTrees(double w, double s, double e, double nn, double lat0, double lon0, double radius, double res, int n, float[] chm, boolean[] bld, Options op, java.util.ArrayList<float[]> out) throws Exception {
        String bb = String.format(Locale.US, "%.6f,%.6f,%.6f,%.6f", s, w, nn, e);
        String q = "[out:json][timeout:90];(node[\"natural\"=\"tree\"](" + bb + ");way[\"natural\"=\"tree_row\"](" + bb + ");way[\"landuse\"=\"forest\"](" + bb + ");way[\"natural\"=\"wood\"](" + bb + ");"
                + "relation[\"landuse\"=\"forest\"](" + bb + ");relation[\"natural\"=\"wood\"](" + bb + "););out geom;";
        byte[] raw = null; Exception last = null;
        for (String ep : new String[] { "https://overpass-api.de/api/interpreter", "https://overpass.kumi.systems/api/interpreter", "https://overpass.private.coffee/api/interpreter" }) {
            try { raw = TileCache.fetch(ep + "?data=" + java.net.URLEncoder.encode(q, "UTF-8"), 15000, 100000); if (raw != null) break; } catch (Exception ex) { last = ex; }
        }
        if (raw == null) throw last != null ? last : new Exception("Overpass neodpovídá");
        JSONArray els = new JSONObject(new String(raw, "UTF-8")).getJSONArray("elements");
        double mLon = 111320.0 * Math.cos(Math.toRadians(lat0));
        // obsazené buňky (už nalezené stromy) – OSM nepřidá strom tam, kde už je
        java.util.HashSet<Long> occ = new java.util.HashSet<Long>(); int cellK = (int) Math.max(1, Math.round(2.5 / res));
        for (float[] t : out) occ.add(((long) ((int) t[0] / cellK) << 32) | ((int) t[1] / cellK));
        java.util.Random rnd = new java.util.Random(12345);
        for (int i = 0; i < els.length(); i++) {
            JSONObject el = els.getJSONObject(i); JSONObject tg = el.optJSONObject("tags"); if (tg == null) tg = new JSONObject();
            String lt = tg.optString("leaf_type", "");
            String type = el.optString("type");
            if (type.equals("node")) {
                double hh = TreeGenNum.num(tg.optString("height", ""), 0), cr = TreeGenNum.num(tg.optString("diameter_crown", ""), 0) / 2;
                addOsm(out, occ, cellK, el.getDouble("lat"), el.getDouble("lon"), lat0, lon0, mLon, radius, res, n, chm, bld, hh, cr, lt, rnd, true);
                continue;
            }
            List<double[][]> rings = new java.util.ArrayList<double[][]>();
            JSONArray geom = el.optJSONArray("geometry");
            if (geom != null) rings.add(pts(geom));
            JSONArray mem = el.optJSONArray("members");
            if (mem != null) for (int k = 0; k < mem.length(); k++) { JSONObject m = mem.getJSONObject(k); if ("outer".equals(m.optString("role")) && m.optJSONArray("geometry") != null) rings.add(pts(m.getJSONArray("geometry"))); }
            boolean row = "tree_row".equals(tg.optString("natural"));
            for (double[][] rg : rings) {
                if (rg.length < 2) continue;
                if (row) {                                                    // alej: strom po 7 m
                    for (int k = 0; k + 1 < rg.length; k++) {
                        double dx = (rg[k + 1][1] - rg[k][1]) * mLon, dy = (rg[k + 1][0] - rg[k][0]) * 111320.0, L = Math.hypot(dx, dy);
                        for (double d = 0; d < L; d += 7) addOsm(out, occ, cellK, rg[k][0] + (rg[k + 1][0] - rg[k][0]) * d / L, rg[k][1] + (rg[k + 1][1] - rg[k][1]) * d / L, lat0, lon0, mLon, radius, res, n, chm, bld, 0, 0, lt, rnd, true);
                    }
                    continue;
                }
                // les: mnohoúhelník vyplnit stromy v mřížce s náhodným posunem
                int m = rg.length; double[] xs = new double[m], ys = new double[m];
                double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
                for (int k = 0; k < m; k++) { xs[k] = (rg[k][1] - lon0) * mLon; ys[k] = (rg[k][0] - lat0) * 111320.0; x0 = Math.min(x0, xs[k]); x1 = Math.max(x1, xs[k]); y0 = Math.min(y0, ys[k]); y1 = Math.max(y1, ys[k]); }
                x0 = Math.max(x0, -radius); x1 = Math.min(x1, radius); y0 = Math.max(y0, -radius); y1 = Math.min(y1, radius);
                double sp = op.forestSpacing;
                for (double y = y0; y < y1; y += sp) for (double x = x0; x < x1; x += sp) {
                    double px = x + (rnd.nextDouble() - 0.5) * sp * 0.8, py = y + (rnd.nextDouble() - 0.5) * sp * 0.8;
                    if (!inPoly(xs, ys, m, px, py)) continue;
                    addOsm(out, occ, cellK, lat0 + py / 111320.0, lon0 + px / mLon, lat0, lon0, mLon, radius, res, n, chm, bld, 0, 0, lt, rnd, false);
                    if (out.size() >= TreeFinder.MAX_TREES) return;
                }
            }
        }
    }
    static double[][] pts(JSONArray g) throws Exception { double[][] r = new double[g.length()][]; for (int k = 0; k < r.length; k++) { JSONObject p = g.getJSONObject(k); r[k] = new double[] { p.getDouble("lat"), p.getDouble("lon") }; } return r; }
    static boolean inPoly(double[] xs, double[] ys, int m, double x, double y) {
        boolean in = false; for (int i = 0, j = m - 1; i < m; j = i++) if ((ys[i] > y) != (ys[j] > y) && x < xs[i] + (y - ys[i]) / (ys[j] - ys[i]) * (xs[j] - xs[i])) in = !in; return in;
    }
    static void addOsm(java.util.ArrayList<float[]> out, java.util.HashSet<Long> occ, int cellK, double la, double lo, double lat0, double lon0, double mLon, double radius, double res, int n,
                       float[] chm, boolean[] bld, double hh, double cr, String lt, java.util.Random rnd, boolean single) {
        double X = (lo - lon0) * mLon, Y = (la - lat0) * 111320.0;
        int c = (int) Math.floor((X + radius) / res), r = (int) Math.floor((radius - Y) / res);
        if (r < 0 || c < 0 || r >= n || c >= n || bld[r * n + c]) return;
        long key = ((long) (r / cellK) << 32) | (c / cellK);
        if (!occ.add(key)) return;
        float h = (float) hh;
        if (chm != null) { float v = chm[r * n + c]; if (!single && v < 2) { occ.remove(key); return; } if (v >= 2) h = v; }   // les: kde je holina, strom nebude
        boolean con = lt.contains("needle") ? true : lt.contains("broad") ? false : !single && rnd.nextDouble() < 0.45;
        if (h <= 0) h = (float) (single ? 9 + rnd.nextDouble() * 8 : (con ? 16 : 13) + rnd.nextDouble() * 10);
        float rr = cr > 0 ? (float) cr : (float) (con ? Math.max(1.2, h * 0.17) : Math.min(6, 1.6 + h * 0.2 + rnd.nextDouble()));
        out.add(new float[] { r, c, h, rr, con ? 1 : 0 });
    }

    static final class TreeGenNum { static double num(String v, double def) { try { return Double.parseDouble(v.replace(",", ".").replaceAll("[^0-9.]", "")); } catch (Exception e) { return def; } } }
    static void step(Progress p, String w) throws Exception { if (p != null && !p.step(w)) throw new Exception("zrušeno"); }

    /** Výškový model n × n v obdélníku (WGS84) z ImageServeru (exportImage, float32 GeoTIFF); druhá adresa jako záloha. */
    static float[] height(String url, String alt, double w, double s, double e, double nn, int n) throws Exception {
        Exception last = null;
        for (String u : new String[] { url, alt }) {
            try {
                String q = u + "/exportImage?bbox=" + String.format(Locale.US, "%.7f,%.7f,%.7f,%.7f", w, s, e, nn) + "&bboxSR=4326&imageSR=4326&size=" + n + "," + n
                        + "&format=tiff&pixelType=F32&interpolation=RSP_BilinearInterpolation&adjustAspectRatio=false&f=image";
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
    static int[] ortho(final double lat0, final double lon0, final double radius, final double res, final int n, final TileCache tc, final Progress pr, int[] stat) throws Exception {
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
        stat[0] = ok.get(); stat[1] = tw * th;
        if (ok.get() == 0) return null;
        for (int i = 0; i < n * n; i++) if (!have[i]) rgb[i] = -1;          // bez ortofota: barva neznámá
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
