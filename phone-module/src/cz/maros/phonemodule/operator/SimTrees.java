package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;

/**
 * Přídavná vrstva stromů pro simulaci: soubory „MAROS stromy 1“ (z PC aplikace – výška vegetace DMP − DMR a ortofoto)
 * nebo GeoJSON s body (např. stromy z OSM, QGIS). Polohy v px z20 (nezávislé na počátku simulace), mřížka 16 m pro srážky.
 */
public final class SimTrees {
    public static final String FORMAT = "MAROS stromy 1";
    public int n;
    public double[] wx = new double[0], wy = new double[0];      // px z20
    public float[] h = new float[0], r = new float[0];
    public byte[] kind = new byte[0];                            // 0 listnatý, 1 jehličnatý
    public final List<String> files = new ArrayList<String>();
    public int version;
    double cell = -1; HashMap<Long, int[]> grid = new HashMap<Long, int[]>();

    /** Složky s vrstvami: MAROS/layers a Stažené. */
    public static List<File> find(File... dirs) {
        List<File> out = new ArrayList<File>();
        for (File d : dirs) {
            File[] fs = d.listFiles(); if (fs == null) continue;
            for (File f : fs) {
                String nm = f.getName().toLowerCase(Locale.ROOT);
                if (!f.isFile() || !(nm.endsWith(".json") || nm.endsWith(".geojson")) || f.length() < 20) continue;
                try { String head = head(f, 400); if (head.contains(FORMAT) || head.contains("FeatureCollection") && (nm.contains("strom") || nm.contains("tree") || head.contains("\"Point\""))) out.add(f); }
                catch (IOException e) { }
            }
        }
        return out;
    }
    static String head(File f, int k) throws IOException {
        FileInputStream in = new FileInputStream(f);
        try { byte[] b = new byte[(int) Math.min(k, f.length())]; int o = 0, rr; while (o < b.length && (rr = in.read(b, o, b.length - o)) > 0) o += rr; return new String(b, 0, o, "UTF-8"); }
        finally { in.close(); }
    }

    /** Načte všechny soubory (vrací počet stromů, chyby do err). */
    public static SimTrees load(List<File> fs, StringBuilder err) {
        SimTrees t = new SimTrees();
        for (File f : fs) {
            try { int k = t.addFile(f); if (k > 0) t.files.add(f.getName() + " (" + k + ")"); }
            catch (Exception e) { if (err != null) err.append(f.getName()).append(": ").append(e.getMessage()).append('\n'); }
        }
        return t;
    }
    int addFile(File f) throws Exception {
        byte[] b; FileInputStream fi = new FileInputStream(f); try { b = PointCloud.readAll(fi); } finally { fi.close(); }
        JSONObject o = new JSONObject(new String(b, "UTF-8"));
        int k0 = n;
        JSONArray tr = o.optJSONArray("trees");
        if (tr != null) {
            for (int i = 0; i < tr.length(); i++) {
                JSONArray a = tr.getJSONArray(i);
                add(a.getDouble(0), a.getDouble(1), a.length() > 2 ? a.getDouble(2) : 10, a.length() > 3 ? a.getDouble(3) : 3, a.length() > 4 ? a.getInt(4) : 0);
            }
        } else {
            JSONArray fe = o.optJSONArray("features"); if (fe == null) throw new IOException("není vrstva stromů ani GeoJSON");
            for (int i = 0; i < fe.length(); i++) {
                JSONObject ft = fe.optJSONObject(i); if (ft == null) continue;
                JSONObject g = ft.optJSONObject("geometry"); if (g == null || !"Point".equals(g.optString("type"))) continue;
                JSONArray c = g.getJSONArray("coordinates");
                JSONObject p = ft.optJSONObject("properties"); if (p == null) p = new JSONObject();
                double hh = num(p, 0, "height", "vyska", "vyska_m", "h", "est_height");
                double rr = num(p, 0, "crown", "koruna", "koruna_m", "radius", "r", "crown_radius");
                if (rr <= 0) { double dm = num(p, 0, "diameter_crown", "crown_diameter"); if (dm > 0) rr = dm / 2; }
                if (hh <= 0) hh = rr > 0 ? 2.6 * rr + 1.5 : 10;
                if (rr <= 0) rr = Math.max(1.2, Math.min(6, hh * 0.3));
                String lt = (p.optString("leaf_type", "") + p.optString("druh", "") + p.optString("type", "")).toLowerCase(Locale.ROOT);
                int kd = lt.contains("needle") || lt.contains("jehl") || lt.equals("1") || lt.contains("conifer") ? 1 : 0;
                add(c.getDouble(1), c.getDouble(0), hh, rr, kd);
            }
        }
        version++;
        return n - k0;
    }
    static double num(JSONObject p, double def, String... keys) {
        for (String k : keys) {
            Object v = p.opt(k); if (v == null) continue;
            if (v instanceof Number) return ((Number) v).doubleValue();
            try { return Double.parseDouble(String.valueOf(v).replace(",", ".").replaceAll("[^0-9.\\-]", "")); } catch (NumberFormatException e) { }
        }
        return def;
    }
    void add(double lat, double lon, double hh, double rr, int kd) {
        if (Double.isNaN(lat) || Double.isNaN(lon) || hh < 1 || hh > 90) return;
        if (n == wx.length) {
            int c = Math.max(1024, n * 2);
            wx = java.util.Arrays.copyOf(wx, c); wy = java.util.Arrays.copyOf(wy, c); h = java.util.Arrays.copyOf(h, c); r = java.util.Arrays.copyOf(r, c); kind = java.util.Arrays.copyOf(kind, c);
        }
        double[] w = OsmLayer.w20(lat, lon);
        wx[n] = w[0]; wy[n] = w[1]; h[n] = (float) hh; r[n] = (float) Math.max(0.5, Math.min(12, rr)); kind[n] = (byte) kd; n++;
    }
    /** Mřížka 16 m (k20 = px z20 na metr v místě simulace) pro rychlé srážky. */
    public void index(double k20) {
        cell = 16 * k20;
        HashMap<Long, List<Integer>> tmp = new HashMap<Long, List<Integer>>();
        for (int i = 0; i < n; i++) { long key = key(wx[i], wy[i]); List<Integer> l = tmp.get(key); if (l == null) { l = new ArrayList<Integer>(); tmp.put(key, l); } l.add(i); }
        grid.clear();
        for (java.util.Map.Entry<Long, List<Integer>> e : tmp.entrySet()) { List<Integer> l = e.getValue(); int[] a = new int[l.size()]; for (int i = 0; i < a.length; i++) a[i] = l.get(i); grid.put(e.getKey(), a); }
    }
    long key(double x, double y) { return ((long) Math.floor(x / cell) << 32) ^ ((long) Math.floor(y / cell) & 0xFFFFFFFFL); }
    /** Indexy stromů v okolí bodu (px z20) do vzdálenosti rad (px). */
    public void near(double x, double y, double rad, List<Integer> out) {
        out.clear(); if (n == 0 || cell <= 0) return;
        int c0 = (int) Math.floor((x - rad) / cell), c1 = (int) Math.floor((x + rad) / cell), r0 = (int) Math.floor((y - rad) / cell), r1 = (int) Math.floor((y + rad) / cell);
        for (int i = c0; i <= c1; i++) for (int j = r0; j <= r1; j++) {
            int[] a = grid.get(((long) i << 32) ^ (j & 0xFFFFFFFFL)); if (a == null) continue;
            for (int q : a) out.add(q);
        }
    }
    /** Výška nasazení koruny nad zemí. */
    public float crownBase(int i) { return h[i] * (kind[i] == 1 ? 0.18f : 0.38f); }
}
