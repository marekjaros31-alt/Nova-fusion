package cz.maros.phonemodule.operator;

import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Alternativní mapa simulace: 3D model Brna z magistrátu místo OSM kvádrů. Čtverce 1×1 km se stahují podle polohy kamery
 * (okruh ~1,3 km, nejbližší napřed), uloží se jako .bin (rychlé načtení offline) a postaví se z nich síť pro OpenGL.
 * Výšky modelu (Bpv) se srovnají s terénem simulace podle vzorků brněnského terénu – budovy nelevitují ani se neboří.
 */
public final class BrnoCity {
    /** Převod pro simulaci: (lat, lon) → místní (e, n) [m]; výška terénu simulace (NaN = ještě není). */
    public interface Proj { double[] en(double lat, double lon); double ground(double e, double n); }

    public static final class Mesh {
        public String name; public GlTerrain.Static st; public double ae, an; public double e0, n0, e1, n1;   // obdélník v místních [m]
        public int tris; boolean demMiss, orthoMiss; long builtAt; int tries; double dz;
    }

    private final File dir;
    private final Proj proj;
    private volatile RoadNet.Ortho ortho;
    private final Map<String, BrnoData.Cell> known = new HashMap<String, BrnoData.Cell>();
    private final Map<String, Mesh> meshes = new HashMap<String, Mesh>();
    private final java.util.Set<String> failed = new java.util.HashSet<String>();
    private volatile double camLat = Double.NaN, camLon, qLat = Double.NaN, qLon;
    private volatile boolean alive = true;
    public volatile boolean enabled;
    public volatile int version;                  // změna sady načtených čtverců (OSM budovy se přestaví)
    public volatile String status = "";
    public volatile String lastError = "";
    private volatile int downloading;
    private long lastQueryFail;
    static final double RADIUS = 1300, DROP = 2600;
    static final int MAX_CELLS = 12;

    public BrnoCity(File root, Proj p) {
        dir = new File(root, "brno3d"); dir.mkdirs();
        proj = p;
        loadIndex();
        Thread t = new Thread("brno3d") { public void run() { loop(); } };
        t.setDaemon(true); t.setPriority(Thread.MIN_PRIORITY + 1); t.start();
    }

    public void setOrtho(RoadNet.Ortho o) { ortho = o; }
    public void shutdown() { alive = false; synchronized (this) { notifyAll(); } }

    /** Poloha kamery (volá simulace každý snímek – levné). */
    public void camera(double lat, double lon) {
        if (!enabled) return;
        boolean wake = Double.isNaN(camLat) || dist(lat, lon, camLat, camLon) > 150;
        camLat = lat; camLon = lon;
        if (wake) synchronized (this) { notifyAll(); }
    }

    /** Načtené čtverce k vykreslení (kopie seznamu). */
    public List<Mesh> ready() { synchronized (meshes) { return new ArrayList<Mesh>(meshes.values()); } }

    /** Leží místo (e, n) v načteném čtverci Brna? Tam se OSM budovy nekreslí. */
    public boolean covers(double e, double n) {
        if (!enabled) return false;
        synchronized (meshes) { for (Mesh m : meshes.values()) if (m.st != null && e >= m.e0 && e <= m.e1 && n >= m.n0 && n <= m.n1) return true; }
        return false;
    }

    /** Uvolní sítě (vypnutí vrstvy). */
    public void clear() {
        synchronized (meshes) { for (Mesh m : meshes.values()) if (m.st != null) m.st.release(); meshes.clear(); }
        version++;
    }

    // ------------------------------------------------------------------ pracovní vlákno
    private void loop() {
        while (alive) {
            try {
                if (!enabled || Double.isNaN(camLat)) { synchronized (this) { wait(2000); } continue; }
                double la = camLat, lo = camLon;
                if (Double.isNaN(qLat) || dist(la, lo, qLat, qLon) > 500) query(la, lo);
                List<BrnoData.Cell> want = wanted(la, lo);
                dropFar(la, lo);
                BrnoData.Cell next = null;
                synchronized (meshes) {
                    for (BrnoData.Cell c : want) {
                        Mesh m = meshes.get(c.name);
                        if (m == null && !failed.contains(c.name)) { next = c; break; }
                        if (m != null && (m.demMiss || m.orthoMiss) && m.tries < 8 && System.currentTimeMillis() - m.builtAt > 20000) { next = c; break; }   // terén / ortofoto dorazily
                    }
                }
                if (next != null) { work(next); continue; }
                updateStatus(want.size());
                synchronized (this) { wait(1500); }
            } catch (InterruptedException e) { return; }
            catch (Throwable e) { lastError = e.getClass().getSimpleName() + ": " + e.getMessage(); try { Thread.sleep(3000); } catch (InterruptedException ie) { return; } }
        }
    }

    private void updateStatus(int want) {
        int n; synchronized (meshes) { n = meshes.size(); }
        status = known.isEmpty() && !lastError.isEmpty() ? "chyba: " + lastError
                : want == 0 ? "mimo Brno (žádný čtverec magistrátu)" : n + "/" + want + " čtverců" + (downloading > 0 ? " · stahuji" : "") + (failed.isEmpty() ? "" : " · nedostupné " + failed.size());
    }

    /** Index čtverců kolem polohy (ArcGIS); bez sítě poslouží uložený index. */
    private void query(double la, double lo) {
        if (System.currentTimeMillis() - lastQueryFail < 30000) return;
        double dla = 2500 / 111320.0, dlo = 2500 / (111320.0 * Math.cos(Math.toRadians(la)));
        try {
            String s = new String(get(BrnoData.gridQuery(la - dla, lo - dlo, la + dla, lo + dlo)), "UTF-8");
            List<BrnoData.Cell> cs = BrnoData.parseGrid(new org.json.JSONObject(s));
            synchronized (known) { for (BrnoData.Cell c : cs) known.put(c.name, c); }
            saveIndex();
            qLat = la; qLon = lo;
        } catch (Exception e) {
            lastQueryFail = System.currentTimeMillis();
            lastError = "index čtverců: " + e.getMessage();
            qLat = la; qLon = lo;                                                   // offline: zkusí znovu po posunu / 30 s
        }
    }

    private List<BrnoData.Cell> wanted(final double la, final double lo) {
        List<BrnoData.Cell> l = new ArrayList<BrnoData.Cell>();
        synchronized (known) { for (BrnoData.Cell c : known.values()) if (cellDist(c, la, lo) < RADIUS) l.add(c); }
        java.util.Collections.sort(l, new java.util.Comparator<BrnoData.Cell>() { public int compare(BrnoData.Cell a, BrnoData.Cell b) { return Double.compare(cellDist(a, la, lo), cellDist(b, la, lo)); } });
        return l.size() > MAX_CELLS ? new ArrayList<BrnoData.Cell>(l.subList(0, MAX_CELLS)) : l;
    }

    private void dropFar(double la, double lo) {
        boolean ch = false;
        synchronized (meshes) {
            java.util.Iterator<Map.Entry<String, Mesh>> it = meshes.entrySet().iterator();
            while (it.hasNext()) {
                Map.Entry<String, Mesh> en = it.next(); BrnoData.Cell c; synchronized (known) { c = known.get(en.getKey()); }
                if (c == null || cellDist(c, la, lo) > DROP) { if (en.getValue().st != null) en.getValue().st.release(); it.remove(); ch = true; }
            }
        }
        if (ch) version++;
    }

    /** Stáhnout (pokud chybí) → načíst → postavit síť. */
    private void work(BrnoData.Cell c) {
        File bin = new File(dir, c.name + ".bin");
        BrnoData.Model m = null;
        try {
            if (bin.exists()) { try { m = BrnoData.load(bin); } catch (Exception e) { bin.delete(); } }
            if (m == null) {
                downloading++; updateStatus(1);
                File zip = new File(dir, c.name + ".zip");
                try {
                    if (!zipOk(zip)) download(c.name, zip);
                    InputStream in = new java.io.FileInputStream(zip);
                    try { m = BrnoData.readZip(in); } finally { in.close(); }
                    if (m.nt == 0) throw new Exception("v ZIPu nejsou budovy (" + m.objFiles + " OBJ, přeskočeno " + m.skipped + ")");
                    BrnoData.save(m, bin);
                    zip.delete();                                                     // .bin stačí (ZIP se dá kdykoli stáhnout znovu)
                } finally { downloading--; }
            }
            Mesh old; synchronized (meshes) { old = meshes.get(c.name); }
            Mesh mm = build(c.name, m, old);
            synchronized (meshes) { Mesh prev = meshes.put(c.name, mm); if (prev != null && prev.st != null && prev != mm) prev.st.release(); }
            version++;
        } catch (Throwable e) {
            lastError = c.name + ": " + e.getMessage();
            synchronized (meshes) { failed.add(c.name); }
        }
    }

    public void retryFailed() { synchronized (meshes) { failed.clear(); } lastQueryFail = 0; synchronized (this) { notifyAll(); } }

    // ------------------------------------------------------------------ síť pro OpenGL
    static final int[] FACADE = { 0xFFE9DEC6, 0xFFE4D0A6, 0xFFEDE1B4, 0xFFD9D8D3, 0xFFE4C6B4, 0xFFD2DABF, 0xFFCBD3DA, 0xFFEEECE6, 0xFFE8D8C0, 0xFFDCCBB4 };
    static final int[] ROOFS = { 0xFFA4523F, 0xFF8A4A3A, 0xFF545860, 0xFFB0624A, 0xFF6E5A50, 0xFF7A7F86 };

    Mesh build(String name, BrnoData.Model m, Mesh old) {
        // afinní převod S-JTSK (východ, jih) → místní (e, n): Křovák je konformní, na 1 km je chyba lineárního přiblížení pod 1 cm
        double cE = m.e0 + 500, cS = m.s0 - 500;
        double[] p0 = enOf(cE, cS), pe = enOf(cE + 100, cS), ps = enOf(cE, cS + 100);
        double aee = (pe[0] - p0[0]) / 100, ane = (pe[1] - p0[1]) / 100, aes = (ps[0] - p0[0]) / 100, ans = (ps[1] - p0[1]) / 100;
        double de0 = m.e0 - cE, ds0 = m.s0 - cS;
        Mesh r = new Mesh(); r.name = name; r.tries = old != null ? old.tries + 1 : 0; r.builtAt = System.currentTimeMillis();
        // výška modelu vs terén simulace (medián rozdílů ve vzorcích brněnského terénu)
        double[] diff = new double[Math.max(1, m.nter)]; int nd = 0;
        for (int i = 0; i < m.nter; i++) {
            double de = de0 + m.ter[3 * i], ds = ds0 + m.ter[3 * i + 1];
            double e = p0[0] + aee * de + aes * ds, n = p0[1] + ane * de + ans * ds;
            double g = proj.ground(e, n);
            if (!Double.isNaN(g)) diff[nd++] = g - (m.h0 + m.ter[3 * i + 2]);
        }
        double dz = 0;
        if (nd >= Math.max(3, m.nter / 3)) { java.util.Arrays.sort(diff, 0, nd); dz = diff[nd / 2]; if (Math.abs(dz) > 30) dz = 0; }
        else r.demMiss = m.nter > 0;
        r.dz = dz;
        // vrcholy v místních souřadnicích
        int nv = m.nv; double[] E = new double[nv], Nn = new double[nv]; double[] U = new double[nv];
        double e0 = Double.POSITIVE_INFINITY, n0 = Double.POSITIVE_INFINITY, e1 = Double.NEGATIVE_INFINITY, n1 = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < nv; i++) {
            double de = de0 + m.v[3 * i], ds = ds0 + m.v[3 * i + 1];
            E[i] = p0[0] + aee * de + aes * ds; Nn[i] = p0[1] + ane * de + ans * ds; U[i] = m.h0 + m.v[3 * i + 2] + dz;
            e0 = Math.min(e0, E[i]); e1 = Math.max(e1, E[i]); n0 = Math.min(n0, Nn[i]); n1 = Math.max(n1, Nn[i]);
        }
        r.ae = (e0 + e1) / 2; r.an = (n0 + n1) / 2; r.e0 = e0; r.e1 = e1; r.n0 = n0; r.n1 = n1;
        // trojúhelníky: barva podle druhu plochy (střecha / stěna), skupiny (budovy) a ortofota; stínování podle normály
        RoadNet.Ortho ph = ortho;
        double sa = Math.toRadians(135), lx = Math.sin(sa) * 0.6, ly = Math.cos(sa) * 0.6, lz = 0.8;
        float[] xyz = new float[9 * m.nt]; int[] col = new int[3 * m.nt]; int k = 0, phHit = 0, phTry = 0;
        for (int t = 0; t < m.nt; t++) {
            int a = m.tri[3 * t], b = m.tri[3 * t + 1], c = m.tri[3 * t + 2];
            double ux = E[b] - E[a], uy = Nn[b] - Nn[a], uz = U[b] - U[a], vx = E[c] - E[a], vy = Nn[c] - Nn[a], vz = U[c] - U[a];
            double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx, len = Math.sqrt(nx * nx + ny * ny + nz * nz);
            if (len < 1e-6) continue;
            nx /= len; ny /= len; nz /= len;
            int g = m.grp[t], h = (g * 0x9E3779B1) >>> 7;
            boolean roof = Math.abs(nz) > 0.35;
            double lam = Math.abs(nx * lx + ny * ly + nz * lz);                 // oboustranně (orientace ploch v datech se liší)
            double sh = roof ? 0.78 + 0.22 * lam : 0.58 + 0.42 * lam;
            int base = roof ? ROOFS[h % ROOFS.length] : FACADE[h % FACADE.length];
            int[] vi = { a, b, c };
            for (int q = 0; q < 3; q++) {
                int v = vi[q], cc = base;
                if (roof && ph != null) {
                    phTry++;
                    int p = ph.rgb(E[v], Nn[v]);
                    if (p != 0) { phHit++; cc = mix(p, base, 0.8); }
                }
                xyz[3 * k] = (float) (E[v] - r.ae); xyz[3 * k + 1] = (float) (Nn[v] - r.an); xyz[3 * k + 2] = (float) U[v];
                col[k++] = shade(cc, sh);
            }
        }
        r.orthoMiss = ph != null && phTry > 0 && phHit < phTry * 0.6;
        r.tris = k / 3;
        r.st = new GlTerrain.Static(xyz, col, k);
        return r;
    }

    private double[] enOf(double east, double south) {
        double[] ll = BrnoData.sjtskToWgs(south, -east);
        return proj.en(ll[0], ll[1]);
    }

    static int mix(int a, int b, double f) {
        int r = (int) (((a >> 16) & 255) * f + ((b >> 16) & 255) * (1 - f)), g = (int) (((a >> 8) & 255) * f + ((b >> 8) & 255) * (1 - f)), bl = (int) ((a & 255) * f + (b & 255) * (1 - f));
        return 0xFF000000 | (r << 16) | (g << 8) | bl;
    }
    static int shade(int c, double s) {
        int r = Math.min(255, (int) (((c >> 16) & 255) * s)), g = Math.min(255, (int) (((c >> 8) & 255) * s)), b = Math.min(255, (int) ((c & 255) * s));
        return 0xFF000000 | (r << 16) | (g << 8) | b;
    }

    // ------------------------------------------------------------------ síť a soubory
    private static byte[] get(String url) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
        c.setConnectTimeout(15000); c.setReadTimeout(30000); c.setRequestProperty("User-Agent", "MAROS-Phone/1 (simulace, 3D model Brna)");
        try {
            if (c.getResponseCode() != 200) throw new Exception("HTTP " + c.getResponseCode());
            InputStream in = c.getInputStream(); try { return BrnoData.readAll(in, 20L << 20); } finally { in.close(); }
        } finally { c.disconnect(); }
    }

    private void download(String cell, File zip) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(BrnoData.DOWNLOAD).openConnection();
        c.setConnectTimeout(15000); c.setReadTimeout(180000); c.setDoOutput(true); c.setRequestMethod("POST");
        c.setRequestProperty("User-Agent", "MAROS-Phone/1 (simulace, 3D model Brna)");
        c.setRequestProperty("Content-Type", "application/x-www-form-urlencoded");
        File tmp = new File(zip.getPath() + ".part");
        try {
            OutputStream o = c.getOutputStream(); try { o.write(BrnoData.postBody(cell)); } finally { o.close(); }
            if (c.getResponseCode() != 200) throw new Exception("stažení HTTP " + c.getResponseCode());
            InputStream in = c.getInputStream(); OutputStream fo = new FileOutputStream(tmp);
            try { byte[] b = new byte[1 << 16]; int r; long n = 0; while ((r = in.read(b)) > 0) { fo.write(b, 0, r); n += r; if (n > (300L << 20)) throw new Exception("příliš velký"); } }
            finally { in.close(); fo.close(); }
            if (!zipOk(tmp)) throw new Exception("server nevrátil ZIP");
            if (!tmp.renameTo(zip)) throw new Exception("nelze uložit");
        } finally { c.disconnect(); tmp.delete(); }
    }

    static boolean zipOk(File f) {
        if (!f.exists() || f.length() < 100) return false;
        try { java.util.zip.ZipFile z = new java.util.zip.ZipFile(f); try { return z.size() > 0; } finally { z.close(); } } catch (Exception e) { return false; }
    }

    private void loadIndex() {
        File f = new File(dir, "cells.json");
        if (!f.exists()) return;
        try {
            byte[] b; InputStream in = new java.io.FileInputStream(f); try { b = BrnoData.readAll(in, 4L << 20); } finally { in.close(); }
            org.json.JSONArray a = new org.json.JSONArray(new String(b, "UTF-8"));
            for (int i = 0; i < a.length(); i++) {
                org.json.JSONObject o = a.getJSONObject(i); BrnoData.Cell c = new BrnoData.Cell();
                c.name = o.getString("n"); c.la0 = o.getDouble("a"); c.lo0 = o.getDouble("b"); c.la1 = o.getDouble("c"); c.lo1 = o.getDouble("d");
                known.put(c.name, c);
            }
        } catch (Exception ignored) { }
    }

    private void saveIndex() {
        try {
            org.json.JSONArray a = new org.json.JSONArray();
            synchronized (known) { for (BrnoData.Cell c : known.values()) a.put(new org.json.JSONObject().put("n", c.name).put("a", c.la0).put("b", c.lo0).put("c", c.la1).put("d", c.lo1)); }
            File f = new File(dir, "cells.json"), tmp = new File(dir, "cells.json.tmp");
            OutputStream o = new FileOutputStream(tmp); try { o.write(a.toString().getBytes("UTF-8")); } finally { o.close(); }
            if (!tmp.renameTo(f)) { f.delete(); tmp.renameTo(f); }
        } catch (Exception ignored) { }
    }

    /** Uložená data: {čtverců, bajtů}. */
    public long[] stored() {
        long n = 0, b = 0; File[] fs = dir.listFiles();
        if (fs != null) for (File f : fs) if (f.getName().endsWith(".bin")) { n++; b += f.length(); }
        return new long[] { n, b };
    }

    static double dist(double la, double lo, double la2, double lo2) { return Math.hypot((la - la2) * 111320, (lo - lo2) * 111320 * Math.cos(Math.toRadians(la))); }
    static double cellDist(BrnoData.Cell c, double la, double lo) {
        double cla = Math.max(c.la0, Math.min(c.la1, la)), clo = Math.max(c.lo0, Math.min(c.lo1, lo));
        return dist(la, lo, cla, clo);
    }
}
