package cz.maros.phonemodule.operator;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.json.JSONArray;
import org.json.JSONObject;

/**
 * Stažení mračna z webového formátu Potree (oktalový strom po úrovních detailu) až do zvoleného počtu bodů:
 *  - Potree 1.x: cloud.js + uzly data/r/…/r0123.bin (POSITION_CARTESIAN, COLOR_PACKED, INTENSITY, …) nebo .las; hierarchie v cloud.js nebo .hrc.
 *  - Potree 2.0: metadata.json + hierarchy.bin + octree.bin (kódování DEFAULT i BROTLI), uzly se stahují po rozsazích (HTTP Range).
 * Bere celé úrovně stromu od nejhrubší – výsledek je rovnoměrně zředěné celé mračno.
 */
public final class PotreeFetch {
    public interface Net { byte[] get(String url, long from, long to) throws IOException; }   // to = −1: celý soubor

    /** HTTP s rozsahem (Range). */
    public static final Net HTTP = new Net() {
        public byte[] get(String url, long from, long to) throws IOException {
            IOException last = null;
            for (int a = 0; a < 3; a++) {
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL(url).openConnection();
                    c.setConnectTimeout(15000); c.setReadTimeout(60000); c.setRequestProperty("User-Agent", "MAROS-Phone");
                    if (from > 0 || to >= 0) c.setRequestProperty("Range", "bytes=" + from + "-" + (to >= 0 ? String.valueOf(to) : ""));
                    int code = c.getResponseCode();
                    if (code >= 400) throw new IOException("HTTP " + code + " " + url);
                    byte[] b = PointCloud.readAll(c.getInputStream());
                    if (code == 200 && (from > 0 || to >= 0)) {                   // server rozsah neumí: vyříznout
                        int e = to >= 0 ? (int) Math.min(b.length, to + 1) : b.length;
                        b = java.util.Arrays.copyOfRange(b, (int) Math.min(from, b.length), e);
                    }
                    return b;
                } catch (IOException ex) { last = ex; try { Thread.sleep(800 * (a + 1)); } catch (InterruptedException ie) { throw ex; } }
                finally { if (c != null) c.disconnect(); }
            }
            throw last;
        }
    };

    static final class Node {
        String name; int level; long points; double[] min, max;
        int type; long off, size; boolean proxy; int mask;                    // 2.0
        boolean hasKids;                                                      // 1.x
        List<Node> kids = new ArrayList<Node>();
    }

    public static PointCloud load(String url, int budget, Net net, PointCloud.Progress pr) throws Exception {
        budget = Math.min(budget, PointCloud.memCap());
        String low = url.toLowerCase(Locale.ROOT);
        if (low.endsWith("metadata.json")) return load2(url, budget, net, pr, new PointCloud());
        return load1(url, budget, net, pr, new PointCloud());
    }
    /** Stáhnout rovnou do souboru PLY – bez omezení pamětí, jen místem v telefonu (maxBytes). Vrací počet bodů. */
    public static long loadToFile(String url, long budget, File out, long maxBytes, Net net, PointCloud.Progress pr) throws Exception {
        PointCloud.PlySink sk = new PointCloud.PlySink(out, maxBytes);
        try {
            String low = url.toLowerCase(Locale.ROOT);
            if (low.endsWith("metadata.json")) load2(url, budget, net, pr, sk); else load1(url, budget, net, pr, sk);
            return sk.count();
        } catch (Exception e) { sk.abort(); throw e; }
    }
    static String base(String url) { return url.substring(0, url.lastIndexOf('/') + 1); }
    static double[] child(double[] mn, double[] mx, int i, boolean max) {
        double[] a = mn.clone(), b = mx.clone();
        for (int k = 0; k < 3; k++) {
            int bit = k == 0 ? 4 : k == 1 ? 2 : 1; double h = (mx[k] - mn[k]) / 2;
            if ((i & bit) != 0) a[k] += h; else b[k] -= h;
        }
        return max ? b : a;
    }
    static boolean step(PointCloud.Progress pr, String w, double f) throws IOException { if (pr != null && !pr.step(w, f)) throw new IOException("zrušeno"); return true; }

    // ================================================================= Potree 2.0
    static PointCloud load2(String url, long budget, Net net, PointCloud.Progress pr, PointCloud pc) throws Exception {
        step(pr, "Metadata", 0);
        JSONObject md = new JSONObject(new String(net.get(url, 0, -1), "UTF-8"));
        String b = base(url);
        boolean brotli = "BROTLI".equalsIgnoreCase(md.optString("encoding", "DEFAULT"));
        JSONArray sc = md.getJSONArray("scale"), of = md.getJSONArray("offset");
        double[] scale = { sc.getDouble(0), sc.getDouble(1), sc.getDouble(2) }, offset = { of.getDouble(0), of.getDouble(1), of.getDouble(2) };
        JSONObject bb = md.getJSONObject("boundingBox");
        double[] mn = arr(bb.getJSONArray("min")), mx = arr(bb.getJSONArray("max"));
        JSONArray at = md.getJSONArray("attributes");
        // rozložení atributů: DEFAULT = po bodech (interleaved), BROTLI = po atributech (pozice 16 B Morton, barva 8 B Morton)
        int na = at.length(); String[] an = new String[na]; int[] asz = new int[na]; String[] aty = new String[na];
        int bpp = 0;
        for (int i = 0; i < na; i++) { JSONObject a = at.getJSONObject(i); an[i] = a.getString("name"); asz[i] = a.getInt("size"); aty[i] = a.optString("type", ""); bpp += asz[i]; }
        JSONObject hi = md.getJSONObject("hierarchy");
        Node root = new Node(); root.name = "r"; root.min = mn; root.max = mx; root.proxy = true; root.off = 0; root.size = hi.getLong("firstChunkSize");
        // BFS po úrovních s rozpočtem
        List<Node> chosen = new ArrayList<Node>(); List<Node> level = new ArrayList<Node>(); level.add(root);
        long tot = 0; int lv = 0;
        while (!level.isEmpty()) {
            for (Node q : level) if (q.proxy) loadChunk2(b + "hierarchy.bin", q, net);
            long sum = 0; for (Node q : level) sum += q.points;
            if (lv > 0 && tot + sum > budget) break;
            chosen.addAll(level); tot += sum;
            step(pr, String.format(Locale.US, "Hierarchie: úroveň %d, %s bodů", lv, PointCloud.fmtCount(tot)), 0.05);
            List<Node> nx = new ArrayList<Node>(); for (Node q : level) nx.addAll(q.kids);
            level = nx; lv++;
            if (lv > 24) break;
        }
        pc.format = "Potree 2.0" + (brotli ? " BROTLI" : "") + " · " + lv + " úrovní";
        pc.fileCount = md.optLong("points", tot);
        int iRgb = -1, iInt = -1; for (int i = 0; i < na; i++) { if (an[i].equals("rgb") || an[i].equals("rgba")) iRgb = i; if (an[i].equals("intensity")) iInt = i; }
        pc.alloc((int) Math.min(tot + 16, Integer.MAX_VALUE / 4), iRgb >= 0, iInt >= 0);
        // stahování po souvislých rozsazích octree.bin
        List<Node> ord = new ArrayList<Node>(); for (Node q : chosen) if (q.size > 0 && q.points > 0) ord.add(q);
        Collections.sort(ord, new Comparator<Node>() { public int compare(Node x, Node y) { return x.off < y.off ? -1 : x.off > y.off ? 1 : 0; } });
        long dl = 0, dlTot = 0; for (Node q : ord) dlTot += q.size;
        int i0 = 0;
        while (i0 < ord.size()) {
            int i1 = i0; long s0 = ord.get(i0).off, e0 = s0 + ord.get(i0).size;
            while (i1 + 1 < ord.size() && ord.get(i1 + 1).off - e0 < (512 << 10) && ord.get(i1 + 1).off + ord.get(i1 + 1).size - s0 < (24 << 20)) { i1++; e0 = Math.max(e0, ord.get(i1).off + ord.get(i1).size); }
            byte[] chunk = net.get(b + "octree.bin", s0, e0 - 1);
            for (int k = i0; k <= i1; k++) {
                Node q = ord.get(k);
                byte[] nb = java.util.Arrays.copyOfRange(chunk, (int) (q.off - s0), (int) (q.off - s0 + q.size));
                int np = (int) q.points;
                if (brotli) {
                    byte[] d = PointCloud.readAll(new org.brotli.dec.BrotliInputStream(new ByteArrayInputStream(nb)));
                    decodeBrotli(pc, d, np, an, asz, aty, scale, offset, iRgb, iInt);
                } else decodeDefault(pc, nb, np, an, asz, aty, bpp, scale, offset, iRgb, iInt);
                dl += q.size;
            }
            step(pr, String.format(Locale.US, "Stahuji %.1f / %.1f MB · %s bodů", dl / 1048576.0, dlTot / 1048576.0, PointCloud.fmtCount(pc.n)), 0.1 + 0.9 * dl / Math.max(1, dlTot));
            i0 = i1 + 1;
        }
        if (pc.in != null) pc.normIntensity();
        pc.finish();
        return pc;
    }
    static double[] arr(JSONArray a) throws Exception { return new double[] { a.getDouble(0), a.getDouble(1), a.getDouble(2) }; }
    static void loadChunk2(String hurl, Node top, Net net) throws IOException {
        byte[] h = net.get(hurl, top.off, top.off + top.size - 1);
        int nn = h.length / 22; Node[] nodes = new Node[nn]; nodes[0] = top; int pos = 1;
        for (int i = 0; i < nn; i++) {
            Node cur = nodes[i]; if (cur == null) break;
            int type = h[i * 22] & 0xFF, mask = h[i * 22 + 1] & 0xFF;
            long np = PointCloud.i32(h, i * 22 + 2, true) & 0xFFFFFFFFL;
            long off = (PointCloud.i32(h, i * 22 + 6, true) & 0xFFFFFFFFL) | ((long) PointCloud.i32(h, i * 22 + 10, true) << 32);
            long sz = (PointCloud.i32(h, i * 22 + 14, true) & 0xFFFFFFFFL) | ((long) PointCloud.i32(h, i * 22 + 18, true) << 32);
            if (cur.proxy && i == 0) { cur.proxy = false; cur.off = off; cur.size = sz; cur.points = np; }
            else if (type == 2) { cur.proxy = true; cur.off = off; cur.size = sz; cur.points = np; }
            else { cur.off = off; cur.size = sz; cur.points = np; }
            if (cur.size == 0) cur.points = 0;
            cur.type = type;
            if (type == 2) continue;
            for (int ci = 0; ci < 8; ci++) {
                if ((mask & (1 << ci)) == 0) continue;
                Node ch = new Node(); ch.name = cur.name + ci; ch.level = cur.level + 1;
                ch.min = child(cur.min, cur.max, ci, false); ch.max = child(cur.min, cur.max, ci, true);
                cur.kids.add(ch); if (pos < nn) nodes[pos++] = ch;
            }
        }
    }
    static int dealign24(int x) {
        x = ((x & 0b001000001000001000001000) >> 2) | ((x & 0b000001000001000001000001));
        x = ((x & 0b000011000000000011000000) >> 4) | ((x & 0b000000000011000000000011));
        x = ((x & 0b000000001111000000000000) >> 8) | ((x & 0b000000000000000000001111));
        return x & 0xFF;
    }
    static int col8(int v) { return v > 255 ? v >> 8 : v; }
    static void decodeBrotli(PointCloud pc, byte[] d, int np, String[] an, int[] asz, String[] aty, double[] scale, double[] offset, int iRgb, int iInt) {
        int bo = 0; int base = pc.n;
        double[] xs = null; int[] cols = null; float[] ins = null;
        for (int a = 0; a < an.length; a++) {
            if (an[a].equals("position")) {
                xs = new double[np * 3];
                for (int j = 0; j < np; j++) {
                    int mc0 = PointCloud.i32(d, bo + 4, true), mc1 = PointCloud.i32(d, bo, true), mc2 = PointCloud.i32(d, bo + 12, true), mc3 = PointCloud.i32(d, bo + 8, true);
                    bo += 16;
                    int lo = mc3 & 0xFFFFFF, hi = (mc3 >>> 24) | (mc2 << 8);
                    long X = dealign24(lo) | (dealign24(hi) << 8), Y = dealign24(lo >>> 1) | (dealign24(hi >>> 1) << 8), Z = dealign24(lo >>> 2) | (dealign24(hi >>> 2) << 8);
                    if (mc1 != 0 || mc2 != 0) {
                        int lo2 = mc1 & 0xFFFFFF, hi2 = (mc1 >>> 24) | (mc0 << 8);
                        X |= ((long) dealign24(lo2) << 16) | ((long) dealign24(hi2) << 24);
                        Y |= ((long) dealign24(lo2 >>> 1) << 16) | ((long) dealign24(hi2 >>> 1) << 24);
                        Z |= ((long) dealign24(lo2 >>> 2) << 16) | ((long) dealign24(hi2 >>> 2) << 24);
                    }
                    xs[3 * j] = (int) X * scale[0] + offset[0]; xs[3 * j + 1] = (int) Y * scale[1] + offset[1]; xs[3 * j + 2] = (int) Z * scale[2] + offset[2];
                }
            } else if (a == iRgb) {
                cols = new int[np];
                for (int j = 0; j < np; j++) {
                    int mc0 = PointCloud.i32(d, bo + 4, true), mc1 = PointCloud.i32(d, bo, true); bo += 8;
                    int lo = mc1 & 0xFFFFFF, hi = (mc1 >>> 24) | (mc0 << 8);
                    int r = dealign24(lo) | (dealign24(hi) << 8), g = dealign24(lo >>> 1) | (dealign24(hi >>> 1) << 8), bl = dealign24(lo >>> 2) | (dealign24(hi >>> 2) << 8);
                    cols[j] = PointCloud.rgb(col8(r), col8(g), col8(bl));
                }
            } else if (a == iInt) {
                ins = new float[np];
                for (int j = 0; j < np; j++) { ins[j] = asz[a] == 1 ? (d[bo] & 0xFF) / 255f : PointCloud.u16(d, bo, true) / 65535f; bo += asz[a]; }
            } else bo += asz[a] * np;
        }
        if (xs == null) return;
        for (int j = 0; j < np; j++) pc.add(xs[3 * j], xs[3 * j + 1], xs[3 * j + 2], cols != null ? cols[j] : 0, ins != null ? ins[j] : 0);
    }
    static void decodeDefault(PointCloud pc, byte[] d, int np, String[] an, int[] asz, String[] aty, int bpp, double[] scale, double[] offset, int iRgb, int iInt) {
        int ap = -1, ac = -1, ai = -1, o = 0;
        for (int a = 0; a < an.length; a++) { if (an[a].equals("position")) ap = o; if (a == iRgb) ac = o; if (a == iInt) ai = o; o += asz[a]; }
        if (ap < 0) return;
        for (int j = 0; j < np && (j + 1) * bpp <= d.length; j++) {
            int q = j * bpp;
            double x = PointCloud.i32(d, q + ap, true) * scale[0] + offset[0], y = PointCloud.i32(d, q + ap + 4, true) * scale[1] + offset[1], z = PointCloud.i32(d, q + ap + 8, true) * scale[2] + offset[2];
            int cc = ac >= 0 ? PointCloud.rgb(col8(PointCloud.u16(d, q + ac, true)), col8(PointCloud.u16(d, q + ac + 2, true)), col8(PointCloud.u16(d, q + ac + 4, true))) : 0;
            float it = ai >= 0 ? (asz[iInt] == 1 ? (d[q + ai] & 0xFF) / 255f : PointCloud.u16(d, q + ai, true) / 65535f) : 0;
            pc.add(x, y, z, cc, it);
        }
    }

    // ================================================================= Potree 1.x
    static int attrSize(String a) {
        if (a.equals("POSITION_CARTESIAN") || a.equals("NORMAL_FLOATS") || a.equals("NORMAL") || a.equals("COLOR_FLOATS_1") || a.equals("COLOR_FLOATS_255")) return 12;
        if (a.equals("COLOR_PACKED") || a.equals("INDICES") || a.equals("SPACING")) return 4;
        if (a.equals("INTENSITY") || a.equals("NORMAL_SPHEREMAPPED") || a.equals("NORMAL_OCT16") || a.equals("SOURCE_ID")) return 2;
        if (a.equals("GPS_TIME")) return 8;
        return 1;                                                             // CLASSIFICATION, RETURN_NUMBER, NUMBER_OF_RETURNS
    }
    static PointCloud load1(String url, long budget, Net net, PointCloud.Progress pr, PointCloud pc) throws Exception {
        step(pr, "cloud.js", 0);
        JSONObject cj = new JSONObject(new String(net.get(url, 0, -1), "UTF-8"));
        String b = base(url);
        String ver = cj.optString("version", "1.7"); double vn = Double.parseDouble(ver.replaceAll("[^0-9.]", "").replaceFirst("^(\\d+\\.\\d+).*", "$1"));
        String od = cj.optString("octreeDir", "data");
        String dir = od.startsWith("http") ? od + "/" : b + od + "/";
        JSONObject bb = cj.getJSONObject("boundingBox");
        double[] mn = { bb.getDouble("lx"), bb.getDouble("ly"), bb.getDouble("lz") }, mx = { bb.getDouble("ux"), bb.getDouble("uy"), bb.getDouble("uz") };
        double scale = cj.optDouble("scale", 0.01);
        int step = cj.optInt("hierarchyStepSize", 5);
        boolean las = false; List<String> attrs = new ArrayList<String>();
        Object pa = cj.opt("pointAttributes");
        if (pa instanceof JSONArray) { JSONArray a = (JSONArray) pa; for (int i = 0; i < a.length(); i++) attrs.add(a.getString(i)); }
        else { String s = String.valueOf(pa); if (s.equals("LAZ")) throw new IOException("Potree s uzly LAZ zatím neumím"); las = true; }
        Node root = new Node(); root.name = "r"; root.min = mn; root.max = mx; root.hasKids = true;
        Map<String, Node> all = new HashMap<String, Node>(); all.put("r", root);
        JSONArray harr = cj.optJSONArray("hierarchy");
        if (harr != null) {                                                   // 1.4: celý strom v cloud.js
            for (int i = 0; i < harr.length(); i++) {
                JSONArray e = harr.getJSONArray(i); String nm = e.getString(0); long np = e.getLong(1);
                if (nm.equals("r")) { root.points = np; continue; }
                Node par = all.get(nm.substring(0, nm.length() - 1)); if (par == null) continue;
                Node ch = new Node(); ch.name = nm; ch.level = nm.length() - 1; ch.points = np; int ci = nm.charAt(nm.length() - 1) - '0';
                ch.min = child(par.min, par.max, ci, false); ch.max = child(par.min, par.max, ci, true); par.kids.add(ch); all.put(nm, ch);
            }
        } else loadHrc(dir, root, step, net);
        List<Node> chosen = new ArrayList<Node>(); List<Node> level = new ArrayList<Node>(); level.add(root);
        long tot = 0; int lv = 0;
        while (!level.isEmpty()) {
            if (harr == null && lv > 0 && lv % step == 0) for (Node q : level) if (q.hasKids && q.kids.isEmpty()) loadHrc(dir, q, step, net);
            long sum = 0; for (Node q : level) sum += q.points;
            if (lv > 0 && tot + sum > budget) break;
            chosen.addAll(level); tot += sum;
            step(pr, String.format(Locale.US, "Hierarchie: úroveň %d, %s bodů", lv, PointCloud.fmtCount(tot)), 0.05);
            List<Node> nx = new ArrayList<Node>(); for (Node q : level) nx.addAll(q.kids);
            level = nx; lv++;
            if (lv > 24) break;
        }
        pc.format = "Potree " + ver + " · " + lv + " úrovní"; pc.fileCount = tot;
        boolean col = las || attrs.contains("COLOR_PACKED"), inten = las || attrs.contains("INTENSITY");
        pc.alloc((int) Math.min(tot + 16, Integer.MAX_VALUE / 4), col, inten);
        int bpp = 0; for (String a : attrs) bpp += attrSize(a);
        int k = 0;
        for (Node q : chosen) {
            String path = vn >= 1.5 ? dir + hierPath(q.name, step) + "/" + q.name : dir + q.name;
            byte[] d;
            try { d = net.get(path + (las ? ".las" : ".bin"), 0, -1); } catch (IOException e) { if (q.level == 0) throw e; continue; }
            if (las) {
                File tmp = File.createTempFile("potree", ".las");
                try {
                    FileOutputStream fo = new FileOutputStream(tmp); fo.write(d); fo.close();
                    PointCloud t = PointCloud.read(tmp, Integer.MAX_VALUE, null); double[] w = new double[3];
                    for (int i = 0; i < t.n; i++) { t.world(i, 0, 0, 0, w); pc.add(w[0], w[1], w[2], t.c != null ? t.c[i] : 0, t.in != null ? t.in[i] : 0); }
                } finally { tmp.delete(); }
            } else {
                int np = d.length / Math.max(1, bpp);
                for (int j = 0; j < np; j++) {
                    int o = j * bpp; double x = 0, y = 0, z = 0; int cc = 0; float it = 0;
                    for (String a : attrs) {
                        if (a.equals("POSITION_CARTESIAN")) {
                            x = (PointCloud.i32(d, o, true) & 0xFFFFFFFFL) * scale + q.min[0];
                            y = (PointCloud.i32(d, o + 4, true) & 0xFFFFFFFFL) * scale + q.min[1];
                            z = (PointCloud.i32(d, o + 8, true) & 0xFFFFFFFFL) * scale + q.min[2];
                        } else if (a.equals("COLOR_PACKED")) cc = PointCloud.rgb(d[o] & 0xFF, d[o + 1] & 0xFF, d[o + 2] & 0xFF);
                        else if (a.equals("INTENSITY")) it = PointCloud.u16(d, o, true) / 65535f;
                        o += attrSize(a);
                    }
                    pc.add(x, y, z, cc, it);
                }
            }
            k++;
            step(pr, String.format(Locale.US, "Stahuji uzly %d / %d · %s bodů", k, chosen.size(), PointCloud.fmtCount(pc.n)), 0.1 + 0.9 * k / chosen.size());
        }
        if (pc.in != null) pc.normIntensity();
        pc.finish();
        return pc;
    }
    static String hierPath(String name, int step) {
        StringBuilder p = new StringBuilder("r/"); String ix = name.substring(1);
        int parts = ix.length() / step;
        for (int i = 0; i < parts; i++) p.append(ix, i * step, i * step + step).append('/');
        p.setLength(p.length() - 1);
        return p.toString();
    }
    static void loadHrc(String dir, Node top, int step, Net net) throws IOException {
        byte[] h;
        try { h = net.get(dir + hierPath(top.name, step) + "/" + top.name + ".hrc", 0, -1); } catch (IOException e) { if (top.level == 0) throw e; top.hasKids = false; return; }
        if (h.length < 5) return;
        top.points = PointCloud.i32(h, 1, true) & 0xFFFFFFFFL;
        List<Object[]> queue = new ArrayList<Object[]>(); queue.add(new Object[] { top, h[0] & 0xFF });
        int off = 5, qi = 0;
        while (qi < queue.size() && off + 5 <= h.length) {
            Node nd = (Node) queue.get(qi)[0]; int mask = (Integer) queue.get(qi)[1]; qi++;
            for (int ci = 0; ci < 8; ci++) {
                if ((mask & (1 << ci)) == 0) continue;
                if (off + 5 > h.length) break;
                Node ch = new Node(); ch.name = nd.name + ci; ch.level = nd.level + 1;
                int cm = h[off] & 0xFF; ch.points = PointCloud.i32(h, off + 1, true) & 0xFFFFFFFFL; off += 5;
                ch.hasKids = cm != 0; ch.min = child(nd.min, nd.max, ci, false); ch.max = child(nd.min, nd.max, ci, true);
                nd.kids.add(ch); queue.add(new Object[] { ch, cm });
            }
        }
    }

    /** Uloží stažené mračno (pro hostitelské testy i aplikaci). */
    static void save(PointCloud pc, File f) throws IOException { List<PointCloud> l = new ArrayList<PointCloud>(); l.add(pc); PointCloud.writePly(f, l, null); }
    static byte[] bytes(InputStream is) throws IOException { ByteArrayOutputStream bo = new ByteArrayOutputStream(); byte[] b = new byte[8192]; int r; while ((r = is.read(b)) > 0) bo.write(b, 0, r); return bo.toByteArray(); }
}
