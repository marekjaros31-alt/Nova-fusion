package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.URLDecoder;
import java.net.URLEncoder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;
import java.util.zip.ZipOutputStream;

/**
 * Synchronizace mezi telefony (čistá Java – testuje se na PC): modely domů, 3D modely, mračna, vrstvy stromů,
 * vložená místa a spawnpointy simulace a společná nastavení simulace.
 *
 * Na stejné Wi-Fi: každý telefon s otevřenou synchronizací poslouchá (TCP {@link #PORT}) a ohlašuje se (UDP
 * {@link #BEACON}); spojení chrání čtyřmístný kód druhého telefonu. Synchronizace je oboustranná: stáhne, co je
 * u druhého novější nebo chybí, a druhého požádá o totéž. Bez sítě: „Balík MAROS“ (.zip) se stejným obsahem.
 * Smazané věci se pamatují (záznam o smazání), aby se ze druhého telefonu nevrátily.
 */
public final class PhoneSync {
    public static final int PORT = 4277, BEACON = 4278;

    /** Úložiště nastavení (na telefonu SharedPreferences): hodnoty Boolean, Integer, Long, Float, String. */
    public interface Prefs { Object get(String k); void put(String k, Object v); }
    public interface Progress { void step(String what, double f); }

    /** Co se synchronizuje: {kořen, složka}. int = vnitřní paměť aplikace, ext = MAROS ve sdíleném úložišti. */
    static final String[][] SCOPE = { { "int", "props" }, { "ext", "MAROS/models" }, { "ext", "MAROS/layers" }, { "ext", "MAROS/clouds" }, { "ext", "MAROS/splat" } };
    /** Společná nastavení simulace (kalibrace a věci konkrétního telefonu se nesdílí). */
    static final String[] SETTINGS = { "sim.aerial", "sim.roads", "sim.bld", "sim.terrain", "sim.air", "sim.trees", "sim.view", "sim.hudFull", "sim.detail", "sim.heli3d" };

    final File intDir, extDir; final Prefs prefs;
    public final String name, code, id;
    public volatile String last = "";

    public PhoneSync(File intDir, File extDir, Prefs prefs, String name) {
        this.intDir = intDir; this.extDir = extDir; this.prefs = prefs; this.name = name;
        Object c = prefs.get("sync.code"), i = prefs.get("sync.id");
        if (c == null) { c = String.format(java.util.Locale.US, "%04d", new java.util.Random().nextInt(10000)); prefs.put("sync.code", c); }
        if (i == null) { i = Long.toHexString(new java.util.Random().nextLong()); prefs.put("sync.id", i); }
        code = (String) c; id = (String) i;
    }

    // ------------------------------------------------------------------------------------------------ obsah

    File base(String root) { return root.equals("int") ? intDir : extDir; }
    File fileOf(String id2) {
        int c = id2.indexOf(':'); if (c < 0) return null;
        String rel = id2.substring(c + 1);
        if (rel.contains("..") || rel.startsWith("/")) return null;
        boolean ok = false; String root = id2.substring(0, c);
        for (String[] s : SCOPE) if (s[0].equals(root) && (rel.equals(s[1]) || rel.startsWith(s[1] + "/"))) ok = true;
        return ok ? new File(base(root), rel) : null;
    }
    /** Seznam souborů {id → [čas změny, velikost]}. */
    Map<String, long[]> files() {
        Map<String, long[]> out = new LinkedHashMap<String, long[]>();
        for (String[] s : SCOPE) walk(new File(base(s[0]), s[1]), s[0] + ":" + s[1], out, 0);
        return out;
    }
    static void walk(File d, String id, Map<String, long[]> out, int depth) {
        File[] fs = d.listFiles(); if (fs == null || depth > 6) return;
        for (File f : fs) {
            String n = f.getName();
            if (n.startsWith(".") || n.endsWith(".part") || n.endsWith(".tmp")) continue;
            if (f.isDirectory()) walk(f, id + "/" + n, out, depth + 1);
            else out.put(id + "/" + n, new long[] { f.lastModified(), f.length() });
        }
    }

    /** Záznamy o smazání {klíč → čas}: f:id souboru, p:cesta vloženého místa, s:spawnpoint. */
    Map<String, Long> gone() {
        Map<String, Long> m = new HashMap<String, Long>();
        try {
            Object o = prefs.get("sync.gone"); if (o == null) return m;
            JSONArray a = new JSONArray((String) o);
            for (int i = 0; i < a.length(); i++) { JSONArray p = a.getJSONArray(i); m.put(p.getString(0), p.getLong(1)); }
        } catch (Exception e) { }
        return m;
    }
    void saveGone(Map<String, Long> m) {
        JSONArray a = new JSONArray();
        long old = System.currentTimeMillis() - 400L * 86400000L;               // po ~roce se zapomene
        for (Map.Entry<String, Long> e : m.entrySet()) if (e.getValue() > old) a.put(new JSONArray().put(e.getKey()).put((long) e.getValue()));
        prefs.put("sync.gone", a.toString());
    }
    /** Zapsat smazání (volá se při mazání v aplikaci). */
    public static void markGone(Prefs p, String key) {
        try {
            JSONArray a = p.get("sync.gone") == null ? new JSONArray() : new JSONArray((String) p.get("sync.gone"));
            a.put(new JSONArray().put(key).put(System.currentTimeMillis()));
            p.put("sync.gone", a.toString());
        } catch (Exception e) { }
    }

    String ext() { return extDir.getAbsolutePath(); }
    String outPaths(String json) { return json == null ? null : json.replace(ext().replace("/", "\\/"), "${EXT}").replace(ext(), "${EXT}"); }
    String inPaths(String json) { return json == null ? null : json.replace("${EXT}", ext()); }

    /** Popis obsahu tohoto telefonu (posílá se druhému). */
    public JSONObject manifest() throws Exception {
        JSONObject m = new JSONObject().put("name", name).put("id", id).put("v", 1);
        JSONArray it = new JSONArray();
        for (Map.Entry<String, long[]> e : files().entrySet()) it.put(new JSONArray().put(e.getKey()).put(e.getValue()[0]).put(e.getValue()[1]));
        m.put("items", it);
        Object pl = prefs.get("sim.clouds"), sp = prefs.get("sim.spawns"), g = prefs.get("sync.gone");
        m.put("places", outPaths(pl == null ? "[]" : (String) pl)).put("spawns", sp == null ? "[]" : (String) sp).put("gone", outPaths(g == null ? "[]" : (String) g));
        JSONObject set = new JSONObject();
        for (String k : SETTINGS) { Object v = prefs.get(k); if (v != null) set.put(k, v instanceof Float ? (Object) (double) (Float) v : v); }
        Object st = prefs.get("sync.setT");
        m.put("set", set).put("setT", st == null ? 0L : ((Number) st).longValue());
        return m;
    }

    /** Výsledek synchronizace. */
    public static final class Stats { public int got, del, skipped, places, spawns; public long bytes; public boolean settings; public String peer = "";
        public String text() { return String.format(java.util.Locale.US, "%s: %d souborů (%.1f MB)%s%s%s%s%s", peer, got, bytes / 1048576.0, del > 0 ? ", smazáno " + del : "", skipped > 0 ? ", velkých vynecháno " + skipped : "",
                places > 0 ? ", míst " + places : "", spawns > 0 ? ", spawnpointů " + spawns : "", settings ? ", nastavení" : ""); } }

    interface Source { InputStream open(String id) throws Exception; }

    /** Převzít od druhého: novější / chybějící soubory, smazání, místa, spawnpointy, nastavení. */
    Stats apply(JSONObject m, Source src, long maxBytes, Progress pr) throws Exception {
        Stats st = new Stats(); st.peer = m.optString("name", "?");
        Map<String, Long> gone = gone();
        Map<String, Long> pg = new HashMap<String, Long>();
        JSONArray ga = new JSONArray(inPaths(m.optString("gone", "[]")));
        for (int i = 0; i < ga.length(); i++) { JSONArray p = ga.getJSONArray(i); long t = p.getLong(1); String k = p.getString(0); pg.put(k, t); Long o = gone.get(k); if (o == null || o < t) gone.put(k, t); }
        Map<String, long[]> mine = files();
        // smazané u druhého: smazat i tady (když se tu soubor od té doby nezměnil)
        for (Map.Entry<String, Long> e : pg.entrySet()) {
            if (!e.getKey().startsWith("f:")) continue;
            String fid = e.getKey().substring(2); long[] me = mine.get(fid);
            if (me != null && me[0] < e.getValue()) { File f = fileOf(fid); if (f != null && f.delete()) { st.del++; mine.remove(fid); } }
        }
        JSONArray it = m.getJSONArray("items");
        List<Object[]> want = new ArrayList<Object[]>(); long total = 0;
        for (int i = 0; i < it.length(); i++) {
            JSONArray a = it.getJSONArray(i); String fid = a.getString(0); long t = a.getLong(1), sz = a.getLong(2);
            Long g = gone.get("f:" + fid); if (g != null && g >= t) continue;      // tady smazané
            long[] me = mine.get(fid);
            if (me != null && (me[0] + 2000 >= t || me[1] == sz && Math.abs(me[0] - t) < 5000)) continue;
            if (fileOf(fid) == null) continue;
            if (sz > maxBytes) { st.skipped++; continue; }
            want.add(new Object[] { fid, t, sz }); total += sz;
        }
        long done = 0; byte[] buf = new byte[65536];
        for (Object[] w : want) {
            String fid = (String) w[0]; long t = (Long) w[1];
            File f = fileOf(fid), part = new File(f.getPath() + ".part");
            f.getParentFile().mkdirs();
            if (pr != null) pr.step(f.getName(), total > 0 ? (double) done / total : 0);
            InputStream in = src.open(fid);
            OutputStream o = new BufferedOutputStream(new FileOutputStream(part), 65536);
            try { for (int r; (r = in.read(buf)) > 0; ) { o.write(buf, 0, r); done += r; st.bytes += r; } } finally { o.close(); in.close(); }
            if (f.exists() && !f.delete()) { part.delete(); continue; }
            if (!part.renameTo(f)) { part.delete(); continue; }
            f.setLastModified(t);
            st.got++;
        }
        // vložená místa a spawnpointy: sjednotit, smazané vynechat
        Object pl = prefs.get("sim.clouds"), sp = prefs.get("sim.spawns");
        String[] pm = mergeArr(pl == null ? "[]" : (String) pl, inPaths(m.optString("places", "[]")), "p:", gone, true);
        String[] sm = mergeArr(sp == null ? "[]" : (String) sp, m.optString("spawns", "[]"), "s:", gone, false);
        if (pm != null) { prefs.put("sim.clouds", pm[0]); st.places = Integer.parseInt(pm[1]); }
        if (sm != null) { prefs.put("sim.spawns", sm[0]); st.spawns = Integer.parseInt(sm[1]); }
        // nastavení: novější vyhrává
        Object myT = prefs.get("sync.setT"); long mt = myT == null ? 0 : ((Number) myT).longValue(), pt = m.optLong("setT", 0);
        if (pt > mt) {
            JSONObject set = m.optJSONObject("set");
            if (set != null) for (String k : SETTINGS) if (set.has(k)) {
                Object v = set.opt(k), cur = prefs.get(k);
                if (cur instanceof Float && v instanceof Number) v = (float) ((Number) v).doubleValue();
                else if (cur instanceof Long && v instanceof Number) v = ((Number) v).longValue();
                else if (v instanceof Number && !(v instanceof Integer) && (cur == null || cur instanceof Integer)) v = ((Number) v).intValue();
                prefs.put(k, v);
            }
            prefs.put("sync.setT", pt); st.settings = true;
        }
        saveGone(gone);
        last = st.text();
        return st;
    }

    static String key(JSONObject o, boolean place) {
        if (place) return o.optString("path");
        return o.optString("name") + "@" + Math.round(o.optDouble("lat", 0) * 1e5) + "," + Math.round(o.optDouble("lon", 0) * 1e5);
    }
    /** Sjednocení dvou seznamů (vlastní mají přednost), bez smazaných; null = beze změny. {json, počet nových}. */
    static String[] mergeArr(String mine, String theirs, String pfx, Map<String, Long> gone, boolean place) throws Exception {
        JSONArray a = new JSONArray(mine), b = new JSONArray(theirs), out = new JSONArray();
        java.util.HashSet<String> have = new java.util.HashSet<String>();
        int removed = 0, added = 0;
        for (int i = 0; i < a.length(); i++) { JSONObject o = a.getJSONObject(i); String k = key(o, place); if (gone.containsKey(pfx + k)) { removed++; continue; } have.add(k); out.put(o); }
        for (int i = 0; i < b.length(); i++) { JSONObject o = b.getJSONObject(i); String k = key(o, place); if (have.contains(k) || gone.containsKey(pfx + k)) continue; have.add(k); out.put(o); added++; }
        if (added == 0 && removed == 0) return null;
        return new String[] { out.toString(), String.valueOf(added) };
    }

    // ------------------------------------------------------------------------------------------------ síť

    ServerSocket server; volatile boolean running; DatagramSocket beaconSock;
    /** Spuštění poslouchání a ohlašování (synchronizace otevřená). */
    public void start() throws Exception { start(PORT, true); }
    public void start(int port, boolean beacon) throws Exception {
        running = true;
        server = new ServerSocket();
        server.setReuseAddress(true);
        server.bind(new InetSocketAddress(port));
        final int p2 = server.getLocalPort();
        Thread t = new Thread("sync-server") { public void run() {
            while (running) {
                try { final Socket s = server.accept(); new Thread("sync-conn") { public void run() { serve(s); } }.start(); }
                catch (Exception e) { if (!running) return; }
            }
        } };
        t.setDaemon(true); t.start();
        if (beacon) {
            Thread b = new Thread("sync-beacon") { public void run() {
                try {
                    beaconSock = new DatagramSocket(); beaconSock.setBroadcast(true);
                    byte[] msg = ("MAROSSYNC|" + id + "|" + p2 + "|" + name.replace('|', ' ')).getBytes("UTF-8");
                    while (running) {
                        beaconSock.send(new DatagramPacket(msg, msg.length, InetAddress.getByName("255.255.255.255"), BEACON));
                        Thread.sleep(1500);
                    }
                } catch (Exception e) { }
            } };
            b.setDaemon(true); b.start();
        }
    }
    public int port() { return server != null ? server.getLocalPort() : PORT; }
    public void stop() {
        running = false;
        try { if (server != null) server.close(); } catch (Exception e) { }
        try { if (beaconSock != null) beaconSock.close(); } catch (Exception e) { }
    }

    /** Nalezený telefon. */
    public static final class Peer { public String id, name, ip; public int port; public long seen; }
    /** Poslouchá ohlášení ostatních telefonů (volající vlákno, do ukončení / timeoutu). */
    public static final class Finder extends Thread {
        public final Map<String, Peer> peers = new LinkedHashMap<String, Peer>();
        final String self; volatile boolean on = true; DatagramSocket s;
        public Finder(String selfId) { super("sync-find"); self = selfId; setDaemon(true); }
        public void run() {
            try {
                s = new DatagramSocket(null); s.setReuseAddress(true); s.setBroadcast(true); s.bind(new InetSocketAddress(BEACON)); s.setSoTimeout(1000);
                byte[] buf = new byte[512];
                while (on) {
                    DatagramPacket p = new DatagramPacket(buf, buf.length);
                    try { s.receive(p); } catch (java.net.SocketTimeoutException e) { continue; }
                    String[] f = new String(p.getData(), 0, p.getLength(), "UTF-8").split("\\|", 4);
                    if (f.length < 4 || !f[0].equals("MAROSSYNC") || f[1].equals(self)) continue;
                    Peer q = new Peer(); q.id = f[1]; q.port = Integer.parseInt(f[2]); q.name = f[3]; q.ip = p.getAddress().getHostAddress(); q.seen = System.currentTimeMillis();
                    synchronized (peers) { peers.put(q.id, q); }
                }
            } catch (Exception e) { }
            finally { if (s != null) s.close(); }
        }
        public void finish() { on = false; if (s != null) s.close(); }
        public List<Peer> list() { List<Peer> l = new ArrayList<Peer>(); long now = System.currentTimeMillis(); synchronized (peers) { for (Peer p : peers.values()) if (now - p.seen < 8000) l.add(p); } return l; }
    }

    /** Volání po síti přijaté od druhého (když nás požádá, ať si od něj stáhneme). */
    public interface OnPulled { void pulled(Stats st, Exception err); }
    public volatile OnPulled onPulled;
    public volatile long maxBytesForPeer = Long.MAX_VALUE;

    void serve(Socket s) {
        try {
            s.setSoTimeout(30000);
            InputStream in = new BufferedInputStream(s.getInputStream());
            String line = readLine(in); if (line == null) return;
            for (String h; (h = readLine(in)) != null && h.length() > 0; ) { }
            String[] rq = line.split(" "); if (rq.length < 2) return;
            String path = rq[1], q = ""; int qi = path.indexOf('?'); if (qi >= 0) { q = path.substring(qi + 1); path = path.substring(0, qi); }
            Map<String, String> qp = new HashMap<String, String>();
            for (String kv : q.split("&")) { int e = kv.indexOf('='); if (e > 0) qp.put(kv.substring(0, e), URLDecoder.decode(kv.substring(e + 1), "UTF-8")); }
            OutputStream o = new BufferedOutputStream(s.getOutputStream(), 65536);
            if (!code.equals(qp.get("k"))) { head(o, 403, "text/plain", 0); o.flush(); return; }
            if (path.equals("/m")) { byte[] b = manifest().toString().getBytes("UTF-8"); head(o, 200, "application/json", b.length); o.write(b); }
            else if (path.equals("/f")) {
                File f = fileOf(qp.get("id"));
                if (f == null || !f.isFile()) { head(o, 404, "text/plain", 0); }
                else { head(o, 200, "application/octet-stream", f.length()); InputStream fi = new FileInputStream(f); byte[] buf = new byte[65536]; try { for (int r; (r = fi.read(buf)) > 0; ) o.write(buf, 0, r); } finally { fi.close(); } }
            } else if (path.equals("/pull")) {                                  // druhý chce, ať si od něj stáhneme
                final String ip = s.getInetAddress().getHostAddress(), k2 = qp.get("k2"); final int pp = Integer.parseInt(qp.get("port"));
                head(o, 200, "text/plain", 0);
                new Thread("sync-pull") { public void run() {
                    Stats st = null; Exception er = null;
                    try { st = pull(ip, pp, k2, maxBytesForPeer, null); } catch (Exception e) { er = e; }
                    OnPulled cb = onPulled; if (cb != null) cb.pulled(st, er);
                } }.start();
            } else head(o, 404, "text/plain", 0);
            o.flush();
        } catch (Exception e) { }
        finally { try { s.close(); } catch (Exception e) { } }
    }
    static void head(OutputStream o, int code, String type, long len) throws Exception {
        o.write(("HTTP/1.0 " + code + (code == 200 ? " OK" : " ERR") + "\r\nContent-Type: " + type + "\r\nContent-Length: " + len + "\r\nConnection: close\r\n\r\n").getBytes("UTF-8"));
    }
    static String readLine(InputStream in) throws Exception {
        StringBuilder sb = new StringBuilder(); int c;
        while ((c = in.read()) >= 0) { if (c == '\n') break; if (c != '\r') sb.append((char) c); if (sb.length() > 8192) return null; }
        return c < 0 && sb.length() == 0 ? null : sb.toString();
    }
    /** GET na druhý telefon → tělo odpovědi (proud). */
    static InputStream get(String ip, int port, String path, int[] status) throws Exception {
        final Socket s = new Socket(); s.connect(new InetSocketAddress(ip, port), 6000); s.setSoTimeout(60000);
        OutputStream o = s.getOutputStream(); o.write(("GET " + path + " HTTP/1.0\r\nHost: " + ip + "\r\n\r\n").getBytes("UTF-8")); o.flush();
        final InputStream in = new BufferedInputStream(s.getInputStream(), 65536);
        String st = readLine(in); status[0] = st != null && st.split(" ").length > 1 ? Integer.parseInt(st.split(" ")[1]) : 0;
        long len = -1;
        for (String h; (h = readLine(in)) != null && h.length() > 0; ) if (h.toLowerCase(java.util.Locale.ROOT).startsWith("content-length:")) len = Long.parseLong(h.substring(15).trim());
        final long L = len;
        return new InputStream() {
            long left = L;
            public int read() throws java.io.IOException { if (left == 0) return -1; int c = in.read(); if (c >= 0 && left > 0) left--; return c; }
            public int read(byte[] b, int off, int n) throws java.io.IOException { if (left == 0) return -1; int r = in.read(b, off, left > 0 ? (int) Math.min(n, left) : n); if (r > 0 && left > 0) left -= r; return r; }
            public void close() throws java.io.IOException { s.close(); }
        };
    }
    static byte[] readAll(InputStream in) throws Exception { java.io.ByteArrayOutputStream b = new java.io.ByteArrayOutputStream(); byte[] buf = new byte[16384]; try { for (int r; (r = in.read(buf)) > 0; ) b.write(buf, 0, r); } finally { in.close(); } return b.toByteArray(); }

    /** Stáhnout od druhého telefonu (jeho kód). */
    public Stats pull(final String ip, final int port, final String peerCode, long maxBytes, Progress pr) throws Exception {
        int[] stt = new int[1];
        byte[] mb = readAll(get(ip, port, "/m?k=" + URLEncoder.encode(peerCode, "UTF-8"), stt));
        if (stt[0] == 403) throw new Exception("špatný kód druhého telefonu");
        if (stt[0] != 200) throw new Exception("telefon neodpovídá (" + stt[0] + ")");
        JSONObject m = new JSONObject(new String(mb, "UTF-8"));
        return apply(m, new Source() { public InputStream open(String fid) throws Exception {
            int[] s2 = new int[1]; InputStream in = get(ip, port, "/f?k=" + URLEncoder.encode(peerCode, "UTF-8") + "&id=" + URLEncoder.encode(fid, "UTF-8"), s2);
            if (s2[0] != 200) { in.close(); throw new Exception("soubor " + fid + ": " + s2[0]); }
            return in;
        } }, maxBytes, pr);
    }
    /** Oboustranně: stáhnout od druhého a požádat ho, ať si stáhne od nás (náš kód mu pošleme). */
    public Stats sync(String ip, int port, String peerCode, long maxBytes, Progress pr) throws Exception {
        Stats st = pull(ip, port, peerCode, maxBytes, pr);
        int[] s2 = new int[1];
        readAll(get(ip, port, "/pull?k=" + URLEncoder.encode(peerCode, "UTF-8") + "&k2=" + URLEncoder.encode(code, "UTF-8") + "&port=" + port(), s2));
        if (s2[0] != 200) throw new Exception("druhý telefon odmítl stáhnout naše změny (" + s2[0] + ")");
        return st;
    }

    // ------------------------------------------------------------------------------------------------ balík

    /** Balík MAROS: manifest + soubory (bez souborů nad maxBytes). Vrací počet souborů. */
    public int exportZip(File out, long maxBytes, Progress pr) throws Exception {
        JSONObject m = manifest(); JSONArray it = m.getJSONArray("items"), keep = new JSONArray();
        for (int i = 0; i < it.length(); i++) if (it.getJSONArray(i).getLong(2) <= maxBytes) keep.put(it.getJSONArray(i));
        m.put("items", keep);
        File part = new File(out.getPath() + ".part"); out.getParentFile().mkdirs();
        ZipOutputStream z = new ZipOutputStream(new BufferedOutputStream(new FileOutputStream(part), 65536));
        byte[] buf = new byte[65536]; int n = 0;
        try {
            z.putNextEntry(new ZipEntry("manifest.json")); z.write(m.toString().getBytes("UTF-8")); z.closeEntry();
            for (int i = 0; i < keep.length(); i++) {
                String fid = keep.getJSONArray(i).getString(0); File f = fileOf(fid); if (f == null || !f.isFile()) continue;
                if (pr != null) pr.step(f.getName(), (double) i / Math.max(1, keep.length()));
                String nm = f.getName().toLowerCase(java.util.Locale.ROOT);
                ZipEntry e = new ZipEntry("files/" + fid.replace(':', '/'));
                if (nm.endsWith(".zip") || nm.endsWith(".glb") || nm.endsWith(".jpg") || nm.endsWith(".png") || nm.endsWith(".spz") || nm.endsWith(".laz")) e.setMethod(ZipEntry.DEFLATED);
                z.putNextEntry(e);
                InputStream in = new FileInputStream(f); try { for (int r; (r = in.read(buf)) > 0; ) z.write(buf, 0, r); } finally { in.close(); }
                z.closeEntry(); n++;
            }
        } finally { z.close(); }
        if (out.exists()) out.delete();
        if (!part.renameTo(out)) throw new Exception("nejde uložit " + out);
        return n;
    }
    /** Načíst balík (jako synchronizace od druhého telefonu). */
    public Stats importZip(File zip, Progress pr) throws Exception {
        ZipInputStream z = new ZipInputStream(new BufferedInputStream(new FileInputStream(zip), 65536));
        try {
            ZipEntry e = z.getNextEntry();
            if (e == null || !e.getName().equals("manifest.json")) throw new Exception("není to balík MAROS");
            final JSONObject m = new JSONObject(new String(readAllNoClose(z), "UTF-8"));
            final ZipInputStream zz = z;
            // soubory jdou v balíku popořadě: zdroj je vrací ze stejného proudu (apply je chce ve stejném pořadí jako manifest)
            return apply(m, new Source() { public InputStream open(String fid) throws Exception {
                String want = "files/" + fid.replace(':', '/');
                for (ZipEntry en; (en = zz.getNextEntry()) != null; ) if (en.getName().equals(want)) return new java.io.FilterInputStream(zz) { public void close() { } };
                throw new Exception("v balíku chybí " + fid);
            } }, Long.MAX_VALUE, pr);
        } finally { z.close(); }
    }
    static byte[] readAllNoClose(InputStream in) throws Exception { java.io.ByteArrayOutputStream b = new java.io.ByteArrayOutputStream(); byte[] buf = new byte[16384]; for (int r; (r = in.read(buf)) > 0; ) b.write(buf, 0, r); return b.toByteArray(); }
}
