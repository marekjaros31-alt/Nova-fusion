package cz.maros.phonemodule.operator;

import android.content.Context;
import android.os.Environment;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileWriter;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;

/**
 * Synchronizace GPS loggeru na pozadi (spousti ModuleService): najde base station se zapnutym loggerem (UDP 4220), po castech stahuje
 * nove body (op "log" od poradoveho cisla) a hned je pripisuje do MAROS/logs/<uzel>_<datum>.csv. Base drzi v RAM jen 1500 bodu -
 * trvaly zaznam je tady. Kazdych 10 s, s otevrenym panelem Logger kazde 2 s. Jediny zapisovac CSV (panel jen zobrazuje).
 */
public final class RadioLogSync {
    public static final class P { public long t, seq; public double lat, lon, alt, spd; public int src, sats; }
    public static final class Base {
        public String ip, node; public long next, total, lastRx; public boolean on; public final List<String> srcs = new ArrayList<String>();
        public final List<P> pts = new ArrayList<P>(); File csv; String csvDay = "";
        public synchronized List<P> snapshot() { return new ArrayList<P>(pts); }
        public File csvFile() { return csv; }
    }
    private static RadioLogSync inst;
    public static synchronized RadioLogSync get(Context c) { if (inst == null) inst = new RadioLogSync(c.getApplicationContext()); return inst; }

    private final Context ctx; private volatile boolean run; private volatile boolean fast; private DatagramSocket sock;
    public final LinkedHashMap<String, Base> bases = new LinkedHashMap<String, Base>();
    public volatile Runnable onChange;                       // UI (vola se z vlakna synchronizace)
    private RadioLogSync(Context c) { ctx = c; }

    public synchronized void start() {
        if (run) return;
        run = true;
        new Thread(new Runnable() { public void run() { loop(); } }, "radio-log").start();
    }
    public void stop() { run = false; }
    /** Panel Logger otevren: rychlejsi stahovani. */
    public void setFast(boolean f) { fast = f; }

    public synchronized Base first() { for (Base b : bases.values()) return b; return null; }
    public void clear(final String ip) {
        send(ip, "logClear", 0);
        synchronized (this) { Base b = bases.get(ip); if (b != null) synchronized (b) { b.pts.clear(); b.next = 0; } }
    }

    private void send(String ip, String op, long since) {
        try {
            JSONObject o = new JSONObject(); o.put("cmd", "radio").put("op", op).put("now", System.currentTimeMillis() / 1000L); if ("log".equals(op)) o.put("since", since);
            byte[] m = o.toString().getBytes("UTF-8"); DatagramSocket s = sock; if (s != null) s.send(new DatagramPacket(m, m.length, InetAddress.getByName(ip), RadioNet.PORT));
        } catch (Exception ignored) { }
    }

    private void loop() {
        long lastGet = 0, lastLog = 0;
        try {
            sock = new DatagramSocket(); sock.setBroadcast(true); sock.setSoTimeout(300);
            byte[] buf = new byte[4096];
            while (run) {
                long now = System.currentTimeMillis();
                if (now - lastGet > 30000 || (bases.isEmpty() && now - lastGet > 8000)) { lastGet = now; send("255.255.255.255", "get", 0); }
                if (now - lastLog > (fast ? 2000 : 10000)) { lastLog = now; List<Base> bl; synchronized (this) { bl = new ArrayList<Base>(bases.values()); } for (Base b : bl) if (b.on) send(b.ip, "log", b.next); }
                try {
                    DatagramPacket p = new DatagramPacket(buf, buf.length); sock.receive(p);
                    String ip = p.getAddress().getHostAddress(); JSONObject o = new JSONObject(new String(p.getData(), 0, p.getLength(), "UTF-8"));
                    handle(ip, o);
                } catch (java.net.SocketTimeoutException ignored) { } catch (org.json.JSONException ignored) { }
            }
        } catch (Exception ignored) { }
        finally { if (sock != null) sock.close(); sock = null; run = false; }
    }

    private void handle(String ip, JSONObject o) {
        String m = o.optString("maros");
        if ("radioNode".equals(m)) {
            JSONObject lg = o.optJSONObject("log"); boolean on = lg != null && lg.optBoolean("on");
            synchronized (this) {
                Base b = bases.get(ip);
                if (b == null && on) { b = new Base(); b.ip = ip; b.node = o.optString("node", ip); bases.put(ip, b); send(ip, "log", 0); }
                if (b != null) b.on = on;
            }
            return;
        }
        if (!"glog".equals(m)) return;
        Base b; synchronized (this) { b = bases.get(ip); if (b == null) { b = new Base(); b.ip = ip; b.node = o.optString("node", ip); bases.put(ip, b); } }
        int added = 0;
        synchronized (b) {
            b.lastRx = System.currentTimeMillis(); b.on = o.optBoolean("on"); b.total = o.optLong("total");
            JSONArray s = o.optJSONArray("srcs"); if (s != null) { b.srcs.clear(); for (int i = 0; i < s.length(); i++) b.srcs.add(s.optString(i)); }
            if (b.total < b.next) { b.next = 0; b.pts.clear(); }                 // restart base / vymazano
            JSONArray a = o.optJSONArray("pts"); long from0 = o.optLong("from");
            StringBuilder rows = new StringBuilder();
            if (a != null) for (int i = 0; i < a.length(); i++) {
                JSONArray q = a.optJSONArray(i); if (q == null) continue; long seq = from0 + i; if (seq < b.next) continue;
                P p = new P(); p.seq = seq; p.t = q.optLong(0); p.lat = q.optLong(1) * 1e-7; p.lon = q.optLong(2) * 1e-7; p.alt = q.optLong(3) / 100.0; p.spd = q.optInt(4) / 100.0; p.src = q.optInt(5); p.sats = q.optInt(6);
                b.pts.add(p); added++;
                rows.append(String.format(Locale.US, "%d,%s,%.7f,%.7f,%.2f,%.2f,%d\n", p.t, p.src < b.srcs.size() ? b.srcs.get(p.src) : "?", p.lat, p.lon, p.alt, p.spd, p.sats));
            }
            long nx = o.optLong("next", b.next); if (nx > b.next) b.next = nx;
            while (b.pts.size() > 20000) b.pts.remove(0);
            if (rows.length() > 0) append(b, rows.toString());
        }
        if (added > 0 && b.next < b.total) send(ip, "log", b.next);
        Runnable r = onChange; if (r != null) r.run();
    }

    private File dir() {
        File f = new File(Environment.getExternalStorageDirectory(), "MAROS/logs"); if (f.isDirectory() || f.mkdirs()) return f;
        File g = ctx.getExternalFilesDir("logs"); return g != null ? g : ctx.getFilesDir();
    }
    private void append(Base b, String rows) {
        try {
            String day = new SimpleDateFormat("yyyyMMdd", Locale.US).format(new Date());
            if (b.csv == null || !day.equals(b.csvDay)) { b.csvDay = day; b.csv = new File(dir(), (b.node != null ? b.node : "base") + "_" + day + ".csv"); }
            boolean head = !b.csv.exists();
            FileWriter w = new FileWriter(b.csv, true); if (head) w.write("cas_unix,zdroj,lat,lon,vyska_m,rychlost_ms,druzice\n"); w.write(rows); w.close();
        } catch (Exception e) { b.csv = null; }
    }

    /** Export GPX (stopa pro kazdy zdroj). Vraci soubor. */
    public File gpx(Base b) throws Exception {
        List<P> pts = b.snapshot(); List<String> srcs; synchronized (b) { srcs = new ArrayList<String>(b.srcs); }
        SimpleDateFormat iso = new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US); iso.setTimeZone(java.util.TimeZone.getTimeZone("UTC"));
        File f = new File(dir(), (b.node != null ? b.node : "base") + "_" + new SimpleDateFormat("yyyyMMdd_HHmm", Locale.US).format(new Date()) + ".gpx");
        FileWriter w = new FileWriter(f);
        w.write("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"MAROS Phone\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n");
        for (int s = 0; s < Math.max(1, srcs.size()); s++) {
            boolean any = false; for (P p : pts) if (p.src == s) { any = true; break; }
            if (!any) continue;
            w.write("<trk><name>" + (s < srcs.size() ? srcs.get(s).replace("&", "+").replace("<", "") : "?") + "</name><trkseg>\n");
            for (P p : pts) if (p.src == s) w.write(String.format(Locale.US, "<trkpt lat=\"%.7f\" lon=\"%.7f\"><ele>%.2f</ele>%s</trkpt>\n", p.lat, p.lon, p.alt, p.t > 1600000000L ? "<time>" + iso.format(new Date(p.t * 1000)) + "</time>" : ""));
            w.write("</trkseg></trk>\n");
        }
        w.write("</gpx>\n"); w.close();
        return f;
    }
}
