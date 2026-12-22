package cz.maros.phonemodule;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;

/**
 * Uzly GNSS na ESP32 (gnss_node.h): prijem telemetrie (UDP 4216, broadcast 1 s na prijimac) a rizeni A-GNSS.
 * Modul je predava operatorovi (/api/gnss/nodes) a posila jim prikazy (UDP 4217, unicast na IP uzlu):
 * cas + poloha (bez placene sluzby), AssistNow Autonomous, zapnuti GSV, studeny start s merenim TTFF, surovy prikaz.
 * Automatika (rezim "auto"): prijimac bez fixu dostane cas + polohu nejdriv po 2 s od objeveni a pak nejvys kazdych 60 s;
 * po restartu uzlu (klesne "up") hned znovu a u u-bloxu s Autonomous i jeho zapnuti.
 * Logika je ciste Java (testovano na PC), sit je jen run()/send().
 */
public final class GnssNodes implements Runnable {
    public static final int TLM_PORT = 4216, CMD_PORT = 4217, EPH_PORT = 4218;
    static final long EPH_EVERY_MS = 600000;   // drahy stejnemu prijimaci nejvys 1x za 10 min (bez fixu)
    static final int EPH_MAX = 16;             // druzic v jednom paketu (76 B kazda, vejde se do fronty uzlu)
    static final long FRESH_MS = 5000, AID_EVERY_MS = 60000, AID_FIRST_MS = 2000;

    /** Zdroj polohy pro asistenci: {lat, lon, alt, acc} nebo null. */
    public interface Pos { double[] module(); double[] operator(); }

    static final class Rx {
        String key, node, dev, chip = "", ip = "";
        JSONObject last;
        long at, seen, lastAid = -1, prevUp = -1, boots;
        int aidN;
        boolean autoDone;
        double fLat = Double.NaN, fLon, fAlt;          // posledni vlastni fix prijimace
        String act = "", actRes = "";
        long actAt;
        long ephAt = -1; int ephN; String ephSrc = "";
    }

    /** Odchozi paket (pro testy a odeslani). */
    public static final class Out {
        public final String ip, what; public final byte[] data;
        Out(String ip, byte[] data, String what) { this.ip = ip; this.data = data; this.what = what; }
    }

    private final LinkedHashMap<String, Rx> rx = new LinkedHashMap<String, Rx>();
    private final Pos pos;
    private final File cfgFile;
    // nastaveni (persistentni)
    volatile String mode = "auto";          // off | auto
    volatile String posSrc = "auto";        // auto | module | operator | manual
    volatile boolean autonomous = true;     // AssistNow Autonomous u u-bloxu, ktere ho maji
    volatile double manLat = Double.NaN, manLon = Double.NaN, manAlt = 0;
    volatile String ephMode = "auto";       // auto | base | ntrip | off – odkud brat drahy (efemeridy) GPS pro u-bloxy
    public final GnssEph eph;
    private volatile boolean running;
    private DatagramSocket sock;
    private long packets, badPackets, sent;

    public GnssNodes(Pos pos, File cfgFile) {
        this.pos = pos; this.cfgFile = cfgFile;
        eph = new GnssEph(cfgFile != null ? new File(cfgFile.getParentFile(), "eph.json") : null);
        load();
    }

    /** Drahy pro prijimac podle nastaveni (u-blox: UBX-MGA-GPS-EPH); null = nic. */
    List<GnssEph.Gps> ephFor(Rx r, long utcMs) {
        if ("off".equals(ephMode) || !GnssAid.ublox(r.chip)) return null;
        List<GnssEph.Gps> l = eph.validGps(utcMs, "auto".equals(ephMode) ? null : ephMode);
        return l.isEmpty() ? null : l;
    }

    private Out ephOut(Rx r, List<GnssEph.Gps> l, long now, String who) {
        java.util.Map<String, Integer> by = new java.util.LinkedHashMap<String, Integer>();
        for (int i = 0; i < l.size() && i < EPH_MAX; i++) { String k = l.get(i).src; by.put(k, by.containsKey(k) ? by.get(k) + 1 : 1); }
        StringBuilder sb = new StringBuilder();
        for (java.util.Map.Entry<String, Integer> e : by.entrySet()) sb.append(sb.length() > 0 ? ", " : "").append(GnssEph.srcLabel(e.getKey()));
        r.ephAt = now; r.ephN = Math.min(EPH_MAX, l.size()); r.ephSrc = sb.toString();
        note(r, who + ": dráhy " + r.ephN + " GPS (" + r.ephSrc + ")", now);
        return new Out(r.ip, GnssAid.packet(GnssAid.OP_AID, r.dev, GnssEph.ubxEphAll(l, EPH_MAX)), "eph");
    }

    /** Kandidati polohy pro asistenci a ktery se pouzije (pro prehled v aplikaci). */
    JSONArray posCandidates(Rx r) {
        JSONArray a = new JSONArray();
        String[] src = new String[1];
        aidPos(r, src);
        double[] m = pos != null ? pos.module() : null, op = pos != null ? pos.operator() : null;
        double[] man = Double.isNaN(manLat) ? null : new double[] { manLat, manLon, manAlt, 1000 };
        Object[][] c = { { "modul", m }, { "operátor", op }, { "ručně", man }, { "poslední fix", Double.isNaN(r.fLat) ? null : new double[] { r.fLat, r.fLon, r.fAlt, 3000 } } };
        try {
            for (Object[] q : c) {
                JSONObject e = new JSONObject();
                double[] v = (double[]) q[1];
                e.put("name", q[0]); e.put("ok", v != null); if (v != null) e.put("acc", Math.round(v[3]));
                e.put("used", q[0].equals(src[0]));
                a.put(e);
            }
        } catch (Exception ignored) { }
        return a;
    }

    // ------------------------------------------------------------ telemetrie

    private final java.util.Map<String, JSONObject> nav = new java.util.LinkedHashMap<String, JSONObject>();
    private long navPackets;

    /** Posledni paket "nav" (strop, sektory lidaru, MTF-01P) kazdeho uzlu; "age" = ms od prijeti. */
    public synchronized JSONArray navJson(long now) {
        JSONArray a = new JSONArray();
        for (JSONObject o : nav.values()) {
            try { JSONObject c = new JSONObject(o.toString()); c.put("age", now - o.optLong("rxAt", now)); a.put(c); } catch (Exception ignored) { }
        }
        return a;
    }

    /** Zpracuj JSON uzlu (z UDP 4216). */
    public synchronized boolean ingest(String s, String ip, long now) {
        JSONObject o;
        try { o = new JSONObject(s); } catch (Exception e) { badPackets++; return false; }
        if ("nav".equals(o.optString("maros", ""))) {                    // rychle navigacni senzory dronu (strop, lidar, MTF) 10x za s
            String node = o.optString("node", "?");
            try { o.put("ip", ip != null ? ip : ""); o.put("rxAt", now); } catch (Exception ignored) { }
            nav.put(node, o); navPackets++;
            NavSink ns = navSink; if (ns != null) try { ns.nav(node, o, now); } catch (RuntimeException ignored) { }
            return true;
        }
        if (!"gnss".equals(o.optString("maros", ""))) { badPackets++; return false; }
        String node = o.optString("node", "?"), dev = o.optString("dev", "?"), key = node + "/" + dev;
        Rx r = rx.get(key);
        if (r == null) { r = new Rx(); r.key = key; r.node = node; r.dev = dev; r.seen = now; rx.put(key, r); }
        long up = o.optLong("up", 0);
        if (r.prevUp >= 0 && up + 5 < r.prevUp) { r.boots++; r.lastAid = -1; r.ephAt = -1; r.autoDone = false; r.seen = now; }   // uzel se restartoval
        r.prevUp = up;
        r.chip = o.optString("chip", r.chip);
        if (ip != null) r.ip = ip;
        r.last = o; r.at = now;
        if (o.optBoolean("fix") && o.has("lat")) { r.fLat = o.optDouble("lat"); r.fLon = o.optDouble("lon"); r.fAlt = o.optDouble("alt", 0); }
        packets++;
        return true;
    }

    /** Kazdy rychly paket navigacnich senzoru (strop, lidar, MTF-01P optický tok) – 3D sken z optickeho toku. */
    public interface NavSink { void nav(String node, JSONObject o, long now); }
    public volatile NavSink navSink;

    /** Nejlepsi cerstvy fix ze vsech uzlu (RTK pred obycejnym): {lat, lon, alt, presnost [m]} nebo null. */
    public synchronized double[] bestFix(long now) {
        double[] best = null; int bq = -1;
        for (Rx r : rx.values()) {
            if (r.last == null || now - r.at > 2000 || !r.last.optBoolean("fix") || !r.last.has("lat")) continue;
            int q = r.last.optInt("q", r.last.optInt("fixType", 1));
            double acc = r.last.optDouble("hacc", r.last.optDouble("acc", q >= 4 ? 0.05 : q == 5 ? 0.5 : 3));
            if (q > bq) { bq = q; best = new double[] { r.last.optDouble("lat"), r.last.optDouble("lon"), r.last.optDouble("alt", 0), acc }; }
        }
        return best;
    }

    /** Poloha pro asistenci a jeji puvod. */
    double[] aidPos(Rx r, String[] src) {
        double[] m = pos != null ? pos.module() : null, op = pos != null ? pos.operator() : null;
        double[] man = Double.isNaN(manLat) ? null : new double[] { manLat, manLon, manAlt, 1000 };
        double[] own = Double.isNaN(r.fLat) ? null : new double[] { r.fLat, r.fLon, r.fAlt, 3000 };   // posledni vlastni fix (mohl odjet)
        String p = posSrc;
        double[][] order;
        String[] names;
        if ("module".equals(p)) { order = new double[][] { m }; names = new String[] { "modul" }; }
        else if ("operator".equals(p)) { order = new double[][] { op }; names = new String[] { "operátor" }; }
        else if ("manual".equals(p)) { order = new double[][] { man }; names = new String[] { "ručně" }; }
        else { order = new double[][] { m != null && m[3] < 200 ? m : null, op, m, man, own }; names = new String[] { "modul", "operátor", "modul", "ručně", "poslední fix" }; }
        for (int i = 0; i < order.length; i++) if (order[i] != null) { if (src != null) src[0] = names[i]; return order[i]; }
        if (src != null) src[0] = "jen čas";
        return null;
    }

    /** Automatika: co poslat ted. */
    public synchronized List<Out> autoTick(long now, long utcMs) {
        List<Out> out = new ArrayList<Out>();
        if (!"auto".equals(mode)) return out;
        for (Rx r : rx.values()) {
            if (r.last == null || now - r.at > FRESH_MS || r.ip.length() == 0) continue;
            boolean ub = GnssAid.ublox(r.chip), qc = GnssAid.quectel(r.chip);
            if (!ub && !qc) continue;
            if (ub && autonomous && GnssAid.hasAutonomous(r.chip) && !r.autoDone) {
                out.add(new Out(r.ip, GnssAid.packet(GnssAid.OP_WRITE, r.dev, GnssAid.ubxAutonomous(r.chip, true)), "autonomous"));
                r.autoDone = true; note(r, "auto: AssistNow Autonomous", now);
            }
            if (r.last.optBoolean("fix")) continue;
            if (now - r.seen < AID_FIRST_MS) continue;
            if (r.lastAid >= 0 && now - r.lastAid < AID_EVERY_MS) continue;
            out.add(aid(r, now, utcMs, "auto"));
            List<GnssEph.Gps> el = r.ephAt < 0 || now - r.ephAt > EPH_EVERY_MS ? ephFor(r, utcMs) : null;
            if (el != null) out.add(ephOut(r, el, now, "auto"));             // po case a poloze (u-blox je potrebuje v tomto poradi)
        }
        sent += out.size();
        return out;
    }

    private Out aid(Rx r, long now, long utcMs, String who) {
        String[] src = new String[1];
        double[] p = aidPos(r, src);
        byte[] d = p != null ? GnssAid.timePos(r.chip, utcMs, p[0], p[1], p[2], p[3]) : GnssAid.timePos(r.chip, utcMs, Double.NaN, Double.NaN, 0, 0);
        r.lastAid = now; r.aidN++;
        note(r, who + ": čas + poloha (" + src[0] + (p != null ? String.format(java.util.Locale.US, ", ±%.0f m", p[3]) : "") + ")", now);
        return new Out(r.ip, GnssAid.packet(GnssAid.OP_AID, r.dev, d), "aid");
    }

    private static void note(Rx r, String s, long now) { r.act = s; r.actAt = now; }

    /** Rucni prikaz: op = aid | autonomous | autonomous_off | gsv | hot | warm | cold | raw. */
    public synchronized Out command(String node, String dev, String op, String arg, long now, long utcMs) {
        Rx r = rx.get(node + "/" + dev);
        if (r == null || r.ip.length() == 0) return null;
        if ("aid".equals(op)) return aid(r, now, utcMs, "ručně");
        if ("eph".equals(op)) {
            List<GnssEph.Gps> el = ephFor(r, utcMs);
            if (el == null) return null;
            sent++;
            return ephOut(r, el, now, "ručně");
        }
        byte[] d; int code = GnssAid.OP_WRITE; String what;
        if ("autonomous".equals(op) || "autonomous_off".equals(op)) {
            if (!GnssAid.ublox(r.chip)) return null;
            boolean on = "autonomous".equals(op);
            d = GnssAid.ubxAutonomous(r.chip, on); what = "AssistNow Autonomous " + (on ? "zap" : "vyp");
        } else if ("gsv".equals(op)) { d = GnssAid.satsOn(r.chip); what = "zapnout GSV/GSA"; }
        else if ("hot".equals(op) || "warm".equals(op) || "cold".equals(op)) {
            int k = "cold".equals(op) ? 2 : "warm".equals(op) ? 1 : 0;
            d = GnssAid.start(r.chip, k); code = GnssAid.OP_TTFF; what = op + " start + TTFF";
            r.lastAid = now;                     // automatika at hned nepomaha – merime cisty start; asistuje az za 60 s
        } else if ("coldaid".equals(op)) {      // studeny start a hned asistence: TTFF s A-GNSS
            byte[] st = GnssAid.start(r.chip, 2);
            String[] src = new String[1];
            double[] p = aidPos(r, src);
            byte[] a = p != null ? GnssAid.timePos(r.chip, utcMs, p[0], p[1], p[2], p[3]) : GnssAid.timePos(r.chip, utcMs, Double.NaN, Double.NaN, 0, 0);
            // asistenci posle uzel az po startu: prijimac po CFG-RST/PAIR006 chvili neposloucha – posilame dve zpravy, druhou o 1,5 s pozdeji (viz delayed)
            delayed = new Out(r.ip, GnssAid.packet(GnssAid.OP_AID, r.dev, a), "aid");
            delayedAt = now + 1500;
            d = st; code = GnssAid.OP_TTFF; what = "studený start + A-GNSS (" + src[0] + ")";
            r.lastAid = now; r.aidN++;
        } else if ("cfg".equals(op)) {          // panel Lidary a ToF: "klic=hodnota" (lidar_yaw, ceil_warn, lds_motor ...)
            if (arg == null || !arg.matches("[a-z0-9_]{1,19}=-?[0-9]+(\\.[0-9]+)?")) return null;
            note(r, "nastavení " + arg, now);
            return new Out(r.ip, GnssAid.packet(GnssAid.OP_CFG, r.dev, GnssAid.ascii(arg)), "cfg");
        } else if ("imu".equals(op)) {          // panel IMU: 1 nulovani akcelerometru, 2 start / 3 konec kalibrace kompasu
            int c;
            try { c = Integer.parseInt(arg == null ? "" : arg.trim()); } catch (NumberFormatException x) { return null; }
            if (c < 1 || c > 12) return null;
            note(r, "IMU příkaz " + c, now);
            return new Out(r.ip, GnssAid.packet(GnssAid.OP_IMU, r.dev, new byte[] { (byte) c }), "imu");
        } else if ("raw".equals(op)) {
            if (arg == null || arg.trim().length() == 0) return null;
            d = GnssAid.raw(arg); what = "příkaz " + (arg.length() > 30 ? arg.substring(0, 30) + "…" : arg);
        } else return null;
        note(r, "ručně: " + what, now);
        sent++;
        return new Out(r.ip, GnssAid.packet(code, r.dev, d), op);
    }

    private Out delayed;
    private long delayedAt;

    /** Odlozeny paket (asistence po studenem startu), kdyz uz je cas. */
    public synchronized Out takeDelayed(long now) {
        if (delayed == null || now < delayedAt) return null;
        Out o = delayed; delayed = null; sent++;
        return o;
    }

    // ------------------------------------------------------------ JSON pro operatora

    public synchronized JSONObject json(long now) {
        JSONObject o = new JSONObject();
        try {
            o.put("settings", settingsJson());
            o.put("packets", packets); o.put("bad", badPackets); o.put("sent", sent);
            JSONArray a = new JSONArray();
            for (Rx r : rx.values()) {
                if (now - r.at > 300000) continue;
                JSONObject e = new JSONObject();
                e.put("node", r.node); e.put("dev", r.dev); e.put("chip", r.chip); e.put("ip", r.ip);
                e.put("age", now - r.at); e.put("fresh", now - r.at <= FRESH_MS);
                e.put("services", GnssAid.services(r.chip)); e.put("free", GnssAid.freeAid(r.chip));
                e.put("canAuto", GnssAid.ublox(r.chip) && GnssAid.hasAutonomous(r.chip));
                e.put("aidN", r.aidN); e.put("boots", r.boots);
                e.put("lastAidAgo", r.lastAid < 0 ? -1 : now - r.lastAid);
                e.put("act", r.act); e.put("actAgo", r.actAt == 0 ? -1 : now - r.actAt);
                String[] src = new String[1]; aidPos(r, src); e.put("posSrc", src[0]);
                e.put("posCand", posCandidates(r));
                boolean ub = GnssAid.ublox(r.chip);
                e.put("canEph", ub);
                List<GnssEph.Gps> el = ub ? ephFor(r, System.currentTimeMillis()) : null;
                e.put("ephAvail", el == null ? 0 : Math.min(EPH_MAX, el.size()));
                e.put("ephN", r.ephN); e.put("ephSrc", r.ephSrc); e.put("ephAgo", r.ephAt < 0 ? -1 : now - r.ephAt);
                if (r.last != null) e.put("tlm", r.last);
                a.put(e);
            }
            o.put("rx", a);
            JSONObject ej = eph.json(System.currentTimeMillis());
            ej.put("mode", ephMode);
            o.put("eph", ej);
        } catch (Exception ignored) { }
        return o;
    }

    public JSONObject settingsJson() {
        JSONObject s = new JSONObject();
        try {
            s.put("mode", mode); s.put("pos", posSrc); s.put("autonomous", autonomous); s.put("eph", ephMode);
            if (!Double.isNaN(manLat)) { s.put("lat", manLat); s.put("lon", manLon); s.put("alt", manAlt); }
        } catch (Exception ignored) { }
        return s;
    }

    public synchronized void settings(JSONObject s) {
        if (s.has("mode")) mode = "off".equals(s.optString("mode")) ? "off" : "auto";
        if (s.has("pos")) { String p = s.optString("pos"); posSrc = p.equals("module") || p.equals("operator") || p.equals("manual") ? p : "auto"; }
        if (s.has("autonomous")) { autonomous = s.optBoolean("autonomous"); if (autonomous) for (Rx r : rx.values()) r.autoDone = false; }
        if (s.has("eph")) { ephMode = ephModeOf(s.optString("eph")); for (Rx r : rx.values()) r.ephAt = -1; }
        if (s.has("lat") && s.has("lon")) { manLat = s.optDouble("lat"); manLon = s.optDouble("lon"); manAlt = s.optDouble("alt", 0); }
        save();
    }

    private void load() {
        if (cfgFile == null || !cfgFile.exists()) return;
        try {
            FileInputStream in = new FileInputStream(cfgFile);
            byte[] b = new byte[(int) Math.min(4096, cfgFile.length())];
            int n = in.read(b); in.close();
            if (n > 0) { JSONObject s = new JSONObject(new String(b, 0, n, "UTF-8")); settingsNoSave(s); }
        } catch (Exception ignored) { }
    }

    private void settingsNoSave(JSONObject s) {
        mode = "off".equals(s.optString("mode", "auto")) ? "off" : "auto";
        String p = s.optString("pos", "auto"); posSrc = p.equals("module") || p.equals("operator") || p.equals("manual") ? p : "auto";
        autonomous = s.optBoolean("autonomous", true);
        ephMode = ephModeOf(s.optString("eph", "auto"));
        if (s.has("lat")) { manLat = s.optDouble("lat"); manLon = s.optDouble("lon"); manAlt = s.optDouble("alt", 0); }
    }

    static String ephModeOf(String v) { return "base".equals(v) || "ntrip".equals(v) || "off".equals(v) ? v : "auto"; }

    private void save() {
        if (cfgFile == null) return;
        try { FileOutputStream o = new FileOutputStream(cfgFile); o.write(settingsJson().toString().getBytes("UTF-8")); o.close(); } catch (Exception ignored) { }
    }

    // ------------------------------------------------------------ sit

    public synchronized void start() {
        if (running) return;
        running = true;
        Thread t = new Thread(this, "gnss-nodes");
        t.setDaemon(true);
        t.start();
        Thread te = new Thread(new Runnable() { public void run() { ephLoop(); } }, "gnss-eph");
        te.setDaemon(true);
        te.start();
    }

    /** Efemeridy ze zakladny (UDP 4218, MEP1). */
    private void ephLoop() {
        byte[] buf = new byte[2048];
        while (running) {
            DatagramSocket s = null;
            try {
                s = new DatagramSocket(null);
                s.setReuseAddress(true); s.setBroadcast(true); s.setSoTimeout(1000);
                s.bind(new InetSocketAddress(EPH_PORT));
                while (running) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length);
                        s.receive(p);
                        eph.ingestMep(p.getData(), p.getLength(), System.currentTimeMillis());
                    } catch (java.net.SocketTimeoutException ignored) { } catch (RuntimeException bad) { badPackets++; }   // vadny paket zahodit, socket drzet (jinak novy bind na stejnem portu uz nic nedostane)
                }
            } catch (Exception e) {
                try { Thread.sleep(3000); } catch (InterruptedException ignored) { }
            } finally { if (s != null) s.close(); }
        }
    }

    public void stop() { running = false; DatagramSocket s = sock; if (s != null) s.close(); }

    public void send(Out o) {
        if (o == null) return;
        try {
            DatagramSocket s = new DatagramSocket();
            s.send(new DatagramPacket(o.data, o.data.length, InetAddress.getByName(o.ip), CMD_PORT));
            s.close();
        } catch (Exception ignored) { }
    }

    private static long mono() { return System.nanoTime() / 1000000L; }

    public long now() { return mono(); }

    public void run() {
        byte[] buf = new byte[2048];
        long lastTick = 0;
        while (running) {
            try {
                DatagramSocket s = new DatagramSocket(null);
                s.setReuseAddress(true);
                s.setBroadcast(true);
                s.setSoTimeout(250);
                s.bind(new InetSocketAddress(TLM_PORT));
                sock = s;
                while (running) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length);
                        s.receive(p);
                        ingest(new String(p.getData(), 0, p.getLength(), "UTF-8"), p.getAddress().getHostAddress(), mono());
                    } catch (java.net.SocketTimeoutException ignored) { } catch (RuntimeException bad) { badPackets++; }   // vadny paket zahodit, socket drzet (jinak novy bind na stejnem portu uz nic nedostane)
                    long t = mono();
                    send(takeDelayed(t));
                    if (t - lastTick >= 1000) { lastTick = t; for (Out o : autoTick(t, System.currentTimeMillis())) send(o); }
                }
                s.close();
            } catch (Exception e) {
                if (!running) break;
                try { Thread.sleep(2000); } catch (InterruptedException ignored) { }
            }
        }
    }
}
