package cz.maros.phonemodule.operator;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.URI;
import java.security.SecureRandom;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Verejna doprava IDS JMK v mape a simulaci.
 * Zive polohy: verejny proud KORDIS JMK z otevrenych dat Brna (data.brno.cz, licence CC BY, zdroj KORDIS JMK), WebSocket
 * ArcGIS StreamServer; kazdy vuz asi po 10–30 s. Mezi zpravami se poloha dopocitava z rychlosti (z poslednich dvou poloh)
 * a po nove zprave se k ni plynule dojede (2 s).
 * Simulovane vozy: tramvaje po tramvajovych kolejich, vlaky po zeleznici, autobusy po silnicich z OSM v okoli, prednostne
 * tam, kde trat krizi planovanou trasu; jezdi tam a zpet se zastavkami.
 * Kriteni trasy: vuz, jehoz predpovezena cesta na 60 s projde do 15 m od trasy.
 * Logika je ciste Java (testy na PC), sit je jen vlakno run().
 */
public class Transit implements Runnable {
    public static final int TRAM = 0, TROLLEY = 1, BUS = 2, REGBUS = 4, TRAIN = 5;
    public static final String[] STREAMS = {
            "wss://gis.brno.cz/geoevent/ws/services/Kordis_stream/StreamServer/subscribe",
            "wss://gis.brno.cz/ags4/rest/services/stream_kordis_26/StreamServer/subscribe",
            "wss://gis.brno.cz/ags4/rest/services/ODAE_public_transit_stream_service/StreamServer/subscribe" };
    static final String FIELDS = "ID,VType,LineName,Lat,Lng,Bearing,LF,Delay,LastStopID,FinalStopID,IsInactive";
    static final long STALE_MS = 180000, BLEND_MS = 2000;

    public static String typeName(int t) {
        switch (t) { case TRAM: return "tramvaj"; case TROLLEY: return "trolejbus"; case BUS: return "autobus MHD"; case REGBUS: return "regionální autobus"; case TRAIN: return "vlak"; default: return "vůz"; }
    }

    public static int typeColor(int t) {
        switch (t) { case TRAM: return 0xFFD32F2F; case TROLLEY: return 0xFF2E7D32; case BUS: return 0xFF1565C0; case REGBUS: return 0xFFEF6C00; case TRAIN: return 0xFF6A1B9A; default: return 0xFF546E7A; }
    }

    /** Delka vozu [m] pro 3D a varovani. */
    public static double length(int t) { return t == TRAM ? 31 : t == TRAIN ? 52 : t == TROLLEY ? 18 : 12; }

    public static final class Veh {
        public String id = "", line = "", lastStop = "", finalStop = "";
        public int type = BUS;
        public boolean lowFloor, synth;
        public double lat, lon, bearing = Double.NaN, delayMin = Double.NaN;
        public double ve, vn;                       // odhad rychlosti [m/s]
        public long t;                              // cas posledni polohy
        double pLat = Double.NaN, pLon;             // zobrazena poloha v case prijeti nove (pro plynuly prechod)
        long blendAt;
        // simulovany vuz
        double[] pe, pn, cum;                       // cesta v m od stredu simulace
        double s, dir = 1, speed, wait, nextStop;
        public boolean crossing;                    // predpoved krizi trasu
        public double crossInS = Double.NaN, crossDistM = Double.NaN;

        /** {lat, lon, kurz} v case now. */
        public double[] pos(long now) { return pos(now, false); }

        /** raw = bez plynuleho prechodu (pro vypocty). */
        public double[] pos(long now, boolean raw) {
            double dt = Math.max(0, Math.min(30, (now - t) / 1000.0));
            double sp = Math.hypot(ve, vn);
            double la = lat, lo = lon;
            if (sp > 0.5 && sp < 40) {
                la += vn * dt / 111320.0;
                lo += ve * dt / (111320.0 * Math.cos(Math.toRadians(lat)));
            }
            if (!raw && !Double.isNaN(pLat) && now - blendAt < BLEND_MS) {
                double k = (now - blendAt) / (double) BLEND_MS;
                k = k * k * (3 - 2 * k);
                la = pLat + (la - pLat) * k; lo = pLon + (lo - pLon) * k;
            }
            double brg = sp > 0.5 ? (Math.toDegrees(Math.atan2(ve, vn)) + 360) % 360 : bearing;
            return new double[] { la, lo, brg };
        }

        public String label() { return line.length() > 0 ? line : "?"; }

        /** Jednotkovy smer jizdy simulovaneho vozu {e, n} ({0, 0}, kdyz stoji na zastavce). */
        double[] synthDir() {
            if (wait > 0 || Double.isNaN(bearing)) return new double[] { 0, 0 };
            double a = Math.toRadians(bearing);
            return new double[] { Math.sin(a), Math.cos(a) };
        }
    }

    private final Map<String, Veh> live = new LinkedHashMap<String, Veh>();
    private final List<Veh> synthList = new ArrayList<Veh>();
    private volatile boolean enabled, running;
    public volatile String status = "vypnuto", url = STREAMS[0];
    public volatile long messages, bytes, lastMsgAt, connects;
    public volatile double cLat = Double.NaN, cLon = Double.NaN, radiusM = 10000;
    public volatile boolean[] show = { true, true, true, true, false, true };     // podle VType (3 nepouzito)
    private final Runnable onChange;
    private volatile boolean geoFilter = true;          // filtr oblasti na serveru (setri data); kdyz ho server odmitne, bez nej
    private double subLat = Double.NaN, subLon;
    private Thread th;
    private volatile int gen;                                // kazde zapnuti nove vlakno, stare skonci
    private volatile Socket sock;

    public Transit(Runnable onChange) { this.onChange = onChange; }

    // ------------------------------------------------------------ data

    static Veh parse(JSONObject a) {
        if (a == null || !a.has("ID")) return null;
        if ("true".equalsIgnoreCase(a.optString("IsInactive", "false"))) return null;
        double la = a.optDouble("Lat"), lo = a.optDouble("Lng");
        if (Double.isNaN(la) || Double.isNaN(lo) || la == 0) return null;
        Veh v = new Veh();
        v.id = a.optString("ID");
        v.type = a.optInt("VType", BUS);
        v.line = a.optString("LineName", "");
        v.lat = la; v.lon = lo;
        double b = a.optDouble("Bearing");
        v.bearing = Double.isNaN(b) || b < 0 ? Double.NaN : b;
        v.delayMin = a.optDouble("Delay");
        v.lowFloor = "true".equalsIgnoreCase(a.optString("LF")) || a.optInt("LF", 0) == 1;
        v.lastStop = a.optString("LastStopID", ""); v.finalStop = a.optString("FinalStopID", "");
        return v;
    }

    /** Zprava proudu (ArcGIS: {"attributes":{…},"geometry":{x,y}}). */
    public boolean ingest(String msg, long now) {
        JSONObject j;
        try { j = new JSONObject(msg); } catch (Exception e) { return false; }
        JSONObject a = j.optJSONObject("attributes");
        if (a == null) a = j;
        JSONObject g = j.optJSONObject("geometry");
        try { if (g != null && Double.isNaN(a.optDouble("Lat"))) { a.put("Lat", g.optDouble("y")); a.put("Lng", g.optDouble("x")); } } catch (Exception ignored) { }
        Veh v = parse(a);
        if (v == null) return false;
        synchronized (live) {
            Veh old = live.get(v.id);
            if (old != null) {
                double[] shown = old.pos(now);
                double dt = (now - old.t) / 1000.0;
                double dn = (v.lat - old.lat) * 111320, de = (v.lon - old.lon) * 111320 * Math.cos(Math.toRadians(v.lat));
                if (dt >= 3 && dt < 120) {
                    double ve = de / dt, vn = dn / dt;
                    if (Math.hypot(ve, vn) > 40) { ve = 0; vn = 0; }       // skok (jiny spoj)
                    v.ve = 0.5 * ve + 0.5 * old.ve; v.vn = 0.5 * vn + 0.5 * old.vn;
                    if (Math.hypot(de, dn) < 3) { v.ve = 0; v.vn = 0; }      // stoji (zastavka)
                }
                if (Math.hypot(de, dn) < 500) { v.pLat = shown[0]; v.pLon = shown[1]; v.blendAt = now; }
            }
            v.t = now;
            live.put(v.id, v);
        }
        messages++; lastMsgAt = now;
        return true;
    }

    /** Vozy k zobrazeni (zive v okruhu a povolenych druhu + simulovane). */
    public List<Veh> vehicles(long now) {
        List<Veh> out = new ArrayList<Veh>();
        synchronized (live) {
            for (Iterator<Veh> it = live.values().iterator(); it.hasNext(); ) {
                Veh v = it.next();
                if (now - v.t > STALE_MS) { it.remove(); continue; }
                if (v.type < 0 || v.type >= show.length || !show[v.type]) continue;
                if (!Double.isNaN(cLat) && cz.maros.phonemodule.RoutePlan.distM(cLat, cLon, v.lat, v.lon) > radiusM) continue;
                out.add(v);
            }
        }
        synchronized (synthList) { for (Veh v : synthList) if (v.type >= 0 && v.type < show.length && show[v.type]) out.add(v); }
        return out;
    }

    public int liveCount() { synchronized (live) { return live.size(); } }

    // ------------------------------------------------------------ krizeni trasy

    /**
     * Oznaci vozy, ktere do 60 s projedou do 15 m od trasy (rLat/rLon); vrati nejblizsi takovy (podle casu) nebo null.
     * Pro vuz se spocita cas do krizeni a vzdalenost mista krizeni od (refLat, refLon).
     */
    public static Veh crossings(List<Veh> vs, double[] rLat, double[] rLon, double refLat, double refLon, long now) {
        Veh best = null;
        if (rLat == null || rLat.length < 2) { for (Veh v : vs) v.crossing = false; return null; }
        double cos = Math.cos(Math.toRadians(refLat));
        int n = rLat.length;
        double[] re = new double[n], rn = new double[n];
        for (int i = 0; i < n; i++) { re[i] = (rLon[i] - refLon) * 111320 * cos; rn[i] = (rLat[i] - refLat) * 111320; }
        for (Veh v : vs) {
            v.crossing = false; v.crossInS = Double.NaN; v.crossDistM = Double.NaN;
            double[] p = v.pos(now, true);
            double e0 = (p[1] - refLon) * 111320 * cos, n0 = (p[0] - refLat) * 111320;
            double sp = Math.hypot(v.ve, v.vn);
            double ve = v.ve, vn = v.vn;
            if (v.synth) { double[] d = v.synthDir(); ve = d[0] * v.speed; vn = d[1] * v.speed; sp = v.speed; }
            for (int k = 0; k <= 12; k++) {                           // po 5 s do 60 s
                double tt = k * 5;
                if (k > 0 && sp < 0.5) break;
                double e = e0 + ve * tt, nn = n0 + vn * tt;
                double dm = Double.MAX_VALUE;
                for (int i = 1; i < n; i++) dm = Math.min(dm, segDist(e, nn, re[i - 1], rn[i - 1], re[i], rn[i]));
                if (dm < 15 + length(v.type) / 2 * (k == 0 ? 1 : 0)) {
                    v.crossing = true; v.crossInS = tt; v.crossDistM = Math.hypot(e, nn);
                    if (best == null || tt < best.crossInS || tt == best.crossInS && v.crossDistM < best.crossDistM) best = v;
                    break;
                }
            }
        }
        return best;
    }

    static double segDist(double px, double py, double ax, double ay, double bx, double by) {
        double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
        double t = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / l2));
        return Math.hypot(px - ax - t * dx, py - ay - t * dy);
    }

    // ------------------------------------------------------------ simulovane vozy

    /**
     * Vytvori simulovane vozy na tratich z OSM: lines = cesty {typ, e[], n[]} (m od stredu lat0/lon0); route = trasa v m
     * (prednost maji trati, ktere ji krizi). count = pocet vozu.
     */
    public void synth(List<Object[]> lines, double lat0, double lon0, double[] routeE, double[] routeN, int count, long seed) {
        java.util.Random R = new java.util.Random(seed);
        List<Object[]> cand = new ArrayList<Object[]>();
        List<Double> score = new ArrayList<Double>();
        for (Object[] l : lines) {
            double[] e = (double[]) l[1], n = (double[]) l[2];
            if (e.length < 2) continue;
            double len = 0;
            for (int i = 1; i < e.length; i++) len += Math.hypot(e[i] - e[i - 1], n[i] - n[i - 1]);
            if (len < 120) continue;
            boolean cross = false;
            if (routeE != null) for (int i = 1; i < e.length && !cross; i++) for (int j = 1; j < routeE.length; j++)
                if (segX(e[i - 1], n[i - 1], e[i], n[i], routeE[j - 1], routeN[j - 1], routeE[j], routeN[j])) { cross = true; break; }
            cand.add(l); score.add((cross ? 1e6 : 0) + len + R.nextDouble() * 300);
        }
        List<Veh> out = new ArrayList<Veh>();
        for (int k = 0; k < count && !cand.isEmpty(); k++) {
            int bi = 0;
            for (int i = 1; i < cand.size(); i++) if (score.get(i) > score.get(bi)) bi = i;
            Object[] l = cand.get(bi);
            score.set(bi, score.get(bi) - 5e5 - 1000);                 // dalsi vuz radeji na jine trati
            Veh v = new Veh();
            v.synth = true; v.type = (Integer) l[0];
            v.id = "sim-" + k;
            v.line = v.type == TRAM ? String.valueOf(1 + R.nextInt(12)) : v.type == TRAIN ? "S" + (1 + R.nextInt(9)) : v.type == TROLLEY ? String.valueOf(25 + R.nextInt(15)) : String.valueOf(40 + R.nextInt(45));
            v.pe = (double[]) l[1]; v.pn = (double[]) l[2];
            v.cum = new double[v.pe.length];
            for (int i = 1; i < v.pe.length; i++) v.cum[i] = v.cum[i - 1] + Math.hypot(v.pe[i] - v.pe[i - 1], v.pn[i] - v.pn[i - 1]);
            v.s = R.nextDouble() * v.cum[v.cum.length - 1];
            v.dir = R.nextBoolean() ? 1 : -1;
            v.speed = v.type == TRAIN ? 22 : v.type == TRAM ? 9 : v.type == REGBUS ? 13 : 10;
            v.nextStop = v.s + v.dir * (v.type == TRAIN ? 2500 : 450) * (0.6 + R.nextDouble() * 0.8);
            v.delayMin = 0;
            simPlace(v, lat0, lon0);
            out.add(v);
        }
        synthLat0 = lat0; synthLon0 = lon0;
        synchronized (synthList) { synthList.clear(); synthList.addAll(out); }
    }

    private double synthLat0, synthLon0;

    /**
     * Spoji useky stejneho druhu (OSM cesty se deli na krizovatkach), ktere na sebe navazuji do joinM metru, do delsich
     * trati (nejvys maxLen m): {druh, e[], n[]}. Kazdy usek se pouzije jednou.
     */
    public static List<Object[]> chain(List<Object[]> ways, double joinM, double maxLen) {
        int n = ways.size();
        boolean[] used = new boolean[n];
        List<Object[]> out = new ArrayList<Object[]>();
        for (int i = 0; i < n; i++) {
            if (used[i]) continue;
            used[i] = true;
            int type = (Integer) ways.get(i)[0];
            List<double[]> pts = new ArrayList<double[]>();
            double[] e0 = (double[]) ways.get(i)[1], n0 = (double[]) ways.get(i)[2];
            for (int k = 0; k < e0.length; k++) pts.add(new double[] { e0[k], n0[k] });
            double len = plen(pts);
            for (int side = 0; side < 2; side++) {                       // prodluzovat konec, pak zacatek
                boolean grown = true;
                while (grown && len < maxLen) {
                    grown = false;
                    double[] end = side == 0 ? pts.get(pts.size() - 1) : pts.get(0);
                    for (int j = 0; j < n; j++) {
                        if (used[j] || (Integer) ways.get(j)[0] != type) continue;
                        double[] e = (double[]) ways.get(j)[1], nn = (double[]) ways.get(j)[2];
                        int m = e.length;
                        boolean atStart = Math.hypot(e[0] - end[0], nn[0] - end[1]) < joinM, atEnd = Math.hypot(e[m - 1] - end[0], nn[m - 1] - end[1]) < joinM;
                        if (!atStart && !atEnd) continue;
                        List<double[]> add = new ArrayList<double[]>();
                        for (int k = 1; k < m; k++) { int q = atStart ? k : m - 1 - k; add.add(new double[] { e[q], nn[q] }); }
                        if (side == 0) pts.addAll(add); else for (double[] a : add) pts.add(0, a);
                        used[j] = true; len = plen(pts); grown = true;
                        break;
                    }
                }
            }
            double[] ee = new double[pts.size()], ne = new double[pts.size()];
            for (int k = 0; k < pts.size(); k++) { ee[k] = pts.get(k)[0]; ne[k] = pts.get(k)[1]; }
            out.add(new Object[] { type, ee, ne });
        }
        return out;
    }

    private static double plen(List<double[]> p) { double l = 0; for (int i = 1; i < p.size(); i++) l += Math.hypot(p.get(i)[0] - p.get(i - 1)[0], p.get(i)[1] - p.get(i - 1)[1]); return l; }

    public void clearSynth() { synchronized (synthList) { synthList.clear(); } }

    public int synthCount() { synchronized (synthList) { return synthList.size(); } }

    /** Posun simulovanych vozu o dt [s]. */
    public void step(double dt, long now) {
        synchronized (synthList) {
            for (Veh v : synthList) {
                if (v.wait > 0) { v.wait -= dt; v.t = now; continue; }
                double L = v.cum[v.cum.length - 1];
                v.s += v.dir * v.speed * dt;
                if (v.dir > 0 && v.s >= v.nextStop || v.dir < 0 && v.s <= v.nextStop) {      // zastavka
                    v.wait = v.type == TRAIN ? 40 : 15;
                    v.nextStop = v.s + v.dir * (v.type == TRAIN ? 2500 : 450);
                }
                if (v.s >= L) { v.s = L; v.dir = -1; v.wait = 20; v.nextStop = L - (v.type == TRAIN ? 2500 : 450); }
                if (v.s <= 0) { v.s = 0; v.dir = 1; v.wait = 20; v.nextStop = v.type == TRAIN ? 2500 : 450; }
                simPlace(v, synthLat0, synthLon0);
                v.t = now;
            }
        }
    }

    private static void simPlace(Veh v, double lat0, double lon0) {
        int i = 1;
        while (i < v.cum.length - 1 && v.cum[i] < v.s) i++;
        double seg = v.cum[i] - v.cum[i - 1], k = seg > 0 ? (v.s - v.cum[i - 1]) / seg : 0;
        double e = v.pe[i - 1] + (v.pe[i] - v.pe[i - 1]) * k, n = v.pn[i - 1] + (v.pn[i] - v.pn[i - 1]) * k;
        v.lat = lat0 + n / 111320.0; v.lon = lon0 + e / (111320.0 * Math.cos(Math.toRadians(lat0)));
        double de = (v.pe[i] - v.pe[i - 1]) * v.dir, dn = (v.pn[i] - v.pn[i - 1]) * v.dir;
        v.bearing = (Math.toDegrees(Math.atan2(de, dn)) + 360) % 360;
        v.ve = 0; v.vn = 0; v.pLat = Double.NaN;
    }

    static boolean segX(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy) {
        double d1 = cross(cx, cy, dx, dy, ax, ay), d2 = cross(cx, cy, dx, dy, bx, by), d3 = cross(ax, ay, bx, by, cx, cy), d4 = cross(ax, ay, bx, by, dx, dy);
        return (d1 > 0) != (d2 > 0) && (d3 > 0) != (d4 > 0);
    }

    private static double cross(double ax, double ay, double bx, double by, double px, double py) { return (bx - ax) * (py - ay) - (by - ay) * (px - ax); }

    // ------------------------------------------------------------ zivy proud (WebSocket)

    public synchronized void setEnabled(boolean on) {
        enabled = on;
        if (on && !running) {
            running = true;
            gen++;
            th = new Thread(this, "transit");
            th.setDaemon(true);
            th.start();
        } else if (!on) {
            running = false;
            Socket s = sock;
            if (s != null) try { s.close(); } catch (Exception ignored) { }
            status = "vypnuto";
        }
    }

    public boolean enabled() { return enabled; }

    public void shutdown() { setEnabled(false); }

    private boolean alive(int g) { return running && g == gen; }

    public void run() {
        final int g = gen;
        int retry = 0;
        while (alive(g)) {
            try {
                status = "připojuji…";
                connects++;
                stream(url, g);
                retry = 0;
            } catch (Exception e) {
                if (!alive(g)) break;
                status = "chyba: " + e.getMessage();
            }
            if (!alive(g)) break;
            long wait = new long[] { 2000, 5000, 10000, 30000 }[Math.min(retry++, 3)];
            try { Thread.sleep(wait); } catch (InterruptedException e) { break; }
        }
    }

    private void stream(String u, int g) throws Exception {
        URI uri = new URI(u);
        boolean tls = "wss".equalsIgnoreCase(uri.getScheme());
        int port = uri.getPort() > 0 ? uri.getPort() : tls ? 443 : 80;
        Socket s;
        if (tls) {
            Socket raw = new Socket();
            raw.connect(new InetSocketAddress(uri.getHost(), port), 10000);
            s = ((javax.net.ssl.SSLSocketFactory) javax.net.ssl.SSLSocketFactory.getDefault()).createSocket(raw, uri.getHost(), port, true);
        } else {
            s = new Socket();
            s.connect(new InetSocketAddress(uri.getHost(), port), 10000);
        }
        sock = s;
        try {
            s.setSoTimeout(90000);
            OutputStream out = s.getOutputStream();
            InputStream in = new java.io.BufferedInputStream(s.getInputStream(), 16384);
            byte[] key = new byte[16];
            new SecureRandom().nextBytes(key);
            String k64 = b64(key);
            String path = uri.getRawPath() + (uri.getRawQuery() != null ? "?" + uri.getRawQuery() : "");
            String req = "GET " + path + " HTTP/1.1\r\nHost: " + uri.getHost() + "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                    + "Sec-WebSocket-Key: " + k64 + "\r\nSec-WebSocket-Version: 13\r\nOrigin: https://" + uri.getHost() + "\r\nUser-Agent: MAROS-Phone\r\n\r\n";
            out.write(req.getBytes("US-ASCII"));
            out.flush();
            String head = readHead(in);
            if (!head.startsWith("HTTP/1.1 101") && !head.startsWith("HTTP/1.0 101")) throw new Exception(head.split("\r\n")[0]);
            status = "připojeno, čekám na data";
            long subAt = System.currentTimeMillis();
            long msgs0 = messages;
            boolean geo = geoFilter && !Double.isNaN(cLat);
            sendText(out, filter(geo));
            ByteArrayOutputStream msg = new ByteArrayOutputStream();
            int msgOp = 0;
            while (alive(g)) {
                int b0 = in.read(), b1 = in.read();
                if (b0 < 0 || b1 < 0) throw new Exception("spojení ukončeno");
                boolean fin = (b0 & 0x80) != 0;
                int op = b0 & 0x0F;
                long len = b1 & 0x7F;
                if (len == 126) len = (in.read() << 8) | in.read();
                else if (len == 127) { len = 0; for (int i = 0; i < 8; i++) len = (len << 8) | in.read(); }
                byte[] mask = null;
                if ((b1 & 0x80) != 0) { mask = new byte[4]; readFully(in, mask, 4); }
                if (len > 4 * 1024 * 1024) throw new Exception("příliš velká zpráva");
                byte[] data = new byte[(int) len];
                readFully(in, data, data.length);
                if (mask != null) for (int i = 0; i < data.length; i++) data[i] ^= mask[i & 3];
                bytes += 2 + len;
                if (op == 8) {
                    if (geo && messages == msgs0 && System.currentTimeMillis() - subAt < 8000) geoFilter = false;   // filtr oblasti nebral: priste bez nej
                    throw new Exception("server ukončil spojení");
                }
                if (op == 9) { frame(out, 0xA, data); continue; }
                if (op == 0xA) continue;
                if (op == 1 || op == 2) { msg.reset(); msgOp = op; }
                msg.write(data, 0, data.length);
                if (fin && msgOp == 1) {
                    long now = System.currentTimeMillis();
                    String t = new String(msg.toByteArray(), "UTF-8");
                    if (t.startsWith("[")) {
                        try {
                            org.json.JSONArray a = new org.json.JSONArray(t);
                            for (int i = 0; i < a.length(); i++) ingest(a.optJSONObject(i) != null ? a.optJSONObject(i).toString() : "", now);
                        } catch (Exception ignored) { }
                    } else ingest(t, now);
                    status = String.format(Locale.US, "živě · %d vozů%s", liveCount(), geo ? "" : " (celý kraj)");
                    if (geo && !Double.isNaN(cLat) && cz.maros.phonemodule.RoutePlan.distM(subLat, subLon, cLat, cLon) > radiusM / 3) sendText(out, filter(true));   // posun: nova oblast
                    if (onChange != null) onChange.run();
                }
            }
        } finally {
            try { s.close(); } catch (Exception ignored) { }
            sock = null;
        }
    }

    /** Prihlaseni k proudu: sloupce a obdelnik kolem stredu (o polovinu vetsi nez okruh). */
    String filter(boolean geo) {
        if (!geo) return "{\"filter\":{\"outFields\":\"" + FIELDS + "\"}}";
        subLat = cLat; subLon = cLon;
        double r = radiusM * 1.5, dLa = r / 111320.0, dLo = r / (111320.0 * Math.cos(Math.toRadians(cLat)));
        String env = String.format(Locale.US, "{\\\"xmin\\\":%.5f,\\\"ymin\\\":%.5f,\\\"xmax\\\":%.5f,\\\"ymax\\\":%.5f,\\\"spatialReference\\\":{\\\"wkid\\\":4326}}",
                cLon - dLo, cLat - dLa, cLon + dLo, cLat + dLa);
        return "{\"filter\":{\"geometry\":\"" + env + "\",\"outFields\":\"" + FIELDS + "\"}}";
    }

    private static void readFully(InputStream in, byte[] b, int n) throws Exception {
        int o = 0;
        while (o < n) { int r = in.read(b, o, n - o); if (r < 0) throw new Exception("spojení ukončeno"); o += r; }
    }

    private static String readHead(InputStream in) throws Exception {
        StringBuilder sb = new StringBuilder();
        int c, nl = 0;
        while ((c = in.read()) >= 0) {
            sb.append((char) c);
            if (c == '\n') { if (++nl == 2) break; } else if (c != '\r') nl = 0;
            if (sb.length() > 16384) break;
        }
        return sb.toString();
    }

    static void sendText(OutputStream out, String s) throws Exception { frame(out, 1, s.getBytes("UTF-8")); }

    /** Ramec klienta (vzdy maskovany). */
    static void frame(OutputStream out, int op, byte[] p) throws Exception {
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        b.write(0x80 | op);
        if (p.length < 126) b.write(0x80 | p.length);
        else if (p.length < 65536) { b.write(0x80 | 126); b.write(p.length >> 8); b.write(p.length); }
        else { b.write(0x80 | 127); for (int i = 7; i >= 0; i--) b.write((int) ((long) p.length >> (8 * i))); }
        byte[] m = new byte[4];
        new SecureRandom().nextBytes(m);
        b.write(m, 0, 4);
        for (int i = 0; i < p.length; i++) b.write(p[i] ^ m[i & 3]);
        out.write(b.toByteArray());
        out.flush();
    }

    public static String b64(byte[] b) {
        String A = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < b.length; i += 3) {
            int n = (b[i] & 255) << 16 | (i + 1 < b.length ? (b[i + 1] & 255) << 8 : 0) | (i + 2 < b.length ? b[i + 2] & 255 : 0);
            s.append(A.charAt(n >> 18 & 63)).append(A.charAt(n >> 12 & 63)).append(i + 1 < b.length ? A.charAt(n >> 6 & 63) : '=').append(i + 2 < b.length ? A.charAt(n & 63) : '=');
        }
        return s.toString();
    }
}
