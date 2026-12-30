package cz.maros.phonemodule.operator;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.zip.CRC32;

/**
 * Let po cele krivce se Sensor Hub Drone (firmware flight_traj.h) a s Fly Unit (letadla a vrtulniky, fly_traj.h; vysky nad mistem zapnuti, pilot vzletne sam): prevod trajektorie na vzorky, nahrani po UDP 4217 (obalka MGC1, op 6, klic dronu)
 * a povely. Hub odpovida primo odesilateli JSONem se stavem a svymi limity. Bez zadane adresy se hub hleda broadcastem, prvni odpoved urci adresu.
 * Telefon NEARMUJE: vzlet provede hub jen pri zapnutem prepinaci autority na vysilaci a po vlastni predstartovni kontrole. Cista Java (test HubTrajTest).
 */
public final class HubTraj implements Runnable {
    public static final int PORT = 4217, REC = 12, MAX = 1200, CHUNK = 80, OP = 6;
    static final int PING = 0, BEGIN = 1, DATA = 2, COMMIT = 3, START = 4, PAUSE = 5, RESUME = 6, LAND = 7, KILL = 8;
    public static final int NONE = 0, UPLOAD = 1, READY = 2, TAKEOFF = 3, JOIN = 4, FOLLOW = 5, WAIT = 6, PAUSED = 7, FINISH = 8, DONE = 9, ABORT = 10, FAIL = 11;
    public static final String[] ST = { "bez trajektorie", "nahrávám", "připraveno", "vzlétám", "letím na začátek", "letím po trajektorii", "čekám v bodě", "pauza", "dokončuji", "hotovo", "ukončeno", "zastaveno" };

    /** Trajektorie prevedena pro hub. */
    public static final class Data { public byte[] rec; public int n, loops, end; public long crc; public double lat0, lon0, hMin, hMax, refLat, refLon; public int dsCm, unit = 1; public boolean fly; }

    /** Prevod: rovnomerne vzorky v prostoru (vychod, sever, vyska NAD TERENEM - dalkomer dronu meri vysku nad zemi pod nim). Vyhodi duvod, proc to nejde. */
    public static Data build(Traj t) { return build(t, false, 0); }
    /** Pro Fly Unit: vysky nad mistem, kde byl model zapnuty (refG = nadmorska vyska terenu tam). Cekani v bode letadlo neumi, vynecha se. */
    public static Data buildFly(Traj t, double refG) { return build(t, true, refG); }
    private static Data build(Traj t, boolean fly, double refG) {
        FlightPlan f = t.f; if (t.n < 2) throw new IllegalArgumentException("Plán potřebuje aspoň dva body");
        if (f.world != 0) throw new IllegalArgumentException("Trasa je na cvičné mapě, nejdřív ji umísti do reality");
        if (fly && (f.ground() || f.veh == FlightPlan.V_DISCOVERY || f.veh == FlightPlan.V_RACE)) throw new IllegalArgumentException("Fly Unit řídí letadla a vrtulníky");
        if (fly && f.plane() && f.end == FlightPlan.E_LAND) throw new IllegalArgumentException("Letadlo samo nepřistane. Konec trasy nastav na kroužení nebo návrat.");
        if (!fly && f.veh != FlightPlan.V_DISCOVERY) throw new IllegalArgumentException("Se Sensor Hub Drone létá jen dron (TBS Discovery)");
        if (t.U == null || t.noTerrain) throw new IllegalArgumentException("V telefonu chybí výšky terénu. Otevři místo s internetem.");
        if (t.noBld) throw new IllegalArgumentException("Budovy v okolí ještě nejsou stažené. Otevři místo s internetem.");
        double[] s = new double[t.n], h = new double[t.n];
        for (int i = 0; i < t.n; i++) {
            if (!fly && t.O[i] - t.G[i] > 0.5) throw new IllegalArgumentException("Trasa vede nad budovou nebo skrz ni (" + Math.round(t.S[i]) + " m od začátku). Výškoměr dronu by měřil střechu.");
            h[i] = t.U[i] - (fly ? refG : t.G[i]); double far = fly ? 1600 : 320; if (Math.abs(t.E[i]) > far || Math.abs(t.N[i]) > far) throw new IllegalArgumentException("Trasa je dál než " + (int) far + " m od startu");
            if (i > 0) s[i] = s[i - 1] + Math.sqrt(sq(t.E[i] - t.E[i - 1]) + sq(t.N[i] - t.N[i - 1]) + sq(h[i] - h[i - 1]));
        }
        double len = s[t.n - 1]; if (len < 1) throw new IllegalArgumentException("Trajektorie je moc krátká");
        Data o = new Data(); o.fly = fly; o.unit = fly ? 5 : 1; double q = 100.0 / o.unit, ds = Math.max(fly ? 0.5 : 0.3, len / (MAX - 1)); if (ds > (fly ? 8 : 2.9)) throw new IllegalArgumentException("Trajektorie je moc dlouhá");
        o.n = Math.max(2, (int) Math.ceil(len / ds - 1e-6) + 1); ds = len / (o.n - 1); o.dsCm = (int) Math.round(ds * 100); o.loops = f.loops; o.end = f.end; o.lat0 = f.oLat(); o.lon0 = f.oLon(); o.rec = new byte[o.n * REC]; o.hMin = 1e9; o.hMax = -1e9;
        int[] hold = new int[o.n];
        for (int k = 0; k < f.pts.size(); k++) if (f.pts.get(k).hold > 0 && !f.plane()) { int i = (int) Math.round(s[t.idx(t.ptS[k])] / ds); hold[i] = Math.min(250, Math.max(hold[i], f.pts.get(k).hold)); }
        for (int i = 0, j = 0; i < o.n; i++) {
            double x = Math.min(len, i * ds); while (j < t.n - 2 && s[j + 1] < x) j++;
            double d = s[j + 1] - s[j], u = d < 1e-9 ? 0 : Math.max(0, Math.min(1, (x - s[j]) / d)), hh = h[j] + u * (h[j + 1] - h[j]); int p = i * REC;
            o.hMin = Math.min(o.hMin, hh); o.hMax = Math.max(o.hMax, hh);
            w16(o.rec, p, (int) Math.round((t.E[j] + u * (t.E[j + 1] - t.E[j])) * q)); w16(o.rec, p + 2, (int) Math.round((t.N[j] + u * (t.N[j + 1] - t.N[j])) * q)); w16(o.rec, p + 4, (int) Math.max(0, Math.round(hh * q)));
            w16(o.rec, p + 6, (int) Math.round(Math.max(0.3, planSpeed(t, j)) * 100)); w16(o.rec, p + 8, (int) Math.round(((t.Y[u < 0.5 ? j : j + 1] % 360) + 360) % 360 * 10) % 3600); o.rec[p + 10] = (byte) hold[i];
        }
        CRC32 c = new CRC32(); c.update(o.rec); o.crc = c.getValue(); return o;
    }
    /** Zadana rychlost useku (rozjezdy a zatacky si hub pocita sam). */
    private static double planSpeed(Traj t, int i) { FlightPlan.P p = t.f.pts.get(Math.min(t.f.pts.size() - 1, t.seg[i] + 1)); return Math.min(t.f.vCap(), p.speed > 0 ? p.speed : t.f.speed); }
    /** Kontrola proti limitum, ktere hlasi hub; null = v poradku. */
    public static String check(Data o, Status s) {
        if (o.fly) {
            if (o.hMax > s.maxAlt + 0.05) return String.format(Locale.US, "Trasa vede %.0f m nad startem, Fly Unit má nastavený strop %.0f m.", o.hMax, s.maxAlt);
            if (o.hMin < s.minAlt - 0.05) return String.format(Locale.US, "Trasa klesá na %.0f m nad startem, Fly Unit má nejnižší výšku %.0f m.", o.hMin, s.minAlt);
            double la = s.home ? s.hlat : s.lat, lo = s.home ? s.hlon : s.lon, d = 0; for (int i = 0; i < o.n; i++) d = Math.max(d, Math.hypot(r16(o.rec, i * REC) * 0.05 + (o.lon0 - lo) * FlightPlan.kLon(o.lat0), r16(o.rec, i * REC + 2) * 0.05 + (o.lat0 - la) * FlightPlan.K));
            if (d > s.fence - 3) return String.format(Locale.US, "Trasa vede až %.0f m od startu modelu, limit je %.0f m.", d, s.fence - 3); return null;
        }
        if (o.hMax > s.maxAlt + 0.005) return String.format(Locale.US, "Trasa vede %.1f m nad zemí, dron má limit %.0f m (výškoměr výš neměří).", o.hMax, s.maxAlt);
        if (o.hMin < 0.8) return String.format(Locale.US, "Trasa klesá na %.1f m nad zemí, nejníž může být 0,8 m.", o.hMin);
        if (s.pos) { double d = 0; for (int i = 0; i < o.n; i++) { double e = r16(o.rec, i * REC) / 100.0, n = r16(o.rec, i * REC + 2) / 100.0; d = Math.max(d, Math.hypot(e + (o.lon0 - s.lon) * FlightPlan.kLon(o.lat0), n + (o.lat0 - s.lat) * FlightPlan.K)); }
            if (d > s.fence - 3) return String.format(Locale.US, "Trasa vede až %.0f m od dronu, limit je %.0f m. Polož dron blíž k trase.", d, s.fence - 3); }
        return null;
    }
    static double sq(double x) { return x * x; }
    private static void w16(byte[] b, int p, int v) { b[p] = (byte) v; b[p + 1] = (byte) (v >> 8); }
    private static int r16(byte[] b, int p) { return (short) ((b[p] & 255) | (b[p + 1] & 255) << 8); }

    // ------------------------------------------------------------ pakety
    static byte[] pack(int key, int sub, byte[] d) {
        byte[] o = new byte[8 + 3 + d.length]; o[0] = 'M'; o[1] = 'G'; o[2] = 'C'; o[3] = '1'; o[4] = OP; o[5] = 0; w16(o, 6, 3 + d.length); w16(o, 8, key); o[10] = (byte) sub; System.arraycopy(d, 0, o, 11, d.length); return o;
    }
    static byte[] begin(Data t, int id) {
        ByteArrayOutputStream b = new ByteArrayOutputStream(); b.write(id); le(b, t.n, 2); b.write(t.loops); b.write(t.end); le(b, t.crc, 4); le(b, Math.round(t.lat0 * 1e7), 4); le(b, Math.round(t.lon0 * 1e7), 4); le(b, t.dsCm, 2); if (t.unit != 1) b.write(t.unit); return b.toByteArray();
    }
    static byte[] data(Data t, int id, int from) {
        int c = Math.min(CHUNK, t.n - from); ByteArrayOutputStream b = new ByteArrayOutputStream(); b.write(id); le(b, from, 2); b.write(c); b.write(t.rec, from * REC, c * REC); return b.toByteArray();
    }
    private static void le(ByteArrayOutputStream b, long v, int n) { for (int i = 0; i < n; i++) b.write((int) (v >> (8 * i))); }

    // ------------------------------------------------------------ stav z hubu
    public static final class Status {
        public boolean ok, auth, armed, pos, avoid, fly, home; public double minAlt, hlat, hlon; public String frame = "", mode = ""; public int id, st, miss, n, loop, loops, q, fs; public double s, len, err, errMax, lat, lon, h, v, yaw, bat, obst, maxAlt = 8, fence = 60, maxV = 3, dStop = 2; public String why = "", note = "", pre = "", fault = "";
        static Status parse(String j) {
            try {
                JSONObject o = new JSONObject(j); if (!"traj".equals(o.optString("maros"))) return null; Status s = new Status();
                s.fly = "fly".equals(o.optString("unit")); s.home = o.optInt("home") == 1; s.minAlt = o.optDouble("minAlt", 0); s.hlat = o.optDouble("hlat", 0); s.hlon = o.optDouble("hlon", 0); s.frame = o.optString("frame", ""); s.mode = o.optString("mode", "");
                s.ok = o.optInt("ok") == 1; s.auth = o.optInt("auth") == 1; s.armed = o.optInt("armed") == 1; s.pos = o.optInt("pos") == 1; s.avoid = o.optInt("stop") == 1; s.id = o.optInt("id"); s.st = Math.max(0, Math.min(ST.length - 1, o.optInt("st"))); s.miss = o.optInt("miss", -1); s.n = o.optInt("n"); s.loop = o.optInt("loop"); s.loops = o.optInt("loops"); s.q = o.optInt("q"); s.fs = o.optInt("fs");
                s.s = o.optDouble("s", 0); s.len = o.optDouble("len", 0); s.err = o.optDouble("err", 0); s.errMax = o.optDouble("errMax", 0); s.lat = o.optDouble("lat", 0); s.lon = o.optDouble("lon", 0); s.h = o.optDouble("h", 0); s.v = o.optDouble("v", 0); s.yaw = o.optDouble("yaw", 0); s.bat = o.optDouble("bat", 0); s.obst = o.optDouble("obst", 99);
                s.maxAlt = o.optDouble("maxAlt", 8); s.fence = o.optDouble("fence", 60); s.maxV = o.optDouble("maxV", 3); s.dStop = o.optDouble("dStop", 2); s.why = o.optString("why", ""); s.note = o.optString("note", ""); s.pre = o.optString("pre", ""); s.fault = o.optString("fault", ""); return s;
            } catch (Exception e) { return null; }
        }
        /** Fly Unit po konci krouzi nebo visi (fs = 1), ale novou trajektorii uz prijme. */
        public boolean flying() { return st >= TAKEOFF && st <= FINISH || fs != 0 && !fly; }
    }
    private static final String[][] TXT = { { "NO FC LINK", "řadič INAV neodpovídá" }, { "PILOT SWITCH OFF", "zapni na vysílači přepínač autority" }, { "FC ALREADY ARMED", "motory už jsou armované" }, { "NO RTK FIX", "čekám na RTK FIX" }, { "NO TOF", "výškoměr nemá data" }, { "NOT ON GROUND", "dron není na zemi" }, { "NO LIDAR", "lidar nemá data" }, { "LOW BATTERY", "slabá baterie" }, { "NOT LEVEL", "dron nestojí rovně" }, { "OBSTACLE NEAR", "překážka blízko dronu" }, { "MSP CLIENT", "k řadiči je připojený Configurator nebo panel INAV – odpoj ho" },
            { "trajektorie neni nahrana", "trajektorie není nahraná" }, { "vede za geofence", "trasa vede mimo povolený prostor" }, { "vede nad max. vysku", "trasa vede nad nejvyšší výšku" }, { "vede moc nizko", "trasa vede moc nízko" }, { "neposouva se (prekazka?)", "neposouvá se, asi překážka" }, { "zasah ochrany", "zásah ochrany" }, { "vzlet odmitnut", "vzlet odmítnut" }, { "rizeni prevzal pilot", "řízení převzal pilot" }, { "ukoncil uzivatel", "ukončil uživatel" }, { "bezi jiny let", "běží jiný let" }, { "poskozena data", "poškozená data" }, { "moc daleko od krivky", "moc daleko od křivky" },
            { "FC LINK", "výpadek řadiče" }, { "TOF", "výpadek výškoměru" }, { "RTK", "ztráta přesné polohy" }, { "LIDAR", "výpadek lidaru" }, { "BATTERY", "slabá baterie" }, { "TILT", "velký náklon" }, { "GEOFENCE", "mimo povolený prostor" }, { "ARM TIMEOUT", "řadič nearmoval" }, { "PILOT TOOK OVER", "řízení převzal pilot" }, { "letadlo samo nepristane", "letadlo samo nepřistane, konec nastav na kroužení nebo návrat" }, { "nejdriv vzletni rucne", "nejdřív ručně vzlétni" }, { "prepinac AUTO je vypnuty", "zapni na vysílači přepínač AUTO" }, { "chybi GPS nebo domov", "chybí GPS nebo místo startu" }, { "zatacka je moc prudka", "zatáčka je na nastavenou rychlost a náklon moc prudká" }, { "nastav rezim ANGLE (letadlo) nebo POS HOLD (vrtulnik)", "přepínač režimu dej do polohy 3" }, { "plyn letadla nech aspon na tretine", "plyn nech aspoň na třetině" }, { "ztrata GPS", "ztráta GPS, řídí pilot" }, { "vysilac vypnul AUTO", "pilot vypnul AUTO" }, { "motor je vypnuty", "zapni motor (ARM) a ručně vzlétni" }, { "DISARMED", "řadič odarmoval" }, { "REFUSED", "odmítnuto" } };
    public static String cz(String s) { for (String[] t : TXT) if (t[0].equals(s)) return t[1]; return s; }

    // ------------------------------------------------------------ spojeni
    public interface Listener { void onHub(); }
    public volatile Status st; public volatile long at; public volatile String addr = "", upText = ""; public volatile int readyId = -1;
    private final String host; private final int key; private final Listener l; private volatile boolean run = true; private volatile DatagramSocket sock; private volatile InetAddress to;
    private final List<byte[]> cmds = new ArrayList<byte[]>(); private Data up; private int upId; private long upAt, cmdAt; private byte[] rep; private int repN; private boolean begun;
    int port = PORT; /** Hledat Fly Unit misto Sensor Hub Drone (oba odpovidaji na stejny dotaz). */ public final boolean fly;
    public HubTraj(String host, int key, Listener l) { this(host, key, false, l); }
    public HubTraj(String host, int key, boolean fly, Listener l) { this.fly = fly; this.host = host == null ? "" : host.trim(); this.key = key; this.l = l; }
    public void open() { new Thread(this, "hub-traj").start(); }
    public void close() { run = false; DatagramSocket s = sock; if (s != null) s.close(); }
    public boolean up() { return st != null && System.nanoTime() / 1000000 - at < 1500; }

    public synchronized void upload(Data d) { up = d; upId = 1 + (int) (Math.random() * 250); begun = false; readyId = -1; upAt = now(); upText = "nahrávám"; }
    /** Start: cislo povelu je nahodne a hub ho prijme jen jednou, opakovani paketu je proto bezpecne. */
    public synchronized void start() { int nn = 1 + (int) (Math.random() * 65534); rep = pack(key, START, new byte[] { (byte) readyId, (byte) nn, (byte) (nn >> 8) }); repN = 4; }
    public synchronized void pause() { cmd(PAUSE, new byte[0]); }
    public synchronized void resume() { cmd(RESUME, new byte[] { (byte) (st == null ? 0 : st.id) }); }
    public synchronized void land() { rep = null; cmd(LAND, new byte[0]); cmd(LAND, new byte[0]); }
    public synchronized void kill() { rep = null; for (int i = 0; i < 5; i++) cmd(KILL, new byte[0]); }
    private void cmd(int sub, byte[] d) { cmds.add(pack(key, sub, d)); }
    private static long now() { return System.nanoTime() / 1000000; }

    /** Dalsi paket k odeslani (povely maji prednost), null = nic. Vola se kazdych 40 ms. */
    synchronized byte[] next(long t) {
        if (!cmds.isEmpty()) return cmds.remove(0);
        if (rep != null) { if (t - cmdAt < 150) return ping(t); cmdAt = t; byte[] r = rep; if (--repN <= 0) rep = null; return r; }
        Status s = st;
        if (up != null && s != null) {
            if (t - upAt > 15000) { up = null; upText = "nahrání se nepovedlo, zkus to znovu"; return ping(t); }
            if (begun && s.id == upId && s.st == READY) { up = null; readyId = upId; upText = "nahráno a ověřeno"; return ping(t); }
            if (!begun || s.id != upId || s.st != UPLOAD) { begun = true; return pack(key, BEGIN, begin(up, upId)); }
            if (s.miss < 0) return pack(key, COMMIT, new byte[] { (byte) upId });
            upText = "nahrávám " + (100 * s.miss / up.n) + " %"; return pack(key, DATA, data(up, upId, Math.min(up.n - 1, s.miss)));
        }
        return ping(t);
    }
    private long pingAt;
    private byte[] ping(long t) { if (t - pingAt < 180) return null; pingAt = t; return pack(key, PING, new byte[0]); }

    public void run() {
        try {
            DatagramSocket s = new DatagramSocket(); s.setBroadcast(true); s.setSoTimeout(40); sock = s; byte[] b = new byte[1500]; InetAddress cfg = null; long look = 0;
            while (run) {
                long t = now(); byte[] p = next(t);
                if (p != null) {
                    if (to != null && t - at > 3000) { to = null; addr = ""; }                                        // hub zmizel: hledat znovu
                    if (to != null) send(s, p, to);
                    else if (p[10] == PING) {
                        send(s, p, InetAddress.getByName("255.255.255.255"));
                        if (host.length() > 0) { if (cfg == null && t - look > 5000) { look = t; try { cfg = InetAddress.getByName(host); } catch (Exception ignored) { } } if (cfg != null) send(s, p, cfg); }
                    }
                }
                DatagramPacket r = new DatagramPacket(b, b.length);
                try { s.receive(r); } catch (java.net.SocketTimeoutException e) { continue; }
                Status q = Status.parse(new String(b, 0, r.getLength(), "UTF-8")); if (q == null || q.fly != fly) continue;
                if (to == null) { to = r.getAddress(); addr = to.getHostAddress(); } else if (!to.equals(r.getAddress())) continue;
                st = q; at = now(); if (l != null) l.onHub();
            }
        } catch (Exception e) { if (run) { upText = "síť není dostupná"; if (l != null) l.onHub(); } }
        DatagramSocket s = sock; if (s != null) s.close();
    }
    private void send(DatagramSocket s, byte[] p, InetAddress a) { try { s.send(new DatagramPacket(p, p.length, a, port)); } catch (Exception ignored) { } }
}
