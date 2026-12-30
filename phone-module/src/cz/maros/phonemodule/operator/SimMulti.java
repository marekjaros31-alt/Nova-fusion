package cz.maros.phonemodule.operator;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Multiplayer simulace na stejné Wi-Fi / hotspotu (čistá Java – testuje se na PC).
 * Každý telefon 15× za s rozešle (UDP broadcast, port {@link #PORT}) svůj stav: poloha WGS84, výška, natočení, rychlost,
 * druh stroje a jméno. Místnost odliší čtyřmístný kód (cizí hry se nemíchají). Nejvýš {@link #MAX_OTHERS} dalších hráčů,
 * hráč po {@link #TIMEOUT_MS} ms ticha zmizí. Mezi pakety se poloha dopočítá z rychlosti (nejvýš 0,7 s dopředu).
 * Od verze 2 paket nese i rychlost (pro srážky hráčů), velikost stroje a příznaky (kdo se účastní honičky / náletu).
 * Společná hra: telefon, který honičku nebo nálet spustil (hostitel), rozesílá stav policie / cílů ({@link Game}),
 * ostatní posílají hostiteli sestřely ({@link Kill}).
 */
public final class SimMulti {
    public static final int PORT = 4279, MAX_OTHERS = 4, TIMEOUT_MS = 4000, HZ = 15;
    static final int MAGIC = 0x4D504C31, MAGIC2 = 0x4D504C32, GMAGIC = 0x4D504731, KMAGIC = 0x4D504B31;   // "MPL1", "MPL2", "MPG1", "MPK1"
    /** Příznaky hráče: účastní se honičky / náletu (hostitel je bere jako cíl). */
    public static final int F_CHASE = 1, F_RAID = 2, F_OUT = 4, F_PARTY = 8;   // F_OUT: ve hře vyřazen (demolice), F_PARTY: v herní párty

    /** Stav hráče (příchozí). */
    public static final class Player {
        public long id; public String name = ""; public int type, sub;
        public double lat, lon, alt; public float yaw, pitch, roll, spd;
        public float ve, vn, vu, size; public int flags;      // rychlost [m/s] vých./sev./nahoru, velikost stroje [m], F_*
        public long seen;                                // místní čas příjmu [ms]
        double vLat, vLon, vAlt; long prevT; double pLat, pLon, pAlt; int seq;
        public String ip = "";
    }

    public final long id;
    public volatile String name = "Hráč", room = "0000";
    public volatile boolean on;
    public volatile String status = "";
    private final Map<Long, Player> peers = new HashMap<Long, Player>();
    private DatagramSocket sock;
    private Thread rx;
    private int seq;
    private long lastBc;
    private List<InetAddress> bcast = new ArrayList<InetAddress>();
    public volatile int rxCount, txCount, foreign;

    public SimMulti(long id) { this.id = id; }

    static int roomHash(String r) { int h = 0x811C9DC5; for (int i = 0; i < r.length(); i++) { h ^= r.charAt(i); h *= 0x01000193; } return h; }

    // ------------------------------------------------------------------ paket
    public static byte[] pack(long id, String room, int seq, String name, int type, int sub, double lat, double lon, double alt, float yaw, float pitch, float roll, float spd) {
        return pack(id, room, seq, name, type, sub, lat, lon, alt, yaw, pitch, roll, spd, 0, 0, 0, 0, 0);
    }
    public static byte[] pack(long id, String room, int seq, String name, int type, int sub, double lat, double lon, double alt, float yaw, float pitch, float roll, float spd,
                              float ve, float vn, float vu, float size, int flags) {
        byte[] nb = utf8(name, 24);
        ByteBuffer b = ByteBuffer.allocate(76 + nb.length);
        b.putInt(MAGIC2).putInt(roomHash(room)).putLong(id).putInt(seq).put((byte) type).put((byte) sub)
         .putDouble(lat).putDouble(lon).putFloat((float) alt).putFloat(yaw).putFloat(pitch).putFloat(roll).putFloat(spd)
         .putFloat(ve).putFloat(vn).putFloat(vu).putFloat(size).put((byte) flags).put((byte) nb.length).put(nb);
        return b.array();
    }
    /** UTF-8 nejvýš max bajtů, bez useknutého znaku. */
    static byte[] utf8(String s, int max) {
        byte[] nb; try { nb = (s == null ? "" : s).getBytes("UTF-8"); } catch (java.io.UnsupportedEncodingException e) { nb = new byte[0]; }
        int nl = Math.min(nb.length, max);
        while (nl > 0 && nl < nb.length && (nb[nl] & 0xC0) == 0x80) nl--;          // neusekni znak UTF-8 v půlce
        byte[] o = new byte[nl]; System.arraycopy(nb, 0, o, 0, nl); return o;
    }
    static String str(ByteBuffer b) {
        int nl = b.get() & 0xFF; if (nl > b.remaining()) return null;
        byte[] nb = new byte[nl]; b.get(nb);
        try { return new String(nb, "UTF-8"); } catch (java.io.UnsupportedEncodingException e) { return "?"; }
    }

    /** Rozbalí paket; null = cizí / vadný / jiná místnost. */
    public static Player unpack(byte[] d, int len, String room) {
        if (d == null) return null;
        len = Math.min(len, d.length);
        if (len < 59) return null;
        ByteBuffer b = ByteBuffer.wrap(d, 0, len);
        int mg = b.getInt();
        if (mg != MAGIC && mg != MAGIC2 || b.getInt() != roomHash(room)) return null;
        if (mg == MAGIC2 && len < 76) return null;
        Player p = new Player();
        p.id = b.getLong(); p.seq = b.getInt(); p.type = b.get() & 0xFF; p.sub = b.get() & 0xFF;
        p.lat = b.getDouble(); p.lon = b.getDouble(); p.alt = b.getFloat(); p.yaw = b.getFloat(); p.pitch = b.getFloat(); p.roll = b.getFloat(); p.spd = b.getFloat();
        if (mg == MAGIC2) { p.ve = b.getFloat(); p.vn = b.getFloat(); p.vu = b.getFloat(); p.size = b.getFloat(); p.flags = b.get() & 0xFF; }
        String nm = str(b); if (nm == null) return null; p.name = nm;
        if (Double.isNaN(p.lat) || Double.isNaN(p.lon) || Math.abs(p.lat) > 90 || Math.abs(p.lon) > 180 || Double.isNaN(p.alt) || Math.abs(p.alt) > 100000) return null;
        if (!(Math.abs(p.ve) < 2000) || !(Math.abs(p.vn) < 2000) || !(Math.abs(p.vu) < 2000) || !(p.size >= 0 && p.size < 200)) { p.ve = p.vn = p.vu = 0; p.size = 0; }
        return p;
    }

    // ------------------------------------------------------------------ společná hra (honička / nálet)
    public static final int G_CHASE = 1, G_RAID = 2, G_PARTY = 3;
    /** Typ objektu hry: policejní auto, policejní vrtulník, cíl náletu (10 + druh K_*). */
    public static final int E_POLICE = 1, E_PHELI = 2, E_THREAT = 10, E_BALL = 30, E_INFO = 31;   // E_INFO: a = scénář, b = zbývá s, c = skóre A, yaw = skóre B
    public static final int MAX_ENTS = 28, MAX_BOOMS = 10, MAX_NOTES = 8;
    /** Objekt hry v metrech od počátku hry (lat0, lon0): e, n, u = výška n. m.; úhly ve stupních; a, b, c = směr reflektoru / rezerva. */
    public static final class Ent { public int id, type; public float e, n, u, yaw, pitch, roll, ve, vn, vu, a, b, c; }
    /** Výbuch: hitR = poloměr, ve kterém zasáhne hráče (0 = jen efekt). */
    public static final class GBoom { public int id; public float e, n, u, size, hitR; }
    /** Stav honičky pro jednoho hráče (vidí ho, jak dlouho ne, stojí zablokovaný, výsledek kola). */
    public static final class Note { public long player; public int flags, out, outSeq; public float unseen, stopT, t; }
    public static final class Game {
        public long host; public String hostName = ""; public int kind, seq; public long seen;
        public double lat0, lon0;
        public final List<Ent> ents = new ArrayList<Ent>();
        public final List<GBoom> booms = new ArrayList<GBoom>();
        public final List<Note> notes = new ArrayList<Note>();
        public Note note(long player) { for (Note x : notes) if (x.player == player) return x; return null; }
    }
    static short ang(float deg) { float a = ((deg % 360) + 540) % 360 - 180; return (short) Math.round(a * 100); }
    public static byte[] packGame(String room, Game g) {
        byte[] nb = utf8(g.hostName, 24);
        int ne = Math.min(g.ents.size(), MAX_ENTS), nbm = Math.min(g.booms.size(), MAX_BOOMS), nn = Math.min(g.notes.size(), MAX_NOTES);
        ByteBuffer b = ByteBuffer.allocate(48 + nb.length + ne * 39 + nbm * 18 + nn * 23);
        b.putInt(GMAGIC).putInt(roomHash(room)).putLong(g.host).put((byte) g.kind).putInt(g.seq).putDouble(g.lat0).putDouble(g.lon0)
         .put((byte) ne).put((byte) nbm).put((byte) nn).put((byte) nb.length).put(nb);
        for (int i = 0; i < ne; i++) { Ent x = g.ents.get(i);
            b.putShort((short) x.id).put((byte) x.type).putFloat(x.e).putFloat(x.n).putFloat(x.u).putShort(ang(x.yaw)).putShort(ang(x.pitch)).putShort(ang(x.roll))
             .putFloat(x.ve).putFloat(x.vn).putFloat(x.vu).putShort((short) Math.round(clamp1(x.a) * 30000)).putShort((short) Math.round(clamp1(x.b) * 30000)).putShort((short) Math.round(clamp1(x.c) * 30000)); }
        for (int i = 0; i < nbm; i++) { GBoom x = g.booms.get(i);
            b.putShort((short) x.id).putFloat(x.e).putFloat(x.n).putFloat(x.u).putShort((short) Math.round(Math.min(3000, x.size) * 10)).putShort((short) Math.round(Math.min(3000, x.hitR) * 10)); }
        for (int i = 0; i < nn; i++) { Note x = g.notes.get(i);
            b.putLong(x.player).put((byte) x.flags).putFloat(x.unseen).putFloat(x.stopT).putFloat(x.t).put((byte) x.out).put((byte) x.outSeq); }
        byte[] out = new byte[b.position()]; System.arraycopy(b.array(), 0, out, 0, out.length); return out;
    }
    static float clamp1(float v) { return v < -1 ? -1 : v > 1 ? 1 : v; }
    public static Game unpackGame(byte[] d, int len, String room) {
        if (d == null) return null;
        len = Math.min(len, d.length);
        if (len < 48) return null;
        try {
            ByteBuffer b = ByteBuffer.wrap(d, 0, len);
            if (b.getInt() != GMAGIC || b.getInt() != roomHash(room)) return null;
            Game g = new Game(); g.host = b.getLong(); g.kind = b.get() & 0xFF; g.seq = b.getInt(); g.lat0 = b.getDouble(); g.lon0 = b.getDouble();
            int ne = b.get() & 0xFF, nbm = b.get() & 0xFF, nn = b.get() & 0xFF;
            String nm = str(b); if (nm == null) return null; g.hostName = nm;
            if (ne > MAX_ENTS || nbm > MAX_BOOMS || nn > MAX_NOTES || b.remaining() < ne * 39 + nbm * 18 + nn * 23) return null;
            if (Double.isNaN(g.lat0) || Math.abs(g.lat0) > 90 || Double.isNaN(g.lon0) || Math.abs(g.lon0) > 180) return null;
            for (int i = 0; i < ne; i++) { Ent x = new Ent();
                x.id = b.getShort() & 0xFFFF; x.type = b.get() & 0xFF; x.e = b.getFloat(); x.n = b.getFloat(); x.u = b.getFloat();
                x.yaw = b.getShort() / 100f; x.pitch = b.getShort() / 100f; x.roll = b.getShort() / 100f; x.ve = b.getFloat(); x.vn = b.getFloat(); x.vu = b.getFloat();
                x.a = b.getShort() / 30000f; x.b = b.getShort() / 30000f; x.c = b.getShort() / 30000f;
                if (!(Math.abs(x.e) < 1e6 && Math.abs(x.n) < 1e6 && Math.abs(x.u) < 1e5)) continue;
                g.ents.add(x); }
            for (int i = 0; i < nbm; i++) { GBoom x = new GBoom(); x.id = b.getShort() & 0xFFFF; x.e = b.getFloat(); x.n = b.getFloat(); x.u = b.getFloat(); x.size = b.getShort() / 10f; x.hitR = b.getShort() / 10f;
                if (Math.abs(x.e) < 1e6 && Math.abs(x.n) < 1e6) g.booms.add(x); }
            for (int i = 0; i < nn; i++) { Note x = new Note(); x.player = b.getLong(); x.flags = b.get() & 0xFF; x.unseen = b.getFloat(); x.stopT = b.getFloat(); x.t = b.getFloat(); x.out = b.get() & 0xFF; x.outSeq = b.get() & 0xFF; g.notes.add(x); }
            return g;
        } catch (java.nio.BufferUnderflowException e) { return null; }
    }
    /** Hráč hostiteli: cíl id sestřelen (reason 0) / narazil do mě (reason 1). */
    public static final class Kill { public long from, host; public int id, reason; public String name = ""; }
    public static byte[] packKill(String room, long from, String name, long host, int id, int reason) {
        byte[] nb = utf8(name, 24);
        ByteBuffer b = ByteBuffer.allocate(29 + nb.length);
        b.putInt(KMAGIC).putInt(roomHash(room)).putLong(from).putLong(host).putShort((short) id).put((byte) reason).put((byte) nb.length).put(nb);
        return b.array();
    }
    public static Kill unpackKill(byte[] d, int len, String room) {
        if (d == null || Math.min(len, d.length) < 28) return null;
        try {
            ByteBuffer b = ByteBuffer.wrap(d, 0, Math.min(len, d.length));
            if (b.getInt() != KMAGIC || b.getInt() != roomHash(room)) return null;
            Kill k = new Kill(); k.from = b.getLong(); k.host = b.getLong(); k.id = b.getShort() & 0xFFFF; k.reason = b.get() & 0xFF;
            String nm = str(b); k.name = nm == null ? "?" : nm; return k;
        } catch (java.nio.BufferUnderflowException e) { return null; }
    }

    private final Map<Long, Game> games = new HashMap<Long, Game>();
    private final List<Kill> kills = new ArrayList<Kill>();
    private final java.util.HashSet<Long> killSeen = new java.util.HashSet<Long>();
    /** Přijatá hra (cizí hostitel): uloží nejnovější stav. */
    public void acceptGame(Game g, long now) {
        if (g == null || g.host == id) return;
        synchronized (games) {
            long k = g.host * 4 + g.kind; Game q = games.get(k);
            if (q != null) { int ds = g.seq - q.seq; if (ds <= 0 && ds > -1000) return; }
            g.seen = now; games.put(k, g);
        }
    }
    /** Běžící hry ostatních (poslední stav, nejvýš 2 s starý). */
    public List<Game> games(long now) {
        List<Game> l = new ArrayList<Game>();
        synchronized (games) {
            java.util.Iterator<Game> it = games.values().iterator();
            while (it.hasNext()) { Game g = it.next(); if (now - g.seen > 2000) it.remove(); else l.add(g); }
        }
        return l;
    }
    public Game game(int kind, long now) { Game best = null; for (Game g : games(now)) if (g.kind == kind && (best == null || g.host < best.host)) best = g; return best; }
    public void acceptKill(Kill k) {
        if (k == null || k.host != id) return;
        synchronized (kills) {
            long key = (k.from * 31 + k.id) * 4 + k.reason;
            if (!killSeen.add(key)) return;                                         // posílá se 3×
            if (killSeen.size() > 4000) killSeen.clear();
            kills.add(k);
        }
    }
    /** Sestřely od ostatních hráčů (jen pro mě jako hostitele) – vybere a vyprázdní frontu. */
    public List<Kill> pollKills() { synchronized (kills) { List<Kill> l = new ArrayList<Kill>(kills); kills.clear(); return l; } }

    /** Příchozí stav → seznam hráčů (rychlost z posledních dvou paketů). */
    public void accept(Player p, long now) {
        if (p.id == id) return;                                                    // vlastní broadcast
        synchronized (peers) {
            Player q = peers.get(p.id);
            if (q == null) {
                if (peers.size() >= MAX_OTHERS) { dropOld(now); if (peers.size() >= MAX_OTHERS) return; }
                q = p; q.prevT = 0; peers.put(p.id, q);
            } else {
                int ds = p.seq - q.seq; if (ds <= 0 && ds > -1000) return;          // starý / zdvojený paket
                double dt = (now - q.seen) / 1000.0;
                if (dt > 0.02 && dt < 1.5) { q.vLat = (p.lat - q.lat) / dt; q.vLon = (p.lon - q.lon) / dt; q.vAlt = (p.alt - q.alt) / dt; }
                else { q.vLat = q.vLon = q.vAlt = 0; }
                q.pLat = q.lat; q.pLon = q.lon; q.pAlt = q.alt; q.prevT = q.seen;
                q.seq = p.seq; q.name = p.name; q.type = p.type; q.sub = p.sub;
                q.lat = p.lat; q.lon = p.lon; q.alt = p.alt; q.yaw = p.yaw; q.pitch = p.pitch; q.roll = p.roll; q.spd = p.spd; q.ip = p.ip;
                q.ve = p.ve; q.vn = p.vn; q.vu = p.vu; q.size = p.size; q.flags = p.flags;
            }
            q.seen = now;
        }
    }

    private void dropOld(long now) {
        java.util.Iterator<Player> it = peers.values().iterator();
        while (it.hasNext()) if (now - it.next().seen > TIMEOUT_MS) it.remove();
    }

    /** Hráči s polohou dopočtenou na čas now: {lat, lon, alt} v poli out (kopie, bezpečné z kreslení). */
    public List<Player> players(long now) {
        List<Player> l = new ArrayList<Player>();
        synchronized (peers) {
            dropOld(now);
            for (Player q : peers.values()) {
                Player c = new Player();
                double dt = Math.min(0.7, Math.max(0, (now - q.seen) / 1000.0));
                c.id = q.id; c.name = q.name; c.type = q.type; c.sub = q.sub; c.seen = q.seen; c.ip = q.ip;
                c.lat = q.lat + q.vLat * dt; c.lon = q.lon + q.vLon * dt; c.alt = q.alt + q.vAlt * dt;
                c.yaw = q.yaw; c.pitch = q.pitch; c.roll = q.roll; c.spd = q.spd;
                c.ve = q.ve; c.vn = q.vn; c.vu = q.vu; c.size = q.size; c.flags = q.flags;
                l.add(c);
            }
        }
        return l;
    }

    // ------------------------------------------------------------------ síť
    public synchronized void start(String name, String room) {
        this.name = name == null || name.trim().isEmpty() ? "Hráč" : name.trim();
        this.room = room == null ? "0000" : room.trim();
        if (on) return;
        try {
            DatagramSocket s = new DatagramSocket(null);
            s.setReuseAddress(true); s.setBroadcast(true); s.bind(new InetSocketAddress(PORT)); s.setSoTimeout(1000);
            sock = s; on = true; status = "čekám na hráče (místnost " + this.room + ")";
            rx = new Thread("multiplayer-rx") { public void run() { rxLoop(); } };
            rx.setDaemon(true); rx.start();
            tx = new Thread("multiplayer-tx") { public void run() { txLoop(); } };
            tx.setDaemon(true); tx.start();
        } catch (Exception e) { status = "nelze otevřít port " + PORT + ": " + e.getMessage(); on = false; }
    }

    public synchronized void stop() {
        on = false;
        if (sock != null) sock.close();
        sock = null;
        synchronized (peers) { peers.clear(); }
        synchronized (games) { games.clear(); }
        synchronized (kills) { kills.clear(); }
        synchronized (outLock) { gOut[0] = gOut[1] = gOut[2] = null; kOut.clear(); }
        status = "vypnuto";
    }

    private void rxLoop() {
        byte[] buf = new byte[4096];
        DatagramSocket s = sock;
        while (on && s != null && !s.isClosed()) {
            try {
                DatagramPacket dp = new DatagramPacket(buf, buf.length);
                s.receive(dp);
                int mg = dp.getLength() >= 4 ? ByteBuffer.wrap(dp.getData(), 0, 4).getInt() : 0;
                if (mg == GMAGIC) { Game g = unpackGame(dp.getData(), dp.getLength(), room); if (g == null) foreign++; else { rxCount++; acceptGame(g, System.currentTimeMillis()); } continue; }
                if (mg == KMAGIC) { Kill k = unpackKill(dp.getData(), dp.getLength(), room); if (k == null) foreign++; else { rxCount++; acceptKill(k); } continue; }
                Player p = unpack(dp.getData(), dp.getLength(), room);
                if (p == null) { foreign++; continue; }
                p.ip = dp.getAddress().getHostAddress();
                rxCount++;
                accept(p, System.currentTimeMillis());
            } catch (java.net.SocketTimeoutException e) { /* dál */ }
            catch (Exception e) { if (on) lastError = "příjem: " + e.getClass().getSimpleName() + " " + e.getMessage(); }
        }
    }

    /** Volá simulace každý snímek: jen uloží stav. Odesílá vlastní vlákno (Android zakazuje síť v hlavním vlákně). */
    public void send(long now, int type, int sub, double lat, double lon, double alt, double yaw, double pitch, double roll, double spd) {
        send(now, type, sub, lat, lon, alt, yaw, pitch, roll, spd, 0, 0, 0, 0, 0);
    }
    public void send(long now, int type, int sub, double lat, double lon, double alt, double yaw, double pitch, double roll, double spd, double ve, double vn, double vu, double size, int flags) {
        if (!on) return;
        synchronized (outLock) {
            oType = type; oSub = sub; oLat = lat; oLon = lon; oAlt = alt; oYaw = yaw; oPitch = pitch; oRoll = roll; oSpd = spd; oHave = true; oAt = now;
            oVe = ve; oVn = vn; oVu = vu; oSize = size; oFlags = flags;
        }
    }
    /** Hostitel: aktuální stav hry (honička / nálet) – vysílá se s každým paketem hráče; null = hra skončila. */
    public void setGame(int kind, Game g) {
        if (!on) return;
        byte[] d = null;
        if (g != null) { g.host = id; g.hostName = name; g.kind = kind; g.seq = ++gSeq; d = packGame(room, g); }
        int slot = kind == G_RAID ? 1 : kind == G_PARTY ? 2 : 0;
        synchronized (outLock) { gOut[slot] = d; gAt[slot] = System.currentTimeMillis(); }
    }
    /** Hráč: sestřel / náraz cíle id hostiteli (pošle se třikrát). */
    public void sendKill(long host, int tid, int reason) {
        if (!on) return;
        byte[] d = packKill(room, id, name, host, tid, reason);
        synchronized (outLock) { for (int i = 0; i < 3; i++) kOut.add(d); }
    }

    private final Object outLock = new Object();
    private int oType, oSub, oFlags; private double oLat, oLon, oAlt, oYaw, oPitch, oRoll, oSpd, oVe, oVn, oVu, oSize; private boolean oHave; private long oAt;
    private final byte[][] gOut = new byte[3][]; private final long[] gAt = new long[3]; private int gSeq;
    private final List<byte[]> kOut = new ArrayList<byte[]>();
    private Thread tx;
    public volatile String lastError = "";

    private void txLoop() {
        DatagramSocket s = sock;
        while (on && s != null && !s.isClosed()) {
            long now = System.currentTimeMillis();
            byte[] d = null; List<byte[]> extra = new ArrayList<byte[]>();
            synchronized (outLock) {
                if (oHave && now - oAt < 2000)                                        // stav z posledních 2 s (simulace běží)
                    d = pack(id, room, ++seq, name, oType, oSub, oLat, oLon, oAlt, (float) oYaw, (float) oPitch, (float) oRoll, (float) oSpd,
                             (float) oVe, (float) oVn, (float) oVu, (float) oSize, oFlags);
                for (int k = 0; k < 3; k++) if (gOut[k] != null && now - gAt[k] < 1500) extra.add(gOut[k]);   // hra: jen dokud ji simulace obnovuje
                if (!kOut.isEmpty()) { int n = Math.min(kOut.size(), 12); for (int i = 0; i < n; i++) extra.add(kOut.remove(0)); }
            }
            if (d != null || !extra.isEmpty()) {
                if (now - lastBc > 5000) { bcast = broadcasts(); lastBc = now; }
                boolean ok = false;
                List<byte[]> all = new ArrayList<byte[]>(); if (d != null) all.add(d); all.addAll(extra);
                for (byte[] x : all) for (InetAddress a : bcast) {
                    try { s.send(new DatagramPacket(x, x.length, a, PORT)); txCount++; ok = true; }
                    catch (Exception e) { lastError = "odeslání na " + a.getHostAddress() + ": " + e.getClass().getSimpleName() + " " + e.getMessage(); }
                }
                if (ok) lastError = "";
            }
            int n; synchronized (peers) { n = peers.size(); }
            status = d == null ? "vlastní stroj se neposílá (volná kamera)" : n == 0 ? "čekám na hráče (místnost " + room + ")" : (n + 1) + " hráči v místnosti " + room;
            try { Thread.sleep(1000 / HZ); } catch (InterruptedException e) { return; }
        }
    }

    /** Adresy pro broadcast: obecná + broadcast každé sítě (Wi-Fi, hotspot). */
    static List<InetAddress> broadcasts() {
        List<InetAddress> l = new ArrayList<InetAddress>();
        try {
            java.util.Enumeration<java.net.NetworkInterface> en = java.net.NetworkInterface.getNetworkInterfaces();
            while (en != null && en.hasMoreElements()) {
                java.net.NetworkInterface ni = en.nextElement();
                if (!ni.isUp() || ni.isLoopback()) continue;
                for (java.net.InterfaceAddress ia : ni.getInterfaceAddresses()) { InetAddress b = ia.getBroadcast(); if (b != null && !l.contains(b)) l.add(b); }
            }
        } catch (Exception ignored) { }
        try { InetAddress g = InetAddress.getByName("255.255.255.255"); if (!l.contains(g)) l.add(g); } catch (Exception ignored) { }
        return l;
    }

    // ------------------------------------------------------------------ souřadnice (Web Mercator z20 jako zbytek simulace)
    public static double[] latLonOfW20(double wx, double wy) {
        double n = 256.0 * (1 << 20);
        double lon = wx / n * 360 - 180, lat = Math.toDegrees(Math.atan(Math.sinh(Math.PI * (1 - 2 * wy / n))));
        return new double[] { lat, lon };
    }
}
