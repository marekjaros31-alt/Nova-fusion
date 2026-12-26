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
 */
public final class SimMulti {
    public static final int PORT = 4279, MAX_OTHERS = 4, TIMEOUT_MS = 4000, HZ = 15;
    static final int MAGIC = 0x4D504C31;                 // "MPL1"

    /** Stav hráče (příchozí). */
    public static final class Player {
        public long id; public String name = ""; public int type, sub;
        public double lat, lon, alt; public float yaw, pitch, roll, spd;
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
        byte[] nb; try { nb = name.getBytes("UTF-8"); } catch (java.io.UnsupportedEncodingException e) { nb = new byte[0]; }
        int nl = Math.min(nb.length, 24);
        while (nl > 0 && nl < nb.length && (nb[nl] & 0xC0) == 0x80) nl--;          // neusekni znak UTF-8 v půlce
        ByteBuffer b = ByteBuffer.allocate(60 + nl);
        b.putInt(MAGIC).putInt(roomHash(room)).putLong(id).putInt(seq).put((byte) type).put((byte) sub)
         .putDouble(lat).putDouble(lon).putFloat((float) alt).putFloat(yaw).putFloat(pitch).putFloat(roll).putFloat(spd).put((byte) nl).put(nb, 0, nl);
        byte[] out = new byte[b.position()]; System.arraycopy(b.array(), 0, out, 0, out.length); return out;
    }

    /** Rozbalí paket; null = cizí / vadný / jiná místnost. */
    public static Player unpack(byte[] d, int len, String room) {
        if (d == null) return null;
        len = Math.min(len, d.length);
        if (len < 59) return null;
        ByteBuffer b = ByteBuffer.wrap(d, 0, len);
        if (b.getInt() != MAGIC || b.getInt() != roomHash(room)) return null;
        Player p = new Player();
        p.id = b.getLong(); p.seq = b.getInt(); p.type = b.get() & 0xFF; p.sub = b.get() & 0xFF;
        p.lat = b.getDouble(); p.lon = b.getDouble(); p.alt = b.getFloat(); p.yaw = b.getFloat(); p.pitch = b.getFloat(); p.roll = b.getFloat(); p.spd = b.getFloat();
        int nl = b.get() & 0xFF;
        if (nl > b.remaining()) return null;
        byte[] nb = new byte[nl]; b.get(nb);
        try { p.name = new String(nb, "UTF-8"); } catch (java.io.UnsupportedEncodingException e) { p.name = "?"; }
        if (Double.isNaN(p.lat) || Double.isNaN(p.lon) || Math.abs(p.lat) > 90 || Math.abs(p.lon) > 180 || Double.isNaN(p.alt) || Math.abs(p.alt) > 100000) return null;
        return p;
    }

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
        status = "vypnuto";
    }

    private void rxLoop() {
        byte[] buf = new byte[256];
        DatagramSocket s = sock;
        while (on && s != null && !s.isClosed()) {
            try {
                DatagramPacket dp = new DatagramPacket(buf, buf.length);
                s.receive(dp);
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
        if (!on) return;
        synchronized (outLock) {
            oType = type; oSub = sub; oLat = lat; oLon = lon; oAlt = alt; oYaw = yaw; oPitch = pitch; oRoll = roll; oSpd = spd; oHave = true; oAt = now;
        }
    }

    private final Object outLock = new Object();
    private int oType, oSub; private double oLat, oLon, oAlt, oYaw, oPitch, oRoll, oSpd; private boolean oHave; private long oAt;
    private Thread tx;
    public volatile String lastError = "";

    private void txLoop() {
        DatagramSocket s = sock;
        while (on && s != null && !s.isClosed()) {
            long now = System.currentTimeMillis();
            byte[] d = null;
            synchronized (outLock) {
                if (oHave && now - oAt < 2000)                                        // stav z posledních 2 s (simulace běží)
                    d = pack(id, room, ++seq, name, oType, oSub, oLat, oLon, oAlt, (float) oYaw, (float) oPitch, (float) oRoll, (float) oSpd);
            }
            if (d != null) {
                if (now - lastBc > 5000) { bcast = broadcasts(); lastBc = now; }
                boolean ok = false;
                for (InetAddress a : bcast) {
                    try { s.send(new DatagramPacket(d, d.length, a, PORT)); txCount++; ok = true; }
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
