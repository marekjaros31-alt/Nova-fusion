package cz.maros.phonemodule.operator;

import java.io.ByteArrayOutputStream;
import java.util.ArrayList;
import java.util.List;

/**
 * Minimální protobuf kodek pro klientské rozhraní Meshtastic (BLE / serial / TCP): zprávy ToRadio a FromRadio a jejich vnořené
 * MeshPacket / Data / User / NodeInfo / MyNodeInfo / Position / Channel. Zařízení dělá šifrování kanálu samo, takže přes klientské
 * rozhraní chodí decoded.payload v otevřené podobě (portnum TEXT_MESSAGE_APP = text). Čistá Java (host test MeshProtoTest).
 */
public final class MeshProto {
    public static final long BCAST = 0xFFFFFFFFL;
    public static final int PORT_TEXT = 1, PORT_POSITION = 3, PORT_NODEINFO = 4, PORT_ROUTING = 5, PORT_TELEMETRY = 67;

    // ------------------------------------------------------------ zapisovač
    public static final class W {
        final ByteArrayOutputStream o = new ByteArrayOutputStream();
        public void raw(int b) { o.write(b & 0xFF); }
        public void varint(long v) { while ((v & ~0x7FL) != 0) { raw((int) (v & 0x7F) | 0x80); v >>>= 7; } raw((int) v); }
        public void tag(int field, int wire) { varint(((long) field << 3) | wire); }
        public void vUint(int field, long v) { tag(field, 0); varint(v); }
        public void vBool(int field, boolean v) { tag(field, 0); varint(v ? 1 : 0); }
        public void fixed32(int field, int v) { tag(field, 5); for (int i = 0; i < 4; i++) raw(v >> (8 * i)); }
        public void bytes(int field, byte[] d) { tag(field, 2); varint(d.length); o.write(d, 0, d.length); }
        public void str(int field, String s) { try { bytes(field, s.getBytes("UTF-8")); } catch (Exception e) { bytes(field, new byte[0]); } }
        public void msg(int field, byte[] d) { bytes(field, d); }
        public byte[] out() { return o.toByteArray(); }
    }

    /** ToRadio{ want_config_id = id }. Spustí stažení konfigurace a uzlů ze zařízení. */
    public static byte[] wantConfig(int id) { W w = new W(); w.vUint(3, id & 0xFFFFFFFFL); return w.out(); }
    /** ToRadio{ heartbeat {} } – udržení spojení. */
    public static byte[] heartbeat() { W w = new W(); w.msg(7, new byte[0]); return w.out(); }
    /** ToRadio{ disconnect = true }. */
    public static byte[] disconnect() { W w = new W(); w.vBool(4, true); return w.out(); }

    /** ToRadio{ packet { to, channel, want_ack, id, decoded { portnum=TEXT, payload=text } } }. */
    public static byte[] textPacket(long to, int channel, String text, int id, boolean wantAck) {
        W data = new W(); data.vUint(1, PORT_TEXT);
        try { data.bytes(2, text.getBytes("UTF-8")); } catch (Exception e) { data.bytes(2, new byte[0]); }
        W pk = new W(); pk.fixed32(2, (int) to); if (channel != 0) pk.vUint(3, channel); pk.msg(4, data.out());
        pk.fixed32(6, id); if (wantAck) pk.vBool(10, true);
        W w = new W(); w.msg(1, pk.out()); return w.out();
    }

    // ------------------------------------------------------------ čtečka
    public static final class R {
        final byte[] b; int p, end;
        public R(byte[] d) { this(d, 0, d.length); }
        public R(byte[] d, int off, int len) { b = d; p = off; end = off + len; }
        public boolean has() { return p < end; }
        public long varint() { long r = 0; int s = 0; while (p < end) { int c = b[p++] & 0xFF; r |= (long) (c & 0x7F) << s; if ((c & 0x80) == 0) break; s += 7; } return r; }
        public int fixed32() { int r = 0; for (int i = 0; i < 4 && p < end; i++) r |= (b[p++] & 0xFF) << (8 * i); return r; }
        public byte[] bytes() { int n = (int) varint(); if (n < 0 || p + n > end) n = Math.max(0, end - p); byte[] o = new byte[n]; System.arraycopy(b, p, o, 0, n); p += n; return o; }
        public String str() { try { return new String(bytes(), "UTF-8"); } catch (Exception e) { return ""; } }
        public void skip(int wire) { if (wire == 0) varint(); else if (wire == 5) p += 4; else if (wire == 1) p += 8; else if (wire == 2) { int n = (int) varint(); p += n; } }
    }

    // ------------------------------------------------------------ výsledné typy
    public static final class User { public String id = "", longName = "", shortName = ""; public byte[] pub; }
    public static final class Pos { public int latI, lonI, alt; public long time; public boolean valid; }
    public static final class Node { public long num; public User user = new User(); public Pos pos = new Pos(); public float snr; public long lastHeard; public int hops = -1; public boolean hasUser, hasPos; }
    public static final class Data { public int portnum; public byte[] payload = new byte[0]; public long requestId; }
    public static final class Packet { public long from, to, id, rxTime, requestId; public int channel, rxRssi, hopLimit, hopStart; public float rxSnr; public Data data; public boolean hasData; public int portnum; }
    public static final class Chan { public int index; public String name = ""; }
    /** Rozložená FromRadio: nastaveno je právě jedno pole (oneof). */
    public static final class FromRadio { public Packet packet; public Node nodeInfo; public long myNum = -1; public int configCompleteId = -1; public Chan channel; }

    public static User parseUser(byte[] d, int off, int len) {
        User u = new User(); R r = new R(d, off, len);
        while (r.has()) { long t = r.varint(); int f = (int) (t >>> 3), w = (int) (t & 7);
            if (f == 1 && w == 2) u.id = r.str(); else if (f == 2 && w == 2) u.longName = r.str(); else if (f == 3 && w == 2) u.shortName = r.str();
            else if (f == 8 && w == 2) u.pub = r.bytes(); else r.skip(w); }
        return u;
    }
    public static Pos parsePos(byte[] d, int off, int len) {
        Pos s = new Pos(); R r = new R(d, off, len);
        while (r.has()) { long t = r.varint(); int f = (int) (t >>> 3), w = (int) (t & 7);
            if (f == 1 && w == 5) { s.latI = r.fixed32(); s.valid = true; } else if (f == 2 && w == 5) s.lonI = r.fixed32();
            else if (f == 3 && w == 0) s.alt = (int) r.varint(); else if (f == 4 && w == 5) s.time = r.fixed32() & 0xFFFFFFFFL; else r.skip(w); }
        return s;
    }
    public static Node parseNode(byte[] d, int off, int len) {
        Node n = new Node(); R r = new R(d, off, len);
        while (r.has()) { long t = r.varint(); int f = (int) (t >>> 3), w = (int) (t & 7);
            if (f == 1 && w == 0) n.num = r.varint();
            else if (f == 2 && w == 2) { byte[] e = r.bytes(); n.user = parseUser(e, 0, e.length); n.hasUser = true; }
            else if (f == 3 && w == 2) { byte[] e = r.bytes(); n.pos = parsePos(e, 0, e.length); n.hasPos = n.pos.valid; }
            else if (f == 4 && w == 5) n.snr = Float.intBitsToFloat(r.fixed32());
            else if (f == 5 && w == 5) n.lastHeard = r.fixed32() & 0xFFFFFFFFL;
            else if (f == 9 && w == 0) n.hops = (int) r.varint(); else r.skip(w); }
        return n;
    }
    public static Data parseData(byte[] d, int off, int len) {
        Data x = new Data(); R r = new R(d, off, len);
        while (r.has()) { long t = r.varint(); int f = (int) (t >>> 3), w = (int) (t & 7);
            if (f == 1 && w == 0) x.portnum = (int) r.varint(); else if (f == 2 && w == 2) x.payload = r.bytes();
            else if (f == 6 && w == 5) x.requestId = r.fixed32() & 0xFFFFFFFFL; else r.skip(w); }
        return x;
    }
    public static Packet parsePacket(byte[] d, int off, int len) {
        Packet p = new Packet(); R r = new R(d, off, len);
        while (r.has()) { long t = r.varint(); int f = (int) (t >>> 3), w = (int) (t & 7);
            if (f == 1 && w == 5) p.from = r.fixed32() & 0xFFFFFFFFL; else if (f == 2 && w == 5) p.to = r.fixed32() & 0xFFFFFFFFL;
            else if (f == 3 && w == 0) p.channel = (int) r.varint();
            else if (f == 4 && w == 2) { byte[] e = r.bytes(); p.data = parseData(e, 0, e.length); p.hasData = true; p.portnum = p.data.portnum; p.requestId = p.data.requestId; }
            else if (f == 5 && w == 2) r.bytes();    // encrypted (přes klientské rozhraní nemá nastat)
            else if (f == 6 && w == 5) p.id = r.fixed32() & 0xFFFFFFFFL; else if (f == 7 && w == 5) p.rxTime = r.fixed32() & 0xFFFFFFFFL;
            else if (f == 8 && w == 5) p.rxSnr = Float.intBitsToFloat(r.fixed32()); else if (f == 9 && w == 0) p.hopLimit = (int) r.varint();
            else if (f == 12 && w == 0) p.rxRssi = (int) (int) r.varint(); else if (f == 15 && w == 0) p.hopStart = (int) r.varint(); else r.skip(w); }
        return p;
    }
    public static Chan parseChan(byte[] d, int off, int len) {
        Chan c = new Chan(); R r = new R(d, off, len);
        while (r.has()) { long t = r.varint(); int f = (int) (t >>> 3), w = (int) (t & 7);
            if (f == 1 && w == 0) c.index = (int) r.varint();
            else if (f == 2 && w == 2) { byte[] e = r.bytes(); R rs = new R(e); while (rs.has()) { long tt = rs.varint(); int ff = (int) (tt >>> 3), ww = (int) (tt & 7); if (ff == 3 && ww == 2) c.name = rs.str(); else rs.skip(ww); } }
            else r.skip(w); }
        return c;
    }
    /** Rozbalí jednu FromRadio. */
    public static FromRadio parseFromRadio(byte[] d) {
        FromRadio fr = new FromRadio(); R r = new R(d);
        while (r.has()) { long t = r.varint(); int f = (int) (t >>> 3), w = (int) (t & 7);
            if (f == 2 && w == 2) { byte[] e = r.bytes(); fr.packet = parsePacket(e, 0, e.length); }
            else if (f == 3 && w == 2) { byte[] e = r.bytes(); fr.myNum = parseMyNum(e); }
            else if (f == 4 && w == 2) { byte[] e = r.bytes(); fr.nodeInfo = parseNode(e, 0, e.length); }
            else if (f == 7 && w == 0) fr.configCompleteId = (int) r.varint();
            else if (f == 10 && w == 2) { byte[] e = r.bytes(); fr.channel = parseChan(e, 0, e.length); }
            else r.skip(w); }
        return fr;
    }
    static long parseMyNum(byte[] d) { R r = new R(d); while (r.has()) { long t = r.varint(); int f = (int) (t >>> 3), w = (int) (t & 7); if (f == 1 && w == 0) return r.varint(); r.skip(w); } return -1; }

    public static String nodeId(long num) { return String.format("!%08x", num & 0xFFFFFFFFL); }
    public static List<byte[]> none() { return new ArrayList<byte[]>(); }
}
