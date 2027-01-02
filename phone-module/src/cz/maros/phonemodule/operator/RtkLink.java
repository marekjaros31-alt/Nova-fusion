package cz.maros.phonemodule.operator;

import java.io.InputStream;
import java.io.OutputStream;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * RTK korekce v telefonu operatora:
 * - vstup: NTRIP caster (CZEPOS, RTK2go, vlastni) nebo primo TCP ze zakladnove stanice (ESP32 + LC29H(BS) jako most UART–TCP),
 * - dekodovani RTCM 3 (CRC24Q): typy a cetnost zprav, poloha zakladny (1005/1006), satelity a pasma zakladny (MSM),
 * - preposilani korekci do roveru (UDP nebo TCP – napr. ESP32 s LC29H(EA) na dronu),
 * - u TCP zakladny prikazy Quectel ($PQTM…) a jejich odpovedi (survey-in, pevna poloha, ulozeni).
 * Pro VRS posila casteru kazdych 10 s polohu (GGA). Ciste Java (bez Androidu).
 */
public class RtkLink {

    // ---- nastaveni
    public volatile boolean ntrip = true;
    public volatile String host = "", mount = "", user = "", pass = "";
    public volatile int port = 2101;
    public volatile String fwdHost = "";
    public volatile int fwdPort = 0;
    public volatile boolean fwdUdp = true;
    /** Preposilani do uzlu GNSS (gnss_node.h): prijimac "dev" na IP fwdHost, UDP 4217 v obalce MGC1 (zapis do UARTu roveru). "" = surove UDP/TCP. */
    public volatile String fwdNodeDev = "";
    /** Poloha pro GGA (VRS caster), NaN = neposilat. */
    public volatile double ggaLat = Double.NaN, ggaLon, ggaAlt;

    // ---- stav
    public volatile boolean running, connected;
    public volatile String status = "odpojeno", fwdStatus = "";
    public volatile long bytes, frames, crcErr, fwdBytes, fwdErr, connectedAt, lastDataAt;
    public volatile int stationId = -1;
    public volatile double baseLat = Double.NaN, baseLon, baseH, baseX, baseY, baseZ, antH = Double.NaN;
    public volatile long baseAt;
    /** Survey-in (PQTMSVINSTATUS): stav 0 neplatny, 1 probiha, 2 hotovo; pocet pozorovani, nastavena doba, presnost, ECEF. */
    public volatile int svinStatus = -1, svinObs, svinDur;
    public volatile double svinAcc = Double.NaN, svinX, svinY, svinZ;
    public volatile long svinAt;
    public volatile String cfgSvin = "", version = "";

    private final Map<Integer, long[]> msg = new TreeMap<Integer, long[]>();          // typ -> {pocet, posledni cas}
    private final Map<Integer, List<Long>> msgTimes = new HashMap<Integer, List<Long>>();
    private final Map<String, int[]> baseSats = new LinkedHashMap<String, int[]>();    // system -> {satelity, bitova maska pasem}
    private final List<String> log = new ArrayList<String>();
    private final long[] rateT = new long[32];
    private final long[] rateB = new long[32];
    private int rateI;

    private Thread th;
    private volatile Socket sock;
    private volatile OutputStream out;
    private DatagramSocket udp;
    private Socket fwdSock;
    private InetAddress fwdAddr;

    // ------------------------------------------------------------ rizeni

    public synchronized void start() {
        if (running) return;
        running = true;
        backoff = 2000;
        th = new Thread("rtk") { public void run() { loop(); } };
        th.setDaemon(true);
        th.start();
    }

    public synchronized void stop() {
        running = false;
        connected = false;
        status = "odpojeno";
        try { if (sock != null) sock.close(); } catch (Exception ignored) { }
        closeFwd();
        if (th != null) th.interrupt();                                       // cekani na dalsi pokus hned skonci
    }

    private volatile long backoff = 2000;

    /** Navrat do aplikace: po uspani telefonu byva spojeni mrtve – pripojit znovu hned, ne az po 30 s. */
    public synchronized void kick() {
        if (!running) return;
        backoff = 1000;
        if (connected && System.currentTimeMillis() - lastDataAt > 5000 && System.currentTimeMillis() - connectedAt > 5000) { try { if (sock != null) sock.close(); } catch (Exception ignored) { } }
        else if (!connected && th != null) th.interrupt();
    }

    private void loop() {
        while (running && Thread.currentThread() == th) {
            try {
                connect();
                backoff = 2000;
                read();
            } catch (Exception e) {
                if (!running || Thread.currentThread() != th) break;
                connected = false;
                status = "chyba: " + why(e) + " – znovu za " + backoff / 1000 + " s";
                addLog("! " + why(e));
            } finally {
                if (Thread.currentThread() == th) { try { if (sock != null) sock.close(); } catch (Exception ignored) { } sock = null; out = null; }
            }
            try { Thread.sleep(backoff); } catch (InterruptedException e) { continue; }   // kick() = zkusit hned, stop() = konec cyklu
            backoff = Math.min(30000, backoff * 2);
        }
        if (Thread.currentThread() == th) connected = false;
    }

    private static String why(Exception e) { return e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName(); }

    private void connect() throws Exception {
        if (host.length() == 0) throw new Exception("není zadán server");
        status = "připojuji " + host + ":" + port + "…";
        Socket s = new Socket();
        s.connect(new InetSocketAddress(host, port), 10000);
        if (!running || Thread.currentThread() != th) { s.close(); throw new Exception("zrušeno"); }
        s.setSoTimeout(30000);
        s.setTcpNoDelay(true);
        sock = s;
        out = s.getOutputStream();
        if (ntrip) {
            StringBuilder r = new StringBuilder();
            r.append("GET /").append(mount).append(" HTTP/1.0\r\n");
            r.append("User-Agent: NTRIP MAROS-Operator/1.0\r\n");
            r.append("Accept: */*\r\nConnection: close\r\n");
            if (user.length() > 0) r.append("Authorization: Basic ").append(b64((user + ":" + pass).getBytes("UTF-8"))).append("\r\n");
            r.append("\r\n");
            out.write(r.toString().getBytes("UTF-8"));
            out.flush();
            InputStream in = s.getInputStream();
            String first = line(in);
            if (first == null) throw new Exception("server neodpověděl");
            if (first.startsWith("SOURCETABLE")) throw new Exception("bod (mountpoint) „" + mount + "“ neexistuje – vyber ze seznamu");
            if (first.contains("401")) throw new Exception("špatné jméno nebo heslo");
            if (!first.contains("200")) throw new Exception("server: " + first);
            if (first.startsWith("HTTP")) { String h; while ((h = line(in)) != null && h.length() > 0) { } }   // NTRIP 2 hlavicky
            status = "NTRIP " + mount + " připojeno";
        } else status = "TCP základna připojena";
        connected = true;
        connectedAt = System.currentTimeMillis();
        addLog("připojeno " + host + ":" + port + (ntrip ? "/" + mount : ""));
    }

    private static String line(InputStream in) throws Exception {
        StringBuilder b = new StringBuilder();
        int c;
        while ((c = in.read()) >= 0) {
            if (c == '\n') return b.toString().trim();
            if (b.length() < 512) b.append((char) c);
        }
        return b.length() > 0 ? b.toString().trim() : null;
    }

    private void read() throws Exception {
        InputStream in = sock.getInputStream();
        byte[] buf = new byte[4096];
        long lastGga = 0;
        while (running) {
            long now = System.currentTimeMillis();
            if (ntrip && now - lastGga > 10000 && !Double.isNaN(ggaLat)) {       // VRS: poloha casteru
                lastGga = now;
                try { out.write((gga(ggaLat, ggaLon, ggaAlt, now) + "\r\n").getBytes("US-ASCII")); out.flush(); } catch (Exception ignored) { }
            }
            int n;
            try { n = in.read(buf); }
            catch (java.net.SocketTimeoutException te) { throw new Exception("žádná data 30 s"); }
            if (n < 0) throw new Exception("server ukončil spojení");
            if (n == 0) continue;
            bytes += n;
            lastDataAt = now;
            rate(now, n);
            forward(buf, n);
            feed(buf, n);
        }
    }

    // ------------------------------------------------------------ preposilani do roveru

    private void closeFwd() {
        try { if (udp != null) udp.close(); } catch (Exception ignored) { }
        try { if (fwdSock != null) fwdSock.close(); } catch (Exception ignored) { }
        udp = null; fwdSock = null; fwdAddr = null;
    }

    private void forward(byte[] b, int n) {
        if (fwdHost.length() == 0 || fwdPort <= 0 && fwdNodeDev.length() == 0) { fwdStatus = ""; return; }
        try {
            if (fwdNodeDev.length() > 0) {                                          // uzel GNSS: MGC1 op 1 (zapis do UARTu)
                if (udp == null) { udp = new DatagramSocket(); fwdAddr = InetAddress.getByName(fwdHost); }
                for (int o = 0; o < n; o += 1000) {
                    byte[] part = java.util.Arrays.copyOfRange(b, o, Math.min(n, o + 1000));
                    byte[] pk = cz.maros.phonemodule.GnssAid.packet(cz.maros.phonemodule.GnssAid.OP_WRITE, fwdNodeDev, part);
                    udp.send(new DatagramPacket(pk, pk.length, fwdAddr, 4217));
                }
                fwdBytes += n;
                fwdStatus = "uzel " + fwdHost + " / " + fwdNodeDev + " (UDP 4217)";
                return;
            }
            if (fwdUdp) {
                if (udp == null) { udp = new DatagramSocket(); fwdAddr = InetAddress.getByName(fwdHost); }
                for (int o = 0; o < n; o += 1400) udp.send(new DatagramPacket(b, o, Math.min(1400, n - o), fwdAddr, fwdPort));
            } else {
                if (fwdSock == null) { fwdSock = new Socket(); fwdSock.connect(new InetSocketAddress(fwdHost, fwdPort), 3000); fwdSock.setTcpNoDelay(true); }
                fwdSock.getOutputStream().write(b, 0, n);
            }
            fwdBytes += n;
            fwdStatus = (fwdUdp ? "UDP " : "TCP ") + fwdHost + ":" + fwdPort;
        } catch (Exception e) {
            fwdErr++;
            fwdStatus = "chyba přeposílání: " + e.getMessage();
            closeFwd();
        }
    }

    // ------------------------------------------------------------ prikazy zakladny (Quectel)

    /** NMEA kontrolni soucet. */
    public static String withChecksum(String body) {
        String b = body.startsWith("$") ? body.substring(1) : body;
        int star = b.indexOf('*');
        if (star >= 0) b = b.substring(0, star);
        int cs = 0;
        for (int i = 0; i < b.length(); i++) cs ^= b.charAt(i);
        return "$" + b + "*" + String.format(Locale.US, "%02X", cs);
    }

    /** Posle prikaz do zakladny (jen TCP rezim) na pozadi a v poradi; vysledek je v zaznamu. */
    public boolean send(String cmd) {
        if (ntrip || out == null || !connected) return false;
        final String c = withChecksum(cmd.trim());
        writer.execute(new Runnable() { public void run() {                      // sit nesmi bezet ve vlakne obrazovky (Android zapis odmitne)
            try {
                OutputStream o = out;
                if (o == null) throw new Exception("spojení se základnou se mezitím přerušilo");
                o.write((c + "\r\n").getBytes("US-ASCII")); o.flush();
                addLog("> " + c);
            } catch (Exception e) { addLog("! neodesláno " + c + ": " + why(e)); }
        } });
        return true;
    }

    private final java.util.concurrent.ExecutorService writer = java.util.concurrent.Executors.newSingleThreadExecutor(new java.util.concurrent.ThreadFactory() {
        public Thread newThread(Runnable r) { Thread t = new Thread(r, "rtk-cmd"); t.setDaemon(true); return t; } });

    /** GGA pro caster. */
    static String gga(double lat, double lon, double alt, long ms) {
        java.util.Calendar c = java.util.Calendar.getInstance(java.util.TimeZone.getTimeZone("UTC"));
        c.setTimeInMillis(ms);
        double al = Math.abs(lat), ao = Math.abs(lon);
        int dl = (int) al, dO = (int) ao;
        String body = String.format(Locale.US, "GPGGA,%02d%02d%02d.00,%02d%08.5f,%s,%03d%08.5f,%s,1,12,1.0,%.1f,M,0.0,M,,",
                c.get(java.util.Calendar.HOUR_OF_DAY), c.get(java.util.Calendar.MINUTE), c.get(java.util.Calendar.SECOND),
                dl, (al - dl) * 60, lat >= 0 ? "N" : "S", dO, (ao - dO) * 60, lon >= 0 ? "E" : "W", Double.isNaN(alt) ? 0 : alt);
        return withChecksum(body);
    }

    // ------------------------------------------------------------ dekodovani proudu (RTCM 3 + textove radky)

    private final byte[] fr = new byte[1100];
    private int fl = -1, need;
    private final StringBuilder txt = new StringBuilder();

    /** Bajty z vstupu: ramce RTCM3 (0xD3) a textove radky ($PQTM…, NMEA) od zakladny. */
    public void feed(byte[] b, int n) {
        for (int i = 0; i < n; i++) {
            int c = b[i] & 0xFF;
            if (fl < 0) {
                if (c == 0xD3) { fl = 0; fr[fl++] = (byte) c; need = 3; continue; }
                if (c == '\n' || c == '\r') { if (txt.length() > 0) { text(txt.toString()); txt.setLength(0); } }
                else if (c == '$' ) { txt.setLength(0); txt.append('$'); }
                else if (txt.length() > 0 && c >= 32 && c < 127 && txt.length() < 300) txt.append((char) c);
                continue;
            }
            fr[fl++] = (byte) c;
            if (fl == 3) {
                int len = ((fr[1] & 0x03) << 8) | (fr[2] & 0xFF);
                if ((fr[1] & 0xFC) != 0 || len > 1023) { fl = -1; continue; }   // neni ramec
                need = 3 + len + 3;
            }
            if (fl >= 3 && fl == need) {
                int len = need - 6;
                int crc = ((fr[need - 3] & 0xFF) << 16) | ((fr[need - 2] & 0xFF) << 8) | (fr[need - 1] & 0xFF);
                if (crc24(fr, need - 3) == crc) { frames++; frame(fr, 3, len); }
                else crcErr++;
                fl = -1;
            }
        }
    }

    static int crc24(byte[] b, int n) {
        int crc = 0;
        for (int i = 0; i < n; i++) {
            crc ^= (b[i] & 0xFF) << 16;
            for (int j = 0; j < 8; j++) { crc <<= 1; if ((crc & 0x1000000) != 0) crc ^= 0x1864CFB; }
        }
        return crc & 0xFFFFFF;
    }

    /** Bity (MSB napred) od pozice pos, delka len (do 64). */
    static long bits(byte[] b, int off, int pos, int len) {
        long v = 0;
        for (int i = 0; i < len; i++) {
            int p = pos + i;
            v = (v << 1) | ((b[off + (p >> 3)] >> (7 - (p & 7))) & 1);
        }
        return v;
    }

    static long sbits(byte[] b, int off, int pos, int len) {
        long v = bits(b, off, pos, len);
        if ((v & (1L << (len - 1))) != 0) v -= 1L << len;
        return v;
    }

    /** Efemeridy z korekci (1019/1020/1042/1045/1046) jako hex ramce – telefon operatora je posila modulu pro A-GNSS. */
    private final Map<String, String> eph = new LinkedHashMap<String, String>();
    public volatile int ephNew;

    /** Vezme nove efemeridy (hex ramce oddelene carkou) nebo null. */
    public String takeEph() {
        synchronized (eph) {
            if (ephNew == 0 || eph.isEmpty()) return null;
            ephNew = 0;
            StringBuilder sb = new StringBuilder();
            for (String h : eph.values()) sb.append(sb.length() > 0 ? "," : "").append(h);
            return sb.toString();
        }
    }

    public int ephCount() { synchronized (eph) { return eph.size(); } }

    private void frame(byte[] b, int off, int len) {
        if (len < 2) return;
        int type = (int) bits(b, off, 0, 12);
        if ((type == 1019 || type == 1020 || type == 1042 || type == 1045 || type == 1046) && len < 120) {
            StringBuilder h = new StringBuilder(len * 2 + 12);
            h.append(String.format(Locale.US, "D3%02X%02X", (len >> 8) & 3, len & 0xFF));
            for (int i = 0; i < len; i++) h.append(String.format(Locale.US, "%02X", b[off + i] & 0xFF));
            h.append("000000");                                            // CRC se u modulu nekontroluje (overen tady)
            synchronized (eph) { String k = type + "/" + bits(b, off, 12, 6); if (!h.toString().equals(eph.get(k))) { eph.put(k, h.toString()); ephNew++; } }
        }
        long now = System.currentTimeMillis();
        synchronized (msg) {
            long[] m = msg.get(type);
            if (m == null) { m = new long[2]; msg.put(type, m); }
            m[0]++; m[1] = now;
            List<Long> ts = msgTimes.get(type);
            if (ts == null) { ts = new ArrayList<Long>(); msgTimes.put(type, ts); }
            ts.add(now);
            while (!ts.isEmpty() && now - ts.get(0) > 10000) ts.remove(0);
        }
        if ((type == 1005 || type == 1006) && len >= 19) {
            stationId = (int) bits(b, off, 12, 12);
            double x = sbits(b, off, 34, 38) * 1e-4, y = sbits(b, off, 74, 38) * 1e-4, zz = sbits(b, off, 114, 38) * 1e-4;
            if (type == 1006 && len >= 21) antH = bits(b, off, 152, 16) * 1e-4;
            double[] g = ecefToGeo(x, y, zz);
            baseX = x; baseY = y; baseZ = zz; baseLat = g[0]; baseLon = g[1]; baseH = g[2]; baseAt = now;
        } else if (type >= 1071 && type <= 1137 && len >= 22) {      // MSM: satelity a signaly zakladny
            int grp = (type - 1071) / 10, sub = (type - 1071) % 10;
            if (sub > 6) return;
            String sys = grp == 0 ? "GPS" : grp == 1 ? "GLONASS" : grp == 2 ? "Galileo" : grp == 3 ? "SBAS" : grp == 4 ? "QZSS" : grp == 5 ? "BeiDou" : grp == 6 ? "NavIC" : null;
            if (sys == null) return;
            stationId = (int) bits(b, off, 12, 12);
            long satMask = bits(b, off, 73, 64);
            long sigMask = bits(b, off, 137, 32);
            int nSat = Long.bitCount(satMask);
            int bandMask = 0;
            for (int s = 1; s <= 32; s++) if ((sigMask & (1L << (32 - s))) != 0) bandMask |= 1 << bandOfSignal(sys, s);
            synchronized (baseSats) {
                int[] v = baseSats.get(sys);
                boolean multi = bits(b, off, 54, 1) == 1;          // dalsi zprava teze epochy
                if (v == null) { v = new int[3]; baseSats.put(sys, v); }
                v[0] = multi ? Math.max(v[0], nSat) : nSat; v[1] = bandMask; v[2] = sub + 1;   // MSM1..7
            }
        }
    }

    /** RTCM signal ID (1..32) -> index skupiny pasma GnssSky.BANDS. */
    static int bandOfSignal(String sys, int s) {
        if ("GLONASS".equals(sys)) return s <= 7 ? 0 : 1;
        if ("Galileo".equals(sys)) return s <= 7 ? 0 : s <= 13 ? 4 : s <= 17 ? 3 : s <= 21 ? 3 : s <= 24 ? 2 : 0;
        if ("BeiDou".equals(sys)) return s <= 7 ? 0 : s <= 13 ? 4 : s <= 17 ? 3 : s <= 24 ? 2 : 0;
        // GPS, QZSS, SBAS, NavIC
        return s <= 7 ? 0 : s <= 17 ? 1 : s <= 24 ? 2 : 0;
    }

    /**
     * $PQTMSVINSTATUS,<MsgVer>,<TOW>,<Valid>,<Res>,<Res>,<Obs>,<CfgDur>,<MeanX>,<MeanY>,<MeanZ>,<MeanAcc>
     * -> {valid, obs, dur, X, Y, Z, acc} nebo null. ECEF se hleda podle velikosti (3 pole za sebou, |r| ~ polomer Zeme),
     * takze funguje i pri jinem poctu rezervovanych poli; nesmyslna presnost (> 100 km) = NaN.
     */
    public static double[] parseSvin(String l) {
        if (l == null) return null;
        int st = l.indexOf("PQTMSVINSTATUS");
        if (st < 0) return null;
        String[] f = l.substring(st).split("\\*")[0].split(",", -1);
        double[] v = new double[f.length];
        for (int i = 0; i < f.length; i++) { try { v[i] = Double.parseDouble(f[i].trim()); } catch (Exception e) { v[i] = Double.NaN; } }
        if (f.length < 4) return null;
        int valid = Double.isNaN(v[3]) ? 0 : (int) v[3];
        for (int i = 4; i + 2 < f.length; i++) {
            double r = Math.sqrt(v[i] * v[i] + v[i + 1] * v[i + 1] + v[i + 2] * v[i + 2]);
            if (Double.isNaN(r) || r < 6.2e6 || r > 6.5e6) continue;
            double acc = i + 3 < f.length ? v[i + 3] : Double.NaN;
            if (!(acc >= 0 && acc < 1e5)) acc = Double.NaN;
            double dur = i >= 1 && !Double.isNaN(v[i - 1]) ? v[i - 1] : 0, obs = i >= 2 && !Double.isNaN(v[i - 2]) ? v[i - 2] : 0;
            return new double[] { valid, obs, dur, v[i], v[i + 1], v[i + 2], acc };
        }
        return new double[] { valid, 0, 0, 0, 0, 0, Double.NaN };           // jeste bez polohy (zacatek mereni)
    }

    private void text(String l) {
        if (l.startsWith("$PQTMSVINSTATUS")) {
            double[] q = parseSvin(l);
            if (q != null) {
                svinStatus = (int) q[0]; svinObs = (int) q[1]; svinDur = (int) q[2];
                svinX = q[3]; svinY = q[4]; svinZ = q[5]; svinAcc = q[6];
                svinAt = System.currentTimeMillis();
            }
            return;                                              // chodi kazdou sekundu – nezahlcovat zaznam
        }
        if (l.startsWith("$PQTMCFGSVIN,OK,")) cfgSvin = l.split("\\*")[0];
        if (l.startsWith("$PQTMVERNO")) version = l.split("\\*")[0].replace("$PQTMVERNO,", "");
        if (l.startsWith("$PQTM") || l.startsWith("$PAIR")) addLog("< " + l);
    }

    private void addLog(String s) {
        synchronized (log) {
            String t = String.format(Locale.US, "%tT ", System.currentTimeMillis());
            log.add(t + s);
            while (log.size() > 40) log.remove(0);
        }
    }

    // ------------------------------------------------------------ pro GUI

    public List<String> logCopy() { synchronized (log) { return new ArrayList<String>(log); } }

    /** {typ, pocet, Hz za poslednich 10 s, stari ms}. */
    public List<long[]> messages() {
        List<long[]> out = new ArrayList<long[]>();
        long now = System.currentTimeMillis();
        synchronized (msg) {
            for (Map.Entry<Integer, long[]> e : msg.entrySet()) {
                List<Long> ts = msgTimes.get(e.getKey());
                int n10 = 0;
                if (ts != null) for (long t : ts) if (now - t <= 10000) n10++;
                out.add(new long[] { e.getKey(), e.getValue()[0], n10 * 100 / 10, now - e.getValue()[1] });   // Hz x 100
            }
        }
        return out;
    }

    /** Satelity zakladny po systemech: {pocet, maska pasem, MSM typ}. */
    public Map<String, int[]> baseSats() { synchronized (baseSats) { return new LinkedHashMap<String, int[]>(baseSats); } }

    public static String msgName(int t) {
        if (t == 1005) return "poloha základny";
        if (t == 1006) return "poloha základny + výška antény";
        if (t == 1007 || t == 1008) return "anténa";
        if (t == 1033) return "přijímač a anténa";
        if (t == 1019) return "efemeridy GPS";
        if (t == 1020) return "efemeridy GLONASS";
        if (t == 1042) return "efemeridy BeiDou";
        if (t == 1045 || t == 1046) return "efemeridy Galileo";
        if (t == 1230) return "zpoždění GLONASS";
        if (t >= 1071 && t <= 1137) {
            String[] s = { "GPS", "GLONASS", "Galileo", "SBAS", "QZSS", "BeiDou", "NavIC" };
            int g = (t - 1071) / 10, m = (t - 1071) % 10 + 1;
            return g < s.length && m <= 7 ? s[g] + " MSM" + m : "MSM";
        }
        if (t >= 1001 && t <= 1004) return "GPS (starší RTCM)";
        if (t >= 1009 && t <= 1012) return "GLONASS (starší RTCM)";
        if (t >= 4000) return "proprietární";
        return "";
    }

    private void rate(long now, int n) {
        synchronized (rateT) { rateT[rateI] = now; rateB[rateI] = n; rateI = (rateI + 1) % rateT.length; }
    }

    /** Datovy tok [B/s] za poslednich 5 s. */
    public double bps() {
        long now = System.currentTimeMillis(), sum = 0;
        synchronized (rateT) { for (int i = 0; i < rateT.length; i++) if (now - rateT[i] <= 5000) sum += rateB[i]; }
        return sum / 5.0;
    }

    /** Seznam bodu (mountpointu) z casteru: {nazev, popis} – STR radky sourcetable. Blokujici, volat na pozadi. */
    public static List<String[]> sourcetable(String host, int port, String user, String pass) throws Exception {
        Socket s = new Socket();
        s.connect(new InetSocketAddress(host, port), 10000);
        s.setSoTimeout(15000);
        try {
            StringBuilder r = new StringBuilder("GET / HTTP/1.0\r\nUser-Agent: NTRIP MAROS-Operator/1.0\r\nAccept: */*\r\nConnection: close\r\n");
            if (user.length() > 0) r.append("Authorization: Basic ").append(b64((user + ":" + pass).getBytes("UTF-8"))).append("\r\n");
            r.append("\r\n");
            s.getOutputStream().write(r.toString().getBytes("UTF-8"));
            InputStream in = s.getInputStream();
            List<String[]> out = new ArrayList<String[]>();
            String l;
            int lines = 0;
            while ((l = line(in)) != null && lines++ < 5000) {
                if (l.startsWith("ENDSOURCETABLE")) break;
                if (!l.startsWith("STR;")) continue;
                String[] f = l.split(";", -1);
                if (f.length < 10) continue;
                // STR;mount;identifier;format;format-details;carrier;nav-system;network;country;lat;lon;...
                out.add(new String[] { f[1], f[2] + " · " + f[3] + " · " + f[6] + (f.length > 9 ? " · " + f[8] : ""), f.length > 10 ? f[9] : "", f.length > 10 ? f[10] : "" });
            }
            return out;
        } finally { s.close(); }
    }

    // ------------------------------------------------------------ geodezie

    public static double[] ecefToGeo(double x, double y, double z) {
        double a = 6378137.0, f = 1 / 298.257223563, e2 = f * (2 - f), b = a * (1 - f), ep2 = (a * a - b * b) / (b * b);
        double p = Math.hypot(x, y), th = Math.atan2(z * a, p * b);
        double lon = Math.atan2(y, x);
        double lat = Math.atan2(z + ep2 * b * Math.pow(Math.sin(th), 3), p - e2 * a * Math.pow(Math.cos(th), 3));
        double N = a / Math.sqrt(1 - e2 * Math.sin(lat) * Math.sin(lat));
        double h = p / Math.cos(lat) - N;
        return new double[] { Math.toDegrees(lat), Math.toDegrees(lon), h };
    }

    /** "49.4138100N, 16.5843300E", "49.41, 16.58", "49,41 16,58" -> {sirka, delka} nebo null. */
    public static double[] parseLatLon(String s) {
        if (s == null) return null;
        String t = s.trim().toUpperCase(Locale.ROOT).replaceAll("[NE°]", " ").trim();
        String[] p = t.contains(".") ? t.split("[,;\\s]+") : t.split(";\\s*|,\\s+|\\s+");
        if (p.length != 2) return null;
        try {
            double la = Double.parseDouble(p[0].replace(',', '.')), lo = Double.parseDouble(p[1].replace(',', '.'));
            return Math.abs(la) <= 90 && Math.abs(lo) <= 180 && (la != 0 || lo != 0) ? new double[] { la, lo } : null;
        } catch (NumberFormatException e) { return null; }
    }

    public static double[] geoToEcef(double lat, double lon, double h) {
        double a = 6378137.0, f = 1 / 298.257223563, e2 = f * (2 - f);
        double la = Math.toRadians(lat), lo = Math.toRadians(lon), N = a / Math.sqrt(1 - e2 * Math.sin(la) * Math.sin(la));
        return new double[] { (N + h) * Math.cos(la) * Math.cos(lo), (N + h) * Math.cos(la) * Math.sin(lo), (N * (1 - e2) + h) * Math.sin(la) };
    }

    private static final char[] B64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/".toCharArray();

    static String b64(byte[] d) {
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < d.length; i += 3) {
            int b = (d[i] & 0xFF) << 16 | (i + 1 < d.length ? (d[i + 1] & 0xFF) << 8 : 0) | (i + 2 < d.length ? d[i + 2] & 0xFF : 0);
            s.append(B64[b >> 18 & 63]).append(B64[b >> 12 & 63]).append(i + 1 < d.length ? B64[b >> 6 & 63] : '=').append(i + 2 < d.length ? B64[b & 63] : '=');
        }
        return s.toString();
    }
}
