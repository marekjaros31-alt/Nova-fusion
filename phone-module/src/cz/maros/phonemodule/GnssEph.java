package cz.maros.phonemodule;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Mistni nahrada placene sluzby drah (efemerid) pro A-GNSS.
 * Zdroje: zakladna (RTCM z LC29H(BS) pres uzel GNSS, UDP 4218 "MEP1") a NTRIP/TCP v telefonu operatora (posila na /api/gnss/eph).
 * GPS (RTCM 1019) se prevadi na UBX-MGA-GPS-EPH pro u-bloxy (M8/M9/M10) – stejna data, jaka by dala placena sluzba,
 * jen z vlastni zakladny. Ostatni systemy (1020 GLONASS, 1042 BeiDou, 1045/1046 Galileo) se zatim jen pocitaji a zobrazuji.
 * Mezipamet v souboru (plati ~4 h). Ciste Java (testovano na PC).
 */
public final class GnssEph {

    /** Jedna efemerida GPS z RTCM 1019 (surove hodnoty v jednotkach ICD). */
    public static final class Gps {
        public int sv, week10, ura, iode, iodc, toc, toe, health, fit;
        public long idot, af2, af1, af0, crs, dn, m0, cuc, e, cus, sqrtA, cic, omega0, cis, i0, crc, omega, omegaDot, tgd;
        public String src = "";
        public long rxUtc;                     // kdy prisla (UTC ms)
    }

    public static final String SRC_BASE = "base", SRC_NTRIP = "ntrip", SRC_CACHE = "cache";

    private final Map<Integer, Gps> gps = new TreeMap<Integer, Gps>();
    /** Ostatni systemy: "typ/druzice" -> {cas UTC ms}, a podle zdroje. */
    private final Map<String, long[]> other = new LinkedHashMap<String, long[]>();
    private final Map<String, long[]> srcStat = new LinkedHashMap<String, long[]>();   // zdroj -> {pocet zprav, posledni UTC ms}
    private final Map<String, String> srcName = new LinkedHashMap<String, String>();   // zdroj -> popis (napr. jmeno uzlu)
    private final File file;
    private long savedAt;

    public GnssEph(File f) { file = f; load(); }

    // ------------------------------------------------------------ bity RTCM

    static long bits(byte[] b, int off, int pos, int len) {
        long v = 0;
        for (int i = 0; i < len; i++) { int p = pos + i; v = (v << 1) | ((b[off + (p >> 3)] >> (7 - (p & 7))) & 1); }
        return v;
    }

    static long sbits(byte[] b, int off, int pos, int len) {
        long v = bits(b, off, pos, len);
        if ((v & (1L << (len - 1))) != 0) v -= 1L << len;
        return v;
    }

    /** Zprava RTCM (jen data bez hlavicky D3 a CRC) ze zdroje; true = efemerida ulozena. */
    public synchronized boolean ingest(byte[] p, int off, int len, String src, String name, long utcMs) {
        if (len < 3) return false;
        int type = (int) bits(p, off, 0, 12);
        if (type != 1019 && type != 1020 && type != 1042 && type != 1045 && type != 1046) return false;
        long[] st = srcStat.get(src);
        if (st == null) { st = new long[2]; srcStat.put(src, st); }
        st[0]++; st[1] = utcMs;
        if (name != null && name.length() > 0) srcName.put(src, name);
        if (type == 1019) {
            if (len < 61) return false;
            Gps g = parse1019(p, off);
            if (g.sv < 1 || g.sv > 32) return false;
            g.src = src; g.rxUtc = utcMs;
            gps.put(g.sv, g);
        } else {
            int sv = (int) bits(p, off, 12, 6);
            other.put(type + "/" + sv + "/" + src, new long[] { utcMs });
        }
        if (utcMs - savedAt > 60000) { savedAt = utcMs; save(); }
        return true;
    }

    /** Cely ramec RTCM (D3 len len ... CRC). */
    public boolean ingestFrame(byte[] f, int off, int n, String src, String name, long utcMs) {
        if (n < 6 || (f[off] & 0xFF) != 0xD3) return false;
        int len = ((f[off + 1] & 3) << 8) | (f[off + 2] & 0xFF);
        if (len + 6 > n) return false;
        return ingest(f, off + 3, len, src, name, utcMs);
    }

    /** Paket "MEP1" ze zakladny (UDP 4218): delka jmena, jmeno, pocet, [delka u8 | ramec]. Vraci pocet efemerid. */
    public int ingestMep(byte[] b, int n, long utcMs) {
        if (n < 6 || b[0] != 'M' || b[1] != 'E' || b[2] != 'P' || b[3] != '1') return -1;
        int nl = b[4] & 0xFF, k = 5 + nl;
        if (k >= n) return -1;
        String name;
        try { name = new String(b, 5, nl, "UTF-8"); } catch (Exception e) { name = "?"; }
        int cnt = b[k++] & 0xFF, ok = 0;
        for (int i = 0; i < cnt && k < n; i++) {
            int fl = b[k++] & 0xFF;
            if (k + fl > n) break;
            if (ingestFrame(b, k, fl, SRC_BASE, name, utcMs)) ok++;
            k += fl;
        }
        return ok;
    }

    static Gps parse1019(byte[] p, int o) {
        Gps g = new Gps();
        int i = 12;
        g.sv = (int) bits(p, o, i, 6); i += 6;
        g.week10 = (int) bits(p, o, i, 10); i += 10;
        g.ura = (int) bits(p, o, i, 4); i += 4;
        i += 2;                                                     // kod na L2
        g.idot = sbits(p, o, i, 14); i += 14;
        g.iode = (int) bits(p, o, i, 8); i += 8;
        g.toc = (int) bits(p, o, i, 16); i += 16;
        g.af2 = sbits(p, o, i, 8); i += 8;
        g.af1 = sbits(p, o, i, 16); i += 16;
        g.af0 = sbits(p, o, i, 22); i += 22;
        g.iodc = (int) bits(p, o, i, 10); i += 10;
        g.crs = sbits(p, o, i, 16); i += 16;
        g.dn = sbits(p, o, i, 16); i += 16;
        g.m0 = sbits(p, o, i, 32); i += 32;
        g.cuc = sbits(p, o, i, 16); i += 16;
        g.e = bits(p, o, i, 32); i += 32;
        g.cus = sbits(p, o, i, 16); i += 16;
        g.sqrtA = bits(p, o, i, 32); i += 32;
        g.toe = (int) bits(p, o, i, 16); i += 16;
        g.cic = sbits(p, o, i, 16); i += 16;
        g.omega0 = sbits(p, o, i, 32); i += 32;
        g.cis = sbits(p, o, i, 16); i += 16;
        g.i0 = sbits(p, o, i, 32); i += 32;
        g.crc = sbits(p, o, i, 16); i += 16;
        g.omega = sbits(p, o, i, 32); i += 32;
        g.omegaDot = sbits(p, o, i, 24); i += 24;
        g.tgd = sbits(p, o, i, 8); i += 8;
        g.health = (int) bits(p, o, i, 6); i += 6;
        i += 1;                                                     // L2P
        g.fit = (int) bits(p, o, i, 1);
        return g;
    }

    // ------------------------------------------------------------ platnost

    static final long GPS_EPOCH_MS = 315964800000L, WEEK_S = 604800L;
    static final int LEAP = 18;

    /** Cas GPS [s] k toe efemeridy (z 10bit tydne nejblize k aktualnimu casu). */
    static double toeGps(Gps g, long utcMs) {
        double now = (utcMs - GPS_EPOCH_MS) / 1000.0 + LEAP;
        long wk = (long) Math.floor(now / WEEK_S);
        long full = wk - ((wk - g.week10) % 1024 + 1024) % 1024;      // tyden efemeridy (<= aktualni, shodny mod 1024)
        if (wk - full > 512) full += 1024;
        return full * WEEK_S + g.toe * 16.0 - now;                   // + = toe v budoucnu
    }

    /** Pouzitelna = zdrava a toe do +-4 h od ted (plati ~2 h kolem toe, po 4 h uz neposilat). */
    public static boolean valid(Gps g, long utcMs) {
        if (g.health != 0) return false;
        double d = toeGps(g, utcMs);
        return d > -4 * 3600 && d < 4 * 3600;
    }

    /** Platne GPS efemeridy z povolenych zdroju (src null = vsechny). */
    public synchronized List<Gps> validGps(long utcMs, String only) {
        List<Gps> l = new ArrayList<Gps>();
        for (Gps g : gps.values()) if (valid(g, utcMs) && (only == null || only.equals(g.src))) l.add(g);
        return l;
    }

    // ------------------------------------------------------------ UBX-MGA-GPS-EPH (68 B)

    private static void put(byte[] b, int o, long v, int n) { for (int i = 0; i < n; i++) b[o + i] = (byte) (v >> (8 * i)); }

    public static byte[] ubxEph(Gps g) {
        byte[] p = new byte[68];
        p[0] = 0x01; p[1] = 0; p[2] = (byte) g.sv;
        p[4] = (byte) g.fit; p[5] = (byte) g.ura; p[6] = (byte) g.health; p[7] = (byte) g.tgd;
        put(p, 8, g.iodc, 2); put(p, 10, g.toc, 2);
        p[13] = (byte) g.af2; put(p, 14, g.af1, 2); put(p, 16, g.af0, 4);
        put(p, 20, g.crs, 2); put(p, 22, g.dn, 2); put(p, 24, g.m0, 4); put(p, 28, g.cuc, 2); put(p, 30, g.cus, 2);
        put(p, 32, g.e, 4); put(p, 36, g.sqrtA, 4); put(p, 40, g.toe, 2); put(p, 42, g.cic, 2); put(p, 44, g.omega0, 4);
        put(p, 48, g.cis, 2); put(p, 50, g.crc, 2); put(p, 52, g.i0, 4); put(p, 56, g.omega, 4); put(p, 60, g.omegaDot, 4);
        put(p, 64, g.idot, 2);
        return GnssAid.ubx(0x13, 0x00, p);
    }

    /** Vsechny zpravy za sebou (nejvys max druzic, aby se vesly do paketu uzlu). */
    public static byte[] ubxEphAll(List<Gps> l, int max) {
        java.io.ByteArrayOutputStream o = new java.io.ByteArrayOutputStream();
        int k = 0;
        for (Gps g : l) { if (k++ >= max) break; byte[] b = ubxEph(g); o.write(b, 0, b.length); }
        return o.toByteArray();
    }

    // ------------------------------------------------------------ stav pro aplikaci

    public synchronized JSONObject json(long utcMs) {
        JSONObject o = new JSONObject();
        try {
            int vb = 0, vn = 0, vc = 0;
            long newest = 0;
            JSONArray sv = new JSONArray();
            for (Gps g : gps.values()) {
                boolean v = valid(g, utcMs);
                if (v) { if (SRC_BASE.equals(g.src)) vb++; else if (SRC_NTRIP.equals(g.src)) vn++; else vc++; sv.put(g.sv); }
                newest = Math.max(newest, g.rxUtc);
            }
            o.put("gpsValid", sv.length()); o.put("gpsSv", sv);
            o.put("gpsBase", vb); o.put("gpsNtrip", vn); o.put("gpsCache", vc);
            o.put("newestAgo", newest == 0 ? -1 : utcMs - newest);
            JSONObject oth = new JSONObject();
            int[] cnt = new int[4];
            for (Map.Entry<String, long[]> e : other.entrySet()) {
                if (utcMs - e.getValue()[0] > 4 * 3600000L) continue;
                String t = e.getKey().substring(0, 4);
                int k = t.equals("1020") ? 0 : t.equals("1042") ? 1 : 2;
                cnt[k]++;
            }
            oth.put("glo", cnt[0]); oth.put("bds", cnt[1]); oth.put("gal", cnt[2]);
            o.put("other", oth);
            JSONObject src = new JSONObject();
            for (Map.Entry<String, long[]> e : srcStat.entrySet()) {
                JSONObject s = new JSONObject();
                s.put("msgs", e.getValue()[0]); s.put("ago", utcMs - e.getValue()[1]);
                if (srcName.containsKey(e.getKey())) s.put("name", srcName.get(e.getKey()));
                src.put(e.getKey(), s);
            }
            o.put("sources", src);
        } catch (Exception ignored) { }
        return o;
    }

    // ------------------------------------------------------------ mezipamet

    private void save() {
        if (file == null) return;
        try {
            JSONArray a = new JSONArray();
            for (Gps g : gps.values()) {
                JSONArray r = new JSONArray();
                long[] v = { g.sv, g.week10, g.ura, g.iode, g.iodc, g.toc, g.toe, g.health, g.fit, g.idot, g.af2, g.af1, g.af0, g.crs, g.dn, g.m0, g.cuc, g.e,
                        g.cus, g.sqrtA, g.cic, g.omega0, g.cis, g.i0, g.crc, g.omega, g.omegaDot, g.tgd, g.rxUtc };
                for (long x : v) r.put(x);
                a.put(r);
            }
            FileOutputStream o = new FileOutputStream(file);
            o.write(a.toString().getBytes("UTF-8"));
            o.close();
        } catch (Exception ignored) { }
    }

    private void load() {
        if (file == null || !file.exists()) return;
        try {
            FileInputStream in = new FileInputStream(file);
            byte[] b = new byte[(int) Math.min(200000, file.length())];
            int n = 0, k;
            while (n < b.length && (k = in.read(b, n, b.length - n)) > 0) n += k;
            in.close();
            JSONArray a = new JSONArray(new String(b, 0, n, "UTF-8"));
            for (int i = 0; i < a.length(); i++) {
                JSONArray r = a.getJSONArray(i);
                Gps g = new Gps();
                int j = 0;
                g.sv = r.getInt(j++); g.week10 = r.getInt(j++); g.ura = r.getInt(j++); g.iode = r.getInt(j++); g.iodc = r.getInt(j++); g.toc = r.getInt(j++);
                g.toe = r.getInt(j++); g.health = r.getInt(j++); g.fit = r.getInt(j++);
                g.idot = r.getLong(j++); g.af2 = r.getLong(j++); g.af1 = r.getLong(j++); g.af0 = r.getLong(j++); g.crs = r.getLong(j++); g.dn = r.getLong(j++);
                g.m0 = r.getLong(j++); g.cuc = r.getLong(j++); g.e = r.getLong(j++); g.cus = r.getLong(j++); g.sqrtA = r.getLong(j++); g.cic = r.getLong(j++);
                g.omega0 = r.getLong(j++); g.cis = r.getLong(j++); g.i0 = r.getLong(j++); g.crc = r.getLong(j++); g.omega = r.getLong(j++);
                g.omegaDot = r.getLong(j++); g.tgd = r.getLong(j++); g.rxUtc = r.getLong(j++);
                g.src = SRC_CACHE;
                gps.put(g.sv, g);
            }
        } catch (Exception ignored) { }
    }

    public static String srcLabel(String s) {
        return SRC_BASE.equals(s) ? "základna (RTCM)" : SRC_NTRIP.equals(s) ? "NTRIP přes operátora" : SRC_CACHE.equals(s) ? "uložené" : s;
    }

    static String fmt(double v) { return String.format(Locale.US, "%.0f", v); }
}
