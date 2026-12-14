package cz.maros.phonemodule;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Diagnostika GNSS: viditelne satelity po systemech a pasmech, kvalita fixu (vc. RTK), HDOP, stari korekci.
 * Zdroje: Android GnssStatus (7+, s frekvenci nosne 8+), stary GpsStatus (2.3–6, jen PRN), NMEA GSV/GSA/GGA
 * (externi prijimace, RTK – signal ID NMEA 4.10 urcuje pasmo). Ciste Java, vlaknove bezpecne.
 */
public class GnssSky {

    public static final String[] SYS = { "GPS", "GLONASS", "Galileo", "BeiDou", "QZSS", "NavIC", "SBAS" };
    /** Skupiny pasem pro tabulku. */
    public static final String[] BANDS = { "L1/E1/B1", "L2/G2", "L5/E5a/B2a", "E5b/B2", "E6/B3/L6" };

    public static final class Sv {
        public String sys, band;
        public int id;
        public float cn0, el = Float.NaN, az = Float.NaN;
        public boolean used;
        long t;
        boolean nmea;
    }

    private final Map<String, Sv> sv = new HashMap<String, Sv>();
    private final Map<String, Set<Integer>> usedNmea = new HashMap<String, Set<Integer>>();
    private final Map<String, Long> usedAt = new HashMap<String, Long>();
    /** GGA: kvalita fixu (0 zadny, 1 GPS, 2 DGPS, 4 RTK fix, 5 RTK float, 6 odhad), satelity, HDOP, stari korekci [s], ID zakladny. */
    public volatile int quality = -1, numSv = -1;
    public volatile double hdop = Double.NaN, diffAge = Double.NaN;
    public volatile String refId = "";
    public volatile long ggaAt;
    public volatile String source = "";

    public static String qualityName(int q) {
        switch (q) {
            case 0: return "bez fixu";
            case 1: return "GPS";
            case 2: return "DGPS";
            case 3: return "PPS";
            case 4: return "RTK FIX";
            case 5: return "RTK FLOAT";
            case 6: return "odhad";
            default: return "?";
        }
    }

    /** Skupina pasma z frekvence nosne [Hz]. */
    public static String bandOf(double hz) {
        double m = hz / 1e6;
        if (Double.isNaN(m) || m <= 0) return BANDS[0];
        if (m > 1555 && m < 1610) return BANDS[0];          // L1, E1, B1I, B1C, G1
        if (m > 1235 && m < 1255 || Math.abs(m - 1227.6) < 3) return BANDS[1];   // L2, G2
        if (m > 1170 && m < 1182) return BANDS[2];          // L5, E5a, B2a
        if (m > 1200 && m < 1215) return BANDS[3];          // E5b, B2I, B2b
        if (m > 1260 && m < 1290) return BANDS[4];          // E6, B3, L6
        return BANDS[0];
    }

    /** Android GnssStatus.CONSTELLATION_*: 1 GPS, 2 SBAS, 3 GLONASS, 4 QZSS, 5 BeiDou, 6 Galileo, 7 IRNSS. */
    public static String sysOfAndroid(int c) {
        switch (c) {
            case 1: return "GPS";
            case 2: return "SBAS";
            case 3: return "GLONASS";
            case 4: return "QZSS";
            case 5: return "BeiDou";
            case 6: return "Galileo";
            case 7: return "NavIC";
            default: return "?";
        }
    }

    /** System podle PRN (stary GpsStatus / smisene NMEA). */
    public static String sysOfPrn(int p) {
        if (p >= 1 && p <= 32) return "GPS";
        if (p >= 33 && p <= 64 || p >= 120 && p <= 158) return "SBAS";
        if (p >= 65 && p <= 96) return "GLONASS";
        if (p >= 193 && p <= 202) return "QZSS";
        if (p >= 201 && p <= 263 || p >= 401 && p <= 437) return "BeiDou";
        if (p >= 301 && p <= 336) return "Galileo";
        return "?";
    }

    private static String key(String sys, int id, String band) { return sys + ":" + id + ":" + band; }

    /** Android 7+: kompletni seznam (nahradi predchozi z Androidu). freqHz muze byt null (Android 7). */
    public synchronized void fromAndroid(int n, int[] cons, int[] svid, float[] cn0, float[] el, float[] az, boolean[] used, float[] freqHz, long now) {
        for (Iterator<Sv> it = sv.values().iterator(); it.hasNext(); ) if (!it.next().nmea) it.remove();
        for (int i = 0; i < n; i++) {
            Sv s = new Sv();
            s.sys = sysOfAndroid(cons[i]); s.id = svid[i]; s.cn0 = cn0[i]; s.el = el[i]; s.az = az[i]; s.used = used[i];
            s.band = freqHz != null && freqHz[i] > 0 ? bandOf(freqHz[i]) : BANDS[0];
            s.t = now;
            sv.put(key(s.sys, s.id, s.band), s);
        }
        source = "Android GNSS" + (freqHz != null ? " (s pásmy)" : "");
    }

    /** Android 2.3–6 (GpsStatus): PRN, SNR, poloha na obloze. */
    public synchronized void fromGpsStatus(int n, int[] prn, float[] snr, float[] el, float[] az, boolean[] used, long now) {
        for (Iterator<Sv> it = sv.values().iterator(); it.hasNext(); ) if (!it.next().nmea) it.remove();
        for (int i = 0; i < n; i++) {
            Sv s = new Sv();
            s.sys = sysOfPrn(prn[i]); s.id = prn[i]; s.cn0 = snr[i]; s.el = el[i]; s.az = az[i]; s.used = used[i]; s.band = BANDS[0]; s.t = now;
            sv.put(key(s.sys, s.id, s.band), s);
        }
        if (source.length() == 0 || source.startsWith("Android")) source = "Android GPS (jen L1)";
    }

    private static String talkerSys(String t) {
        if ("GP".equals(t)) return "GPS";
        if ("GL".equals(t)) return "GLONASS";
        if ("GA".equals(t)) return "Galileo";
        if ("GB".equals(t) || "BD".equals(t)) return "BeiDou";
        if ("GQ".equals(t) || "QZ".equals(t)) return "QZSS";
        if ("GI".equals(t) || "IR".equals(t)) return "NavIC";
        return null;                                        // GN = smisene
    }

    /** Pasmo z NMEA 4.10 signal ID (GSV). */
    static String nmeaBand(String sys, String sig) {
        if (sig == null || sig.length() == 0) return BANDS[0];
        char c = Character.toUpperCase(sig.charAt(0));
        int s = c >= 'A' ? 10 + c - 'A' : c - '0';
        if ("GPS".equals(sys) || "QZSS".equals(sys)) return s <= 3 ? BANDS[0] : s <= 6 ? BANDS[1] : s <= 8 ? BANDS[2] : BANDS[4];
        if ("GLONASS".equals(sys)) return s <= 2 ? BANDS[0] : BANDS[1];
        if ("Galileo".equals(sys)) return s == 1 ? BANDS[2] : s == 2 ? BANDS[3] : s == 3 ? BANDS[2] : s <= 5 ? BANDS[4] : BANDS[0];
        if ("BeiDou".equals(sys)) return s <= 4 ? BANDS[0] : s == 5 ? BANDS[2] : s <= 7 ? BANDS[3] : s <= 10 ? BANDS[4] : BANDS[3];
        if ("NavIC".equals(sys)) return BANDS[2];
        return BANDS[0];
    }

    private static int toInt(String s, int def) { try { return s.length() == 0 ? def : Integer.parseInt(s.trim()); } catch (Exception e) { return def; } }
    private static double toD(String s) { try { return s.length() == 0 ? Double.NaN : Double.parseDouble(s.trim()); } catch (Exception e) { return Double.NaN; } }

    /** NMEA veta (GSV, GSA, GGA) z interniho nebo externiho prijimace. */
    public synchronized void nmea(String m, long now) {
        if (m == null || m.length() < 7 || m.charAt(0) != '$') return;
        int star = m.indexOf('*');
        String[] f = (star > 0 ? m.substring(0, star) : m).trim().split(",", -1);
        String talker = f[0].substring(1, 3), type = f[0].substring(3);
        if ("GSV".equals(type) && f.length >= 4) {
            String sys = talkerSys(talker);
            int rest = f.length - 4;
            String sig = rest % 4 == 1 ? f[f.length - 1] : null;
            int end = f.length - (sig != null ? 1 : 0);
            for (int i = 4; i + 3 < end; i += 4) {
                int id = toInt(f[i], -1);
                if (id <= 0) continue;
                String s2 = sys != null ? sys : sysOfPrn(id);
                if ("GPS".equals(s2) && id > 32) s2 = sysOfPrn(id);
                Sv s = new Sv();
                s.sys = s2; s.id = id; s.band = nmeaBand(s2, sig);
                s.el = (float) toD(f[i + 1]); s.az = (float) toD(f[i + 2]);
                double c = toD(f[i + 3]); s.cn0 = Double.isNaN(c) ? 0 : (float) c;
                s.t = now; s.nmea = true;
                Set<Integer> u = usedNmea.get(s2);
                Long ua = usedAt.get(s2);
                s.used = u != null && ua != null && now - ua < 3000 && u.contains(id);
                sv.put(key(s.sys, s.id, s.band), s);
            }
            if (!source.startsWith("NMEA")) source = "NMEA" + (sig != null ? " (s pásmy)" : "");
        } else if ("GSA".equals(type) && f.length >= 18) {
            String sys = talkerSys(talker);
            if (f.length >= 19 && sys == null) {
                int sid = toInt(f[18], 0);
                sys = sid == 1 ? "GPS" : sid == 2 ? "GLONASS" : sid == 3 ? "Galileo" : sid == 4 ? "BeiDou" : sid == 5 ? "QZSS" : sid == 6 ? "NavIC" : null;
            }
            Set<Integer> ids = new HashSet<Integer>();
            String firstSys = null;
            for (int i = 3; i <= 14; i++) { int id = toInt(f[i], -1); if (id > 0) { ids.add(id); if (firstSys == null) firstSys = sysOfPrn(id); } }
            if (sys == null) sys = firstSys;
            if (sys == null) return;
            Set<Integer> prev = usedNmea.get(sys);
            Long pa = usedAt.get(sys);
            if (prev != null && pa != null && now - pa < 300) prev.addAll(ids); else usedNmea.put(sys, ids);   // vice GSA v jedne epose
            usedAt.put(sys, now);
            for (Sv s : sv.values()) if (s.nmea && sys.equals(s.sys)) s.used = usedNmea.get(sys).contains(s.id);
        } else if ("GGA".equals(type) && f.length >= 10) {
            quality = toInt(f[6], 0);
            numSv = toInt(f[7], -1);
            hdop = toD(f[8]);
            diffAge = f.length > 13 ? toD(f[13]) : Double.NaN;
            refId = f.length > 14 ? f[14].trim() : "";
            ggaAt = now;
        }
    }

    /** Seznam (aktualni – starsi nez 5 s se zahodi). */
    public synchronized List<Sv> list(long now) {
        List<Sv> out = new ArrayList<Sv>();
        for (Iterator<Sv> it = sv.values().iterator(); it.hasNext(); ) {
            Sv s = it.next();
            if (now - s.t > 5000) { it.remove(); continue; }
            out.add(s);
        }
        return out;
    }

    /** JSON pro /api/gnss: {sv:[[sys,id,band,cn0,el,az,used]], q, numSv, hdop, age, ref, src}. */
    public JSONObject json(long now) {
        JSONObject o = new JSONObject();
        try {
            JSONArray a = new JSONArray();
            for (Sv s : list(now)) {
                JSONArray q = new JSONArray();
                q.put(s.sys); q.put(s.id); q.put(s.band); q.put(Math.round(s.cn0 * 10) / 10.0);
                q.put(Float.isNaN(s.el) ? -1 : Math.round(s.el)); q.put(Float.isNaN(s.az) ? -1 : Math.round(s.az)); q.put(s.used ? 1 : 0);
                a.put(q);
            }
            o.put("sv", a);
            boolean fresh = now - ggaAt < 5000;
            o.put("q", fresh ? quality : -1);
            if (fresh && numSv >= 0) o.put("numSv", numSv);
            if (fresh && !Double.isNaN(hdop)) o.put("hdop", hdop);
            if (fresh && !Double.isNaN(diffAge)) o.put("age", diffAge);
            if (fresh && refId.length() > 0) o.put("ref", refId);
            o.put("src", source);
        } catch (Exception ignored) { }
        return o;
    }

    /** Ze JSON (vzdaleny modul) do seznamu. */
    /** Druzice z uzlu GNSS na ESP32 (gnss_node.h): "G12,45,120,42,1,0;R5,..." = system, id, elevace, azimut, C/N0, pouzita, pasmo. */
    public static List<Sv> parseNode(String sv, long now) {
        List<Sv> out = new ArrayList<Sv>();
        if (sv == null || sv.length() == 0) return out;
        for (String it : sv.split(";")) {
            if (it.length() < 2) continue;
            String[] f = it.substring(1).split(",");
            if (f.length < 6) continue;
            try {
                Sv s = new Sv();
                char c = it.charAt(0);
                s.sys = c == 'G' ? SYS[0] : c == 'R' ? SYS[1] : c == 'E' ? SYS[2] : c == 'C' ? SYS[3] : c == 'J' ? SYS[4] : c == 'I' ? SYS[5] : SYS[6];
                s.id = Integer.parseInt(f[0]);
                int el = Integer.parseInt(f[1]), az = Integer.parseInt(f[2]);
                s.el = el < 0 ? Float.NaN : el; s.az = az < 0 ? Float.NaN : az;
                s.cn0 = Integer.parseInt(f[3]); s.used = "1".equals(f[4]);
                int b = Integer.parseInt(f[5]);
                s.band = BANDS[b >= 0 && b < BANDS.length ? b : 0];
                s.t = now;
                out.add(s);
            } catch (NumberFormatException ignored) { }
        }
        return out;
    }

    public static List<Sv> parse(JSONObject o) {
        List<Sv> out = new ArrayList<Sv>();
        JSONArray a = o == null ? null : o.optJSONArray("sv");
        if (a == null) return out;
        for (int i = 0; i < a.length(); i++) {
            JSONArray q = a.optJSONArray(i);
            if (q == null || q.length() < 7) continue;
            Sv s = new Sv();
            s.sys = q.optString(0); s.id = q.optInt(1); s.band = q.optString(2); s.cn0 = (float) q.optDouble(3);
            double el = q.optDouble(4), az = q.optDouble(5);
            s.el = el < 0 ? Float.NaN : (float) el; s.az = az < 0 ? Float.NaN : (float) az; s.used = q.optInt(6) == 1;
            out.add(s);
        }
        return out;
    }
}
