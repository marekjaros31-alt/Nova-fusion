package cz.maros.phonemodule;

import java.io.ByteArrayOutputStream;
import java.util.Calendar;
import java.util.Locale;
import java.util.TimeZone;

/**
 * A-GNSS bez placene sluzby: zpravy pro GNSS moduly na ESP32 (uzly GNSS, gnss_node.h) podle typu cipu.
 * - u-blox (M8N, M8P, M9N, M10): cas a poloha (UBX-MGA-INI-TIME_UTC + POS_LLH), AssistNow Autonomous
 *   (M8: CFG-NAVX5, M9/M10: CFG-VALSET CFG-ANA-USE_ANA), potvrzovani asistence, zapnuti GSV/GSA, start (CFG-RST).
 * - Quectel LC29H (EA, BS, DA ...): cas a poloha ($PAIR590, $PAIR600), GSV/GSA ($PAIR062), start ($PAIR004–007).
 * Paket pro uzel: "MGC1" | op | delka jmena | jmeno | delka u16 LE | data (viz gnss_node.h).
 * Ciste Java (testovano na PC).
 */
public final class GnssAid {
    private GnssAid() { }

    public static final int OP_WRITE = 1, OP_AID = 2, OP_TTFF = 3, OP_IMU = 4, OP_CFG = 5;   // OP_IMU: data[0] = prikaz IMU uzlu (sh_proto.h)

    /** Rodina cipu z textu typu (M10, M8N, LC29H-EA ...). */
    public static boolean ublox(String chip) { String c = chip == null ? "" : chip.toUpperCase(Locale.ROOT); return c.startsWith("M8") || c.startsWith("M9") || c.startsWith("M10") || c.contains("UBLOX") || c.contains("NEO") || c.contains("ZED"); }
    public static boolean quectel(String chip) { String c = chip == null ? "" : chip.toUpperCase(Locale.ROOT); return c.startsWith("LC") || c.startsWith("L76") || c.startsWith("L89") || c.contains("QUECTEL"); }
    static boolean gen9plus(String chip) { String c = chip == null ? "" : chip.toUpperCase(Locale.ROOT); return c.startsWith("M9") || c.startsWith("M10") || c.contains("F9") || c.contains("X20"); }

    /** Co modul umi (sluzby podle vyrobce) a co jde bez placene sluzby. */
    public static String services(String chip) {
        String c = chip == null ? "" : chip.toUpperCase(Locale.ROOT);
        if (c.startsWith("M8N")) return "AssistNow Online, Offline, Autonomous";
        if (c.startsWith("M8P")) return "AssistNow Online";
        if (c.startsWith("M9")) return "AssistNow";
        if (c.startsWith("M10")) return "AssistNow";
        if (quectel(chip)) return "Quectel AGNSS (EPO, EASY)";
        return "?";
    }

    public static String freeAid(String chip) {
        if (ublox(chip)) return "čas + poloha (MGA-INI), dráhy GPS ze základny / NTRIP (MGA-GPS-EPH)" + (hasAutonomous(chip) ? ", AssistNow Autonomous" : "");
        if (quectel(chip)) return "čas + poloha (PAIR590/600)";
        return "–";
    }

    /** AssistNow Autonomous (predpoved drah v prijimaci) – M8N, M9N, M10; M8P ho podle tabulky nema. */
    public static boolean hasAutonomous(String chip) {
        String c = chip == null ? "" : chip.toUpperCase(Locale.ROOT);
        return c.startsWith("M8N") || c.startsWith("M9") || c.startsWith("M10") || (c.startsWith("M8") && !c.startsWith("M8P"));
    }

    // ------------------------------------------------------------ UBX

    public static byte[] ubx(int cls, int id, byte[] p) {
        byte[] f = new byte[8 + p.length];
        f[0] = (byte) 0xB5; f[1] = 0x62; f[2] = (byte) cls; f[3] = (byte) id; f[4] = (byte) p.length; f[5] = (byte) (p.length >> 8);
        System.arraycopy(p, 0, f, 6, p.length);
        int a = 0, b = 0;
        for (int i = 2; i < 6 + p.length; i++) { a = (a + (f[i] & 0xFF)) & 0xFF; b = (b + a) & 0xFF; }
        f[6 + p.length] = (byte) a; f[7 + p.length] = (byte) b;
        return f;
    }

    private static void u2(byte[] b, int o, int v) { b[o] = (byte) v; b[o + 1] = (byte) (v >> 8); }
    private static void u4(byte[] b, int o, long v) { b[o] = (byte) v; b[o + 1] = (byte) (v >> 8); b[o + 2] = (byte) (v >> 16); b[o + 3] = (byte) (v >> 24); }

    /** UBX-MGA-INI-TIME_UTC: UTC cas (ms), presnost [s]. */
    public static byte[] ubxTime(long utcMs, int accS) {
        Calendar c = Calendar.getInstance(TimeZone.getTimeZone("UTC"));
        c.setTimeInMillis(utcMs);
        byte[] p = new byte[24];
        p[0] = 0x10; p[1] = 0; p[2] = 0;                       // type, version, ref = cas pri prijeti
        p[3] = (byte) 0x80;                                    // prestupne sekundy neznamy (-128)
        u2(p, 4, c.get(Calendar.YEAR)); p[6] = (byte) (c.get(Calendar.MONTH) + 1); p[7] = (byte) c.get(Calendar.DAY_OF_MONTH);
        p[8] = (byte) c.get(Calendar.HOUR_OF_DAY); p[9] = (byte) c.get(Calendar.MINUTE); p[10] = (byte) c.get(Calendar.SECOND);
        u4(p, 12, c.get(Calendar.MILLISECOND) * 1000000L);
        u2(p, 16, Math.max(1, accS));
        u4(p, 20, 0);
        return ubx(0x13, 0x40, p);
    }

    /** UBX-MGA-INI-POS_LLH: poloha (st, st, m), presnost [m]. */
    public static byte[] ubxPos(double lat, double lon, double altM, double accM) {
        byte[] p = new byte[20];
        p[0] = 0x01; p[1] = 0;
        u4(p, 4, Math.round(lat * 1e7)); u4(p, 8, Math.round(lon * 1e7)); u4(p, 12, Math.round((Double.isNaN(altM) ? 0 : altM) * 100));
        u4(p, 16, Math.round(Math.max(1, Math.min(10000000, accM)) * 100));
        return ubx(0x13, 0x40, p);
    }

    /** CFG-VALSET (M9/M10) do RAM a BBR: pary {klic, velikost bajtu, hodnota}. */
    static byte[] valset(long[][] kv) {
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        b.write(0); b.write(0x03); b.write(0); b.write(0);
        for (long[] k : kv) {
            for (int i = 0; i < 4; i++) b.write((int) (k[0] >> (8 * i)));
            for (int i = 0; i < k[1]; i++) b.write((int) (k[2] >> (8 * i)));
        }
        return ubx(0x06, 0x8A, b.toByteArray());
    }

    /** AssistNow Autonomous + potvrzovani asistence (MGA-ACK). */
    public static byte[] ubxAutonomous(String chip, boolean on) {
        if (gen9plus(chip)) return valset(new long[][] { { 0x10230001L, 1, on ? 1 : 0 }, { 0x10110025L, 1, 1 } });   // CFG-ANA-USE_ANA, CFG-NAVSPG-ACKAIDING
        byte[] p = new byte[40];                                                                                      // M8: CFG-NAVX5 verze 2
        u2(p, 0, 2); u2(p, 2, 0x4000 | 0x0400);                // mask1: aop + ackAid
        p[17] = 1;                                             // ackAiding
        p[27] = (byte) (on ? 1 : 0);                           // aopCfg.useAOP
        return ubx(0x06, 0x23, p);
    }

    /** Zapnout GSV a GSA (druzice pro diagnostiku). */
    public static byte[] ubxSatsOn(String chip) {
        if (gen9plus(chip)) return valset(new long[][] { { 0x209100C5L, 1, 1 }, { 0x209100C0L, 1, 1 } });          // CFG-MSGOUT-NMEA_ID_GSV/GSA_UART1
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        byte[] a = ubx(0x06, 0x01, new byte[] { (byte) 0xF0, 0x03, 1 }), c = ubx(0x06, 0x01, new byte[] { (byte) 0xF0, 0x02, 1 });
        b.write(a, 0, a.length); b.write(c, 0, c.length);
        return b.toByteArray();
    }

    /** Start prijimace: 0 hot, 1 warm, 2 cold (CFG-RST, rizeny restart jen GNSS). */
    public static byte[] ubxStart(int kind) {
        int mask = kind == 2 ? 0xFFFF : kind == 1 ? 0x0001 : 0x0000;
        return ubx(0x06, 0x04, new byte[] { (byte) mask, (byte) (mask >> 8), 0x02, 0 });
    }

    // ------------------------------------------------------------ Quectel (NMEA PAIR)

    public static String nmea(String body) {
        int cs = 0;
        for (int i = 0; i < body.length(); i++) cs ^= body.charAt(i);
        return "$" + body + "*" + String.format(Locale.US, "%02X", cs) + "\r\n";
    }

    public static String pairTime(long utcMs) {
        Calendar c = Calendar.getInstance(TimeZone.getTimeZone("UTC"));
        c.setTimeInMillis(utcMs);
        return nmea(String.format(Locale.US, "PAIR590,%d,%d,%d,%d,%d,%d", c.get(Calendar.YEAR), c.get(Calendar.MONTH) + 1, c.get(Calendar.DAY_OF_MONTH),
                c.get(Calendar.HOUR_OF_DAY), c.get(Calendar.MINUTE), c.get(Calendar.SECOND)));
    }

    public static String pairPos(double lat, double lon, double altM, double accM) {
        double a = Math.max(1, Math.min(30000, accM));
        return nmea(String.format(Locale.US, "PAIR600,%.6f,%.6f,%.1f,%.1f,%.1f,0.0,%.1f", lat, lon, Double.isNaN(altM) ? 0 : altM, a, a, Math.max(a * 2, 10)));
    }

    /** 0 hot, 1 warm, 2 cold. */
    public static String pairStart(int kind) { return nmea("PAIR00" + (kind == 2 ? 6 : kind == 1 ? 5 : 4)); }

    public static String pairSatsOn() { return nmea("PAIR062,3,1") + nmea("PAIR062,2,1"); }

    // ------------------------------------------------------------ podle typu

    private static byte[] cat(byte[]... a) {
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        for (byte[] x : a) b.write(x, 0, x.length);
        return b.toByteArray();
    }

    static byte[] ascii(String s) { try { return s.getBytes("US-ASCII"); } catch (Exception e) { return new byte[0]; } }

    /** Cas + poloha pro dany cip (poloha muze chybet – NaN – pak jen cas). */
    public static byte[] timePos(String chip, long utcMs, double lat, double lon, double alt, double acc) {
        boolean pos = !Double.isNaN(lat) && !Double.isNaN(lon);
        if (quectel(chip)) return ascii(pairTime(utcMs) + (pos ? pairPos(lat, lon, alt, acc) : ""));
        return pos ? cat(ubxTime(utcMs, 2), ubxPos(lat, lon, alt, acc)) : ubxTime(utcMs, 2);
    }

    public static byte[] satsOn(String chip) { return quectel(chip) ? ascii(pairSatsOn()) : ubxSatsOn(chip); }

    public static byte[] start(String chip, int kind) { return quectel(chip) ? ascii(pairStart(kind)) : ubxStart(kind); }

    /** Textovy prikaz (PQTM/PAIR bez $ a *) nebo hex UBX ("B5 62 ..."). */
    public static byte[] raw(String s) {
        String t = s.trim();
        if (t.matches("(?i)^([0-9a-f]{2}[\\s,:]*)+$")) {
            String h = t.replaceAll("[\\s,:]", "");
            byte[] b = new byte[h.length() / 2];
            for (int i = 0; i < b.length; i++) b[i] = (byte) Integer.parseInt(h.substring(i * 2, i * 2 + 2), 16);
            return b;
        }
        if (t.startsWith("$")) t = t.substring(1);
        int st = t.indexOf('*');
        if (st >= 0) t = t.substring(0, st);
        return ascii(nmea(t));
    }

    /** Paket pro uzel GNSS (UDP 4217). */
    public static byte[] packet(int op, String dev, byte[] data) {
        byte[] d = ascii(dev);
        byte[] p = new byte[8 + d.length + data.length];
        p[0] = 'M'; p[1] = 'G'; p[2] = 'C'; p[3] = '1'; p[4] = (byte) op; p[5] = (byte) d.length;
        System.arraycopy(d, 0, p, 6, d.length);
        p[6 + d.length] = (byte) data.length; p[7 + d.length] = (byte) (data.length >> 8);
        System.arraycopy(data, 0, p, 8 + d.length, data.length);
        return p;
    }

    public static String hex(byte[] b) {
        StringBuilder s = new StringBuilder();
        for (byte x : b) s.append(String.format(Locale.US, "%02X", x & 0xFF));
        return s.toString();
    }
}
