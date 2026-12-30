package cz.maros.phonemodule.operator;

import java.io.ByteArrayOutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * INAV MSP v1/v2 pro panel INAV (ciste Java, bez Androidu; test na PC). Spojeni: Sensor Hub Drone, TCP 5761 (msp_tcp.h).
 * Rozlozeni zprav odpovida firmware/MAROS-VESC-Cockpit/inav_proto.h a maros/msp_tcp.py (z pameti znalosti INAV, neovereno na
 * konkretni verzi). Telefon nikdy nearmuje: kanal ARM se do MSP RC override nedava a prepisy kanalu INAV prijme jen pri zapnutem
 * rezimu "MSP RC OVERRIDE" na vysilaci pilota.
 */
public final class InavProto {

    private InavProto() { }

    public static final int MSP_API_VERSION = 1, MSP_FC_VARIANT = 2, MSP_FC_VERSION = 3, MSP_BOARD_INFO = 4, MSP_NAME = 10,
            MSP_WP_MISSION_SAVE = 19, MSP_WP_GETINFO = 20, MSP_MODE_RANGES = 34, MSP_RX_MAP = 64, MSP_SET_REBOOT = 68,
            MSP_STATUS = 101, MSP_RAW_IMU = 102, MSP_RC = 105, MSP_RAW_GPS = 106, MSP_COMP_GPS = 107, MSP_ATTITUDE = 108, MSP_ALTITUDE = 109,
            MSP_ANALOG = 110, MSP_BOXNAMES = 116, MSP_WP = 118, MSP_BOXIDS = 119, MSP_NAV_STATUS = 121, MSP_SET_RAW_RC = 200,
            MSP_ACC_CALIBRATION = 205, MSP_MAG_CALIBRATION = 206, MSP_SET_WP = 209, MSP_EEPROM_WRITE = 250,
            MSP2_COMMON_SETTING = 0x1003, MSP2_COMMON_SET_SETTING = 0x1004, MSP2_COMMON_SETTING_INFO = 0x1007, MSP2_INAV_STATUS = 0x2000;

    // ------------------------------------------------------------ ramce
    public static byte[] v1(int cmd, byte[] p) {
        if (p == null) p = new byte[0];
        byte[] f = new byte[6 + p.length];
        f[0] = '$'; f[1] = 'M'; f[2] = '<'; f[3] = (byte) p.length; f[4] = (byte) cmd;
        int cs = p.length ^ cmd;
        for (int i = 0; i < p.length; i++) { f[5 + i] = p[i]; cs ^= p[i] & 0xFF; }
        f[5 + p.length] = (byte) cs;
        return f;
    }

    public static int crc8(int crc, int b) {
        crc ^= b & 0xFF;
        for (int i = 0; i < 8; i++) crc = (crc & 0x80) != 0 ? ((crc << 1) ^ 0xD5) & 0xFF : (crc << 1) & 0xFF;
        return crc;
    }

    public static byte[] v2(int cmd, byte[] p) {
        if (p == null) p = new byte[0];
        byte[] f = new byte[9 + p.length];
        f[0] = '$'; f[1] = 'X'; f[2] = '<'; f[3] = 0;
        f[4] = (byte) cmd; f[5] = (byte) (cmd >> 8); f[6] = (byte) p.length; f[7] = (byte) (p.length >> 8);
        System.arraycopy(p, 0, f, 8, p.length);
        int c = 0;
        for (int i = 3; i < 8 + p.length; i++) c = crc8(c, f[i]);
        f[8 + p.length] = (byte) c;
        return f;
    }

    /** Pozadavek: v2 pro prikazy > 255, jinak v1. */
    public static byte[] req(int cmd, byte[] p) { return cmd > 255 ? v2(cmd, p) : v1(cmd, p); }

    public static final class Msg { public int cmd; public byte[] p; public boolean err; }

    /** Sklada odpovedi $M> / $M! / $X> / $X! z proudu bajtu. */
    public static final class Parser {
        private final byte[] b = new byte[8192];
        private int n;
        public int bad;

        public List<Msg> feed(byte[] d, int len) {
            List<Msg> out = new ArrayList<Msg>();
            for (int i = 0; i < len; i++) {
                if (n >= b.length) n = 0;
                b[n++] = d[i];
            }
            int s = 0;
            while (true) {
                while (s < n && b[s] != '$') s++;
                if (n - s < 3) break;
                char k = (char) b[s + 1], dir = (char) b[s + 2];
                if (k == 'M' && (dir == '>' || dir == '!')) {
                    if (n - s < 6) break;
                    int len2 = b[s + 3] & 0xFF, cmd = b[s + 4] & 0xFF;
                    if (n - s < 6 + len2) break;
                    int cs = len2 ^ cmd;
                    for (int i = 0; i < len2; i++) cs ^= b[s + 5 + i] & 0xFF;
                    if ((cs & 0xFF) == (b[s + 5 + len2] & 0xFF)) {
                        Msg m = new Msg(); m.cmd = cmd; m.err = dir == '!'; m.p = new byte[len2]; System.arraycopy(b, s + 5, m.p, 0, len2); out.add(m);
                    } else bad++;
                    s += 6 + len2;
                } else if (k == 'X' && (dir == '>' || dir == '!')) {
                    if (n - s < 9) break;
                    int cmd = (b[s + 4] & 0xFF) | ((b[s + 5] & 0xFF) << 8), len2 = (b[s + 6] & 0xFF) | ((b[s + 7] & 0xFF) << 8);
                    if (len2 > 4096) { s++; bad++; continue; }
                    if (n - s < 9 + len2) break;
                    int c = 0;
                    for (int i = s + 3; i < s + 8 + len2; i++) c = crc8(c, b[i]);
                    if (c == (b[s + 8 + len2] & 0xFF)) {
                        Msg m = new Msg(); m.cmd = cmd; m.err = dir == '!'; m.p = new byte[len2]; System.arraycopy(b, s + 8, m.p, 0, len2); out.add(m);
                    } else bad++;
                    s += 9 + len2;
                } else s++;
            }
            System.arraycopy(b, s, b, 0, n - s);
            n -= s;
            return out;
        }
    }

    // ------------------------------------------------------------ pomocne
    static int u8(byte[] p, int o) { return p[o] & 0xFF; }
    static int u16(byte[] p, int o) { return (p[o] & 0xFF) | ((p[o + 1] & 0xFF) << 8); }
    static int i16(byte[] p, int o) { return (short) u16(p, o); }
    static int i32(byte[] p, int o) { return (p[o] & 0xFF) | ((p[o + 1] & 0xFF) << 8) | ((p[o + 2] & 0xFF) << 16) | ((p[o + 3] & 0xFF) << 24); }
    static void w16(ByteArrayOutputStream o, int v) { o.write(v & 0xFF); o.write((v >> 8) & 0xFF); }
    static void w32(ByteArrayOutputStream o, int v) { o.write(v & 0xFF); o.write((v >> 8) & 0xFF); o.write((v >> 16) & 0xFF); o.write((v >> 24) & 0xFF); }
    static String cstr(byte[] p, int o, int max) { StringBuilder s = new StringBuilder(); for (int i = o; i < Math.min(p.length, o + max) && p[i] != 0; i++) s.append((char) (p[i] & 0xFF)); return s.toString(); }

    // ------------------------------------------------------------ stav letoveho radice
    public static final class State {
        public String variant = "", version = "", api = "", board = "", craft = "";
        public boolean status, armed; public long armFlags; public int cycleUs, cpuLoad, sensors;
        public byte[] modeBits = new byte[0];
        public boolean gps; public int fix, sats, gpsAltM, spdCms, crsDdeg, hdopC; public double lat, lon;
        public int homeDistM = -1, homeDir;
        public boolean att; public double roll, pitch; public int yaw;
        public double altM, varioMs; public boolean alt;
        public double vbat, amps; public int mah, rssi = -1; public boolean analog;
        public int magX, magY, magZ; public boolean imu;            // MSP_RAW_IMU: magnetometr (surove)
        public int navMode, navState, wpAction, wpNum, navErr; public boolean nav;
        public int wpMax, wpValid, wpCount; public boolean wpinfo;
        public int[] rc = new int[0];
        public int[] rxMap = { 0, 1, 3, 2 };                 // index kanalu roll, pitch, yaw, throttle (vychozi AETR)
        public final List<String> boxNames = new ArrayList<String>();
        public int[] boxIds = new int[0];
        public final List<int[]> modeRanges = new ArrayList<int[]>();   // {permanentId, auxIndex, startStep, endStep}
        public long updated;
    }

    /** Ulozi odpoved do stavu; true = zname a platne. */
    public static boolean apply(State s, Msg m) {
        byte[] d = m.p; int n = d.length;
        if (m.err) return false;
        switch (m.cmd) {
            case MSP_FC_VARIANT: if (n < 4) return false; s.variant = cstr(d, 0, 4); return true;
            case MSP_FC_VERSION: if (n < 3) return false; s.version = u8(d, 0) + "." + u8(d, 1) + "." + u8(d, 2); return true;
            case MSP_API_VERSION: if (n < 3) return false; s.api = u8(d, 1) + "." + u8(d, 2); return true;
            case MSP_BOARD_INFO: if (n < 4) return false; s.board = cstr(d, 0, 4); return true;
            case MSP_NAME: s.craft = cstr(d, 0, n); return true;
            case MSP2_INAV_STATUS:
                if (n < 13) return false;
                s.cycleUs = u16(d, 0); s.sensors = u16(d, 4); s.cpuLoad = u16(d, 6);
                s.armFlags = i32(d, 9) & 0xFFFFFFFFL; s.armed = (s.armFlags & 0x4) != 0; s.status = true;
                int mb = Math.max(0, n - 13 - 1); s.modeBits = new byte[mb]; System.arraycopy(d, 13, s.modeBits, 0, mb);
                return true;
            case MSP_RAW_GPS:
                if (n < 16) return false;
                s.fix = u8(d, 0); s.sats = u8(d, 1); s.lat = i32(d, 2) / 1e7; s.lon = i32(d, 6) / 1e7; s.gpsAltM = i16(d, 10);
                s.spdCms = u16(d, 12); s.crsDdeg = u16(d, 14); s.hdopC = n >= 18 ? u16(d, 16) : 0; s.gps = true; return true;
            case MSP_COMP_GPS: if (n < 4) return false; s.homeDistM = u16(d, 0); s.homeDir = i16(d, 2); return true;
            case MSP_ATTITUDE: if (n < 6) return false; s.roll = i16(d, 0) / 10.0; s.pitch = i16(d, 2) / 10.0; s.yaw = i16(d, 4); s.att = true; return true;
            case MSP_ALTITUDE: if (n < 6) return false; s.altM = i32(d, 0) / 100.0; s.varioMs = i16(d, 4) / 100.0; s.alt = true; return true;
            case MSP_ANALOG: if (n < 7) return false; s.vbat = u8(d, 0) / 10.0; s.mah = u16(d, 1); s.rssi = u16(d, 3); s.amps = i16(d, 5) / 100.0; s.analog = true; return true;
            case MSP_RAW_IMU: if (n < 18) return false; s.magX = i16(d, 12); s.magY = i16(d, 14); s.magZ = i16(d, 16); s.imu = true; return true;
            case MSP_NAV_STATUS: if (n < 5) return false; s.navMode = u8(d, 0); s.navState = u8(d, 1); s.wpAction = u8(d, 2); s.wpNum = u8(d, 3); s.navErr = u8(d, 4); s.nav = true; return true;
            case MSP_WP_GETINFO: if (n < 4) return false; s.wpMax = u8(d, 1); s.wpValid = u8(d, 2); s.wpCount = u8(d, 3); s.wpinfo = true; return true;
            case MSP_RC: { int k = n / 2; int[] r = new int[k]; for (int i = 0; i < k; i++) r[i] = u16(d, i * 2); s.rc = r; return true; }
            case MSP_RX_MAP: if (n < 4) return false; s.rxMap = new int[] { u8(d, 0), u8(d, 1), u8(d, 2), u8(d, 3) }; return true;   // rcmap: kanal pro roll, pitch, yaw, throttle
            case MSP_BOXNAMES: { s.boxNames.clear(); for (String b : new String(d, 0, n).split(";")) if (b.length() > 0) s.boxNames.add(b); return true; }
            case MSP_BOXIDS: { int[] r = new int[n]; for (int i = 0; i < n; i++) r[i] = u8(d, i); s.boxIds = r; return true; }
            case MSP_MODE_RANGES:
                s.modeRanges.clear();
                for (int i = 0; i + 3 < n; i += 4) if (u8(d, i + 3) > u8(d, i + 2)) s.modeRanges.add(new int[] { u8(d, i), u8(d, i + 1), u8(d, i + 2), u8(d, i + 3) });
                return true;
            default: return true;
        }
    }

    /** Je rezim (podle jmena z BOXNAMES, napr. "NAV RTH") prave aktivni? */
    public static boolean modeActive(State s, String name) {
        int i = s.boxNames.indexOf(name);
        if (i < 0 || i / 8 >= s.modeBits.length) return false;
        return (s.modeBits[i / 8] & (1 << (i % 8))) != 0;
    }

    public static List<String> activeModes(State s) {
        List<String> r = new ArrayList<String>();
        for (int i = 0; i < s.boxNames.size(); i++) if (i / 8 < s.modeBits.length && (s.modeBits[i / 8] & (1 << (i % 8))) != 0) r.add(s.boxNames.get(i));
        return r;
    }

    /** Kanal (0 = CH1) a hodnota PWM, ktera rezim zapne; null = rezim neni prirazen spinaci. */
    public static int[] modeSwitch(State s, String name) {
        int i = s.boxNames.indexOf(name);
        if (i < 0 || i >= s.boxIds.length) return null;
        int pid = s.boxIds[i];
        for (int[] r : s.modeRanges) if (r[0] == pid) return new int[] { 4 + r[1], 900 + (r[2] + r[3]) * 25 / 2 };
        return null;
    }

    /** Duvody, proc nejde armovat (bity armingFlags INAV 7-9, z pameti - neovereno). */
    public static List<String> armBlockers(long f) {
        String[] names = new String[32];
        names[6] = "geozóna"; names[7] = "failsafe"; names[8] = "dron není vodorovně"; names[9] = "kalibrace senzorů"; names[10] = "přetížený procesor";
        names[11] = "navigace není bezpečná (GPS/home)"; names[12] = "kompas není kalibrován"; names[13] = "akcelerometr není kalibrován";
        names[14] = "spínač ARM zapnutý při startu"; names[15] = "porucha hardwaru"; names[16] = "režim FAILSAFE"; names[17] = "KILLSWITCH";
        names[18] = "chybí RC signál"; names[19] = "plyn není dole"; names[20] = "CLI"; names[21] = "CMS menu"; names[22] = "OSD menu";
        names[23] = "páky roll/pitch nejsou na středu"; names[24] = "autotrim serv"; names[25] = "nedostatek paměti"; names[26] = "neplatné nastavení";
        names[27] = "chyba výstupu PWM"; names[28] = "chybí PREARM"; names[29] = "DSHOT beeper"; names[30] = "přistání detekováno";
        List<String> r = new ArrayList<String>();
        for (int b = 6; b < 31; b++) if ((f & (1L << b)) != 0 && names[b] != null) r.add(names[b]);
        return r;
    }

    /** Senzory INAV (MSP2_INAV_STATUS): bit 0 acc, 1 baro, 2 mag, 3 gps, 4 dalkomer, 5 opt. tok, 15 porucha. */
    public static String sensorsText(int s) {
        return "ACC " + (((s & 1) != 0) ? "✓" : "✗") + "  BARO " + (((s & 2) != 0) ? "✓" : "✗") + "  MAG " + (((s & 4) != 0) ? "✓" : "✗") + "  GPS " + (((s & 8) != 0) ? "✓" : "✗")
                + (((s & 16) != 0) ? "  dálkoměr ✓" : "") + (((s & 32) != 0) ? "  opt. tok ✓" : "") + (((s & 0x8000) != 0) ? "  · PORUCHA SENZORU" : "");
    }

    public static String navModeText(int m) {
        switch (m) { case 0: return "–"; case 1: return "HOLD"; case 2: return "RTH"; case 3: return "MISE"; case 4: return "PŘISTÁNÍ"; default: return "#" + m; }
    }

    // ------------------------------------------------------------ RC override
    /** MSP_SET_RAW_RC: 16bit PWM pro kazdy kanal. */
    public static byte[] rawRc(int[] ch) {
        ByteArrayOutputStream o = new ByteArrayOutputStream();
        for (int v : ch) w16(o, Math.max(750, Math.min(2250, v)));
        return o.toByteArray();
    }

    /** Maska msp_override_channels: kanaly paku + prepinace rezimu navigace; ARM a spinac MSP RC OVERRIDE nikdy. */
    public static int overrideMask(State s, String[] navModes) {
        int m = 0;
        for (int k = 0; k < 4; k++) m |= 1 << s.rxMap[k];
        for (String n : navModes) { int[] sw = modeSwitch(s, n); if (sw != null) m |= 1 << sw[0]; }
        int[] arm = modeSwitch(s, "ARM"), ov = modeSwitch(s, "MSP RC OVERRIDE");
        if (arm != null) m &= ~(1 << arm[0]);
        if (ov != null) m &= ~(1 << ov[0]);
        return m;
    }

    // ------------------------------------------------------------ nastaveni podle jmena
    public static final int T_U8 = 0, T_I8 = 1, T_U16 = 2, T_I16 = 3, T_U32 = 4, T_FLOAT = 5, T_STRING = 6;

    public static final class Setting {
        public String name = ""; public int type, section, mode; public long min, max; public int index;
        public final List<String> lookup = new ArrayList<String>();
        public byte[] raw = new byte[0];
        public String desc = "";
        public boolean isLookup() { return !lookup.isEmpty(); }
        public double num() {
            switch (type) {
                case T_U8: return raw.length > 0 ? u8(raw, 0) : 0;
                case T_I8: return raw.length > 0 ? raw[0] : 0;
                case T_U16: return raw.length > 1 ? u16(raw, 0) : 0;
                case T_I16: return raw.length > 1 ? i16(raw, 0) : 0;
                case T_U32: return raw.length > 3 ? (i32(raw, 0) & 0xFFFFFFFFL) : 0;
                case T_FLOAT: return raw.length > 3 ? Float.intBitsToFloat(i32(raw, 0)) : 0;
                default: return 0;
            }
        }
        public String text() {
            if (type == T_STRING) return cstr(raw, 0, raw.length);
            if (isLookup()) { int v = (int) num() - (int) min; return v >= 0 && v < lookup.size() ? lookup.get(v) : String.valueOf((int) num()); }
            return type == T_FLOAT ? String.format(Locale.US, "%.3f", num()) : String.valueOf((long) num());
        }
        /** Bajty nove hodnoty (cislo nebo jmeno z lookup). */
        public byte[] encode(String v) {
            v = v.trim();
            if (type == T_STRING) { byte[] b = v.getBytes(); byte[] r = new byte[b.length + 1]; System.arraycopy(b, 0, r, 0, b.length); return r; }
            double x;
            int li = lookup.indexOf(v.toUpperCase(Locale.ROOT));
            if (li < 0) li = lookup.indexOf(v);
            if (li >= 0) x = li + min;
            else x = Double.parseDouble(v.replace(',', '.'));
            if (x < min || x > max) throw new IllegalArgumentException("mimo rozsah " + min + "–" + max);
            ByteArrayOutputStream o = new ByteArrayOutputStream();
            switch (type) {
                case T_U8: case T_I8: o.write((int) Math.round(x)); break;
                case T_U16: case T_I16: w16(o, (int) Math.round(x)); break;
                case T_U32: w32(o, (int) Math.round(x)); break;
                case T_FLOAT: w32(o, Float.floatToIntBits((float) x)); break;
                default: break;
            }
            return o.toByteArray();
        }
    }

    public static byte[] nameReq(String name) { byte[] b = name.getBytes(); byte[] r = new byte[b.length + 1]; System.arraycopy(b, 0, r, 0, b.length); return r; }

    public static byte[] setReq(String name, byte[] val) {
        byte[] nm = nameReq(name), r = new byte[nm.length + val.length];
        System.arraycopy(nm, 0, r, 0, nm.length); System.arraycopy(val, 0, r, nm.length, val.length);
        return r;
    }

    /** MSP2_COMMON_SETTING_INFO: jmeno, pg, typ, sekce, rezim, min, max, index, profil (2 B), [lookup jmena], hodnota. */
    public static Setting parseInfo(byte[] d) {
        Setting s = new Setting();
        int o = 0;
        while (o < d.length && d[o] != 0) o++;
        s.name = new String(d, 0, o); o++;
        if (o + 17 > d.length) return null;
        o += 2;                                                   // pg
        s.type = u8(d, o++) & 0x07; s.section = u8(d, o++); s.mode = u8(d, o++);
        s.min = i32(d, o); o += 4; s.max = i32(d, o) & 0xFFFFFFFFL; o += 4;
        s.index = u16(d, o); o += 2; o += 2;                      // profil, pocet profilu
        if ((s.mode & 0xC0) == 0x40) {
            for (long i = s.min; i <= s.max && o < d.length; i++) { int e = o; while (e < d.length && d[e] != 0) e++; s.lookup.add(new String(d, o, e - o)); o = e + 1; }
        }
        int sz = s.type == T_U8 || s.type == T_I8 ? 1 : s.type == T_U16 || s.type == T_I16 ? 2 : s.type == T_STRING ? d.length - o : 4;
        if (o + sz > d.length) sz = Math.max(0, d.length - o);
        s.raw = new byte[sz]; System.arraycopy(d, o, s.raw, 0, sz);
        return s;
    }

    /** Nastaveni, ktera panel Konfigurace ukazuje (jmena INAV 9; ktera FC nezna, se vynechaji). */
    public static final String[][] SETTINGS = {
            { "gps_provider", "GPS: protokol (hub s lidarem = MSP, bez lidaru = UBLOX)" }, { "gps_auto_config", "GPS: automatická konfigurace" },
            { "gps_auto_baud", "GPS: automatická rychlost (hub: OFF)" }, { "gps_sbas_mode", "GPS: SBAS" },
            { "gps_ublox_use_galileo", "GPS: Galileo" }, { "gps_min_sats", "GPS: min. družic pro navigaci" },
            { "msp_override_channels", "MSP RC override: kanály (maska)" },
            { "nav_rth_altitude", "RTH: výška [cm]" }, { "nav_rth_alt_mode", "RTH: režim výšky" }, { "nav_rth_allow_landing", "RTH: přistát" },
            { "nav_wp_radius", "Mise: poloměr bodu [cm]" }, { "nav_auto_speed", "Autonomie: rychlost [cm/s]" },
            { "nav_max_auto_speed", "Autonomie: max. rychlost [cm/s]" }, { "nav_mc_hover_thr", "Vznášení: plyn" },
            { "nav_max_altitude", "Max. výška [cm]" }, { "nav_land_minalt_vspd", "Přistání: rychlost u země [cm/s]" },
            { "max_angle_inclination_rll", "Max. náklon roll [0,1°]" }, { "max_angle_inclination_pit", "Max. náklon pitch [0,1°]" },
            { "failsafe_procedure", "Failsafe: postup" }, { "failsafe_delay", "Failsafe: zpoždění [0,1 s]" },
            { "small_angle", "Armování: max. náklon [°]" }, { "align_mag", "Kompas: natočení" }, { "mag_hardware", "Kompas: typ" },
            { "baro_hardware", "Barometr: typ" }, { "rangefinder_hardware", "Dálkoměr: typ (MTF-01P = MSP)" },
            { "opflow_hardware", "Optický tok: typ (MTF-01P = MSP)" }, { "opflow_scale", "Optický tok: měřítko" }, { "align_opflow", "Optický tok: natočení" },
            { "geozone_detection_distance", "Geozóny: vzdálenost detekce [cm]" }, { "nav_fw_launch_detect_time", "Launch (letadlo): detekce [ms]" },
    };

    // ------------------------------------------------------------ mise
    /** navWaypointActions_e z INAV 9.1 (navigation.h). Do verze 1.212 tu byla chybna cisla 2-7: LAND se bral jako SET_HEAD a RTH jako HOLD. */
    public static final int WPA_WAYPOINT = 1, WPA_HOLD_TIME = 3, WPA_RTH = 4, WPA_SET_POI = 5, WPA_JUMP = 6, WPA_SET_HEAD = 7, WPA_LAND = 8, WP_LAST = 0xA5;
    public static final int MAX_WP = 30;

    public static final class Wp {
        public int action = WPA_WAYPOINT, lat, lon, altCm, p1, p2, p3, flag;
        public Wp() { }
        public Wp(int action, int lat, int lon, int altCm, int p1) { this.action = action; this.lat = lat; this.lon = lon; this.altCm = altCm; this.p1 = p1; }
    }

    public static byte[] setWp(int no, Wp w) {
        ByteArrayOutputStream o = new ByteArrayOutputStream();
        o.write(no); o.write(w.action); w32(o, w.lat); w32(o, w.lon); w32(o, w.altCm); w16(o, w.p1); w16(o, w.p2); w16(o, w.p3); o.write(w.flag);
        return o.toByteArray();
    }

    public static Wp parseWp(byte[] d) {
        if (d.length < 21) return null;
        Wp w = new Wp(u8(d, 1), i32(d, 2), i32(d, 6), i32(d, 10), i16(d, 14));
        w.p2 = i16(d, 16); w.p3 = i16(d, 18); w.flag = u8(d, 20);
        return w;
    }

    public static final String[] SCRIPTS = { "Kruh (ORBIT)", "Čtverec (SQUARE)", "Pás (GRID)", "Tam a zpět", "Na základnu a přistát" };

    static int[] offset(double lat0, double lon0, double north, double east) {
        double k = 111319.49, c = Math.max(Math.cos(Math.toRadians(lat0)), 0.01);
        return new int[] { (int) Math.round((lat0 + north / k) * 1e7), (int) Math.round((lon0 + east / (k * c)) * 1e7) };
    }

    static Wp mk(double lat0, double lon0, double n, double e, double altM, int speed, int action, int p1) {
        int[] q = offset(lat0, lon0, n, e);
        return new Wp(action, q[0], q[1], (int) Math.round(altM * 100), p1 >= 0 ? p1 : speed);
    }

    /** Stejne body jako maros/drone.py build_script a C++ inav::build_script. */
    public static List<Wp> script(int sc, double lat0, double lon0, double size, double altM, int speedCms, double hdgDeg) {
        List<Wp> o = new ArrayList<Wp>();
        size = Math.max(size, 5.0);
        if (sc == 0) {
            for (int i = 0; i < 8; i++) { double a = 2 * Math.PI * i / 8; o.add(mk(lat0, lon0, size * Math.cos(a), size * Math.sin(a), altM, speedCms, WPA_WAYPOINT, -1)); }
            o.add(mk(lat0, lon0, size, 0, altM, speedCms, WPA_WAYPOINT, -1));
            o.add(mk(lat0, lon0, 0, 0, altM, 0, WPA_RTH, 1));
        } else if (sc == 1) {
            int[][] q = { { 1, -1 }, { 1, 1 }, { -1, 1 }, { -1, -1 } };
            for (int[] a : q) o.add(mk(lat0, lon0, a[0] * size, a[1] * size, altM, speedCms, WPA_WAYPOINT, -1));
            o.add(mk(lat0, lon0, q[0][0] * size, q[0][1] * size, altM, speedCms, WPA_WAYPOINT, -1));
            o.add(mk(lat0, lon0, 0, 0, altM, 0, WPA_RTH, 1));
        } else if (sc == 2) {
            double w = size * 2, h = size;
            int rows = Math.max(2, Math.min((int) (h / 10.0) + 1, (MAX_WP - 1) / 2));
            for (int r = 0; r < rows; r++) {
                double n = -h / 2 + h * r / (rows - 1);
                boolean fwd = r % 2 == 0;
                o.add(mk(lat0, lon0, n, fwd ? -w / 2 : w / 2, altM, speedCms, WPA_WAYPOINT, -1));
                o.add(mk(lat0, lon0, n, fwd ? w / 2 : -w / 2, altM, speedCms, WPA_WAYPOINT, -1));
            }
            o.add(mk(lat0, lon0, 0, 0, altM, 0, WPA_RTH, 1));
        } else if (sc == 3) {
            double a = Math.toRadians(hdgDeg);
            o.add(mk(lat0, lon0, size * Math.cos(a), size * Math.sin(a), altM, speedCms, WPA_WAYPOINT, -1));
            o.add(mk(lat0, lon0, size * Math.cos(a), size * Math.sin(a), altM, 0, WPA_HOLD_TIME, 5));
            o.add(mk(lat0, lon0, 0, 0, altM, 0, WPA_RTH, 1));
        } else {
            o.add(mk(lat0, lon0, 0, 0, altM, speedCms, WPA_WAYPOINT, -1));
            o.add(mk(lat0, lon0, 0, 0, altM, 0, WPA_HOLD_TIME, 5));
            o.add(mk(lat0, lon0, 0, 0, 0, 0, WPA_LAND, 0));
        }
        while (o.size() > MAX_WP) o.remove(o.size() - 1);
        return o;
    }

    public static String wpText(Wp w) {
        switch (w.action) {
            case WPA_WAYPOINT: return String.format(Locale.US, "bod %.0f m, %.1f m/s", w.altCm / 100.0, w.p1 / 100.0);
            case WPA_HOLD_TIME: return String.format(Locale.US, "čekat %d s (%.0f m)", w.p1, w.altCm / 100.0);
            case WPA_RTH: return w.p1 != 0 ? "návrat domů + přistát" : "návrat domů";
            case WPA_LAND: return "přistát";
            case WPA_SET_POI: return "POI";
            case WPA_JUMP: return "skok na " + w.p1;
            case WPA_SET_HEAD: return "směr " + w.p1 + "°";
            default: return "akce " + w.action;
        }
    }

    public static double distM(double la1, double lo1, double la2, double lo2) {
        double k = 111319.49, dn = (la2 - la1) * k, de = (lo2 - lo1) * k * Math.cos(Math.toRadians((la1 + la2) / 2));
        return Math.hypot(dn, de);
    }
}
