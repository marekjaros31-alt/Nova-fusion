package cz.maros.phonemodule.operator;

import org.json.JSONException;
import org.json.JSONObject;

import java.util.Locale;

/**
 * Nastaveni radia MAROS (stejne jako firmware radio_cfg.h): predvolby, doba vysilani, propustnost, citlivost, odhad dosahu
 * a kontrola podle VO-R/10 (zjednodusene). Panel Komunikace z toho pocita nahled pred ulozenim. Ciste Java (host test RadioTest).
 */
public final class RadioCfg {
    public static final int SPI = 0, UART = 1, ESPNOW = 2, INTERN = 3, SX126X = 0, SX128X = 1, LR11XX = 2, U_NONE = 0, U_EBYTE = 1, U_AT = 2, U_E32 = 3, LORA = 0, GFSK = 1, FLRC = 2;
    public static final int R_OFF = 0, R_RTK_TX = 1, R_RTK_RX = 2, R_LINK = 3, R_RTK_LINK = 4, R_ELRS = 5, R_MESHT = 6, R_MESHC = 7, R_GPSLOG = 8, R_SCAN = 9, R_RID = 10, R_RF433 = 11, R_IR = 12, R_OPENLRS = 13, R_GPSBCN = 14;
    public static final String[] ROLE = { "vypnuto", "RTK vysílač", "RTK přijímač", "spojení (povely + telemetrie)", "RTK + spojení (jeden modul)", "ExpressLRS vysílač", "Meshtastic", "MeshCore", "GPS logger", "spektrální skener", "Remote ID dronů", "433 OOK ovladače", "IR transceiver", "MAROS LRS vysílač", "GPS bakon příjem" };
    public static final String[] IFACE = { "SPI rádiový modul", "UART rádiový modul", "ESP-NOW (čip ESP32)", "interní (bez rádia)" };
    public static final String[] PIN_KEY = { "nss", "busy", "dio1", "rst", "txen", "rxen", "utx", "urx", "m0", "m1" };
    public static final String[] PIN_NAME = { "NSS", "BUSY", "DIO1", "NRST", "TXEN", "RXEN", "UART TX", "UART RX", "M0 / SET", "M1" };
    public static final String[] CHIP = { "SX126x (E22-M)", "SX128x (E28)", "LR11xx (E80)" };
    public static final String[] MOD = { "LoRa", "GFSK", "FLRC" };
    public static final String[] UCFG = { "transparentní", "EByte registry (M0/M1)", "AT příkazy", "EByte E32 (M0/M1)" };

    public int role, iface, chip, ucfg, mod, sf = 7, cr = 5, sync = 0x12, pre = 8, dio2, baud = 9600;
    public double freq = 434.5, bw = 125, br = 9.6, fdev = 2.4, pwr = 10, pa = 0, gain = 2.15, duty = 10, tcxo = 1.8;
    public String at = "";
    public int rate = 50;                                  // ELRS Hz; logger: 1 bod za rate*20 ms
    public int[] pins = { -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 };

    public RadioCfg copy() { RadioCfg c = new RadioCfg(); try { c.read(toJson()); } catch (JSONException ignored) { } return c; }

    static RadioCfg mk(int iface, int chip, int mod, double f, double bw, int sf, int cr, double br, double fdev, double pwr, double pa, double duty, int ucfg, int baud, String at) {
        RadioCfg c = new RadioCfg(); c.iface = iface; c.chip = chip; c.mod = mod; c.freq = f; c.bw = bw; c.sf = sf; c.cr = cr; c.br = br; c.fdev = fdev; c.pwr = pwr; c.pa = pa; c.duty = duty;
        c.ucfg = ucfg; c.baud = baud; c.pre = mod == LORA ? 8 : 4; c.tcxo = chip == SX128X ? 0 : 1.8; c.at = at == null ? "" : at; return c;
    }
    static RadioCfg mk(int iface, int chip, int mod, double f, double bw, int sf, int cr, double br, double fdev, double pwr, double pa, double duty) { return mk(iface, chip, mod, f, bw, sf, cr, br, fdev, pwr, pa, duty, U_NONE, 9600, null); }
    static RadioCfg fn(RadioCfg c, int role, int sync, int pre, int rate) { c.role = role; c.sync = sync; if (pre > 0) c.pre = pre; if (rate > 0) c.rate = rate; return c; }

    /** Predvolby ve stejnem poradi jako firmware (op "preset" id). */
    public static final String[] PRESET_NAME = {
            "RTK 434,5 MHz GFSK 9,6k – E22-400M22S", "RTK 434,5 MHz GFSK 9,6k – E22-400M30S", "RTK 2,4 GHz FLRC 650k – E28-2G4M27SX", "RTK 2,4 GHz LoRa SF6/812 – E28-2G4M27SX",
            "RTK 869,525 MHz GFSK 50k – E80 (LR11xx)", "Spojení 869,525 MHz LoRa SF7/125 – E80 (LR11xx)", "Spojení 2,4 GHz LoRa SF7/812 – E28-2G4M27SX", "Spojení 2,4 GHz LoRa SF7/812 – E80 (LR11xx)",
            "Spojení 433 LoRa SF9/125 – E22-400M22S", "RTK + spojení 434,5 GFSK 9,6k – E22 (jeden modul)", "UART E22-400T (EByte registry) 434,125 / 9,6k", "UART HC-12 433 (AT, FU3)",
            "UART transparentní modul (bez konfigurace)", "UART AT vlastní příkazy",
            "Meshtastic LongFast EU 869,525 – E22-900M", "Meshtastic MediumFast EU 869,525 – E22-900M", "Meshtastic ShortFast EU 869,525 – E22-900M", "Meshtastic LongFast EU 869,525 – E80 (LR11xx)",
            "MeshCore EU/UK Narrow 869,618 – E22-900M", "MeshCore EU/UK Narrow 869,618 – E80 (LR11xx)", "Meshtastic přes UART (Serial TEXTMSG 38400)", "ExpressLRS vysílač – CRSF UART 400000",
            "GPS logger – NMEA z UART 9600", "GPS logger – interní (všechny zdroje)", "ESP-NOW korekce RTK (0xE5)", "ESP-NOW tunel kokpitu (0xDE / 0xD7 / 0xE7)", "GPS logger – ESP-NOW telemetrie dronu",
            "Spektrum 433 MHz – E22-400M (SX126x)", "Spektrum 868 MHz – E22-900M (SX126x)", "Spektrum 2,4 GHz – E28 (SX128x)", "Spektrum sub-GHz – E80 (LR11xx)",
            "Remote ID dronů – Wi-Fi + Bluetooth ESP32", "433 OOK ovladače (učení / přehrání)", "IR transceiver (učení / přehrání)",
            // ---- slot 1: EByte E32-400 (UART)
            "RTK E32-400 UART 434,125 MHz 2,4k (korekce)", "Spojení E32-400 UART 434,125 MHz 9,6k (telemetrie)", "RTK + spojení E32-400 UART 434,125 MHz 2,4k",
            // ---- slot 2: EByte E80-400M2213S (SPI, LR1121)
            "RTK E80-400 434,5 MHz GFSK 9,6k (korekce)", "Spojení E80-400 434,5 MHz LoRa SF7/125 (telemetrie)", "RTK E80-400 2,4 GHz LoRa SF7/812 (korekce)",
            "MAROS LRS E80-400 2,4 GHz (RC vysílač)", "GPS bakon příjem E80-400 869,525 LoRa SF9/125",
            // ---- slot 3: EByte E22-900M22S (SPI, SX1262)
            "RTK E22-900 869,525 MHz GFSK 50k (korekce)", "Spojení E22-900 869,525 MHz LoRa SF7/125 (telemetrie)", "RTK + spojení E22-900 869,525 MHz GFSK 50k",
            "Meshtastic CZ LongFast 869,525 – E22-900M (veřejná)", "MeshCore CZ Public 869,618 – E22-900M (veřejná)",
            "MAROS LRS E22-900 868 MHz (RC vysílač)", "GPS bakon příjem E22-900 869,525 LoRa SF9/125",
            "MAROS LRS E80-400 433 MHz (RC vysílač)" };
    public static final String[] PRESET_NOTE = {
            "korekce: kanál do 25 kHz, 10 mW, bez omezení doby vysílání (~1,2 kB/s)", "jako výše, modul 1 W stažený na 10 mW (čip ~2 dBm)", "korekce: velká propustnost, 100 mW e.i.r.p. (17 dBm + 3 dBi)",
            "korekce: odolnější než FLRC, ~30 kb/s", "500 mW pásmo 869,4–869,65 (10 %), širší kanál: ověřit VO-R/10 odst. 6", "telemetrie / povely, dlouhý dosah, 10 %",
            "telemetrie / povely, nízká latence", "LR1121 v pásmu 2,4 GHz (13 dBm)", "malý výkon, dlouhý dosah, pomalé (10 mW, 10 %)", "korekce i telemetrie jedním modulem (poloviční duplex)",
            "modul E22-xxxT: M0/M1 konfigurace, kanál z kmitočtu, vzduch 9,6 kb/s", "HC-12: SET pin = M0, kanál 1 (433,4 MHz), P4 = 8 dBm", "modul už nastavený jinde, jen data 9600 Bd", "napiš vlastní AT příkazy oddělené středníkem",
            "veřejná síť Meshtastic: SF11 / 250 kHz / 4/5, kanál LongFast, klíč AQ==", "SF9 / 250 kHz (města, víc uzlů)", "SF7 / 250 kHz (krátký dosah, rychlé)", "jako LongFast, modul LR1121 (experimentální ovladač)",
            "veřejná síť MeshCore: 62,5 kHz / SF8 / 4/8, kanál Public", "jako výše, modul LR1121 (experimentální ovladač)", "uzel s Meshtastic firmwarem, Serial modul v režimu TEXTMSG: zprávy primárního kanálu",
            "modul ELRS TX (2,4 GHz nebo 868 MHz): RC kanály 50 Hz z telefonu, telemetrie zpět", "GPS modul nebo rádio s NMEA: GGA / RMC", "base GNSS, dron 0xE7, ELRS GPS, polohy z Meshtastic a MeshCore",
            "vestavěné ESP-NOW čipu ESP32: korekce do dronu (dosah Wi-Fi)", "povely kokpitu do rádiových slotů a telemetrie dronu zpět do ESP-NOW", "polohy z telemetrie 0xE7, která přijde přes ESP-NOW",
            "síla signálu 430–440 MHz po 25 kHz (jen příjem)", "863–870 MHz po 25 kHz (mesh, senzory, LoRaWAN)", "2400–2483,5 MHz po 500 kHz (Wi-Fi, ELRS, ovladače)", "863–870 MHz po 25 kHz (experimentální ovladač)",
            "drony v okolí: ID, poloha, výška, rychlost, poloha pilota (EU 2019/945)", "čtení a přehrání vlastních OOK ovladačů s pevným kódem: OOK RX + TX modul na GPIO", "univerzální IR ovladač: IR přijímač + IR LED na GPIO, nosná 38 kHz",
            "slot 1: korekce RTK transparentním modulem E32, kanál do 25 kHz, 10 mW, bez omezení doby vysílání", "slot 1: obousměrné řízení a telemetrie modulem E32, vzduch 9,6 kb/s", "slot 1: korekce i telemetrie jedním modulem E32 (poloviční duplex)",
            "slot 2: korekce RTK na 70cm, kanál do 25 kHz, 10 mW, bez omezení doby vysílání", "slot 2: řízení a telemetrie na 70cm, 10 mW, klíčovací poměr 10 %", "slot 2: korekce RTK na 2,4 GHz, velká propustnost, nízká latence",
            "slot 2: RC kanály z telefonu, LoRa SF6/812, 32 kanálů s přeskakováním, 50 Hz, 10 mW e.i.r.p.; přijímač E28 / E80, párovací fráze v poli AT", "slot 2: příjem polohových bakonů (telemetrie 0xE7) do loggeru, jen příjem",
            "slot 3: korekce RTK na 868, 500 mW pásmo 869,4–869,65 (10 %), kanál nad 25 kHz – ověřit VO-R/10", "slot 3: řízení a telemetrie na 868, dlouhý dosah, 10 %", "slot 3: korekce i telemetrie jedním modulem (poloviční duplex)",
            "slot 3: česká veřejná síť Meshtastic (LongFast), privátní kanál nastav klíčem PSK v nastavení slotu", "slot 3: česká veřejná síť MeshCore (Public), privátní kanály a kontakty v nastavení slotu",
            "slot 3: RC kanály z telefonu, GFSK 100k na 869,525, 25 Hz, do 500 mW e.r.p. / 10 %; přijímač E22-900M, párovací fráze v poli AT", "slot 3: příjem polohových bakonů (telemetrie 0xE7) do loggeru, jen příjem",
            "slot 2: RC kanály z telefonu, GFSK 9,6k, 8 kanálů 434,10–434,66, 20 Hz, 10 mW e.r.p. bez omezení doby; přijímač E22-400M" };
    public static RadioCfg preset(int i) {
        switch (i) {
            case 0: return mk(SPI, SX126X, GFSK, 434.5, 0, 7, 5, 9.6, 2.4, 10, 0, 100);
            case 1: return mk(SPI, SX126X, GFSK, 434.5, 0, 7, 5, 9.6, 2.4, 10, 8, 100);
            case 2: return mk(SPI, SX128X, FLRC, 2440, 0, 7, 3, 650, 0, 17, 14, 10);
            case 3: return mk(SPI, SX128X, LORA, 2440, 812.5, 6, 5, 0, 0, 17, 14, 10);
            case 4: return mk(SPI, LR11XX, GFSK, 869.525, 0, 7, 5, 50, 25, 22, 0, 10);
            case 5: return mk(SPI, LR11XX, LORA, 869.525, 125, 7, 5, 0, 0, 22, 0, 10);
            case 6: return mk(SPI, SX128X, LORA, 2440, 812.5, 7, 5, 0, 0, 17, 14, 10);
            case 7: return mk(SPI, LR11XX, LORA, 2440, 812.5, 7, 5, 0, 0, 13, 0, 10);
            case 8: return mk(SPI, SX126X, LORA, 433.775, 125, 9, 5, 0, 0, 10, 0, 10);
            case 9: return mk(SPI, SX126X, GFSK, 434.5, 0, 7, 5, 9.6, 2.4, 10, 0, 100);
            case 10: return mk(UART, SX126X, LORA, 434.125, 0, 7, 5, 9.6, 0, 10, 0, 10, U_EBYTE, 9600, null);
            case 11: return mk(UART, SX126X, GFSK, 433.4, 0, 7, 5, 15, 0, 8, 0, 10, U_AT, 9600, "AT+B9600;AT+C001;AT+FU3;AT+P4");
            case 12: return mk(UART, SX126X, LORA, 434.0, 0, 7, 5, 2.4, 0, 10, 0, 10, U_NONE, 9600, null);
            case 13: return mk(UART, SX126X, LORA, 868.0, 125, 7, 5, 0, 0, 10, 0, 1, U_AT, 115200, "AT");
            case 14: return fn(mk(SPI, SX126X, LORA, 869.525, 250, 11, 5, 0, 0, 20, 0, 10), R_MESHT, 0x2B, 16, 0);
            case 15: return fn(mk(SPI, SX126X, LORA, 869.525, 250, 9, 5, 0, 0, 20, 0, 10), R_MESHT, 0x2B, 16, 0);
            case 16: return fn(mk(SPI, SX126X, LORA, 869.525, 250, 7, 5, 0, 0, 20, 0, 10), R_MESHT, 0x2B, 16, 0);
            case 17: return fn(mk(SPI, LR11XX, LORA, 869.525, 250, 11, 5, 0, 0, 20, 0, 10), R_MESHT, 0x2B, 16, 0);
            case 18: return fn(mk(SPI, SX126X, LORA, 869.618, 62.5, 8, 8, 0, 0, 20, 0, 10), R_MESHC, 0x12, 16, 0);
            case 19: return fn(mk(SPI, LR11XX, LORA, 869.618, 62.5, 8, 8, 0, 0, 20, 0, 10), R_MESHC, 0x12, 16, 0);
            case 20: return fn(mk(UART, SX126X, LORA, 869.525, 250, 11, 5, 0, 0, 20, 0, 10, U_NONE, 38400, null), R_MESHT, 0x12, 0, 0);
            case 21: return fn(mk(UART, SX128X, LORA, 2440, 812.5, 6, 5, 0, 0, 20, 0, 100, U_NONE, 400000, null), R_ELRS, 0x12, 0, 50);
            case 22: return fn(mk(UART, SX126X, LORA, 434, 0, 7, 5, 0, 0, 0, 0, 0, U_NONE, 9600, null), R_GPSLOG, 0x12, 0, 50);
            case 23: return fn(mk(INTERN, SX126X, LORA, 0, 0, 7, 5, 0, 0, 0, 0, 0), R_GPSLOG, 0x12, 0, 50);
            case 24: return fn(mk(ESPNOW, SX126X, LORA, 2412, 0, 7, 5, 0, 0, 0, 0, 100), R_RTK_TX, 0x12, 0, 0);
            case 25: return fn(mk(ESPNOW, SX126X, LORA, 2412, 0, 7, 5, 0, 0, 0, 0, 100), R_LINK, 0x12, 0, 0);
            case 26: return fn(mk(ESPNOW, SX126X, LORA, 2412, 0, 7, 5, 0, 0, 0, 0, 100), R_GPSLOG, 0x12, 0, 50);
            case 27: return fn(mk(SPI, SX126X, LORA, 433.0, 62.5, 7, 5, 0, 0, 0, 0, 0), R_SCAN, 0x12, 0, 0);
            case 28: return fn(mk(SPI, SX126X, LORA, 868.0, 62.5, 7, 5, 0, 0, 0, 0, 0), R_SCAN, 0x12, 0, 0);
            case 29: return fn(mk(SPI, SX128X, LORA, 2440, 203.125, 7, 5, 0, 0, 0, 0, 0), R_SCAN, 0x12, 0, 0);
            case 30: return fn(mk(SPI, LR11XX, LORA, 868.0, 62.5, 7, 5, 0, 0, 0, 0, 0), R_SCAN, 0x12, 0, 0);
            case 31: return fn(mk(INTERN, SX126X, LORA, 0, 0, 7, 5, 0, 0, 0, 0, 0), R_RID, 0x12, 0, 0);
            case 32: return fn(mk(INTERN, SX126X, LORA, 433.92, 0, 7, 5, 0, 0, 10, 0, 10), R_RF433, 0x12, 0, 8);
            case 34: return fn(mk(UART, SX126X, LORA, 434.125, 0, 7, 5, 2.4, 0, 10, 0, 100, U_E32, 9600, null), R_RTK_TX, 0x12, 0, 0);
            case 35: return fn(mk(UART, SX126X, LORA, 434.125, 0, 7, 5, 9.6, 0, 10, 0, 100, U_E32, 9600, null), R_LINK, 0x12, 0, 0);
            case 36: return fn(mk(UART, SX126X, LORA, 434.125, 0, 7, 5, 2.4, 0, 10, 0, 100, U_E32, 9600, null), R_RTK_LINK, 0x12, 0, 0);
            case 37: return fn(mk(SPI, LR11XX, GFSK, 434.5, 0, 7, 5, 9.6, 2.4, 10, 0, 100), R_RTK_TX, 0x12, 0, 0);
            case 38: return fn(mk(SPI, LR11XX, LORA, 434.5, 125, 7, 5, 0, 0, 10, 0, 10), R_LINK, 0x12, 0, 0);
            case 39: return fn(mk(SPI, LR11XX, LORA, 2440, 812.5, 7, 5, 0, 0, 13, 0, 10), R_RTK_TX, 0x12, 0, 0);
            case 40: return fn(mk(SPI, LR11XX, LORA, 2440, 812.5, 6, 5, 0, 0, 7.8, 0, 100), R_OPENLRS, 0x12, 0, 0);
            case 41: return fn(mk(SPI, LR11XX, LORA, 869.525, 125, 9, 5, 0, 0, 0, 0, 0), R_GPSBCN, 0x12, 0, 0);
            case 42: return fn(mk(SPI, SX126X, GFSK, 869.525, 0, 7, 5, 50, 25, 22, 0, 10), R_RTK_TX, 0x12, 0, 0);
            case 43: return fn(mk(SPI, SX126X, LORA, 869.525, 125, 7, 5, 0, 0, 22, 0, 10), R_LINK, 0x12, 0, 0);
            case 44: return fn(mk(SPI, SX126X, GFSK, 869.525, 0, 7, 5, 50, 25, 22, 0, 10), R_RTK_LINK, 0x12, 0, 0);
            case 45: return fn(mk(SPI, SX126X, LORA, 869.525, 250, 11, 5, 0, 0, 20, 0, 10), R_MESHT, 0x2B, 16, 0);
            case 46: return fn(mk(SPI, SX126X, LORA, 869.618, 62.5, 8, 8, 0, 0, 20, 0, 10), R_MESHC, 0x12, 16, 0);
            case 47: return fn(mk(SPI, SX126X, GFSK, 869.525, 0, 7, 5, 100, 50, 22, 0, 10), R_OPENLRS, 0x12, 0, 0);
            case 48: return fn(mk(SPI, SX126X, LORA, 869.525, 125, 9, 5, 0, 0, 0, 0, 0), R_GPSBCN, 0x12, 0, 0);
            case 49: return fn(mk(SPI, LR11XX, GFSK, 434.10, 0, 7, 5, 9.6, 2.4, 10, 0, 100), R_OPENLRS, 0x12, 0, 0);
            default: return fn(mk(INTERN, SX126X, LORA, 0, 0, 7, 5, 0, 0, 0, 0, 0), R_IR, 0x12, 0, 38);
        }
    }

    // ------------------------------------------------------------ vypocty (stejne vzorce jako firmware)
    public double occBw() { if (iface == ESPNOW) return 20000; if (iface == INTERN) return 0; return mod == LORA ? bw : mod == GFSK ? 2 * (fdev + br / 2) : br * 1.2; }
    public double airtimeMs(int n) {
        int len = n + 7;
        if (iface == ESPNOW) return len * 8 / 1000.0 + 0.3;
        if (iface == INTERN) return 0;
        if (iface == UART) { double r = br > 0.1 ? br : 2.4; return (len * 8 + 64) / r; }
        if (mod == LORA) {
            double ts = Math.pow(2, sf) / (bw * 1000); boolean ldro = ts * 1000 > 16; double de = ldro ? 1 : 0;
            double num = 8.0 * len - 4.0 * sf + 28 + 16;
            double pl = 8 + Math.max(Math.ceil(num / (4.0 * (sf - 2 * de))) * cr, 0);
            double p = pre + (sf <= 6 ? 6.25 : 4.25);
            return (p + pl) * ts * 1000;
        }
        if (mod == GFSK) return (pre * 8 + 32 + (len + 3) * 8) / br;
        double crf = cr == 2 ? 2 : cr == 3 ? 4.0 / 3 : 1;
        return (pre * 8 + 21 + 32 + (len + 2) * 8 * crf + 6) / br;
    }
    public double sens() {
        if (iface == ESPNOW) return -92;
        if (iface == INTERN || (mod == LORA && bw < 1)) return 0;
        if (mod == LORA) { double snr = sf <= 5 ? -2.5 : -5 - 2.5 * (sf - 6); return -174 + 10 * Math.log10(bw * 1000) + 6 + snr; }
        if (mod == GFSK) return -174 + 10 * Math.log10(Math.max(occBw(), br) * 1000) + 6 + 10;
        return -174 + 10 * Math.log10(br * 1000) + 6 + 8;
    }
    public double eirp() { return pwr + gain; }
    public double erp() { return pwr + gain - 2.15; }
    public double rangeM() { if (iface == INTERN || sens() >= 0 || freq < 1) return 0; double loss = eirp() + gain - sens() - 30; return Math.pow(10, (loss - 20 * Math.log10(freq) - 32.44) / 20) * 1000; }

    /** {uroven 0 OK / 1 upozorneni / 2 zakazano, max klicovaci pomer %} + text v t[0]. */
    public double[] legal(String[] t) {
        double f = freq, h = occBw() / 2000, lo = f - h + 0.0005, hi = f + h - 0.0005, p = erp(), pi = eirp();
        String s; double lv, d;
        if (role == R_RF433) { lv = 0; d = 10; s = "433,92 MHz OOK: jen vlastní zařízení s pevným kódem, 10 mW / 10 %"; }
        else if (role == R_IR) { lv = 0; d = 100; s = "optické (IR), bez rádia"; }
        else if (role == R_SCAN || role == R_RID || role == R_GPSBCN) { lv = 0; d = 100; s = "jen příjem"; }
        else if (iface == ESPNOW) { lv = 0; d = 100; s = "ESP-NOW: Wi-Fi rádio ESP32 (2,4 GHz, výkon podle Wi-Fi)"; }
        else if (iface == INTERN) { lv = 0; d = 100; s = "bez rádia (interní funkce)"; }
        else if (role == R_GPSLOG) { lv = 0; d = 100; s = "jen příjem (logger)"; }
        else if (role == R_ELRS) { lv = 1; d = 100; s = "ELRS: pásmo a výkon nastav v modulu (EU LBT, 2,4 GHz do 100 mW / 868 MHz do 25 mW)"; }
        else if (role == R_MESHT && iface == UART) { lv = 1; d = 100; s = "Meshtastic uzel: oblast EU_868 nastav v jeho aplikaci"; }
        else if (lo >= 433.05 && hi <= 434.79) {
            if (lo >= 434.04 && occBw() <= 25 && p <= 10.05) { lv = 0; d = 100; s = "434,04–434,79 MHz, kanál do 25 kHz, 10 mW e.r.p.: bez omezení doby vysílání"; }
            else if (p <= 0.05) { lv = 0; d = 100; s = "433 MHz, 1 mW e.r.p.: bez omezení"; }
            else if (p <= 10.05) { lv = 0; d = 10; s = "433 MHz, 10 mW e.r.p.: klíčovací poměr do 10 %"; }
            else { lv = 2; d = 0; s = "433 MHz: výkon nad 10 mW e.r.p. není dovolen"; }
        } else if (lo >= 863 && hi <= 870) {
            if (lo >= 869.4 && hi <= 869.65) {
                if (p > 27.05) { lv = 2; d = 0; s = "869,4–869,65 MHz: výkon nad 500 mW e.r.p."; }
                else if (occBw() > 25) { lv = 1; d = 10; s = "869,4–869,65 MHz, 500 mW, 10 %; kanál širší než 25 kHz – ověřit VO-R/10 odst. 6"; }
                else { lv = 0; d = 10; s = "869,4–869,65 MHz: do 500 mW e.r.p., klíčovací poměr 10 %"; }
            } else if (lo >= 869.7 && hi <= 870 && p <= 7) { lv = 0; d = 100; s = "869,7–870 MHz, 5 mW: bez omezení"; }
            else if (p > 14.05) { lv = 2; d = 0; s = "863–870 MHz mimo 869,4–869,65: nejvýš 25 mW e.r.p."; }
            else if (lo >= 868 && hi <= 868.6) { lv = 0; d = 1; s = "868,0–868,6 MHz, 25 mW: klíčovací poměr 1 %"; }
            else { lv = 0; d = 0.1; s = "863–870 MHz, 25 mW: klíčovací poměr 0,1 %"; }
        } else if (lo >= 2400 && hi <= 2483.5) {
            if (pi > 20.05) { lv = 2; d = 0; s = "2,4 GHz: výkon nad 100 mW e.i.r.p."; }
            else if (pi <= 10.05) { lv = 0; d = 100; s = "2,4 GHz do 10 mW e.i.r.p.: bez omezení"; }
            else { lv = 0; d = 10; s = "2,4 GHz do 100 mW e.i.r.p., neadaptivní: využití média do 10 %"; }
        } else if (f >= 902 && f <= 928) { lv = 2; d = 0; s = "915 MHz je americké pásmo – v ČR nepovoleno (použij 868 MHz)"; }
        else { lv = 2; d = 0; s = "kmitočet mimo pásma pro zařízení krátkého dosahu v ČR"; }
        if (t != null) t[0] = s;
        return new double[] { lv, d };
    }
    public double dutyEff() { return Math.min(duty, legal(null)[1]); }
    public double throughput() { double t = airtimeMs(240); return t > 0 ? 240 / (t / 1000) * dutyEff() / 100 : 0; }

    /** Kontrola jako firmware check(): chyba = text, OK = null. */
    public String check() {
        int r = role;
        if (iface == INTERN && r != R_GPSLOG && r != R_RID && r != R_RF433 && r != R_IR && r != R_OFF) return "interní slot: GPS logger, Remote ID, 433 OOK, IR";
        if ((r == R_RF433 || r == R_IR) && iface != INTERN) return "433 OOK / IR: interní (GPIO moduly)";
        if (r == R_SCAN && iface != SPI) return "spektrální skener: SPI modul";
        if (r == R_OPENLRS && iface != SPI) return "MAROS LRS vysílač: SPI modul (vlastní modem)";
        if (r == R_GPSBCN && iface != SPI) return "GPS bakon příjem: SPI modul";
        if (iface == ESPNOW && !(r == R_RTK_TX || r == R_RTK_RX || r == R_LINK || r == R_GPSLOG || r == R_OFF)) return "ESP-NOW: jen korekce RTK, tunel kokpitu nebo GPS logger";
        if (r == R_ELRS && iface != UART) return "ExpressLRS jen přes UART (CRSF k modulu ELRS TX)";
        if (r == R_MESHC && iface != SPI) return "MeshCore jen přímo na SPI modulu (SX126x / LR11xx)";
        if ((r == R_MESHT || r == R_MESHC) && iface == SPI && (mod != LORA || chip == SX128X)) return "Meshtastic / MeshCore: LoRa na SX126x nebo LR11xx (868 MHz)";
        if (r == R_GPSLOG && iface == SPI) return "GPS logger: UART (NMEA), ESP-NOW nebo interní";
        return null;
    }
    /** Funkce, ktere transport umi (pro pruvodce novym slotem). */
    public static int[] rolesFor(int iface) {
        switch (iface) {
            case SPI: return new int[] { R_RTK_TX, R_RTK_RX, R_LINK, R_RTK_LINK, R_MESHT, R_MESHC, R_SCAN, R_OPENLRS, R_GPSBCN };
            case UART: return new int[] { R_RTK_TX, R_RTK_RX, R_LINK, R_RTK_LINK, R_ELRS, R_MESHT, R_GPSLOG };
            case ESPNOW: return new int[] { R_RTK_TX, R_RTK_RX, R_LINK, R_GPSLOG };
            default: return new int[] { R_GPSLOG, R_RID, R_RF433, R_IR };
        }
    }
    /** Predvolby, ktere sedi k transportu a funkci (predvolby bez funkce = radiove pro RTK / spojeni). */
    public static java.util.List<Integer> presetsFor(int iface, int role) {
        java.util.List<Integer> o = new java.util.ArrayList<Integer>();
        boolean maros = role == R_RTK_TX || role == R_RTK_RX || role == R_LINK || role == R_RTK_LINK;
        for (int i = 0; i < PRESET_NAME.length; i++) { RadioCfg p = preset(i); if (p.iface != iface) continue; if (p.role == role || (p.role == R_OFF && maros)) o.add(i); }
        return o;
    }
    /** Ktere piny slot potrebuje (indexy do PIN_KEY). */
    public static int[] pinsFor(int iface, int role) {
        if (iface == SPI) return new int[] { 0, 1, 2, 3, 4, 5 };
        if (iface == UART) return role == R_ELRS || role == R_GPSLOG || role == R_MESHT ? new int[] { 6, 7 } : new int[] { 6, 7, 8, 9 };
        if (iface == INTERN && (role == R_RF433 || role == R_IR)) return new int[] { 6, 7 };
        return new int[0];
    }

    /** Souhrn pro panel: "doba 240 B · propustnost · dosah · povolenost". */
    public String summary() {
        String[] t = new String[1]; double[] l = legal(t);
        return String.format(Locale.US, "240 B za %.0f ms · %.0f B/s · citlivost %.0f dBm · dosah ~%s · %s", airtimeMs(240), throughput(), sens(), km(rangeM()),
                (l[0] == 2 ? "ZAKÁZÁNO: " : l[0] == 1 ? "POZOR: " : "") + t[0]);
    }
    static String km(double m) { return m >= 1000 ? String.format(Locale.US, "%.1f km", m / 1000) : String.format(Locale.US, "%.0f m", m); }

    // ------------------------------------------------------------ JSON (stejne klice jako firmware)
    public void read(JSONObject o) {
        role = o.optInt("role", role); iface = o.optInt("iface", iface); chip = o.optInt("chip", chip); ucfg = o.optInt("ucfg", ucfg); mod = o.optInt("mod", mod);
        sf = o.optInt("sf", sf); cr = o.optInt("cr", cr); sync = o.optInt("sync", sync); pre = o.optInt("pre", pre); dio2 = o.optInt("dio2", dio2); baud = o.optInt("baud", baud);
        freq = o.optDouble("freq", freq); bw = o.optDouble("bw", bw); br = o.optDouble("br", br); fdev = o.optDouble("fdev", fdev); pwr = o.optDouble("pwr", pwr); pa = o.optDouble("pa", pa);
        gain = o.optDouble("gain", gain); duty = o.optDouble("duty", duty); tcxo = o.optDouble("tcxo", tcxo); at = o.optString("at", at); rate = o.optInt("rate", rate);
        JSONObject p = o.optJSONObject("pins"); if (p != null) for (int i = 0; i < 10; i++) pins[i] = p.optInt(PIN_KEY[i], pins[i]);
        for (int i = 0; i < 10; i++) if (o.has(PIN_KEY[i])) pins[i] = o.optInt(PIN_KEY[i], pins[i]);
    }
    public JSONObject toJson() throws JSONException {
        JSONObject o = new JSONObject();
        o.put("role", role).put("iface", iface).put("chip", chip).put("ucfg", ucfg).put("mod", mod).put("sf", sf).put("cr", cr).put("sync", sync).put("pre", pre).put("dio2", dio2).put("baud", baud)
                .put("freq", freq).put("bw", bw).put("br", br).put("fdev", fdev).put("pwr", pwr).put("pa", pa).put("gain", gain).put("duty", duty).put("tcxo", tcxo).put("at", at).put("rate", rate);
        for (int i = 0; i < 10; i++) o.put(PIN_KEY[i], pins[i]);
        return o;
    }
    /** Role prijimace k roli vysilace na base (Nastavit prijimace stejne). */
    public static int peerRole(int r) { return r == R_RTK_TX ? R_RTK_RX : r; }
}
