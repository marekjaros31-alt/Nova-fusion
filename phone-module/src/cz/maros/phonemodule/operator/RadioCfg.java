package cz.maros.phonemodule.operator;

import org.json.JSONException;
import org.json.JSONObject;

import java.util.Locale;

/**
 * Nastaveni radia MAROS (stejne jako firmware radio_cfg.h): predvolby, doba vysilani, propustnost, citlivost, odhad dosahu
 * a kontrola podle VO-R/10 (zjednodusene). Panel Komunikace z toho pocita nahled pred ulozenim. Ciste Java (host test RadioTest).
 */
public final class RadioCfg {
    public static final int SPI = 0, UART = 1, SX126X = 0, SX128X = 1, LR11XX = 2, U_NONE = 0, U_EBYTE = 1, U_AT = 2, LORA = 0, GFSK = 1, FLRC = 2;
    public static final int R_OFF = 0, R_RTK_TX = 1, R_RTK_RX = 2, R_LINK = 3, R_RTK_LINK = 4;
    public static final String[] ROLE = { "vypnuto", "RTK vysílač", "RTK přijímač", "spojení (povely + telemetrie)", "RTK + spojení (jeden modul)" };
    public static final String[] CHIP = { "SX126x (E22-M)", "SX128x (E28)", "LR11xx (E80)" };
    public static final String[] MOD = { "LoRa", "GFSK", "FLRC" };
    public static final String[] UCFG = { "transparentní", "EByte registry (M0/M1)", "AT příkazy" };

    public int role, iface, chip, ucfg, mod, sf = 7, cr = 5, sync = 0x12, pre = 8, dio2, baud = 9600;
    public double freq = 434.5, bw = 125, br = 9.6, fdev = 2.4, pwr = 10, pa = 0, gain = 2.15, duty = 10, tcxo = 1.8;
    public String at = "";

    public RadioCfg copy() { RadioCfg c = new RadioCfg(); try { c.read(toJson()); } catch (JSONException ignored) { } return c; }

    static RadioCfg mk(int iface, int chip, int mod, double f, double bw, int sf, int cr, double br, double fdev, double pwr, double pa, double duty, int ucfg, int baud, String at) {
        RadioCfg c = new RadioCfg(); c.iface = iface; c.chip = chip; c.mod = mod; c.freq = f; c.bw = bw; c.sf = sf; c.cr = cr; c.br = br; c.fdev = fdev; c.pwr = pwr; c.pa = pa; c.duty = duty;
        c.ucfg = ucfg; c.baud = baud; c.pre = mod == LORA ? 8 : 4; c.tcxo = chip == SX128X ? 0 : 1.8; c.at = at == null ? "" : at; return c;
    }
    static RadioCfg mk(int iface, int chip, int mod, double f, double bw, int sf, int cr, double br, double fdev, double pwr, double pa, double duty) { return mk(iface, chip, mod, f, bw, sf, cr, br, fdev, pwr, pa, duty, U_NONE, 9600, null); }

    /** Predvolby ve stejnem poradi jako firmware (op "preset" id). */
    public static final String[] PRESET_NAME = {
            "RTK 434,5 MHz GFSK 9,6k – E22-400M22S", "RTK 434,5 MHz GFSK 9,6k – E22-400M30S", "RTK 2,4 GHz FLRC 650k – E28-2G4M27SX", "RTK 2,4 GHz LoRa SF6/812 – E28-2G4M27SX",
            "RTK 869,525 MHz GFSK 50k – E80 (LR11xx)", "Spojení 869,525 MHz LoRa SF7/125 – E80 (LR11xx)", "Spojení 2,4 GHz LoRa SF7/812 – E28-2G4M27SX", "Spojení 2,4 GHz LoRa SF7/812 – E80 (LR11xx)",
            "Spojení 433 LoRa SF9/125 – E22-400M22S", "RTK + spojení 434,5 GFSK 9,6k – E22 (jeden modul)", "UART E22-400T (EByte registry) 434,125 / 9,6k", "UART HC-12 433 (AT, FU3)",
            "UART transparentní modul (bez konfigurace)", "UART AT vlastní příkazy" };
    public static final String[] PRESET_NOTE = {
            "korekce: kanál do 25 kHz, 10 mW, bez omezení doby vysílání (~1,2 kB/s)", "jako výše, modul 1 W stažený na 10 mW (čip ~2 dBm)", "korekce: velká propustnost, 100 mW e.i.r.p. (17 dBm + 3 dBi)",
            "korekce: odolnější než FLRC, ~30 kb/s", "500 mW pásmo 869,4–869,65 (10 %), širší kanál: ověřit VO-R/10 odst. 6", "telemetrie / povely, dlouhý dosah, 10 %",
            "telemetrie / povely, nízká latence", "LR1121 v pásmu 2,4 GHz (13 dBm)", "malý výkon, dlouhý dosah, pomalé (10 mW, 10 %)", "korekce i telemetrie jedním modulem (poloviční duplex)",
            "modul E22-xxxT: M0/M1 konfigurace, kanál z kmitočtu, vzduch 9,6 kb/s", "HC-12: SET pin = M0, kanál 1 (433,4 MHz), P4 = 8 dBm", "modul už nastavený jinde, jen data 9600 Bd", "napiš vlastní AT příkazy oddělené středníkem" };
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
            default: return mk(UART, SX126X, LORA, 868.0, 125, 7, 5, 0, 0, 10, 0, 1, U_AT, 115200, "AT");
        }
    }

    // ------------------------------------------------------------ vypocty (stejne vzorce jako firmware)
    public double occBw() { return mod == LORA ? bw : mod == GFSK ? 2 * (fdev + br / 2) : br * 1.2; }
    public double airtimeMs(int n) {
        int len = n + 7;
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
        if (mod == LORA) { double snr = sf <= 5 ? -2.5 : -5 - 2.5 * (sf - 6); return -174 + 10 * Math.log10(bw * 1000) + 6 + snr; }
        if (mod == GFSK) return -174 + 10 * Math.log10(Math.max(occBw(), br) * 1000) + 6 + 10;
        return -174 + 10 * Math.log10(br * 1000) + 6 + 8;
    }
    public double eirp() { return pwr + gain; }
    public double erp() { return pwr + gain - 2.15; }
    public double rangeM() { double loss = eirp() + gain - sens() - 30; return Math.pow(10, (loss - 20 * Math.log10(freq) - 32.44) / 20) * 1000; }

    /** {uroven 0 OK / 1 upozorneni / 2 zakazano, max klicovaci pomer %} + text v t[0]. */
    public double[] legal(String[] t) {
        double f = freq, h = occBw() / 2000, lo = f - h, hi = f + h, p = erp(), pi = eirp();
        String s; double lv, d;
        if (lo >= 433.05 && hi <= 434.79) {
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
        gain = o.optDouble("gain", gain); duty = o.optDouble("duty", duty); tcxo = o.optDouble("tcxo", tcxo); at = o.optString("at", at);
    }
    public JSONObject toJson() throws JSONException {
        JSONObject o = new JSONObject();
        o.put("role", role).put("iface", iface).put("chip", chip).put("ucfg", ucfg).put("mod", mod).put("sf", sf).put("cr", cr).put("sync", sync).put("pre", pre).put("dio2", dio2).put("baud", baud)
                .put("freq", freq).put("bw", bw).put("br", br).put("fdev", fdev).put("pwr", pwr).put("pa", pa).put("gain", gain).put("duty", duty).put("tcxo", tcxo).put("at", at);
        return o;
    }
    /** Role prijimace k roli vysilace na base (Nastavit prijimace stejne). */
    public static int peerRole(int r) { return r == R_RTK_TX ? R_RTK_RX : r; }
}
