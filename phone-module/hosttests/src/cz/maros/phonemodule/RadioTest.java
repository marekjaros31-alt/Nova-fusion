package cz.maros.phonemodule;

import cz.maros.phonemodule.operator.RadioCfg;

/** RadioCfg (panel Komunikace): stejne vysledky jako firmware radio_cfg.h (tests/test_radio.cpp). */
public class RadioTest {
    static boolean fail;
    static void check(boolean ok, String m) { System.out.println((ok ? "ok   " : "FAIL ") + m); if (!ok) fail = true; }
    public static void main(String[] a) throws Exception {
        RadioCfg c = RadioCfg.preset(5); c.freq = 869.525; c.pwr = 14;
        check(Math.abs(c.airtimeMs(32) - 82.2) < 1, String.format("LoRa SF7/125 39 B: %.1f ms (firmware 82,2)", c.airtimeMs(32)));
        RadioCfg d = c.copy(); d.sf = 12; d.cr = 8; check(Math.abs(d.airtimeMs(32) - 2761) < 15, String.format("SF12 4/8: %.0f ms (firmware 2761)", d.airtimeMs(32)));
        RadioCfg g = RadioCfg.preset(0); String[] t = new String[1]; double[] l = g.legal(t);
        check(Math.abs(g.airtimeMs(240) - 215.0) < 3 && g.throughput() > 1000 && l[0] == 0 && l[1] == 100, String.format("GFSK 9,6k 434,5: %.0f ms, %.0f B/s, %s", g.airtimeMs(240), g.throughput(), t[0]));
        RadioCfg u = c.copy(); u.freq = 915; check(u.legal(null)[0] == 2, "915 MHz zakázáno");
        RadioCfg w = RadioCfg.preset(5); check(w.legal(null)[0] == 1 && w.dutyEff() == 10, "869,525 LoRa 125 kHz: upozornění, 10 %");
        int bad = 0; for (int i = 0; i < RadioCfg.PRESET_NAME.length; i++) if (RadioCfg.preset(i).legal(null)[0] == 2) bad++;
        check(bad == 0 && RadioCfg.PRESET_NAME.length == 14 && RadioCfg.PRESET_NOTE.length == 14, "14 předvoleb, všechny povolené (jako firmware)");
        RadioCfg j = RadioCfg.preset(11); RadioCfg k = new RadioCfg(); k.read(j.toJson());
        check(k.at.equals("AT+B9600;AT+C001;AT+FU3;AT+P4") && k.iface == RadioCfg.UART && k.ucfg == RadioCfg.U_AT, "JSON tam a zpět (HC-12 AT)");
        check(RadioCfg.peerRole(RadioCfg.R_RTK_TX) == RadioCfg.R_RTK_RX && RadioCfg.peerRole(RadioCfg.R_LINK) == RadioCfg.R_LINK, "role přijímače k roli base");
        System.out.println("  " + g.summary());
        if (fail) System.exit(1);
    }
}
