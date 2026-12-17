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
        int chk = 0; for (int i = 0; i < RadioCfg.PRESET_NAME.length; i++) if (RadioCfg.preset(i).check() != null) chk++;
        check(bad == 0 && chk == 0 && RadioCfg.PRESET_NAME.length == 27 && RadioCfg.PRESET_NOTE.length == 27, "27 předvoleb, všechny platné a povolené (jako firmware)");
        RadioCfg mt = RadioCfg.preset(14); check(mt.role == RadioCfg.R_MESHT && mt.sync == 0x2B && mt.pre == 16 && mt.legal(null)[0] == 1 && mt.legal(null)[1] == 10, "Meshtastic LongFast EU: 869,525 / 250 kHz, sync 0x2B, 10 % (širší kanál = upozornění)");
        RadioCfg mc = RadioCfg.preset(18); check(mc.role == RadioCfg.R_MESHC && mc.cr == 8 && mc.legal(null)[0] == 1, "MeshCore EU Narrow 869,618 / 62,5 kHz / SF8 / 4/8");
        check(RadioCfg.presetsFor(RadioCfg.UART, RadioCfg.R_ELRS).size() == 1 && RadioCfg.presetsFor(RadioCfg.SPI, RadioCfg.R_LINK).contains(6) && !RadioCfg.presetsFor(RadioCfg.SPI, RadioCfg.R_LINK).contains(14)
                && RadioCfg.presetsFor(RadioCfg.ESPNOW, RadioCfg.R_RTK_TX).contains(24), "předvolby podle transportu a funkce (průvodce slotem)");
        RadioCfg e = RadioCfg.preset(21); e.pins[6] = 40; e.pins[7] = 40; RadioCfg e2 = new RadioCfg(); e2.read(e.toJson());
        check(e2.pins[6] == 40 && e2.pins[7] == 40 && e2.rate == 50 && e2.role == RadioCfg.R_ELRS && new RadioCfg().check() == null, "piny a rychlost ELRS v JSON tam a zpět");
        RadioCfg x = RadioCfg.preset(14); x.iface = RadioCfg.UART; x.role = RadioCfg.R_MESHC; check(x.check() != null, "MeshCore přes UART odmítnuto: " + x.check());
        RadioCfg j = RadioCfg.preset(11); RadioCfg k = new RadioCfg(); k.read(j.toJson());
        check(k.at.equals("AT+B9600;AT+C001;AT+FU3;AT+P4") && k.iface == RadioCfg.UART && k.ucfg == RadioCfg.U_AT, "JSON tam a zpět (HC-12 AT)");
        check(RadioCfg.peerRole(RadioCfg.R_RTK_TX) == RadioCfg.R_RTK_RX && RadioCfg.peerRole(RadioCfg.R_LINK) == RadioCfg.R_LINK, "role přijímače k roli base");
        System.out.println("  " + g.summary());
        if (fail) System.exit(1);
    }
}
