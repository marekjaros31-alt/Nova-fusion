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
        check(bad == 0 && chk == 0 && RadioCfg.PRESET_NAME.length == 34 && RadioCfg.PRESET_NOTE.length == 34, "27 předvoleb, všechny platné a povolené (jako firmware)");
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
        RadioCfg sc = RadioCfg.preset(29); check(sc.role == RadioCfg.R_SCAN && sc.iface == RadioCfg.SPI && sc.chip == RadioCfg.SX128X, "předvolba skener 2,4 GHz (SX128x)");
        RadioCfg rf = RadioCfg.preset(32); rf.pins[6] = 25; rf.pins[7] = 26; check(rf.role == RadioCfg.R_RF433 && rf.iface == RadioCfg.INTERN && rf.check() == null, "433 OOK: INTERN + piny OK");
        RadioCfg irc = RadioCfg.preset(33); check(irc.role == RadioCfg.R_IR && irc.rate == 38, "IR: nosná 38 kHz");
        boolean hasScan = false; for (int rr : RadioCfg.rolesFor(RadioCfg.SPI)) if (rr == RadioCfg.R_SCAN) hasScan = true;
        boolean hasRid = false, hasRf = false, hasIr = false; for (int rr : RadioCfg.rolesFor(RadioCfg.INTERN)) { if (rr == RadioCfg.R_RID) hasRid = true; if (rr == RadioCfg.R_RF433) hasRf = true; if (rr == RadioCfg.R_IR) hasIr = true; }
        check(hasScan && hasRid && hasRf && hasIr && RadioCfg.pinsFor(RadioCfg.INTERN, RadioCfg.R_IR).length == 2, "průvodce: skener na SPI, Remote ID / 433 / IR na interním");
        int chk2 = 0; for (int i = 0; i < RadioCfg.PRESET_NAME.length; i++) { RadioCfg p = RadioCfg.preset(i); p.pins[6] = 25; p.pins[7] = 26; if (p.check() != null) chk2++; }
        check(chk2 == 0, "všech 34 předvoleb platných (s piny)");
        if (fail) System.exit(1);
    }
}
