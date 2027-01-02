package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.content.Intent;
import android.graphics.Color;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.Editable;
import android.text.InputType;
import android.text.TextWatcher;
import android.view.Window;
import android.view.WindowManager;
import android.widget.EditText;
import android.widget.HorizontalScrollView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.TreeMap;

/**
 * Panel Komunikace: sloty radioveho uzlu MAROS. RTK base station = hlavni komunikacni uzel (az 20 slotu), Sensor Hub Drone = prijimac.
 * Slot = transport (SPI modul / UART modul / ESP-NOW cipu / interni) + funkce (RTK, tunel kokpitu, ExpressLRS, Meshtastic, MeshCore, GPS logger).
 * Pruvodce novym slotem (transport -> funkce -> predvolba -> piny), piny kazdeho slotu, predvolby, rucni nastaveni s nahledem,
 * ping, restart, smazani; z karty slotu se otevre pracovni panel funkce (ELRS ovladac, Komunikacni centrum, Logger).
 */
public class RadioActivity extends Activity implements RadioNet.Listener {
    private final Handler h = new Handler();
    private float d;
    private LinearLayout nodeBar, body;
    private TextView info;
    private RadioNet net;

    static final class NodeSt { String name = "", ip = ""; boolean base; JSONObject node; final TreeMap<Integer, JSONObject> slot = new TreeMap<Integer, JSONObject>(); long at; }
    private final LinkedHashMap<String, NodeSt> nodes = new LinkedHashMap<String, NodeSt>();
    private String sel;
    private long lastDisc;
    private String renderedSig = "";
    private boolean renderQueued;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        net = new RadioNet(h, this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = RadioNet.bar(this, "Komunikace");
        bar.addView(RadioNet.btn(this, "Centrum", 0xFF6A1B9A, new Runnable() { public void run() { open(MeshActivity.class, null, -1); } }), RadioNet.fixed(this, 78));
        bar.addView(RadioNet.btn(this, "Logger", 0xFF00695C, new Runnable() { public void run() { NodeSt n = cur(); open(LogActivity.class, n, -1); } }), RadioNet.fixed(this, 70));
        bar.addView(RadioNet.btn(this, "Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), RadioNet.fixed(this, 62));
        root.addView(bar);
        HorizontalScrollView hs = new HorizontalScrollView(this);
        nodeBar = new LinearLayout(this); hs.addView(nodeBar);
        root.addView(hs, new LinearLayout.LayoutParams(-1, (int) (48 * d)));
        info = new TextView(this); info.setTextColor(0xFFB0BEC5); info.setTextSize(12); info.setPadding((int) (10 * d), (int) (4 * d), (int) (10 * d), (int) (4 * d));
        info.setText("Hledám uzly (RTK base station, Sensor Hub Drone) na Wi-Fi…");
        root.addView(info);
        ScrollView sv = new ScrollView(this);
        body = new LinearLayout(this); body.setOrientation(LinearLayout.VERTICAL); body.setPadding((int) (8 * d), 0, (int) (8 * d), (int) (8 * d));
        sv.addView(body);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
    }

    @Override protected void onResume() { super.onResume(); net.start(); h.post(tick); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(tick); net.stop(); }

    private NodeSt cur() { return sel == null ? null : nodes.get(sel); }
    private void discover() { lastDisc = SystemClock.uptimeMillis(); net.send(null, "get"); }

    private final Runnable tick = new Runnable() {
        public void run() {
            long now = SystemClock.uptimeMillis();
            if (now - lastDisc > 4000) discover();
            NodeSt n = cur(); if (n != null) net.send(n.ip, "get");
            if (net.error != null) info.setText("Síť: " + net.error);
            h.postDelayed(this, 1500);
        }
    };

    @Override public void onMsg(String ip, JSONObject o) {
        String m = o.optString("maros");
        if ("wire".equals(m) || "pair".equals(m)) { result(o); return; }
        if (!"radio".equals(m) && !"radioNode".equals(m)) return;
        String name = o.optString("node", ip); String key = name + "@" + ip;
        NodeSt n = nodes.get(key);
        if (n == null) { n = new NodeSt(); n.name = name; n.ip = ip; nodes.put(key, n); }
        n.base = o.optBoolean("base"); n.at = SystemClock.uptimeMillis();
        if (sel == null || (n.base && !nodes.get(sel).base)) sel = key;
        if ("radioNode".equals(m)) { n.node = o; n.slot.clear(); }          // nasleduji jen aktivni sloty
        else n.slot.put(o.optInt("slot", 0), o);
        if (!renderQueued) { renderQueued = true; h.postDelayed(new Runnable() { public void run() { renderQueued = false; render(); } }, 250); }
    }

    // ------------------------------------------------------------ zobrazeni
    private void render() {
        nodeBar.removeAllViews();
        for (final String k : new ArrayList<String>(nodes.keySet())) {
            NodeSt n = nodes.get(k); boolean on = SystemClock.uptimeMillis() - n.at < 6000;
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-2, -1); lp.rightMargin = (int) (4 * d);
            nodeBar.addView(RadioNet.btn(this, (k.equals(sel) ? "● " : "") + (n.base ? "Base: " : "Přijímač: ") + n.name + (on ? "" : " (neodpovídá)"), k.equals(sel) ? 0xFF1565C0 : 0xFF263340,
                    new Runnable() { public void run() { sel = k; renderedSig = ""; render(); } }), lp);
        }
        NodeSt n = cur();
        if (n == null) { info.setText("Žádný uzel zatím neodpověděl. Base station a Sensor Hub Drone musí být na stejné Wi-Fi (firmware 24.11.227+)."); return; }
        JSONObject ni = n.node; int max = ni != null ? ni.optInt("max", 2) : 2;
        StringBuilder sb = new StringBuilder();
        sb.append(n.base ? "Base station = hlavní komunikační uzel" : "Přijímač").append(String.format(Locale.US, " · slotů %d / %d", n.slot.size(), max));
        if (ni != null) {
            sb.append(" · SPI sběrnice ").append(ni.optBoolean("spi") ? "OK" : "nezapojena").append(" · volné UART ").append(ni.optInt("uartFree"));
            JSONObject lg = ni.optJSONObject("log"); if (lg != null && lg.optBoolean("on")) sb.append(" · logger ").append(lg.optLong("total")).append(" bodů");
            sb.append(" · Meshtastic ID ").append(ni.optString("me"));
            JSONArray rv = ni.optJSONArray("resv");
            if (rv != null && rv.length() > 0) { sb.append("\nPiny systému: "); for (int i = 0; i < rv.length(); i++) { JSONArray r = rv.optJSONArray(i); if (r != null) sb.append(i > 0 ? ", " : "").append("GPIO").append(r.optInt(0)).append(" ").append(r.optString(1)); } }
        }
        info.setText(sb.toString());
        String sig = String.valueOf(n.slot) + nodes.keySet() + (ni != null ? ni.optInt("uartFree") : 0);
        if (sig.equals(renderedSig)) return;
        renderedSig = sig;
        body.removeAllViews();
        LinearLayout add = new LinearLayout(this);
        add.addView(RadioNet.btn(this, "+ Přidat slot", 0xFF2E7D32, new Runnable() { public void run() { wizard(cur()); } }), RadioNet.wl(this));
        body.addView(add, new LinearLayout.LayoutParams(-1, (int) (50 * d)));
        for (Integer i : n.slot.keySet()) card(n, i);
    }

    private void card(final NodeSt n, final int slot) {
        JSONObject o = n.slot.get(slot);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); cz.maros.phonemodule.compat.Look.card(c); c.setPadding((int) (14 * d), (int) (12 * d), (int) (14 * d), (int) (10 * d));
        final String ek = n.ip + "#" + slot; final boolean more = expanded.contains(ek);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.topMargin = (int) (8 * d);
        final RadioCfg rc = new RadioCfg(); rc.read(o);
        JSONObject st = o.optJSONObject("st"), ca = o.optJSONObject("calc"), fx = o.optJSONObject("fx");
        LinearLayout top = new LinearLayout(this); top.setGravity(android.view.Gravity.CENTER_VERTICAL);
        LinearLayout nm = new LinearLayout(this); nm.setOrientation(LinearLayout.VERTICAL);
        String rn = RadioCfg.ROLE[Math.max(0, Math.min(RadioCfg.ROLE.length - 1, rc.role))]; nm.addView(RadioNet.tv(this, rn.substring(0, 1).toUpperCase(Locale.US) + rn.substring(1), Color.WHITE, 17, true));
        nm.addView(RadioNet.tv(this, "Slot " + (slot + 1) + " · " + RadioCfg.IFACE[Math.max(0, Math.min(3, rc.iface))], 0xFF90A4AE, 12, false));
        top.addView(nm, new LinearLayout.LayoutParams(0, -2, 1));
        if (st != null) top.addView(chip(st.optBoolean("ok") ? "Běží" : "Chyba", st.optBoolean("ok")));
        c.addView(top);
        if (rc.iface == RadioCfg.SPI || rc.iface == RadioCfg.UART) {
            String mod = rc.iface == RadioCfg.UART ? (rc.role == RadioCfg.R_ELRS ? "CRSF" : rc.role == RadioCfg.R_GPSLOG ? "NMEA" : rc.role == RadioCfg.R_MESHT ? "Meshtastic TEXTMSG" : RadioCfg.UCFG[Math.max(0, Math.min(RadioCfg.UCFG.length - 1, rc.ucfg))]) + " · " + rc.baud + " Bd"
                    : RadioCfg.CHIP[Math.max(0, Math.min(2, rc.chip))] + " · " + RadioCfg.MOD[Math.max(0, Math.min(2, rc.mod))]
                      + (rc.mod == RadioCfg.LORA ? String.format(Locale.US, " SF%d / %.1f kHz / 4/%d", rc.sf, rc.bw, rc.cr) : String.format(Locale.US, " %.1f kb/s", rc.br));
            boolean air = rc.iface == RadioCfg.SPI || rc.role <= RadioCfg.R_RTK_LINK;
            c.addView(RadioNet.tv(this, mod + (air ? String.format(Locale.US, " · %.4f MHz · %.1f dBm (e.r.p. %.1f)", rc.freq, rc.pwr, rc.erp()) : ""), 0xFFCFD8DC, 13, false));
            if (more) c.addView(RadioNet.tv(this, "Piny: " + pinText(rc), 0xFF90A4AE, 12, false));
        }
        if (ca != null) {
            int lv = ca.optInt("legal");
            if (more && (rc.iface == RadioCfg.SPI || (rc.iface == RadioCfg.UART && rc.role <= RadioCfg.R_RTK_LINK)))
                c.addView(RadioNet.tv(this, String.format(Locale.US, "240 B za %.0f ms · %.0f B/s · dosah ~%s · klíčovací poměr ≤ %.1f %%%s", ca.optDouble("air240"), ca.optDouble("bps"), RadioCfg.km(ca.optDouble("range")),
                        ca.optDouble("dutyEff"), st != null ? String.format(Locale.US, " (využito %.1f %%)", st.optDouble("used")) : ""), 0xFFB0BEC5, 12, false));
            if (more || lv > 0) c.addView(RadioNet.tv(this, (lv == 2 ? "⛔ " : lv == 1 ? "⚠ " : "✓ ") + ca.optString("lText"), lv == 2 ? 0xFFEF5350 : lv == 1 ? 0xFFFFB74D : 0xFFA5D6A7, 12, false));
            if (ca.optString("err").length() > 0) c.addView(RadioNet.tv(this, "Chyba nastavení: " + ca.optString("err"), 0xFFEF5350, 12, false));
        }
        if (st != null) {
            boolean ok = st.optBoolean("ok");
            if (more || !ok) c.addView(RadioNet.tv(this, st.optString("text"), ok ? 0xFFA5D6A7 : 0xFFFFB74D, 13, true));
            if (st.optInt("re") > 0) c.addView(RadioNet.tv(this, "Rádio se samo znovu spustilo " + st.optInt("re") + "×", 0xFFFFB74D, 12, false));
            if (st.optInt("irql") > 3) c.addView(RadioNet.tv(this, "Drát IRQ (DIO1, u E80 DIO9) nehlásí události, rádio jede pomaleji. Zkontroluj ho.", 0xFFFFB74D, 12, false));
            long ago = st.optLong("rxAgo", -1);
            String stats = rc.role <= RadioCfg.R_RTK_LINK
                    ? String.format(Locale.US, "odesláno %d · přijato RTCM %d / spojení %d / ping %d · CRC %d · zahozeno %d · fronta %d", st.optInt("tx"), st.optInt("rxRtcm"), st.optInt("rxRelay"), st.optInt("rxPing"), st.optInt("crc"), st.optInt("drops"), st.optInt("q"))
                    : String.format(Locale.US, "odesláno %d · přijato %d · CRC %d · zahozeno %d", st.optInt("tx"), st.optInt("rx"), st.optInt("crc"), st.optInt("drops"));
            if (ago >= 0) stats += String.format(Locale.US, " · příjem před %.1f s%s", ago / 1000.0, rc.iface == RadioCfg.SPI ? String.format(Locale.US, ", RSSI %.0f dBm, SNR %.1f dB", st.optDouble("rssi"), st.optDouble("snr")) : "");
            if (more) c.addView(RadioNet.tv(this, stats, 0xFF90A4AE, 12, false));
            if (st.optInt("rtt", -1) >= 0) c.addView(RadioNet.tv(this, String.format(Locale.US, "ping: %s odpověděl za %d ms, u něj RSSI %.0f dBm, SNR %.1f dB", st.optString("peer"), st.optInt("rtt"), st.optDouble("pRssi"), st.optDouble("pSnr")), 0xFF80DEEA, 12, false));
            // vytizeni komunikace + obousmerna kvalita (jen radiove sloty)
            boolean radio = (rc.iface == RadioCfg.SPI || rc.iface == RadioCfg.UART) && ok;
            if (radio && ca != null) {
                double used = st.optDouble("used"), limit = ca.optDouble("dutyEff");
                long rxTot = rc.role <= RadioCfg.R_RTK_LINK ? (st.optLong("rxRtcm") + st.optLong("rxRelay") + st.optLong("rxPing")) : st.optLong("rx");
                long crc = st.optLong("crc"); double per = (rxTot + crc) > 0 ? 100.0 * crc / (rxTot + crc) : 0;
                c.addView(RadioNet.tv(this, String.format(Locale.US, "Vytížení kanálu %.1f %% (limit %.1f %%)%s", used, limit,
                        rc.role == RadioCfg.R_GPSBCN ? "" : String.format(Locale.US, " · chybovost paketů %.1f %%", per)), 0xFFB0BEC5, 12, false));
                LinearLayout.LayoutParams bl = new LinearLayout.LayoutParams(-1, (int) (6 * d)); bl.topMargin = bl.bottomMargin = (int) (4 * d); c.addView(loadBar(used, limit), bl);
                if (rc.iface == RadioCfg.SPI && st.optLong("rxAgo", -1) >= 0) {
                    String bi = String.format(Locale.US, "Obousměrně: sem RSSI %.0f dBm / SNR %.1f dB", st.optDouble("rssi"), st.optDouble("snr"));
                    if (st.optInt("rtt", -1) >= 0) bi += String.format(Locale.US, "  ↔  k protějšku %.0f dBm / %.1f dB", st.optDouble("pRssi"), st.optDouble("pSnr"));
                    c.addView(RadioNet.tv(this, bi, 0xFF80DEEA, 12, false));
                }
            }
        }
        if (fx != null) {
            String k = fx.optString("kind"), t = null;
            if ("mt".equals(k)) t = String.format(Locale.US, "Meshtastic %s · kanál %s (hash 0x%02X) · uzlů %d · zpráv %d · přijato %d · odesláno %d · přeposláno %d", fx.optString("me"), fx.optString("ch"), fx.optInt("hash"), fx.optInt("nodes"), fx.optInt("seq"), fx.optInt("rx"), fx.optInt("tx"), fx.optInt("fwd"));
            else if ("mc".equals(k)) t = String.format(Locale.US, "MeshCore · kanálů %d · uzlů %d · zpráv %d · přijato %d (kanál %d, ohlášení %d, špatný MAC %d)", fx.optInt("chans"), fx.optInt("nodes"), fx.optInt("seq"), fx.optInt("rx"), fx.optInt("grp"), fx.optInt("adv"), fx.optInt("badMac"));
            else if ("elrs".equals(k)) t = String.format(Locale.US, "ExpressLRS %d Hz · %s · LQ %d %% · RSSI %d dBm · %s", fx.optInt("rate"), fx.optBoolean("link") ? "spojení OK" : "bez spojení", fx.optInt("lq"), fx.optInt("rssi"), fx.optString("note"));
            else if ("log".equals(k)) t = String.format(Locale.US, "GPS logger · ze slotu %d bodů · celkem %d · NMEA vět %d", fx.optInt("pts"), fx.optInt("total"), fx.optInt("nmea"));
            else if ("openlrs".equals(k)) t = String.format(Locale.US, "MAROS LRS %d Hz · %s · LQ %d %% · RSSI %d dBm · odesláno %d rámců (řízení: panel ELRS)", fx.optInt("rate"), fx.optBoolean("link") ? "spojení OK" : "přijímač neodpovídá", fx.optInt("lq"), fx.optInt("rssi"), fx.optInt("tx"));
            else if ("gpsbcn".equals(k)) t = String.format(Locale.US, "GPS bakon · přijato %d poloh · v loggeru celkem %d", fx.optInt("pts"), fx.optInt("total"));
            if (t != null) c.addView(RadioNet.tv(this, t, 0xFF80CBC4, 12, false));
        }
        LinearLayout r = new LinearLayout(this); r.setPadding(0, (int) (6 * d), 0, 0);
        if (rc.role == RadioCfg.R_ELRS || rc.role == RadioCfg.R_OPENLRS) r.addView(RadioNet.btn(this, rc.role == RadioCfg.R_OPENLRS ? "Ovladač MAROS LRS" : "Ovladač ELRS", 0xFFC62828, new Runnable() { public void run() { open(ElrsActivity.class, n, slot); } }), RadioNet.wl(this));
        if (rc.role == RadioCfg.R_MESHT || rc.role == RadioCfg.R_MESHC) r.addView(RadioNet.btn(this, "Komunikační centrum", 0xFF6A1B9A, new Runnable() { public void run() { open(MeshActivity.class, n, slot); } }), RadioNet.wl(this));
        if (rc.role == RadioCfg.R_GPSLOG) r.addView(RadioNet.btn(this, "Logger", 0xFF00695C, new Runnable() { public void run() { open(LogActivity.class, n, slot); } }), RadioNet.wl(this));
        if (rc.role == RadioCfg.R_SCAN) r.addView(RadioNet.btn(this, "Spektrum", 0xFF00838F, new Runnable() { public void run() { open(SpecActivity.class, n, slot); } }), RadioNet.wl(this));
        if (rc.role == RadioCfg.R_RID) r.addView(RadioNet.btn(this, "Drony", 0xFFC62828, new Runnable() { public void run() { open(DroneActivity.class, n, slot); } }), RadioNet.wl(this));
        if (rc.role == RadioCfg.R_RF433) r.addView(RadioNet.btn(this, "433 ovladače", 0xFF6A1B9A, new Runnable() { public void run() { openLearn(n, slot, "rf433"); } }), RadioNet.wl(this));
        if (rc.role == RadioCfg.R_IR) r.addView(RadioNet.btn(this, "IR ovladač", 0xFF6A1B9A, new Runnable() { public void run() { openLearn(n, slot, "ir"); } }), RadioNet.wl(this));
        r.addView(RadioNet.btn(this, "Předvolba…", 0xFF2E7D32, new Runnable() { public void run() { presetMenu(n, slot, rc); } }), RadioNet.wl(this));
        c.addView(r, new LinearLayout.LayoutParams(-1, (int) (54 * d)));
        if (rc.iface == RadioCfg.SPI) {
            LinearLayout r3 = new LinearLayout(this);
            r3.addView(RadioNet.btn(this, "Funkce…", 0xFF2E7D32, new Runnable() { public void run() { roleMenu(n, slot, rc); } }), RadioNet.wl(this));
            if (rc.role >= RadioCfg.R_RTK_TX && rc.role <= RadioCfg.R_RTK_LINK) r3.addView(RadioNet.btn(this, "Spojení…", 0xFF6A1B9A, new Runnable() { public void run() { pairMenu(n, slot); } }), RadioNet.wl(this));
            if (st != null && !st.optBoolean("ok")) r3.addView(RadioNet.btn(this, "Zkontrolovat zapojení", 0xFFEF6C00, new Runnable() { public void run() { askAt = SystemClock.uptimeMillis(); cmd(n, "wire", RadioNet.slot(slot), "Zkouška trvá asi sekundu"); } }), RadioNet.wl(this));
            c.addView(r3, new LinearLayout.LayoutParams(-1, (int) (46 * d)));
        }
        LinearLayout r2 = new LinearLayout(this);
        r2.addView(RadioNet.btn(this, more ? "Méně ▴" : "Podrobnosti ▾", 0, new Runnable() { public void run() { if (!expanded.remove(ek)) expanded.add(ek); renderedSig = ""; render(); } }), RadioNet.wl(this));
        r2.addView(RadioNet.btn(this, "Další…", 0, new Runnable() { public void run() { moreMenu(n, slot, rc); } }), RadioNet.wl(this));
        c.addView(r2, new LinearLayout.LayoutParams(-1, (int) (44 * d)));
        body.addView(c, lp);
    }
    private final java.util.HashSet<String> expanded = new java.util.HashSet<String>();

    /** Štítek stavu vpravo nahoře na kartě. */
    private TextView chip(String s, boolean ok) {
        TextView t = RadioNet.tv(this, s, ok ? 0xFF8BE0AE : 0xFFFFC46B, 12, true);
        t.setBackgroundDrawable(Ui.round(ok ? 0xFF143526 : 0xFF3A2A10, ok ? 0xFF2A6B4A : 0xFF7A5A12, 11 * d, d)); t.setPadding((int) (10 * d), (int) (3 * d), (int) (10 * d), (int) (4 * d)); return t;
    }

    /** Méně časté akce slotu. */
    private void moreMenu(final NodeSt n, final int slot, final RadioCfg rc) {
        final List<String> it = new ArrayList<String>(); final List<Runnable> ac = new ArrayList<Runnable>();
        if (rc.iface == RadioCfg.SPI || rc.iface == RadioCfg.UART) {
            it.add("Piny…"); ac.add(new Runnable() { public void run() { pinEditor(n, slot, rc, -1, -1); } });
            it.add("Nastavit ručně…"); ac.add(new Runnable() { public void run() { editor(n, slot, rc); } });
        }
        if (rc.role >= RadioCfg.R_RTK_TX && rc.role <= RadioCfg.R_RTK_LINK && rc.iface != RadioCfg.ESPNOW) {
            it.add("Ping protějšku"); ac.add(new Runnable() { public void run() { cmd(n, "ping", RadioNet.slot(slot), "Ping odeslán"); } });
            if (n.base) { it.add("Nastavit přijímače stejně"); ac.add(new Runnable() { public void run() { copyToReceivers(slot, rc); } }); }
        }
        it.add("Restartovat slot"); ac.add(new Runnable() { public void run() { cmd(n, "restart", RadioNet.slot(slot), "Slot znovu spuštěn"); } });
        it.add("Smazat slot…"); ac.add(new Runnable() { public void run() { confirmDel(n, slot); } });
        new AlertDialog.Builder(this).setTitle("Slot " + (slot + 1)).setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { ac.get(w).run(); } }).show();
    }

    /** Vodorovny pruh vytizeni kanalu: zelena do limitu, cervena nad limit, zbytek volny. */
    private android.view.View loadBar(double used, double limit) {
        used = Math.max(0, Math.min(100, used)); limit = Math.max(0, Math.min(100, limit));
        double green = Math.min(used, limit), over = Math.max(0, used - limit), free = Math.max(0, 100 - used);
        LinearLayout b = new LinearLayout(this); b.setOrientation(LinearLayout.HORIZONTAL); b.setBackgroundColor(0xFF263340);
        addSeg(b, green, 0xFF43A047); addSeg(b, over, 0xFFEF5350); addSeg(b, free, 0x00000000);
        return b;
    }
    private void addSeg(LinearLayout b, double w, int col) { if (w <= 0.01) return; android.view.View v = new android.view.View(this); v.setBackgroundColor(col); b.addView(v, new LinearLayout.LayoutParams(0, -1, (float) w)); }

    private static String pinText(RadioCfg c) {
        int[] ps = RadioCfg.pinsFor(c.iface, c.role); StringBuilder b = new StringBuilder();
        for (int i : ps) if (c.pins[i] >= 0) b.append(b.length() > 0 ? " · " : "").append(RadioCfg.PIN_NAME[i]).append(' ').append(c.pins[i]);
        if (c.iface == RadioCfg.UART && c.pins[6] >= 0 && c.pins[6] == c.pins[7]) b.append(" (jeden vodič)");
        return b.length() > 0 ? b.toString() : "nenastaveny";
    }

    private void open(Class<?> k, NodeSt n, int slot) {
        Intent i = new Intent(this, k); if (n != null) { i.putExtra("ip", n.ip); i.putExtra("node", n.name); } i.putExtra("slot", slot); startActivity(i);
    }
    private void openLearn(NodeSt n, int slot, String mode) {
        Intent i = new Intent(this, LearnActivity.class); if (n != null) { i.putExtra("ip", n.ip); i.putExtra("node", n.name); } i.putExtra("slot", slot); i.putExtra("mode", mode); startActivity(i);
    }

    // ------------------------------------------------------------ povely
    private void cmd(NodeSt n, String op, JSONObject extra, String toast) { net.send(n.ip, op, extra); renderedSig = ""; if (toast != null) Toast.makeText(this, toast, Toast.LENGTH_SHORT).show(); }

    private long askAt;
    /** Odpoved na zkousku zapojeni a na hotove spojeni. */
    private void result(JSONObject o) {
        if (isFinishing() || SystemClock.uptimeMillis() - askAt > 15000) return;
        String t, m;
        if ("wire".equals(o.optString("maros"))) {
            t = "Zapojení modulu"; StringBuilder b = new StringBuilder(o.optString("err")); JSONArray a = o.optJSONArray("sets");
            for (int i = 0; a != null && i < a.length(); i++) {
                JSONObject s = a.optJSONObject(i); if (s == null) continue; b.append(b.length() > 0 ? "\n\n" : "").append("-".equals(s.optString("n")) ? "Zadané piny" : "Sada " + s.optString("n")).append(": ").append(s.optString("v"));
                JSONArray w = s.optJSONArray("l"); for (int k = 0; w != null && k < w.length(); k++) { JSONArray q = w.optJSONArray(k); if (q != null && q.optInt(2) == 2) b.append("\n").append(q.optString(0)).append(" (GPIO").append(q.optInt(1)).append("): vadný"); }
                b.append("\nOdpověď čipu: ").append(s.optString("raw"));
            }
            m = b.toString();
        } else { t = o.optInt("ok") == 1 ? "Spojení nastaveno" : "Spojení se nenastavilo"; m = o.optInt("ok") == 1 ? "Tady je nastaveno. Druhá strana dostala žádost po Wi-Fi, výsledek ukáže její karta slotu." : o.optString("text"); }
        askAt = 0; renderedSig = ""; new AlertDialog.Builder(this).setTitle(t).setMessage(m).setPositiveButton("Dobře", null).show();
    }

    /** Zmenit funkci slotu; uzel k ni sam nastavi kmitocet, modulaci a vykon (firmware 2.9.453+). */
    private void roleMenu(final NodeSt n, final int slot, final RadioCfg cur) {
        final int[] r = RadioCfg.rolesFor(cur.iface); String[] it = new String[r.length]; for (int i = 0; i < r.length; i++) it[i] = (r[i] == cur.role ? "● " : "") + RadioCfg.ROLE[r[i]];
        new AlertDialog.Builder(this).setTitle("Funkce – slot " + (slot + 1)).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            if (r[w] == cur.role) return; JSONObject e = RadioNet.slot(slot); try { e.put("role", r[w]); } catch (Exception ignored) { } cmd(n, "set", e, "Slot " + (slot + 1) + ": " + RadioCfg.ROLE[r[w]]);
        } }).show();
    }
    /** Hotove spojeni zakladna - dron: nastavi obe strany (poradi jako pairs() v radio_cfg.h). */
    private void pairMenu(final NodeSt n, final int slot) {
        final String[] it = { "868 MHz: dosah i korekce", "2,4 GHz: rychlé korekce", "433 MHz: úzký kanál", "868 MHz: nejdál, jen telemetrie" };
        new AlertDialog.Builder(this).setTitle("Spojení základna a dron").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, final int w) {
            new AlertDialog.Builder(RadioActivity.this).setTitle(it[w]).setMessage("Přepne základnu i dron. Na obou modulech musí být připojená anténa pro toto pásmo, jinak se modul může zničit.").setPositiveButton("Přepnout", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int q) {
                JSONObject e = RadioNet.slot(slot); try { e.put("id", w).put("both", 1); } catch (Exception ignored) { } askAt = SystemClock.uptimeMillis(); cmd(n, "pair", e, null);
            } }).setNegativeButton("Zrušit", null).show();
        } }).show();
    }

    private void confirmDel(final NodeSt n, final int slot) {
        new AlertDialog.Builder(this).setTitle("Smazat slot " + (slot + 1) + "?").setMessage("Funkce se vypne a hardware slotu (UART, piny) se uvolní. Nastavení mesh klienta zůstane uložené.")
                .setPositiveButton("Smazat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { cmd(n, "del", RadioNet.slot(slot), "Slot " + (slot + 1) + " smazán"); } })
                .setNegativeButton("Zrušit", null).show();
    }

    private void presetMenu(final NodeSt n, final int slot, final RadioCfg cur) {
        final List<Integer> ids = RadioCfg.presetsFor(cur.iface, cur.role);
        if (ids.isEmpty()) { Toast.makeText(this, "Pro tento transport a funkci nejsou předvolby", Toast.LENGTH_SHORT).show(); return; }
        new AlertDialog.Builder(this).setTitle("Předvolba – slot " + (slot + 1)).setItems(cz.maros.phonemodule.compat.Look.items(presetItems(ids)), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            JSONObject e = RadioNet.slot(slot); int id = ids.get(w);
            try { e.put("id", id); if (RadioCfg.preset(id).role == RadioCfg.R_OFF) e.put("role", cur.role); } catch (Exception ignored) { }
            cmd(n, "preset", e, RadioCfg.PRESET_NAME[id] + " – uloženo");
        } }).show();
    }
    private String[] presetItems(List<Integer> ids) {
        String[] it = new String[ids.size()];
        for (int k = 0; k < it.length; k++) {
            int i = ids.get(k); RadioCfg p = RadioCfg.preset(i); double[] l = p.legal(null);
            boolean air = p.iface == RadioCfg.SPI || (p.iface == RadioCfg.UART && p.role == RadioCfg.R_OFF);
            it[k] = RadioCfg.PRESET_NAME[i] + "\n   " + RadioCfg.PRESET_NOTE[i] + (air ? String.format(Locale.US, " · %.0f B/s · ~%s", p.throughput(), RadioCfg.km(p.rangeM())) : "") + (l[0] == 1 ? " · ⚠" : "");
        }
        return it;
    }

    /** Pruvodce novym slotem: transport -> funkce -> predvolba -> piny. */
    private void wizard(final NodeSt n) {
        if (n == null) return;
        final int max = n.node != null ? n.node.optInt("max", 2) : 2; int free = -1;
        for (int i = 0; i < max; i++) if (!n.slot.containsKey(i)) { free = i; break; }
        if (free < 0) { Toast.makeText(this, "Všech " + max + " slotů je obsazeno", Toast.LENGTH_LONG).show(); return; }
        final int slot = free;
        new AlertDialog.Builder(this).setTitle("Nový slot " + (slot + 1) + " – rádio / transport").setItems(RadioCfg.IFACE, new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, final int tr) {
            final int[] roles = RadioCfg.rolesFor(tr); String[] rn = new String[roles.length]; for (int i = 0; i < roles.length; i++) rn[i] = RadioCfg.ROLE[roles[i]];
            new AlertDialog.Builder(RadioActivity.this).setTitle("Slot " + (slot + 1) + " – funkce").setItems(cz.maros.phonemodule.compat.Look.items(rn), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w) {
                final int role = roles[w]; final List<Integer> ids = RadioCfg.presetsFor(tr, role);
                if (ids.isEmpty()) { Toast.makeText(RadioActivity.this, "Žádná předvolba", Toast.LENGTH_SHORT).show(); return; }
                new AlertDialog.Builder(RadioActivity.this).setTitle("Slot " + (slot + 1) + " – " + RadioCfg.ROLE[role]).setItems(cz.maros.phonemodule.compat.Look.items(presetItems(ids)), new DialogInterface.OnClickListener() { public void onClick(DialogInterface d3, int p) {
                    RadioCfg c = RadioCfg.preset(ids.get(p)); c.role = role; defaultPins(n, c);
                    if (tr == RadioCfg.SPI || tr == RadioCfg.UART) pinEditor(n, slot, c, ids.get(p), role);
                    else { JSONObject e = RadioNet.slot(slot); try { e.put("id", ids.get(p)).put("role", role); } catch (Exception ignored) { } cmd(n, "preset", e, "Slot " + (slot + 1) + ": " + RadioCfg.ROLE[role]); }
                } }).show();
            } }).show();
        } }).show();
    }

    /** Vychozi piny pro novy slot z "defs" uzlu: SPI sada A, jinak B (pokud nejsou obsazene); UART vychozi piny. */
    private void defaultPins(NodeSt n, RadioCfg c) {
        JSONObject defs = n.node != null ? n.node.optJSONObject("defs") : null; if (defs == null) return;
        if (c.iface == RadioCfg.SPI) {
            for (String set : new String[] { "spiA", "spiB" }) {
                JSONObject s = defs.optJSONObject(set); if (s == null) continue; int nss = s.optInt("nss", -1); if (nss < 0 || pinUsed(n, nss)) continue;
                for (int i = 0; i < 6; i++) c.pins[i] = s.optInt(RadioCfg.PIN_KEY[i], -1);
                return;
            }
        } else if (c.iface == RadioCfg.UART) {
            JSONObject u = defs.optJSONObject("uart"); if (u == null) return;
            c.pins[6] = u.optInt("utx", -1); c.pins[7] = u.optInt("urx", -1); c.pins[8] = u.optInt("m0", -1); c.pins[9] = u.optInt("m1", -1);
            if (pinUsed(n, c.pins[6])) { c.pins[6] = -1; c.pins[7] = -1; }
        }
    }
    private static boolean pinUsed(NodeSt n, int pin) {
        for (JSONObject o : n.slot.values()) { JSONObject p = o.optJSONObject("pins"); if (p == null) continue; for (String k : RadioCfg.PIN_KEY) if (p.optInt(k, -1) == pin) return true; }
        return false;
    }

    /** Piny slotu (novy slot: presetId >= 0 -> op preset, jinak op set). */
    private void pinEditor(final NodeSt n, final int slot, final RadioCfg c, final int presetId, final int role) {
        final int[] ps = RadioCfg.pinsFor(c.iface, role >= 0 ? role : c.role);
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (14 * d), (int) (6 * d), (int) (14 * d), 0);
        String hint = c.iface == RadioCfg.SPI ? "SPI modul: SCK / MOSI / MISO jsou společné (sběrnice). NSS, BUSY a DIO1 povinné; NRST doporučený; TXEN / RXEN jen u modulů s RF přepínačem (-1 = nezapojeno)."
                : (role == RadioCfg.R_ELRS || c.role == RadioCfg.R_ELRS) ? "ELRS TX modul (CRSF): TX → RX modulu, RX ← TX modulu. Modul v šachtě (jeden vodič S.Port): zadej stejné číslo pro TX i RX a přidej pull-up 1 kΩ na 3,3 V."
                : "UART modul: TX ESP → RX modulu, RX ESP ← TX modulu; M0 / M1 (SET) jen pro konfiguraci EByte / AT (-1 = nezapojeno).";
        l.addView(RadioNet.tv(this, hint, 0xFF455A64, 13, false));
        final EditText[] ed = new EditText[ps.length];
        for (int k = 0; k < ps.length; k++) {
            TextView t = new TextView(this); t.setText(RadioCfg.PIN_NAME[ps[k]] + " (GPIO)"); l.addView(t);
            ed[k] = new EditText(this); ed[k].setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_SIGNED); ed[k].setText(String.valueOf(c.pins[ps[k]])); l.addView(ed[k]);
        }
        ScrollView sv = new ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle("Piny – slot " + (slot + 1)).setView(sv).setPositiveButton(presetId >= 0 ? "Vytvořit slot" : "Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            JSONObject e = RadioNet.slot(slot);
            try {
                for (int k = 0; k < ps.length; k++) { int v = -1; try { v = Integer.parseInt(ed[k].getText().toString().trim()); } catch (Exception ignored) { } e.put(RadioCfg.PIN_KEY[ps[k]], v); }
                if (presetId >= 0) { e.put("id", presetId).put("role", role); cmd(n, "preset", e, "Slot " + (slot + 1) + ": " + RadioCfg.ROLE[role]); }
                else cmd(n, "set", e, "Piny uloženy");
            } catch (Exception ignored) { }
        } }).setNegativeButton("Zrušit", null).show();
    }

    private void copyToReceivers(int slot, RadioCfg base) {
        int k = 0;
        for (NodeSt x : nodes.values()) {
            if (x.base) continue;
            int target = -1; for (java.util.Map.Entry<Integer, JSONObject> en : x.slot.entrySet()) { RadioCfg rc = new RadioCfg(); rc.read(en.getValue()); if (rc.iface == base.iface && rc.role == RadioCfg.peerRole(base.role)) { target = en.getKey(); break; } }
            if (target < 0) target = 0;
            try {
                RadioCfg c = base.copy(); c.role = RadioCfg.peerRole(base.role); JSONObject j = c.toJson();
                for (String pk : RadioCfg.PIN_KEY) j.remove(pk);                                  // piny prijimace zustanou jeho
                j.put("slot", target); net.send(x.ip, "set", j); k++;
            } catch (Exception ignored) { }
        }
        Toast.makeText(this, k == 0 ? "V síti není žádný přijímač" : "Nastaveno na " + k + " přijímač" + (k == 1 ? "i" : "ích") + " (role " + RadioCfg.ROLE[RadioCfg.peerRole(base.role)] + ")", Toast.LENGTH_LONG).show();
        renderedSig = "";
    }

    /** Rucni nastaveni radiovych parametru s nahledem (doba vysilani, propustnost, dosah, povolenost) pred ulozenim. */
    private void editor(final NodeSt n, final int slot, final RadioCfg cur) {
        final String[] keys = { "chip", "ucfg", "mod", "freq", "bw", "sf", "cr", "br", "fdev", "pwr", "pa", "gain", "duty", "tcxo", "pre", "sync", "dio2", "baud", "rate", "at" };
        final String[] lab = { "Čip (SPI): 0 = SX126x E22, 1 = SX128x E28, 2 = LR11xx E80", "UART konfigurace: 0 = transparentní, 1 = EByte registry, 2 = AT",
                "Modulace: 0 = LoRa, 1 = GFSK, 2 = FLRC", "Kmitočet [MHz]", "LoRa šířka pásma [kHz]", "LoRa SF (5–12)", "Kódování: LoRa 5–8 (= 4/5–4/8), FLRC 2 = 1/2, 3 = 3/4, 4 = 1",
                "GFSK / FLRC / UART vzduch [kb/s]", "GFSK zdvih [kHz]", "Výkon na výstupu modulu [dBm]", "Zesílení PA modulu [dB] (E22-30S ~8, E28-27SX ~14)", "Zisk antény [dBi]",
                "Vlastní mez klíčovacího poměru [%]", "TCXO z DIO3 [V] (0 = krystal)", "Preambule (LoRa symboly, GFSK/FLRC bajty)", "Synchronizace (LoRa 18 = soukromá, 43 = Meshtastic, 52 = veřejná)",
                "SX126x RF přepínač z DIO2 (0/1)", "UART rychlost k modulu [Bd]", "ELRS: kanály [Hz] · logger: 1 bod za N×20 ms", "AT příkazy oddělené ; ({F} = kmitočet Hz, {P} = výkon)" };
        String[] val = { "" + cur.chip, "" + cur.ucfg, "" + cur.mod, fmt(cur.freq, 4), fmt(cur.bw, 2), "" + cur.sf, "" + cur.cr, fmt(cur.br, 2), fmt(cur.fdev, 2), fmt(cur.pwr, 1), fmt(cur.pa, 1),
                fmt(cur.gain, 2), fmt(cur.duty, 1), fmt(cur.tcxo, 1), "" + cur.pre, "" + cur.sync, "" + cur.dio2, "" + cur.baud, "" + cur.rate, cur.at };
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (14 * d), (int) (6 * d), (int) (14 * d), 0);
        final TextView prev = RadioNet.tv(this, "", 0xFF1565C0, 13, true); l.addView(prev);
        final EditText[] ed = new EditText[keys.length];
        final Runnable upd = new Runnable() { public void run() { RadioCfg c = fromFields(cur, keys, ed); String e = c.check(); prev.setText(e != null ? "Chyba: " + e : c.summary()); } };
        for (int i = 0; i < keys.length; i++) {
            TextView t = new TextView(this); t.setText(lab[i]); l.addView(t);
            ed[i] = new EditText(this); ed[i].setText(val[i]);
            if (!keys[i].equals("at")) ed[i].setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
            ed[i].addTextChangedListener(new TextWatcher() { public void beforeTextChanged(CharSequence s, int a, int b, int c) { } public void onTextChanged(CharSequence s, int a, int b, int c) { } public void afterTextChanged(Editable e) { upd.run(); } });
            l.addView(ed[i]);
        }
        upd.run();
        ScrollView sv = new ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle("Ruční nastavení – " + n.name + " slot " + (slot + 1)).setView(sv)
                .setPositiveButton("Uložit do uzlu", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                    try { RadioCfg c = fromFields(cur, keys, ed); JSONObject j = c.toJson(); j.put("slot", slot); cmd(n, "set", j, "Uloženo do " + n.name); } catch (Exception ignored) { }
                } }).setNegativeButton("Zrušit", null).show();
    }

    private static RadioCfg fromFields(RadioCfg base, String[] keys, EditText[] ed) {
        RadioCfg c = base.copy();
        for (int i = 0; i < keys.length; i++) {
            String v = ed[i].getText().toString().trim().replace(',', '.'); if (v.length() == 0) continue;
            try {
                String k = keys[i]; double x = k.equals("at") ? 0 : Double.parseDouble(v);
                if (k.equals("chip")) c.chip = (int) x; else if (k.equals("ucfg")) c.ucfg = (int) x; else if (k.equals("mod")) c.mod = (int) x;
                else if (k.equals("freq")) c.freq = x; else if (k.equals("bw")) c.bw = x; else if (k.equals("sf")) c.sf = (int) x; else if (k.equals("cr")) c.cr = (int) x;
                else if (k.equals("br")) c.br = x; else if (k.equals("fdev")) c.fdev = x; else if (k.equals("pwr")) c.pwr = x; else if (k.equals("pa")) c.pa = x; else if (k.equals("gain")) c.gain = x;
                else if (k.equals("duty")) c.duty = x; else if (k.equals("tcxo")) c.tcxo = x; else if (k.equals("pre")) c.pre = (int) x; else if (k.equals("sync")) c.sync = (int) x;
                else if (k.equals("dio2")) c.dio2 = (int) x; else if (k.equals("baud")) c.baud = (int) x; else if (k.equals("rate")) c.rate = (int) x; else if (k.equals("at")) c.at = v;
            } catch (Exception ignored) { }
        }
        return c;
    }
    private static String fmt(double v, int dec) { return String.format(Locale.US, "%." + dec + "f", v); }
}
