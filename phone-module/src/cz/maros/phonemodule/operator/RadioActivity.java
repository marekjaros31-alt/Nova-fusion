package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.Editable;
import android.text.InputType;
import android.text.TextWatcher;
import android.view.Gravity;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.HorizontalScrollView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.LinkedBlockingQueue;

/**
 * Panel Komunikace: radiove moduly uzlu MAROS (RTK base station = hlavni uzel, Sensor Hub Drone = prijimac).
 * Uzly se hledaji UDP broadcastem na port 4220 ({"cmd":"radio","op":"get"}), kazdy uzel odpovi stavem slotu A a B.
 * Predvolby, role, rucni nastaveni s nahledem (RadioCfg), ping a "Nastavit prijimace stejne" z base.
 */
public class RadioActivity extends Activity {
    static final int PORT = 4220;
    private final Handler h = new Handler();
    private float d;
    private LinearLayout nodeBar, body;
    private TextView info;

    static final class NodeSt { String name = "", ip = ""; boolean base; final JSONObject[] slot = new JSONObject[2]; long at; }
    private final LinkedHashMap<String, NodeSt> nodes = new LinkedHashMap<String, NodeSt>();
    private String sel;
    private volatile boolean run;
    private DatagramSocket sock;
    private final LinkedBlockingQueue<String[]> out = new LinkedBlockingQueue<String[]>();   // {ip, json}
    private long lastDisc;
    private String renderedSig = "";

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = new LinearLayout(this); bar.setGravity(Gravity.CENTER_VERTICAL); bar.setBackgroundColor(0xFF1B242C);
        TextView t = new TextView(this); t.setText("  Komunikace – rádio"); t.setTextColor(Color.WHITE); t.setTextSize(16); t.setTypeface(Typeface.DEFAULT_BOLD);
        bar.addView(t, new LinearLayout.LayoutParams(0, -2, 1));
        bar.addView(btn("Hledat", 0xFF37474F, new Runnable() { public void run() { discover(); } }), new LinearLayout.LayoutParams((int) (90 * d), (int) (46 * d)));
        bar.addView(btn("Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), new LinearLayout.LayoutParams((int) (80 * d), (int) (46 * d)));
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

    @Override protected void onResume() { super.onResume(); start(); h.post(tick); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(tick); stopNet(); }

    // ------------------------------------------------------------ sit
    private void start() {
        run = true;
        new Thread(new Runnable() { public void run() {
            try {
                sock = new DatagramSocket(); sock.setBroadcast(true); sock.setSoTimeout(300);
                byte[] buf = new byte[2048];
                while (run) {
                    String[] o = out.poll();
                    while (o != null) { byte[] m = o[1].getBytes("UTF-8"); sock.send(new DatagramPacket(m, m.length, InetAddress.getByName(o[0]), PORT)); o = out.poll(); }
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length); sock.receive(p);
                        final String ip = p.getAddress().getHostAddress(); final String s = new String(p.getData(), 0, p.getLength(), "UTF-8");
                        h.post(new Runnable() { public void run() { onMsg(ip, s); } });
                    } catch (java.net.SocketTimeoutException ignored) { }
                }
            } catch (Exception e) {
                final String m = String.valueOf(e.getMessage());
                h.post(new Runnable() { public void run() { info.setText("Síť: " + m); } });
            } finally { if (sock != null) sock.close(); }
        } }, "radio-udp").start();
    }
    private void stopNet() { run = false; }
    private void send(String ip, String json) { out.offer(new String[] { ip, json }); }
    private void discover() { lastDisc = SystemClock.uptimeMillis(); send("255.255.255.255", "{\"cmd\":\"radio\",\"op\":\"get\"}"); }

    private final Runnable tick = new Runnable() {
        public void run() {
            long now = SystemClock.uptimeMillis();
            if (now - lastDisc > 4000) discover();
            NodeSt n = sel == null ? null : nodes.get(sel);
            if (n != null) send(n.ip, "{\"cmd\":\"radio\",\"op\":\"get\"}");
            h.postDelayed(this, 1000);
        }
    };

    private void onMsg(String ip, String s) {
        try {
            JSONObject o = new JSONObject(s);
            if (!"radio".equals(o.optString("maros"))) return;
            String name = o.optString("node", ip); String key = name + "@" + ip;
            NodeSt n = nodes.get(key);
            if (n == null) { n = new NodeSt(); n.name = name; n.ip = ip; nodes.put(key, n); if (sel == null || o.optBoolean("base")) { if (sel == null || !nodes.get(sel).base) sel = key; } }
            n.base = o.optBoolean("base"); n.at = SystemClock.uptimeMillis();
            int sl = o.optInt("slot", 0); if (sl >= 0 && sl < 2) n.slot[sl] = o;
            render();
        } catch (Exception ignored) { }
    }

    // ------------------------------------------------------------ zobrazeni
    private void render() {
        nodeBar.removeAllViews();
        List<String> keys = new ArrayList<String>(nodes.keySet());
        for (final String k : keys) {
            NodeSt n = nodes.get(k);
            boolean on = SystemClock.uptimeMillis() - n.at < 6000;
            Button b = btn((k.equals(sel) ? "● " : "") + (n.base ? "Base: " : "Přijímač: ") + n.name + (on ? "" : " (neodpovídá)"), k.equals(sel) ? 0xFF1565C0 : 0xFF263340,
                    new Runnable() { public void run() { sel = k; renderedSig = ""; render(); } });
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-2, -1); lp.rightMargin = (int) (4 * d); nodeBar.addView(b, lp);
        }
        NodeSt n = sel == null ? null : nodes.get(sel);
        if (n == null) { info.setText("Žádný uzel zatím neodpověděl. Base station a Sensor Hub Drone musí být na stejné Wi-Fi (firmware 24.11.226+)."); return; }
        int recv = 0; for (NodeSt x : nodes.values()) if (!x.base) recv++;
        info.setText(n.base ? "Base station = hlavní komunikační uzel: posílá korekce RTK a tuneluje povely kokpitu do dronu a jeho telemetrii zpět. Přijímačů v síti: " + recv
                : "Přijímač: korekce z base → rover, povely z base → dron, telemetrie → base.");
        String sig = String.valueOf(n.slot[0]) + n.slot[1] + keys;
        if (sig.equals(renderedSig)) return;
        renderedSig = sig;
        body.removeAllViews();
        for (int i = 0; i < 2; i++) card(n, i);
    }

    private void card(final NodeSt n, final int slot) {
        JSONObject o = n.slot[slot];
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); c.setBackgroundColor(0xFF15202A); c.setPadding((int) (10 * d), (int) (8 * d), (int) (10 * d), (int) (8 * d));
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.topMargin = (int) (8 * d);
        if (o == null) { c.addView(tv("Slot " + (char) ('A' + slot) + ": čekám na stav…", 0xFF90A4AE, 14, true)); body.addView(c, lp); return; }
        final RadioCfg rc = new RadioCfg(); rc.read(o);
        JSONObject st = o.optJSONObject("st"), ca = o.optJSONObject("calc");
        c.addView(tv("Slot " + (char) ('A' + slot) + " – " + RadioCfg.ROLE[Math.max(0, Math.min(4, rc.role))], Color.WHITE, 15, true));
        if (rc.role == RadioCfg.R_OFF) c.addView(tv("Vypnuto. Zvol předvolbu nebo roli.", 0xFF90A4AE, 13, false));
        else {
            String mod = rc.iface == RadioCfg.UART ? "UART · " + RadioCfg.UCFG[Math.max(0, Math.min(2, rc.ucfg))] + " · " + rc.baud + " Bd"
                    : RadioCfg.CHIP[Math.max(0, Math.min(2, rc.chip))] + " · " + RadioCfg.MOD[Math.max(0, Math.min(2, rc.mod))]
                      + (rc.mod == RadioCfg.LORA ? String.format(Locale.US, " SF%d / %.1f kHz / 4/%d", rc.sf, rc.bw, rc.cr) : String.format(Locale.US, " %.1f kb/s", rc.br));
            c.addView(tv(String.format(Locale.US, "%s · %.3f MHz · %.1f dBm (e.r.p. %.1f)", mod, rc.freq, rc.pwr, rc.erp()), 0xFFCFD8DC, 13, false));
            if (ca != null) {
                int lv = ca.optInt("legal");
                c.addView(tv(String.format(Locale.US, "240 B za %.0f ms · %.0f B/s · dosah ~%s · klíčovací poměr ≤ %.1f %%%s", ca.optDouble("air240"), ca.optDouble("bps"), RadioCfg.km(ca.optDouble("range")),
                        ca.optDouble("dutyEff"), st != null ? String.format(Locale.US, " (využito %.1f %%)", st.optDouble("used")) : ""), 0xFFB0BEC5, 12, false));
                c.addView(tv((lv == 2 ? "⛔ " : lv == 1 ? "⚠ " : "✓ ") + ca.optString("lText"), lv == 2 ? 0xFFEF5350 : lv == 1 ? 0xFFFFB74D : 0xFFA5D6A7, 12, false));
                if (ca.optString("err").length() > 0) c.addView(tv("Chyba nastavení: " + ca.optString("err"), 0xFFEF5350, 12, false));
            }
            if (st != null) {
                boolean ok = st.optBoolean("ok");
                c.addView(tv((ok ? "● " : "○ ") + st.optString("text"), ok ? 0xFFA5D6A7 : 0xFFFFB74D, 13, true));
                long ago = st.optLong("rxAgo", -1);
                c.addView(tv(String.format(Locale.US, "odesláno %d · přijato RTCM %d / spojení %d / ping %d · CRC %d · zahozeno %d (rozpočet %d) · fronta %d%s",
                        st.optInt("tx"), st.optInt("rxRtcm"), st.optInt("rxRelay"), st.optInt("rxPing"), st.optInt("crc"), st.optInt("drops"), st.optInt("denied"), st.optInt("q"),
                        ago >= 0 ? String.format(Locale.US, " · poslední příjem před %.1f s, RSSI %.0f dBm, SNR %.1f dB", ago / 1000.0, st.optDouble("rssi"), st.optDouble("snr")) : " · zatím nic nepřijato"), 0xFF90A4AE, 12, false));
                if (st.optInt("rtt", -1) >= 0) c.addView(tv(String.format(Locale.US, "ping: %s odpověděl za %d ms, u něj RSSI %.0f dBm, SNR %.1f dB", st.optString("peer"), st.optInt("rtt"), st.optDouble("pRssi"), st.optDouble("pSnr")), 0xFF80DEEA, 12, false));
            }
        }
        LinearLayout r = new LinearLayout(this);
        r.addView(btn("Předvolba…", 0xFF2E7D32, new Runnable() { public void run() { presetMenu(n, slot, rc); } }), wl());
        r.addView(btn("Role…", 0xFF37474F, new Runnable() { public void run() { roleMenu(n, slot, rc); } }), wl());
        r.addView(btn("Ručně…", 0xFF37474F, new Runnable() { public void run() { editor(n, slot, rc); } }), wl());
        c.addView(r, new LinearLayout.LayoutParams(-1, (int) (46 * d)));
        LinearLayout r2 = new LinearLayout(this);
        r2.addView(btn("Ping", 0xFF00838F, new Runnable() { public void run() { cmd(n, "{\"cmd\":\"radio\",\"op\":\"ping\",\"slot\":" + slot + "}", "Ping odeslán"); } }), wl());
        r2.addView(btn("Restart modulu", 0xFF37474F, new Runnable() { public void run() { cmd(n, "{\"cmd\":\"radio\",\"op\":\"restart\",\"slot\":" + slot + "}", "Modul znovu nastaven"); } }), wl());
        if (n.base) r2.addView(btn("Přijímače stejně", 0xFF6A1B9A, new Runnable() { public void run() { copyToReceivers(slot, rc); } }), wl());
        c.addView(r2, new LinearLayout.LayoutParams(-1, (int) (46 * d)));
        body.addView(c, lp);
    }

    // ------------------------------------------------------------ povely
    private void cmd(NodeSt n, String json, String toast) { send(n.ip, json); renderedSig = ""; Toast.makeText(this, toast, Toast.LENGTH_SHORT).show(); }

    private void presetMenu(final NodeSt n, final int slot, final RadioCfg cur) {
        String[] it = new String[RadioCfg.PRESET_NAME.length];
        for (int i = 0; i < it.length; i++) {
            RadioCfg p = RadioCfg.preset(i); String[] t = new String[1]; double[] l = p.legal(t);
            it[i] = RadioCfg.PRESET_NAME[i] + "\n   " + RadioCfg.PRESET_NOTE[i] + String.format(Locale.US, " · %.0f B/s · ~%s", p.throughput(), RadioCfg.km(p.rangeM())) + (l[0] == 1 ? " · ⚠" : "");
        }
        new AlertDialog.Builder(this).setTitle("Předvolba – slot " + (char) ('A' + slot)).setItems(it, new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            int role = cur.role != RadioCfg.R_OFF ? cur.role : (n.base ? (slot == 0 ? RadioCfg.R_RTK_TX : RadioCfg.R_LINK) : (slot == 0 ? RadioCfg.R_RTK_RX : RadioCfg.R_LINK));
            if (w == 9) role = RadioCfg.R_RTK_LINK;
            cmd(n, "{\"cmd\":\"radio\",\"op\":\"preset\",\"slot\":" + slot + ",\"id\":" + w + ",\"role\":" + role + "}", RadioCfg.PRESET_NAME[w] + " – uloženo");
        } }).show();
    }

    private void roleMenu(final NodeSt n, final int slot, final RadioCfg cur) {
        new AlertDialog.Builder(this).setTitle("Role – slot " + (char) ('A' + slot)).setItems(RadioCfg.ROLE, new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            cmd(n, "{\"cmd\":\"radio\",\"op\":\"set\",\"slot\":" + slot + ",\"role\":" + w + "}", "Role: " + RadioCfg.ROLE[w]);
        } }).show();
    }

    private void copyToReceivers(int slot, RadioCfg base) {
        int k = 0;
        for (NodeSt x : nodes.values()) {
            if (x.base) continue;
            try { RadioCfg c = base.copy(); c.role = RadioCfg.peerRole(base.role); JSONObject j = c.toJson(); j.put("cmd", "radio").put("op", "set").put("slot", slot); send(x.ip, j.toString()); k++; } catch (Exception ignored) { }
        }
        Toast.makeText(this, k == 0 ? "V síti není žádný přijímač" : "Nastaveno na " + k + " přijímač" + (k == 1 ? "i" : "ích") + " (role " + RadioCfg.ROLE[RadioCfg.peerRole(base.role)] + ")", Toast.LENGTH_LONG).show();
        renderedSig = "";
    }

    /** Rucni nastaveni vsech parametru s nahledem (doba vysilani, propustnost, dosah, povolenost) pred ulozenim. */
    private void editor(final NodeSt n, final int slot, final RadioCfg cur) {
        final String[] keys = { "iface", "chip", "ucfg", "mod", "freq", "bw", "sf", "cr", "br", "fdev", "pwr", "pa", "gain", "duty", "tcxo", "pre", "sync", "dio2", "baud", "at" };
        final String[] lab = { "Rozhraní: 0 = SPI, 1 = UART", "Čip (SPI): 0 = SX126x E22, 1 = SX128x E28, 2 = LR11xx E80", "UART konfigurace: 0 = transparentní, 1 = EByte registry, 2 = AT",
                "Modulace: 0 = LoRa, 1 = GFSK, 2 = FLRC", "Kmitočet [MHz]", "LoRa šířka pásma [kHz]", "LoRa SF (5–12)", "Kódování: LoRa 5–8 (= 4/5–4/8), FLRC 2 = 1/2, 3 = 3/4, 4 = 1",
                "GFSK / FLRC / UART vzduch [kb/s]", "GFSK zdvih [kHz]", "Výkon na výstupu modulu [dBm]", "Zesílení PA modulu [dB] (E22-30S ~8, E28-27SX ~14)", "Zisk antény [dBi]",
                "Vlastní mez klíčovacího poměru [%]", "TCXO z DIO3 [V] (0 = krystal)", "Preambule (LoRa symboly, GFSK/FLRC bajty)", "Synchronizace (LoRa 18 = soukromá, 52 = veřejná)",
                "SX126x RF přepínač z DIO2 (0/1)", "UART rychlost k modulu [Bd]", "AT příkazy oddělené ; ({F} = kmitočet Hz, {P} = výkon)" };
        String[] val = { "" + cur.iface, "" + cur.chip, "" + cur.ucfg, "" + cur.mod, fmt(cur.freq, 3), fmt(cur.bw, 2), "" + cur.sf, "" + cur.cr, fmt(cur.br, 2), fmt(cur.fdev, 2), fmt(cur.pwr, 1), fmt(cur.pa, 1),
                fmt(cur.gain, 2), fmt(cur.duty, 1), fmt(cur.tcxo, 1), "" + cur.pre, "" + cur.sync, "" + cur.dio2, "" + cur.baud, cur.at };
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (14 * d), (int) (6 * d), (int) (14 * d), 0);
        final TextView prev = tv("", 0xFF1565C0, 13, true); l.addView(prev);
        final EditText[] ed = new EditText[keys.length];
        final Runnable upd = new Runnable() { public void run() { RadioCfg c = fromFields(cur, keys, ed); prev.setText(c.summary()); } };
        for (int i = 0; i < keys.length; i++) {
            TextView t = new TextView(this); t.setText(lab[i]); l.addView(t);
            ed[i] = new EditText(this); ed[i].setText(val[i]);
            if (!keys[i].equals("at")) ed[i].setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
            ed[i].addTextChangedListener(new TextWatcher() { public void beforeTextChanged(CharSequence s, int a, int b, int c) { } public void onTextChanged(CharSequence s, int a, int b, int c) { } public void afterTextChanged(Editable e) { upd.run(); } });
            l.addView(ed[i]);
        }
        upd.run();
        ScrollView sv = new ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle("Ruční nastavení – " + n.name + " slot " + (char) ('A' + slot)).setView(sv)
                .setPositiveButton("Uložit do uzlu", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                    try { RadioCfg c = fromFields(cur, keys, ed); JSONObject j = c.toJson(); j.put("cmd", "radio").put("op", "set").put("slot", slot); cmd(n, j.toString(), "Uloženo do " + n.name); } catch (Exception ignored) { }
                } }).setNegativeButton("Zrušit", null).show();
    }

    private static RadioCfg fromFields(RadioCfg base, String[] keys, EditText[] ed) {
        RadioCfg c = base.copy();
        for (int i = 0; i < keys.length; i++) {
            String v = ed[i].getText().toString().trim().replace(',', '.'); if (v.length() == 0) continue;
            try {
                String k = keys[i]; double x = k.equals("at") ? 0 : Double.parseDouble(v);
                if (k.equals("iface")) c.iface = (int) x; else if (k.equals("chip")) c.chip = (int) x; else if (k.equals("ucfg")) c.ucfg = (int) x; else if (k.equals("mod")) c.mod = (int) x;
                else if (k.equals("freq")) c.freq = x; else if (k.equals("bw")) c.bw = x; else if (k.equals("sf")) c.sf = (int) x; else if (k.equals("cr")) c.cr = (int) x;
                else if (k.equals("br")) c.br = x; else if (k.equals("fdev")) c.fdev = x; else if (k.equals("pwr")) c.pwr = x; else if (k.equals("pa")) c.pa = x; else if (k.equals("gain")) c.gain = x;
                else if (k.equals("duty")) c.duty = x; else if (k.equals("tcxo")) c.tcxo = x; else if (k.equals("pre")) c.pre = (int) x; else if (k.equals("sync")) c.sync = (int) x;
                else if (k.equals("dio2")) c.dio2 = (int) x; else if (k.equals("baud")) c.baud = (int) x; else if (k.equals("at")) c.at = v;
            } catch (Exception ignored) { }
        }
        return c;
    }

    // ------------------------------------------------------------ pomocne
    private static String fmt(double v, int dec) { return String.format(Locale.US, "%." + dec + "f", v); }
    private TextView tv(String s, int col, int sz, boolean bold) { TextView t = new TextView(this); t.setText(s); t.setTextColor(col); t.setTextSize(sz); if (bold) t.setTypeface(Typeface.DEFAULT_BOLD); t.setPadding(0, (int) (2 * d), 0, 0); return t; }
    private LinearLayout.LayoutParams wl() { LinearLayout.LayoutParams p = new LinearLayout.LayoutParams(0, -1, 1); p.setMargins((int) (2 * d), (int) (3 * d), (int) (2 * d), 0); return p; }
    private Button btn(String t, int bg, final Runnable r) {
        Button b = new Button(this); b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(bg);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
}
