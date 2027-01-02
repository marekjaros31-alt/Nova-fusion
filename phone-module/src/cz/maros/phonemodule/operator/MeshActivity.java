package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.InputType;
import android.view.View;
import android.view.Window;
import android.widget.EditText;
import android.widget.HorizontalScrollView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.TreeMap;

/**
 * Komunikacni centrum Meshtastic / MeshCore: vsechny mesh sloty vsech uzlu MAROS (base station, Sensor Hub Drone) na jednom miste.
 * Meshtastic umi vic kanalu; celou sit (kanaly, klice, rychlost, kmitocet) jde prevzit odkazem z aplikace Meshtastic (op "meshLink").
 * Zpravy kanalu a prime zpravy (Meshtastic: kanal nebo vybrany uzel; MeshCore: Public / hashtag kanaly), seznam uzlu (jmeno, signal,
 * pocet skoku, poloha, kdy naposledy), nastaveni klienta (jmeno uzlu, kanal, PSK, preposilani; MeshCore jmeno a dalsi kanaly).
 * Zpravy se stahuji z uzlu po castech (op "mesh" od poradoveho cisla), uzly po strankach (op "meshNodes").
 */
public class MeshActivity extends Activity implements RadioNet.Listener {
    private final Handler h = new Handler();
    private RadioNet net; private float d;
    private LinearLayout tabs, list; private TextView head; private EditText input; private TextView target; private ScrollView sv;

    static final class Conv {
        String ip, node, kind = "mt"; int slot; JSONObject info, net; long at;
        final TreeMap<Long, JSONObject> msgs = new TreeMap<Long, JSONObject>(); long next = 0;
        final TreeMap<String, JSONObject> nodes = new TreeMap<String, JSONObject>(); long nodesAt; int nodesTotal;
        String key() { return node + "@" + ip + "#" + slot; }
        String title() { return ("mt".equals(kind) ? "Meshtastic" : "MeshCore") + " · " + node + " · slot " + (slot + 1); }
    }
    private final LinkedHashMap<String, Conv> convs = new LinkedHashMap<String, Conv>();
    private String sel; private boolean showNodes; private String toNode = ""; private int toCh = 0;
    private long linkAt; private boolean wantSet;
    private long lastDisc, lastPoll; private String sig = "";

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        d = getResources().getDisplayMetrics().density;
        net = new RadioNet(h, this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = RadioNet.bar(this, "Komunikační centrum");
        bar.addView(RadioNet.btn(this, "Zprávy / uzly", 0xFF37474F, new Runnable() { public void run() { showNodes = !showNodes; sig = ""; render(); } }), RadioNet.fixed(this, 100));
        bar.addView(RadioNet.btn(this, "Ohlásit", 0xFF00695C, new Runnable() { public void run() { announce(); } }), RadioNet.fixed(this, 70));
        bar.addView(RadioNet.btn(this, "Nastavení", 0xFF37474F, new Runnable() { public void run() { settings(); } }), RadioNet.fixed(this, 84));
        bar.addView(RadioNet.btn(this, "Přímé BLE", 0xFF4527A0, new Runnable() { public void run() { startActivity(new android.content.Intent(MeshActivity.this, cz.maros.phonemodule.compat.MeshtasticActivity.class)); } }), RadioNet.fixed(this, 84));
        bar.addView(RadioNet.btn(this, "Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), RadioNet.fixed(this, 60));
        root.addView(bar);
        HorizontalScrollView hs = new HorizontalScrollView(this); tabs = new LinearLayout(this); hs.addView(tabs);
        root.addView(hs, new LinearLayout.LayoutParams(-1, (int) (46 * d)));
        head = RadioNet.tv(this, "Hledám mesh sloty (Meshtastic, MeshCore) na uzlech MAROS…", 0xFFB0BEC5, 12, false); head.setPadding((int) (10 * d), (int) (2 * d), (int) (10 * d), (int) (2 * d));
        root.addView(head);
        sv = new ScrollView(this); list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL); list.setPadding((int) (8 * d), 0, (int) (8 * d), (int) (4 * d)); sv.addView(list);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        target = RadioNet.tv(this, "", 0xFF80CBC4, 12, false); target.setPadding((int) (10 * d), 0, (int) (10 * d), 0);
        target.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { pickTarget(); } });
        root.addView(target);
        LinearLayout in = new LinearLayout(this);
        input = new EditText(this); input.setHint("Zpráva…"); input.setSingleLine(true); input.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_FLAG_CAP_SENTENCES);
        in.addView(input, new LinearLayout.LayoutParams(0, -2, 1));
        in.addView(RadioNet.btn(this, "Odeslat", 0xFF2E7D32, new Runnable() { public void run() { sendMsg(); } }), RadioNet.fixed(this, 90));
        root.addView(in);
        setContentView(root);
        String ip = getIntent().getStringExtra("ip"); int slot = getIntent().getIntExtra("slot", -1);
        if (ip != null && slot >= 0) { Conv c = new Conv(); c.ip = ip; c.node = getIntent().getStringExtra("node"); c.slot = slot; convs.put(c.key(), c); sel = c.key(); }
    }

    @Override protected void onResume() { super.onResume(); net.start(); h.post(tick); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(tick); net.stop(); }

    private Conv cur() { return sel == null ? null : convs.get(sel); }

    private final Runnable tick = new Runnable() {
        public void run() {
            long now = SystemClock.uptimeMillis();
            if (now - lastDisc > 6000) { lastDisc = now; net.send(null, "get"); }
            for (Conv c : convs.values()) {
                if (!c.key().equals(sel) && now - lastPoll < 5000) continue;
                poll(c);
                if (now - c.nodesAt > 8000) { c.nodesAt = now; JSONObject o = RadioNet.slot(c.slot); try { o.put("page", 0); } catch (Exception ignored) { } net.send(c.ip, "meshNodes", o); }
            }
            if (now - lastPoll > 5000) lastPoll = now;
            h.postDelayed(this, 1500);
        }
    };
    private void poll(Conv c) { JSONObject o = RadioNet.slot(c.slot); try { o.put("since", c.next); } catch (Exception ignored) { } net.send(c.ip, "mesh", o); }

    @Override public void onMsg(String ip, JSONObject o) {
        String m = o.optString("maros");
        if ("radio".equals(m)) {                                                 // objevit mesh sloty
            JSONObject fx = o.optJSONObject("fx"); if (fx == null) return; String k = fx.optString("kind");
            if (!"mt".equals(k) && !"mc".equals(k)) return;
            Conv c = new Conv(); c.ip = ip; c.node = o.optString("node", ip); c.slot = o.optInt("slot"); c.kind = k;
            Conv old = convs.get(c.key()); if (old == null) { convs.put(c.key(), c); if (sel == null) sel = c.key(); poll(c); } else old.kind = k;
            render(); return;
        }
        if ("meshNet".equals(m)) {
            Conv c = null; for (Conv x : convs.values()) if (x.ip.equals(ip) && x.slot == o.optInt("slot", -1)) c = x;
            if (c == null) return;
            boolean link = linkAt > 0 && SystemClock.uptimeMillis() - linkAt < 15000;
            if (o.has("err")) { if (link) { linkAt = 0; note("Síť se nepřevzala", o.optString("err")); } return; }
            c.net = o; c.info = null; poll(c);
            if (link) { linkAt = 0; JSONArray a = o.optJSONArray("chs"); note("Síť je nastavená", "Kanálů: " + (a != null ? a.length() : 0) + String.format(Locale.US, ", %.4f MHz.", o.optDouble("freq")) + (o.has("warn") ? "\n\n" + o.optString("warn") : "")); }
            else if (wantSet) { wantSet = false; mtSettings(c); }
            return;
        }
        if ("mesh".equals(m)) {
            Conv c = find(ip, o.optString("node", ip), o.optInt("slot", -1)); if (c == null || o.has("err")) return;
            c.kind = o.optString("kind", c.kind); c.info = o; c.at = SystemClock.uptimeMillis();
            JSONArray a = o.optJSONArray("msgs");
            if (a != null) for (int i = 0; i < a.length(); i++) { JSONObject x = a.optJSONObject(i); if (x != null) c.msgs.put(x.optLong("s"), x); }
            while (c.msgs.size() > 300) c.msgs.remove(c.msgs.firstKey());
            if (o.has("next") && o.optLong("next") > c.next) c.next = o.optLong("next");
            if (o.optBoolean("more")) poll(c);
            render(); return;
        }
        if ("meshNodes".equals(m)) {
            Conv c = find(ip, o.optString("node", ip), o.optInt("slot", -1)); if (c == null) return;
            JSONArray a = o.optJSONArray("nodes"); c.nodesTotal = o.optInt("total");
            if (o.optInt("page") == 0) c.nodes.clear();
            if (a != null) for (int i = 0; i < a.length(); i++) { JSONObject x = a.optJSONObject(i); if (x != null) { try { x.put("_now", o.optLong("now")); } catch (Exception ignored) { } c.nodes.put(x.optString("id"), x); } }
            int page = o.optInt("page"); if ((page + 1) * 8 < c.nodesTotal) { JSONObject q = RadioNet.slot(c.slot); try { q.put("page", page + 1); } catch (Exception ignored) { } net.send(c.ip, "meshNodes", q); }
            render();
        }
    }
    private Conv find(String ip, String node, int slot) { for (Conv c : convs.values()) if (c.ip.equals(ip) && c.slot == slot) { if (c.node == null) c.node = node; return c; } return null; }

    private void render() {
        tabs.removeAllViews();
        for (final String k : new ArrayList<String>(convs.keySet())) {
            Conv c = convs.get(k); LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-2, -1); lp.rightMargin = (int) (4 * d);
            tabs.addView(RadioNet.btn(this, (k.equals(sel) ? "● " : "") + c.title(), k.equals(sel) ? ("mt".equals(c.kind) ? 0xFF2E7D32 : 0xFF6A1B9A) : 0xFF263340, new Runnable() { public void run() { sel = k; toNode = ""; toCh = 0; sig = ""; render(); } }), lp);
        }
        Conv c = cur();
        if (c == null) { head.setText("Žádný mesh slot. V panelu Komunikace přidej slot s funkcí Meshtastic nebo MeshCore (SPI modul E22-900M / E80, nebo Meshtastic uzel přes UART)."); return; }
        JSONObject i = c.info;
        if (i != null) {
            if ("mt".equals(c.kind)) head.setText(String.format(Locale.US, "Já: %s (%s / %s) · %s · klíč %s · přeposílání %s · %s%s", i.optString("me"), i.optString("long"), i.optString("short"), (i.optJSONArray("chans") != null && i.optJSONArray("chans").length() > 1 ? "kanály " + chans(c) : "kanál " + i.optString("chName")),
                    i.optString("psk").length() == 0 ? "bez šifrování" : "AQ==".equals(i.optString("psk")) ? "výchozí (veřejný)" : "vlastní", i.optInt("fwd") == 1 ? "ano" : "ne", i.optBoolean("uart") ? "uzel přes UART (TEXTMSG)" : "přímo na LoRa modulu",
                    i.optString("pub").length() > 0 ? " · 🔑 PKI " + i.optString("pub").substring(0, Math.min(8, i.optString("pub").length())) + "…" : ""));
            else head.setText(String.format(Locale.US, "Já: %s · identita %s… · kanály: %s · opakovač %s · ohlášení %s", i.optString("name"), i.optString("pub"), chans(c), i.optInt("fwd") == 1 ? "ano" : "ne",
                    i.optInt("advMin") > 0 ? "každých " + i.optInt("advMin") + " min" : "jen ručně"));
        }
        target.setText("Komu: " + targetText(c) + "  (klepni pro změnu)");
        String s = showNodes + "|" + c.key() + "|" + c.msgs.size() + "|" + (c.msgs.isEmpty() ? 0 : c.msgs.lastKey()) + "|" + c.nodes.size() + "|" + c.nodesTotal;
        if (s.equals(sig)) return;
        boolean bottom = sv.getScrollY() + sv.getHeight() >= list.getHeight() - 40 * d;
        sig = s; list.removeAllViews();
        if (showNodes) renderNodes(c); else renderMsgs(c);
        if (!showNodes && bottom) sv.post(new Runnable() { public void run() { sv.fullScroll(View.FOCUS_DOWN); } });
    }

    private String chans(Conv c) {
        JSONArray a = c.info != null ? c.info.optJSONArray("chans") : null; if (a == null) return "Public";
        StringBuilder b = new StringBuilder(); for (int i = 0; i < a.length(); i++) b.append(i > 0 ? ", " : "").append(a.optString(i)); return b.toString();
    }
    private String chanName(Conv c, int k) { JSONArray a = c.info != null ? c.info.optJSONArray("chans") : null; return a != null && k < a.length() ? a.optString(k) : "kanál " + k; }
    private String targetText(Conv c) {
        if (toNode.length() > 0) {
            JSONObject n = c.nodes.get(toNode); String nm = n != null && n.optString("ln").length() > 0 ? " – " + n.optString("ln") : "";
            if ("mc".equals(c.kind)) return "kontakt " + toNode + nm + " (soukromě, ECDH, s potvrzením)";
            return "uzel " + toNode + nm + (n != null && n.optBoolean("pk") ? " (soukromě 🔒 PKI, s potvrzením)" : " (přímo klíčem kanálu – uzel zatím neposlal klíč, s potvrzením)");
        }
        if ("mc".equals(c.kind)) return "kanál " + chanName(c, toCh);
        return "kanál " + (c.info == null ? "" : c.info.optJSONArray("chans") != null ? chanName(c, toCh) : c.info.optString("chName")) + " (všichni)";
    }

    private void renderMsgs(Conv c) {
        if ("mt".equals(c.kind) && c.info != null && c.info.has("bad") && !c.info.optBoolean("uart") && c.info.optLong("rx") == 0) {
            long bad = c.info.optLong("bad");
            list.addView(RadioNet.tv(this, bad > 0 ? "Slyším " + bad + " zpráv, ale s jiným kanálem nebo klíčem. V Nastavení vlož odkaz na kanály z aplikace Meshtastic."
                    : "Zatím žádný uzel neslyším. Rychlost sítě a kmitočet musí být stejné jako v aplikaci Meshtastic (Nastavení).", 0xFFFFB74D, 13, true));
        }
        if (c.msgs.isEmpty()) { list.addView(RadioNet.tv(this, "Zatím žádné zprávy. Base je drží v paměti (posledních 40 na slot).", 0xFF607D8B, 13, false)); return; }
        long now = c.info != null ? c.info.optLong("now") : 0; SimpleDateFormat f = new SimpleDateFormat("d.M. HH:mm", Locale.US);
        for (JSONObject m : c.msgs.values()) {
            boolean own = m.optBoolean("o");
            LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding((int) (8 * d), (int) (4 * d), (int) (8 * d), (int) (4 * d));
            cz.maros.phonemodule.compat.Look.card(box, own ? 0xFF1B3A2A : 0xFF1A2530); box.setPadding((int) (12 * d), (int) (7 * d), (int) (12 * d), (int) (8 * d));
            String who;
            if ("mt".equals(c.kind)) {
                String from = m.optString("f"); String fn = m.optString("fn");
                who = own ? "já" : "!00000000".equals(from) ? "uzel přes UART" : (fn.length() > 0 ? fn + " (" + from + ")" : from);
                if (!"!ffffffff".equals(m.optString("to"))) who = (own ? "já → " + (fn.length() > 0 ? fn : m.optString("to")) : who) + " (přímá" + (m.optBoolean("k") ? " 🔒" : "") + ")";
                else if (c.info != null && c.info.optJSONArray("chans") != null && c.info.optJSONArray("chans").length() > 1) who += " · " + chanName(c, m.optInt("c"));
            } else if (m.optInt("c") < 0) { String fn = m.optString("fn"); who = (own ? "já → " : "") + (fn.length() > 0 ? fn : m.optString("p")) + " (soukromá)"; }
            else who = (own ? "já" : "kanál") + " · " + chanName(c, m.optInt("c"));
            if (own) { int a = m.optInt("a"); who += a == 1 ? " · ⌛ čeká na potvrzení" : a == 2 ? " · ✓ doručeno" : a == 3 ? " · ✗ nedoručeno" : ""; }
            long t = m.optLong("ts") > 1600000000L ? m.optLong("ts") : (now > 1600000000L ? System.currentTimeMillis() / 1000 - (now - m.optLong("t")) : 0);
            String meta = who + (t > 0 ? " · " + f.format(new Date(t * 1000)) : "") + (!own && m.optDouble("r") != 0 ? String.format(Locale.US, " · %.0f dBm / %.1f dB", m.optDouble("r"), m.optDouble("n")) : "");
            box.addView(RadioNet.tv(this, meta, own ? 0xFFA5D6A7 : 0xFF80CBC4, 11, false));
            box.addView(RadioNet.tv(this, m.optString("x"), 0xFFECEFF1, 15, false));
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.topMargin = (int) (4 * d); if (own) lp.leftMargin = (int) (40 * d); else lp.rightMargin = (int) (40 * d);
            list.addView(box, lp);
        }
    }

    private void renderNodes(final Conv c) {
        list.addView(RadioNet.tv(this, "Uzly v dosahu: " + c.nodesTotal + ("mc".equals(c.kind) ? " (z ohlášení ADVERT, podpis se neověřuje)" : ""), 0xFFB0BEC5, 13, true));
        for (final JSONObject n : c.nodes.values()) {
            LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL); cz.maros.phonemodule.compat.Look.card(box); box.setPadding((int) (8 * d), (int) (4 * d), (int) (8 * d), (int) (4 * d));
            String name = n.optString("ln"); if (name.length() == 0) name = n.optString("id");
            long ago = n.optLong("_now") - n.optLong("h");
            String type = "mc".equals(c.kind) ? new String[] { "", "chat", "opakovač", "místnost", "senzor" }[Math.max(0, Math.min(4, n.optInt("ty")))] : n.optString("sn");
            String flags = "mc".equals(c.kind) ? (n.optBoolean("ver") ? " · ✓ podpis" : "") : (n.optBoolean("pk") ? " · 🔑" : "") + (n.optBoolean("kc") ? " · ⚠ změnil klíč" : "");
            box.addView(RadioNet.tv(this, name + (type.length() > 0 ? " · " + type : "") + " · " + n.optString("id") + flags, 0xFFECEFF1, 14, true));
            String line = String.format(Locale.US, "slyšen před %s · %.0f dBm / %.1f dB · skoků %d", RadioNet.age(ago), n.optDouble("r"), n.optDouble("q"), n.optInt("hop"));
            if (n.optBoolean("pos")) line += String.format(Locale.US, " · %.5f, %.5f", n.optDouble("lat"), n.optDouble("lon"));
            box.addView(RadioNet.tv(this, line, 0xFF90A4AE, 12, false));
            box.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { toNode = n.optString("id"); showNodes = false; sig = ""; render(); input.requestFocus(); } });
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.topMargin = (int) (4 * d);
            list.addView(box, lp);
        }
        list.addView(RadioNet.tv(this, "Klepnutím na uzel mu napíšeš soukromou zprávu (s potvrzením doručení).", 0xFF607D8B, 12, false));
    }

    private void pickTarget() {
        final Conv c = cur(); if (c == null) return;
        if ("mc".equals(c.kind)) {
            JSONArray a = c.info != null ? c.info.optJSONArray("chans") : null; int n = a != null ? a.length() : 1;
            final List<String> ids = new ArrayList<String>(); List<String> it = new ArrayList<String>();
            for (int i = 0; i < n; i++) { ids.add("#" + i); it.add("Kanál " + chanName(c, i)); }
            for (JSONObject x : c.nodes.values()) if (x.optInt("ty") == 1 || x.optInt("ty") == 0) { ids.add(x.optString("id")); it.add("Soukromě: " + (x.optString("ln").length() > 0 ? x.optString("ln") : x.optString("id"))); }
            new AlertDialog.Builder(this).setTitle("Komu (MeshCore)").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                String k = ids.get(w); if (k.startsWith("#")) { toCh = Integer.parseInt(k.substring(1)); toNode = ""; } else toNode = k; render(); } }).show();
        } else {
            final List<String> ids = new ArrayList<String>(); List<String> it = new ArrayList<String>(); JSONArray a = c.info != null ? c.info.optJSONArray("chans") : null;
            if (a == null || a.length() == 0) { ids.add("#0"); it.add("Kanál (všichni)"); } else for (int i = 0; i < a.length(); i++) { ids.add("#" + i); it.add("Kanál " + a.optString(i) + " (všichni)"); }
            for (JSONObject n : c.nodes.values()) { ids.add(n.optString("id")); it.add(n.optString("ln").length() > 0 ? n.optString("ln") + " · " + n.optString("id") : n.optString("id")); }
            new AlertDialog.Builder(this).setTitle("Komu").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { String k = ids.get(w); if (k.startsWith("#")) { toCh = Integer.parseInt(k.substring(1)); toNode = ""; } else toNode = k; render(); } }).show();
        }
    }

    private void sendMsg() {
        Conv c = cur(); String t = input.getText().toString().trim(); if (c == null || t.length() == 0) return;
        if (t.getBytes().length > 180) { Toast.makeText(this, "Zpráva je moc dlouhá (max ~180 B)", Toast.LENGTH_SHORT).show(); return; }
        try {
            JSONObject o = RadioNet.slot(c.slot); o.put("text", t).put("since", c.next);
            if ("mc".equals(c.kind)) { o.put("ch", toCh); if (toNode.length() > 0) o.put("to", toNode); } else o.put("to", toNode).put("ch", toCh);
            net.send(c.ip, "meshSend", o); input.setText("");
        } catch (Exception ignored) { }
    }

    private void announce() {
        Conv c = cur(); if (c == null) return;
        net.send(c.ip, "meshAdvert", RadioNet.slot(c.slot));
        Toast.makeText(this, "mt".equals(c.kind) ? "NodeInfo odesláno (jméno + klíč PKI)" : "Podepsané ohlášení odesláno", Toast.LENGTH_SHORT).show();
    }

    private void note(String t, String m) { if (!isFinishing()) new AlertDialog.Builder(this).setTitle(t).setMessage(m).setPositiveButton("Dobře", null).show(); }

    private EditText field(LinearLayout l, String label, String v, int type) {
        TextView t = new TextView(this); t.setText(label); l.addView(t);
        EditText e = new EditText(this); e.setSingleLine(true); e.setText(v); if (type != 0) e.setInputType(type); l.addView(e); return e;
    }
    /** Nastaveni site Meshtastic: odkaz z aplikace, nebo rucne rychlost, kmitocet a az 8 kanalu. */
    private void mtSettings(final Conv c) {
        if (isFinishing() || c.net == null) return;
        final JSONObject n = c.net, i = c.info != null ? c.info : new JSONObject(); final boolean haveInfo = c.info != null;
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (14 * d), (int) (6 * d), (int) (14 * d), 0);
        final int text = InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_FLAG_NO_SUGGESTIONS, dec = InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL;
        final JSONArray ms = n.optJSONArray("modems") != null ? n.optJSONArray("modems") : new JSONArray();
        final int[] modem = { n.optInt("modem", -1) };
        final android.widget.Button bm = new cz.maros.phonemodule.compat.Btn(this); bm.setText(modemText(ms, modem[0], n)); 
        TextView t0 = new TextView(this); t0.setText("Rychlost sítě (v aplikaci Nastavení, LoRa, předvolba)"); l.addView(t0); l.addView(bm);
        final android.widget.CheckBox au = new android.widget.CheckBox(this); au.setText("Kmitočet spočítat jako Meshtastic (EU_868)"); au.setChecked(Math.abs(n.optDouble("freq") - n.optDouble("auto")) < 0.0006); l.addView(au);
        final EditText fr = field(l, "Kmitočet [MHz]", String.format(Locale.US, "%.4f", n.optDouble("freq")), dec); fr.setEnabled(!au.isChecked());
        au.setOnCheckedChangeListener(new android.widget.CompoundButton.OnCheckedChangeListener() { public void onCheckedChanged(android.widget.CompoundButton b, boolean on) { fr.setEnabled(!on); } });
        bm.setOnClickListener(new View.OnClickListener() { public void onClick(View v) {
            String[] it = new String[ms.length()]; for (int k = 0; k < it.length; k++) it[k] = modemText(ms, ms.optJSONArray(k).optInt(0), n);
            new AlertDialog.Builder(MeshActivity.this).setTitle("Rychlost sítě").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { modem[0] = ms.optJSONArray(w).optInt(0); bm.setText(modemText(ms, modem[0], n)); au.setChecked(true); } }).show();
        } });
        final JSONArray ch = n.optJSONArray("chs") != null ? n.optJSONArray("chs") : new JSONArray(); final int rows = Math.min(8, ch.length() + 1);
        l.addView(RadioNet.tv(this, "Název i klíč kanálu musí sedět přesně, včetně velikosti písmen. Klíč AQ== je veřejný.", 0xFF607D8B, 13, false));
        final EditText[] nm = new EditText[rows], ky = new EditText[rows];
        for (int k = 0; k < rows; k++) { JSONArray x = ch.optJSONArray(k); nm[k] = field(l, k == 0 ? "Kanál 0 (hlavní) – název" : "Kanál " + k + " – název", x != null ? x.optString(0) : "", text); ky[k] = field(l, "Kanál " + k + " – klíč", x != null ? x.optString(1) : "", text); }
        final EditText ln = haveInfo ? field(l, "Jméno uzlu", i.optString("long"), text) : null, sh = haveInfo ? field(l, "Zkratka (max 4 znaky)", i.optString("short"), text) : null;
        final EditText hp = haveInfo ? field(l, "Počet skoků (1–7)", "" + i.optInt("hops", 3), InputType.TYPE_CLASS_NUMBER) : null, im = haveInfo ? field(l, "Ohlásit se každých N minut", "" + i.optInt("infoMin", 180), InputType.TYPE_CLASS_NUMBER) : null;
        final android.widget.CheckBox fw = new android.widget.CheckBox(this); fw.setText("Přeposílat cizí zprávy"); fw.setChecked(i.optInt("fwd") == 1); if (haveInfo) l.addView(fw);
        ScrollView s = new ScrollView(this); s.addView(l);
        new AlertDialog.Builder(this).setTitle(c.title()).setView(s).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            try {
                JSONObject o = RadioNet.slot(c.slot); o.put("chs", 1); double f = 0;
                if (!au.isChecked()) { try { f = Double.parseDouble(fr.getText().toString().trim().replace(',', '.')); } catch (Exception e) { f = -1; } if (!(f >= 863 && f <= 870)) { note("Neuloženo", "Kmitočet musí být 863 až 870 MHz."); return; } }
                o.put("freq", f); if (modem[0] >= 0) o.put("modem", modem[0]);
                for (int k = 0; k < rows; k++) {
                    String a = nm[k].getText().toString().trim(), b = ky[k].getText().toString().trim();
                    if (k == 0 && a.length() == 0) { note("Neuloženo", "Hlavní kanál musí mít název, výchozí je LongFast."); return; }
                    if (!MeshLink.keyOk(b)) { note("Neuloženo", "Klíč kanálu " + k + " musí být base64 s délkou 1, 16 nebo 32 bajtů."); return; }
                    o.put(k == 0 ? "chName" : "n" + k, a).put(k == 0 ? "psk" : "k" + k, b);
                }
                if (haveInfo) { o.put("long", ln.getText().toString().trim()).put("short", sh.getText().toString().trim()).put("fwd", fw.isChecked() ? 1 : 0); try { o.put("hops", Integer.parseInt(hp.getText().toString().trim())).put("infoMin", Integer.parseInt(im.getText().toString().trim())); } catch (Exception ignored) { } }
                net.send(c.ip, "meshCfg", o); c.net = null; Toast.makeText(MeshActivity.this, "Ukládám do uzlu", Toast.LENGTH_SHORT).show();
            } catch (Exception ignored) { }
        } }).setNeutralButton("Převzít odkazem", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { linkDialog(c); } }).setNegativeButton("Zrušit", null).show();
    }
    private static String modemText(JSONArray ms, int id, JSONObject n) {
        for (int k = 0; k < ms.length(); k++) { JSONArray m = ms.optJSONArray(k); if (m != null && m.optInt(0) == id) return m.optString(1) + " (" + m.optInt(2) + " kHz, SF" + m.optInt(3) + ")"; }
        return String.format(Locale.US, "vlastní: %.1f kHz, SF%d", n.optDouble("bw"), n.optInt("sf"));
    }
    @SuppressWarnings("deprecation")
    private void linkDialog(final Conv c) {
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (14 * d), (int) (6 * d), (int) (14 * d), 0);
        l.addView(RadioNet.tv(this, "V aplikaci Meshtastic dej u kanálů sdílet (QR kód) a zkopíruj odkaz. Nastaví se všechny kanály, klíče, rychlost i kmitočet. Odkaz obsahuje klíče, nikomu ho neposílej.", 0xFF607D8B, 13, false));
        String clip = ""; try { CharSequence q = ((android.text.ClipboardManager) getSystemService(CLIPBOARD_SERVICE)).getText(); if (q != null) clip = MeshLink.find(q.toString()); } catch (Exception ignored) { }
        final EditText e = field(l, "Odkaz https://meshtastic.org/e/#…", clip, InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_URI);
        new AlertDialog.Builder(this).setTitle("Převzít síť z Meshtastic").setView(l).setPositiveButton("Převzít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            String u = MeshLink.find(e.getText().toString()); if (u.length() == 0) { note("Síť se nepřevzala", "To není odkaz na kanály Meshtastic. Vlož ho celý i s částí za znakem #."); return; }
            if (u.length() > 850) { note("Síť se nepřevzala", "Odkaz je moc dlouhý. Vlož ho na webu základny v záložce Síť."); return; }
            try { JSONObject o = RadioNet.slot(c.slot); o.put("url", u); linkAt = SystemClock.uptimeMillis(); net.send(c.ip, "meshLink", o);
                h.postDelayed(new Runnable() { public void run() { if (linkAt > 0 && SystemClock.uptimeMillis() - linkAt >= 7900) { linkAt = 0; note("Uzel neodpověděl", "Zkus to znovu. Základna nebo hub musí mít firmware 2.9.454 nebo novější."); } } }, 8000);
            } catch (Exception ignored) { }
        } }).setNegativeButton("Zrušit", null).show();
    }

    private void settings() {
        final Conv c0 = cur(); if (c0 == null) return;
        if ("mt".equals(c0.kind) && c0.info != null && c0.info.optJSONArray("chans") != null && !c0.info.optBoolean("uart")) { wantSet = true; net.send(c0.ip, "meshNet", RadioNet.slot(c0.slot)); return; }
        final Conv c = c0; if (c.info == null) return; final JSONObject i = c.info; final boolean mt = "mt".equals(c.kind);
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (14 * d), (int) (6 * d), (int) (14 * d), 0);
        final String[] keys = mt ? new String[] { "long", "short", "chName", "psk", "fwd", "hops", "infoMin" } : new String[] { "name", "chans", "fwd", "advMin" };
        final String[] lab = mt ? new String[] { "Jméno uzlu (dlouhé)", "Zkratka (max 4 znaky)", "Kanál (LongFast = veřejný; musí sedět s modemem)", "Klíč PSK v Base64 (AQ== = výchozí veřejný, prázdné = bez šifrování)",
                "Přeposílat cizí pakety (1 = ano, spotřebuje klíčovací poměr)", "Počet skoků (1–7)", "NodeInfo každých N minut" }
                : new String[] { "Jméno uzlu (ve zprávách a ohlášení)", "Další kanály: #jmeno nebo jmeno=hex32 (klíč), oddělené ;", "Opakovač: přeposílat zaplavu (1 = ano)", "Ohlášení každých N minut (0 = jen tlačítkem)" };
        final int numFrom = mt ? 4 : 2;
        final EditText[] ed = new EditText[keys.length];
        for (int k = 0; k < keys.length; k++) {
            TextView t = new TextView(this); t.setText(lab[k]); l.addView(t);
            ed[k] = new EditText(this); ed[k].setText(i.optString(keys[k], ""));
            if (!mt && k == 1) ed[k].setText(i.optString("chansCfg"));
            if (k >= numFrom) { ed[k].setInputType(InputType.TYPE_CLASS_NUMBER); ed[k].setText(String.valueOf(i.optInt(keys[k]))); }
            l.addView(ed[k]);
        }
        ScrollView s = new ScrollView(this); s.addView(l);
        new AlertDialog.Builder(this).setTitle(c.title()).setView(s).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            try {
                JSONObject o = RadioNet.slot(c.slot);
                for (int k = 0; k < keys.length; k++) { String v = ed[k].getText().toString().trim(); if (k >= numFrom) { try { o.put(keys[k], Integer.parseInt(v)); } catch (Exception ignored) { } } else o.put(keys[k], v); }
                net.send(c.ip, "meshCfg", o); Toast.makeText(MeshActivity.this, "Uloženo", Toast.LENGTH_SHORT).show();
            } catch (Exception ignored) { }
        } }).setNegativeButton("Zrušit", null).show();
    }
}
