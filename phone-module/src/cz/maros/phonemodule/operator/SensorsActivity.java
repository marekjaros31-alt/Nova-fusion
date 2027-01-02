package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.InputType;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Lidary a ToF - nastaveni a diagnostika vsech dalkomeru projektu na jednom miste:
 *  - Sensor Hub Drone: lidar STL-27L (otacky, body/s, platne body, CRC, sektory), ToF na strop VL53L1X, MTF-01P pres letovy radic,
 *  - LiDAR Bridge: lidar LDS (otacky, vykon motoru, pakety, chyby, sektory),
 *  - modul MAROS Phone: ze ktereho lidaru bere SLAM (auto / bridge / dron), frekvence skenu, posledni sken,
 *  - podvozek a hlava Pan-Tilt: ToF.
 * Zdroje: telemetrie uzlu GNSS (UDP 4216 primo i /api/gnss/nodes modulu, ,"sens":{...}), rychle pakety "nav" (10x za s), /api/status modulu.
 * Nastaveni jde do uzlu prikazem OP_CFG "klic=hodnota" (primo UDP 4217, nebo pres modul /api/gnss/cmd op=cfg); uzel ho ulozi do flash.
 */
public class SensorsActivity extends Activity {

    static final long STALE_MS = 4000, DROP_MS = 60000;

    static final class Btn { String label; Runnable act; int color; Btn(String l, int c, Runnable a) { label = l; color = c; act = a; } }

    static final class Card {
        String key, title, sub = "", state = "", warn = "";
        int order, stateColor = 0xFF66BB6A;
        long at;
        final List<String[]> rows = new ArrayList<String[]>();     // {popisek, hodnota}
        int[] sectors;                                             // 8 sektoru mm (-1 / 0 = nic), 0 = vpred
        int[] scan;                                                // 360 binu mm
        int ringWarn;                                              // prah ochrany [mm] do radaru
        final List<Btn> btns = new ArrayList<Btn>();
    }

    private final Map<String, Card> cards = new LinkedHashMap<String, Card>();
    private final Handler h = new Handler();
    private RemoteApi api;
    private cz.maros.phonemodule.GnssNodes direct;
    private android.net.wifi.WifiManager.MulticastLock bcast;
    private final Map<String, JSONObject> modNodes = new LinkedHashMap<String, JSONObject>();
    private final Map<String, JSONObject> modNav = new LinkedHashMap<String, JSONObject>();
    private final Map<String, JSONObject> modStatus = new LinkedHashMap<String, JSONObject>();
    private final Map<String, JSONObject> modScan = new LinkedHashMap<String, JSONObject>();
    private final Set<String> busy = new HashSet<String>();
    private String[] urls = new String[0], names = new String[0];
    private float d;
    private SView view;
    private int tick;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        api = new RemoteApi(h);
        String[] u = getIntent().getStringArrayExtra("urls"), n = getIntent().getStringArrayExtra("names");
        if (u != null) urls = u;
        if (n != null) names = n;
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = new cz.maros.phonemodule.compat.Bar(this);
        TextView title = new TextView(this);
        title.setText("  Lidary a ToF – nastavení a diagnostika");
        title.setTextColor(Color.WHITE); title.setTextSize(16); title.setTypeface(Typeface.DEFAULT_BOLD);
        bar.addView(title, new LinearLayout.LayoutParams(0, -2, 1));
        Button help = new cz.maros.phonemodule.compat.Btn(this);
        help.setText("Nápověda"); help.setTextColor(Color.WHITE); help.setTextSize(13); help.setBackgroundColor(0xFF263340);
        help.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { help(); } });
        bar.addView(help, new LinearLayout.LayoutParams((int) (110 * d), (int) (46 * d)));
        Button raw = new cz.maros.phonemodule.compat.Btn(this);
        raw.setText("Surová data"); raw.setTextColor(Color.WHITE); raw.setTextSize(13); raw.setBackgroundColor(0xFF2E7D32);
        raw.setOnClickListener(new View.OnClickListener() { public void onClick(View v) {
            Intent ri = new Intent(SensorsActivity.this, LidarRawActivity.class); ri.putExtra("urls", urls); ri.putExtra("names", names); startActivity(ri);
        } });
        LinearLayout.LayoutParams rl = new LinearLayout.LayoutParams((int) (130 * d), (int) (46 * d));
        rl.rightMargin = (int) (4 * d);
        bar.addView(raw, rl);
        Button back = new cz.maros.phonemodule.compat.Btn(this);
        back.setText("Zpět"); back.setTextColor(Color.WHITE); back.setTextSize(13); back.setBackgroundColor(0xFF1565C0);
        back.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { finish(); } });
        LinearLayout.LayoutParams bl = new LinearLayout.LayoutParams((int) (90 * d), (int) (46 * d));
        bl.leftMargin = (int) (4 * d);
        bar.addView(back, bl);
        root.addView(bar);
        ScrollView sv = new ScrollView(this);
        view = new SView(this);
        sv.addView(view);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
    }

    @Override
    protected void onResume() {
        super.onResume();
        try {
            android.net.wifi.WifiManager wm = (android.net.wifi.WifiManager) getApplicationContext().getSystemService(WIFI_SERVICE);
            bcast = wm.createMulticastLock("maros:sensors"); bcast.setReferenceCounted(false); bcast.acquire();
        } catch (Throwable ignored) { }
        direct = new cz.maros.phonemodule.GnssNodes(new cz.maros.phonemodule.GnssNodes.Pos() {
            public double[] module() { return null; }
            public double[] operator() { return null; }
        }, null);
        try { JSONObject off = new JSONObject(); off.put("mode", "off"); direct.settings(off); } catch (Exception ignored) { }
        direct.start();
        h.post(poll);
    }

    @Override
    protected void onPause() {
        h.removeCallbacks(poll);
        if (direct != null) direct.stop();
        if (bcast != null && bcast.isHeld()) bcast.release();
        super.onPause();
    }

    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }

    private String modName(int i) { return i < names.length && names[i] != null && names[i].length() > 0 ? names[i] : urls[i]; }

    // ------------------------------------------------------------ sber dat

    private final Runnable poll = new Runnable() { public void run() {
        for (int i = 0; i < urls.length; i++) {
            final String url = urls[i];
            get(url, "/api/status", 1500, modStatus);
            get(url, "/api/navsens", 1200, modNav);
            if (tick % 2 == 0) get(url, "/api/lidar", 1500, modScan);
            if (tick % 4 == 0) get(url, "/api/gnss/nodes", 2500, modNodes);
        }
        rebuild();
        tick++;
        view.refresh();
        h.postDelayed(this, 500);
    } };

    private void get(final String url, final String path, int to, final Map<String, JSONObject> into) {
        final String k = url + path;
        if (busy.contains(k)) return;
        busy.add(k);
        api.getFrom(url, path, to, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            busy.remove(k);
            if (o != null) into.put(url, o); else if (path.equals("/api/lidar")) into.remove(url);
        } });
    }

    private Card card(String key) {
        Card c = cards.get(key);
        if (c == null) { c = new Card(); c.key = key; cards.put(key, c); }
        c.rows.clear(); c.btns.clear(); c.warn = ""; c.sectors = null; c.scan = null; c.ringWarn = 0;
        return c;
    }

    /** Uzly: nejcerstvejsi telemetrie kazdeho uzlu (tlm) + odkud prisla (url modulu nebo "" = primo) + ip a jmeno prijimace. */
    private Map<String, Object[]> nodes() {
        Map<String, Object[]> best = new LinkedHashMap<String, Object[]>();       // node -> {tlm, age, via, dev}
        List<JSONArray> arrs = new ArrayList<JSONArray>();
        List<String> from = new ArrayList<String>();
        for (Map.Entry<String, JSONObject> m : modNodes.entrySet()) { arrs.add(m.getValue().optJSONArray("rx")); from.add(m.getKey()); }
        if (direct != null) { arrs.add(direct.json(direct.now()).optJSONArray("rx")); from.add(""); }
        for (int k = 0; k < arrs.size(); k++) {
            JSONArray a = arrs.get(k);
            for (int i = 0; a != null && i < a.length(); i++) {
                JSONObject e = a.optJSONObject(i);
                JSONObject t = e == null ? null : e.optJSONObject("tlm");
                if (t == null || t.optJSONObject("sens") == null) continue;
                String node = e.optString("node", t.optString("node", ""));
                long ag = e.optLong("age", 99999);
                Object[] old = best.get(node);
                if (old == null || ag < (Long) old[1]) best.put(node, new Object[] { t, ag, from.get(k), e.optString("dev", "") });
            }
        }
        return best;
    }

    private JSONObject navFor(String node) {
        JSONObject best = null; long bestAge = Long.MAX_VALUE;
        List<JSONArray> arrs = new ArrayList<JSONArray>();
        if (direct != null) arrs.add(direct.navJson(direct.now()));
        for (JSONObject o : modNav.values()) arrs.add(o.optJSONArray("nav"));
        for (JSONArray a : arrs) for (int i = 0; a != null && i < a.length(); i++) {
            JSONObject o = a.optJSONObject(i);
            if (o == null || !node.equals(o.optString("node"))) continue;
            long age = o.optLong("age", 99999);
            if (age < bestAge) { best = o; bestAge = age; }
        }
        return best != null && bestAge < 3000 ? best : null;
    }

    static int[] ints(JSONArray a, int n) {
        if (a == null || a.length() < n) return null;
        int[] r = new int[n];
        for (int i = 0; i < n; i++) r[i] = a.optInt(i, -1);
        return r;
    }

    static String mm(int v) { return v <= 0 ? "–" : (v < 1000 ? v + " mm" : String.format(Locale.US, "%.2f m", v / 1000.0)); }

    private void rebuild() {
        long now = SystemClock.uptimeMillis();
        for (Map.Entry<String, Object[]> m : nodes().entrySet()) nodeCards(m.getKey(), m.getValue(), now);
        for (int i = 0; i < urls.length; i++) moduleCards(urls[i], modName(i), now);
        for (java.util.Iterator<Card> it = cards.values().iterator(); it.hasNext(); ) if (now - it.next().at > DROP_MS) it.remove();
    }

    private void nodeCards(final String node, Object[] v, long now) {
        JSONObject t = (JSONObject) v[0];
        long age = (Long) v[1];
        final String via = (String) v[2], dev = (String) v[3];
        JSONObject s = t.optJSONObject("sens");
        if (s == null) return;
        JSONObject nav = navFor(node);
        String place = via.length() > 0 ? " · přes modul" : " · přímo Wi-Fi";
        JSONObject li = s.optJSONObject("lidar");
        if (li != null) {
            final boolean lds = "LDS".equals(li.optString("type"));
            final Card c = card(node + ":lidar");
            c.at = now - age; c.order = lds ? 3 : 0;
            c.title = lds ? "LiDAR Bridge – lidar LDS" : "Sensor Hub Drone – lidar " + li.optString("type", "STL-27L");
            c.sub = "uzel " + node + place;
            boolean on = li.optBoolean("on", true), alive = li.optBoolean("alive");
            c.state = !on ? (lds ? "motor vyp." : "vypnuto (UART pro GPS)") : alive ? "živě" : "bez dat";
            c.stateColor = !on ? 0xFF90A4AE : alive ? 0xFF66BB6A : 0xFFFF8A65;
            c.rows.add(new String[] { "otáčky", String.format(Locale.US, "%.0f ot/min", li.optDouble("rpm")) + (lds ? String.format(Locale.US, " · motor %.0f %%", li.optDouble("duty")) : String.format(Locale.US, " · %.1f Hz", li.optDouble("hz"))) });
            if (!lds) {
                c.rows.add(new String[] { "body za s", String.format(Locale.US, "%.0f  (platné %.0f %%)", li.optDouble("pps"), li.optDouble("valid")) });
                c.rows.add(new String[] { "pakety / CRC chyby", li.optLong("pkts") + " / " + li.optLong("crc") });
                c.rows.add(new String[] { "montáž", String.format(Locale.US, "natočení %.0f°%s · filtr %s – %s", li.optDouble("yaw"), li.optBoolean("mirror") ? " · vzhůru nohama" : "", mm(li.optInt("min")), mm(li.optInt("max"))) });
                c.rows.add(new String[] { "skeny do telefonu", li.optBoolean("tx") ? "ano (SLAM, UDP 4213)" : "ne" });
                JSONArray mot = li.optJSONArray("mot");
                if (mot != null && mot.length() >= 3) {
                    double tg = mot.optDouble(0); int du = mot.optInt(1), fl = mot.optInt(2);
                    String ms = (fl & 2) == 0 ? "vypnutý" : tg <= 0 ? "automaticky (vnitřní regulace lidaru, 10 Hz)" : (fl & 1) == 0 ? String.format(Locale.US, "cíl %.1f Hz – PWM není zapojené (lidar_pwm_pin)", tg) : String.format(Locale.US, "cíl %.1f Hz · PWM %d %%", tg, du);
                    c.rows.add(new String[] { "motor", ms });
                }
                c.rows.add(new String[] { "ochrana – překážka", mm(s.optInt("obstWarn")) });
                c.ringWarn = s.optInt("obstWarn");
            } else {
                c.rows.add(new String[] { "pakety / chybné / checksum", li.optLong("pkts") + " / " + li.optLong("bad") + " / " + li.optLong("crc") });
                c.rows.add(new String[] { "korekce dosahu", li.optInt("rangeOff") + " cm" });
                c.rows.add(new String[] { "odběratelé skenů (telefony)", String.valueOf(li.optInt("subs")) });
            }
            int[] sec = nav != null ? ints(nav.optJSONArray("sec"), 8) : null;
            if (sec == null) sec = ints(li.optJSONArray("sec"), 8);
            c.sectors = sec;
            if (sec != null) {
                int mn = -1; for (int x : sec) if (x > 0 && (mn < 0 || x < mn)) mn = x;
                c.rows.add(new String[] { "nejbližší překážka", mm(mn) });
                if (!lds && mn > 0 && c.ringWarn > 0 && mn < c.ringWarn) c.warn = "PŘEKÁŽKA BLÍŽ NEŽ " + mm(c.ringWarn);
            }
            if (lds) {
                final boolean motorOn = on;
                c.btns.add(new Btn(motorOn ? "Motor vypnout" : "Motor zapnout", motorOn ? 0xFF8E2E2E : 0xFF2E7D32, new Runnable() { public void run() { cfg(node, dev, via, "lds_motor", motorOn ? 0 : 1); } }));
                c.btns.add(new Btn("Korekce dosahu…", 0xFF37474F, new Runnable() { public void run() { ask(node, dev, via, "range_offset", "Korekce dosahu vpředu [cm] (−50 až 50)", 0); } }));
            } else {
                final boolean mir = li.optBoolean("mirror"), tx = li.optBoolean("tx");
                final double yaw = li.optDouble("yaw");
                c.btns.add(new Btn("Natočení…", 0xFF37474F, new Runnable() { public void run() { ask(node, dev, via, "lidar_yaw", "O kolik je nula lidaru (šipka) otočená vůči předku dronu [° po směru hodin]", yaw); } }));
                c.btns.add(new Btn(mir ? "Normálně" : "Vzhůru nohama", 0xFF37474F, new Runnable() { public void run() { cfg(node, dev, via, "lidar_mirror", mir ? 0 : 1); } }));
                c.btns.add(new Btn("Filtr…", 0xFF37474F, new Runnable() { public void run() { filter(node, dev, via); } }));
                c.btns.add(new Btn(tx ? "Skeny vyp." : "Skeny zap.", 0xFF37474F, new Runnable() { public void run() { cfg(node, dev, via, "lidar_tx", tx ? 0 : 1); } }));
                final JSONArray mot2 = li.optJSONArray("mot");
                if (mot2 != null && mot2.length() >= 3) {
                    final int fl = mot2.optInt(2);
                    c.btns.add(new Btn("Otáčky…", 0xFF37474F, new Runnable() { public void run() { speedDialog(node, dev, via, (fl & 1) != 0); } }));
                    final boolean pwrOn = (fl & 2) != 0;
                    c.btns.add(new Btn(pwrOn ? "Motor vyp." : "Motor zap.", pwrOn ? 0xFF8E2E2E : 0xFF2E7D32, new Runnable() { public void run() {
                        if ((fl & 4) == 0 && pwrOn) { toast("Lidar nemá spínač napájení (lidar_pwr_pin = -1): motor jde vypnout jen odpojením 5 V. Zapoj spínač a nastav pin v YAML."); return; }
                        cfg(node, dev, via, "lidar_pwr", pwrOn ? 0 : 1);
                    } }));
                }
                c.btns.add(new Btn("Ochrana…", 0xFF37474F, new Runnable() { public void run() { ask(node, dev, via, "obst_warn", "Ochrana před překážkou při řízení z telefonu [mm] (200–5000)", 800); } }));
            }
        }
        JSONObject ce = s.optJSONObject("ceil");
        if (ce != null) {
            final Card c = card(node + ":ceil");
            c.at = now - age; c.order = 1;
            c.title = "Strop – ToF " + ce.optString("type", "VL53L1X");
            c.sub = "uzel " + node + place;
            int v1 = nav != null ? nav.optInt("ceil", -1) : ce.optInt("mm", -1);
            final int warn = ce.optInt("warn");
            boolean okv = v1 > 0;
            c.state = okv ? "živě" : (ce.optLong("reads") > 0 ? "mimo dosah / neplatné" : "senzor neodpovídá");
            c.stateColor = okv ? 0xFF66BB6A : 0xFFFF8A65;
            c.rows.add(new String[] { "vzdálenost od stropu", mm(v1) });
            c.rows.add(new String[] { "ochrana stropu", mm(warn) + " · korekce " + ce.optInt("off") + " mm" });
            c.rows.add(new String[] { "měření / neplatná", ce.optLong("reads") + " / " + ce.optLong("bad") });
            if (okv && v1 < warn) c.warn = "STROP BLÍŽ NEŽ " + mm(warn);
            c.btns.add(new Btn("Práh ochrany…", 0xFF37474F, new Runnable() { public void run() { ask(node, dev, via, "ceil_warn", "Ochrana stropu [mm] (100–4000)", warn); } }));
            c.btns.add(new Btn("Korekce…", 0xFF37474F, new Runnable() { public void run() { ask(node, dev, via, "ceil_offset", "Korekce ToF [mm] (−500 až 500), přičte se k měření", 0); } }));
        }
        JSONObject mt = s.optJSONObject("mtf");
        if (mt != null) {
            final Card c = card(node + ":mtf");
            c.at = now - age; c.order = 2;
            c.title = "Optický tok + výška – " + mt.optString("type", "MTF-01P");
            c.sub = "zapojený v letovém řadiči, hub čte přes MSP · uzel " + node;
            boolean r = mt.optBoolean("range"), f = mt.optBoolean("flow");
            c.state = r || f ? "živě" : "řadič nehlásí";
            c.stateColor = r || f ? 0xFF66BB6A : 0xFFFFB74D;
            c.rows.add(new String[] { "výška nad terénem", r ? String.format(Locale.US, "%.2f m", mt.optInt("cm") / 100.0) : "–" });
            c.rows.add(new String[] { "kvalita toku", f ? mt.optInt("q") + " / 255" : "–" });
            if (f) c.rows.add(new String[] { "tok X / Y", mt.optInt("fx") + " / " + mt.optInt("fy") + " °/s" });
            if (!r && !f) c.warn = "V INAV: Ports → MSP pro MTF, rangefinder_hardware = MSP, opflow_hardware = MSP";
            c.btns.add(new Btn("Nastavit INAV…", 0xFF1565C0, new Runnable() { public void run() { openInav(); } }));
        }
    }

    private void moduleCards(final String url, String name, long now) {
        JSONObject st = modStatus.get(url);
        if (st == null) return;
        JSONObject li = st.optJSONObject("lidar");
        JSONObject sc = modScan.get(url);
        if (li != null || sc != null) {
            JSONObject l = sc != null ? sc : li;
            final Card c = card("mod:" + url + ":lidar");
            c.at = now; c.order = 4;
            c.title = "SLAM v modulu " + name + " – zdroj lidaru";
            c.sub = url.replace("http://", "");
            long ag = l.optLong("ageMs", 99999);
            c.state = ag < 2000 ? "živě" : "bez skenů";
            c.stateColor = ag < 2000 ? 0xFF66BB6A : 0xFFFF8A65;
            int pref = l.optInt("prefer", -1);
            c.rows.add(new String[] { "používá", l.optString("srcName", "–") + (pref < 0 ? " (automaticky)" : " (pevně)") });
            c.rows.add(new String[] { "frekvence / otáčky", String.format(Locale.US, "%.1f Hz · %d ot/min", l.optDouble("hz"), l.optInt("rpm")) });
            c.rows.add(new String[] { "skeny / chybné", l.optLong("frames") + " / " + l.optLong("bad") + " · platných binů " + l.optInt("valid") });
            JSONArray ss = l.optJSONArray("sources");
            for (int i = 0; ss != null && i < ss.length(); i++) {
                JSONObject q = ss.optJSONObject(i);
                if (q != null) c.rows.add(new String[] { q.optString("name"), q.optString("from") + " · " + (q.optLong("ageMs") < 2000 ? "posílá" : "ticho " + q.optLong("ageMs") / 1000 + " s") });
            }
            if (sc != null) c.scan = ints(sc.optJSONArray("r"), 360);
            c.btns.add(new Btn("Zdroj: automaticky", pref < 0 ? 0xFF2E7D32 : 0xFF37474F, new Runnable() { public void run() { source(url, "auto"); } }));
            c.btns.add(new Btn("LiDAR Bridge", pref == 0 ? 0xFF2E7D32 : 0xFF37474F, new Runnable() { public void run() { source(url, "bridge"); } }));
            c.btns.add(new Btn("Dron STL-27L", pref == 1 ? 0xFF2E7D32 : 0xFF37474F, new Runnable() { public void run() { source(url, "drone"); } }));
        }
        JSONObject ch = st.optJSONObject("chassis");
        if (ch != null && ch.has("tofMm")) {
            Card c = card("mod:" + url + ":chassis");
            long ag = ch.optLong("ageMs", 9999);
            c.at = now; c.order = 5;
            c.title = "Podvozek " + ch.optString("name", "") + " – ToF hlavy";
            c.sub = "přes " + name;
            int v = ch.optInt("tofMm", -1);
            c.state = ag < 3000 && v >= 0 ? "živě" : "bez měření";
            c.stateColor = ag < 3000 && v >= 0 ? 0xFF66BB6A : 0xFFFF8A65;
            c.rows.add(new String[] { "vzdálenost", mm(v) });
            if (ch.has("tofAz")) c.rows.add(new String[] { "azimut / elevace", String.format(Locale.US, "%.1f° / %.1f°", ch.optDouble("tofAz"), ch.optDouble("tofEl")) });
        }
        JSONObject hd = st.optJSONObject("head");
        if (hd != null && hd.has("tofOk")) {
            Card c = card("mod:" + url + ":head");
            c.at = now; c.order = 6;
            c.title = "Hlava Pan-Tilt – ToF";
            c.sub = "přes " + name;
            boolean ok = hd.optBoolean("tofOk");
            c.state = ok ? "živě" : "bez měření";
            c.stateColor = ok ? 0xFF66BB6A : 0xFFFF8A65;
            c.rows.add(new String[] { "vzdálenost", ok ? mm(hd.optInt("tofMm", -1)) : "–" });
            if (hd.has("pan")) c.rows.add(new String[] { "natočení", String.format(Locale.US, "pan %.0f° · tilt %.0f°", hd.optDouble("pan"), hd.optDouble("tilt")) });
        }
    }

    // ------------------------------------------------------------ nastaveni

    private void cfg(String node, String dev, String via, String key, double val) {
        String arg = key + "=" + (val == Math.rint(val) ? String.valueOf((long) val) : String.format(Locale.US, "%.1f", val));
        if (via.length() > 0) {
            Map<String, String> q = new HashMap<String, String>();
            q.put("node", node); q.put("dev", dev); q.put("op", "cfg"); q.put("arg", arg);
            api.postTo(via, "/api/gnss/cmd", q);
        } else {
            final cz.maros.phonemodule.GnssNodes g = direct;
            final cz.maros.phonemodule.GnssNodes.Out o = g == null ? null : g.command(node, dev, "cfg", arg, g.now(), System.currentTimeMillis());
            if (o == null) { toast(node + ": zatím neznám IP uzlu – zkus za chvíli"); return; }
            new Thread(new Runnable() { public void run() { g.send(o); } }, "sens-cfg").start();
        }
        toast(node + ": " + arg + " odesláno (uloží se v uzlu)");
    }

    private void ask(final String node, final String dev, final String via, final String key, String title, double def) {
        final EditText e = new EditText(this);
        e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
        e.setText(def == Math.rint(def) ? String.valueOf((long) def) : String.valueOf(def));
        new AlertDialog.Builder(this).setTitle(title).setView(cz.maros.phonemodule.compat.Look.pad(e))
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                    try { cfg(node, dev, via, key, Double.parseDouble(e.getText().toString().trim().replace(',', '.'))); } catch (Exception x) { toast("Neplatné číslo"); }
                } }).setNegativeButton("Zrušit", null).show();
    }

    private void filter(final String node, final String dev, final String via) {
        new AlertDialog.Builder(this).setTitle("Filtr vzdálenosti lidaru")
                .setItems(new String[] { "Nejbližší platný bod… (rám a vrtule dronu)", "Nejvzdálenější platný bod…" }, new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                    if (w == 0) ask(node, dev, via, "lidar_min", "Nejbližší platný bod [mm] (0–2000)", 120);
                    else ask(node, dev, via, "lidar_max", "Nejvzdálenější platný bod [mm] (500–40000)", 25000);
                } }).show();
    }

    private void speedDialog(final String node, final String dev, final String via, boolean pwm) {
        final String[] it = { "Automaticky (lidar sám, 10 Hz)", "6 Hz (nejhustší body)", "7 Hz", "8 Hz", "9 Hz", "10 Hz", "11 Hz", "12 Hz", "13 Hz (nejrychlejší)" };
        AlertDialog.Builder b = new AlertDialog.Builder(this).setTitle("Otáčky lidaru D800")
                .setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) { cfg(node, dev, via, "lidar_hz", w == 0 ? 0 : 5 + w); } });
        if (!pwm) toast("PWM pin lidaru není zapojený do hubu – volba se uloží, ale lidar pojede dál sám 10 Hz. Zapoj PWM (pin 2 konektoru) na lidar_pwm_pin.");
        b.show();
    }

    private void source(String url, String src) {
        api.getFrom(url, "/api/lidar/source?src=" + src, 2000, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (o == null) { toast("Modul neodpověděl: " + err); return; }
            int pr = o.optInt("prefer", -1);
            toast("SLAM bere lidar: " + (pr < 0 ? "automaticky" : cz.maros.phonemodule.LidarLink.SRC_NAME[Math.min(pr, 1)]));
        } });
    }

    private void openInav() {
        Intent ii = new Intent(this, InavActivity.class);
        ii.putExtra("urls", urls); ii.putExtra("names", names); ii.putExtra("preset", "msp-sensors");
        startActivity(ii);
    }

    private void help() {
        new AlertDialog.Builder(this).setTitle("Lidary a ToF")
                .setMessage("Karty se objeví samy, jakmile zařízení pošle data (stejná Wi-Fi nebo přes modul).\n\n"
                        + "• Lidar STL-27L na dronu: natočení = o kolik je šipka lidaru otočená vůči předku dronu (po směru hodin). Filtr odřízne rám a vrtule. "
                        + "Skeny jdou do MAROS Phone pro SLAM (zdroj vybereš na kartě SLAM v modulu).\n"
                        + "• Strop (VL53L1X): práh ochrany – při řízení z telefonu (panel INAV) se pod ním nedá stoupat.\n"
                        + "• Překážky: sektory lidaru po 45°; pod prahem ochrany telefon nepustí páku směrem k překážce.\n"
                        + "• MTF-01P je zapojený v letovém řadiči (INAV: Ports → MSP, rangefinder_hardware = MSP, opflow_hardware = MSP); tlačítko Nastavit INAV to připraví.\n"
                        + "• LiDAR Bridge: motor LDS a korekce dosahu vpředu.\n"
                        + "• Surová data: poslední otáčka všech lidarů najednou na čtvercové síti, každý svou barvou; v Lidary… zapneš / skryješ lidar a nastavíš jeho montáž (posun, natočení), aby se lidary jednoho robota složily.\n\n"
                        + "Nastavení se ukládá v zařízení (flash) a platí i po restartu.")
                .setPositiveButton("OK", null).show();
    }

    // ------------------------------------------------------------ kresleni

    final class SView extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), t = new Paint(Paint.ANTI_ALIAS_FLAG);
        final List<Object[]> hits = new ArrayList<Object[]>();
        float downX, downY;
        int lastH = -1;

        SView(Context c) { super(c); }

        List<Card> list() {
            List<Card> l = new ArrayList<Card>(cards.values());
            Collections.sort(l, new Comparator<Card>() { public int compare(Card a, Card b) { return a.order != b.order ? a.order - b.order : a.key.compareTo(b.key); } });
            return l;
        }

        float cardH(Card c) {
            float rowsH = 20 * d * c.rows.size();
            float radar = (c.sectors != null || c.scan != null) ? 150 * d : 0;
            return 56 * d + Math.max(rowsH, radar) + (c.warn.length() > 0 ? 24 * d : 0) + (c.btns.isEmpty() ? 12 * d : 52 * d * rowsOfBtns(c));
        }

        int rowsOfBtns(Card c) {
            if (c.btns.isEmpty()) return 0;
            float w = getWidth() - 44 * d, x = 0; int r = 1;
            t.setTextSize(13 * d);
            for (Btn b : c.btns) { float bw = t.measureText(b.label) + 28 * d; if (x + bw > w && x > 0) { r++; x = 0; } x += bw + 8 * d; }
            return r;
        }

        void refresh() {
            float tot = 10 * d; for (Card c : list()) tot += cardH(c) + 10 * d;
            int H = (int) tot + 20;
            if (H != lastH) { lastH = H; requestLayout(); }
            invalidate();
        }

        @Override
        protected void onMeasure(int ws, int hs) {
            int W = MeasureSpec.getSize(ws);
            setMeasuredDimension(W, Math.max(lastH < 0 ? 0 : lastH, MeasureSpec.getSize(hs)));
        }

        void text(Canvas c, String s, float x, float y, float size, int col, boolean bold) {
            t.setTextSize(size * d); t.setColor(col); t.setTypeface(bold ? Typeface.DEFAULT_BOLD : Typeface.DEFAULT);
            c.drawText(s, x, y, t);
        }

        @Override
        protected void onDraw(Canvas c) {
            hits.clear();
            List<Card> l = list();
            if (l.isEmpty()) {
                text(c, "Žádný lidar ani ToF zatím neposlal data", 16 * d, 40 * d, 15, 0xFF90A4AE, true);
                text(c, "Sensor Hub a LiDAR Bridge posílají stav po Wi-Fi, podvozek přes modul.", 16 * d, 64 * d, 12, 0xFF78909C, false);
                text(c, "Potřebný firmware: 24.11.208 a novější.", 16 * d, 84 * d, 12, 0xFF78909C, false);
                return;
            }
            float y = 10 * d, m = 10 * d;
            long now = SystemClock.uptimeMillis();
            for (Card k : l) {
                float hh = cardH(k);
                draw(c, k, new RectF(m, y, getWidth() - m, y + hh), now);
                y += hh + 10 * d;
            }
        }

        void draw(Canvas c, Card k, RectF r, long now) {
            boolean stale = now - k.at > STALE_MS;
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF141C24); c.drawRoundRect(r, 12 * d, 12 * d, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(k.warn.length() > 0 ? 0xFFFF7043 : 0xFF263340); c.drawRoundRect(r, 12 * d, 12 * d, p);
            float x = r.left + 12 * d;
            text(c, k.title, x, r.top + 24 * d, 16, Color.WHITE, true);
            text(c, k.sub, x, r.top + 42 * d, 11, 0xFF78909C, false);
            String st = stale ? "bez dat " + (now - k.at) / 1000 + " s" : k.state;
            int sc = stale ? 0xFFFF8A65 : k.stateColor;
            t.setTextSize(11.5f * d); t.setTypeface(Typeface.DEFAULT_BOLD);
            float sw = t.measureText(st) + 14 * d;
            RectF chip = new RectF(r.right - 12 * d - sw, r.top + 10 * d, r.right - 12 * d, r.top + 28 * d);
            p.setStyle(Paint.Style.FILL); p.setColor(sc); c.drawRoundRect(chip, 6 * d, 6 * d, p);
            text(c, st, chip.left + 7 * d, chip.bottom - 5 * d, 11.5f, Color.BLACK, true);
            boolean radar = k.sectors != null || k.scan != null;
            float rr = 66 * d, cx = r.right - 16 * d - rr, cy = r.top + 56 * d + rr + 4 * d;
            float ty = r.top + 66 * d, labW = Math.min(180 * d, (r.width() - (radar ? 2 * rr + 30 * d : 0)) * 0.45f);
            for (String[] row : k.rows) {
                text(c, row[0], x, ty, 12, 0xFF90A4AE, false);
                text(c, row[1], x + labW, ty, 12.5f, 0xFFE0E0E0, true);
                ty += 20 * d;
            }
            if (radar) drawRadar(c, cx, cy, rr, k);
            float by = r.top + 56 * d + Math.max(20 * d * k.rows.size(), radar ? 150 * d : 0);
            if (k.warn.length() > 0) { text(c, k.warn, x, by + 16 * d, 12.5f, 0xFFFF7043, true); by += 24 * d; }
            float bx = x;
            t.setTextSize(13 * d); t.setTypeface(Typeface.DEFAULT_BOLD);
            by += 6 * d;
            for (Btn b : k.btns) {
                float bw = t.measureText(b.label) + 28 * d;
                if (bx + bw > r.right - 12 * d && bx > x) { bx = x; by += 52 * d; }
                RectF br = new RectF(bx, by, bx + bw, by + 40 * d);
                p.setStyle(Paint.Style.FILL); p.setColor(b.color); c.drawRoundRect(br, 8 * d, 8 * d, p);
                text(c, b.label, bx + 14 * d, br.bottom - 13 * d, 13, Color.WHITE, true);
                hits.add(new Object[] { br, b });
                bx += bw + 8 * d;
            }
        }

        /** Radar: sektory (8 x 45 deg) nebo cely sken (360 binu), vpred nahoru, dosah podle nejvzdalenejsi hodnoty (max 6 m). */
        void drawRadar(Canvas c, float cx, float cy, float R, Card k) {
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF0E151C); c.drawCircle(cx, cy, R, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF2B3B48);
            c.drawCircle(cx, cy, R, p); c.drawCircle(cx, cy, R / 2, p);
            float range = 2000;
            if (k.scan != null) for (int v : k.scan) if (v > range) range = v;
            if (k.sectors != null) for (int v : k.sectors) if (v > range) range = v;
            range = Math.min(range * 1.1f, 6000);
            if (k.ringWarn > 0 && k.ringWarn < range) { p.setColor(0x88FF7043); c.drawCircle(cx, cy, R * k.ringWarn / range, p); }
            if (k.scan != null) {
                p.setStyle(Paint.Style.FILL); p.setColor(0xFF4FC3F7);
                for (int i = 0; i < k.scan.length; i++) {
                    int v = k.scan[i]; if (v <= 0) continue;
                    double a = Math.toRadians(i);
                    float rr = R * Math.min(v, range) / range;
                    c.drawCircle(cx + (float) Math.sin(a) * rr, cy - (float) Math.cos(a) * rr, 1.6f * d, p);
                }
            }
            if (k.sectors != null) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(3 * d);
                for (int s = 0; s < 8; s++) {
                    int v = k.sectors[s]; if (v <= 0) continue;
                    float rr = R * Math.min(v, range) / range;
                    p.setColor(k.ringWarn > 0 && v < k.ringWarn ? 0xFFFF5252 : 0xFF66BB6A);
                    c.drawArc(new RectF(cx - rr, cy - rr, cx + rr, cy + rr), -90 + s * 45 - 20, 40, false, p);
                }
            }
            p.setStyle(Paint.Style.FILL); p.setColor(Color.WHITE);
            android.graphics.Path tri = new android.graphics.Path();
            tri.moveTo(cx, cy - 7 * d); tri.lineTo(cx - 5 * d, cy + 5 * d); tri.lineTo(cx + 5 * d, cy + 5 * d); tri.close();
            c.drawPath(tri, p);
            text(c, String.format(Locale.US, "%.1f m", range / 1000f), cx + R - 30 * d, cy + R - 2 * d, 10, 0xFF78909C, false);
        }

        @Override
        public boolean onTouchEvent(MotionEvent e) {
            if (e.getAction() == MotionEvent.ACTION_DOWN) { downX = e.getX(); downY = e.getY(); return true; }
            if (e.getAction() == MotionEvent.ACTION_UP && Math.abs(e.getX() - downX) < 12 * d && Math.abs(e.getY() - downY) < 12 * d) {
                for (Object[] o : hits) if (((RectF) o[0]).contains(e.getX(), e.getY())) { ((Btn) o[1]).act.run(); return true; }
            }
            return true;
        }
    }
}
