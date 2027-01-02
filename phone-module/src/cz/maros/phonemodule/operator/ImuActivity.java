package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.hardware.GeomagneticField;
import android.location.Location;
import android.location.LocationManager;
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
 * Panel IMU: samostatny umely horizont a kompas pro kazde zarizeni MAROS – podvozek, LiDAR Bridge, Sensor Hub,
 * Sensor Hub rover (a dalsi ESP uzly s IMU), telefony modulu, hlava a telefon operatora.
 * Kompasy se kalibruji vuci severu (HeadingCal): zarizeni miri na sever, srovnani s telefonem, nebo zadany kurz.
 * Zdroje: /api/status modulu (imu, head, chassis), telemetrie ESP uzlu (UDP 4216 primo i /api/gnss/nodes modulu, pole "imu").
 * Extra "urls" a "names": moduly (aktualni prvni).
 */
public class ImuActivity extends Activity {

    static final long STALE_MS = 5000, DROP_MS = 300000;

    /** Jedno zarizeni s IMU. */
    static final class Dev {
        String key, title, sub = "";
        int order;
        String hw = ""; int imuSel = -1;      // sada cidel v hubu a jeji volba (-1 = firmware volbu nema)
        boolean calibratable;
        double roll = Double.NaN, pitch = Double.NaN, raw = Double.NaN;
        long at;
        String hdgNote = "";
        // nulovani akcelerometru a kalibrace kompasu v zarizeni
        int kind;                    // 0 nic, K_NODE ESP uzel (sh::), K_CHASSIS podvozek (chimu::), K_MODULE telefon modulu
        String url = "", node = "", devName = "";   // url = modul, pres ktery jde prikaz ("" = primo Wi-Fi)
        int imuSt = -1, imuF = -1;   // stav z telemetrie: uzel imuSt (bit0 vynulovano, bit1 kalibrace kompasu, bit2 nuluje, bit3 chyba, bit4 kompas ve fuzi), podvozek F_*
        boolean level;               // podvozek / modul: akcelerometr vynulovan
        int hold = -1, hmode;        // podvozek: drzeni smeru z IMU (-1 starsi firmware), stav regulatoru (chassis_heading.h Mode)
        int[] enc;                   // podvozek: enkodery kol [hrany L, hrany P, mm/s L, mm/s P, zaseknuti bity, mm na hranu*100], null = nejsou
        int[] tune;                  // podvozek: kalibrace otaceni [stav, chyba, faze, ulozeno, rozjezd, udrzeni, zesileni*1000, dobeh, zpozdeni ms], null = starsi FW
        double href = -1;
        String sent = ""; long sentAt;
    }
    static final int K_NODE = 1, K_CHASSIS = 2, K_MODULE = 3, K_PHONE = 4;

    private final Map<String, Dev> devs = new LinkedHashMap<String, Dev>();
    private final Handler h = new Handler();
    private RemoteApi api;
    private OperatorSensors att;
    private cz.maros.phonemodule.GnssNodes direct;
    private android.net.wifi.WifiManager.MulticastLock bcast;
    private final Map<String, JSONObject> modNodes = new LinkedHashMap<String, JSONObject>();
    private final Set<String> busy = new HashSet<String>();
    private String[] urls = new String[0], names = new String[0];
    private float d, decl = 4.5f;
    private ImuView view;
    private int tick;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        HeadingCal.init(this);
        api = new RemoteApi(h);
        att = new OperatorSensors(this);
        String[] u = getIntent().getStringArrayExtra("urls"), n = getIntent().getStringArrayExtra("names");
        if (u != null) urls = u;
        if (n != null) names = n;

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = new cz.maros.phonemodule.compat.Bar(this);
        TextView title = new TextView(this);
        title.setText("  IMU – horizonty a kompasy");
        title.setTextColor(Color.WHITE); title.setTextSize(16); title.setTypeface(Typeface.DEFAULT_BOLD);
        bar.addView(title, new LinearLayout.LayoutParams(0, -2, 1));
        Button help = new cz.maros.phonemodule.compat.Btn(this);
        help.setText("Jak kalibrovat"); help.setTextColor(Color.WHITE); help.setTextSize(13); help.setBackgroundColor(0xFF263340);
        help.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { help(); } });
        bar.addView(help, new LinearLayout.LayoutParams((int) (130 * d), (int) (46 * d)));
        Button back = new cz.maros.phonemodule.compat.Btn(this);
        back.setText("Zpět"); back.setTextColor(Color.WHITE); back.setTextSize(13); back.setBackgroundColor(0xFF1565C0);
        back.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { finish(); } });
        LinearLayout.LayoutParams bl = new LinearLayout.LayoutParams((int) (90 * d), (int) (46 * d));
        bl.leftMargin = (int) (4 * d);
        bar.addView(back, bl);
        root.addView(bar);
        ScrollView sv = new ScrollView(this);
        view = new ImuView(this);
        sv.addView(view);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
    }

    @Override
    protected void onResume() {
        super.onResume();
        att.start();
        decl = declination();
        try {
            android.net.wifi.WifiManager wm = (android.net.wifi.WifiManager) getApplicationContext().getSystemService(WIFI_SERVICE);
            bcast = wm.createMulticastLock("maros:imu"); bcast.setReferenceCounted(false); bcast.acquire();
        } catch (Throwable ignored) { }
        direct = new cz.maros.phonemodule.GnssNodes(new cz.maros.phonemodule.GnssNodes.Pos() {
            public double[] module() { return null; }
            public double[] operator() { return null; }
        }, null);
        try { JSONObject off = new JSONObject(); off.put("mode", "off"); direct.settings(off); } catch (Exception ignored) { }   // jen poslech, asistenci dela modul
        direct.start();
        h.post(poll);
    }

    @Override
    protected void onPause() {
        h.removeCallbacks(poll);
        stopTurn();
        att.stop();
        if (direct != null) direct.stop();
        if (bcast != null && bcast.isHeld()) bcast.release();
        super.onPause();
    }

    /** Magneticka deklinace v miste telefonu (telefon ukazuje magneticky sever, uzly uz skutecny). */
    private float declination() {
        try {
            LocationManager lm = (LocationManager) getSystemService(LOCATION_SERVICE);
            Location l = null;
            for (String pr : new String[] { LocationManager.GPS_PROVIDER, LocationManager.NETWORK_PROVIDER }) {
                try { Location q = lm.getLastKnownLocation(pr); if (q != null && (l == null || q.getTime() > l.getTime())) l = q; } catch (Throwable ignored) { }
            }
            double la = l != null ? l.getLatitude() : 49.2, lo = l != null ? l.getLongitude() : 16.6;
            return new GeomagneticField((float) la, (float) lo, 300f, System.currentTimeMillis()).getDeclination();
        } catch (Throwable e) { return 4.5f; }
    }

    // ------------------------------------------------------------ data

    private Dev dev(String key) {
        Dev v = devs.get(key);
        if (v == null) { v = new Dev(); v.key = key; devs.put(key, v); }
        return v;
    }

    private String modName(int i) { return i < names.length && names[i] != null && names[i].length() > 0 ? names[i] : urls[i]; }

    private final Runnable poll = new Runnable() { public void run() {
        long now = SystemClock.uptimeMillis();
        if (att.ok && !Float.isNaN(att.camHdg)) {                         // telefon operatora: osa zadni kamery (drzeni jako displej), kompas + deklinace
            Dev v = dev(OpImuCal.KEY);
            v.title = "Já (telefon operátora)"; v.order = 9; v.calibratable = true; v.kind = K_PHONE;
            v.level = OpImuCal.zeroed(ImuActivity.this);
            v.sub = String.format(Locale.US, "osa zadní kamery · deklinace %+.1f°%s", decl, v.level ? " · náklon vynulován" : "");
            v.roll = att.camRollRaw - OpImuCal.zeroRoll(ImuActivity.this); v.pitch = att.camPitchRaw - OpImuCal.zeroPitch(ImuActivity.this);
            v.raw = HeadingCal.wrap360(att.camHdg + decl); v.at = now;
        }
        for (int i = 0; i < urls.length; i++) {
            final String url = urls[i], name = modName(i);
            if (!busy.contains(url + "s")) {
                busy.add(url + "s");
                api.getFrom(url, "/api/status", 1500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                    busy.remove(url + "s");
                    if (o != null) status(url, name, o);
                } });
            }
            if (tick % 4 == 0 && !busy.contains(url + "n")) {
                busy.add(url + "n");
                api.getFrom(url, "/api/gnss/nodes", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                    busy.remove(url + "n");
                    if (o != null && o.has("rx")) modNodes.put(url, o); else modNodes.remove(url);
                } });
            }
        }
        nodes(now);
        for (java.util.Iterator<Dev> it = devs.values().iterator(); it.hasNext(); ) if (now - it.next().at > DROP_MS) it.remove();
        tick++;
        view.refresh();
        h.postDelayed(this, 400);
    } };

    /** Modul: IMU telefonu modulu, hlava, podvozek. */
    private void status(String url, String name, JSONObject o) {
        long now = SystemClock.uptimeMillis();
        JSONObject im = o.optJSONObject("imu");
        if (im != null && im.has("roll")) {
            Dev v = dev("module:" + url);
            v.title = name; v.sub = "telefon modulu · " + url.replace("http://", ""); v.order = 6; v.calibratable = true;
            v.kind = K_MODULE; v.url = url; v.level = im.optBoolean("zeroed", false);
            v.roll = im.optDouble("roll", Double.NaN); v.pitch = im.optDouble("pitch", Double.NaN); v.raw = im.optDouble("heading", Double.NaN); v.at = now;
        }
        JSONObject hd = o.optJSONObject("head");
        if (hd != null && hd.has("roll") && hd.optLong("ageMs", 0) < 3000) {
            Dev v = dev("head:" + url);
            v.title = "Hlava Pan-Tilt"; v.sub = "přes " + name + " · natočení ze serv"; v.order = 7; v.calibratable = false;
            v.roll = hd.optDouble("roll", Double.NaN); v.pitch = hd.optDouble("pitch", Double.NaN); v.raw = hd.optDouble("yaw", Double.NaN); v.at = now;
            v.hdgNote = "natočení hlavy (není kompas)";
        }
        JSONObject ch = o.optJSONObject("chassis");
        if (ch != null && ch.optBoolean("imu") && ch.optLong("ageMs", 9999) < 3000) {
            String key = HeadingCal.chassisKey(ch);
            Dev v = dev(key);
            String cn = ch.optString("name", "");
            v.title = "Podvozek" + (cn.length() > 0 ? " " + cn : ""); v.sub = "přes " + name; v.order = 0; v.calibratable = true;
            v.kind = K_CHASSIS; v.url = url; v.imuF = ch.optInt("imuF", -1); v.level = ch.optBoolean("level", false);
            org.json.JSONArray ea = ch.optJSONArray("enc");
            if (ea != null && ea.length() >= 6) { v.enc = new int[6]; for (int i = 0; i < 6; i++) v.enc[i] = ea.optInt(i); } else v.enc = null;
            org.json.JSONArray ta = ch.optJSONArray("tune");
            if (ta != null && ta.length() >= 9) { v.tune = new int[9]; for (int i = 0; i < 9; i++) v.tune[i] = ta.optInt(i); } else v.tune = null;
            v.hold = ch.has("hold") ? (ch.optBoolean("hold") ? 1 : 0) : -1; v.hmode = ch.optInt("hmode", 0); v.href = ch.optDouble("href", -1);
            v.roll = ch.optDouble("roll", Double.NaN); v.pitch = ch.optDouble("pitch", Double.NaN); v.raw = ch.optDouble("hdg", Double.NaN); v.at = now;
        }
    }

    /** ESP uzly s IMU (LiDAR Bridge, Sensor Hub, rover, dron): primo z UDP 4216 i z modulu. */
    private void nodes(long now) {
        Map<String, JSONObject> best = new LinkedHashMap<String, JSONObject>();
        Map<String, Long> age = new LinkedHashMap<String, Long>();
        Map<String, String> via = new LinkedHashMap<String, String>();
        Map<String, JSONObject> ent = new LinkedHashMap<String, JSONObject>();
        List<JSONArray> arrs = new ArrayList<JSONArray>();
        List<String> from = new ArrayList<String>();
        for (Map.Entry<String, JSONObject> m : modNodes.entrySet()) { arrs.add(m.getValue().optJSONArray("rx")); from.add(m.getKey()); }
        if (direct != null) { arrs.add(direct.json(direct.now()).optJSONArray("rx")); from.add(""); }
        for (int k = 0; k < arrs.size(); k++) {
            JSONArray a = arrs.get(k);
            for (int i = 0; a != null && i < a.length(); i++) {
                JSONObject e = a.optJSONObject(i);
                JSONObject t = e == null ? null : e.optJSONObject("tlm");
                if (t == null) continue;
                JSONArray im = t.optJSONArray("imu");
                if ((im == null || im.length() < 3) && !t.has("imuHw")) continue;      // hub bez nalezene IMU ukazat taky (jde v nem vybrat cidlo)
                String node = e.optString("node", t.optString("node", ""));
                if (node.length() == 0) continue;
                long ag = e.optLong("age", 99999);
                Long old = age.get(node);
                if (old == null || ag < old) { best.put(node, t); age.put(node, ag); via.put(node, from.get(k)); ent.put(node, e); }
            }
        }
        for (Map.Entry<String, JSONObject> m : best.entrySet()) {
            String node = m.getKey();
            long ag = age.get(node);
            JSONArray im = m.getValue().optJSONArray("imu");
            Dev v = dev(HeadingCal.nodeKey(node));
            String n = node.toLowerCase(Locale.ROOT);
            if (n.contains("lidar")) { v.title = "LiDAR Bridge"; v.order = 1; }
            else if (n.contains("rover")) { v.title = "Sensor Hub rover"; v.order = 3; }
            else if (n.contains("dron") && (n.contains("sensor") || n.contains("hub"))) { v.title = "Sensor Hub Drone"; v.order = 4; }
            else if (n.contains("sensor") || n.contains("hub")) { v.title = "Sensor Hub"; v.order = 2; }
            else if (n.contains("dron")) { v.title = "Dron"; v.order = 4; }
            else { v.title = node; v.order = 5; }
            v.sub = "uzel " + node + (via.get(node).length() > 0 ? " · přes modul" : " · přímo Wi-Fi");
            v.calibratable = true;
            v.kind = K_NODE; v.node = node; v.devName = ent.get(node).optString("dev", ""); v.url = via.get(node);
            v.imuSt = m.getValue().optInt("imuSt", -1);
            v.hw = m.getValue().optString("imuHw", ""); v.imuSel = m.getValue().optInt("imuSel", -1);
            if (v.hw.length() > 0) v.sub = (v.hw.startsWith("nenalezena") ? "IMU " : "") + v.hw + (via.get(node).length() > 0 ? " · přes modul" : "");
            long at = now - ag;
            if (at > v.at || v.at == 0) {
                if (im == null || im.length() < 3) { v.roll = v.pitch = v.raw = Double.NaN; v.at = at; continue; }
                v.roll = im.optDouble(0, Double.NaN); v.pitch = im.optDouble(1, Double.NaN); v.raw = im.optDouble(2, Double.NaN); v.at = at;
            }
        }
    }

    // ------------------------------------------------------------ kalibrace

    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }

    private void help() {
        new AlertDialog.Builder(this).setTitle("Kalibrace kompasů vůči severu")
                .setMessage("Každé zařízení má vlastní kompas a ten bývá otočený o pár stupňů (montáž, magnetické pole motorů a kabelů). "
                        + "Korekce se uloží v tomto telefonu a použije se v panelu IMU, na mapě (podvozek, rovery) a v simulaci.\n\n"
                        + "1) Nejdřív udělej kalibraci magnetometru v zařízení (otáčení dokola z kokpitu), pokud ji ještě nemá.\n"
                        + "2) Zařízení postav tak, jak bude jezdit (motory zapnuté, baterie na místě), daleko od železa.\n"
                        + "3) Klepni na „Kalibrovat sever“ u zařízení a vyber způsob:\n"
                        + "   • zařízení míří přesně na sever (podle mapy, RTK trasy nebo buzoly),\n"
                        + "   • srovnat s telefonem: polož telefon na zařízení, horní hrana displeje míří dopředu,\n"
                        + "   • zadat skutečný kurz, když ho znáš (např. směr zdi nebo ulice z mapy).\n\n"
                        + "Telefon operátora ukazuje skutečný sever (magnetický + deklinace v tomto místě). Hlava Pan-Tilt kompas nemá – natočení je ze serv.")
                .setPositiveButton("OK", null).show();
    }

    private void calibrate(final Dev v) {
        final String key = v.key;
        List<String> it = new ArrayList<String>();
        it.add("Zařízení teď míří přesně na sever");
        it.add("Srovnat s tímto telefonem (telefon leží na zařízení, horní hrana dopředu)");
        it.add("Zadat skutečný kurz zařízení…");
        if (HeadingCal.has(key)) it.add("Zrušit kalibraci");
        new AlertDialog.Builder(this).setTitle("Kalibrovat sever – " + v.title)
                .setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dlg, int w) {
                    double raw = v.raw;
                    if (w == 3) { HeadingCal.clear(key); toast(v.title + ": kalibrace zrušena"); view.refresh(); return; }
                    if (Double.isNaN(raw) || SystemClock.uptimeMillis() - v.at > STALE_MS) { toast(v.title + ": zařízení teď neposílá kurz"); return; }
                    if (w == 0) save(v, HeadingCal.offsetFor(raw, 0), "na sever");
                    else if (w == 1) {
                        if (!att.ok || Float.isNaN(att.heading)) { toast("Kompas telefonu zatím nemá data"); return; }
                        save(v, HeadingCal.offsetFor(raw, HeadingCal.wrap360(att.heading + decl)), "podle telefonu");
                    } else enterHeading(v);
                } }).setNegativeButton("Zavřít", null).show();
    }

    // ------------------------------------------------------------ nulovani akcelerometru a kalibrace kompasu

    private void imuMenu(final Dev v) {
        final List<String> it = new ArrayList<String>();
        final List<Integer> op = new ArrayList<Integer>();
        if (v.kind == K_NODE) {
            if (v.imuSt < 0) { toast(v.title + ": firmware uzlu je starší – nahraj 24.11.206, pak půjde nulovat a kalibrovat z telefonu"); }
            it.add("Nulovat akcelerometr (vodorovně, 3 s v klidu)"); op.add(1);
            if (v.imuSt >= 0 && (v.imuSt & 2) != 0) { it.add("Ukončit kalibraci kompasu a uložit"); op.add(3); }
            else { it.add("Spustit kalibraci kompasu (otočit robotem dokola, dokončí se sama)"); op.add(2); }
            if (v.imuSt < 0) { it.add("Ukončit kalibraci kompasu a uložit"); op.add(3); }
            if (v.imuSel >= 0) { it.add("Vybrat čidlo: " + SEL[Math.min(2, v.imuSel)]); op.add(400); }
        } else if (v.kind == K_CHASSIS) {
            boolean busy = v.imuF >= 0 && (v.imuF & 0x80) != 0;
            it.add("Nulovat akcelerometr (podvozek na rovině)"); op.add(11);
            if (v.level) { it.add("Zrušit nulování akcelerometru"); op.add(12); }
            it.add("Nula gyra (podvozek 2 s v klidu)"); op.add(5);
            if (busy) { it.add("Dokončit kalibraci kompasu"); op.add(6); it.add("Přerušit kalibraci kompasu"); op.add(2); }
            else { it.add("Spustit kalibraci kompasu (otáčet dokola na místě)"); op.add(1); }
            if (v.imuF >= 0 && (v.imuF & 0x40) != 0) { it.add("Smazat kalibraci kompasu (zpět na YAML)"); op.add(3); }
            it.add(v.hold == 1 ? "Držení směru jízdy z IMU: vypnout" : "Držení směru jízdy z IMU: zapnout"); op.add(v.hold == 1 ? 202 : 201);
            it.add("Natočit podvozek na kurz…"); op.add(203);
            if (v.tune != null && v.tune[0] == 1) { it.add("Přerušit kalibraci otáčení"); op.add(205); }
            else { it.add("Kalibrace otáčení podvozku (PID)…"); op.add(204); }
            if (v.tune != null && v.tune[3] == 1) { it.add("Smazat kalibraci otáčení (zpět na YAML)"); op.add(206); }
        } else if (v.kind == K_MODULE) {
            it.add("Nulovat náklon telefonu modulu (modul na rovině)"); op.add(101);
            if (v.level) { it.add("Zrušit nulování náklonu"); op.add(102); }
            it.add("Kalibrace kompasu telefonu modulu – jak na to"); op.add(103);
        } else if (v.kind == K_PHONE) {
            it.add("Nulovat náklon a klopení v této poloze (telefon drž tak, jak bude snímat)"); op.add(301);
            if (v.level) { it.add("Zrušit nulování náklonu"); op.add(302); }
            it.add("Kalibrace kompasu telefonu – jak na to"); op.add(103);
        } else return;
        new AlertDialog.Builder(this).setTitle("Akcelerometr a kompas – " + v.title)
                .setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dlg, int w) {
                    imuCmd(v, op.get(w), it.get(w));
                } }).setNegativeButton("Zavřít", null).show();
    }

    private static final String[] SEL = { "automaticky", "GY-80", "GY-521 + GY-273 + BMP390" };

    /** Ktera sada cidel v hubu plati (hub_imu.h). */
    private void pickImu(final Dev v) {
        new AlertDialog.Builder(this).setTitle("Čidlo – " + v.title)
                .setSingleChoiceItems(new String[] { "Automaticky (hub pozná sám)", SEL[1], SEL[2] }, Math.min(2, v.imuSel), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dlg, int w) {
                    dlg.dismiss();
                    if (v.url.length() > 0) {
                        Map<String, String> q = new HashMap<String, String>();
                        q.put("node", v.node); q.put("dev", v.devName); q.put("op", "cfg"); q.put("arg", "imu_sel=" + w);
                        api.postTo(v.url, "/api/gnss/cmd", q);
                    } else {
                        final cz.maros.phonemodule.GnssNodes g = direct;
                        final cz.maros.phonemodule.GnssNodes.Out o = g == null ? null : g.command(v.node, v.devName, "cfg", "imu_sel=" + w, g.now(), System.currentTimeMillis());
                        if (o == null) { toast(v.title + ": zkus to za chvíli znovu"); return; }
                        new Thread(new Runnable() { public void run() { g.send(o); } }, "imu-sel").start();
                    }
                    toast(v.title + ": " + SEL[w] + ". Každé čidlo má vlastní kalibraci.");
                } }).setNegativeButton("Zavřít", null).show();
    }

    private void imuCmd(final Dev v, int c, String label) {
        if (c == 400) { pickImu(v); return; }
        if (v.kind == K_PHONE && c != 103) {
            if (c == 301) { OpImuCal.setZero(this, att.camRollRaw, att.camPitchRaw); toast("Telefon operátora: tato poloha je teď vodorovná (Vize i panel IMU)"); }
            else { OpImuCal.clearZero(this); toast("Telefon operátora: nulování náklonu zrušeno"); }
            view.refresh(); return;
        }
        if (SystemClock.uptimeMillis() - v.at > STALE_MS && c != 103) { toast(v.title + ": zařízení teď neposílá data"); return; }
        String tip;
        if (v.kind == K_NODE) {
            if (v.url.length() > 0) {
                Map<String, String> q = new HashMap<String, String>();
                q.put("node", v.node); q.put("dev", v.devName); q.put("op", "imu"); q.put("arg", String.valueOf(c));
                api.postTo(v.url, "/api/gnss/cmd", q);
            } else {
                final cz.maros.phonemodule.GnssNodes g = direct;
                final cz.maros.phonemodule.GnssNodes.Out o = g == null ? null : g.command(v.node, v.devName, "imu", String.valueOf(c), g.now(), System.currentTimeMillis());
                if (o == null) { toast(v.title + ": uzel zatím neznám jeho IP – zkus za chvíli"); return; }
                new Thread(new Runnable() { public void run() { g.send(o); } }, "imu-cmd").start();
            }
            tip = c == 1 ? "Nech zařízení 3 s v klidu ve vodorovné poloze."
                    : c == 2 ? "Otoč robotem pomalu na místě asi 1,5× dokola (stačí po zemi, na podvozku). Kalibrace se dokončí a uloží sama, sama pozná i obrácenou montáž kompasu. Samostatný hub můžeš točit i do osmičky."
                    : "Kalibrace se uloží, jen když bylo otáčení dost (rozsah pole ≥ 20 µT ve všech osách).";
        } else if (v.kind == K_CHASSIS && c >= 201) {
            if (v.hold < 0) toast(v.title + ": firmware podvozku je starší – nahraj 24.11.207");
            if (c == 203) { turnTo(v); return; }
            if (c >= 204) { tune(v, c); return; }
            Map<String, String> q = new HashMap<String, String>();
            q.put("on", c == 201 ? "1" : "0");
            api.postTo(v.url, "/api/drive/hold", q);
            tip = c == 201 ? "Při jízdě rovně podvozek drží kurz podle gyra a kompasu." : "";
        } else if (v.kind == K_CHASSIS) {
            Map<String, String> q = new HashMap<String, String>();
            q.put("op", String.valueOf(c));
            api.postTo(v.url, "/api/chassis/imu", q);
            tip = c == 11 ? "Podvozek musí stát na rovině (náklon do 25°)."
                    : c == 5 ? "Podvozek 2 s nehýbat."
                    : c == 1 ? "Otáčej robotem pomalu dokola na místě (joystick), aspoň jedna celá otáčka; skončí sám, nebo „Dokončit“."
                    : "";
        } else {
            if (c == 103) {
                new AlertDialog.Builder(this).setTitle("Kompas telefonu modulu")
                        .setMessage("Magnetometr telefonu kalibruje Android sám. Vezmi telefon modulu do ruky a několikrát s ním opiš osmičku ve vzduchu (otáčej ve všech osách), "
                                + "daleko od železa a motorů. Pak ho vrať do držáku a nastav sever tlačítkem „Kalibrovat sever“.")
                        .setPositiveButton("OK", null).show();
                return;
            }
            Map<String, String> q = new HashMap<String, String>();
            if (c == 102) q.put("clear", "1");
            api.postTo(v.url, "/api/imu/zero", q);
            tip = c == 101 ? "Modul musí ležet na rovině." : "";
        }
        v.sent = label; v.sentAt = SystemClock.uptimeMillis();
        toast(v.title + ": " + label + (tip.length() > 0 ? "\n" + tip : ""));
        view.refresh();
    }

    // natoceni podvozku na kurz: povel se opakuje 3x za s (podvozek ho drzi 600 ms), nejvys 15 s nebo do natoceni
    private Runnable turnTask;

    private void turnTo(final Dev v) {
        if (v.imuF >= 0 && (v.imuF & 0x08) == 0) {                   // F_HDG: kurz neni absolutni (kompas bez dat / nekalibrovany / vynulovany kurz)
            toast(v.title + ": kurz není z kompasu (jen gyro) – natočení na zadaný kurz podvozek odmítne. Zkalibruj kompas nebo zruš nulování kurzu.");
            return;
        }
        final EditText e = new EditText(this);
        e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL);
        e.setHint("0 = sever, 90 = východ, 180 = jih, 270 = západ");
        new AlertDialog.Builder(this).setTitle("Natočit " + v.title + " na kurz").setView(cz.maros.phonemodule.compat.Look.pad(e))
                .setMessage("Podvozek se otočí na místě podle IMU a kompasu (kurz bez korekce severu z tohoto telefonu). Kolem robota musí být volno.")
                .setPositiveButton("Natočit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dlg, int w) {
                    final double t;
                    try { t = HeadingCal.wrap360(Double.parseDouble(e.getText().toString().trim().replace(',', '.'))); } catch (Exception x) { toast("Neplatný kurz"); return; }
                    // kurz v panelu je s korekci severu z telefonu; podvozek chce svuj surovy kurz
                    final double raw = HeadingCal.wrap360(t - HeadingCal.offset(v.key));
                    stopTurn();
                    final long t0 = SystemClock.uptimeMillis();
                    turnTask = new Runnable() { public void run() {
                        long age = SystemClock.uptimeMillis() - t0;
                        if (age > 15000 || (age > 1500 && v.hmode == 5)) { toast(v.hmode == 5 ? v.title + ": natočeno" : v.title + ": natáčení ukončeno (15 s)"); turnTask = null; return; }
                        Map<String, String> q = new HashMap<String, String>();
                        q.put("h", String.format(Locale.US, "%.1f", raw)); q.put("p", "0");
                        api.postTo(v.url, "/api/drive/hdg", q);
                        h.postDelayed(this, 300);
                    } };
                    h.post(turnTask);
                    v.sent = String.format(Locale.US, "natočit na %.0f°", t); v.sentAt = SystemClock.uptimeMillis();
                } }).setNegativeButton("Zrušit", null).show();
    }

    /** Kalibrace otaceni podvozku (chassis_heading.h Tuner): 204 start (s potvrzenim), 205 prerusit, 206 smazat. */
    private void tune(final Dev v, final int c) {
        if (v.tune == null) { toast(v.title + ": firmware podvozku je starší – nahraj 24.11.213-TURNPID"); return; }
        if (c == 204) {
            new AlertDialog.Builder(this).setTitle("Kalibrace otáčení – " + v.title)
                    .setMessage("Podvozek se sám otočí asi 2× na místě (doprava, pak doleva), postupně přidá výkon, změří, kdy se rozjede, "
                            + "jak rychle se točí a jak dlouho dobíhá. Z toho nastaví regulátor otáčení a držení směru (PID) a uloží ho.\n\n"
                            + "• kolem robota aspoň 1 m volno, rovná podlaha, ne koberec s jiným třením než kde budeš jezdit\n"
                            + "• trvá asi 15 s\n• přerušíš ji pohybem joysticku, STOPem nebo tady v menu\n\nKalibruj pod dohledem.")
                    .setPositiveButton("Spustit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d, int w) { sendTune(v, 1, "kalibrace otáčení"); } })
                    .setNegativeButton("Zrušit", null).show();
        } else sendTune(v, c == 205 ? 0 : 2, c == 205 ? "přerušit kalibraci otáčení" : "smazat kalibraci otáčení");
    }

    private void sendTune(Dev v, int op, String label) {
        stopTurn();
        Map<String, String> q = new HashMap<String, String>();
        q.put("op", String.valueOf(op));
        api.postTo(v.url, "/api/chassis/tune", q);
        v.sent = label; v.sentAt = SystemClock.uptimeMillis();
    }

    static String tuneState(int[] t) {
        if (t == null) return "";
        if (t[0] == 1) return " · KALIBRACE OTÁČENÍ: " + new String[] { "rozjezd", "měřím rychlost", "měřím rychlost", "dobíhání", "pauza" }[Math.max(0, Math.min(4, t[2]))] + " – nech volno";
        String r = t[3] == 1 ? String.format(Locale.US, " · otáčení kalibrováno (rozjezd %d ‰, dobíhá %d °/s², zpoždění %d ms)", t[4], t[7], t[8]) : " · otáčení nekalibrováno";
        if (t[0] == 3) r += " · kalibrace selhala: " + (t[1] == 1 ? "nerozjel se ani na 95 % výkonu (zablokovaný? baterie?)" : t[1] == 2 ? "vypadlo IMU" : t[1] == 3 ? "přerušeno" : "nesmyslná data (smeká? překážka?)");
        return r;
    }

    private void stopTurn() { if (turnTask != null) { h.removeCallbacks(turnTask); turnTask = null; } }

    /** Stav nulovani a kalibrace pro kartu; null = nic. */
    static String imuState(Dev v, long now) {
        StringBuilder b = new StringBuilder();
        if (v.kind == K_PHONE) return v.level ? "náklon vynulován v držení telefonu" : "náklon k ose kamery (telefon na šířku = vodorovně); lze vynulovat";
        if (v.kind == K_NODE) {
            if (v.imuSt < 0) b.append("nulování a kalibrace z telefonu: starší firmware");
            else {
                int s = v.imuSt;
                b.append((s & 4) != 0 ? "akcelerometr se nuluje…" : (s & 8) != 0 ? "nulování selhalo (pohyb?)" : (s & 1) != 0 ? "akcelerometr vynulován" : "akcelerometr nenulován");
                b.append((s & 2) != 0 ? " · KOMPAS SE KALIBRUJE – otoč robotem 1,5× dokola" : (s & 16) != 0 ? " · kompas ve fúzi" : "");
            }
        } else if (v.kind == K_CHASSIS) {
            b.append(v.level ? "akcelerometr vynulován" : "akcelerometr nenulován");
            if (v.imuF >= 0) {
                if ((v.imuF & 0x80) != 0) b.append(" · KOMPAS SE KALIBRUJE – otáčej dokola");
                else b.append((v.imuF & 0x40) != 0 ? " · kompas kalibrován" : " · kompas bez kalibrace");
                if ((v.imuF & 0x10) == 0) b.append(" · gyro se nuluje");
            }
            if (v.hold >= 0) {
                if (v.hmode == 3) b.append(String.format(Locale.US, " · OTÁČÍ SE na %03.0f°", v.href));
                else if (v.hmode == 4) b.append(String.format(Locale.US, " · jede na kurz %03.0f°", v.href));
                else if (v.hmode == 2) b.append(String.format(Locale.US, " · drží směr %03.0f°", v.href));
                else b.append(v.hold == 1 ? " · držení směru zap." : " · držení směru vyp.");
            }
            b.append(tuneState(v.tune));
            if (v.enc != null) {
                final double mpe = v.enc[5] / 100.0;
                b.append(String.format(Locale.US, "\nKola: L %d mm/s · P %d mm/s · ujeto L %.2f m, P %.2f m (hrany %d / %d)", v.enc[2], v.enc[3], v.enc[0] * mpe / 1000.0, v.enc[1] * mpe / 1000.0, v.enc[0], v.enc[1]));
                if (v.enc[4] != 0) b.append((v.enc[4] & 1) != 0 ? " · LEVÉ KOLO STOJÍ" : "").append((v.enc[4] & 2) != 0 ? " · PRAVÉ KOLO STOJÍ" : "").append(" (motor má výkon, enkodér nic)");
            }
        } else if (v.kind == K_MODULE) b.append(v.level ? "náklon vynulován" : "náklon nenulován");
        else return null;
        if (v.sent.length() > 0 && now - v.sentAt < 6000) b.append(" · odesláno: ").append(v.sent);
        return b.toString();
    }

    private void enterHeading(final Dev v) {
        final EditText e = new EditText(this);
        e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL);
        e.setHint("0 = sever, 90 = východ, 180 = jih, 270 = západ");
        new AlertDialog.Builder(this).setTitle("Skutečný kurz – " + v.title).setView(cz.maros.phonemodule.compat.Look.pad(e))
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dlg, int w) {
                    double t;
                    try { t = Double.parseDouble(e.getText().toString().trim().replace(',', '.')); } catch (Exception x) { toast("Neplatný kurz"); return; }
                    if (Double.isNaN(v.raw)) { toast(v.title + ": zařízení teď neposílá kurz"); return; }
                    save(v, HeadingCal.offsetFor(v.raw, HeadingCal.wrap360(t)), String.format(Locale.US, "zadáno %.0f°", HeadingCal.wrap360(t)));
                } }).setNegativeButton("Zrušit", null).show();
    }

    private void save(Dev v, double off, String how) {
        HeadingCal.set(v.key, off, how);
        toast(String.format(Locale.US, "%s: korekce kompasu %+.1f°", v.title, HeadingCal.offset(v.key)));
        view.refresh();
    }

    static String cardinal(double hdg) {
        String[] n = { "S", "SV", "V", "JV", "J", "JZ", "Z", "SZ" };
        return n[(int) Math.round(HeadingCal.wrap360(hdg) / 45.0) % 8];
    }

    // ------------------------------------------------------------ kresleni

    final class ImuView extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), t = new Paint(Paint.ANTI_ALIAS_FLAG);
        final List<Object[]> hits = new ArrayList<Object[]>();       // {RectF, Dev}
        int lastN = -1, cols = 1;
        float cardH, downX, downY;

        ImuView(Context c) { super(c); }

        List<Dev> list() {
            List<Dev> l = new ArrayList<Dev>(devs.values());
            Collections.sort(l, new Comparator<Dev>() { public int compare(Dev a, Dev b) { return a.order != b.order ? a.order - b.order : a.title.compareTo(b.title); } });
            return l;
        }

        void refresh() {
            if (devs.size() != lastN) { lastN = devs.size(); requestLayout(); }
            invalidate();
        }

        @Override
        protected void onMeasure(int ws, int hs) {
            int W = MeasureSpec.getSize(ws);
            cols = W > 700 * d ? 2 : 1;
            cardH = 336 * d;
            int n = Math.max(1, devs.size());
            int H = (int) (10 * d + ((n + cols - 1) / cols) * (cardH + 10 * d) + 10 * d);
            setMeasuredDimension(W, Math.max(H, MeasureSpec.getSize(hs)));
        }

        void text(Canvas c, String s, float x, float y, float size, int col, boolean bold) {
            t.setTextSize(size * d); t.setColor(col); t.setTypeface(bold ? Typeface.DEFAULT_BOLD : Typeface.DEFAULT);
            c.drawText(s, x, y, t);
        }

        void ctext(Canvas c, String s, float x, float y, float size, int col, boolean bold) {
            t.setTextSize(size * d); t.setTypeface(bold ? Typeface.DEFAULT_BOLD : Typeface.DEFAULT);
            text(c, s, x - t.measureText(s) / 2, y, size, col, bold);
        }

        @Override
        protected void onDraw(Canvas c) {
            hits.clear();
            int W = getWidth();
            List<Dev> l = list();
            if (l.isEmpty()) {
                text(c, "Žádné zařízení zatím neposílá IMU", 16 * d, 40 * d, 15, 0xFF90A4AE, true);
                text(c, "Podvozek a hlava přes modul (/api/status), LiDAR Bridge a Sensor Huby přímo po Wi-Fi (UDP 4216).", 16 * d, 64 * d, 12, 0xFF78909C, false);
                return;
            }
            float m = 10 * d, cw = (W - m * (cols + 1)) / cols;
            long now = SystemClock.uptimeMillis();
            for (int i = 0; i < l.size(); i++) {
                float x = m + (i % cols) * (cw + m), y = m + (i / cols) * (cardH + m);
                card(c, l.get(i), new RectF(x, y, x + cw, y + cardH), now);
            }
        }

        void card(Canvas c, Dev v, RectF r, long now) {
            boolean stale = now - v.at > STALE_MS;
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF141C24); c.drawRoundRect(r, 12 * d, 12 * d, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF263340); c.drawRoundRect(r, 12 * d, 12 * d, p);
            float x = r.left + 12 * d;
            text(c, v.title, x, r.top + 24 * d, 16, Color.WHITE, true);
            text(c, v.sub, x, r.top + 42 * d, 11, 0xFF78909C, false);
            String st = stale ? "bez dat " + (now - v.at) / 1000 + " s" : "živě";
            t.setTextSize(11.5f * d); t.setTypeface(Typeface.DEFAULT_BOLD);
            float sw = t.measureText(st) + 14 * d;
            RectF chip = new RectF(r.right - 12 * d - sw, r.top + 10 * d, r.right - 12 * d, r.top + 28 * d);
            p.setStyle(Paint.Style.FILL); p.setColor(stale ? 0xFFFF8A65 : 0xFF66BB6A); c.drawRoundRect(chip, 6 * d, 6 * d, p);
            text(c, st, chip.left + 7 * d, chip.bottom - 5 * d, 11.5f, Color.BLACK, true);

            boolean cal = v.calibratable && HeadingCal.has(v.key);
            double hdg = v.calibratable ? HeadingCal.apply(v.key, v.raw) : v.raw;
            float gap = 14 * d, size = Math.min((r.width() - 24 * d - gap) / 2, r.height() - 186 * d);
            float cy = r.top + 54 * d + size / 2, R = size / 2;
            float hx = r.left + 12 * d + R, kx = hx + size + gap;
            int saved = c.save();
            horizon(c, hx, cy, R, v.roll, v.pitch);
            compass(c, kx, cy, R, hdg, v.calibratable && !cal, v.hdgNote.length() > 0);
            c.restoreToCount(saved);
            if (stale) { p.setStyle(Paint.Style.FILL); p.setColor(0x990B1015); c.drawRect(r.left + 2, cy - R - 2, r.right - 2, cy + R + 2, p); }

            float ty = cy + R + 22 * d;
            boolean att2 = !Double.isNaN(v.roll) && !Double.isNaN(v.pitch);
            text(c, att2 ? String.format(Locale.US, "náklon %+.1f°   klopení %+.1f°", v.roll, v.pitch) : "náklon a klopení: –", x, ty, 13, 0xFFCFD8DC, false);
            ty += 20 * d;
            String hl;
            int hc = 0xFFCFD8DC;
            if (Double.isNaN(hdg)) hl = "kurz: –";
            else if (v.hdgNote.length() > 0) hl = String.format(Locale.US, "%s %03.0f°", v.hdgNote, hdg);
            else if (!v.calibratable) hl = String.format(Locale.US, "kurz %03.0f° %s", hdg, cardinal(hdg));
            else hl = String.format(Locale.US, "kurz %03.0f° %s · surový %03.0f° · korekce %+.1f°", hdg, cardinal(hdg), HeadingCal.wrap360(v.raw), HeadingCal.offset(v.key));
            text(c, hl, x, ty, 13, hc, true);
            ty += 18 * d;
            if (v.calibratable) {
                if (cal) text(c, "kalibrováno vůči severu: " + HeadingCal.how(v.key), x, ty, 11.5f, 0xFFA5D6A7, false);
                else text(c, "nekalibrováno vůči severu", x, ty, 11.5f, 0xFFFFB74D, true);
                String bt = "Kalibrovat sever";
                t.setTextSize(13 * d); t.setTypeface(Typeface.DEFAULT_BOLD);
                float bw = t.measureText(bt) + 28 * d;
                RectF b = new RectF(r.right - 12 * d - bw, r.bottom - 46 * d, r.right - 12 * d, r.bottom - 12 * d);
                p.setStyle(Paint.Style.FILL); p.setColor(cal ? 0xFF263340 : 0xFF1565C0); c.drawRoundRect(b, 8 * d, 8 * d, p);
                text(c, bt, b.left + 14 * d, b.bottom - 11 * d, 13, Color.WHITE, true);
                hits.add(new Object[] { b, v, 0 });
            }
            String is = imuState(v, now);
            if (is != null) {
                ty += 18 * d;
                boolean run = is.contains("KALIBRUJE") || is.contains("nuluje") || is.contains("OTÁČÍ");
                t.setTextSize(11.5f * d);
                String sh = is;
                while (sh.length() > 8 && t.measureText(sh) > r.width() - 24 * d) sh = sh.substring(0, sh.length() - 2);
                text(c, sh.equals(is) ? is : sh + "…", x, ty, 11.5f, run ? 0xFFFFD54F : 0xFF90CAF9, run);
                String bt = "Akcel. / kompas";
                t.setTextSize(13 * d); t.setTypeface(Typeface.DEFAULT_BOLD);
                float bw = t.measureText(bt) + 28 * d;
                RectF b = new RectF(r.left + 12 * d, r.bottom - 46 * d, r.left + 12 * d + bw, r.bottom - 12 * d);
                p.setStyle(Paint.Style.FILL); p.setColor(run ? 0xFFF9A825 : 0xFF37474F); c.drawRoundRect(b, 8 * d, 8 * d, p);
                text(c, bt, b.left + 14 * d, b.bottom - 11 * d, 13, run ? Color.BLACK : Color.WHITE, true);
                hits.add(new Object[] { b, v, 1 });
            }
        }

        /** Umely horizont: modra obloha / hneda zeme, stupnice klopeni a naklonu. */
        void horizon(Canvas c, float cx, float cy, float R, double roll, double pitch) {
            boolean ok = !Double.isNaN(roll) && !Double.isNaN(pitch);
            c.save();
            Path clip = new Path(); clip.addCircle(cx, cy, R, Path.Direction.CW); c.clipPath(clip);
            float pp = R / 40f;
            if (ok) {
                c.save();
                c.rotate((float) -roll, cx, cy);
                float hy = cy + (float) (pitch * pp);
                p.setStyle(Paint.Style.FILL);
                p.setColor(0xFF2F78C4); c.drawRect(cx - 2 * R, cy - 3 * R, cx + 2 * R, hy, p);
                p.setColor(0xFF7A5230); c.drawRect(cx - 2 * R, hy, cx + 2 * R, cy + 3 * R, p);
                p.setStyle(Paint.Style.STROKE); p.setColor(Color.WHITE); p.setStrokeWidth(1.5f * d);
                c.drawLine(cx - 2 * R, hy, cx + 2 * R, hy, p);
                p.setStrokeWidth(1 * d);
                for (int a = -30; a <= 30; a += 10) {
                    if (a == 0) continue;
                    float ly = hy - a * pp, lw = (a % 20 == 0 ? 0.35f : 0.2f) * R;
                    c.drawLine(cx - lw, ly, cx + lw, ly, p);
                    text(c, String.valueOf(Math.abs(a)), cx + lw + 3 * d, ly + 4 * d, 9, Color.WHITE, false);
                }
                c.restore();
            } else {
                p.setStyle(Paint.Style.FILL); p.setColor(0xFF263238); c.drawCircle(cx, cy, R, p);
                ctext(c, "bez náklonu", cx, cy + 4 * d, 11, 0xFFB0BEC5, false);
            }
            c.restore();
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFF90A4AE); c.drawCircle(cx, cy, R, p);
            for (int a = -60; a <= 60; a += Math.abs(a) < 30 ? 10 : 15) {
                double r2 = Math.toRadians(a - 90);
                float l1 = R, l2 = R - (a % 30 == 0 ? 10 : 6) * d;
                c.drawLine(cx + (float) (Math.cos(r2) * l1), cy + (float) (Math.sin(r2) * l1), cx + (float) (Math.cos(r2) * l2), cy + (float) (Math.sin(r2) * l2), p);
            }
            if (ok) {
                double r2 = Math.toRadians(-roll - 90);
                Path tri = new Path();
                float tx = cx + (float) (Math.cos(r2) * (R - 12 * d)), ty = cy + (float) (Math.sin(r2) * (R - 12 * d));
                tri.moveTo(tx, ty);
                tri.lineTo(tx + (float) Math.cos(r2 + 2.6) * 9 * d, ty + (float) Math.sin(r2 + 2.6) * 9 * d);
                tri.lineTo(tx + (float) Math.cos(r2 - 2.6) * 9 * d, ty + (float) Math.sin(r2 - 2.6) * 9 * d);
                tri.close();
                p.setStyle(Paint.Style.FILL); p.setColor(0xFFFFEB3B); c.drawPath(tri, p);
            }
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(3 * d); p.setColor(0xFFFFB300);
            c.drawLine(cx - R * 0.5f, cy, cx - R * 0.15f, cy, p); c.drawLine(cx + R * 0.15f, cy, cx + R * 0.5f, cy, p);
            c.drawLine(cx - R * 0.15f, cy, cx, cy + R * 0.08f, p); c.drawLine(cx, cy + R * 0.08f, cx + R * 0.15f, cy, p);
            p.setStyle(Paint.Style.FILL); c.drawCircle(cx, cy, 2.5f * d, p);
        }

        /** Kompas: otocna ruzice, pevna znacka nahore = kurz zarizeni. */
        void compass(Canvas c, float cx, float cy, float R, double hdg, boolean uncal, boolean relative) {
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF0E1419); c.drawCircle(cx, cy, R, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(uncal ? 0xFFFFB74D : 0xFF90A4AE); c.drawCircle(cx, cy, R, p);
            if (Double.isNaN(hdg)) { ctext(c, "bez kurzu", cx, cy + 4 * d, 12, 0xFFB0BEC5, false); return; }
            c.save();
            c.rotate((float) -hdg, cx, cy);
            for (int a = 0; a < 360; a += 10) {
                float l = (a % 90 == 0 ? 14 : a % 30 == 0 ? 10 : 6) * d;
                p.setStrokeWidth((a % 30 == 0 ? 2f : 1f) * d); p.setColor(a == 0 ? 0xFFEF5350 : 0xFFB0BEC5);
                double r2 = Math.toRadians(a - 90);
                c.drawLine(cx + (float) Math.cos(r2) * R, cy + (float) Math.sin(r2) * R, cx + (float) Math.cos(r2) * (R - l), cy + (float) Math.sin(r2) * (R - l), p);
            }
            String[] lab = relative ? new String[] { "0", "90", "180", "270" } : new String[] { "S", "V", "J", "Z" };
            for (int i = 0; i < 4; i++) {
                c.save(); c.rotate(i * 90, cx, cy);
                ctext(c, lab[i], cx, cy - R + 30 * d, 14, i == 0 && !relative ? 0xFFEF5350 : Color.WHITE, true);
                c.restore();
            }
            Path nd = new Path();                                            // strelka k severu
            nd.moveTo(cx, cy - R * 0.55f); nd.lineTo(cx - 7 * d, cy - R * 0.2f); nd.lineTo(cx + 7 * d, cy - R * 0.2f); nd.close();
            p.setStyle(Paint.Style.FILL); p.setColor(relative ? 0xFF90A4AE : 0xFFEF5350); c.drawPath(nd, p);
            c.restore();
            Path lub = new Path();                                           // pevna znacka = predek zarizeni
            lub.moveTo(cx, cy - R + 2 * d); lub.lineTo(cx - 8 * d, cy - R - 8 * d); lub.lineTo(cx + 8 * d, cy - R - 8 * d); lub.close();
            p.setColor(0xFFFFB300); c.drawPath(lub, p);
            ctext(c, String.format(Locale.US, "%03.0f°", hdg), cx, cy + 9 * d, 24, Color.WHITE, true);
            if (uncal) ctext(c, "nekalibr.", cx, cy + 26 * d, 10, 0xFFFFB74D, false);
        }

        @Override
        public boolean onTouchEvent(MotionEvent e) {
            if (e.getAction() == MotionEvent.ACTION_DOWN) { downX = e.getX(); downY = e.getY(); return true; }
            if (e.getAction() == MotionEvent.ACTION_UP && Math.abs(e.getX() - downX) < 12 * d && Math.abs(e.getY() - downY) < 12 * d) {
                for (Object[] o : hits) if (((RectF) o[0]).contains(e.getX(), e.getY())) {
                    if (((Integer) o[2]) == 1) imuMenu((Dev) o[1]); else calibrate((Dev) o[1]);
                    return true;
                }
            }
            return true;
        }
    }
}
