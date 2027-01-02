package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.DashPathEffect;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.location.Location;
import android.location.LocationManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.view.MotionEvent;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;

import cz.maros.phonemodule.GnssSky;

import org.json.JSONObject;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Diagnostika polohovani: prehled zdroju GPS (telefon operatora, moduly, drony) – drift, satelity, presnost, typ fixu;
 * tabulka satelitu podle systemu a pasma; panel RTK (korekce NTRIP / zakladna,
 * RTCM, preposilani do roveru, rizeni zakladny LC29H(BS)).
 * Extra "urls" a "names": moduly, ktere se maji sledovat (aktualni prvni).
 */
public class GnssActivity extends Activity implements android.location.LocationListener, android.location.GpsStatus.Listener,
        android.location.GpsStatus.NmeaListener, cz.maros.phonemodule.compat.SatSink, cz.maros.phonemodule.compat.SkySink,
        cz.maros.phonemodule.compat.Nmea.Sink {

    /** Zdroj polohy (telefon, modul). */
    /** Korekce RTCM, ktere rover dostava primo ze zakladny (hub: ESP-NOW 0xE5 -> UART roveru). */
    static String corrLine(JSONObject c) {
        int age = c.optInt("age", -1);
        String b = c.optBoolean("locked") ? "" : " · UART roveru: hledám rychlost (" + c.optInt("baud") + " Bd), korekce zatím nezapisuji";
        if (age < 0) return "korekce ze základny: ŽÁDNÉ – hub nic nedostal (je základna zapnutá a ve stejné Wi-Fi?)" + b;
        String via = c.optString("src");
        return "korekce ze základny (" + ("wifi".equals(via) ? "Wi-Fi" : "radio".equals(via) ? "rádio" : "ESP-NOW") + "): " + (age < 5 ? "PŘICHÁZEJÍ" : "STOJÍ") + " · " + c.optLong("n") + " rámců · poslední před " + age + " s" + b;
    }

    static final class Src {
        String name, url;
        boolean local;
        final GnssSky sky = new GnssSky();                 // jen mistni
        List<GnssSky.Sv> sats = new ArrayList<GnssSky.Sv>();
        int q = -1, used = -1, seen = -1;
        double hdop = Double.NaN, age = Double.NaN, acc = Double.NaN, lat = Double.NaN, lon, alt = Double.NaN;
        String ref = "", skySrc = "", kf = "", err = "";
        final List<double[]> hist = new ArrayList<double[]>();     // {t ms, lat, lon, acc, used, filtrLat, filtrLon}
        JSONObject imu, head, chassis;
        long at;
        // uzel GNSS na ESP32 (gnss_node.h): prijimac "node/dev"
        boolean node;
        String nodeKey = "", chip = "", via = "";            // via = URL modulu, ktery uzel vidi (prikazy pres nej)
        JSONObject tlm, agn;                                 // telemetrie uzlu, stav A-GNSS z modulu
        long tlmAge = -1, lastNmea = -1;
        // modul: odkud je poloha (gps / network), jak stara; zakladna: survey-in z PQTMSVINSTATUS
        String prov = "", gpsErr = "", gpsDiag = "";
        long locAge = -1, locT;
        boolean base;
        int svinSt = -1, svinObs, svinDur;
        double svinAcc = Double.NaN;
        // tok korekci: zakladna {t, B/s, ramcu/s, tece 0/1, maska typu}, rover {t, stari korekci s, typ fixu}; 10 min
        final List<double[]> corr = new ArrayList<double[]>();
        int rtkMode = -1; boolean rtkAlive, rtcmPos;
        long svinSeen, corrRx = -1, posUp = -1, rtkSvinAt;
    }

    static void addCorrT(Src s, double[] v) { addCorr(s, v); }

    private static void addCorr(Src s, double[] v) {
        synchronized (s.corr) {
            s.corr.add(v);
            while (!s.corr.isEmpty() && v[0] - s.corr.get(0)[0] > 600000) s.corr.remove(0);
        }
    }

    // stav panelu zije po celou dobu behu aplikace: po Zpet a znovu otevreni zustane historie (drift, korekce) i GPS telefonu
    private static final List<Src> srcs = new ArrayList<Src>();
    private static Src me;
    private final Handler h = new Handler();
    private RemoteApi api;
    private LocationManager lm;
    private static Object gnssCb, nmeaCb;
    /**
     * GPS telefonu pres spolecnou PhoneGps (jedna registrace pro celou aplikaci). Panel se prihlasuje statickym
     * posluchacem, ktery zapisuje do statickeho "me": po zavreni panelu sbira jeste 15 min (drift pokracuje), GPS se nevypina.
     */
    private static final long GPS_KEEP_MS = 15 * 60000L;
    private static final Handler KEEP = new Handler(android.os.Looper.getMainLooper());
    private static Context appCtx;
    private static final MeSink ME_SINK = new MeSink();
    private static final Runnable RELEASE_ME = new Runnable() { public void run() { if (appCtx != null) PhoneGps.get(appCtx).release(ME_SINK, 120000); } };

    static final class MeSink implements android.location.LocationListener, cz.maros.phonemodule.compat.SatSink, cz.maros.phonemodule.compat.SkySink,
            cz.maros.phonemodule.compat.Nmea.Sink {
        public void onLocationChanged(Location l) { meLocation(l); }
        public void onStatusChanged(String p, int s, Bundle b) { }
        public void onProviderEnabled(String p) { }
        public void onProviderDisabled(String p) { }
        public void setSats(int u, int s) { if (me != null) { me.used = u; me.seen = s; } }
        public void sky(int n, int[] cons, int[] svid, float[] cn0, float[] el, float[] az, boolean[] used, float[] freqHz) {
            if (me != null) me.sky.fromAndroid(n, cons, svid, cn0, el, az, used, freqHz, SystemClock.uptimeMillis());
        }
        public void onNmea(String m) { if (me != null) me.sky.nmea(m, SystemClock.uptimeMillis()); }
    }

    static void meLocation(Location l) {
        if (me == null) return;
        long now = System.currentTimeMillis();
        me.lat = l.getLatitude(); me.lon = l.getLongitude(); me.acc = l.hasAccuracy() ? l.getAccuracy() : Double.NaN;
        me.alt = l.hasAltitude() ? l.getAltitude() : Double.NaN; me.at = now;
        me.prov = l.getProvider() == null ? "" : l.getProvider();
        addHist(me, now, me.lat, me.lon, me.acc, Double.NaN, Double.NaN);
        if (rtk != null && !Double.isNaN(me.lat)) { rtk.ggaLat = me.lat; rtk.ggaLon = me.lon; rtk.ggaAlt = Double.isNaN(me.alt) ? 0 : me.alt; }
    }
    private DiagView view;
    private int tab;
    private final List<Button> tabs = new ArrayList<Button>();
    private float d;
    private SharedPreferences prefs;
    static RtkLink rtk;                                       // zustava pripojene i po zavreni panelu
    private cz.maros.phonemodule.GnssNodes direct;            // telemetrie uzlu primo (UDP 4216) a prikazy bez modulu
    private android.net.wifi.WifiManager.MulticastLock bcast;
    private static final Map<String, JSONObject> modNodes = new LinkedHashMap<String, JSONObject>();   // URL modulu -> /api/gnss/nodes

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        prefs = getSharedPreferences("gnss_diag", MODE_PRIVATE);
        api = new RemoteApi(h);
        lm = (LocationManager) getSystemService(LOCATION_SERVICE);
        if (rtk == null) { rtk = new RtkLink(); loadRtk(); }
        if (me == null) { me = new Src(); me.name = "Já (telefon operátora)"; me.local = true; srcs.add(0, me); }
        String[] urls = getIntent().getStringArrayExtra("urls"), names = getIntent().getStringArrayExtra("names");
        if (urls != null) for (int i = 0; i < urls.length; i++) {
            Src s = null;
            for (Src q : srcs) if (!q.local && !q.node && urls[i].equals(q.url)) s = q;          // uz zname: necha historii
            if (s == null) { s = new Src(); s.url = urls[i]; srcs.add(s); }
            s.name = names != null && i < names.length ? names[i] : urls[i];
        }
        tab = Math.min(5, prefs.getInt("tab", 0));
        if (tab == 2) tab = 0;                                  // horizonty jsou ted v panelu IMU
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xFF0B1015);
        Ui.header(this, root, "GPS a RTK", new Runnable() { public void run() { finish(); } });
        LinearLayout bar = new LinearLayout(this); bar.setBackgroundColor(cz.maros.phonemodule.compat.Look.BAR); bar.setPadding((int) (4 * d), (int) (2 * d), (int) (4 * d), (int) (2 * d));
        String[] tn = { "Přehled", "Drift", "Satelity", "RTK", "A-GNSS" };
        for (int i = 0; i < tn.length; i++) {
            final int k = TAB_IDX[i];
            Button bt = new cz.maros.phonemodule.compat.Btn(this);
            bt.setText(tn[i]); bt.setTextColor(Color.WHITE); bt.setTextSize(13);
            bt.setOnClickListener(new View.OnClickListener() { public void onClick(View v) {
                tab = k; prefs.edit().putInt("tab", k).commit(); view.scroll = 0; colors(); view.invalidate();
            } });
            tabs.add(bt);
            bar.addView(bt, new LinearLayout.LayoutParams(0, (int) (46 * d), 1));
        }
        root.addView(bar);
        view = new DiagView(this);
        root.addView(view, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
        colors();
    }

    /** Poradi zalozek na liste -> cislo panelu (Drift je novy panel 5, ostatni cisla zustala). */
    private static final int[] TAB_IDX = { 0, 5, 1, 3, 4 };   // 2 (horizonty) se presunul do panelu IMU

    private void colors() { for (int i = 0; i < tabs.size(); i++) tabs.get(i).setBackgroundColor(TAB_IDX[i] == tab ? 0xFF1565C0 : 0xFF1B242C); }

    @Override
    protected void onResume() {
        super.onResume();
        appCtx = getApplicationContext();
        KEEP.removeCallbacks(RELEASE_ME);                                  // GPS jeste bezi z minula: pokracuje
        PhoneGps.get(this).acquire(ME_SINK);
        if (android.os.Build.VERSION.SDK_INT < 24) PhoneGps.get(this).acquire(this);   // stare Androidy: GpsStatus jen pres aktivitu
        try {
            android.net.wifi.WifiManager wm = (android.net.wifi.WifiManager) getApplicationContext().getSystemService(WIFI_SERVICE);
            bcast = wm.createMulticastLock("maros:gnss-diag"); bcast.setReferenceCounted(false); bcast.acquire();
        } catch (Throwable ignored) { }
        direct = new cz.maros.phonemodule.GnssNodes(new cz.maros.phonemodule.GnssNodes.Pos() {
            public double[] module() { return null; }
            public double[] operator() { return Double.isNaN(me.lat) ? null : new double[] { me.lat, me.lon, Double.isNaN(me.alt) ? 0 : me.alt, Double.isNaN(me.acc) ? 50 : Math.max(5, me.acc) }; }
        }, null);
        try { JSONObject off = new JSONObject(); off.put("mode", "off"); direct.settings(off); } catch (Exception ignored) { }   // automatiku dela modul
        direct.start();
        if (rtk != null) rtk.kick();
        h.post(poll);
    }

    @Override
    protected void onPause() {
        h.removeCallbacks(poll);
        KEEP.removeCallbacks(RELEASE_ME);
        KEEP.postDelayed(RELEASE_ME, GPS_KEEP_MS);                          // GPS nevypinat hned – navrat do panelu bez noveho hledani
        PhoneGps.get(this).release(this, 120000);
        if (direct != null) direct.stop();
        if (bcast != null && bcast.isHeld()) bcast.release();
        super.onPause();
    }

    // ------------------------------------------------------------ mistni GPS

    public void onLocationChanged(Location l) { }                  // poloha jde pres ME_SINK (PhoneGps)
    public void onStatusChanged(String p, int s, Bundle b) { }
    public void onProviderEnabled(String p) { }
    public void onProviderDisabled(String p) { }

    public void setSats(int used, int seen) { }                    // pres ME_SINK

    public void sky(int n, int[] cons, int[] svid, float[] cn0, float[] el, float[] az, boolean[] used, float[] freqHz) {
        // satelity jdou pres ME_SINK (PhoneGps)
    }

    public void onNmea(String m) { if (android.os.Build.VERSION.SDK_INT < 24) me.sky.nmea(m, SystemClock.uptimeMillis()); }
    public void onNmeaReceived(long ts, String m) { onNmea(m); }

    public void onGpsStatusChanged(int event) {
        if (event != android.location.GpsStatus.GPS_EVENT_SATELLITE_STATUS) return;
        try {
            int n = 0, u = 0;
            int[] prn = new int[64]; float[] snr = new float[64], el = new float[64], az = new float[64]; boolean[] us = new boolean[64];
            for (android.location.GpsSatellite s : lm.getGpsStatus(null).getSatellites()) {
                if (n < 64) { prn[n] = s.getPrn(); snr[n] = s.getSnr(); el[n] = s.getElevation(); az[n] = s.getAzimuth(); us[n] = s.usedInFix(); }
                n++; if (s.usedInFix()) u++;
            }
            me.used = u; me.seen = n;
            me.sky.fromGpsStatus(Math.min(64, n), prn, snr, el, az, us, SystemClock.uptimeMillis());
        } catch (Throwable ignored) { }
    }

    private static void addHist(Src s, long now, double lat, double lon, double acc, double fLat, double fLon) {
        if (Double.isNaN(lat)) return;
        synchronized (s.hist) {
            s.hist.add(new double[] { now, lat, lon, acc, s.used, fLat, fLon, s.q, s.alt });     // + typ fixu, vyska (panel Drift)
            while (s.hist.size() > 3600 || !s.hist.isEmpty() && now - s.hist.get(0)[0] > 1800000) s.hist.remove(0);
        }
    }

    // ------------------------------------------------------------ vzdalene moduly (kazdou sekundu)

    private final Runnable poll = new Runnable() { public void run() {
        long now = SystemClock.uptimeMillis();
        me.sats = me.sky.list(now);
        boolean fresh = now - me.sky.ggaAt < 5000;
        me.q = fresh ? me.sky.quality : me.lat == me.lat ? 1 : -1;
        me.hdop = fresh ? me.sky.hdop : Double.NaN; me.age = fresh ? me.sky.diffAge : Double.NaN; me.ref = fresh ? me.sky.refId : "";
        me.skySrc = me.sky.source;
        me.imu = null;
        nodes(now);
        if (rtk != null) autoBase();
        String ephHex = rtk != null && rtk.connected ? rtk.takeEph() : null;      // drahy z NTRIP/TCP -> moduly (A-GNSS)
        if (ephHex != null) {
            Map<String, String> q = new LinkedHashMap<String, String>();
            q.put("f", ephHex); q.put("name", rtk.ntrip ? "NTRIP " + rtk.host : "TCP " + rtk.host);
            for (Src s : srcs) if (!s.local && !s.node) api.postTo(s.url, "/api/gnss/eph", q);
            if (direct != null) for (String h : ephHex.split(",")) {                // i primo (bez modulu)
                byte[] b = new byte[h.length() / 2];
                for (int i = 0; i < b.length; i++) b[i] = (byte) Integer.parseInt(h.substring(i * 2, i * 2 + 2), 16);
                direct.eph.ingestFrame(b, 0, b.length, cz.maros.phonemodule.GnssEph.SRC_NTRIP, q.get("name"), System.currentTimeMillis());
            }
        }
        for (final Src s : srcs) {
            if (s.local || s.node) continue;
            api.getFrom(s.url, "/api/gnss/nodes", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                if (o != null && o.has("rx")) modNodes.put(s.url, o); else modNodes.remove(s.url);
            } });
            api.getFrom(s.url, "/api/gnss", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                if (o == null) { s.err = err != null ? err : "nedostupný"; return; }
                s.err = "";
                s.sats = GnssSky.parse(o);
                s.q = o.optInt("q", -1); s.hdop = o.optDouble("hdop", Double.NaN); s.age = o.optDouble("age", Double.NaN); s.ref = o.optString("ref", "");
                s.used = o.optInt("satsUsed", -1); s.seen = o.optInt("satsSeen", -1); s.skySrc = o.optString("src", "");
                s.gpsErr = o.optString("gpsErr", "");
                s.gpsDiag = o.optString("gpsDiag", "");
                JSONObject g = o.optJSONObject("gps");
                if (g != null && g.optBoolean("fix")) {
                    JSONObject raw = g.optJSONObject("raw");
                    double la = raw != null ? raw.optDouble("lat") : g.optDouble("lat"), lo = raw != null ? raw.optDouble("lon") : g.optDouble("lon");
                    s.acc = raw != null ? raw.optDouble("acc", Double.NaN) : g.optDouble("acc", Double.NaN);
                    s.lat = la; s.lon = lo; s.alt = g.optDouble("altMsl", g.optDouble("alt", Double.NaN));
                    s.kf = g.optString("kf", "");
                    s.prov = g.optString("provider", ""); s.locAge = g.optLong("locAge", -1);
                    if (s.q < 0) s.q = "network".equals(s.prov) ? 0 : 1;
                    long t = System.currentTimeMillis();
                    s.at = t;
                    long lt = g.optLong("locTime", 0);
                    if (lt == 0 || lt != s.locT) {                                      // jen nova poloha (ne stale stejna posledni znama)
                        s.locT = lt;
                        addHist(s, t, la, lo, s.acc, raw != null ? g.optDouble("lat") : Double.NaN, raw != null ? g.optDouble("lon") : Double.NaN);
                    }
                } else if (s.q < 0) s.q = 0;
            } });
            api.getFrom(s.url, "/api/status", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                if (o == null) return;
                s.imu = o.optJSONObject("imu"); s.head = o.optJSONObject("head"); s.chassis = o.optJSONObject("chassis");
            } });
        }
        view.invalidate();
        h.postDelayed(this, 1000);
    } };

    // ------------------------------------------------------------ uzly GNSS (ESP32)

    /** Prijimace z uzlu: primo z UDP 4216 (prednost) a z modulu (/api/gnss/nodes, i stav A-GNSS). */
    private void nodes(long now) {
        Map<String, JSONObject> tl = new LinkedHashMap<String, JSONObject>(), ag = new LinkedHashMap<String, JSONObject>();
        Map<String, String> via = new LinkedHashMap<String, String>();
        Map<String, Long> age = new LinkedHashMap<String, Long>();
        for (Map.Entry<String, JSONObject> m : modNodes.entrySet()) {
            org.json.JSONArray a = m.getValue().optJSONArray("rx");
            for (int i = 0; a != null && i < a.length(); i++) {
                JSONObject e = a.optJSONObject(i);
                if (e == null) continue;
                String k = e.optString("node") + "/" + e.optString("dev");
                ag.put(k, e); via.put(k, m.getKey());
                if (e.has("tlm")) { tl.put(k, e.optJSONObject("tlm")); age.put(k, e.optLong("age", 0)); }
            }
        }
        if (direct != null) {
            org.json.JSONArray a = direct.json(direct.now()).optJSONArray("rx");
            for (int i = 0; a != null && i < a.length(); i++) {
                JSONObject e = a.optJSONObject(i);
                if (e == null || !e.has("tlm")) continue;
                String k = e.optString("node") + "/" + e.optString("dev");
                Long old = age.get(k);
                if (old == null || e.optLong("age", 99999) <= old) { tl.put(k, e.optJSONObject("tlm")); age.put(k, e.optLong("age", 0)); }
                if (!ag.containsKey(k)) ag.put(k, e);
            }
        }
        for (Map.Entry<String, JSONObject> m : tl.entrySet()) {
            String k = m.getKey();
            Src s = null;
            for (Src q : srcs) if (q.node && q.nodeKey.equals(k)) s = q;
            JSONObject t = m.getValue();
            if (s == null) { s = new Src(); s.node = true; s.nodeKey = k; s.name = k.replace("/", " · "); srcs.add(s); }
            s.tlm = t; s.agn = ag.get(k); s.via = via.containsKey(k) ? via.get(k) : "";
            s.chip = t.optString("chip", s.chip);
            s.tlmAge = age.get(k);
            boolean fresh = s.tlmAge < 5000;
            s.err = fresh ? "" : "bez dat " + s.tlmAge / 1000 + " s";
            s.sats = GnssSky.parseNode(t.optString("sv", ""), now);
            int u = 0;
            java.util.HashSet<String> seen = new java.util.HashSet<String>(), used = new java.util.HashSet<String>();
            for (GnssSky.Sv q : s.sats) { seen.add(q.sys + q.id); if (q.used) used.add(q.sys + q.id); }
            s.seen = seen.size(); s.used = !used.isEmpty() ? used.size() : t.optInt("rtcmSats", 0) > 0 ? t.optInt("rtcmSats") : t.optInt("sats", 0);   // zakladna: druzice v korekcich MSM
            boolean fix = t.optBoolean("fix");
            s.q = fix ? Math.max(1, t.optInt("q", 1)) : 0;
            String tx = t.optString("svin", "");
            if (tx.length() == 0) tx = t.optString("txt", "");                       // starsi firmware: survey-in v txt
            JSONObject rk = t.optJSONObject("rtk");
            s.base = s.base || rk != null || k.toLowerCase(Locale.ROOT).contains("base") || s.chip.toUpperCase(Locale.ROOT).contains("BS") || tx.startsWith("PQTMSVINSTATUS");
            long tnow = System.currentTimeMillis();
            if (rk != null) {
                s.rtkMode = rk.optInt("mode", -1); s.rtkAlive = rk.optBoolean("alive"); s.rtcmPos = rk.optBoolean("pos");
                if (fresh && nmChanged(s, t)) addCorr(s, new double[] { tnow, rk.optInt("bps"), rk.optInt("fps"), s.rtkAlive ? 1 : 0, rk.optInt("types") });
            } else if (fresh && t.has("age") && nmChanged(s, t)) addCorr(s, new double[] { tnow, t.optDouble("age"), t.optBoolean("fix") ? Math.max(1, t.optInt("q", 1)) : 0 });
            if (tx.startsWith("PQTMSVINSTATUS")) s.svinSeen = tnow;
            if (tx.startsWith("PQTMSVINSTATUS")) {
                try {
                    double[] sq = RtkLink.parseSvin(tx);
                    int st2 = (int) sq[0], obs = (int) sq[1];
                    double X = sq[3], Y = sq[4], Z = sq[5];
                    s.svinDur = (int) sq[2]; s.svinAcc = sq[6];
                    if (X != 0) {
                        double[] g = ecef2lla(X, Y, Z);
                        s.lat = g[0]; s.lon = g[1]; s.alt = g[2]; s.acc = s.svinAcc;
                        s.svinSt = st2; s.svinObs = obs;
                        // bod do driftu z kazde nove telemetrie (1x za s): pri mereni se prumer ustaluje, u pevne polohy stoji
                        if (!fix && fresh && nmChanged2(s, t)) { int q0 = s.q; s.q = 7; addHist(s, System.currentTimeMillis(), g[0], g[1], s.acc, Double.NaN, Double.NaN); s.q = q0; }
                    }
                    s.svinSt = st2; s.svinObs = obs;
                } catch (Exception ignored) { }
            } else if (s.base && rtk != null && rtk.svinStatus >= 0 && System.currentTimeMillis() - rtk.svinAt < 10000) {   // survey-in z TCP spojeni se zakladnou
                s.svinSt = rtk.svinStatus; s.svinObs = rtk.svinObs; s.svinDur = rtk.svinDur; s.svinAcc = rtk.svinAcc; s.acc = rtk.svinAcc;
                if (rtk.svinX != 0 && !fix && rtk.svinAt != s.rtkSvinAt) {             // poloha a drift i z TCP spojeni se zakladnou
                    s.rtkSvinAt = rtk.svinAt; s.svinSeen = tnow;
                    double[] g = ecef2lla(rtk.svinX, rtk.svinY, rtk.svinZ);
                    s.lat = g[0]; s.lon = g[1]; s.alt = g[2];
                    int q0 = s.q; s.q = 7; addHist(s, tnow, g[0], g[1], s.acc, Double.NaN, Double.NaN); s.q = q0;
                }
            }
            // poloha zakladny z RTCM 1005 (vysila ji sama v korekcich) – kdyz neni survey-in hlaseni
            if (rk != null && s.rtcmPos && !fix && tnow - s.svinSeen > 10000 && fresh) {
                double la = rk.optDouble("lat"), lo = rk.optDouble("lon");
                if (!Double.isNaN(la) && Math.abs(la) > 1e-6) {
                    s.lat = la; s.lon = lo; s.alt = rk.optDouble("alt", Double.NaN);
                    if (s.svinSt == 2 && !Double.isNaN(s.svinAcc)) s.acc = s.svinAcc;
                    if (nmChanged2(s, t)) { int q0 = s.q; s.q = 7; addHist(s, tnow, la, lo, s.acc, Double.NaN, Double.NaN); s.q = q0; }
                }
            }
            s.hdop = t.optDouble("hdop", Double.NaN); s.age = t.optDouble("age", Double.NaN); s.ref = t.optString("ref", "");
            s.skySrc = "uzel " + t.optString("node") + " · " + s.chip + (s.via.length() > 0 ? " · přes modul" : " · přímo Wi-Fi");
            org.json.JSONArray im = t.optJSONArray("imu");
            if (im != null && im.length() >= 3) {
                try { JSONObject o = new JSONObject(); o.put("roll", im.optDouble(0)); o.put("pitch", im.optDouble(1)); o.put("heading", im.optDouble(2)); s.imu = o; } catch (Exception ignored) { }
            } else s.imu = null;
            long nm = t.optLong("nmea", 0) + t.optLong("up", 0) * 100000L;
            if (fix && t.has("lat") && nm != s.lastNmea) {
                s.lastNmea = nm;
                s.lat = t.optDouble("lat"); s.lon = t.optDouble("lon"); s.alt = t.optDouble("alt", Double.NaN);
                s.acc = s.q == 4 ? 0.02 : s.q == 5 ? 0.3 : Double.NaN;
                long tt = System.currentTimeMillis(); s.at = tt;
                addHist(s, tt, s.lat, s.lon, s.acc, Double.NaN, Double.NaN);
            }
        }
    }

    /** Nova telemetrie uzlu (ne stejna jako minule) – pro historii korekci a polohy z RTCM. */
    private static boolean nmChanged(Src s, JSONObject t) { return t.optLong("rx", 0) != s.corrRx && (s.corrRx = t.optLong("rx", 0)) >= 0; }
    private static boolean nmChanged2(Src s, JSONObject t) { long up = t.optLong("up", 0); if (up == s.posUp) return false; s.posUp = up; return true; }

    /** ECEF [m] -> {lat, lon, vyska nad elipsoidem} (WGS84). */
    static double[] ecef2lla(double x, double y, double z) {
        double a = 6378137.0, e2 = 6.69437999014e-3, b = a * Math.sqrt(1 - e2), ep2 = (a * a - b * b) / (b * b);
        double p = Math.hypot(x, y), th = Math.atan2(z * a, p * b);
        double lon = Math.atan2(y, x), lat = Math.atan2(z + ep2 * b * Math.pow(Math.sin(th), 3), p - e2 * a * Math.pow(Math.cos(th), 3));
        double n = a / Math.sqrt(1 - e2 * Math.sin(lat) * Math.sin(lat));
        return new double[] { Math.toDegrees(lat), Math.toDegrees(lon), p / Math.cos(lat) - n };
    }

    /** Stav zdroje kratce (stitek na karte). */
    static String status(Src s) {
        if (s.err.length() > 0 && !s.local) return "nedostupný";
        if (s.base && s.q <= 0) {
            String rt = s.rtkMode < 0 ? "" : s.rtkAlive ? " · RTCM" : " · bez RTCM";
            return (s.svinSt == 1 ? "ZÁKLADNA · měří " + s.svinObs + "/" + s.svinDur + " s" : s.svinSt == 2 || s.rtkMode == 2 ? "ZÁKLADNA · pevná poloha"
                    : s.rtkMode == 1 ? "ZÁKLADNA · survey-in" : "ZÁKLADNA") + rt;
        }
        if (!s.local && "network".equals(s.prov) && (s.q <= 0)) return "jen síť ±" + fm(s.acc);
        return s.q < 0 ? "čekám" : GnssSky.qualityName(s.q);
    }

    /** Prikaz pro prijimac: pres modul (ten zna polohu a vede statistiku), jinak primo UDP. */
    void nodeCmd(final Src s, String op, String arg) {
        if (s.via.length() > 0) {
            Map<String, String> q = new LinkedHashMap<String, String>();
            String[] nd = s.nodeKey.split("/", 2);
            q.put("node", nd[0]); q.put("dev", nd.length > 1 ? nd[1] : ""); q.put("op", op);
            if (arg != null) q.put("arg", arg);
            api.postTo(s.via, "/api/gnss/cmd", q);
            toast("Odesláno přes modul: " + op);
            return;
        }
        String[] nd = s.nodeKey.split("/", 2);
        final cz.maros.phonemodule.GnssNodes.Out o = direct.command(nd[0], nd.length > 1 ? nd[1] : "", op, arg, direct.now(), System.currentTimeMillis());
        if (o == null) { toast("Tenhle čip to neumí"); return; }
        new Thread() { public void run() {
            direct.send(o);
            if ("coldaid".equals(o.what)) { try { Thread.sleep(1600); } catch (InterruptedException ignored) { } direct.send(direct.takeDelayed(direct.now())); }
        } }.start();
        toast("Odesláno přímo: " + op);
    }

    void nodeRaw(final Src s) {
        final EditText e = new EditText(this);
        boolean q = cz.maros.phonemodule.GnssAid.quectel(s.chip);
        e.setHint(q ? "PAIR… / PQTM… (bez $ a *)" : "hex UBX: B5 62 06 04 04 00 FF FF 02 00");
        e.setText(prefs.getString("node.raw." + s.nodeKey, ""));
        new AlertDialog.Builder(this).setTitle("Příkaz pro " + s.name).setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Odeslat", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) { String v = e.getText().toString().trim(); prefs.edit().putString("node.raw." + s.nodeKey, v).commit(); if (v.length() > 0) nodeCmd(s, "raw", v); }
        }).setNegativeButton("Zrušit", null).show();
    }

    void agnssSet(String url, String k, String v) {
        Map<String, String> q = new LinkedHashMap<String, String>();
        q.put(k, v);
        api.postTo(url, "/api/gnss/agnss", q);
    }

    void agnssManual(final String url) {
        LinearLayout l = new LinearLayout(this);
        l.setOrientation(LinearLayout.VERTICAL);
        int pd = (int) (16 * d); l.setPadding(pd, pd / 2, pd, 0);
        final EditText la = field(l, "Šířka [°]", Double.isNaN(me.lat) ? "" : String.format(Locale.US, "%.6f", me.lat), true);
        final EditText lo = field(l, "Délka [°]", Double.isNaN(me.lon) ? "" : String.format(Locale.US, "%.6f", me.lon), true);
        final EditText al = field(l, "Výška [m]", Double.isNaN(me.alt) ? "0" : String.format(Locale.US, "%.0f", me.alt), true);
        new AlertDialog.Builder(this).setTitle("Ruční poloha pro A-GNSS").setView(l).setMessage("Stačí přesnost na kilometry – předvyplněno polohou telefonu.")
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                    Map<String, String> q = new LinkedHashMap<String, String>();
                    q.put("lat", la.getText().toString().trim().replace(',', '.')); q.put("lon", lo.getText().toString().trim().replace(',', '.'));
                    q.put("alt", al.getText().toString().trim().replace(',', '.')); q.put("pos", "manual");
                    api.postTo(url, "/api/gnss/agnss", q);
                } }).setNegativeButton("Zrušit", null).show();
    }

    /** Zakladna dostupna pres uzel GNSS (Wi-Fi), kdyz neni primy TCP most. */
    Src baseNode() {
        for (Src s : srcs) if (s.node && s.tlm != null && (s.tlm.has("rtk") || s.chip.toUpperCase(Locale.ROOT).contains("BS")) && s.tlmAge < 10000) return s;
        return null;
    }

    // ------------------------------------------------------------ RTK nastaveni

    private void loadRtk() {
        SharedPreferences p = getSharedPreferences("gnss_diag", MODE_PRIVATE);
        rtk.ntrip = p.getBoolean("rtk.ntrip", true);
        rtk.host = p.getString("rtk.host", ""); rtk.port = p.getInt("rtk.port", 2101);
        rtk.mount = p.getString("rtk.mount", ""); rtk.user = p.getString("rtk.user", ""); rtk.pass = p.getString("rtk.pass", "");
        rtk.fwdHost = p.getString("rtk.fwdHost", ""); rtk.fwdPort = p.getInt("rtk.fwdPort", 0); rtk.fwdUdp = p.getBoolean("rtk.fwdUdp", true);
        rtk.fwdNodeDev = p.getString("rtk.fwdNode", "");
    }

    /** Zakladna s TCP serverem (FW 24.11.196+): {ip, port, jmeno} nebo null. */
    String[] baseEndpoint() {
        List<JSONObject> lists = new ArrayList<JSONObject>(modNodes.values());
        if (direct != null) lists.add(direct.json(direct.now()));
        for (JSONObject o : lists) {
            org.json.JSONArray rx = o.optJSONArray("rx");
            if (rx == null) continue;
            for (int i = 0; i < rx.length(); i++) {
                JSONObject e = rx.optJSONObject(i), t = e == null ? null : e.optJSONObject("tlm");
                JSONObject rk = t == null ? null : t.optJSONObject("rtk");
                if (rk == null || rk.optInt("tcp", 0) <= 0 || e.optString("ip", "").length() == 0) continue;
                return new String[] { e.optString("ip"), String.valueOf(rk.optInt("tcp")), e.optString("node") };
            }
        }
        return null;
    }

    private boolean autoBaseTried;

    /** Zakladna po Wi-Fi: bez nastaveni (nebo kdyz zakladna dostala jinou IP) se pripoji sama. */
    void autoBase() {
        String[] b = baseEndpoint();
        if (b == null) return;
        SharedPreferences sp = getSharedPreferences("gnss_diag", MODE_PRIVATE);
        boolean wasAuto = sp.getBoolean("rtk.autoBase", false);
        boolean empty = rtk.host.length() == 0;
        boolean moved = wasAuto && !rtk.ntrip && !rtk.host.equals(b[0]);
        if (!empty && !moved) return;
        if (empty && autoBaseTried) return;
        autoBaseTried = true;
        rtk.ntrip = false; rtk.host = b[0];
        try { rtk.port = Integer.parseInt(b[1]); } catch (Exception e) { rtk.port = 2102; }
        sp.edit().putBoolean("rtk.ntrip", false).putString("rtk.host", rtk.host).putInt("rtk.port", rtk.port).putBoolean("rtk.autoBase", true).commit();
        if (rtk.running) rtk.stop();
        rtk.start();
        toast("RTK: připojeno k základně " + b[2] + " po Wi-Fi (" + b[0] + ":" + b[1] + ")");
    }

    /** Rovery videne v siti (uzly GNSS mimo zakladnu): {popis, ip, dev}. Z modulu i primo. */
    List<String[]> roverCandidates() {
        List<String[]> out = new ArrayList<String[]>();
        java.util.Set<String> seen = new java.util.HashSet<String>();
        List<JSONObject> lists = new ArrayList<JSONObject>(modNodes.values());
        if (direct != null) lists.add(direct.json(direct.now()));
        for (JSONObject o : lists) {
            org.json.JSONArray rx = o.optJSONArray("rx");
            if (rx == null) continue;
            for (int i = 0; i < rx.length(); i++) {
                JSONObject e = rx.optJSONObject(i);
                if (e == null || e.optString("ip", "").length() == 0) continue;
                JSONObject t = e.optJSONObject("tlm");
                String chip = e.optString("chip", "");
                boolean base = t != null && (t.has("rtk") || t.has("svin")) || chip.toUpperCase(Locale.ROOT).contains("BS");
                if (base) continue;
                String k = e.optString("ip") + "/" + e.optString("dev");
                if (!seen.add(k)) continue;
                out.add(new String[] { e.optString("node") + " · " + e.optString("dev") + " (" + chip + ") " + e.optString("ip"), e.optString("ip"), e.optString("dev"), chip });
            }
        }
        // RTK schopne (LC29H EA/DA, F9P...) prvni
        java.util.Collections.sort(out, new java.util.Comparator<String[]>() {
            public int compare(String[] a, String[] b) { return rtkCap(b[3]) - rtkCap(a[3]); }
            int rtkCap(String c) { String u = c.toUpperCase(Locale.ROOT); return u.contains("LC29") || u.contains("F9") || u.contains("M8P") || u.contains("X20") ? 1 : 0; }
        });
        return out;
    }

    /** NTRIP bez bodu: nacti seznam a vyber nejblizsi k telefonu (predvyplneni). */
    void autoMount() {
        if (!rtk.ntrip || rtk.host.length() == 0 || rtk.mount.length() > 0) return;
        new Thread() { public void run() {
            try {
                List<String[]> l = RtkLink.sourcetable(rtk.host, rtk.port, rtk.user, rtk.pass);
                String best = null; double bd = 1e18;
                for (String[] a : l) {
                    try {
                        double dd = Double.isNaN(me.lat) ? 0 : cz.maros.phonemodule.RoutePlan.distM(me.lat, me.lon, Double.parseDouble(a[2]), Double.parseDouble(a[3]));
                        if (dd < bd) { bd = dd; best = a[0]; }
                    } catch (Exception ignored) { }
                }
                if (best == null) return;
                final String b = best; final double bd2 = bd;
                h.post(new Runnable() { public void run() {
                    rtk.mount = b;
                    getSharedPreferences("gnss_diag", MODE_PRIVATE).edit().putString("rtk.mount", b).commit();
                    toast("Bod předvyplněn: " + b + (Double.isNaN(me.lat) ? "" : String.format(Locale.US, " (%.0f km)", bd2 / 1000)));
                    if (rtk.running) { rtk.stop(); rtk.start(); }
                    view.invalidate();
                } });
            } catch (final Exception e) { h.post(new Runnable() { public void run() { toast("Seznam bodů nejde načíst: " + e.getMessage()); } }); }
        } }.start();
    }

    private EditText field(LinearLayout l, String label, String v, boolean num) {
        android.widget.TextView t = new android.widget.TextView(this);
        t.setText(label);
        l.addView(t);
        EditText e = new EditText(this);
        e.setSingleLine(true);
        e.setText(v);
        if (num) e.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL | android.text.InputType.TYPE_NUMBER_FLAG_SIGNED);
        l.addView(e);
        return e;
    }

    void rtkSettings() {
        android.widget.ScrollView sv = new android.widget.ScrollView(this);
        final LinearLayout l = new LinearLayout(this);
        l.setOrientation(LinearLayout.VERTICAL);
        int pd = (int) (16 * d); l.setPadding(pd, pd / 2, pd, 0);
        sv.addView(l);
        // ---- predvyplneni: sluzba (preset) a rover v siti
        final String[] be = baseEndpoint();
        final String[][] presets = {
                { "Vlastní (beze změny)", "", "" },
                { be != null ? "Moje základna po Wi-Fi – " + be[2] + " (" + be[0] + ":" + be[1] + ")" : "Moje základna po Wi-Fi – zatím nevidím (FW 24.11.196+, stejná Wi-Fi)", be != null ? be[0] : "", be != null ? be[1] : "2102" },
                { "RTK2go – zdarma (jméno = tvůj e-mail, heslo „none“)", "rtk2go.com", "2101" },
                { "CZEPOS – placené (adresu a účet dostaneš od ČÚZK, czepos.cuzk.gov.cz)", "", "2101" } };
        android.widget.TextView pt = new android.widget.TextView(this);
        pt.setText("Služba korekcí"); l.addView(pt);
        final android.widget.Spinner sp = new android.widget.Spinner(this);
        String[] pn = new String[presets.length]; for (int i = 0; i < pn.length; i++) pn[i] = presets[i][0];
        sp.setAdapter(new android.widget.ArrayAdapter<String>(this, android.R.layout.simple_spinner_dropdown_item, pn));
        l.addView(sp);
        if (be != null && (rtk.host.length() == 0 || rtk.host.equals(be[0]))) sp.setSelection(1);
        final android.widget.RadioGroup g = new android.widget.RadioGroup(this);
        android.widget.RadioButton r1 = new android.widget.RadioButton(this), r2 = new android.widget.RadioButton(this);
        r1.setText("NTRIP caster (CZEPOS, RTK2go, vlastní)"); r1.setId(1);
        r2.setText("Přímo ze základny po Wi-Fi (TCP 2102, FW 24.11.196+) – korekce, poloha, survey-in i příkazy"); r2.setId(2);
        g.addView(r1); g.addView(r2); g.check(rtk.ntrip ? 1 : 2);
        l.addView(g);
        final EditText eh = field(l, "Server (adresa / IP)", rtk.host.length() > 0 ? rtk.host : be != null ? be[0] : "rtk2go.com", false);
        final EditText ep = field(l, "Port (NTRIP obvykle 2101)", String.valueOf(rtk.port > 0 ? rtk.port : 2101), true);
        final EditText em = field(l, "Bod / mountpoint – prázdné = nejbližší k telefonu se vybere sám", rtk.mount, false);
        final EditText eu = field(l, "Uživatel (NTRIP; RTK2go = e-mail)", rtk.user, false);
        final EditText ew = field(l, "Heslo (NTRIP; RTK2go = none)", rtk.pass.length() > 0 || rtk.host.length() > 0 ? rtk.pass : "none", false);
        sp.setOnItemSelectedListener(new android.widget.AdapterView.OnItemSelectedListener() {
            public void onItemSelected(android.widget.AdapterView<?> a, View v, int i, long id) {
                if (i == 0) return;
                if (i == 1) { g.check(2); eh.setText(presets[i][1]); ep.setText(presets[i][2]); em.setText(""); return; }   // zakladna: TCP
                g.check(1);
                eh.setText(presets[i][1]); ep.setText(presets[i][2]); em.setText("");
                if (i == 2 && ew.getText().length() == 0) ew.setText("none");
                if (i == 3) { ew.setText(""); toast("CZEPOS: zadej server, jméno a heslo ze smlouvy s ČÚZK"); }
            }
            public void onNothingSelected(android.widget.AdapterView<?> a) { }
        });
        // rover v siti -> preposilani pres uzel GNSS (bez rucni IP)
        final List<String[]> rovers = roverCandidates();
        android.widget.TextView rt = new android.widget.TextView(this);
        rt.setText("Přeposílat korekce do roveru" + (rovers.isEmpty() ? " – v síti zatím žádný uzel GNSS (zadej IP ručně níž)" : ""));
        l.addView(rt);
        final android.widget.Spinner rs = new android.widget.Spinner(this);
        String[] rn = new String[rovers.size() + 2];
        rn[0] = "Nepřeposílat (rover bere korekce rovnou ze základny přes ESP-NOW)"; rn[1] = "Vlastní IP a port (níže)";
        int sel = rtk.fwdHost.length() == 0 ? 0 : 1;
        for (int i = 0; i < rovers.size(); i++) {
            rn[i + 2] = rovers.get(i)[0];
            if (rovers.get(i)[1].equals(rtk.fwdHost) && rovers.get(i)[2].equals(rtk.fwdNodeDev)) sel = i + 2;
        }
        rs.setAdapter(new android.widget.ArrayAdapter<String>(this, android.R.layout.simple_spinner_dropdown_item, rn));
        rs.setSelection(sel);
        l.addView(rs);
        ew.setInputType(android.text.InputType.TYPE_CLASS_TEXT | android.text.InputType.TYPE_TEXT_VARIATION_PASSWORD);
        final EditText fh = field(l, "Přeposílat korekce do roveru – IP (prázdné = ne)", rtk.fwdHost, false);
        final EditText fp = field(l, "Port roveru", rtk.fwdPort > 0 ? String.valueOf(rtk.fwdPort) : "", true);
        final android.widget.CheckBox cu = new android.widget.CheckBox(this);
        cu.setText("UDP (jinak TCP)"); cu.setChecked(rtk.fwdUdp);
        l.addView(cu);
        new AlertDialog.Builder(this).setTitle("RTK korekce").setView(sv)
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                    rtk.ntrip = g.getCheckedRadioButtonId() == 1;
                    rtk.host = eh.getText().toString().trim();
                    try { rtk.port = Integer.parseInt(ep.getText().toString().trim()); } catch (Exception e) { rtk.port = 2101; }
                    rtk.mount = em.getText().toString().trim(); rtk.user = eu.getText().toString().trim(); rtk.pass = ew.getText().toString();
                    rtk.fwdHost = fh.getText().toString().trim();
                    try { rtk.fwdPort = Integer.parseInt(fp.getText().toString().trim()); } catch (Exception e) { rtk.fwdPort = 0; }
                    rtk.fwdUdp = cu.isChecked();
                    int ri = rs.getSelectedItemPosition();
                    if (ri == 0) { rtk.fwdHost = ""; rtk.fwdNodeDev = ""; }
                    else if (ri == 1) rtk.fwdNodeDev = "";
                    else { String[] rv = rovers.get(ri - 2); rtk.fwdHost = rv[1]; rtk.fwdNodeDev = rv[2]; rtk.fwdPort = 4217; rtk.fwdUdp = true; }
                    getSharedPreferences("gnss_diag", MODE_PRIVATE).edit().putString("rtk.fwdNode", rtk.fwdNodeDev).commit();
                    getSharedPreferences("gnss_diag", MODE_PRIVATE).edit().putBoolean("rtk.ntrip", rtk.ntrip).putString("rtk.host", rtk.host).putInt("rtk.port", rtk.port)
                            .putString("rtk.mount", rtk.mount).putString("rtk.user", rtk.user).putString("rtk.pass", rtk.pass)
                            .putString("rtk.fwdHost", rtk.fwdHost).putInt("rtk.fwdPort", rtk.fwdPort).putBoolean("rtk.fwdUdp", rtk.fwdUdp).commit();
                    if (rtk.running) { rtk.stop(); rtk.start(); }
                    autoMount();
                    view.invalidate();
                } }).setNegativeButton("Zrušit", null).show();
    }

    void mountpoints() {
        if (rtk.host.length() == 0) { toast("Nejdřív zadej server v Nastavení"); return; }
        toast("Načítám seznam bodů…");
        new Thread() { public void run() {
            try {
                final List<String[]> l = RtkLink.sourcetable(rtk.host, rtk.port, rtk.user, rtk.pass);
                // nejblizsi k telefonu prvni
                if (!Double.isNaN(me.lat)) java.util.Collections.sort(l, new java.util.Comparator<String[]>() {
                    public int compare(String[] a, String[] b) { return Double.compare(dm(a), dm(b)); }
                    double dm(String[] a) { try { return cz.maros.phonemodule.RoutePlan.distM(me.lat, me.lon, Double.parseDouble(a[2]), Double.parseDouble(a[3])); } catch (Exception e) { return 1e12; } }
                });
                h.post(new Runnable() { public void run() {
                    if (l.isEmpty()) { toast("Server nevrátil žádné body"); return; }
                    String[] it = new String[Math.min(200, l.size())];
                    for (int i = 0; i < it.length; i++) {
                        String[] a = l.get(i);
                        String dist = "";
                        try { if (!Double.isNaN(me.lat)) dist = String.format(Locale.US, " · %.0f km", cz.maros.phonemodule.RoutePlan.distM(me.lat, me.lon, Double.parseDouble(a[2]), Double.parseDouble(a[3])) / 1000); } catch (Exception ignored) { }
                        it[i] = a[0] + dist + "\n" + a[1];
                    }
                    new AlertDialog.Builder(GnssActivity.this).setTitle("Body (mountpoint)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() {
                        public void onClick(DialogInterface dd, int w) {
                            rtk.mount = l.get(w)[0];
                            getSharedPreferences("gnss_diag", MODE_PRIVATE).edit().putString("rtk.mount", rtk.mount).commit();
                            if (rtk.running) { rtk.stop(); rtk.start(); }
                            view.invalidate();
                        }
                    }).show();
                } });
            } catch (final Exception e) { h.post(new Runnable() { public void run() { toast("Seznam bodů: " + e.getMessage()); } }); }
        } }.start();
    }

    void confirm(String title, String msg, final Runnable ok) {
        new AlertDialog.Builder(this).setTitle(title).setMessage(msg).setPositiveButton("Ano", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) { ok.run(); } }).setNegativeButton("Zrušit", null).show();
    }

    void toast(String s) { android.widget.Toast.makeText(this, s, android.widget.Toast.LENGTH_LONG).show(); }

    void baseCmd(String c) {
        if (rtk.ntrip || !rtk.connected) {
            Src b = baseNode();
            if (b != null) { nodeCmd(b, "raw", c); return; }
            toast("Základna není dostupná – ani TCP most, ani uzel GNSS přes Wi-Fi"); return;
        }
        toast(rtk.send(c) ? "Posílám základně – výsledek je dole v záznamu" : "Nepodařilo se odeslat");
    }

    void surveyIn() {
        LinearLayout l = new LinearLayout(this);
        l.setOrientation(LinearLayout.VERTICAL);
        int pd = (int) (16 * d); l.setPadding(pd, pd / 2, pd, 0);
        final EditText et = field(l, "Doba měření [s]", "100", true);
        final EditText ea = field(l, "Cílová přesnost 3D [m]", "100", true);
        new AlertDialog.Builder(this).setTitle("Survey-in základny").setView(l)
                .setMessage("Základna zprůměruje svou polohu a pak začne posílat korekce. 100 s a 100 m stačí: RTK funguje na centimetry vůči základně, jen celá mapa může být o pár metrů posunutá. Kratší čas a menší metry doma u okna nemusí nikdy skončit.")
                .setPositiveButton("Spustit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
                    String t = et.getText().toString().trim(), a = ea.getText().toString().trim().replace(',', '.');
                    baseCmd("PQTMCFGSVIN,W,1," + t + "," + a + ",0,0,0");
                    baseCmd("PQTMCFGMSGRATE,W,PQTMSVINSTATUS,1,1");
                } }).setNegativeButton("Zrušit", null).show();
    }

    void fixedPos() {
        final List<String> it = new ArrayList<String>();
        final List<double[]> xyz = new ArrayList<double[]>();
        if (rtk.svinStatus >= 1 && rtk.svinX != 0) { it.add(String.format(Locale.US, "Naměřená poloha (±%.1f m)", rtk.svinAcc)); xyz.add(new double[] { rtk.svinX, rtk.svinY, rtk.svinZ }); }
        if (!Double.isNaN(rtk.baseLat)) { it.add(String.format(Locale.US, "Poloha, kterou teď vysílá: %.7f, %.7f, %.1f m", rtk.baseLat, rtk.baseLon, rtk.baseH)); xyz.add(new double[] { rtk.baseX, rtk.baseY, rtk.baseZ }); }
        it.add("Zadat souřadnice (třeba z Mapy.cz)…");
        new AlertDialog.Builder(this).setTitle("Pevná poloha základny").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                if (w < xyz.size()) { double[] q = xyz.get(w); sendFixed(q[0], q[1], q[2]); return; }
                LinearLayout l = new LinearLayout(GnssActivity.this);
                l.setOrientation(LinearLayout.VERTICAL);
                int pd = (int) (16 * d); l.setPadding(pd, pd / 2, pd, 0);
                Src bs = baseNode();
                boolean hb = bs != null && !Double.isNaN(bs.lat);
                final EditText la = field(l, "Šířka, délka", hb ? String.format(Locale.US, "%.7f, %.7f", bs.lat, bs.lon) : "", false);
                final EditText hh = field(l, "Výška nad elipsoidem [m] – nech, jak je, nebo zadej nadmořskou výšku + 45 m", hb && !Double.isNaN(bs.alt) ? String.format(Locale.US, "%.1f", bs.alt) : "", false);
                new AlertDialog.Builder(GnssActivity.this).setTitle("Poloha antény základny").setView(l)
                        .setPositiveButton("Nastavit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int w2) {
                            try {
                                double[] q = RtkLink.parseLatLon(la.getText().toString());
                                if (q == null) { toast("Souřadnice zadej jako 49.4138100, 16.5843300"); return; }
                                double[] e = RtkLink.geoToEcef(q[0], q[1], Double.parseDouble(hh.getText().toString().trim().replace(',', '.')));
                                sendFixed(e[0], e[1], e[2]);
                            } catch (Exception ex) { toast("Špatné číslo"); }
                        } }).setNegativeButton("Zrušit", null).show();
            }
        }).show();
    }

    private void sendFixed(double x, double y, double z) {
        baseCmd(String.format(Locale.US, "PQTMCFGSVIN,W,2,0,0,%.4f,%.4f,%.4f", x, y, z));
        baseCmd("PQTMSAVEPAR");
        toast("Pevná poloha odeslána – základna ji drží i po restartu (firmware 2.9.445+). Zruší ji SURVEY-IN.");
    }

    void cmdMenu() {
        final String[] c = { "PQTMCFGSVIN,R", "PQTMVERNO", "PQTMSAVEPAR", "PQTMSRR", "PQTMCFGMSGRATE,W,PQTMSVINSTATUS,1,1", "PAIR432,1", "PAIR436,1", "Vlastní příkaz…" };
        String[] it = { "Načíst nastavení survey-in", "Verze firmwaru", "Uložit nastavení (NVM)", "Restart přijímače", "Zapnout hlášení survey-in",
                "RTCM MSM7 (místo MSM4)", "RTCM i s efemeridami", "Vlastní příkaz…" };
        new AlertDialog.Builder(this).setTitle("Příkazy základny (Quectel)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                if (w < c.length - 1) { baseCmd(c[w]); return; }
                final EditText e = new EditText(GnssActivity.this);
                e.setHint("PQTM… nebo PAIR… (bez $ a *)");
                e.setText(prefs.getString("rtk.lastCmd", ""));
                new AlertDialog.Builder(GnssActivity.this).setTitle("Příkaz").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Odeslat", new DialogInterface.OnClickListener() {
                    public void onClick(DialogInterface d2, int w2) { String s = e.getText().toString().trim(); prefs.edit().putString("rtk.lastCmd", s).commit(); if (s.length() > 0) baseCmd(s); }
                }).setNegativeButton("Zrušit", null).show();
            }
        }).show();
    }

    // ============================================================ kresleni

    static final int[] SYS_COL = { 0xFF42A5F5, 0xFFEF5350, 0xFF66BB6A, 0xFFFFCA28, 0xFFAB47BC, 0xFF26C6DA, 0xFF8D6E63 };

    static int sysIdx(String s) { for (int i = 0; i < GnssSky.SYS.length; i++) if (GnssSky.SYS[i].equals(s)) return i; return 6; }

    /** Vzdalenost/presnost lidsky: cm pod 1 m. */
    static String fm(double m) { return Double.isNaN(m) ? "–" : m < 1 ? String.format(Locale.US, "%.0f cm", m * 100) : m < 10 ? String.format(Locale.US, "%.1f m", m) : String.format(Locale.US, "%.0f m", m); }

    static int qCol(int q) { return q == 4 ? 0xFF43A047 : q == 5 ? 0xFFFB8C00 : q == 2 ? 0xFF26C6DA : q == 1 || q == 6 ? 0xFFFDD835 : 0xFFE53935; }

    class DiagView extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), t = new Paint(Paint.ANTI_ALIAS_FLAG);
        float scroll, contentH, lastY, downY;
        boolean drag;
        final List<RectF> btn = new ArrayList<RectF>();
        final List<Runnable> act = new ArrayList<Runnable>();

        DiagView(Context c) { super(c); t.setColor(Color.WHITE); t.setTextSize(13 * d); }

        @Override
        public boolean onTouchEvent(MotionEvent e) {
            switch (e.getAction() & MotionEvent.ACTION_MASK) {
                case MotionEvent.ACTION_DOWN: lastY = downY = e.getY(); drag = false; return true;
                case MotionEvent.ACTION_MOVE:
                    if (Math.abs(e.getY() - downY) > 10 * d) drag = true;
                    if (drag) { scroll = Math.max(0, Math.min(Math.max(0, contentH - getHeight()), scroll - (e.getY() - lastY))); lastY = e.getY(); invalidate(); }
                    return true;
                case MotionEvent.ACTION_UP:
                    if (!drag) for (int i = 0; i < btn.size(); i++) if (btn.get(i).contains(e.getX(), e.getY())) { act.get(i).run(); invalidate(); break; }
                    return true;
            }
            return true;
        }

        void text(Canvas c, String s, float x, float y, float size, int col, boolean bold) {
            t.setTextSize(size * d); t.setColor(col); t.setTypeface(bold ? Typeface.DEFAULT_BOLD : Typeface.DEFAULT);
            c.drawText(s, x, y, t);
        }

        void button(Canvas c, RectF r, String s, int fill, Runnable a) {
            p.setStyle(Paint.Style.FILL); p.setColor(fill); c.drawRoundRect(r, 10 * d, 10 * d, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.2f * d); p.setColor(0x66B3E5FC); c.drawRoundRect(r, 10 * d, 10 * d, p);
            t.setTextSize(12.5f * d); t.setTypeface(Typeface.DEFAULT_BOLD); t.setColor(Color.WHITE);
            c.drawText(s, r.centerX() - t.measureText(s) / 2, r.centerY() + 4.5f * d, t);
            btn.add(new RectF(r.left, r.top, r.right, r.bottom)); act.add(a);
        }

        /** Zalomeni textu na sirku (pismo size). */
        List<String> wrap(String s, float w, float size) {
            t.setTextSize(size * d); t.setTypeface(Typeface.DEFAULT);
            List<String> out = new ArrayList<String>();
            String[] words = s.split(" ");
            StringBuilder ln = new StringBuilder();
            for (String wd : words) {
                String cand = ln.length() == 0 ? wd : ln + " " + wd;
                if (t.measureText(cand) > w && ln.length() > 0) { out.add(ln.toString()); ln = new StringBuilder("   " + wd); }
                else { ln.setLength(0); ln.append(cand); }
            }
            if (ln.length() > 0) out.add(ln.toString());
            return out;
        }

        void card(Canvas c, RectF r) {
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF141C24); c.drawRoundRect(r, 12 * d, 12 * d, p);
            p.setColor(0x0DFFFFFF); c.drawRoundRect(new RectF(r.left, r.top, r.right, r.top + Math.min(r.height(), 40 * d)), 12 * d, 12 * d, p);   // jemne svetlejsi zahlavi
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF263340); c.drawRoundRect(r, 12 * d, 12 * d, p);
        }

        @Override
        protected void onDraw(Canvas c) {
            btn.clear(); act.clear();
            c.save();
            c.translate(0, -scroll);
            float y;
            switch (tab) {
                case 0: y = overview(c); break;
                case 1: y = satellites(c); break;
                case 3: y = rtkPanel(c); break;
                case 5: y = driftPanel(c); break;
                default: y = agnssPanel(c); break;
            }
            c.restore();
            contentH = y + 20 * d;
            for (RectF r : btn) r.offset(0, -scroll);
            if (tab == 4 || tab == 5) postInvalidateDelayed(1000);
        }

        // ---------------------------------------------------------------- prehled
        float overview(Canvas c) {
            int W = getWidth();
            int cols = W > 760 * d ? 2 : 1;
            float m = 10 * d, cw = (W - m * (cols + 1)) / cols, ch = 250 * d;
            for (int i = 0; i < srcs.size(); i++) {
                float x = m + (i % cols) * (cw + m), y = m + (i / cols) * (ch + m);
                srcCard(c, srcs.get(i), new RectF(x, y, x + cw, y + ch));
            }
            return m + ((srcs.size() + cols - 1) / cols) * (ch + m);
        }

        void srcCard(Canvas c, Src s, RectF r) {
            card(c, r);
            float x = r.left + 12 * d, y = r.top + 22 * d;
            text(c, s.name, x, y, 15, Color.WHITE, true);
            String fix = status(s);
            float fw = t.measureText(s.name) + 10 * d;
            t.setTextSize(12 * d);
            RectF chip = new RectF(x + fw, y - 14 * d, x + fw + t.measureText(fix) + 14 * d, y + 4 * d);
            p.setStyle(Paint.Style.FILL); p.setColor(s.base && s.q <= 0 && s.err.length() == 0 ? 0xFFBA68C8 : !s.local && "network".equals(s.prov) && s.q <= 0 ? 0xFFFFB74D : qCol(s.err.length() > 0 && !s.local ? -1 : s.q)); c.drawRoundRect(chip, 6 * d, 6 * d, p);
            text(c, fix, chip.left + 7 * d, y - 1 * d, 12, Color.BLACK, true);
            // drift
            float ds = Math.min(r.height() - 46 * d, r.width() * 0.45f);
            RectF dr = new RectF(x, y + 12 * d, x + ds, y + 12 * d + ds);
            double[] st = drift(c, s, dr);
            float tx = dr.right + 14 * d, ty = y + 26 * d;
            text(c, (s.used >= 0 ? s.used : 0) + " / " + (s.seen >= 0 ? s.seen : 0), tx, ty + 8 * d, 26, Color.WHITE, true);
            text(c, "satelitů použito / vidět", tx, ty + 24 * d, 11, 0xFF90A4AE, false);
            List<String> ln = new ArrayList<String>();
            ln.add("přesnost " + (Double.isNaN(s.acc) ? "–" : "±" + fm(s.acc)) + (Double.isNaN(s.hdop) ? "" : String.format(Locale.US, " · HDOP %.1f", s.hdop)));
            if (s.local) {                                                      // diagnostika: GPS telefonu nema startovat znovu
                PhoneGps pg = PhoneGps.get(GnssActivity.this);
                ln.add(pg.running() ? "GPS běží " + dur(System.currentTimeMillis() - pg.onSince) + " · zapnuta " + pg.starts + "×" : "GPS vypnutá" + (pg.err.length() > 0 ? " – " + pg.err : ""));
            }
            if (st != null) ln.add("drift CEP50 " + fm(st[0]) + " · CEP95 " + fm(st[1]));
            if (st != null) ln.add("max " + fm(st[2]) + " · posun " + fm(st[3]) + "/min");
            if (s.q == 4 || s.q == 5 || !Double.isNaN(s.age)) ln.add("korekce " + (Double.isNaN(s.age) ? "–" : String.format(Locale.US, "%.1f s", s.age)) + (s.ref.length() > 0 ? " · základna " + s.ref : ""));
            if (s.kf.length() > 0) ln.add("filtr polohy: " + s.kf);
            if (!Double.isNaN(s.lat)) ln.add(String.format(Locale.US, "%.6f, %.6f", s.lat, s.lon));
            if (s.err.length() > 0) ln.add(s.err.startsWith("Failed to connect") ? "neodpovídá – je zapnutý?" : s.err);
            for (int i = 0; i < ln.size(); i++) text(c, ln.get(i), tx, ty + (44 + i * 15) * d, 11.5f, i == ln.size() - 1 && s.err.length() > 0 ? 0xFFFF8A65 : 0xFFCFD8DC, false);
            // satelity po systemech (pouzite plne, viditelne obrys)
            float by = ty + (44 + ln.size() * 15 + 4) * d, bx = tx;
            int[] u = new int[7], v = new int[7];
            java.util.HashSet<String> seenSv = new java.util.HashSet<String>();
            for (GnssSky.Sv q : s.sats) { if (!seenSv.add(q.sys + q.id)) continue; int k = sysIdx(q.sys); v[k]++; if (q.used) u[k]++; }
            for (int k = 0; k < 7; k++) {
                if (v[k] == 0) continue;
                if (bx + 70 * d > r.right) { bx = tx; by += 18 * d; }
                p.setStyle(Paint.Style.FILL); p.setColor(SYS_COL[k]); c.drawCircle(bx + 5 * d, by - 4 * d, 4.5f * d, p);
                text(c, GnssSky.SYS[k].substring(0, Math.min(3, GnssSky.SYS[k].length())) + " " + u[k] + "/" + v[k], bx + 13 * d, by, 11, Color.WHITE, false);
                bx += 72 * d;
            }
            // casovy prubeh poctu satelitu a presnosti
            float gy0 = Math.max(by + 18 * d, r.bottom - 40 * d);
            if (gy0 < r.bottom - 20 * d) spark(c, s, new RectF(tx, gy0, r.right - 12 * d, r.bottom - 10 * d));
        }

        /** Rozptyl polohy kolem prumeru (poslednich 10 min), krouzky v m; vraci {CEP50, CEP95, max, posun m/min, n}. */
        double[] drift(Canvas c, Src s, RectF r) {
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF0B1218); c.drawRect(r, p);
            List<double[]> h2;
            synchronized (s.hist) { h2 = new ArrayList<double[]>(s.hist); }
            float cx = r.centerX(), cy = r.centerY();
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF263340);
            c.drawLine(r.left, cy, r.right, cy, p); c.drawLine(cx, r.top, cx, r.bottom, p);
            if (h2.size() < 2) { text(c, "čekám na polohu", r.left + 8 * d, cy - 6 * d, 11, 0xFF607D8B, false); return null; }
            double la = 0, lo = 0;
            for (double[] q : h2) { la += q[1]; lo += q[2]; }
            la /= h2.size(); lo /= h2.size();
            double ml = 111320 * Math.cos(Math.toRadians(la));
            double[] rad = new double[h2.size()];
            double mx = 0;
            for (int i = 0; i < h2.size(); i++) { double e = (h2.get(i)[2] - lo) * ml, n = (h2.get(i)[1] - la) * 111320; rad[i] = Math.hypot(e, n); mx = Math.max(mx, rad[i]); }
            double[] so = rad.clone(); java.util.Arrays.sort(so);
            double cep50 = so[so.length / 2], cep95 = so[Math.min(so.length - 1, (int) (so.length * 0.95))];
            double[] rings = { 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500 };
            double R = 1; for (double q : rings) { R = q; if (q >= mx * 1.05) break; }
            float sc = (float) (r.width() / 2 / R);
            p.setColor(0xFF2E3D4B);
            for (double q : rings) if (q <= R) { c.drawCircle(cx, cy, (float) (q * sc), p); if (q == R || q * 2 > R) text(c, fm(q), cx + (float) (q * sc * 0.71f) + 2 * d, cy - (float) (q * sc * 0.71f), 9, 0xFF607D8B, false); }
            // filtrovana stopa (modul s Kalmanem)
            Path fp = new Path(); boolean pen = false;
            for (double[] q : h2) {
                if (Double.isNaN(q[5])) { pen = false; continue; }
                float px = cx + (float) ((q[6] - lo) * ml * sc), py = cy - (float) ((q[5] - la) * 111320 * sc);
                if (!pen) fp.moveTo(px, py); else fp.lineTo(px, py); pen = true;
            }
            p.setColor(0xAAFFB300); p.setStrokeWidth(1.5f * d); c.drawPath(fp, p);
            p.setStyle(Paint.Style.FILL);
            long now = System.currentTimeMillis();
            for (int i = 0; i < h2.size(); i++) {
                double[] q = h2.get(i);
                float px = cx + (float) ((q[2] - lo) * ml * sc), py = cy - (float) ((q[1] - la) * 111320 * sc);
                double age = (now - q[0]) / 600000.0;
                int a = (int) (255 * Math.max(0.25, 1 - age));
                p.setColor((a << 24) | (i == h2.size() - 1 ? 0xFFFFFF : 0x4FC3F7));
                c.drawCircle(px, py, (i == h2.size() - 1 ? 3.5f : 2f) * d, p);
            }
            p.setStyle(Paint.Style.STROKE); p.setColor(0x88E53935); p.setStrokeWidth(1.2f * d);
            c.drawCircle(cx, cy, (float) (cep50 * sc), p);
            // posun za posledni minutu (prumer prvni a posledni ctvrtiny)
            double drift = 0;
            List<double[]> last = new ArrayList<double[]>();
            for (double[] q : h2) if (now - q[0] < 60000) last.add(q);
            if (last.size() >= 8) {
                int k = last.size() / 4;
                double a1 = 0, b1 = 0, a2 = 0, b2 = 0;
                for (int i = 0; i < k; i++) { a1 += last.get(i)[1]; b1 += last.get(i)[2]; a2 += last.get(last.size() - 1 - i)[1]; b2 += last.get(last.size() - 1 - i)[2]; }
                double dt = (last.get(last.size() - 1)[0] - last.get(0)[0]) / 60000.0 * 0.75;
                drift = dt >= 0.375 ? Math.hypot((b2 - b1) / k * ml, (a2 - a1) / k * 111320) / dt : Double.NaN;
            }
            text(c, "drift 10 min", r.left + 4 * d, r.bottom - 4 * d, 9, 0xFF607D8B, false);
            return new double[] { cep50, cep95, mx, drift, h2.size() };
        }

        /** Satelity pouzite (zelene) a presnost (modre) za poslednich 5 min. */
        void spark(Canvas c, Src s, RectF r) {
            List<double[]> h2;
            synchronized (s.hist) { h2 = new ArrayList<double[]>(s.hist); }
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF0B1218); c.drawRect(r, p);
            if (h2.size() < 2) return;
            long now = System.currentTimeMillis();
            double maxU = 12, maxA = 10;
            for (double[] q : h2) { maxU = Math.max(maxU, q[4]); if (!Double.isNaN(q[3])) maxA = Math.max(maxA, Math.min(100, q[3])); }
            Path pu = new Path(), pa = new Path(); boolean f1 = false, f2 = false;
            for (double[] q : h2) {
                double age = (now - q[0]) / 300000.0;
                if (age > 1) continue;
                float px = r.right - (float) (age * r.width());
                if (q[4] >= 0) { float py = r.bottom - (float) (q[4] / maxU * r.height()); if (!f1) pu.moveTo(px, py); else pu.lineTo(px, py); f1 = true; }
                if (!Double.isNaN(q[3])) { float py = r.bottom - (float) (Math.min(q[3], maxA) / maxA * r.height()); if (!f2) pa.moveTo(px, py); else pa.lineTo(px, py); f2 = true; }
            }
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d);
            p.setColor(0xFF66BB6A); c.drawPath(pu, p);
            p.setColor(0xFF4FC3F7); c.drawPath(pa, p);
            text(c, String.format(Locale.US, "satelity (max %.0f)", maxU), r.left, r.top - 3 * d, 9, 0xFF66BB6A, false);
            text(c, String.format(Locale.US, "přesnost (max %.0f m)", maxA), r.left + 92 * d, r.top - 3 * d, 9, 0xFF4FC3F7, false);
        }

        // ---------------------------------------------------------------- satelity
        float satellites(Canvas c) {
            int W = getWidth();
            float m = 10 * d, y = m;
            for (Src s : srcs) {
                List<GnssSky.Sv> l = s.sats;
                float tableH = 30 * d + 22 * d * Math.max(1, countSys(l)) + 10 * d;
                boolean narrow = W < 620 * d;                               // na vysku: obloha pod tabulkou
                float sky = narrow ? Math.min(240 * d, W - 2 * m - 40 * d) : Math.min(220 * d, W * 0.4f);
                float barsH = l.isEmpty() ? 0 : 110 * d;
                float h = (narrow ? tableH + sky + 20 * d : Math.max(tableH, sky + 34 * d)) + barsH + 30 * d;
                RectF r = new RectF(m, y, W - m, y + h);
                card(c, r);
                text(c, s.name, r.left + 12 * d, r.top + 22 * d, 15, Color.WHITE, true);
                text(c, s.skySrc.length() > 0 ? "zdroj: " + s.skySrc : s.err.length() > 0 ? s.err : "bez dat o satelitech", r.left + 12 * d + t.measureText(s.name) + 12 * d, r.top + 22 * d, 11, 0xFF90A4AE, false);
                float tw = narrow ? W - 2 * m - 24 * d : W - 2 * m - sky - 44 * d;
                table(c, l, new RectF(r.left + 12 * d, r.top + 34 * d, r.left + 12 * d + tw, r.top + 34 * d + tableH));
                if (narrow) skyPlot(c, l, r.centerX(), r.top + 34 * d + tableH + 6 * d + sky / 2, sky / 2);
                else skyPlot(c, l, r.right - sky / 2 - 16 * d, r.top + 34 * d + sky / 2, sky / 2);
                if (!l.isEmpty()) bars(c, l, new RectF(r.left + 12 * d, r.bottom - barsH - 12 * d, r.right - 12 * d, r.bottom - 12 * d));
                y += h + m;
            }
            return y;
        }

        int countSys(List<GnssSky.Sv> l) { java.util.HashSet<String> h2 = new java.util.HashSet<String>(); for (GnssSky.Sv s : l) h2.add(s.sys); return h2.size(); }

        /** Tabulka: radky systemy, sloupce pasma; bunka pouzite/videt a prumerne C/N0. */
        void table(Canvas c, List<GnssSky.Sv> l, RectF r) {
            Map<String, int[]> cell = new LinkedHashMap<String, int[]>();      // sys|band -> {pouzite, videt, sum cn0}
            boolean[] bandUsed = new boolean[GnssSky.BANDS.length];
            List<String> sys = new ArrayList<String>();
            for (String sn : GnssSky.SYS) for (GnssSky.Sv s : l) if (s.sys.equals(sn)) { if (!sys.contains(sn)) sys.add(sn); }
            for (GnssSky.Sv s : l) {
                String k = s.sys + "|" + s.band;
                int[] v = cell.get(k);
                if (v == null) { v = new int[3]; cell.put(k, v); }
                v[1]++; if (s.used) v[0]++; v[2] += Math.round(s.cn0);
                for (int b = 0; b < GnssSky.BANDS.length; b++) if (GnssSky.BANDS[b].equals(s.band)) bandUsed[b] = true;
            }
            List<Integer> cols = new ArrayList<Integer>();
            for (int b = 0; b < bandUsed.length; b++) if (bandUsed[b] || b == 0) cols.add(b);
            float c0 = 80 * d, cwid = (r.width() - c0) / Math.max(1, cols.size()), rh = 22 * d;
            boolean tight = cwid < 82 * d;
            for (int j = 0; j < cols.size(); j++) text(c, tight ? GnssSky.BANDS[cols.get(j)].split("/")[0] : GnssSky.BANDS[cols.get(j)], r.left + c0 + j * cwid, r.top + 12 * d, 10.5f, 0xFF90A4AE, true);
            if (sys.isEmpty()) { text(c, "žádné satelity", r.left, r.top + 34 * d, 12, 0xFF607D8B, false); return; }
            for (int i = 0; i < sys.size(); i++) {
                float yy = r.top + 34 * d + i * rh;
                int k = sysIdx(sys.get(i));
                p.setStyle(Paint.Style.FILL); p.setColor(SYS_COL[k]); c.drawCircle(r.left + 5 * d, yy - 4 * d, 4.5f * d, p);
                text(c, sys.get(i), r.left + 14 * d, yy, 12, Color.WHITE, false);
                for (int j = 0; j < cols.size(); j++) {
                    int[] v = cell.get(sys.get(i) + "|" + GnssSky.BANDS[cols.get(j)]);
                    if (v == null) { text(c, "–", r.left + c0 + j * cwid, yy, 12, 0xFF455A64, false); continue; }
                    int avg = v[1] > 0 ? v[2] / v[1] : 0;
                    int col = avg >= 40 ? 0xFF66BB6A : avg >= 30 ? 0xFFFDD835 : avg >= 20 ? 0xFFFFA726 : 0xFFEF5350;
                    text(c, v[0] + "/" + v[1], r.left + c0 + j * cwid, yy, tight ? 11.5f : 12.5f, Color.WHITE, true);
                    float ox = t.measureText(v[0] + "/" + v[1]) + 4 * d;
                    text(c, avg + (tight ? "" : " dB"), r.left + c0 + j * cwid + ox, yy, tight ? 9.5f : 10.5f, col, false);
                }
            }
        }

        /** Obloha: kruhy elevace, sever nahore, satelity barvou systemu (plne = pouzite). */
        void skyPlot(Canvas c, List<GnssSky.Sv> l, float cx, float cy, float R) {
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF0B1218); c.drawCircle(cx, cy, R, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF2E3D4B);
            for (int e = 0; e < 90; e += 30) c.drawCircle(cx, cy, R * (90 - e) / 90f, p);
            c.drawLine(cx - R, cy, cx + R, cy, p); c.drawLine(cx, cy - R, cx, cy + R, p);
            text(c, "S", cx - 4 * d, cy - R + 12 * d, 10, 0xFF90A4AE, true);
            text(c, "J", cx - 3 * d, cy + R - 4 * d, 10, 0xFF90A4AE, true);
            text(c, "V", cx + R - 11 * d, cy + 4 * d, 10, 0xFF90A4AE, true);
            text(c, "Z", cx - R + 4 * d, cy + 4 * d, 10, 0xFF90A4AE, true);
            java.util.HashSet<String> done = new java.util.HashSet<String>();
            for (GnssSky.Sv s : l) {
                if (Float.isNaN(s.el) || Float.isNaN(s.az) || s.el < 0 || !done.add(s.sys + s.id)) continue;
                float rr = R * (90 - s.el) / 90f;
                float x = cx + (float) (rr * Math.sin(Math.toRadians(s.az))), y = cy - (float) (rr * Math.cos(Math.toRadians(s.az)));
                int col = SYS_COL[sysIdx(s.sys)];
                p.setColor(col);
                p.setStyle(s.used ? Paint.Style.FILL : Paint.Style.STROKE); p.setStrokeWidth(1.5f * d);
                c.drawCircle(x, y, 6 * d, p);
                text(c, String.valueOf(s.id), x + 7 * d, y + 4 * d, 9, 0xFFCFD8DC, false);
            }
        }

        /** Sila signalu (C/N0) kazdeho satelitu. */
        void bars(Canvas c, List<GnssSky.Sv> l, RectF r) {
            List<GnssSky.Sv> s2 = new ArrayList<GnssSky.Sv>(l);
            java.util.Collections.sort(s2, new java.util.Comparator<GnssSky.Sv>() {
                public int compare(GnssSky.Sv a, GnssSky.Sv b) { int x = sysIdx(a.sys) - sysIdx(b.sys); if (x != 0) return x; x = a.id - b.id; return x != 0 ? x : a.band.compareTo(b.band); }
            });
            float bw = Math.min(22 * d, r.width() / Math.max(1, s2.size())), gh = r.height() - 26 * d;
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF263340);
            for (int db = 10; db <= 50; db += 10) { float yy = r.top + gh - db / 55f * gh; c.drawLine(r.left, yy, r.right, yy, p); }
            for (int i = 0; i < s2.size(); i++) {
                GnssSky.Sv s = s2.get(i);
                float x = r.left + i * bw, hh = Math.max(1, Math.min(55, s.cn0)) / 55f * gh;
                p.setColor(SYS_COL[sysIdx(s.sys)]);
                p.setStyle(s.used ? Paint.Style.FILL : Paint.Style.STROKE); p.setStrokeWidth(1.2f * d);
                c.drawRect(x + 2 * d, r.top + gh - hh, x + bw - 2 * d, r.top + gh, p);
                c.save(); c.rotate(-90, x + bw / 2 + 3 * d, r.bottom);
                text(c, s.id + (s.band.equals(GnssSky.BANDS[0]) ? "" : " " + s.band.split("/")[0]), x + bw / 2 + 3 * d, r.bottom, 8.5f, 0xFFB0BEC5, false);
                c.restore();
            }
            text(c, "C/N0 [dB-Hz] · plné = použité ve fixu", r.right - 210 * d, r.top + 10 * d, 9.5f, 0xFF90A4AE, false);
        }

        // ---------------------------------------------------------------- RTK
        /** Vizualizace toku korekci: zakladny (B/s, typy zprav RTCM) a rovery (stari korekci, typ fixu) za poslednich 5 min. */
        float corrPanel(Canvas c, float y) {
            int W = getWidth();
            float m = 10 * d;
            List<Src> bs = new ArrayList<Src>(), rv = new ArrayList<Src>();
            for (Src s : srcs) { if (s.corr.isEmpty()) continue; if (s.base) bs.add(s); else rv.add(s); }
            boolean link = rtk.running && rtk.connected;
            if (bs.isEmpty() && rv.isEmpty() && !link) return y;
            float ch = 70 * d, rowH = 18 * d + ch + 30 * d;
            float h = 40 * d + (bs.size() + rv.size()) * rowH + (link ? 24 * d : 0);
            RectF r = new RectF(m, y, W - m, y + h);
            card(c, r);
            text(c, "Tok korekcí RTK (posledních 5 min)", r.left + 12 * d, r.top + 22 * d, 15, Color.WHITE, true);
            float yy = r.top + 40 * d, x0 = r.left + 12 * d, x1 = r.right - 12 * d;
            long now = System.currentTimeMillis();
            String[] tn = { "1005", "EPH", "GPS", "GLO", "GAL", "QZS", "BDS", "MSM7" };
            for (Src s : bs) {
                List<double[]> v; synchronized (s.corr) { v = new ArrayList<double[]>(s.corr); }
                double[] lastV = v.get(v.size() - 1);
                text(c, s.name + String.format(Locale.US, " · %s · %.0f B/s · %.0f rámců/s", lastV[3] > 0 ? "RTCM teče" : "RTCM neteče", lastV[1], lastV[2]),
                        x0, yy + 12 * d, 12.5f, lastV[3] > 0 ? 0xFFA5D6A7 : 0xFFFF8A65, true);
                RectF g = new RectF(x0, yy + 18 * d, x1, yy + 18 * d + ch);
                p.setStyle(Paint.Style.FILL); p.setColor(0xFF0E1419); c.drawRect(g, p);
                double mx = 200; for (double[] q : v) mx = Math.max(mx, q[1]);
                for (double[] q : v) {                                                  // sloupce B/s
                    double age = now - q[0]; if (age > 300000) continue;
                    float x = (float) (g.right - age / 300000.0 * g.width()), bw = Math.max(1.5f, g.width() / 300f);
                    float top = (float) (g.bottom - q[1] / mx * (g.height() - 4 * d));
                    p.setColor(q[3] > 0 ? 0xFF66BB6A : 0xFFE53935);
                    c.drawRect(x - bw, q[3] > 0 ? top : g.bottom - 4 * d, x, g.bottom, p);
                }
                text(c, String.format(Locale.US, "%.0f B/s", mx), g.left + 4 * d, g.top + 12 * d, 10, 0xFF90A4AE, false);
                int types = (int) lastV[4];                                              // cipy typu zprav
                float cx2 = x0, cy2 = g.bottom + 18 * d;
                t.setTextSize(11 * d);
                for (int i = 0; i < tn.length; i++) {
                    boolean on = (types & (1 << i)) != 0;
                    float tw = t.measureText(tn[i]) + 12 * d;
                    p.setColor(on ? 0xFF2E7D32 : 0xFF263238);
                    c.drawRoundRect(new RectF(cx2, cy2 - 13 * d, cx2 + tw, cy2 + 4 * d), 5 * d, 5 * d, p);
                    text(c, tn[i], cx2 + 6 * d, cy2, 11, on ? Color.WHITE : 0xFF607D8B, on);
                    cx2 += tw + 5 * d;
                }
                yy += rowH;
            }
            for (Src s : rv) {
                List<double[]> v; synchronized (s.corr) { v = new ArrayList<double[]>(s.corr); }
                double[] lastV = v.get(v.size() - 1);
                text(c, s.name + String.format(Locale.US, " · stáří korekcí %.1f s · %s", lastV[1], GnssSky.qualityName((int) lastV[2])), x0, yy + 12 * d, 12.5f,
                        lastV[1] < 5 ? 0xFFA5D6A7 : 0xFFFF8A65, true);
                RectF g = new RectF(x0, yy + 18 * d, x1, yy + 18 * d + ch);
                p.setStyle(Paint.Style.FILL); p.setColor(0xFF0E1419); c.drawRect(g, p);
                double mx = 10; for (double[] q : v) mx = Math.max(mx, Math.min(60, q[1]));
                p.setColor(0x33FF8A65); float y5 = (float) (g.bottom - 5 / mx * g.height()); c.drawRect(g.left, g.top, g.right, y5, p);   // nad 5 s = staré
                float px = Float.NaN, py = 0;
                for (double[] q : v) {
                    double age = now - q[0]; if (age > 300000) continue;
                    float x = (float) (g.right - age / 300000.0 * g.width()), yv = (float) (g.bottom - Math.min(q[1], mx) / mx * g.height());
                    p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xFF4FC3F7);
                    if (!Float.isNaN(px)) c.drawLine(px, py, x, yv, p);
                    p.setStyle(Paint.Style.FILL); p.setColor(fixCol(q[2], false));
                    c.drawRect(x - 1.5f * d, g.bottom - 5 * d, x + 1.5f * d, g.bottom, p);       // pas typu fixu
                    px = x; py = yv;
                }
                text(c, String.format(Locale.US, "%.0f s", mx), g.left + 4 * d, g.top + 12 * d, 10, 0xFF90A4AE, false);
                text(c, "modře stáří korekcí, dole typ fixu (zelená FIX, oranžová FLOAT)", x0, g.bottom + 18 * d, 10.5f, 0xFF90A4AE, false);
                yy += rowH;
            }
            if (link) text(c, String.format(Locale.US, "Telefon (NTRIP/TCP): %d B, %d rámců, %d chyb CRC%s", rtk.bytes, rtk.frames, rtk.crcErr, rtk.stationId >= 0 ? " · stanice " + rtk.stationId : ""), x0, yy + 12 * d, 12, 0xFFCFD8DC, false);
            return r.bottom + m;
        }

        /** Jede RTK? Jedna veta a co s tim. */
        float checkCard(Canvas c, float y) {
            Src b = null, rv = null;
            for (Src s : srcs) {
                if (!s.node || s.tlm == null) continue;
                if (s.base) { if (b == null || s.tlmAge < b.tlmAge) b = s; }
                else if (s.tlm.has("corr") || s.chip.toUpperCase(Locale.ROOT).contains("LC29")) { if (rv == null || s.tlmAge < rv.tlmAge) rv = s; }
            }
            if (b == null && rv == null) return y;
            RtkCheck.In in = new RtkCheck.In();
            in.base = b != null && b.tlmAge < 10000; in.rover = rv != null && rv.tlmAge < 10000;
            if (in.base) { in.rtcm = b.rtkAlive || b.rtkMode < 0; in.svin = b.svinSt == 1; in.pos = b.rtcmPos && !(b.svinSt == 1 && b.rtkMode != 2); in.baseStrong = strong(b); }
            if (in.rover) {
                in.q = rv.q; in.sats = rv.used; in.roverStrong = strong(rv);
                in.ver = rv.tlm.optString("ver", "");
                if (in.base && rv.sats != null && b.sats != null && !rv.sats.isEmpty() && !b.sats.isEmpty()) {
                    java.util.HashSet<String> k = new java.util.HashSet<String>(), k2 = new java.util.HashSet<String>();
                    for (GnssSky.Sv q : b.sats) if (q.cn0 >= 35) k.add(q.sys + q.id + q.band);
                    for (GnssSky.Sv q : rv.sats) if (q.cn0 >= 35 && k.contains(q.sys + q.id + q.band)) k2.add(q.sys + q.id);
                    in.common = k2.size();
                }
                JSONObject cr = rv.tlm.optJSONObject("corr");
                if (cr != null) { in.corrAge = cr.optInt("age", -1); in.src = cr.optString("src"); }
            }
            int[] lv = new int[1];
            List<String> o = RtkCheck.run(in, lv), l = new ArrayList<String>();
            float m = 10 * d, w = getWidth() - 2 * m - 24 * d;
            List<String> hd = wrap(o.get(0), w - 20 * d, 15);
            for (int i = 1; i < o.size(); i++) l.addAll(wrap(o.get(i), w, 12.5f));
            RectF r = new RectF(m, y, getWidth() - m, y + (16 + hd.size() * 20 + l.size() * 18) * d);
            card(c, r);
            int col = lv[0] == RtkCheck.OK ? 0xFF66BB6A : lv[0] == RtkCheck.WAIT ? 0xFFFFCA28 : 0xFFFF7043;
            p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawCircle(r.left + 18 * d, r.top + 17 * d, 6 * d, p);
            float ty = r.top + 22 * d;
            for (String s : hd) { text(c, s, r.left + 32 * d, ty, 15, Color.WHITE, true); ty += 20 * d; }
            for (String s : l) { text(c, s, r.left + 12 * d, ty, 12.5f, 0xFFCFD8DC, false); ty += 18 * d; }
            return r.bottom + m;
        }

        /** Ruzne druzice s dobrym signalem (>= 35 dB-Hz); -1 = prijimac druzice nehlasi. */
        int strong(Src s) {
            if (s.sats == null || s.sats.isEmpty()) return -1;
            java.util.HashSet<String> k = new java.util.HashSet<String>();
            for (GnssSky.Sv q : s.sats) if (q.cn0 >= 35) k.add(q.sys + q.id);
            return k.size();
        }

        float rtkPanel(Canvas c) {
            int W = getWidth();
            float m = 10 * d, y = checkCard(c, m);
            // stav RTK zdroju
            boolean narrow = W < 620 * d;
            float col2 = narrow ? 30 * d : Math.min(260 * d, W * 0.42f), cw2 = W - 2 * m - col2 - 16 * d;
            List<List<String>> rows = new ArrayList<List<String>>();
            for (Src s : srcs) rows.add(wrap((s.base && s.q <= 0 ? status(s) : s.q < 0 ? "–" : GnssSky.qualityName(s.q)) + (Double.isNaN(s.age) ? "" : String.format(Locale.US, " · korekce %.1f s", s.age))
                    + (s.ref.length() > 0 ? " · základna " + s.ref : "") + (Double.isNaN(s.hdop) ? "" : String.format(Locale.US, " · HDOP %.1f", s.hdop))
                    + (Double.isNaN(s.acc) ? "" : " · ±" + fm(s.acc)), cw2, 12));
            float h1 = 40 * d;
            for (List<String> rw : rows) h1 += (rw.size() + (narrow ? 1 : 0)) * 17 * d + 3 * d;
            RectF r = new RectF(m, y, W - m, y + h1);
            card(c, r);
            text(c, "Stav RTK zdrojů polohy", r.left + 12 * d, r.top + 22 * d, 15, Color.WHITE, true);
            float ry = r.top + 44 * d;
            for (int i = 0; i < srcs.size(); i++) {
                Src s = srcs.get(i);
                p.setStyle(Paint.Style.FILL); p.setColor(s.base && s.q <= 0 ? (s.rtkAlive ? 0xFFBA68C8 : 0xFFE53935) : qCol(s.q)); c.drawCircle(r.left + 18 * d, ry - 4 * d, 5 * d, p);
                text(c, s.name, r.left + 30 * d, ry, 12.5f, Color.WHITE, false);
                if (narrow) ry += 17 * d;
                for (String w2 : rows.get(i)) { text(c, w2, r.left + col2, ry, 12, 0xFFCFD8DC, false); ry += 17 * d; }
                ry += 3 * d;
            }
            y = r.bottom + m;
            y = corrPanel(c, y);
            // tlacitka
            String[] bl = { "NASTAVENÍ", rtk.running ? "ODPOJIT" : "PŘIPOJIT", "BODY", "SURVEY-IN", "POLOHA", "STAV", "ULOŽIT", "PŘÍKAZ" };
            Runnable[] ba = {
                    new Runnable() { public void run() { rtkSettings(); } },
                    new Runnable() { public void run() { if (rtk.running) rtk.stop(); else { if (rtk.host.length() == 0) { rtkSettings(); return; } rtk.start(); } } },
                    new Runnable() { public void run() { mountpoints(); } },
                    new Runnable() { public void run() { surveyIn(); } },
                    new Runnable() { public void run() { fixedPos(); } },
                    new Runnable() { public void run() { baseCmd("PQTMCFGSVIN,R"); baseCmd("PQTMVERNO"); } },
                    new Runnable() { public void run() { baseCmd("PQTMSAVEPAR"); } },
                    new Runnable() { public void run() { cmdMenu(); } } };
            float bw = Math.min(120 * d, (W - 2 * m - 7 * 6 * d) / 4), bh = 40 * d;
            int perRow = Math.max(1, (int) ((W - 2 * m + 6 * d) / (bw + 6 * d)));
            for (int i = 0; i < bl.length; i++) {
                float bx = m + (i % perRow) * (bw + 6 * d), by = y + (i / perRow) * (bh + 6 * d);
                button(c, new RectF(bx, by, bx + bw, by + bh), bl[i], i == 1 ? (rtk.running ? 0xCCB71C1C : 0xCC2E7D32) : i >= 3 ? 0xCC37474F : 0xCC1B242C, ba[i]);
            }
            y += ((bl.length + perRow - 1) / perRow) * (bh + 6 * d) + 4 * d;
            // spojeni a data
            List<String> ln = new ArrayList<String>();
            ln.add((rtk.ntrip ? "NTRIP " + rtk.host + ":" + rtk.port + "/" + (rtk.mount.length() > 0 ? rtk.mount : "?") : "TCP základna " + rtk.host + ":" + rtk.port) + " · " + rtk.status);
            if (rtk.connected) ln.add(String.format(Locale.US, "data %.0f B/s · celkem %.1f kB · rámců %d · chyb CRC %d · připojeno %s",
                    rtk.bps(), rtk.bytes / 1024.0, rtk.frames, rtk.crcErr, dur(System.currentTimeMillis() - rtk.connectedAt)));
            if (rtk.connected && System.currentTimeMillis() - rtk.lastDataAt > 5000) ln.add("POZOR: " + (System.currentTimeMillis() - rtk.lastDataAt) / 1000 + " s bez dat");
            ln.add("přeposílání do roveru: " + (rtk.fwdHost.length() == 0 ? "vypnuto (Nastavení)" : (rtk.fwdStatus.length() > 0 ? rtk.fwdStatus : (rtk.fwdUdp ? "UDP " : "TCP ") + rtk.fwdHost + ":" + rtk.fwdPort)
                    + String.format(Locale.US, " · %.1f kB", rtk.fwdBytes / 1024.0) + (rtk.fwdErr > 0 ? " · chyb " + rtk.fwdErr : "")));
            for (Src sr : srcs) {                                                     // rover s korekcemi primo ze zakladny (ESP-NOW)
                JSONObject cr = sr.node && sr.tlm != null ? sr.tlm.optJSONObject("corr") : null;
                if (cr != null) ln.add(sr.name + ": " + corrLine(cr) + (cr.optInt("age", -1) >= 0 && cr.optInt("age") < 5 ? " – přeposílání z telefonu není potřeba" : ""));
            }
            if (rtk.ntrip && !Double.isNaN(rtk.ggaLat)) ln.add(String.format(Locale.US, "poloha pro caster (GGA, VRS): %.5f, %.5f", rtk.ggaLat, rtk.ggaLon));
            if (!Double.isNaN(rtk.baseLat)) {
                String dd = "";
                if (!Double.isNaN(me.lat)) dd += String.format(Locale.US, " · ode mě %.2f km", cz.maros.phonemodule.RoutePlan.distM(me.lat, me.lon, rtk.baseLat, rtk.baseLon) / 1000);
                for (Src s : srcs) if (!s.local && !Double.isNaN(s.lat)) dd += String.format(Locale.US, " · %s %.2f km", s.name, cz.maros.phonemodule.RoutePlan.distM(s.lat, s.lon, rtk.baseLat, rtk.baseLon) / 1000);
                ln.add(String.format(Locale.US, "základna ID %d: %.7f, %.7f, výška %.2f m (elipsoid)%s", rtk.stationId, rtk.baseLat, rtk.baseLon, rtk.baseH,
                        Double.isNaN(rtk.antH) ? "" : String.format(Locale.US, ", anténa %.3f m", rtk.antH)));
                if (dd.length() > 0) ln.add("vzdálenost" + dd.substring(2) + " (do ~10 km cm přesnost, dál horší)");
            }
            Map<String, int[]> bs = rtk.baseSats();
            if (!bs.isEmpty()) {
                StringBuilder sb = new StringBuilder("satelity základny: ");
                for (Map.Entry<String, int[]> e : bs.entrySet()) {
                    sb.append(e.getKey()).append(' ').append(e.getValue()[0]).append(" (");
                    boolean first = true;
                    for (int b = 0; b < GnssSky.BANDS.length; b++) if ((e.getValue()[1] & (1 << b)) != 0) { if (!first) sb.append('+'); sb.append(GnssSky.BANDS[b].split("/")[0]); first = false; }
                    sb.append(", MSM").append(e.getValue()[2]).append(")  ");
                }
                ln.add(sb.toString());
            }
            if (rtk.svinStatus >= 0) {
                String[] sn = { "neplatný", "probíhá", "hotovo" };
                double[] g = rtk.svinX != 0 ? RtkLink.ecefToGeo(rtk.svinX, rtk.svinY, rtk.svinZ) : null;
                ln.add(String.format(Locale.US, "survey-in: %s · %d/%d s · přesnost %s%s", rtk.svinStatus >= 0 && rtk.svinStatus <= 2 ? sn[rtk.svinStatus] : "?", rtk.svinObs, rtk.svinDur,
                        Double.isNaN(rtk.svinAcc) ? "–" : String.format(Locale.US, "%.2f m", rtk.svinAcc), g != null ? String.format(Locale.US, " · %.7f, %.7f, %.2f m", g[0], g[1], g[2]) : ""));
            }
            if (rtk.cfgSvin.length() > 0) {
                String[] f = rtk.cfgSvin.split(",");
                String md = f.length > 2 ? f[2] : "?";
                ln.add("nastavení základny: " + ("1".equals(md) ? "survey-in" + (f.length > 4 ? ", " + f[3] + " s, " + f[4] + " m" : "")
                        : "2".equals(md) ? "pevná poloha" + (f.length > 7 ? " X " + f[5] + " Y " + f[6] + " Z " + f[7] : "") : "0".equals(md) ? "vypnuto (rover)" : rtk.cfgSvin));
            }
            if (rtk.version.length() > 0) ln.add("firmware: " + rtk.version);
            List<String> wl = new ArrayList<String>();
            for (String s0 : ln) for (String w2 : wrap(s0, W - 2 * m - 24 * d, 12)) wl.add((s0.startsWith("POZOR") ? "!" : " ") + w2);
            float h2 = 34 * d + wl.size() * 17 * d;
            r = new RectF(m, y, W - m, y + h2);
            card(c, r);
            text(c, "Korekce RTK", r.left + 12 * d, r.top + 22 * d, 15, Color.WHITE, true);
            for (int i = 0; i < wl.size(); i++) text(c, wl.get(i).substring(1), r.left + 12 * d, r.top + (42 + i * 17) * d, 12, wl.get(i).charAt(0) == '!' ? 0xFFFF8A65 : 0xFFCFD8DC, false);
            y = r.bottom + m;
            // zakladny a rovery pres Wi-Fi (uzly GNSS)
            for (final Src s : srcs) {
                if (!s.node || s.tlm == null) continue;
                JSONObject rk = s.tlm.optJSONObject("rtk");
                boolean base = rk != null && (rk.has("mode") || rk.has("alive"));
                if (!base && s.q < 4 && !s.chip.toUpperCase(Locale.ROOT).contains("LC29")) continue;
                List<String> l2 = new ArrayList<String>();
                if (base) {
                    String[] mn = { "rover", "survey-in", "pevná poloha" };
                    int md = rk.optInt("mode", -1);
                    l2.add((rk.optBoolean("alive") ? "RTCM teče" : "RTCM NETEČE") + String.format(Locale.US, " · %d rámců/s · %d B/s · typů %d · chyb CRC %d · zahozeno %d",
                            rk.optInt("fps"), rk.optInt("bps"), Integer.bitCount(rk.optInt("types")), rk.optInt("crc"), rk.optInt("drops")));
                    l2.add("režim: " + (md >= 0 && md < 3 ? mn[md] : "?") + (rk.optBoolean("pos") ? String.format(Locale.US, " · poloha %.7f, %.7f, %.2f m", rk.optDouble("lat"), rk.optDouble("lon"), rk.optDouble("alt")) : " · poloha zatím neznámá"));
                    if (rk.optString("autoMsg", "").length() > 0) l2.add("automatika: " + rk.optString("autoMsg") + (rk.optString("auto").equals("meri polohu") && rk.optDouble("svinAcc", 0) > 0 ? String.format(Locale.US, " (přesnost ±%.1f m)", rk.optDouble("svinAcc")) : ""));
                } else l2.add((s.q < 0 ? "–" : GnssSky.qualityName(s.q)) + (Double.isNaN(s.age) ? "" : String.format(Locale.US, " · korekce %.1f s", s.age)) + (s.ref.length() > 0 ? " · základna " + s.ref : ""));
                if (s.tlm.optString("txt", "").length() > 0) l2.add("odpověď: " + s.tlm.optString("txt"));
                if (s.err.length() > 0) l2.add(s.err);
                List<String> w3 = new ArrayList<String>();
                for (String s0 : l2) w3.addAll(wrap(s0, W - 2 * m - 24 * d, 12));
                String[] bb = { "STAV", "SURVEY-IN", "POLOHA", "ULOŽIT", "PŘÍKAZ" };
                float hh = 40 * d + w3.size() * 17 * d + (base ? buttonsH(W - 2 * m - 24 * d, bb) + 12 * d : 8 * d);
                r = new RectF(m, y, W - m, y + hh);
                card(c, r);
                text(c, (base ? "Základna přes Wi-Fi · " : "Rover přes Wi-Fi · ") + s.name, r.left + 12 * d, r.top + 22 * d, 15, Color.WHITE, true);
                float ly = r.top + 42 * d;
                for (String w2 : w3) { text(c, w2, r.left + 12 * d, ly, 12, w2.startsWith("RTCM NETEČE") || w2.startsWith("bez dat") ? 0xFFFF8A65 : 0xFFCFD8DC, false); ly += 17 * d; }
                if (base) {
                    buttons(c, r.left + 12 * d, ly - 4 * d, W - 2 * m - 24 * d, bb,
                            new int[] { 0xCC1B242C, 0xCC37474F, 0xCC37474F, 0xCC1B242C, 0xCC1B242C },
                            new Runnable[] {
                                    new Runnable() { public void run() { nodeCmd(s, "raw", "PQTMCFGSVIN,R"); } },
                                    new Runnable() { public void run() { surveyIn(); } },
                                    new Runnable() { public void run() { fixedPos(); } },
                                    new Runnable() { public void run() { nodeCmd(s, "raw", "PQTMSAVEPAR"); } },
                                    new Runnable() { public void run() { cmdMenu(); } } });
                }
                y = r.bottom + m;
            }
            // zpravy RTCM
            List<long[]> ms = rtk.messages();
            float h3 = 40 * d + Math.max(1, ms.size()) * 17 * d;
            r = new RectF(m, y, W - m, y + h3);
            card(c, r);
            text(c, "Zprávy RTCM 3", r.left + 12 * d, r.top + 22 * d, 15, Color.WHITE, true);
            if (ms.isEmpty()) text(c, rtk.running ? "zatím žádné" : "připoj zdroj korekcí", r.left + 12 * d, r.top + 42 * d, 12, 0xFF607D8B, false);
            for (int i = 0; i < ms.size(); i++) {
                long[] q = ms.get(i);
                float yy = r.top + (42 + i * 17) * d;
                text(c, String.valueOf(q[0]), r.left + 12 * d, yy, 12, Color.WHITE, true);
                text(c, RtkLink.msgName((int) q[0]), r.left + 60 * d, yy, 12, 0xFFCFD8DC, false);
                text(c, String.format(Locale.US, "%d× · %.1f Hz · před %.0f s", q[1], q[2] / 100.0, q[3] / 1000.0), narrow ? r.right - 150 * d : r.left + Math.max(280 * d, W * 0.45f), yy, 12, q[3] > 10000 ? 0xFFFF8A65 : 0xFF90A4AE, false);
            }
            y = r.bottom + m;
            // zaznam odpovedi zakladny
            List<String> lg = rtk.logCopy();
            float h4 = 40 * d + Math.max(1, lg.size()) * 15 * d;
            r = new RectF(m, y, W - m, y + h4);
            card(c, r);
            text(c, "Záznam (příkazy a odpovědi základny)", r.left + 12 * d, r.top + 22 * d, 15, Color.WHITE, true);
            if (lg.isEmpty()) text(c, "–", r.left + 12 * d, r.top + 42 * d, 12, 0xFF607D8B, false);
            for (int i = 0; i < lg.size(); i++) {
                String s0 = lg.get(lg.size() - 1 - i);
                t.setTextSize(11 * d);
                while (s0.length() > 10 && t.measureText(s0) > W - 2 * m - 24 * d) s0 = s0.substring(0, s0.length() - 2);
                text(c, s0, r.left + 12 * d, r.top + (42 + i * 15) * d, 11, s0.contains("! ") ? 0xFFFF8A65 : 0xFFB0BEC5, false);
            }
            y = r.bottom + m;
            List<String> nt = wrap("Příkazy základny jdou přes TCP most (UART↔TCP), jinak přes uzel GNSS na Wi-Fi (UDP 4217). Syntaxe podle Quectel LC29H(BS).", W - 2 * m, 10.5f);
            for (int i = 0; i < nt.size(); i++) text(c, nt.get(i), m, y + (10 + i * 14) * d, 10.5f, 0xFF607D8B, false);
            if (rtk.running) postInvalidateDelayed(1000);
            return y + (20 + nt.size() * 14) * d;
        }

        /** Vyska rady tlacitek (bez kresleni). */
        float buttonsH(float maxW, String[] l) { return buttons(null, 0, 0, maxW, l, null, null); }

        /** Rada tlacitek se zalamovanim (c == null jen meri); vraci y pod ni. */
        float buttons(Canvas c, float x0, float y, float maxW, String[] l, int[] fill, Runnable[] a) {
            float bh = 38 * d, gap = 6 * d, x = x0;
            t.setTextSize(12.5f * d); t.setTypeface(Typeface.DEFAULT_BOLD);
            for (int i = 0; i < l.length; i++) {
                if (l[i] == null) continue;
                float bw = Math.max(92 * d, t.measureText(l[i]) + 26 * d);
                if (x > x0 && x + bw > x0 + maxW) { x = x0; y += bh + gap; }
                if (c != null) button(c, new RectF(x, y, x + bw, y + bh), l[i], fill[i], a[i]);
                x += bw + gap;
            }
            return y + bh;
        }

        void pill(Canvas c, float x, float y, String s0, int bg, int fg) {
            t.setTextSize(11 * d); t.setTypeface(Typeface.DEFAULT_BOLD);
            RectF r = new RectF(x, y - 13 * d, x + t.measureText(s0) + 14 * d, y + 4 * d);
            p.setStyle(Paint.Style.FILL); p.setColor(bg); c.drawRoundRect(r, 8 * d, 8 * d, p);
            text(c, s0, x + 7 * d, y - 0.5f * d, 11, fg, true);
        }

        // ---------------------------------------------------------------- drift (velke okno)
        int driftSel, driftMin = 5;
        boolean driftLock, driftSplit;
        /** Zdroje v porovnání (jména); první je výchozí střed. Klepnutí přidá / odebere. */
        final java.util.LinkedHashSet<String> driftKeys = new java.util.LinkedHashSet<String>();
        final int[] DCOL = { 0xFF4FC3F7, 0xFFFFB74D, 0xFF81C784, 0xFFE57373, 0xFFBA68C8, 0xFFFFF176 };
        boolean live(Src s, long now) { return s.err.length() == 0 && s.at > 0 && now - s.at < 6000; }
        String ago(Src s, long now) { if (s.at <= 0) return "nikdy"; long a = (now - s.at) / 1000; return a < 60 ? a + " s" : a < 3600 ? a / 60 + " min" : a / 3600 + " h"; }

        /** Statistika jednoho zdroje pro porovnání (body okna, průměr, CEP, σ, posun za minutu). */
        final class DS { Src s; int col; List<double[]> h = new ArrayList<double[]>(); double la = Double.NaN, lo, al = Double.NaN, cep50 = Double.NaN, cep95 = Double.NaN, sE = Double.NaN, sN = Double.NaN, sU = Double.NaN, dr = Double.NaN, mx; int rtkPct = -1; }
        DS dstat(Src s, int col, long now) {
            DS o = new DS(); o.s = s; o.col = col;
            synchronized (s.hist) { for (double[] q : s.hist) if (now - q[0] <= driftMin * 60000L) o.h.add(q); }
            if (!s.local && s.q > 0) {                                       // jen aktuální typ fixu (RTK FIX se nemíchá s GPS)
                List<double[]> f = new ArrayList<double[]>();
                for (double[] q : o.h) if (q.length > 7 && (int) q[7] == s.q) f.add(q);
                if (f.size() >= 10) o.h = f;
            }
            int n = o.h.size(); if (n == 0) return o;
            double la = 0, lo = 0, al = 0; int na = 0, rtk = 0;
            for (double[] q : o.h) { la += q[1]; lo += q[2]; if (q.length > 8 && !Double.isNaN(q[8])) { al += q[8]; na++; } if (q.length > 7 && (int) q[7] == 4) rtk++; }
            o.la = la / n; o.lo = lo / n; o.al = na > 0 ? al / na : Double.NaN; o.rtkPct = s.local ? -1 : rtk * 100 / n;
            double ml = 111320 * Math.cos(Math.toRadians(o.la)), se = 0, sn = 0, su = 0; int nu = 0;
            double[] rad = new double[n];
            for (int i = 0; i < n; i++) {
                double[] q = o.h.get(i); double ee = (q[2] - o.lo) * ml, nn = (q[1] - o.la) * 111320;
                rad[i] = Math.hypot(ee, nn); o.mx = Math.max(o.mx, rad[i]); se += ee * ee; sn += nn * nn;
                if (q.length > 8 && !Double.isNaN(q[8]) && !Double.isNaN(o.al)) { su += (q[8] - o.al) * (q[8] - o.al); nu++; }
            }
            java.util.Arrays.sort(rad); o.cep50 = rad[n / 2]; o.cep95 = rad[Math.min(n - 1, (int) (n * 0.95))];
            if (n > 1) { o.sE = Math.sqrt(se / n); o.sN = Math.sqrt(sn / n); } if (nu > 1) o.sU = Math.sqrt(su / nu);
            List<double[]> last = new ArrayList<double[]>(); for (double[] q : o.h) if (now - q[0] < 60000) last.add(q);
            if (last.size() >= 8) {
                int k = last.size() / 4; double a1 = 0, b1 = 0, a2 = 0, b2 = 0;
                for (int i = 0; i < k; i++) { a1 += last.get(i)[1]; b1 += last.get(i)[2]; a2 += last.get(last.size() - 1 - i)[1]; b2 += last.get(last.size() - 1 - i)[2]; }
                double dt = (last.get(last.size() - 1)[0] - last.get(0)[0]) / 60000.0 * 0.75;
                if (dt >= 0.375) o.dr = Math.hypot((b2 - b1) / k * ml, (a2 - a1) / k * 111320) / dt;
            }
            return o;
        }
        /** Rozptyl jednoho nebo více zdrojů v jednom grafu kolem středu (la0, lo0); každý zdroj svou barvou, CEP95 kolem jeho průměru. */
        void scatterMulti(Canvas c, RectF r, List<DS> ds, double la0, double lo0, long now, String title) {
            card(c, r);
            RectF pr = new RectF(r.left + 8 * d, r.top + (title != null ? 24 * d : 8 * d), r.right - 8 * d, r.bottom - 8 * d);
            if (pr.height() < pr.width()) { float cxm = pr.centerX(); pr.left = cxm - pr.height() / 2; pr.right = cxm + pr.height() / 2; }
            if (title != null) text(c, title, r.left + 10 * d, r.top + 17 * d, 12, ds.size() == 1 ? ds.get(0).col : 0xFFCFD8DC, true);
            float cx = pr.centerX(), cy = pr.centerY();
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF263340);
            c.drawLine(pr.left, cy, pr.right, cy, p); c.drawLine(cx, pr.top, cx, pr.bottom, p);
            text(c, "S", cx + 4 * d, pr.top + 12 * d, 10, 0xFF78909C, true);
            double ml = 111320 * Math.cos(Math.toRadians(la0)), mx = 0.05;
            for (DS o : ds) for (double[] q : o.h) mx = Math.max(mx, Math.hypot((q[2] - lo0) * ml, (q[1] - la0) * 111320));
            double[] rings = { 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000 };
            double R = 1; for (double q : rings) { R = q; if (q >= mx * 1.1) break; }
            float k = (float) (pr.width() / 2 / R), lastL = -1e9f;
            p.setColor(0xFF2E3D4B);
            for (double q : rings) if (q <= R && q * k > 10 * d) { c.drawCircle(cx, cy, (float) (q * k), p); if (q * k - lastL > 26 * d) { text(c, fm(q), cx + (float) (q * k * 0.71f) + 3 * d, cy - (float) (q * k * 0.71f), 10, 0xFF78909C, false); lastL = (float) (q * k); } }
            for (DS o : ds) {
                p.setStyle(Paint.Style.FILL);
                for (double[] q : o.h) {
                    double age = (now - q[0]) / (driftMin * 60000.0);
                    p.setColor((((int) (230 * Math.max(0.25, 1 - age * 0.75))) << 24) | (o.col & 0xFFFFFF));
                    c.drawCircle(cx + (float) ((q[2] - lo0) * ml * k), cy - (float) ((q[1] - la0) * 111320 * k), 2.4f * d, p);
                }
                if (Double.isNaN(o.la)) continue;
                float mxp = cx + (float) ((o.lo - lo0) * ml * k), myp = cy - (float) ((o.la - la0) * 111320 * k);
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(o.col);
                c.drawLine(mxp - 7 * d, myp, mxp + 7 * d, myp, p); c.drawLine(mxp, myp - 7 * d, mxp, myp + 7 * d, p);       // průměr zdroje
                p.setStrokeWidth(1.5f * d); p.setPathEffect(new DashPathEffect(new float[] { 6 * d, 4 * d }, 0));
                c.drawCircle(mxp, myp, (float) Math.max(3 * d, o.cep95 * k), p); p.setPathEffect(null);
            }
            if (ds.size() == 1 && !ds.get(0).h.isEmpty()) text(c, "CEP95 " + fm(ds.get(0).cep95), pr.left + 2 * d, pr.bottom - 4 * d, 10, 0xFFFFCA28, false);
        }
        /** Porovnání více zdrojů: jeden společný graf nebo okno pro každý zdroj, časový průběh a tabulka. */
        float driftMulti(Canvas c, float y, List<Src> sel, long now) {
            final int W = getWidth(); float m = 10 * d, iw = W - 2 * m - 24 * d;
            List<DS> ds = new ArrayList<DS>();
            for (int i = 0; i < sel.size(); i++) ds.add(dstat(sel.get(i), DCOL[i % DCOL.length], now));
            DS ref = ds.get(0);
            for (DS o : ds) if (!Double.isNaN(o.la)) { if (Double.isNaN(ref.la)) ref = o; break; }
            final double la0 = driftLock && !Double.isNaN(lockLat) ? lockLat : ref.la, lo0 = driftLock && !Double.isNaN(lockLat) ? lockLon : ref.lo;
            if (Double.isNaN(la0)) { RectF r = new RectF(m, y, W - m, y + 60 * d); card(c, r); text(c, "Vybrané zdroje zatím nemají polohu v okně " + driftMin + " min", r.left + 12 * d, r.top + 34 * d, 13, 0xFF90A4AE, false); return r.bottom + m; }
            final DS rf = ref;
            lockAct = new Runnable() { public void run() { driftLock = !driftLock; if (driftLock) { lockLat = rf.la; lockLon = rf.lo; lockAlt = rf.al; } } };
            if (!driftSplit) {
                float side = Math.min(W - 2 * m, Math.max(260 * d, getHeight() * 0.55f));
                RectF r = new RectF(m + (W - 2 * m - side) / 2, y, m + (W - 2 * m - side) / 2 + side, y + side);
                scatterMulti(c, r, ds, la0, lo0, now, "Společný graf · střed: " + (driftLock ? "zamčený" : "průměr " + rf.s.name));
                y = r.bottom + m;
            } else {
                int cols = W / d > 700 ? 3 : 2; float gap = 8 * d, cw = (W - 2 * m - gap * (cols - 1)) / cols;
                for (int i = 0; i < ds.size(); i++) {
                    int row = i / cols, col = i % cols; DS o = ds.get(i);
                    RectF r = new RectF(m + col * (cw + gap), y + row * (cw + 20 * d + gap), m + col * (cw + gap) + cw, y + row * (cw + 20 * d + gap) + cw + 20 * d);
                    List<DS> one = new ArrayList<DS>(); one.add(o);
                    double cla = Double.isNaN(o.la) ? la0 : o.la, clo = Double.isNaN(o.la) ? lo0 : o.lo;
                    scatterMulti(c, r, one, cla, clo, now, (live(o.s, now) ? "● " : "○ ") + (o.s.name.length() > 20 ? o.s.name.substring(0, 19) + "…" : o.s.name));
                }
                y += ((ds.size() + cols - 1) / cols) * (cw + 20 * d + gap) + m - gap;
            }
            // časový průběh: vodorovná odchylka od vlastního průměru
            RectF r = new RectF(m, y, W - m, y + 150 * d); card(c, r);
            text(c, "Odchylka v čase (od průměru každého zdroje)", r.left + 12 * d, r.top + 20 * d, 12, 0xFFCFD8DC, true);
            RectF tr2 = new RectF(r.left + 12 * d, r.top + 30 * d, r.right - 12 * d, r.bottom - 20 * d);
            double ym = 0.02; for (DS o : ds) ym = Math.max(ym, o.mx); ym *= 1.1;
            long t0 = now - driftMin * 60000L;
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF263340); c.drawLine(tr2.left, tr2.bottom, tr2.right, tr2.bottom, p);
            for (DS o : ds) {
                if (o.h.size() < 2) continue;
                double ml = 111320 * Math.cos(Math.toRadians(o.la)); Path ph = new Path(); boolean f = true;
                for (double[] q : o.h) { float x = tr2.left + (float) ((q[0] - t0) / (driftMin * 60000.0)) * tr2.width(), yy = tr2.bottom - (float) (Math.hypot((q[2] - o.lo) * ml, (q[1] - o.la) * 111320) / ym) * tr2.height(); if (f) ph.moveTo(x, yy); else ph.lineTo(x, yy); f = false; }
                p.setColor(o.col); p.setStrokeWidth(1.6f * d); c.drawPath(ph, p);
            }
            text(c, fm(ym), tr2.left + 2 * d, tr2.top + 10 * d, 10, 0xFF78909C, false);
            text(c, "−" + driftMin + " min", tr2.left, r.bottom - 4 * d, 10, 0xFF78909C, false); text(c, "teď", tr2.right - 22 * d, r.bottom - 4 * d, 10, 0xFF78909C, false);
            y = r.bottom + m;
            // tabulka
            List<String[]> rows = new ArrayList<String[]>();
            double mlr = 111320 * Math.cos(Math.toRadians(la0));
            for (DS o : ds) {
                String off = Double.isNaN(o.la) ? "–" : fm(Math.hypot((o.lo - lo0) * mlr, (o.la - la0) * 111320));
                rows.add(new String[] { (live(o.s, now) ? "● " : "○ ") + o.s.name + (live(o.s, now) ? "" : " (data před " + ago(o.s, now) + ")"),
                        String.format(Locale.US, "bodů %d · CEP50 %s · CEP95 %s · σ v/s %s/%s · σ výška %s · posun %s · střed od reference %s%s",
                                o.h.size(), fm(o.cep50), fm(o.cep95), fm(o.sE), fm(o.sN), fm(o.sU), Double.isNaN(o.dr) ? "–" : fm(o.dr) + "/min", off, o.rtkPct >= 0 ? " · RTK FIX " + o.rtkPct + " %" : "") });
            }
            float hh = 34 * d; for (String[] q : rows) hh += 18 * d + wrap(q[1], iw - 14 * d, 11).size() * 15 * d + 6 * d;
            r = new RectF(m, y, W - m, y + hh); card(c, r);
            text(c, "Porovnání zdrojů", r.left + 12 * d, r.top + 22 * d, 15, Color.WHITE, true);
            float yy = r.top + 42 * d;
            for (int i = 0; i < rows.size(); i++) {
                p.setStyle(Paint.Style.FILL); p.setColor(ds.get(i).col); c.drawCircle(r.left + 18 * d, yy - 4 * d, 5 * d, p);
                text(c, rows.get(i)[0], r.left + 30 * d, yy, 12.5f, ds.get(i).col, true); yy += 16 * d;
                for (String q : wrap(rows.get(i)[1], iw - 14 * d, 11)) { text(c, q, r.left + 30 * d, yy, 11, 0xFFB0BEC5, false); yy += 15 * d; }
                yy += 6 * d;
            }
            return r.bottom + m;
        }
        Runnable lockAct;
        double lockLat = Double.NaN, lockLon, lockAlt;

        int fixCol(double q, boolean phone) {
            if (phone || Double.isNaN(q)) return 0xFF4FC3F7;
            switch ((int) q) {
                case 4: return 0xFF66BB6A;      // RTK FIX
                case 5: return 0xFFFFA726;      // RTK FLOAT
                case 2: return 0xFF42A5F5;      // DGPS
                case 1: return 0xFFB0BEC5;      // GPS
                case 7: return 0xFFBA68C8;      // zakladna (prumer survey-in)
                default: return 0xFFE53935;
            }
        }

        float driftPanel(Canvas c) {
            final int W = getWidth();
            float m = 10 * d, y = m, iw = W - 2 * m - 24 * d;
            final List<Src> ss = new ArrayList<Src>();
            for (Src q : srcs) ss.add(q);
            if (ss.isEmpty()) { text(c, "Žádný zdroj polohy", m, 40 * d, 14, Color.WHITE, true); return 60 * d; }
            final long now0 = System.currentTimeMillis();
            java.util.Iterator<String> ki = driftKeys.iterator();
            while (ki.hasNext()) { String kk = ki.next(); boolean ok = false; for (Src q : ss) if (q.name.equals(kk)) ok = true; if (!ok) ki.remove(); }
            if (driftKeys.isEmpty()) driftKeys.add(ss.get(Math.min(driftSel, ss.size() - 1)).name);
            final List<Src> sel = new ArrayList<Src>();
            for (String kk : driftKeys) for (Src q : ss) if (q.name.equals(kk)) { sel.add(q); break; }
            final Src s = sel.get(0);
            driftSel = Math.max(0, ss.indexOf(s));
            // vyber zdroje a okna
            String[] sl = new String[ss.size()];
            int[] sc = new int[ss.size()];
            Runnable[] sa = new Runnable[ss.size()];
            for (int i = 0; i < ss.size(); i++) {
                final int k = i;
                final Src q = ss.get(i); final boolean on = driftKeys.contains(q.name), lv = live(q, now0);
                int pos = 0; { int j = 0; for (String kk : driftKeys) { if (kk.equals(q.name)) pos = j; j++; } }
                String nm = q.name.length() > 20 ? q.name.substring(0, 19) + "…" : q.name;
                sl[i] = (on ? "✓ " : "") + (lv ? "● " : "○ ") + nm + (lv ? "" : " · " + ago(q, now0));
                sc[i] = on ? (driftKeys.size() > 1 ? (0xCC000000 | (DCOL[pos % DCOL.length] & 0x00FFFFFF)) : 0xCC1565C0) : lv ? 0xCC1B242C : 0x88101418;
                sa[i] = new Runnable() { public void run() {
                    if (driftKeys.contains(q.name)) { if (driftKeys.size() > 1) driftKeys.remove(q.name); }
                    else if (driftKeys.size() < DCOL.length) driftKeys.add(q.name);
                    driftLock = false;
                } };
            }
            String[] wl = { "1 min", "5 min", "10 min", "30 min", driftLock ? "STŘED: ZAMČENÝ" : "STŘED: PRŮMĚR", sel.size() > 1 ? (driftSplit ? "OKNA: ZVLÁŠŤ" : "OKNA: SPOLEČNĚ") : null };
            final int[] wm = { 1, 5, 10, 30 };
            int[] wc = new int[6];
            Runnable[] wa = new Runnable[6];
            wc[5] = driftSplit ? 0xCC00695C : 0xCC1B242C; wa[5] = new Runnable() { public void run() { driftSplit = !driftSplit; } };
            for (int i = 0; i < 4; i++) { final int k = wm[i]; wc[i] = driftMin == k ? 0xCC1565C0 : 0xCC1B242C; wa[i] = new Runnable() { public void run() { driftMin = k; } }; }
            wc[4] = driftLock ? 0xCC6A1B9A : 0xCC1B242C;
            float hh = 52 * d + buttonsH(iw, sl) + buttonsH(iw, wl) + 16 * d;
            RectF r = new RectF(m, y, W - m, y + hh);
            card(c, r);
            text(c, "Drift polohy", r.left + 12 * d, r.top + 24 * d, 15, Color.WHITE, true);
            text(c, "Klepnutím přidáš / odebereš zdroj z porovnání (až 6) · ● data chodí · ○ odpojeno", r.left + 12 * d, r.top + 42 * d, 10.5f, 0xFF90A4AE, false);
            float yy = r.top + 52 * d;
            buttons(c, r.left + 12 * d, yy, iw, sl, sc, sa);
            yy += buttonsH(iw, sl) + 6 * d;
            if (sel.size() > 1) {                                                  // porovnání více zdrojů
                wa[4] = new Runnable() { public void run() { if (lockAct != null) lockAct.run(); } };
                buttons(c, r.left + 12 * d, yy, iw, wl, wc, wa);
                return driftMulti(c, r.bottom + m, sel, now0);
            }
            // data okna
            List<double[]> h2 = new ArrayList<double[]>();
            long now = System.currentTimeMillis();
            synchronized (s.hist) { for (double[] q : s.hist) if (now - q[0] <= driftMin * 60000L) h2.add(q); }
            // statistika z aktualniho typu fixu (RTK FIX se nemicha s puvodni GPS pred chycenim korekci)
            String statNote = "";
            if (!s.local && s.q > 0) {
                int same = 0;
                for (double[] q : h2) if (q.length > 7 && (int) q[7] == s.q) same++;
                if (same >= 10 && same < h2.size()) {
                    List<double[]> f = new ArrayList<double[]>();
                    for (double[] q : h2) if (q.length > 7 && (int) q[7] == s.q) f.add(q);
                    statNote = " (jen " + GnssSky.qualityName(s.q) + ", " + (h2.size() - same) + " bodů jiného fixu skryto)";
                    h2 = f;
                }
            }
            final double[] mean = new double[3];
            int na = 0;
            for (double[] q : h2) { mean[0] += q[1]; mean[1] += q[2]; if (q.length > 8 && !Double.isNaN(q[8])) { mean[2] += q[8]; na++; } }
            if (!h2.isEmpty()) { mean[0] /= h2.size(); mean[1] /= h2.size(); mean[2] = na > 0 ? mean[2] / na : Double.NaN; }
            wa[4] = new Runnable() { public void run() {
                driftLock = !driftLock;
                if (driftLock) { lockLat = mean[0]; lockLon = mean[1]; lockAlt = mean[2]; }
            } };
            buttons(c, r.left + 12 * d, yy, iw, wl, wc, wa);
            y = r.bottom + m;
            double la0 = driftLock && !Double.isNaN(lockLat) ? lockLat : mean[0], lo0 = driftLock && !Double.isNaN(lockLat) ? lockLon : mean[1];
            double al0 = driftLock && !Double.isNaN(lockLat) ? lockAlt : mean[2];
            double ml = 111320 * Math.cos(Math.toRadians(Double.isNaN(la0) ? 50 : la0));
            int n = h2.size();
            double[] e = new double[n], nn = new double[n], u = new double[n], rad = new double[n];
            double mx = 0, se = 0, sn = 0, su = 0; int nu = 0;
            int[] qn = new int[8];
            for (int i = 0; i < n; i++) {
                double[] q = h2.get(i);
                e[i] = (q[2] - lo0) * ml; nn[i] = (q[1] - la0) * 111320;
                u[i] = q.length > 8 && !Double.isNaN(q[8]) && !Double.isNaN(al0) ? q[8] - al0 : Double.NaN;
                rad[i] = Math.hypot(e[i], nn[i]); mx = Math.max(mx, rad[i]);
                se += e[i] * e[i]; sn += nn[i] * nn[i];
                if (!Double.isNaN(u[i])) { su += u[i] * u[i]; nu++; }
                int qq = q.length > 7 && !Double.isNaN(q[7]) ? (int) Math.max(0, Math.min(7, q[7])) : 7;
                qn[qq]++;
            }
            double[] so = rad.clone(); java.util.Arrays.sort(so);
            double cep50 = n > 0 ? so[n / 2] : Double.NaN, cep95 = n > 0 ? so[Math.min(n - 1, (int) (n * 0.95))] : Double.NaN;
            double sE = n > 1 ? Math.sqrt(se / n) : Double.NaN, sN = n > 1 ? Math.sqrt(sn / n) : Double.NaN, sU = nu > 1 ? Math.sqrt(su / nu) : Double.NaN;
            double drms2 = n > 1 ? 2 * Math.sqrt(sE * sE + sN * sN) : Double.NaN;
            // posun za minutu (regrese prvni/posledni ctvrtiny posledni minuty)
            double dr = Double.NaN, dAz = 0;
            List<Integer> lastI = new ArrayList<Integer>();
            for (int i = 0; i < n; i++) if (now - h2.get(i)[0] < 60000) lastI.add(i);
            if (lastI.size() >= 8) {
                int k = lastI.size() / 4;
                double e1 = 0, n1 = 0, e2 = 0, n2 = 0;
                for (int i = 0; i < k; i++) { e1 += e[lastI.get(i)]; n1 += nn[lastI.get(i)]; e2 += e[lastI.get(lastI.size() - 1 - i)]; n2 += nn[lastI.get(lastI.size() - 1 - i)]; }
                double dt = (h2.get(lastI.get(lastI.size() - 1))[0] - h2.get(lastI.get(0))[0]) / 60000.0 * 0.75;
                if (dt >= 0.375) dr = Math.hypot((e2 - e1) / k, (n2 - n1) / k) / dt;   // aspon 30 s dat, jinak nesmysl (start)
                dAz = Math.atan2((e2 - e1) / k, (n2 - n1) / k);
            }
            // velky graf rozptylu
            float side = Math.min(W - 2 * m, Math.max(260 * d, getHeight() * 0.55f));
            r = new RectF(m + (W - 2 * m - side) / 2, y, m + (W - 2 * m - side) / 2 + side, y + side);
            card(c, r);
            RectF pr = new RectF(r.left + 8 * d, r.top + 8 * d, r.right - 8 * d, r.bottom - 8 * d);
            float cx = pr.centerX(), cy = pr.centerY();
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF263340);
            c.drawLine(pr.left, cy, pr.right, cy, p); c.drawLine(cx, pr.top, cx, pr.bottom, p);
            text(c, "S", cx + 4 * d, pr.top + 12 * d, 10, 0xFF78909C, true); text(c, "V", pr.right - 12 * d, cy - 4 * d, 10, 0xFF78909C, true);
            if (n < 2) { for (String q : wrap(explain(s, Double.NaN, Double.NaN, n)[2], pr.width() - 20 * d, 13)) { text(c, q, pr.left + 10 * d, cy - 8 * d, 13, 0xFF90A4AE, false); cy += 18 * d; } cy = pr.centerY(); }
            else {
                double[] rings = { 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500 };
                double R = 1; for (double q : rings) { R = q; if (q >= mx * 1.1) break; }
                float k = (float) (pr.width() / 2 / R);
                p.setColor(0xFF2E3D4B);
                float lastL = -1e9f;
                for (double q : rings) if (q <= R && q * k > 10 * d) {
                    c.drawCircle(cx, cy, (float) (q * k), p);
                    if (q * k - lastL > 26 * d) { text(c, fm(q), cx + (float) (q * k * 0.71f) + 3 * d, cy - (float) (q * k * 0.71f), 10, 0xFF78909C, false); lastL = (float) (q * k); }
                }
                Path tr = new Path();
                for (int i = 0; i < n; i++) { float px = cx + (float) (e[i] * k), py = cy - (float) (nn[i] * k); if (i == 0) tr.moveTo(px, py); else tr.lineTo(px, py); }
                p.setColor(0x334FC3F7); p.setStrokeWidth(1); c.drawPath(tr, p);
                p.setStyle(Paint.Style.FILL);
                for (int i = 0; i < n; i++) {
                    double[] q = h2.get(i);
                    int col = fixCol(q.length > 7 ? q[7] : Double.NaN, s.local);
                    double age = (now - q[0]) / (driftMin * 60000.0);
                    p.setColor((((int) (255 * Math.max(0.3, 1 - age * 0.7))) << 24) | (col & 0xFFFFFF));
                    c.drawCircle(cx + (float) (e[i] * k), cy - (float) (nn[i] * k), 2.6f * d, p);
                }
                p.setColor(Color.WHITE); c.drawCircle(cx + (float) (e[n - 1] * k), cy - (float) (nn[n - 1] * k), 5 * d, p);
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.6f * d);
                p.setPathEffect(new DashPathEffect(new float[] { 6 * d, 4 * d }, 0));
                p.setColor(0xCCE53935); c.drawCircle(cx, cy, (float) (cep50 * k), p);
                p.setColor(0xCCFFB300); c.drawCircle(cx, cy, (float) (cep95 * k), p);
                p.setPathEffect(null);
                if (!Double.isNaN(dr) && dr * k > 4 * d) {                       // sipka posunu za minutu
                    float ax = cx + (float) (e[n - 1] * k), ay = cy - (float) (nn[n - 1] * k), L = (float) Math.min(pr.width() / 3, dr * k);
                    float bx = ax + (float) Math.sin(dAz) * L, by = ay - (float) Math.cos(dAz) * L;
                    p.setColor(0xFFE040FB); p.setStrokeWidth(2.2f * d); c.drawLine(ax, ay, bx, by, p);
                }
                text(c, "--- CEP50", pr.left + 4 * d, pr.bottom - 20 * d, 10, 0xFFE57373, false);
                text(c, "--- CEP95", pr.left + 4 * d, pr.bottom - 6 * d, 10, 0xFFFFCA28, false);
            }
            y = r.bottom + m;
            // casovy graf: vodorovna odchylka a vyska, pod nim pas typu fixu
            r = new RectF(m, y, W - m, y + 150 * d);
            card(c, r);
            text(c, "Odchylka v čase (modře vodorovná, zeleně výška)", r.left + 12 * d, r.top + 20 * d, 12, 0xFFCFD8DC, true);
            RectF tr2 = new RectF(r.left + 12 * d, r.top + 30 * d, r.right - 12 * d, r.bottom - 22 * d);
            if (n >= 2) {
                double ym = Math.max(0.02, mx);
                for (double q : u) if (!Double.isNaN(q)) ym = Math.max(ym, Math.abs(q));
                ym *= 1.1;
                long t0 = now - driftMin * 60000L;
                float zy = tr2.centerY();
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xFF263340); c.drawLine(tr2.left, zy, tr2.right, zy, p);
                Path ph = new Path(), pu = new Path(); boolean pu0 = false;
                for (int i = 0; i < n; i++) {
                    float x = tr2.left + (float) ((h2.get(i)[0] - t0) / (driftMin * 60000.0)) * tr2.width();
                    float yh = zy - (float) (rad[i] / ym) * tr2.height() / 2;
                    if (i == 0) ph.moveTo(x, yh); else ph.lineTo(x, yh);
                    if (!Double.isNaN(u[i])) { float yu = zy - (float) (u[i] / ym) * tr2.height() / 2; if (!pu0) pu.moveTo(x, yu); else pu.lineTo(x, yu); pu0 = true; }
                    p.setStyle(Paint.Style.FILL); p.setColor(fixCol(h2.get(i).length > 7 ? h2.get(i)[7] : Double.NaN, s.local));
                    c.drawRect(x - 1.5f * d, tr2.bottom + 6 * d, x + 1.5f * d, tr2.bottom + 12 * d, p);
                    p.setStyle(Paint.Style.STROKE);
                }
                p.setStrokeWidth(1.6f * d); p.setColor(0xFF4FC3F7); c.drawPath(ph, p);
                p.setColor(0xFF81C784); c.drawPath(pu, p);
                text(c, "±" + fm(ym), tr2.left + 2 * d, tr2.top + 10 * d, 10, 0xFF78909C, false);
                text(c, "−" + driftMin + " min", tr2.left, r.bottom - 4 * d, 10, 0xFF78909C, false);
                text(c, "teď", tr2.right - 22 * d, r.bottom - 4 * d, 10, 0xFF78909C, false);
            }
            y = r.bottom + m;
            // cisla + jednoduche vysvetleni
            List<String> ln = new ArrayList<String>();
            if (s.base) ln.add("STAV ZÁKLADNY: " + (s.svinSt == 1 ? String.format(Locale.US, "SURVEY-IN (měří svou polohu) %d/%d s", s.svinObs, s.svinDur)
                    : s.svinSt == 2 || s.rtkMode == 2 ? "FIX – pevná poloha (survey-in hotový)" : s.rtkMode == 1 ? "SURVEY-IN" : "neznámý")
                    + (Double.isNaN(s.svinAcc) ? "" : " · přesnost ±" + fm(s.svinAcc))
                    + (Double.isNaN(s.lat) ? " · poloha zatím není" : String.format(Locale.US, " · poloha %.7f, %.7f%s", s.lat, s.lon, Double.isNaN(s.alt) ? "" : String.format(Locale.US, ", %.2f m (elipsoid)", s.alt))));
            ln.add(String.format(Locale.US, "Bodů %d · CEP50 %s · CEP95 %s · 2DRMS %s · max %s", n, fm(cep50), fm(cep95), fm(drms2), fm(mx)) + statNote);
            ln.add("σ východ " + fm(sE) + " · σ sever " + fm(sN) + " · σ výška " + fm(sU) + " · posun " + (Double.isNaN(dr) ? "–" : fm(dr) + "/min"));
            StringBuilder fx = new StringBuilder("Čas ve fixu: ");
            String[] qnm = { "bez fixu", "GPS", "DGPS", "PPS", "RTK FIX", "RTK FLOAT", "odhad", s.local ? "telefon" : s.base ? "základna (survey-in)" : "?" };
            for (int i = 0; i < 8; i++) if (qn[i] > 0) fx.append(qnm[i]).append(String.format(Locale.US, " %d %% · ", qn[i] * 100 / Math.max(1, n)));
            ln.add(fx.toString().replaceAll(" · $", ""));
            String[] ex = explain(s, cep95, dr, n);
            List<String> wl2 = new ArrayList<String>();
            for (String q : ln) wl2.addAll(wrap(q, iw, 11.5f));
            List<String> wx = wrap(ex[1], iw, 12.5f);
            hh = 30 * d + wl2.size() * 16 * d + 30 * d + wx.size() * 17 * d + 10 * d;
            r = new RectF(m, y, W - m, y + hh);
            card(c, r);
            text(c, "Co to znamená", r.left + 12 * d, r.top + 22 * d, 15, Color.WHITE, true);
            yy = r.top + 42 * d;
            for (String q : wl2) { text(c, q, r.left + 12 * d, yy, 11.5f, 0xFFB0BEC5, false); yy += 16 * d; }
            yy += 10 * d;
            p.setStyle(Paint.Style.FILL); p.setColor((int) Long.parseLong(ex[0], 16)); c.drawCircle(r.left + 18 * d, yy - 4 * d, 6 * d, p);
            text(c, ex[2], r.left + 30 * d, yy, 13, Color.WHITE, true);
            yy += 18 * d;
            for (String q : wx) { text(c, q, r.left + 12 * d, yy, 12.5f, 0xFFE0E0E0, false); yy += 17 * d; }
            return r.bottom + m;
        }

        /** A-GNSS jednou vetou pro cloveka. */
        String agnssSimple(Src s, JSONObject tl, JSONObject ag) {
            if (s.tlmAge > 5000) return "Uzel se neozval " + s.tlmAge / 1000 + " s – zkontroluj napájení a Wi-Fi. Asistence se pošle, až se ozve.";
            boolean fix = tl.optBoolean("fix");
            long la = ag.optLong("lastAidAgo", -1), tb = tl.optLong("ttffBoot");
            if (fix) return "Má polohu (" + GnssSky.qualityName(Math.max(1, tl.optInt("q", 1))) + "), asistence teď nic nedělá." + (tb > 0 ? String.format(Locale.US, " Po zapnutí našel polohu za %.0f s", tb / 1000.0) + (tb < 15000 ? " – asistence pomohla." : ".") : "");
            if (la >= 0 && la < 300000) return "Hledá satelity. Před " + dur(la) + " dostal přesný čas a přibližnou polohu – to zkracuje hledání na asi 5–15 s pod volným nebem. Když hledá déle než 2 min, je anténa zakrytá nebo uvnitř.";
            return "Hledá satelity bez asistence (studený start 30–60 s i víc). Zapni AUTO v Automatice A-GNSS výš, nebo pošli čas a polohu ručně.";
        }

        /** Jednoduche vysvetleni stavu polohy: {barva ARGB hex, text, nadpis}. */
        String[] explain(Src s, double cep95, double dr, int n) {
            if (s.err.length() > 0 && !s.local) return new String[] { "FFE53935", "Zdroj neposílá data (" + s.err + "). Zkontroluj napájení a Wi-Fi uzlu nebo modulu.", "Bez dat" };
            if (s.base && s.q <= 0) {
                String st = s.svinSt == 2 ? String.format(Locale.US, "Survey-in je hotový: poloha zprůměrovaná z %d s, přesnost ±%s. Základna teď vysílá korekce z této pevné polohy – nesmí se už hýbat.", s.svinObs, fm(s.svinAcc))
                        : s.svinSt == 1 ? String.format(Locale.US, "Probíhá survey-in: %d z %d s, zatím přesnost ±%s. Body v grafu ukazují, jak se průměr ustaluje.", s.svinObs, s.svinDur, fm(s.svinAcc))
                        : s.rtcmPos ? "Poloha základny je z její korekční zprávy RTCM 1005 (to, co dostává rover)."
                        : "Hlášení survey-in nechodí – firmware 24.11.194 ho zapíná sám (RTK › STAV / INIT), ve starším v RTK › Příkazy „Zapnout hlášení survey-in“.";
                if (s.rtkMode >= 0) st += s.rtkAlive ? " Korekce RTCM tečou (graf v záložce RTK)."
                        : s.rtkMode == 1 || s.svinSt == 1 ? " Korekce RTCM zatím netečou – LC29H(BS) je obvykle začne vysílat až po dokončení survey-in."
                        : " POZOR: korekce RTCM netečou – rover nedostane RTK.";
                return new String[] { "FFBA68C8", "Základna (LC29H BS) v režimu základny neposílá svoji polohu jako běžný přijímač (žádný fix v GGA), proto ukazuje „bez fixu“, i když používá " + Math.max(0, s.used) + " satelitů – to je v pořádku. Počítá a posílá korekce RTCM. " + st,
                        s.svinSt == 2 ? "Základna – pevná poloha" : s.svinSt == 1 ? "Základna – měří svoji polohu" : "Základna – poloha neznámá" };
            }
            if (!s.local && s.gpsErr.length() == 0 && s.gpsDiag.length() > 0 && s.q <= 0)
                return new String[] { "FFE53935", "Modul: " + s.gpsDiag + ".", "GPS modulu bez satelitů" };
            if (!s.local && s.gpsErr.length() > 0 && s.q <= 0)
                return new String[] { "FFE53935", "Modul: " + s.gpsErr + ". Zapni na modulu Polohu / GPS (satelity) v nastavení – modul ji pak sám zapne do 2 s." , "GPS modulu nejede" };
            if (!s.local && "network".equals(s.prov) && s.q <= 0)
                return new String[] { "FFFFB74D", "Modul nemá GPS fix (" + Math.max(0, s.used) + " satelitů) – poloha je jen ze sítě (Wi-Fi a mobilní vysílače), přesnost ±" + fm(s.acc) + (s.locAge >= 0 ? ", stará " + s.locAge + " s" : "") + ". Ta se mění jen občas a skokově. Starý Galaxy W uvnitř budovy satelity většinou nevidí – dej ho k oknu nebo ven a zapni GPS v jeho nastavení polohy.", "Jen poloha ze sítě" };
            if (n < 2) {
                if (s.q == 0) return new String[] { "FFE53935", "Přijímač nemá polohu (" + Math.max(0, s.used) + " satelitů použito). Hledá – pod volným nebem 5–60 s (s A-GNSS rychleji). Když to trvá déle, je anténa zakrytá nebo uvnitř budovy.", "Bez fixu – zatím žádná poloha" };
                return new String[] { "FF78909C", "Čekám na první polohy.", "Čekám na data" };
            }
            if (s.local) {
                String a = Double.isNaN(s.acc) ? "" : " Telefon sám hlásí přesnost ±" + fm(s.acc) + ".";
                return new String[] { cep95 < 5 ? "FF66BB6A" : cep95 < 15 ? "FFFFA726" : "FFE53935",
                        "Poloha z GPS čipu telefonu (bez RTK)." + a + " Venku je běžně 2–5 m, ve městě mezi domy 5–15 m, uvnitř budovy 10–50 m a skáče – telefon pak mívá i polohu ze sítě (Wi-Fi/BTS), ta je hrubá. "
                                + "Pomalé „putování“ bodu o pár metrů je u samotné GPS normální. Pro centimetry je potřeba RTK přijímač (uzel) s korekcemi ze základny.", "Telefon: přesnost " + fm(cep95) + " (95 %)" };
            }
            String warn = "";
            if (s.used >= 0 && s.used < 6) warn += " Používá jen " + s.used + " satelitů – anténa je zastíněná (stromy, budova, karoserie).";
            if (!Double.isNaN(s.hdop) && s.hdop > 2) warn += String.format(Locale.US, " HDOP %.1f = špatná geometrie satelitů.", s.hdop);
            if (!Double.isNaN(s.age) && s.age > 5 && (s.q == 4 || s.q == 5)) warn += String.format(Locale.US, " Korekce jsou staré %.0f s – výpadky Wi-Fi/NTRIP.", s.age);
            if (!Double.isNaN(dr) && dr > 0.3 && s.q == 4) warn += " Poloha se posouvá i při RTK FIX – zkontroluj, že základna má pevně zadanou polohu (ne průměrovanou), jinak se posouvá všechno s ní.";
            switch (s.q) {
                case 4: return new String[] { "FF66BB6A", "RTK FIX: přijímač vyřešil celé vlnové délky a drží polohu na 1–3 cm vůči základně. Přesnost v mapě je tak dobrá, jak dobře je zadaná poloha základny." + warn, "RTK FIX – centimetry" };
                case 5: return new String[] { "FFFFA726", "RTK FLOAT: korekce ze základny chodí, ale přijímač ještě nevyřešil celé cykly – přesnost 0,2–1 m. Pod volným nebem přejde do FIX obvykle za 10 s až 3 min. Když FLOAT trvá dlouho: zastíněná anténa, vzdálená základna (víc než 10–20 km) nebo chybějící pásma (L5)." + warn, "RTK FLOAT – čeká na FIX" };
                case 2: return new String[] { "FF42A5F5", "DGPS: poloha s korekcemi kódu, přesnost asi 0,5–2 m. RTK se ještě nechytlo." + warn, "DGPS – metr" };
                case 1: return new String[] { "FFB0BEC5", "Samotná GPS bez korekcí: 1–5 m a pomalý drift. Korekce RTK nechodí – v záložce RTK zkontroluj spojení se základnou." + warn, "GPS bez korekcí" };
                default: return new String[] { "FFE53935", "Přijímač nemá polohu. Hledá satelity – pod volným nebem 5–60 s (s A-GNSS rychleji). Když to trvá déle, je anténa zakrytá nebo uvnitř budovy." + warn, "Bez fixu" };
            }
        }

        // ---------------------------------------------------------------- A-GNSS
        float agnssPanel(Canvas c) {
            final int W = getWidth();
            float m = 10 * d, y = m, iw = W - 2 * m - 24 * d;
            // 1) prehled modulu a sluzeb
            String[][] tab = {
                    { "u-blox M8N", "AssistNow Online, Offline, Autonomous", "čas + poloha, dráhy GPS, Autonomous" },
                    { "u-blox M8P", "AssistNow Online", "čas + poloha, dráhy GPS" },
                    { "u-blox M9N", "AssistNow", "čas + poloha, dráhy GPS, Autonomous" },
                    { "u-blox M10", "AssistNow", "čas + poloha, dráhy GPS, Autonomous" },
                    { "Quectel LC29H EA / BS", "Quectel AGNSS (EPO)", "čas + poloha (PAIR590/600)" } };
            java.util.Set<String> have = new java.util.HashSet<String>();
            for (Src s : srcs) if (s.node) have.add(s.chip.toUpperCase(Locale.ROOT));
            boolean narrow = W < 620 * d;
            List<String> note = wrap("AssistNow Online/Offline potřebuje token – u-blox nové nevydává (od 6/2025) a služba je od 31. 5. 2026 mimo podporu; nástupce je placený. "
                    + "Quectel EPO vyžaduje přístup od Quectelu. Zdarma a bez internetu funguje: přesný čas + přibližná poloha z modulu/operátora, u u-bloxu aktuální dráhy GPS z vlastní základny (RTCM 1019) nebo z NTRIP – místní náhrada AssistNow Online – a AssistNow Autonomous (předpověď drah v přijímači).", iw, 11);
            float rh = narrow ? 52 * d : 24 * d;
            float h = (narrow ? 34 * d : 66 * d) + tab.length * rh + note.size() * 15 * d + (narrow ? 20 : 12) * d;
            RectF r = new RectF(m, y, W - m, y + h);
            card(c, r);
            text(c, "Tvoje moduly a A-GNSS", r.left + 12 * d, r.top + 24 * d, 15, Color.WHITE, true);
            float cx1 = r.left + 12 * d, cx2 = r.left + (narrow ? 12 : 190) * d, cx3 = r.left + (narrow ? 12 : Math.max(470, W / d * 0.58f)) * d;
            float yy = r.top + 50 * d;
            if (!narrow) { text(c, "MODUL", cx1, yy, 10, 0xFF78909C, true); text(c, "SLUŽBA VÝROBCE", cx2, yy, 10, 0xFF78909C, true); text(c, "ZDARMA ZDE", cx3, yy, 10, 0xFF78909C, true); }
            yy = narrow ? r.top + 34 * d : yy + 22 * d;
            for (String[] row : tab) {
                boolean on = false;
                for (String hv : have) if (hv.length() > 0 && (row[0].toUpperCase(Locale.ROOT).contains(hv.split("-")[0]) || hv.startsWith("LC29") && row[0].contains("LC29"))) on = true;
                if (narrow) {
                    yy += 16 * d;
                    text(c, row[0], cx1, yy, 12.5f, Color.WHITE, true);
                    if (on) pill(c, cx1 + t.measureText(row[0]) + 8 * d, yy, "připojen", 0xFF2E7D32, Color.WHITE);
                    text(c, row[1], cx1, yy + 16 * d, 11, 0xFF90A4AE, false);
                    text(c, "→ " + row[2], cx1, yy + 31 * d, 11, 0xFF80CBC4, false);
                    yy += rh - 16 * d;
                } else {
                    text(c, row[0], cx1, yy, 12.5f, Color.WHITE, true);
                    if (on) { p.setStyle(Paint.Style.FILL); p.setColor(0xFF66BB6A); c.drawCircle(cx2 - 14 * d, yy - 4 * d, 4 * d, p); }
                    text(c, row[1], cx2, yy, 12, 0xFFB0BEC5, false);
                    text(c, row[2], cx3, yy, 12, 0xFF80CBC4, false);
                    yy += rh;
                }
            }
            yy += narrow ? 14 * d : 6 * d;
            for (String n : note) { text(c, n, r.left + 12 * d, yy, 11, 0xFF78909C, false); yy += 15 * d; }
            y = r.bottom + m;
            // 2) automatika v modulech
            List<Src> mods = new ArrayList<Src>();
            for (Src s : srcs) if (!s.local && !s.node && modNodes.containsKey(s.url)) mods.add(s);
            for (final Src ms : mods) {
                JSONObject o = modNodes.get(ms.url), st = o.optJSONObject("settings");
                if (st == null) st = new JSONObject();
                final String mode = st.optString("mode", "auto"), ps = st.optString("pos", "auto");
                final boolean auto = st.optBoolean("autonomous", true);
                final String em = st.optString("eph", "auto");
                String[] en = { "auto", "base", "ntrip", "off" }, el = { "AUTO", "ZÁKLADNA", "NTRIP", "VYP" };
                int ei = 0; for (int i = 0; i < en.length; i++) if (en[i].equals(em)) ei = i;
                final String nextEph = en[(ei + 1) % en.length];
                JSONObject ej = o.optJSONObject("eph"); if (ej == null) ej = new JSONObject();
                String[] pn = { "auto", "module", "operator", "manual" }, pl = { "automaticky", "z modulu", "od operátora", "ruční" };
                int pi = 0; for (int i = 0; i < pn.length; i++) if (pn[i].equals(ps)) pi = i;
                final String nextPos = pn[(pi + 1) % pn.length];
                List<String> ln = wrap((mode.equals("auto") ? "Modul sám pošle čas a polohu každému přijímači bez fixu (po zapnutí uzlu a pak nejvýš 1× za minutu)" : "Automatika vypnutá – jen ruční povely")
                        + String.format(Locale.US, " · přijato %d zpráv, odesláno %d povelů", o.optLong("packets"), o.optLong("sent")), iw, 11.5f);
                // zdroje: cas, poloha (kandidati), drahy (zakladna / NTRIP / ulozene)
                List<String[]> srcL = new ArrayList<String[]>();
                srcL.add(new String[] { "Čas", "hodiny modulu (síť / NTP), přesnost ~1 s", "✓" });
                org.json.JSONArray rxA = o.optJSONArray("rx");
                JSONObject anyRx = rxA != null && rxA.length() > 0 ? rxA.optJSONObject(0) : null;
                org.json.JSONArray pc = anyRx != null ? anyRx.optJSONArray("posCand") : null;
                StringBuilder pcs = new StringBuilder();
                if (pc != null) for (int i = 0; i < pc.length(); i++) {
                    JSONObject e2 = pc.optJSONObject(i);
                    pcs.append(i > 0 ? " · " : "").append(e2.optBoolean("used") ? "▶ " : "").append(e2.optString("name"))
                       .append(e2.optBoolean("ok") ? " ±" + e2.optLong("acc") + " m" : " –");
                }
                srcL.add(new String[] { "Poloha", pcs.length() > 0 ? pcs.toString() : "zatím žádný přijímač", "" });
                JSONObject sj = ej.optJSONObject("sources"); if (sj == null) sj = new JSONObject();
                JSONObject sb2 = sj.optJSONObject("base"), sn2 = sj.optJSONObject("ntrip");
                srcL.add(new String[] { "Dráhy GPS", String.format(Locale.US, "%s %d · %s %d · uložené %d  (platné, celkem %d)",
                        em.equals("base") || em.equals("auto") ? "▶ základna" : "základna", ej.optInt("gpsBase"),
                        em.equals("ntrip") || em.equals("auto") ? "▶ NTRIP" : "NTRIP", ej.optInt("gpsNtrip"), ej.optInt("gpsCache"), ej.optInt("gpsValid")), "" });
                srcL.add(new String[] { "  příjem", (sb2 != null ? "základna " + sb2.optString("name", "") + " před " + dur(sb2.optLong("ago")) : "základna: nic (FW 24.11.195+, UDP 4218)")
                        + " · " + (sn2 != null ? "NTRIP před " + dur(sn2.optLong("ago")) : "NTRIP: nic (RTK › Připojit v telefonu operátora)"), "" });
                JSONObject oth = ej.optJSONObject("other");
                if (oth != null) srcL.add(new String[] { "  jen přehled", String.format(Locale.US, "Galileo %d · BeiDou %d · GLONASS %d (zatím se neposílají)", oth.optInt("gal"), oth.optInt("bds"), oth.optInt("glo")), "" });
                List<String> sw = new ArrayList<String>();
                for (String[] q2 : srcL) for (String w3 : wrap(q2[0] + ": " + q2[1], iw, 11.5f)) sw.add(w3);
                ln.add(""); ln.addAll(sw);
                String[] bl = { mode.equals("auto") ? "AUTO: ZAP" : "AUTO: VYP", "POLOHA: " + pl[pi].toUpperCase(Locale.ROOT), "DRÁHY: " + el[ei], auto ? "AUTONOMOUS: ZAP" : "AUTONOMOUS: VYP", "RUČNÍ POLOHA" };
                float hh = 44 * d + ln.size() * 16 * d + buttonsH(iw, bl) + 14 * d;
                r = new RectF(m, y, W - m, y + hh);
                card(c, r);
                text(c, "Automatika A-GNSS · " + ms.name, r.left + 12 * d, r.top + 24 * d, 15, Color.WHITE, true);
                yy = r.top + 46 * d;
                for (String w2 : ln) { text(c, w2, r.left + 12 * d, yy, 11.5f, 0xFFCFD8DC, false); yy += 16 * d; }
                buttons(c, r.left + 12 * d, yy, iw, bl,
                        new int[] { mode.equals("auto") ? 0xCC2E7D32 : 0xCC37474F, 0xCC1B242C, em.equals("off") ? 0xCC37474F : 0xCC1565C0, auto ? 0xCC2E7D32 : 0xCC37474F, 0xCC1B242C },
                        new Runnable[] {
                                new Runnable() { public void run() { agnssSet(ms.url, "mode", mode.equals("auto") ? "off" : "auto"); } },
                                new Runnable() { public void run() { agnssSet(ms.url, "pos", nextPos); } },
                                new Runnable() { public void run() { agnssSet(ms.url, "eph", nextEph); } },
                                new Runnable() { public void run() { agnssSet(ms.url, "autonomous", auto ? "0" : "1"); } },
                                new Runnable() { public void run() { agnssManual(ms.url); } } });
                y = r.bottom + m;
            }
            // 3) prijimace
            boolean any = false;
            for (final Src s : srcs) {
                if (!s.node || s.tlm == null) continue;
                any = true;
                JSONObject tl = s.tlm, ag = s.agn != null ? s.agn : new JSONObject();
                boolean ub = cz.maros.phonemodule.GnssAid.ublox(s.chip), qc = cz.maros.phonemodule.GnssAid.quectel(s.chip);
                boolean canAuto = ub && cz.maros.phonemodule.GnssAid.hasAutonomous(s.chip);
                List<String> ln = new ArrayList<String>();
                ln.add("● " + agnssSimple(s, tl, ag));
                ln.add("služba výrobce: " + cz.maros.phonemodule.GnssAid.services(s.chip) + " · zdarma: " + cz.maros.phonemodule.GnssAid.freeAid(s.chip));
                long tb = tl.optLong("ttffBoot"), tf = tl.optLong("ttff");
                ln.add("TTFF po zapnutí " + (tb > 0 ? String.format(Locale.US, "%.1f s", tb / 1000.0) : "–")
                        + " · měření " + (tl.optBoolean("ttffArm") ? "probíhá…" : tf > 0 ? String.format(Locale.US, "%.1f s", tf / 1000.0) : "–")
                        + " · běží " + dur(tl.optLong("up") * 1000));
                long la = ag.optLong("lastAidAgo", -1);
                ln.add("asistence: " + ag.optInt("aidN", 0) + "×" + (la >= 0 ? " · naposledy před " + dur(la) : "") + " · poloha: " + ag.optString("posSrc", "–")
                        + " · uzel potvrdil " + tl.optLong("aidTx") + "×");
                ln.add((ub ? "UBX ACK " + tl.optLong("ackOk") + " / NAK " + tl.optLong("ackNak") + " · " : qc ? "PAIR ACK " + tl.optLong("ackOk") + " / chyba " + tl.optLong("ackNak") + " · " : "")
                        + "NMEA " + tl.optLong("nmea") + " · vadných " + tl.optLong("bad") + " · příkazů " + tl.optLong("cmd") + " · " + tl.optLong("tx") + " B odesláno");
                {
                    long la2 = ag.optLong("lastAidAgo", -1), ea = ag.optLong("ephAgo", -1);
                    int ephN = ag.optInt("ephN"), ephAv = ag.optInt("ephAvail");
                    String what = "→ posílá se: čas" + (la2 >= 0 ? " ✓" : " –") + " · poloha (" + ag.optString("posSrc", "–") + ")"
                            + (ub ? " · dráhy GPS " + (ea >= 0 ? ephN + " z " + ag.optString("ephSrc", "?") + " před " + dur(ea) : ephAv > 0 ? "připraveno " + ephAv : "– (žádné platné)") : " · dráhy: tento čip je přes nás nepřijímá")
                            + (canAuto ? " · Autonomous" : "");
                    ln.add(what);
                    String exp = tl.optBoolean("fix") ? "má polohu – asistence nic nemění"
                            : ub && ea >= 0 ? "první poloha čekej ~3–8 s (čas + poloha + dráhy, jako placená služba)"
                            : la2 >= 0 ? (qc ? "~10–30 s (čas + poloha; LC29H si dráhy stahuje ze satelitů, rover je má i v korekcích RTCM ze základny)" : "~15–40 s (čas + poloha, dráhy ze satelitů)")
                            : "studený start 30–60 s i víc (bez asistence)";
                    long tb2 = tl.optLong("ttffBoot"), tf2 = tl.optLong("ttff");
                    ln.add("→ dopad: " + exp + (tf2 > 0 ? String.format(Locale.US, " · naměřeno %.1f s", tf2 / 1000.0) : tb2 > 0 ? String.format(Locale.US, " · po zapnutí %.1f s", tb2 / 1000.0) : ""));
                }
                JSONObject corr = tl.optJSONObject("corr");
                if (corr != null) ln.add(corrLine(corr));
                JSONObject ha = tl.optJSONObject("hubAid");
                if (ha != null) {                                                       // A-GNSS roveru primo z hubu (bez telefonu)
                    int rf = ha.optInt("ref"), ago = ha.optInt("ago", -1);
                    String rs = rf == 1 ? "poloha z u-bloxu" : rf == 2 ? "poloha základny (RTCM 1005)" : rf == 3 ? "poslední poloha roveru" : "poloha žádná";
                    ln.add("A-GNSS z hubu (čas PAIR590 + poloha PAIR600): " + (ago >= 0 ? "posláno " + ha.optInt("n") + "× · naposledy před " + dur(ago * 1000L) : "zatím neposláno (posílá se po zapnutí roveru, dokud nemá polohu)")
                            + " · čas " + (ha.optBoolean("time") ? "z u-bloxu" : "není") + " · " + rs + " · dráhy satelitů (EPO) LC29H přes RTCM nebere");
                }
                if (tl.optLong("held") > 0) ln.add("zadrženo " + tl.optLong("held") + " B pro modul – rychlost UARTu ještě nebyla jistá (jinak by modul hlásil chyby rámců)");
                if (tl.optString("txt", "").contains("RX disabled"))
                    ln.add("⚠ modul vypnul příjem na UARTu (po chybách rámců) – nic od nás nebere. Vypni a zapni napájení hubu; nový firmware mu posílá jen při jisté rychlosti.");
                if (ag.optString("act", "").length() > 0) ln.add("poslední akce: " + ag.optString("act") + (ag.optLong("actAgo", -1) >= 0 ? " (před " + dur(ag.optLong("actAgo")) + ")" : ""));
                if (tl.optString("txt", "").length() > 0) ln.add("odpověď: " + tl.optString("txt"));
                if (s.err.length() > 0) ln.add(s.err);
                List<String> wl = new ArrayList<String>();
                for (String s0 : ln) wl.addAll(wrap(s0, iw, 11.5f));
                String[] bl = { "ČAS + POLOHA", ub ? "DRÁHY GPS" : null, canAuto ? "AUTONOMOUS ZAP" : null, canAuto ? "AUTONOMOUS VYP" : null, "STUDENÝ START", "STUDENÝ + A-GNSS", "ZAPNOUT GSV", "PŘÍKAZ" };
                float hh = 50 * d + wl.size() * 16 * d + buttonsH(iw, bl) + 14 * d;
                r = new RectF(m, y, W - m, y + hh);
                card(c, r);
                text(c, s.name, r.left + 12 * d, r.top + 24 * d, 15, Color.WHITE, true);
                float px = r.left + 12 * d + t.measureText(s.name) + 10 * d;
                pill(c, px, r.top + 24 * d, s.chip.length() > 0 ? s.chip : "?", 0xFF37474F, Color.WHITE);
                t.setTextSize(11 * d);
                px += t.measureText(s.chip.length() > 0 ? s.chip : "?") + 22 * d;
                String fx = s.err.length() > 0 ? "nedostupný" : s.q <= 0 ? "bez fixu" : GnssSky.qualityName(s.q);
                pill(c, px, r.top + 24 * d, fx + (s.used > 0 ? " · " + s.used + " sat" : ""), qCol(s.err.length() > 0 ? -1 : s.q), Color.BLACK);
                yy = r.top + 48 * d;
                for (String w2 : wl) { text(c, w2, r.left + 12 * d, yy, 11.5f, w2.startsWith("bez dat") ? 0xFFFF8A65 : 0xFFCFD8DC, false); yy += 16 * d; }
                buttons(c, r.left + 12 * d, yy, iw, bl,
                        new int[] { 0xCC1565C0, 0xCC1565C0, 0xCC2E7D32, 0xCC37474F, 0xCC6D4C41, 0xCC6D4C41, 0xCC1B242C, 0xCC1B242C },
                        new Runnable[] {
                                new Runnable() { public void run() { nodeCmd(s, "aid", null); } },
                                new Runnable() { public void run() { nodeCmd(s, "eph", null); } },
                                new Runnable() { public void run() { nodeCmd(s, "autonomous", null); } },
                                new Runnable() { public void run() { nodeCmd(s, "autonomous_off", null); } },
                                new Runnable() { public void run() { confirm("Studený start " + s.name + "?", "Přijímač zapomene efemeridy a změří se TTFF bez pomoci (A-GNSS se minutu neposílá).", new Runnable() { public void run() { nodeCmd(s, "cold", null); } }); } },
                                new Runnable() { public void run() { confirm("Studený start + A-GNSS?", "Studený start a hned čas + poloha – porovnej TTFF s čistým studeným startem.", new Runnable() { public void run() { nodeCmd(s, "coldaid", null); } }); } },
                                new Runnable() { public void run() { nodeCmd(s, "gsv", null); } },
                                new Runnable() { public void run() { nodeRaw(s); } } });
                y = r.bottom + m;
            }
            if (!any) {
                List<String> nt = wrap("Žádný uzel GNSS zatím nevysílá. ESP32 s firmwarem kokpitu (sensor-hub, lidarbridge, RTK základna, dron) posílá stav přijímačů každou sekundu na UDP 4216 – telefon a modul musí být ve stejné Wi-Fi.", W - 2 * m, 12);
                for (String n : nt) { text(c, n, m, y + 16 * d, 12, 0xFF90A4AE, false); y += 17 * d; }
                y += 20 * d;
            }
            return y;
        }

        String dur(long ms) { long s = ms / 1000; return s >= 3600 ? s / 3600 + " h " + (s % 3600) / 60 + " min" : s >= 60 ? s / 60 + " min " + s % 60 + " s" : s + " s"; }
    }
}
