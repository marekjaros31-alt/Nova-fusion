package cz.maros.phonemodule.operator;

import android.content.Context;
import android.net.wifi.WifiManager;

import org.json.JSONException;
import org.json.JSONObject;

import cz.maros.phonemodule.GnssNodes;

/**
 * Polohy uzlu GNSS (RTK zakladna, Sensor Hub, dron) primo z Wi-Fi (UDP 4216) pro mapu operatora a simulaci – bez modulu Phone.
 * Uzly vysilaji stav broadcastem kazdou sekundu; prijem bezi jen mezi start() a stop(). Kdyz je i modul, data se slouci (cerstvejsi plati).
 */
public final class NodeFeed {
    private GnssNodes rx;
    private WifiManager.MulticastLock lock;

    public void start(Context c) {
        if (rx != null) return;
        try {
            WifiManager wm = (WifiManager) c.getApplicationContext().getSystemService(Context.WIFI_SERVICE);
            lock = wm.createMulticastLock("maros:node-feed"); lock.setReferenceCounted(false); lock.acquire();
        } catch (Throwable ignored) { lock = null; }
        rx = new GnssNodes(new GnssNodes.Pos() {
            public double[] module() { return null; }
            public double[] operator() { return null; }
        }, null);
        try { rx.settings(new JSONObject().put("mode", "off")); } catch (JSONException ignored) { }      // jen poslouchat, A-GNSS dela modul / panel GNSS
        rx.start();
    }

    public void stop() {
        if (rx != null) { rx.stop(); rx = null; }
        try { if (lock != null && lock.isHeld()) lock.release(); } catch (Throwable ignored) { }
        lock = null;
    }

    /** Pevna poloha RTK zakladny natrvalo (vyska nad elipsoidem). false = zakladnu telefon primo neslysi. Odesle se na pozadi. */
    public boolean fixBase(double lat, double lon, double h) {
        final GnssNodes r = rx;
        org.json.JSONArray l = r == null ? null : r.json(r.now()).optJSONArray("rx");
        for (int i = 0; l != null && i < l.length(); i++) {
            JSONObject e = l.optJSONObject(i), t = e == null ? null : e.optJSONObject("tlm");
            if (t == null || e.optLong("age", 99999) > 10000 || !Rovers.isBase(e, t)) continue;
            double[] q = RtkLink.geoToEcef(lat, lon, h);
            final GnssNodes.Out o = r.command(e.optString("node"), e.optString("dev"), "raw", String.format(java.util.Locale.US, "PQTMCFGSVIN,W,2,0,0,%.4f,%.4f,%.4f", q[0], q[1], q[2]), r.now(), System.currentTimeMillis());
            if (o == null) return false;
            new Thread("base-fix") { public void run() { r.send(o); } }.start();
            return true;
        }
        return false;
    }

    /** Prehled uzlu jako /api/gnss/nodes: primo slysene + z modulu (module muze byt null). */
    public JSONObject nodes(JSONObject module) {
        GnssNodes r = rx;
        return Rovers.merge(r == null ? null : r.json(r.now()), module);
    }
}
