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

    /** Prehled uzlu jako /api/gnss/nodes: primo slysene + z modulu (module muze byt null). */
    public JSONObject nodes(JSONObject module) {
        GnssNodes r = rx;
        return Rovers.merge(r == null ? null : r.json(r.now()), module);
    }
}
