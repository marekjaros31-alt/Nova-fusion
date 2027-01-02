package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.Locale;

/**
 * Poloha RTK zakladny z prehledu uzlu GNSS modulu (/api/gnss/nodes): survey-in ($PQTMSVINSTATUS, ECEF -> WGS84)
 * nebo poloha z korekcni zpravy RTCM 1005 (rtk.pos). Pro mapu operatora a simulaci. Ciste Java.
 */
public final class BaseStation {
    private BaseStation() { }

    /** {lat, lon, vyska elipsoid, presnost m (NaN), stav survey-in -1/0/1/2} + popisek v label[0]; null = zadna zakladna s polohou. */
    public static double[] find(JSONObject nodes, String[] label) {
        JSONArray rx = nodes == null ? null : nodes.optJSONArray("rx");
        if (rx == null) return null;
        for (int i = 0; i < rx.length(); i++) {
            JSONObject e = rx.optJSONObject(i);
            JSONObject t = e == null ? null : e.optJSONObject("tlm");
            if (t == null) continue;
            JSONObject rk = t.optJSONObject("rtk");
            String sv = t.optString("svin", "");
            if (sv.length() == 0 && t.optString("txt", "").startsWith("PQTMSVINSTATUS")) sv = t.optString("txt");
            boolean base = rk != null || sv.length() > 0 || e.optString("chip", "").toUpperCase(Locale.ROOT).contains("BS");
            if (!base) continue;
            String name = e.optString("node", "základna");
            double[] q = sv.length() > 0 ? RtkLink.parseSvin(sv) : null;
            if (q != null && q[3] != 0) {
                double[] g = RtkLink.ecefToGeo(q[3], q[4], q[5]);
                int st = (int) q[0];
                if (label != null) label[0] = "RTK základna " + name + (st == 2 ? " · pevná" : st == 1 ? String.format(Locale.US, " · měří %.0f/%.0f s", q[1], q[2]) : "")
                        + (Double.isNaN(q[6]) ? "" : String.format(Locale.US, " · ±%.2f m", q[6]));
                return new double[] { g[0], g[1], g[2], q[6], st };
            }
            if (rk != null && rk.optBoolean("pos")) {
                double la = rk.optDouble("lat"), lo = rk.optDouble("lon");
                if (Double.isNaN(la) || Math.abs(la) < 1e-6) continue;
                int md = rk.optInt("mode", -1);
                if (label != null) label[0] = "RTK základna " + name + (md == 2 ? " · pevná" : md == 1 ? " · survey-in" : "") + " · RTCM 1005";
                return new double[] { la, lo, rk.optDouble("alt", Double.NaN), Double.NaN, md == 2 ? 2 : -1 };
            }
            if (t.optBoolean("fix") && t.has("lat")) {                       // jeste bez mereni: aspon bezna poloha z GGA
                if (label != null) label[0] = "RTK základna " + name + " · jen GPS";
                return new double[] { t.optDouble("lat"), t.optDouble("lon"), t.optDouble("alt", Double.NaN), Double.NaN, -1 };
            }
        }
        return null;
    }
}
