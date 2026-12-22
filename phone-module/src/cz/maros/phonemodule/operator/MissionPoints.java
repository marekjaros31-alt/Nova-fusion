package cz.maros.phonemodule.operator;

import android.content.Context;
import android.content.SharedPreferences;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;

/**
 * Body zaměřené laserovým přístrojem v simulaci (Level 1). Každý bod: poloha (lat/lon), nadm. výška zásahu,
 * směr [° od severu] (NaN = zatím bez směru) a typ. Podle nich se pak ve skutečnosti postaví robot / base
 * a synchronizuje poloha a směr. Typované body (base, pozorovatelna, sync, start) se zrcadlí do {@link MissionSlots}.
 */
public final class MissionPoints {
    /** Typy: 0 obecný bod, 1..4 = MissionSlots BASE, OBSERVE, SYNC, START. */
    public static final String[] TYPE = { "Bod", "RTK base", "Pozorovatelna", "Synchronizace", "Start mise" };
    public static final int[] COLOR = { 0xFFFF5252, 0xFFFFC107, 0xFF4FC3F7, 0xFFBA68C8, 0xFF66BB6A };

    public static final class P {
        public int id, type, vehicle; public double lat, lon, alt, hdg = Double.NaN, dist, tripod; public String name = "";   // tripod = výška stativu [m] (RTK base)
        public boolean hasHdg() { return !Double.isNaN(hdg); }
    }

    private final List<P> list = new ArrayList<P>();
    private final SharedPreferences prefs;
    private int nextId = 1;

    public MissionPoints(Context c) { prefs = c.getSharedPreferences("maros", Context.MODE_PRIVATE); load(); }

    public List<P> all() { return list; }
    public int size() { return list.size(); }
    public P get(int i) { return i >= 0 && i < list.size() ? list.get(i) : null; }

    public P add(int type, double lat, double lon, double alt, double dist, int vehicle) {
        P p = new P(); p.id = nextId++; p.type = type; p.lat = lat; p.lon = lon; p.alt = alt; p.dist = dist; p.vehicle = vehicle;
        list.add(p); save(); return p;
    }
    public void setHeading(P p, double hdg, MissionSlots slots) { if (p == null) return; p.hdg = (hdg % 360 + 360) % 360; save(); mirror(p, slots); }
    public void remove(P p) { list.remove(p); save(); }
    public void clear() { list.clear(); nextId = 1; save(); }

    /** Typovaný bod zapsat do slotů (pro base link a odeslání do robota). */
    public void mirror(P p, MissionSlots slots) {
        if (p == null || slots == null || p.type < 1 || p.type > 4) return;
        slots.set(p.type - 1, p.lat, p.lon, p.hasHdg() ? p.hdg : 0, p.tripod, false, p.vehicle);
    }

    private void load() {
        try {
            JSONArray a = new JSONArray(prefs.getString("mpoints", "[]"));
            for (int i = 0; i < a.length(); i++) {
                JSONObject o = a.optJSONObject(i); if (o == null) continue;
                P p = new P(); p.id = o.optInt("id", i + 1); p.type = o.optInt("t", 0); p.vehicle = o.optInt("veh", 0);
                p.lat = o.optDouble("lat", 0); p.lon = o.optDouble("lon", 0); p.alt = o.optDouble("alt", 0); p.dist = o.optDouble("d", 0); p.tripod = o.optDouble("tri", 0); p.name = o.optString("nm", "");
                p.hdg = o.has("hdg") ? o.optDouble("hdg", Double.NaN) : Double.NaN;
                list.add(p); nextId = Math.max(nextId, p.id + 1);
            }
        } catch (Exception ignored) { }
    }
    public void save() {
        try {
            JSONArray a = new JSONArray();
            for (P p : list) {
                JSONObject o = new JSONObject();
                o.put("id", p.id).put("t", p.type).put("veh", p.vehicle).put("lat", p.lat).put("lon", p.lon).put("alt", p.alt).put("d", p.dist).put("tri", p.tripod).put("nm", p.name);
                if (p.hasHdg()) o.put("hdg", p.hdg);
                a.put(o);
            }
            prefs.edit().putString("mpoints", a.toString()).commit();
        } catch (Exception ignored) { }
    }

    /** Pro robota: pole bodů {id, typ, lat, lon, alt, hdg}. */
    public String toJson() {
        try {
            JSONArray a = new JSONArray();
            for (P p : list) {
                JSONObject o = new JSONObject().put("id", p.id).put("type", TYPE[p.type]).put("lat", p.lat).put("lon", p.lon).put("alt", p.alt).put("tripod", p.tripod);
                if (p.hasHdg()) o.put("hdg", p.hdg);
                a.put(o);
            }
            return a.toString();
        } catch (Exception e) { return "[]"; }
    }
}
