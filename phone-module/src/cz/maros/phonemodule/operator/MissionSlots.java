package cz.maros.phonemodule.operator;

import android.content.Context;
import android.content.SharedPreferences;

import org.json.JSONArray;
import org.json.JSONObject;

/**
 * Sloty klíčových bodů mise (Level 1): RTK base, pozorovatelna, synchronizace modulů, start mise. Každý slot má
 * světovou polohu (lat/lon), směr (° od severu) a výšku [m] nad terénem. Ukládá se do nastavení telefonu; později
 * půjde poslat do robota. Vizualizace v simulaci a mapě čte z této třídy.
 */
public final class MissionSlots {
    public static final int BASE = 0, OBSERVE = 1, SYNC = 2, START = 3, N = 4;
    public static final String[] NAME = { "RTK base", "Pozorovatelna", "Synchronizace", "Start mise" };
    public static final int[] COLOR = { 0xFFFFC107, 0xFF4FC3F7, 0xFFBA68C8, 0xFF66BB6A };

    public static final class Slot {
        public boolean valid; public double lat, lon, headingDeg, heightM; public boolean vertical; public int vehicle;
    }

    private final Slot[] slots = new Slot[N];
    private final SharedPreferences prefs;

    public MissionSlots(Context c) {
        prefs = c.getSharedPreferences("maros", Context.MODE_PRIVATE);
        for (int i = 0; i < N; i++) slots[i] = new Slot();
        load();
    }

    public Slot get(int type) { return slots[type < 0 || type >= N ? 0 : type]; }

    public void set(int type, double lat, double lon, double headingDeg, double heightM, boolean vertical, int vehicle) {
        Slot s = get(type);
        s.valid = true; s.lat = lat; s.lon = lon; s.headingDeg = headingDeg; s.heightM = heightM; s.vertical = vertical; s.vehicle = vehicle;
        save();
    }
    public void clear(int type) { get(type).valid = false; save(); }

    private void load() {
        try {
            JSONArray a = new JSONArray(prefs.getString("slots", "[]"));
            for (int i = 0; i < a.length() && i < N; i++) {
                JSONObject o = a.optJSONObject(i); if (o == null) continue;
                Slot s = slots[i];
                s.valid = o.optBoolean("v", false); s.lat = o.optDouble("lat", 0); s.lon = o.optDouble("lon", 0);
                s.headingDeg = o.optDouble("hdg", 0); s.heightM = o.optDouble("h", 0); s.vertical = o.optBoolean("vert", false); s.vehicle = o.optInt("veh", 0);
            }
        } catch (Exception ignored) { }
    }
    public void save() {
        try {
            JSONArray a = new JSONArray();
            for (int i = 0; i < N; i++) {
                Slot s = slots[i]; JSONObject o = new JSONObject();
                o.put("v", s.valid).put("lat", s.lat).put("lon", s.lon).put("hdg", s.headingDeg).put("h", s.heightM).put("vert", s.vertical).put("veh", s.vehicle);
                a.put(o);
            }
            prefs.edit().putString("slots", a.toString()).commit();
        } catch (Exception ignored) { }
    }

    /** Pro pozdější poslání do robota: JSON se všemi platnými sloty. */
    public String toJson() {
        try {
            JSONObject root = new JSONObject();
            for (int i = 0; i < N; i++) {
                Slot s = slots[i]; if (!s.valid) continue;
                JSONObject o = new JSONObject();
                o.put("lat", s.lat).put("lon", s.lon).put("hdg", s.headingDeg).put("h", s.heightM).put("vert", s.vertical).put("veh", s.vehicle);
                root.put(key(i), o);
            }
            return root.toString();
        } catch (Exception e) { return "{}"; }
    }
    private static String key(int i) { switch (i) { case BASE: return "base"; case OBSERVE: return "observe"; case SYNC: return "sync"; default: return "start"; } }
}
