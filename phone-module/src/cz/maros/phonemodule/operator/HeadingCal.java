package cz.maros.phonemodule.operator;

import android.content.Context;
import android.content.SharedPreferences;

import org.json.JSONObject;

import java.util.Locale;

/**
 * Kalibrace kompasu zarizeni vuci severu (panel IMU): korekce kurzu v telefonu operatora pro kazde zarizeni zvlast
 * (podvozek, LiDAR Bridge, Sensor Hub, Sensor Hub rover, moduly). Skutecny kurz = surovy kurz zarizeni + korekce.
 * Korekce se pouziva v panelu IMU, na mape operatora (podvozek, rovery) a v simulaci.
 * Klic: "chassis:<jmeno podvozku>", "node:<jmeno ESP uzlu>", "module:<URL modulu>".
 */
public final class HeadingCal {

    private static SharedPreferences sp;

    private HeadingCal() { }

    public static void init(Context c) {
        if (sp == null && c != null) sp = c.getApplicationContext().getSharedPreferences("heading_cal", Context.MODE_PRIVATE);
    }

    public static boolean has(String key) { return sp != null && sp.contains("o." + key); }

    /** Korekce [deg] (-180..180), 0 kdyz neni kalibrovano. */
    public static double offset(String key) { return sp == null ? 0 : sp.getFloat("o." + key, 0f); }

    /** Jak a kdy byla korekce nastavena (text pro panel). */
    public static String how(String key) {
        if (sp == null || !has(key)) return "";
        long t = sp.getLong("t." + key, 0);
        String m = sp.getString("m." + key, "");
        return m + (t > 0 ? " · " + new java.text.SimpleDateFormat("d.M. HH:mm", Locale.US).format(new java.util.Date(t)) : "");
    }

    public static void set(String key, double off, String method) {
        if (sp == null) return;
        sp.edit().putFloat("o." + key, (float) wrap180(off)).putLong("t." + key, System.currentTimeMillis()).putString("m." + key, method).commit();
    }

    public static void clear(String key) {
        if (sp == null) return;
        sp.edit().remove("o." + key).remove("t." + key).remove("m." + key).commit();
    }

    /** Opraveny kurz 0..360 (NaN zustava NaN). */
    public static double apply(String key, double raw) {
        if (Double.isNaN(raw)) return raw;
        return wrap360(raw + offset(key));
    }

    /** Korekce tak, aby surovy kurz raw ukazoval skutecny kurz truth. */
    public static double offsetFor(double raw, double truth) { return wrap180(truth - raw); }

    /** Podvozek podle jmena z firmwaru (stejny klic na vsech modulech, pres ktere jede). */
    public static String chassisKey(JSONObject ch) {
        String n = ch == null ? "" : ch.optString("name", "");
        return "chassis:" + (n.length() > 0 ? n : "podvozek");
    }

    public static String nodeKey(String node) { return "node:" + node; }

    /** Kurz podvozku z JSON (/api/status "chassis") s korekci, NaN bez platne IMU. */
    public static double chassisHdg(JSONObject ch) {
        if (ch == null || !ch.optBoolean("imu") || !ch.has("hdg")) return Double.NaN;
        return apply(chassisKey(ch), ch.optDouble("hdg", Double.NaN));
    }

    public static double wrap360(double a) { a %= 360; return a < 0 ? a + 360 : a; }

    public static double wrap180(double a) { a = wrap360(a); return a > 180 ? a - 360 : a; }
}
