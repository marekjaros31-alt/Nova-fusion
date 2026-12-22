package cz.maros.phonemodule.operator;

import android.content.Context;
import android.content.SharedPreferences;
import android.hardware.GeomagneticField;
import android.location.Location;
import android.location.LocationManager;

/**
 * Kalibrace IMU telefonu operátora (panel IMU, Vize): nulování náklonu a klopení v poloze, kterou má brát jako vodorovnou
 * (telefon na šířku zadní kamerou dopředu, na stativu, v držáku…), a magnetická deklinace pro skutečný sever.
 * Kurz vůči severu se kalibruje jako u ostatních zařízení přes HeadingCal (klíč "phone").
 */
public final class OpImuCal {
    private OpImuCal() { }
    public static final String KEY = "phone";
    private static SharedPreferences sp(Context c) { return c.getApplicationContext().getSharedPreferences("op_imu", Context.MODE_PRIVATE); }
    public static float zeroRoll(Context c) { return sp(c).getFloat("zr", 0); }
    public static float zeroPitch(Context c) { return sp(c).getFloat("zp", 0); }
    public static boolean zeroed(Context c) { return sp(c).contains("zr"); }
    /** Nulovat: aktuální surový náklon a klopení (osa kamery) = vodorovně. */
    public static void setZero(Context c, float rawRoll, float rawPitch) { sp(c).edit().putFloat("zr", rawRoll).putFloat("zp", rawPitch).commit(); }
    public static void clearZero(Context c) { sp(c).edit().remove("zr").remove("zp").commit(); }

    /** Magnetická deklinace v místě telefonu [°] (telefon ukazuje magnetický sever). */
    public static float declination(Context ctx) {
        try {
            LocationManager lm = (LocationManager) ctx.getSystemService(Context.LOCATION_SERVICE);
            Location l = null;
            for (String pr : new String[] { LocationManager.GPS_PROVIDER, LocationManager.NETWORK_PROVIDER }) {
                try { Location q = lm.getLastKnownLocation(pr); if (q != null && (l == null || q.getTime() > l.getTime())) l = q; } catch (Throwable ignored) { }
            }
            double la = l != null ? l.getLatitude() : 49.2, lo = l != null ? l.getLongitude() : 16.6;
            return new GeomagneticField((float) la, (float) lo, 300f, System.currentTimeMillis()).getDeclination();
        } catch (Throwable e) { return 4.5f; }
    }

    /** Osy obrazovky (vpravo, dolů) v souřadnicích telefonu podle otočení displeje (Surface.ROTATION_*). */
    public static double[][] screenAxes(int rotation) {
        switch (rotation) {
            case 1: return new double[][] { { 0, -1, 0 }, { -1, 0, 0 } };   // ROTATION_90: horní hrana vlevo
            case 2: return new double[][] { { -1, 0, 0 }, { 0, 1, 0 } };
            case 3: return new double[][] { { 0, 1, 0 }, { 1, 0, 0 } };     // ROTATION_270: horní hrana vpravo
            default: return new double[][] { { 1, 0, 0 }, { 0, -1, 0 } };
        }
    }
}
