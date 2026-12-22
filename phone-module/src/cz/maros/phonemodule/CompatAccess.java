package cz.maros.phonemodule;

import android.app.Activity;
import android.content.Context;

/** Verejny pristup k Compat (kontrola a zadost o opravneni) pro balicek operator. */
public final class CompatAccess {
    private CompatAccess() { }
    public static boolean granted(Context c, String perm) { return Compat.granted(c, perm); }
    public static void request(Activity a, String[] perms) { Compat.requestRuntime(a, perms, 7); }
    public static int sdk() { return Compat.SDK; }
    /** Kamery tohoto telefonu (Camera2, Android 5+; fyzické čipy, ultraširoká, tele…): [{key, label, facing, mm, api}]. */
    public static org.json.JSONArray cameras(Context c) { return Compat.SDK >= 21 ? cz.maros.phonemodule.compat.Cam2.list(c) : new org.json.JSONArray(); }
    public static cz.maros.phonemodule.compat.CamBackend newCam(Context c, android.os.Handler cameraThread, cz.maros.phonemodule.compat.CamBackend.Sink sink) { return Compat.newCam2(c, cameraThread, sink); }
    /** Pocty satelitu GNSS (Android 7+); starsi Android: null (pouzit GpsStatus). */
    public static Object registerGnss(android.location.LocationManager lm, cz.maros.phonemodule.compat.SatSink sink, android.os.Handler h) { return Compat.registerGnss(lm, sink, h); }
    public static Object addNmea(android.location.LocationManager lm, cz.maros.phonemodule.compat.Nmea.Sink sink, android.os.Handler h) { return Compat.addNmea(lm, sink, h); }
    public static void removeNmea(android.location.LocationManager lm, Object l) { Compat.removeNmea(lm, l); }
    public static void unregisterGnss(android.location.LocationManager lm, Object cb) { Compat.unregisterGnss(lm, cb); }
}
