package cz.maros.phonemodule.compat;

import android.app.Activity;
import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.PendingIntent;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.content.pm.PackageInstaller;
import android.content.pm.PackageManager;
import android.graphics.SurfaceTexture;
import android.hardware.Camera;
import android.location.LocationManager;
import android.net.Uri;
import android.os.Build;
import android.os.Environment;
import android.os.Handler;
import android.os.PowerManager;
import android.provider.Settings;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.List;

/**
 * Everything that needs Android 3.0+ APIs. Compiled against a modern SDK and
 * only ever called behind an SDK_INT check, so Android 2.3 never loads it.
 */
public final class Modern {

    private Modern() { }

    private static final String CH_RUN = "maros_run";
    private static final String CH_ALERT = "maros_alert";

    // ------------------------------------------------------------ camera (API 11)

    private static SurfaceTexture dummyTexture;

    /** Preview into an off-screen texture: no overlay window needed. */
    public static void previewToTexture(Camera cam) throws IOException {
        if (dummyTexture == null) dummyTexture = new SurfaceTexture(10);
        cam.setPreviewTexture(dummyTexture);
    }

    // ------------------------------------------------------------ notifications

    private static void channels(Context c) {
        if (Build.VERSION.SDK_INT < 26) return;
        NotificationManager nm = (NotificationManager) c.getSystemService(Context.NOTIFICATION_SERVICE);
        if (nm.getNotificationChannel(CH_RUN) == null) {
            NotificationChannel ch = new NotificationChannel(CH_RUN, "MAROS Phone Module", NotificationManager.IMPORTANCE_LOW);
            ch.setShowBadge(false);
            nm.createNotificationChannel(ch);
        }
        if (nm.getNotificationChannel(CH_ALERT) == null) {
            nm.createNotificationChannel(new NotificationChannel(CH_ALERT, "MAROS – potvrzení", NotificationManager.IMPORTANCE_HIGH));
        }
    }

    @SuppressWarnings("deprecation")
    public static Notification notification(Context c, int icon, String title, String text,
                                            PendingIntent pi, boolean alert) {
        channels(c);
        Notification.Builder b = Build.VERSION.SDK_INT >= 26
                ? new Notification.Builder(c, alert ? CH_ALERT : CH_RUN)
                : new Notification.Builder(c);
        b.setSmallIcon(icon).setContentTitle(title).setContentText(text).setContentIntent(pi);
        if (alert) {
            b.setAutoCancel(true);
            if (Build.VERSION.SDK_INT >= 16) b.setPriority(Notification.PRIORITY_HIGH);
        } else {
            b.setOngoing(true);
        }
        return Build.VERSION.SDK_INT >= 16 ? b.build() : b.getNotification();
    }

    public static void notify(Context c, int id, Notification n) {
        NotificationManager nm = (NotificationManager) c.getSystemService(Context.NOTIFICATION_SERVICE);
        nm.notify(id, n);
    }

    public static int immutable() {
        return Build.VERSION.SDK_INT >= 23 ? PendingIntent.FLAG_IMMUTABLE : 0;
    }

    public static int mutable() {
        return Build.VERSION.SDK_INT >= 31 ? PendingIntent.FLAG_MUTABLE : 0;
    }

    // ------------------------------------------------------------ foreground service

    public static void startForegroundService(Context c, Intent i) {
        if (Build.VERSION.SDK_INT >= 26) c.startForegroundService(i);
        else c.startService(i);
    }

    /** Android 14: the declared types must match granted permissions. */
    /** Sluzba stahovani map: typ dataSync (Android 14+). */
    public static void startForegroundData(Service s, int id, Notification n) {
        if (Build.VERSION.SDK_INT >= 34) {
            try { s.startForeground(id, n, 0x00000001); return; }      // FOREGROUND_SERVICE_TYPE_DATA_SYNC
            catch (RuntimeException e) { s.startForeground(id, n, 0x40000000); return; }
        }
        s.startForeground(id, n);
    }

    /** Oznameni s ukazatelem postupu (0..100, -1 = neurcity). */
    @SuppressWarnings("deprecation")
    public static Notification progressNotification(Context c, int icon, String title, String text, android.app.PendingIntent pi, int pct) {
        Notification.Builder b;
        channels(c);
        if (Build.VERSION.SDK_INT >= 26) b = new Notification.Builder(c, CH_RUN); else b = new Notification.Builder(c);
        b.setSmallIcon(icon).setContentTitle(title).setContentText(text).setContentIntent(pi).setOngoing(true).setOnlyAlertOnce(true);
        if (Build.VERSION.SDK_INT >= 14) b.setProgress(100, Math.max(0, pct), pct < 0);
        if (Build.VERSION.SDK_INT >= 16) { b.setStyle(new Notification.BigTextStyle().bigText(text)); return b.build(); }
        return b.getNotification();
    }

    public static void startForegroundTyped(Service s, int id, Notification n, boolean camera, boolean location) {
        if (Build.VERSION.SDK_INT >= 34) {
            int t = 0x40000000; // FOREGROUND_SERVICE_TYPE_SPECIAL_USE
            if (camera) t |= 0x40;   // CAMERA
            if (location) t |= 0x08; // LOCATION
            try {
                s.startForeground(id, n, t);
                return;
            } catch (RuntimeException e) {
                // started from background (boot): camera/location not allowed yet
                s.startForeground(id, n, 0x40000000);
                return;
            }
        }
        s.startForeground(id, n);
    }

    // ------------------------------------------------------------ runtime permissions (API 23)

    public static boolean granted(Context c, String perm) {
        if (Build.VERSION.SDK_INT < 23) return true;
        return c.checkSelfPermission(perm) == PackageManager.PERMISSION_GRANTED;
    }

    public static void request(Activity a, String[] perms, int code) {
        if (Build.VERSION.SDK_INT >= 23) a.requestPermissions(perms, code);
    }

    // ------------------------------------------------------------ storage

    public static boolean allFilesGranted() {
        if (Build.VERSION.SDK_INT >= 30) return Environment.isExternalStorageManager();
        return true;
    }

    public static Intent allFilesIntent(Context c) {
        return new Intent(Settings.ACTION_MANAGE_APP_ALL_FILES_ACCESS_PERMISSION,
                Uri.parse("package:" + c.getPackageName()));
    }

    /** Storage roots incl. removable SD cards (API 19+). */
    public static List<String> storageRoots(Context c) {
        List<String> out = new ArrayList<String>();
        if (Build.VERSION.SDK_INT < 19) return out;
        File[] dirs = c.getExternalFilesDirs(null);
        if (dirs == null) return out;
        for (File f : dirs) {
            if (f == null) continue;
            String p = f.getAbsolutePath();
            int i = p.indexOf("/Android/data/");
            if (i > 0) out.add(p.substring(0, i));
        }
        return out;
    }

    // ------------------------------------------------------------ unknown sources / battery

    public static boolean canInstall(Context c) {
        if (Build.VERSION.SDK_INT >= 26) return c.getPackageManager().canRequestPackageInstalls();
        return true;
    }

    public static Intent unknownSourcesIntent(Context c) {
        return new Intent(Settings.ACTION_MANAGE_UNKNOWN_APP_SOURCES, Uri.parse("package:" + c.getPackageName()));
    }

    public static boolean ignoringBattery(Context c) {
        if (Build.VERSION.SDK_INT < 23) return true;
        PowerManager pm = (PowerManager) c.getSystemService(Context.POWER_SERVICE);
        return pm.isIgnoringBatteryOptimizations(c.getPackageName());
    }

    public static Intent batteryIntent(Context c) {
        return new Intent(Settings.ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS, Uri.parse("package:" + c.getPackageName()));
    }

    // ------------------------------------------------------------ APK install (API 21)

    public static void install(Context c, File apk, Intent status) throws IOException {
        PackageInstaller pi = c.getPackageManager().getPackageInstaller();
        PackageInstaller.SessionParams p = new PackageInstaller.SessionParams(PackageInstaller.SessionParams.MODE_FULL_INSTALL);
        p.setSize(apk.length());
        int id = pi.createSession(p);
        PackageInstaller.Session s = pi.openSession(id);
        try {
            OutputStream o = s.openWrite("maros.apk", 0, apk.length());
            InputStream in = new FileInputStream(apk);
            try {
                byte[] buf = new byte[65536];
                int n;
                while ((n = in.read(buf)) > 0) o.write(buf, 0, n);
                s.fsync(o);
            } finally {
                in.close();
                o.close();
            }
            PendingIntent cb = PendingIntent.getBroadcast(c, id, status,
                    PendingIntent.FLAG_UPDATE_CURRENT | mutable());
            s.commit(cb.getIntentSender());
        } catch (IOException e) {
            s.abandon();
            throw e;
        } finally {
            s.close();
        }
    }

    // ------------------------------------------------------------ GNSS (API 24)

    public static Object registerGnss(LocationManager lm, SatSink sink, Handler h) {
        if (Build.VERSION.SDK_INT < 24) return null;
        GnssCb cb = new GnssCb(sink);
        try {
            lm.registerGnssStatusCallback(cb, h);
            return cb;
        } catch (SecurityException e) {
            return null;
        }
    }

    public static void unregisterGnss(LocationManager lm, Object cb) {
        if (cb != null && Build.VERSION.SDK_INT >= 24) lm.unregisterGnssStatusCallback((GnssCb) cb);
    }

    /** NMEA vety (Android 7+), pro nadmorskou vysku z GGA. */
    public static Object addNmea(LocationManager lm, final Nmea.Sink sink, Handler h) {
        if (Build.VERSION.SDK_INT < 24) return null;
        android.location.OnNmeaMessageListener l = new android.location.OnNmeaMessageListener() {
            public void onNmeaMessage(String message, long timestamp) { sink.onNmea(message); }
        };
        try { lm.addNmeaListener(l, h); return l; } catch (SecurityException e) { return null; }
    }

    public static void removeNmea(LocationManager lm, Object l) {
        if (l != null && Build.VERSION.SDK_INT >= 24) lm.removeNmeaListener((android.location.OnNmeaMessageListener) l);
    }
}
