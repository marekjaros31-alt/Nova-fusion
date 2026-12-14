package cz.maros.phonemodule;

import android.app.Activity;
import android.app.Notification;
import android.app.PendingIntent;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.hardware.Camera;
import android.location.LocationManager;
import android.media.MediaScannerConnection;
import android.os.Build;
import android.os.Handler;

import cz.maros.phonemodule.compat.Modern;
import cz.maros.phonemodule.compat.SatSink;

import java.io.File;
import java.io.IOException;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.util.ArrayList;
import java.util.Enumeration;
import java.util.List;

/**
 * SDK switch. Compiled against Android 2.3 (API 10); it calls into
 * compat.Modern only behind SDK_INT checks, so old phones never load it.
 */
public final class Compat {

    static final int SDK = Build.VERSION.SDK_INT;

    static final String P_CAMERA = "android.permission.CAMERA";
    static final String P_FINE = "android.permission.ACCESS_FINE_LOCATION";
    static final String P_COARSE = "android.permission.ACCESS_COARSE_LOCATION";
    static final String P_NOTIF = "android.permission.POST_NOTIFICATIONS";
    static final String P_WRITE = "android.permission.WRITE_EXTERNAL_STORAGE";
    static final String P_READ = "android.permission.READ_EXTERNAL_STORAGE";

    private Compat() { }

    static boolean granted(Context c, String perm) {
        return SDK < 23 || Modern.granted(c, perm);
    }

    /** Runtime permissions this phone still has to grant. */
    static String[] missingRuntime(Context c) {
        List<String> l = new ArrayList<String>();
        if (SDK < 23) return new String[0];
        if (!granted(c, P_CAMERA)) l.add(P_CAMERA);
        if (!granted(c, P_FINE)) { l.add(P_FINE); l.add(P_COARSE); }
        if (SDK >= 33 && !granted(c, P_NOTIF)) l.add(P_NOTIF);
        if (SDK < 30 && !granted(c, P_WRITE)) { l.add(P_WRITE); l.add(P_READ); }
        return l.toArray(new String[l.size()]);
    }

    static void requestRuntime(Activity a, String[] perms, int code) {
        if (SDK >= 23 && perms.length > 0) Modern.request(a, perms, code);
    }

    static boolean allFiles() { return SDK < 30 || Modern.allFilesGranted(); }
    static Intent allFilesIntent(Context c) { return SDK >= 30 ? Modern.allFilesIntent(c) : null; }

    static boolean canInstall(Context c) { return SDK < 26 || Modern.canInstall(c); }
    static Intent unknownSourcesIntent(Context c) { return SDK >= 26 ? Modern.unknownSourcesIntent(c) : null; }

    static boolean ignoringBattery(Context c) { return SDK < 23 || Modern.ignoringBattery(c); }
    static Intent batteryIntent(Context c) { return SDK >= 23 ? Modern.batteryIntent(c) : null; }

    static void previewToTexture(Camera cam) throws IOException { Modern.previewToTexture(cam); }

    /** Camera2 (jen Android 5+). */
    static cz.maros.phonemodule.compat.CamBackend newCam2(Context c, Handler cameraThread, cz.maros.phonemodule.compat.CamBackend.Sink sink) {
        return new cz.maros.phonemodule.compat.Cam2(c, cameraThread, sink);
    }

    static List<String> storageRoots(Context c) {
        return SDK >= 19 ? Modern.storageRoots(c) : new ArrayList<String>();
    }

    static int immutable() { return SDK >= 23 ? Modern.immutable() : 0; }

    static void startService(Context c, Intent i) {
        if (SDK >= 26) Modern.startForegroundService(c, i);
        else c.startService(i);
    }

    @SuppressWarnings("deprecation")
    static Notification notification(Context c, String title, String text, PendingIntent pi, boolean alert) {
        if (SDK >= 11) return Modern.notification(c, R.drawable.icon, title, text, pi, alert);
        Notification n = new Notification(R.drawable.icon, title, System.currentTimeMillis());
        if (alert) n.flags |= Notification.FLAG_AUTO_CANCEL;
        else n.flags |= Notification.FLAG_ONGOING_EVENT | Notification.FLAG_NO_CLEAR;
        n.setLatestEventInfo(c, title, text, pi);
        return n;
    }

    static void startForeground(Service s, int id, Notification n) {
        if (SDK >= 34) {
            Modern.startForegroundTyped(s, id, n, granted(s, P_CAMERA), granted(s, P_FINE) || granted(s, P_COARSE));
        } else {
            s.startForeground(id, n);
        }
    }

    /** Pro sluzbu stahovani map (balicek operator). */
    public static void startForegroundData(Service s, int id, Notification n) {
        if (SDK >= 11) Modern.startForegroundData(s, id, n); else s.startForeground(id, n);
    }

    public static Notification progressNotification(Context c, String title, String text, PendingIntent pi, int pct) {
        if (SDK >= 11) return Modern.progressNotification(c, R.drawable.icon, title, text, pi, pct);
        return notification(c, title, text, pi, false);
    }

    public static void startFgService(Context c, Intent i) { startService(c, i); }

    public static void notifyNow(Context c, int id, Notification n) {
        try { ((android.app.NotificationManager) c.getSystemService(Context.NOTIFICATION_SERVICE)).notify(id, n); } catch (Throwable ignored) { }
    }

    public static void notifyDone(Context c, int id, String title, String text) {
        PendingIntent pi = PendingIntent.getActivity(c, 0, new Intent(c, cz.maros.phonemodule.operator.DataActivity.class), immutable());
        notifyNow(c, id, notification(c, title, text, pi, true));
    }

    public static int immutableFlag() { return immutable(); }

    static boolean installSession(Context c, File apk, Intent status) throws IOException {
        if (SDK < 21) return false;
        Modern.install(c, apk, status);
        return true;
    }

    static Object registerGnss(LocationManager lm, SatSink sink, Handler h) {
        return SDK >= 24 ? Modern.registerGnss(lm, sink, h) : null;
    }

    static Object addNmea(LocationManager lm, cz.maros.phonemodule.compat.Nmea.Sink sink, Handler h) {
        return SDK >= 24 ? Modern.addNmea(lm, sink, h) : null;
    }

    static void removeNmea(LocationManager lm, Object l) {
        if (SDK >= 24) Modern.removeNmea(lm, l);
    }

    static void unregisterGnss(LocationManager lm, Object cb) {
        if (SDK >= 24) Modern.unregisterGnss(lm, cb);
    }

    static void mediaScan(Context c, File f) {
        try {
            MediaScannerConnection.scanFile(c, new String[] { f.getPath() }, null, null);
        } catch (Throwable ignored) { }
    }

    /** First private IPv4 address of any interface (Wi-Fi, hotspot, USB tethering). */
    static String anyLanIp() {
        try {
            Enumeration<NetworkInterface> en = NetworkInterface.getNetworkInterfaces();
            if (en == null) return "";
            String fallback = "";
            while (en.hasMoreElements()) {
                NetworkInterface ni = en.nextElement();
                Enumeration<InetAddress> as = ni.getInetAddresses();
                while (as.hasMoreElements()) {
                    InetAddress a = as.nextElement();
                    if (a.isLoopbackAddress() || a.getAddress().length != 4) continue;
                    if (!a.isSiteLocalAddress()) continue;
                    String ip = a.getHostAddress();
                    String n = ni.getName();
                    if (n != null && (n.startsWith("wlan") || n.startsWith("ap") || n.startsWith("swlan"))) return ip;
                    if (fallback.length() == 0) fallback = ip;
                }
            }
            return fallback;
        } catch (Throwable e) {
            return "";
        }
    }
}
