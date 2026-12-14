package cz.maros.phonemodule.operator;

import android.content.Context;
import android.location.Location;
import android.location.LocationManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;

import java.util.concurrent.CopyOnWriteArrayList;

/**
 * Jedna GPS telefonu pro celou aplikaci operatora (mapa, simulace, panel GPS/RTK).
 * Drive si kazda obrazovka GPS zapinala a vypinala sama – pri prechodu mezi nimi (onPause stare pred onResume nove)
 * nezustal ani jeden posluchac, Android cip vypnul a GPS zacinala hledat znova. Ted se registruje jednou na kontext
 * aplikace, obrazovky se jen prihlasuji a odhlasuji; po odhlaseni posledni bezi GPS jeste chvili (keepMs).
 * Nova obrazovka hned dostane posledni polohu a pocet satelitu.
 */
public final class PhoneGps implements android.location.LocationListener, android.location.GpsStatus.Listener,
        android.location.GpsStatus.NmeaListener, cz.maros.phonemodule.compat.SatSink, cz.maros.phonemodule.compat.SkySink,
        cz.maros.phonemodule.compat.Nmea.Sink {

    private static PhoneGps inst;

    public static synchronized PhoneGps get(Context c) {
        if (inst == null) inst = new PhoneGps(c.getApplicationContext());
        return inst;
    }

    private final Context app;
    private final Handler h = new Handler(Looper.getMainLooper());
    private final CopyOnWriteArrayList<Object> subs = new CopyOnWriteArrayList<Object>();
    private LocationManager lm;
    private Object gnssCb, nmeaCb;
    private boolean on;
    /** Diagnostika: kolikrat se GPS zapinala, od kdy bezi, posledni GPS a sitova poloha. */
    public volatile int starts;
    public volatile long onSince, lastGpsAt;
    public volatile Location lastGps, lastNet;
    public volatile int used = -1, seen = -1;
    public volatile String err = "";

    private PhoneGps(Context app) { this.app = app; }

    private final Runnable stopper = new Runnable() { public void run() { if (subs.isEmpty()) stop(); } };

    /** Obrazovka chce polohu (LocationListener, pripadne SatSink / SkySink / Nmea.Sink / GpsStatus.Listener). */
    public void acquire(final Object sub) {
        h.removeCallbacks(stopper);
        if (!subs.contains(sub)) subs.add(sub);
        if (!on) start();
        h.post(new Runnable() { public void run() {                          // hned posledni znamy stav
            Location l = lastGps != null && System.currentTimeMillis() - lastGpsAt < 30000 ? lastGps : lastNet;
            if (l != null && sub instanceof android.location.LocationListener) ((android.location.LocationListener) sub).onLocationChanged(l);
            if (used >= 0 && sub instanceof cz.maros.phonemodule.compat.SatSink) ((cz.maros.phonemodule.compat.SatSink) sub).setSats(used, seen);
        } });
    }

    /** Obrazovka uz polohu nepotrebuje; GPS se vypne az keepMs po odhlaseni posledni. */
    public void release(Object sub, long keepMs) {
        subs.remove(sub);
        if (subs.isEmpty()) { h.removeCallbacks(stopper); h.postDelayed(stopper, Math.max(0, keepMs)); }
    }

    public boolean running() { return on; }

    private void start() {
        try {
            if (!cz.maros.phonemodule.CompatAccess.granted(app, "android.permission.ACCESS_FINE_LOCATION")) { err = "chybí oprávnění k poloze"; return; }
            lm = (LocationManager) app.getSystemService(Context.LOCATION_SERVICE);
            if (lm.isProviderEnabled(LocationManager.GPS_PROVIDER)) {
                lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000, 0, this, Looper.getMainLooper());
                if (cz.maros.phonemodule.CompatAccess.sdk() >= 24) {
                    gnssCb = cz.maros.phonemodule.CompatAccess.registerGnss(lm, this, h);
                    nmeaCb = cz.maros.phonemodule.CompatAccess.addNmea(lm, this, h);
                } else { lm.addGpsStatusListener(this); lm.addNmeaListener(this); }
            } else err = "GPS je v telefonu vypnutá";
            if (lm.isProviderEnabled(LocationManager.NETWORK_PROVIDER))
                lm.requestLocationUpdates(LocationManager.NETWORK_PROVIDER, 5000, 0, this, Looper.getMainLooper());
            on = true; starts++; onSince = System.currentTimeMillis();
            if (lastGps == null) {                                             // posledni znama poloha systemu (okamzite neco v mape)
                try { Location l = lm.getLastKnownLocation(LocationManager.GPS_PROVIDER); if (l != null) { lastGps = l; lastGpsAt = l.getTime(); } } catch (Throwable ignored) { }
            }
        } catch (Throwable t) { err = String.valueOf(t.getMessage()); }
    }

    private void stop() {
        if (!on || lm == null) return;
        try { lm.removeUpdates(this); } catch (Throwable ignored) { }
        try {
            if (gnssCb != null) cz.maros.phonemodule.CompatAccess.unregisterGnss(lm, gnssCb); else lm.removeGpsStatusListener(this);
            if (nmeaCb != null) cz.maros.phonemodule.CompatAccess.removeNmea(lm, nmeaCb); else lm.removeNmeaListener(this);
        } catch (Throwable ignored) { }
        gnssCb = nmeaCb = null; on = false;
    }

    /** Pri chybejicim opravneni: po udeleni zkusit znovu. */
    public void retry() { if (!on && !subs.isEmpty()) start(); }

    // ------------------------------------------------------------ rozesilani

    public void onLocationChanged(Location l) {
        if (LocationManager.GPS_PROVIDER.equals(l.getProvider())) { lastGps = l; lastGpsAt = System.currentTimeMillis(); } else lastNet = l;
        for (Object s : subs) if (s instanceof android.location.LocationListener) { try { ((android.location.LocationListener) s).onLocationChanged(l); } catch (Throwable ignored) { } }
    }

    public void onStatusChanged(String p, int st, Bundle b) { }
    public void onProviderEnabled(String p) { if (!on) h.post(new Runnable() { public void run() { retry(); } }); }
    public void onProviderDisabled(String p) { }

    public void setSats(int u, int s) {
        used = u; seen = s;
        for (Object o : subs) if (o instanceof cz.maros.phonemodule.compat.SatSink) { try { ((cz.maros.phonemodule.compat.SatSink) o).setSats(u, s); } catch (Throwable ignored) { } }
    }

    public void sky(int n, int[] cons, int[] svid, float[] cn0, float[] el, float[] az, boolean[] u, float[] fq) {
        for (Object o : subs) if (o instanceof cz.maros.phonemodule.compat.SkySink) { try { ((cz.maros.phonemodule.compat.SkySink) o).sky(n, cons, svid, cn0, el, az, u, fq); } catch (Throwable ignored) { } }
    }

    public void onNmea(String m) {
        for (Object o : subs) if (o instanceof cz.maros.phonemodule.compat.Nmea.Sink) { try { ((cz.maros.phonemodule.compat.Nmea.Sink) o).onNmea(m); } catch (Throwable ignored) { } }
    }

    public void onNmeaReceived(long ts, String m) { onNmea(m); }

    public void onGpsStatusChanged(int ev) {
        for (Object o : subs) if (o instanceof android.location.GpsStatus.Listener) { try { ((android.location.GpsStatus.Listener) o).onGpsStatusChanged(ev); } catch (Throwable ignored) { } }
    }
}
