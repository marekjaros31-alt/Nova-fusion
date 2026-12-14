package cz.maros.phonemodule.operator;

import android.app.Notification;
import android.app.PendingIntent;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.os.Handler;
import android.os.IBinder;

import java.util.Locale;

/**
 * Stahovani offline oblasti na pozadi jako sluzba v popredi: oznameni s procenty, rychlosti a odhadem casu;
 * system ji neukonci, kdyz se zavre panel nebo zhasne obrazovka. Konci sama, kdyz jsou fronty prazdne.
 * Mezipameti drzi pres SharedMaps (stejne instance jako mapa).
 */
public class MapDownloadService extends Service {
    private static final int ID = 7;
    private final Handler h = new Handler();
    private final TileCache.Listener lis = new TileCache.Listener() { public void onTile() { } };
    private long lastT, lastBytes, lastDone = -1;
    private double rateB = -1, rateT = -1;
    private int idle;

    public static void start(Context c) {
        try { cz.maros.phonemodule.Compat.startFgService(c, new Intent(c, MapDownloadService.class)); } catch (Throwable ignored) { }
    }

    @Override public IBinder onBind(Intent i) { return null; }

    @Override
    public void onCreate() {
        super.onCreate();
        SharedMaps.acquire(getApplicationContext(), lis);
        cz.maros.phonemodule.Compat.startForegroundData(this, ID, build("Stahování map", "Připravuji…", -1));
        h.post(tick);
    }

    @Override
    public int onStartCommand(Intent i, int flags, int id) { idle = 0; return START_NOT_STICKY; }

    @Override
    public void onDestroy() {
        h.removeCallbacks(tick);
        SharedMaps.release(lis);
        super.onDestroy();
    }

    private Notification build(String title, String text, int pct) {
        Intent it = new Intent(this, DataActivity.class);
        PendingIntent pi = PendingIntent.getActivity(this, 0, it, cz.maros.phonemodule.Compat.immutableFlag());
        return cz.maros.phonemodule.Compat.progressNotification(this, title, text, pi, pct);
    }

    private final Runnable tick = new Runnable() { public void run() {
        try {
            TileCache t = SharedMaps.tiles();
            DemCache dm = SharedMaps.dem();
            OsmLayer os = SharedMaps.osm();
            long remain = (long) (t != null ? t.prefetchPending() : 0) + (dm != null ? dm.pendingCount() : 0) + (os != null ? os.pendingCount() : 0);
            long total;
            synchronized (DataActivity.Task.class) { total = DataActivity.Task.total; }
            long now = System.currentTimeMillis(), bytes = TileCache.NET_BYTES.get(), done = Math.max(0, total - remain);
            if (lastT > 0) {
                double dt = Math.max(0.5, (now - lastT) / 1000.0);
                double rb = (bytes - lastBytes) / dt, rt = lastDone >= 0 ? Math.max(0, done - lastDone) / dt : 0;
                rateB = rateB < 0 ? rb : rateB * 0.7 + rb * 0.3;
                rateT = rateT < 0 ? rt : rateT * 0.7 + rt * 0.3;
            }
            lastT = now; lastBytes = bytes; lastDone = done;
            if (remain == 0) {
                if (++idle >= 3) {                                                   // hotovo (3 s bez fronty)
                    synchronized (DataActivity.Task.class) { DataActivity.Task.total = 0; }
                    cz.maros.phonemodule.Compat.notifyDone(MapDownloadService.this, ID + 1, "Mapy staženy", total > 0 ? String.format(Locale.US, "%d dlaždic, %s", total, mb(bytes - DataActivity.Task.bytes0)) : "Hotovo");
                    stopSelf();
                    return;
                }
            } else idle = 0;
            int pct = total > 0 ? (int) Math.min(100, done * 100 / total) : -1;
            String eta = rateT > 0.3 ? " · zbývá ~" + DataActivity.dur((long) (remain / rateT)) : t != null && t.offline() ? " · čeká na internet" : "";
            String txt = String.format(Locale.US, "%s%d / %d · %.2f MB/s · %.0f dlaždic/s%s", pct >= 0 ? pct + " % · " : "", done, total, Math.max(0, rateB) / 1048576.0, Math.max(0, rateT), eta);
            cz.maros.phonemodule.Compat.notifyNow(MapDownloadService.this, ID, build("Stahování offline map", txt, pct));
        } catch (Throwable ignored) { }
        h.postDelayed(this, 2000);
    } };

    static String mb(long b) { return b >= (1L << 30) ? String.format(Locale.US, "%.2f GB", b / (double) (1L << 30)) : String.format(Locale.US, "%.0f MB", b / 1048576.0); }
}
