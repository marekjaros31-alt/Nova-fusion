package cz.maros.phonemodule;

import android.app.Notification;
import android.app.PendingIntent;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.content.pm.PackageInfo;
import android.net.wifi.WifiManager;
import android.os.Handler;
import android.os.IBinder;
import android.os.PowerManager;
import android.os.SystemClock;
import android.util.Log;

import cz.maros.phonemodule.http.HttpServer;

import java.io.IOException;

/**
 * Background service that owns everything: web server, camera, sensors,
 * files and UDP. Runs in the foreground (notification) so Android keeps it alive.
 */
public class ModuleService extends Service {

    public static final int HTTP_PORT = 8080;
    private static final String TAG = "MarosSvc";

    private static volatile ModuleService instance;

    public static ModuleService get() { return instance; }

    Handler main;
    HttpServer http;
    ApiRouter router;
    CameraCtl cam;
    SensorHub sensors;
    FileApi files;
    TileStore tiles;
    TrackLog track;
    SlamEngine slam;
    D800Link d800;
    D800Slam d800slam;
    private volatile boolean d800Run;
    public final Geofence fence = new Geofence();
    java.io.File fenceFile() { return new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/geofence.json"); }
    void fenceLoad() {
        try { java.io.File f = fenceFile(); if (!f.exists()) return; byte[] b = new byte[(int) f.length()]; java.io.FileInputStream in = new java.io.FileInputStream(f); try { int o = 0; while (o < b.length) { int r = in.read(b, o, b.length - o); if (r < 0) break; o += r; } } finally { in.close(); }
            fence.set(new org.json.JSONObject(new String(b, "UTF-8"))); } catch (Throwable e) { android.util.Log.w("MAROS", "geofence: " + e); }
    }
    public void fenceSave() throws Exception {
        java.io.File f = fenceFile(); f.getParentFile().mkdirs(); java.io.FileOutputStream o = new java.io.FileOutputStream(f);
        try { o.write(fence.json().toString().getBytes("UTF-8")); } finally { o.close(); }
    }
    Navigator nav;
    UdpLink udp;
    LidarLink lidar;
    Lidar3D lidar3d;
    PanTiltLink head;
    GnssNodes gnodes;                 // uzly GNSS na ESP32 (telemetrie UDP 4216, A-GNSS prikazy 4217)
    private WifiManager.MulticastLock bcastLock;
    String version = "?";
    long startedAt;
    volatile String httpError = "";

    private PowerManager pm;
    private PowerManager.WakeLock cpuLock;
    private PowerManager.WakeLock dimLock;
    private WifiManager.WifiLock wifiLock;
    private volatile boolean alive;
    private String lastUrl = "";

    public boolean isAlive() { return alive; }

    @Override
    public void onCreate() {
        super.onCreate();
        instance = this;
        alive = true;
        startedAt = SystemClock.uptimeMillis();
        main = new Handler();
        try {
            PackageInfo pi = getPackageManager().getPackageInfo(getPackageName(), 0);
            version = pi.versionName;
        } catch (Exception ignored) { }

        pm = (PowerManager) getSystemService(Context.POWER_SERVICE);
        cpuLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "maros:cpu");
        cpuLock.acquire();
        //noinspection deprecation
        // ztlumeny displej; ACQUIRE_CAUSES_WAKEUP = kdyz uz zhasl, rozsviti ho (Android 2.3 bez displeje kameru zastavi)
        dimLock = pm.newWakeLock(PowerManager.SCREEN_DIM_WAKE_LOCK | PowerManager.ACQUIRE_CAUSES_WAKEUP, "maros:cam");
        dimLock.setReferenceCounted(false);
        WifiManager wm = (WifiManager) getSystemService(Context.WIFI_SERVICE);
        // Android 3.1+: FULL_HIGH_PERF (3) = Wi-Fi bez usporneho rezimu i se zhasnutym displejem (jinak zpozdeni a ztraty UDP podvozku)
        wifiLock = wm.createWifiLock(android.os.Build.VERSION.SDK_INT >= 12 ? 3 : WifiManager.WIFI_MODE_FULL, "maros:wifi");
        wifiLock.acquire();

        cam = new CameraCtl(this, main);
        sensors = new SensorHub(this, main);
        files = new FileApi(this);
        tiles = new TileStore(this);
        tiles.trimAsync();
        track = new TrackLog(getFilesDir());
        udp = new UdpLink(this, version, HTTP_PORT);
        udp.start();
        lidar = new LidarLink();
        lidar.start();
        slam = new SlamEngine(this);     // SLAM z LiDARu (bezi sam, jakmile chodi skeny)
        d800 = new D800Link();           // D800 (STL-27L) plne rozliseni po WiFi (MD8)
        d800.start();
        d800slam = new D800Slam();       // novy ROS2 SLAM pro D800 (prepinani rezimu Hector / slam_toolbox / Cartographer)
        startD800Feeder();
        head = new PanTiltLink();
        head.start();
        slam.start();
        nav = new Navigator(this);      // autonomni jizda po SLAM mape (stoji, dokud ji nekdo nespusti)
        nav.start();
        fenceLoad();
        udp.gate = new UdpLink.DriveGate() { public double scale(int sg, double mag, double hdg, boolean rel, boolean st) {   // ToF záchranná brzda + hranice oblasti hlídají každý povel podvozku
            Navigator nv = nav; if (nv == null) return 1;
            double k = 1;
            if (sg > 0 && !st) k = nv.tof.gate(nv.tofFront(), nv.groundSpeed(), mag * nv.cmdSpeedK(), true);
            if (k == 0 || !fence.active()) return k;
            double[] g = nv.gps(); double dir;
            if (Double.isNaN(hdg)) dir = nv.headingNorth(); else dir = rel ? nv.northOfImu(hdg) : hdg;
            if (!Double.isNaN(dir) && sg < 0) dir = (dir + 180) % 360;
            return Math.min(k, fence.gate(g[0], g[1], Double.isNaN(g[2]) ? 9 : g[2], dir, st, sg, android.os.SystemClock.uptimeMillis()));
        } };
        router = new ApiRouter(this);
        try { bcastLock = wm.createMulticastLock("maros:gnss"); bcastLock.setReferenceCounted(false); bcastLock.acquire(); } catch (Throwable ignored) { }   // nektere telefony bez nej zahazuji broadcast
        gnodes = new GnssNodes(new GnssNodes.Pos() {
            public double[] module() {
                try {
                    org.json.JSONObject g = sensors.gpsJson();
                    if (!g.optBoolean("fix")) return null;
                    double alt = g.optDouble("altMsl", Double.NaN);
                    return new double[] { g.optDouble("lat"), g.optDouble("lon"), Double.isNaN(alt) ? 0 : alt, Math.max(5, g.optDouble("acc", 50)) };
                } catch (Throwable e) { return null; }
            }
            public double[] operator() {
                org.json.JSONObject o = router.operatorJson();
                if (o == null || o.optLong("ageMs", 0) > 120000) return null;
                double alt = o.optDouble("alt", Double.NaN);
                return new double[] { o.optDouble("lat"), o.optDouble("lon"), Double.isNaN(alt) ? 0 : alt, Math.max(5, o.optDouble("acc", 50)) };
            }
        }, new java.io.File(getFilesDir(), "agnss.json"));
        gnodes.start();
        lidar3d = new Lidar3D(new Lidar3D.Pose() {        // panel 3D lidar: prostorovy sken z jednoho / dvou lidaru
            public double[] slam() { try { double[] p = slam.pose(); return p != null && p[6] < 10 ? new double[] { p[0], p[1], p[2] } : null; } catch (Throwable e) { return null; } }
            public double[] gps() {
                try {
                    double[] r = gnodes.bestFix(gnodes.now());
                    if (nav != null) { FlowFusion f = nav.fusion; if (f.have && (f.src == 1 || f.src == 2)) return new double[] { f.lat(), f.lon(), r != null && r.length > 2 ? r[2] : 0, f.sigma }; }   // fúze RTK + optický tok (bez SLAM)
                    if (r != null) return r;
                    org.json.JSONObject g = sensors.gpsJson();
                    if (!g.optBoolean("fix") || g.optLong("locAge", 99) > 3) return null;
                    return new double[] { g.optDouble("lat"), g.optDouble("lon"), g.optDouble("alt", 0), g.optDouble("acc", 10) };
                } catch (Throwable e) { return null; }
            }
        });
        lidar.sink = new LidarLink.ScanSink() { public void scan(int src, int[] mm, long now, double[] imu, double[] att) { lidar3d.onScan(src, mm, now, imu, att); } };
        gnodes.navSink = new GnssNodes.NavSink() { public void nav(String node, org.json.JSONObject o, long now) { lidar3d.onFlow(o, android.os.SystemClock.uptimeMillis()); if (nav != null) nav.fusionNav(node, o, android.os.SystemClock.uptimeMillis()); } };
        startNeckSender();
        startOdoHeadingSender();
        try { cz.maros.phonemodule.operator.RadioLogSync.get(this).start(); } catch (Throwable t) { Log.w(TAG, "radio log sync", t); }   // GPS logger base -> CSV na pozadi
        http = new HttpServer(HTTP_PORT, router);
        startHttp();
        goForeground();
        main.postDelayed(tick, 2000);
        main.postDelayed(trackTick, 1000);
    }

    private void startHttp() {
        try {
            http.start();
            httpError = "";
        } catch (IOException e) {
            httpError = String.valueOf(e);
            Log.e(TAG, "http", e);
            // port still held by a dying instance: retry
            main.postDelayed(new Runnable() { public void run() { if (alive) startHttp(); } }, 3000);
        }
    }

    private Notification buildNotification() {
        Intent open = new Intent(this, MainActivity.class);
        PendingIntent pi = PendingIntent.getActivity(this, 0, open, Compat.immutable());
        return Compat.notification(this, "MAROS Phone Module " + version, url(), pi, false);
    }

    private void goForeground() {
        Compat.startForeground(this, 1, buildNotification());
    }

    /**
     * Called when the app comes to the front: Android 14 only lets a service
     * use the camera / location if they were declared while the app was visible.
     */
    public void refreshForeground() {
        goForeground();
    }

    /** Keeps the screen dimmed-on while the camera runs (preview may stop with the screen off). */
    /** Trasa robota: GPS modulu kazdou sekundu (bod az po posunu o 1 m). */
    private final Runnable trackTick = new Runnable() {
        public void run() {
            try {
                org.json.JSONObject g = sensors.gpsJson();
                if (g.optBoolean("fix")) track.robot(g.optDouble("lat"), g.optDouble("lon"), g.optDouble("acc", 0), g.optDouble("altMsl", Double.NaN));
                track.maybeSave(false);
            } catch (Throwable ignored) { }
            if (alive) main.postDelayed(this, 1000);
        }
    };

    private final Runnable tick = new Runnable() {
        public void run() {
            boolean camOn = cam.isRunning();
            // displej: stare telefony (Android 2.3) bez displeje kameru zastavi -> drzet ho zapnuty (ztlumeny),
            // dokud modul nekdo pouziva (kamera, stream, udalosti) a jeste 2 minuty potom; "always" = porad; "system" = nedrzet
            long now = SystemClock.uptimeMillis();
            if (camOn || cam.getClients() > 0 || (router != null && (router.getStreamClients() > 0 || router.getEventClients() > 0))) lastUseAt = now;
            String mode = screenMode();
            boolean needDim = "always".equals(mode) || ("auto".equals(mode) && Compat.SDK < 21 && now - lastUseAt < 120000);
            //noinspection deprecation
            if (needDim && dimLock.isHeld() && !pm.isScreenOn()) dimLock.release();     // zhasnuto tlacitkem: znovu rozsvitit
            if (needDim && !dimLock.isHeld()) dimLock.acquire();
            else if (!needDim && dimLock.isHeld()) dimLock.release();
            String u = url();
            if (!u.equals(lastUrl)) { lastUrl = u; goForeground(); }
            main.postDelayed(this, 2000);
        }
    };

    private long lastUseAt;

    /** Displej modulu: "auto" (pri pouzivani, jen Android 2.3-4.4), "always" (porad zapnuty, ztlumeny), "system" (podle systemu). */
    public String screenMode() { return getSharedPreferences("maros", Context.MODE_PRIVATE).getString("screen", "auto"); }

    public void setScreenMode(String m) {
        if (!"auto".equals(m) && !"always".equals(m) && !"system".equals(m)) return;
        getSharedPreferences("maros", Context.MODE_PRIVATE).edit().putString("screen", m).commit();
        main.removeCallbacks(tick);
        main.post(tick);
    }

    @SuppressWarnings("deprecation")
    public void wakeScreen(long ms) {
        PowerManager.WakeLock w = pm.newWakeLock(PowerManager.SCREEN_BRIGHT_WAKE_LOCK
                | PowerManager.ACQUIRE_CAUSES_WAKEUP | PowerManager.ON_AFTER_RELEASE, "maros:wake");
        w.acquire(ms);
    }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        return START_STICKY;
    }

    /** Vlákno, které z D800Link bere hotové otáčky a plní je do nového D800 SLAMu. Bez odometrie (zatím) – spoléhá na scan-matching. */
    /** Režim odometrie podvozku „kurz z telefonu modulu“: kurz IMU telefonu 10× za s (podvozek ho bere jen čerstvý, jinak své IMU). */
    private void startOdoHeadingSender() {
        Thread t = new Thread(new Runnable() { public void run() {
            while (alive) {                                       // skončí se službou (jinak by se po restartu služby vlákna množila)
                try { Thread.sleep(100); } catch (InterruptedException e) { return; }
                try {
                    org.json.JSONObject ch = udp.chassis();
                    org.json.JSONArray dc = ch != null ? ch.optJSONArray("dcfg") : null;
                    if (dc == null || dc.length() < 18 || dc.optInt(17) != 2 || ch.optLong("ageMs", 9999) > 3000) continue;
                    sensors.touch();
                    org.json.JSONObject im = sensors.imuJson();
                    if (im.has("heading")) udp.sendOdoHeading(im.optDouble("heading"));
                } catch (Throwable ignored) { }
            }
        } }, "odo-heading");
        t.setDaemon(true); t.start();
    }

    /** Řízení krokového motoru krku LiDAR Bridge z panelu 3D lidar: povel každých 500 ms (bridge drží pronájem 1,5 s), po vypnutí 3× stop. */
    private void startNeckSender() {
        Thread t = new Thread(new Runnable() { public void run() {
            java.net.DatagramSocket ds = null; int seq = 0, stops = 0;
            while (alive) {
                try { Thread.sleep(500); } catch (InterruptedException e) { break; }
                try {
                    Lidar3D l = lidar3d; if (l == null) continue;
                    if (!l.neckOn && stops <= 0) continue;
                    String ip = lidar.fromOf(0);
                    if (ip == null || ip.length() == 0) continue;
                    if (ds == null) ds = new java.net.DatagramSocket();
                    byte[] b = l.neckJson(++seq).getBytes("UTF-8");
                    ds.send(new java.net.DatagramPacket(b, b.length, java.net.InetAddress.getByName(ip), 4210));
                    stops = l.neckOn ? 3 : stops - 1;
                } catch (Throwable e) { if (ds != null) { ds.close(); ds = null; } }
            }
            if (ds != null) ds.close();
        } }, "neck-cmd");
        t.setDaemon(true); t.start();
    }

    private void startD800Feeder() {
        d800Run = true;
        Thread t = new Thread(new Runnable() {
            public void run() {
                D800Link.Cloud c = new D800Link.Cloud(); long last = -1;
                while (d800Run) {
                    try {
                        long cnt = d800.copy(c);
                        if (cnt != 0 && cnt != last && c.n >= 30) { last = cnt; d800slam.process(c.ang, c.dist, c.n, 0.1); }
                        Thread.sleep(40);
                    } catch (InterruptedException e) { break; } catch (Throwable ignored) { }
                }
            }
        }, "d800-slam"); t.setDaemon(true); t.start();
    }

    @Override
    public void onDestroy() {
        alive = false;
        main.removeCallbacks(tick);
        main.removeCallbacks(trackTick);
        if (track != null) track.maybeSave(true);
        if (http != null) http.stop();
        if (udp != null) udp.stop();
        if (lidar != null) lidar.stop();
        d800Run = false;
        if (d800 != null) d800.stop();
        if (nav != null) { nav.stop("modul se vypíná"); nav.quit(); }
        if (slam != null) slam.quit();
        if (head != null) head.stop();
        if (gnodes != null) gnodes.stop();
        cz.maros.phonemodule.operator.RadioLogSync.get(this).stop();
        if (bcastLock != null && bcastLock.isHeld()) bcastLock.release();
        if (cam != null) cam.shutdown();
        if (sensors != null) sensors.shutdown();
        if (dimLock != null && dimLock.isHeld()) dimLock.release();
        if (cpuLock != null && cpuLock.isHeld()) cpuLock.release();
        if (wifiLock != null && wifiLock.isHeld()) wifiLock.release();
        stopForeground(true);
        instance = null;
        super.onDestroy();
    }

    @Override
    public IBinder onBind(Intent intent) { return null; }

    public String url() {
        String ip = sensors.getIp();
        return ip.length() == 0 || ip.equals("0.0.0.0") ? "(není Wi-Fi)" : "http://" + ip + ":" + HTTP_PORT;
    }
}
