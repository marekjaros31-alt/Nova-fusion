package cz.maros.phonemodule;

import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.location.GpsSatellite;
import android.location.GpsStatus;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.net.wifi.WifiInfo;
import android.net.wifi.WifiManager;
import android.os.BatteryManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;

import cz.maros.phonemodule.compat.SatSink;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.List;

/**
 * IMU (accelerometer, compass, gyro if present), GPS, battery and Wi-Fi.
 * Sensors and GPS run only while some web client is reading them
 * (switched off automatically 30 s after the last request).
 */
public class SensorHub implements SensorEventListener, LocationListener, GpsStatus.Listener, SatSink,
        GpsStatus.NmeaListener, cz.maros.phonemodule.compat.Nmea.Sink, cz.maros.phonemodule.compat.SkySink {

    private static final long IDLE_OFF_MS = 30000;

    private final Context ctx;
    private final Handler main;
    private final SensorManager sm;
    private final LocationManager lm;
    private final WifiManager wifi;

    private volatile boolean active;
    private volatile long lastTouch;

    // IMU (guarded by this)
    private final float[] acc = new float[3];
    private final float[] grav = new float[3];
    private final float[] mag = new float[3];
    private final float[] gyro = new float[3];
    private final float[] rot = new float[9];
    private final float[] incl = new float[9];
    private final float[] ori = new float[3];
    private boolean haveAcc, haveMag, haveGyro;
    private long gyroT;
    private double yawSumDeg;

    /** Soucet zmen kurzu z gyroskopu [st] od startu (NaN = gyroskop neni). SLAM si bere rozdil mezi skeny. */
    public synchronized double yawSum() { return haveGyro ? yawSumDeg : Double.NaN; }
    private double yawRateDeg;
    /** Okamzita rychlost otaceni kolem svisle osy [st/s, po smeru hodin], lehce vyhlazena; NaN = bez gyra. */
    public synchronized double yawRate() { return haveGyro ? yawRateDeg : Double.NaN; }
    private float light = -1, prox = -1, proxMax = 5f;

    // mounting: which device axis points up. Default = landscape with the top of the phone
    // to the left (+X up). Detected automatically with hysteresis.
    private static final double[][] MOUNT_UP = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 } };
    private static final String[] MOUNT_NAME = { "na šířku", "na šířku (otočeně)", "na výšku", "na výšku (hlavou dolů)" };
    private int mount = 0;

    private void updateMount() {
        int best = Math.abs(grav[0]) >= Math.abs(grav[1]) ? (grav[0] >= 0 ? 0 : 1) : (grav[1] >= 0 ? 2 : 3);
        double mag = best < 2 ? Math.abs(grav[0]) : Math.abs(grav[1]);
        // switch only when clearly standing on another edge (lying flat keeps the last mount)
        if (best != mount && mag > 7.0) mount = best;
    }

    static double dot(float[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

    static double[] cross(double[] a, double[] b) {
        return new double[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
    }
    private long imuCount;
    private volatile float imuHz;
    private long hzT0;
    private long hzN;

    // GPS
    private volatile Location loc;
    /** Kalmanuv filtr polohy (fuze GPS, Doppler, klid z IMU); vystup gpsJson je filtrovany. */
    public final GeoKalman kf = new GeoKalman();
    private final GeoKalman.StillDetector still = new GeoKalman.StillDetector();
    private long stillFed;
    private volatile int satsUsed, satsSeen;
    /** Diagnostika GPS: pocet hlaseni stavu druzic a vet NMEA od cipu, cas zapnuti GPS (uptime). */
    private volatile long statusN, nmeaN, gpsStartAt;
    // nadmorska vyska z NMEA GGA (nad geoidem, sedi s vyskovou mapou)
    private volatile double altMsl = Double.NaN, geoidSep = Double.NaN;
    private volatile long altMslAt;
    private Object nmeaCb;

    /** Android 2.3-6. */
    public void onNmeaReceived(long timestamp, String nmea) { onNmea(nmea); }

    /** Satelity po systemech a pasmech, kvalita fixu (RTK) – /api/gnss. */
    public final GnssSky sky = new GnssSky();

    public void sky(int n, int[] cons, int[] svid, float[] cn0, float[] el, float[] az, boolean[] used, float[] freqHz) {
        sky.fromAndroid(n, cons, svid, cn0, el, az, used, freqHz, SystemClock.uptimeMillis());
    }

    /** Diagnostika GNSS pro /api/gnss. */
    public JSONObject gnssJson() throws JSONException {
        JSONObject o = sky.json(SystemClock.uptimeMillis());
        int[] us = satCounts(); o.put("satsUsed", us[0]); o.put("satsSeen", us[1]);
        String dg = gpsDiag(us[1]); if (dg.length() > 0) o.put("gpsDiag", dg);
        o.put("gps", gpsJson());
        return o;
    }

    public void onNmea(String msg) {
        nmeaN++;
        sky.nmea(msg, SystemClock.uptimeMillis());
        double[] g = cz.maros.phonemodule.compat.Nmea.parseGga(msg);
        if (g == null) return;
        altMsl = g[0];
        if (!Double.isNaN(g[1])) geoidSep = g[1];
        altMslAt = SystemClock.uptimeMillis();
    }
    private volatile long fixTime;
    private Object gnssCb;

    // battery / wifi (refreshed every 2 s)
    private volatile JSONObject battery = new JSONObject();
    private volatile JSONObject wifiJson = new JSONObject();

    private final String sensorList;

    public SensorHub(Context ctx, Handler main) {
        this.ctx = ctx;
        this.main = main;
        sm = (SensorManager) ctx.getSystemService(Context.SENSOR_SERVICE);
        lm = (LocationManager) ctx.getSystemService(Context.LOCATION_SERVICE);
        wifi = (WifiManager) ctx.getSystemService(Context.WIFI_SERVICE);
        JSONArray a = new JSONArray();
        List<Sensor> all = sm.getSensorList(Sensor.TYPE_ALL);
        if (all != null) for (Sensor s : all) a.put(s.getName() + " (" + s.getVendor() + ")");
        sensorList = a.toString();
        main.post(periodic);
    }

    /** Called by every API request that needs sensor data. */
    public void touch() {
        lastTouch = SystemClock.uptimeMillis();
        if (!active) main.post(new Runnable() { public void run() { startSensors(); } });
    }

    public boolean isActive() { return active; }

    private final Runnable periodic = new Runnable() {
        public void run() {
            refreshBattery();
            refreshWifi();
            if (active && !gpsOn) startGps();                                   // GPS zapnuta v nastaveni az pozdeji
            if (active && SystemClock.uptimeMillis() - lastTouch > IDLE_OFF_MS) stopSensors();
            main.postDelayed(this, 2000);
        }
    };

    private void startSensors() {
        if (active) return;
        active = true;
        reg(Sensor.TYPE_ACCELEROMETER);
        reg(Sensor.TYPE_MAGNETIC_FIELD);
        reg(Sensor.TYPE_GYROSCOPE);
        reg(Sensor.TYPE_LIGHT);
        reg(Sensor.TYPE_PROXIMITY);
        hzT0 = SystemClock.uptimeMillis();
        hzN = 0;
        gpsOn = false;
        startGps();
        try {
            if (lm.isProviderEnabled(LocationManager.NETWORK_PROVIDER)) {
                lm.requestLocationUpdates(LocationManager.NETWORK_PROVIDER, 5000, 0, this, main.getLooper());
            }
        } catch (Throwable ignored) { }
    }

    /** GPS je registrovana (drive se pri vypnute GPS v nastaveni uz nikdy nezkusila znovu). */
    private volatile boolean gpsOn;
    public volatile String gpsErr = "";
    private boolean aided;

    /** Zapnout GPS, kdyz jeste nebezi (pri startu, po zapnuti v nastaveni, a kontrola kazde 2 s). */
    private void startGps() {
        if (!active || gpsOn) return;
        try {
            if (!lm.isProviderEnabled(LocationManager.GPS_PROVIDER)) { gpsErr = "GPS je v nastavení telefonu vypnutá"; return; }
            lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000, 0, this, main.getLooper());
            if (Compat.SDK >= 24) { gnssCb = Compat.registerGnss(lm, this, main); nmeaCb = Compat.addNmea(lm, this, main); }
            else { lm.addGpsStatusListener(this); lm.addNmeaListener(this); }
            gpsOn = true; gpsErr = ""; gpsStartAt = SystemClock.uptimeMillis();
            if (!aided) {                                                        // stary telefon: systemova asistence (XTRA + cas), zkracuje studeny start
                aided = true;
                try { lm.sendExtraCommand(LocationManager.GPS_PROVIDER, "force_time_injection", null); } catch (Throwable ignored) { }
                try { lm.sendExtraCommand(LocationManager.GPS_PROVIDER, "force_xtra_injection", null); } catch (Throwable ignored) { }
            }
        } catch (Throwable t) { gpsErr = "GPS: " + t.getMessage(); }
    }

    private void reg(int type) {
        Sensor s = sm.getDefaultSensor(type);
        if (s != null && type == Sensor.TYPE_PROXIMITY) proxMax = s.getMaximumRange();
        if (s != null) sm.registerListener(this, s, SensorManager.SENSOR_DELAY_GAME, main);
    }

    private void stopSensors() {
        active = false;
        try { sm.unregisterListener(this); } catch (Throwable ignored) { }
        try { lm.removeUpdates(this); } catch (Throwable ignored) { }
        gpsOn = false;
        try {
            if (gnssCb != null) Compat.unregisterGnss(lm, gnssCb);
            else if (Compat.SDK < 24) lm.removeGpsStatusListener(this);
            if (nmeaCb != null) Compat.removeNmea(lm, nmeaCb);
            else if (Compat.SDK < 24) lm.removeNmeaListener(this);
        } catch (Throwable ignored) { }
        gnssCb = null;
        nmeaCb = null;
        imuHz = 0;
    }

    public void shutdown() {
        main.removeCallbacks(periodic);
        main.post(new Runnable() { public void run() { stopSensors(); } });
    }

    // ------------------------------------------------------------ sensor callbacks

    public void onSensorChanged(SensorEvent e) {
        synchronized (this) {
            switch (e.sensor.getType()) {
                case Sensor.TYPE_ACCELEROMETER:
                    System.arraycopy(e.values, 0, acc, 0, 3);
                    still.acc(e.values[0], e.values[1], e.values[2], SystemClock.uptimeMillis());
                    final float a = 0.85f;
                    if (!haveAcc) { System.arraycopy(e.values, 0, grav, 0, 3); }
                    else for (int i = 0; i < 3; i++) grav[i] = a * grav[i] + (1 - a) * e.values[i];
                    haveAcc = true;
                    imuCount++;
                    hzN++;
                    break;
                case Sensor.TYPE_MAGNETIC_FIELD:
                    System.arraycopy(e.values, 0, mag, 0, 3);
                    haveMag = true;
                    break;
                case Sensor.TYPE_GYROSCOPE:
                    System.arraycopy(e.values, 0, gyro, 0, 3);
                    haveGyro = true;
                    still.gyro(e.values[0], e.values[1], e.values[2], SystemClock.uptimeMillis());
                    // otoceni kolem svisle osy (gravitace) -> zmena kurzu ve stupnich (soucet pro SLAM)
                    if (haveAcc && gyroT > 0) {
                        double gn = Math.sqrt(grav[0] * grav[0] + grav[1] * grav[1] + grav[2] * grav[2]);
                        double dt = (e.timestamp - gyroT) * 1e-9;
                        if (gn > 5 && dt > 0 && dt < 0.2) {
                            double up = (gyro[0] * grav[0] + gyro[1] * grav[1] + gyro[2] * grav[2]) / gn;   // rad/s, proti smeru hodin shora
                            double r = -Math.toDegrees(up);
                            synchronized (this) { yawSumDeg -= Math.toDegrees(up * dt); yawRateDeg += (r - yawRateDeg) * Math.min(1, dt / 0.03); }   // kurz roste po smeru hodin
                        }
                    }
                    gyroT = e.timestamp;
                    break;
                case Sensor.TYPE_LIGHT:
                    light = e.values[0];
                    break;
                case Sensor.TYPE_PROXIMITY:
                    prox = e.values[0];
                    break;
            }
            long now = SystemClock.uptimeMillis();
            if (now - stillFed >= 200) { stillFed = now; Boolean st = still.still(now); if (st != null) kf.setStill(st, now); }
            if (now - hzT0 >= 1000) {
                imuHz = hzN * 1000f / (now - hzT0);
                hzN = 0;
                hzT0 = now;
            }
        }
    }

    public void onAccuracyChanged(Sensor sensor, int accuracy) { }

    public void onLocationChanged(Location l) {
        Location old = loc;
        // keep GPS fixes in preference to network ones (unless GPS is stale)
        if (old != null && LocationManager.GPS_PROVIDER.equals(old.getProvider())
                && !LocationManager.GPS_PROVIDER.equals(l.getProvider())
                && System.currentTimeMillis() - old.getTime() < 10000) return;
        loc = l;
        fixTime = System.currentTimeMillis();
        long now = SystemClock.uptimeMillis();
        boolean gps = LocationManager.GPS_PROVIDER.equals(l.getProvider());
        boolean msl = !Double.isNaN(altMsl) && now - altMslAt < 5000;
        double h = msl ? altMsl : l.hasAltitude() ? l.getAltitude() : Double.NaN;
        Boolean st = still.still(now);
        if (st != null) kf.setStill(st, now);
        kf.update(now, l.getLatitude(), l.getLongitude(), l.hasAccuracy() ? l.getAccuracy() : -1,
                l.hasSpeed() ? l.getSpeed() : Double.NaN, l.hasBearing() ? l.getBearing() : Double.NaN,
                satsUsed > 0 ? satsUsed : -1, gps, h, msl, Double.NaN);
    }

    public void onStatusChanged(String provider, int status, Bundle extras) { }
    public void onProviderEnabled(String provider) { if (LocationManager.GPS_PROVIDER.equals(provider)) startGps(); }
    public void onProviderDisabled(String provider) { }

    public void setSats(int used, int seen) {
        statusN++;
        satsUsed = used;
        satsSeen = seen;
    }

    public void onGpsStatusChanged(int event) {
        if (event != GpsStatus.GPS_EVENT_SATELLITE_STATUS) return;
        statusN++;
        try {
            GpsStatus st = lm.getGpsStatus(null);
            int used = 0, seen = 0;
            int[] prn = new int[64]; float[] snr = new float[64], el = new float[64], az = new float[64]; boolean[] u = new boolean[64];
            for (GpsSatellite s : st.getSatellites()) {
                if (seen < 64) { prn[seen] = s.getPrn(); snr[seen] = s.getSnr(); el[seen] = s.getElevation(); az[seen] = s.getAzimuth(); u[seen] = s.usedInFix(); }
                seen++;
                if (s.usedInFix()) used++;
            }
            satsUsed = used;
            satsSeen = seen;
            sky.fromGpsStatus(Math.min(64, seen), prn, snr, el, az, u, SystemClock.uptimeMillis());
        } catch (Throwable ignored) { }
    }

    // ------------------------------------------------------------ battery / wifi

    private void refreshBattery() {
        try {
            Intent b = ctx.registerReceiver(null, new IntentFilter(Intent.ACTION_BATTERY_CHANGED));
            if (b == null) return;
            JSONObject o = new JSONObject();
            int level = b.getIntExtra(BatteryManager.EXTRA_LEVEL, -1);
            int scale = b.getIntExtra(BatteryManager.EXTRA_SCALE, 100);
            o.put("pct", scale > 0 ? level * 100 / scale : level);
            o.put("mv", b.getIntExtra(BatteryManager.EXTRA_VOLTAGE, 0));
            o.put("tempC", b.getIntExtra(BatteryManager.EXTRA_TEMPERATURE, 0) / 10.0);
            int plugged = b.getIntExtra(BatteryManager.EXTRA_PLUGGED, 0);
            o.put("plugged", plugged == BatteryManager.BATTERY_PLUGGED_AC ? "AC"
                    : plugged == BatteryManager.BATTERY_PLUGGED_USB ? "USB" : "");
            int st = b.getIntExtra(BatteryManager.EXTRA_STATUS, 0);
            o.put("charging", st == BatteryManager.BATTERY_STATUS_CHARGING || st == BatteryManager.BATTERY_STATUS_FULL);
            int health = b.getIntExtra(BatteryManager.EXTRA_HEALTH, 0);
            o.put("health", health == BatteryManager.BATTERY_HEALTH_GOOD ? "good"
                    : health == BatteryManager.BATTERY_HEALTH_OVERHEAT ? "overheat"
                    : health == BatteryManager.BATTERY_HEALTH_DEAD ? "dead"
                    : health == BatteryManager.BATTERY_HEALTH_OVER_VOLTAGE ? "overvoltage" : "?");
            battery = o;
        } catch (Throwable ignored) { }
    }

    private void refreshWifi() {
        try {
            JSONObject o = new JSONObject();
            WifiInfo wi = wifi.getConnectionInfo();
            if (wi != null) {
                o.put("ssid", wi.getSSID() == null ? "" : wi.getSSID());
                o.put("rssi", wi.getRssi());
                o.put("linkMbps", wi.getLinkSpeed());
                o.put("ip", ipString(wi.getIpAddress()));
            }
            wifiJson = o;
        } catch (Throwable ignored) { }
    }

    public static String ipString(int ip) {
        return (ip & 0xff) + "." + ((ip >> 8) & 0xff) + "." + ((ip >> 16) & 0xff) + "." + ((ip >> 24) & 0xff);
    }

    public String getIp() {
        try {
            WifiInfo wi = wifi.getConnectionInfo();
            if (wi != null && wi.getIpAddress() != 0) return ipString(wi.getIpAddress());
        } catch (Throwable ignored) { }
        // hotspot / tethering / no Wi-Fi info (Android 10+ without location)
        return Compat.anyLanIp();
    }

    // ------------------------------------------------------------ JSON

    // nulovani naklonu (panel IMU): odecte se od roll/pitch, ulozeno v telefonu modulu
    private double rawRoll, rawPitch; private boolean rawOk;
    private float zeroRoll = Float.NaN, zeroPitch = Float.NaN;

    private void loadZero() {
        if (!Float.isNaN(zeroRoll) || ctx == null) return;
        android.content.SharedPreferences p = ctx.getSharedPreferences("imu_zero", Context.MODE_PRIVATE);
        zeroRoll = p.getFloat("roll", 0); zeroPitch = p.getFloat("pitch", 0);
    }

    public synchronized boolean zeroNow() {
        loadZero();
        if (!rawOk) return false;
        zeroRoll = (float) rawRoll; zeroPitch = (float) rawPitch;
        ctx.getSharedPreferences("imu_zero", Context.MODE_PRIVATE).edit().putFloat("roll", zeroRoll).putFloat("pitch", zeroPitch).commit();
        return true;
    }

    public synchronized void clearZero() {
        zeroRoll = 0; zeroPitch = 0;
        ctx.getSharedPreferences("imu_zero", Context.MODE_PRIVATE).edit().remove("roll").remove("pitch").commit();
    }

    public JSONObject imuJson() throws JSONException {
        JSONObject o = new JSONObject();
        loadZero();
        synchronized (this) {
            o.put("ax", r2(acc[0])).put("ay", r2(acc[1])).put("az", r2(acc[2]));
            if (haveMag) o.put("mx", r1(mag[0])).put("my", r1(mag[1])).put("mz", r1(mag[2]));
            if (haveGyro) o.put("gx", r3(gyro[0])).put("gy", r3(gyro[1])).put("gz", r3(gyro[2]));
            if (haveAcc) {
                // Attitude relative to the CAMERA axis: the phone stands upright, rear camera
                // looks forward. Zero = camera horizontal, phone not tilted sideways.
                updateMount();
                double[] U = MOUNT_UP[mount];
                double[] F = { 0, 0, -1 };              // rear camera looks along -Z
                double[] L = cross(U, F);                // left of the camera
                double gu = dot(grav, U), gf = dot(grav, F), gl = dot(grav, L);
                double pitch = Math.toDegrees(Math.atan2(gf, Math.sqrt(gu * gu + gl * gl))); // + = camera up
                double roll = Math.toDegrees(Math.atan2(gl, gu));                            // + = right side down
                rawRoll = roll; rawPitch = pitch; rawOk = true;
                o.put("roll", r1((float) (roll - zeroRoll)));
                o.put("pitch", r1((float) (pitch - zeroPitch)));
                if (zeroRoll != 0 || zeroPitch != 0) o.put("zeroed", true);
                o.put("mount", MOUNT_NAME[mount]);
                // zrychleni v osach kamery (vpred / vlevo / nahoru), m/s^2 - nezavisle na tom, jak telefon v drzaku stoji
                o.put("af", r2((float) dot(acc, F)));
                o.put("al", r2((float) dot(acc, L)));
                o.put("au", r2((float) dot(acc, U)));
                if (haveGyro) {
                    // rates in the camera frame (rad/s): roll about forward, pitch about left, yaw about up
                    o.put("rollRate", r3((float) dot(gyro, F)));
                    o.put("pitchRate", r3((float) -dot(gyro, L)));
                    o.put("yawRate", r3((float) dot(gyro, U)));
                }
            }
            if (haveAcc && haveMag && SensorManager.getRotationMatrix(rot, incl, grav, mag)) {
                // heading of the camera axis (device -Z in world coordinates), independent of mounting
                double fe = -rot[2], fn = -rot[5];
                if (Math.abs(fe) + Math.abs(fn) > 0.2) {
                    double hdg = Math.toDegrees(Math.atan2(fe, fn));
                    if (hdg < 0) hdg += 360;
                    o.put("heading", r1((float) hdg));
                }
            }
            if (light >= 0) o.put("lux", r1(light));
            if (prox >= 0) {
                o.put("prox", r1(prox));
                // most proximity sensors are binary (0 / max range): "near" = something within a few cm
                o.put("near", prox < (proxMax > 0 ? proxMax : 5f) && prox < 5f);
            }
            o.put("hz", Math.round(imuHz));
            o.put("n", imuCount);
            o.put("gyro", haveGyro);
        }
        o.put("active", active);
        return o;
    }

    /** {pouzite, videne}: ze stavu druzic Androidu; kdyz ten nic nehlasi (nektere stare telefony), z vet NMEA (GSV/GSA, GGA). */
    private int[] satCounts() {
        int u = satsUsed, s = satsSeen;
        if (s > 0) return new int[] { u, s };
        try {
            org.json.JSONArray a = sky.json(SystemClock.uptimeMillis()).optJSONArray("sv");
            int su = 0, ss = a == null ? 0 : a.length();
            for (int i = 0; i < ss; i++) { org.json.JSONArray q = a.optJSONArray(i); if (q != null && q.optInt(6) == 1) su++; }
            if (su == 0 && SystemClock.uptimeMillis() - sky.ggaAt < 5000) su = Math.max(0, sky.numSv);
            if (ss > 0 || su > 0) return new int[] { su, Math.max(ss, su) };
        } catch (Throwable ignored) { }
        return new int[] { Math.max(0, u), Math.max(0, s) };
    }

    /** Proc GPS nema satelity: neni zapnuta / cip nic nehlasi / hlasi, ale nevidi oblohu. */
    private String gpsDiag(int seen) {
        if (!gpsOn) return "";
        long on = SystemClock.uptimeMillis() - gpsStartAt;
        if (statusN == 0 && nmeaN == 0 && on > 20000)
            return "GPS je zapnutá " + on / 1000 + " s, ale čip nehlásí nic (žádné satelity ani NMEA) – vypni a zapni Polohu/GPS v telefonu, případně restartuj telefon";
        if (seen == 0 && (statusN > 0 || nmeaN > 0) && on > 20000)
            return "GPS běží (hlášení chodí), ale nevidí žádný satelit – dej telefon k oknu nebo ven";
        return "";
    }

    public JSONObject gpsJson() throws JSONException {
        JSONObject o = new JSONObject();
        Location l = loc;
        boolean enabled = false;
        try { enabled = lm.isProviderEnabled(LocationManager.GPS_PROVIDER); } catch (Throwable ignored) { }
        o.put("enabled", enabled);
        o.put("permission", Compat.granted(ctx, Compat.P_FINE) || Compat.granted(ctx, Compat.P_COARSE));
        if (gpsErr.length() > 0) o.put("gpsErr", gpsErr);
        int[] us = satCounts();
        o.put("satsUsed", us[0]);
        o.put("satsSeen", us[1]);
        o.put("gpsStatusN", statusN); o.put("gpsNmeaN", nmeaN);
        String dg = gpsDiag(us[1]);
        if (dg.length() > 0) o.put("gpsDiag", dg);
        if (SystemClock.uptimeMillis() - sky.ggaAt < 5000 && sky.quality >= 0) {      // kvalita fixu z NMEA (RTK fix/float)
            o.put("q", sky.quality);
            if (!Double.isNaN(sky.hdop)) o.put("hdop", sky.hdop);
            if (!Double.isNaN(sky.diffAge)) o.put("age", sky.diffAge);
        }
        double[] f = l != null ? kf.get(SystemClock.uptimeMillis()) : null;
        if (l != null) {
            o.put("fix", true);
            o.put("provider", l.getProvider());
            o.put("locAge", Math.max(0, (System.currentTimeMillis() - l.getTime()) / 1000));    // stari polohy [s]
            o.put("locTime", l.getTime());
            o.put("lat", f != null ? f[0] : l.getLatitude());
            o.put("lon", f != null ? f[1] : l.getLongitude());
            if (l.hasAltitude()) o.put("alt", r1((float) l.getAltitude()));
            // nadmorska vyska: z NMEA GGA (cerstva do 5 s); "alt" je nad elipsoidem WGS84
            if (!Double.isNaN(altMsl) && SystemClock.uptimeMillis() - altMslAt < 5000) {
                o.put("altMsl", r1((float) altMsl));
                if (!Double.isNaN(geoidSep)) o.put("geoid", r1((float) geoidSep));
            } else if (l.hasAltitude() && !Double.isNaN(geoidSep)) {
                o.put("altMsl", r1((float) (l.getAltitude() - geoidSep)));
                o.put("geoid", r1((float) geoidSep));
            }
            if (f != null) {                              // filtrovane (Kalman) + surovy fix pro srovnani
                o.put("acc", r1((float) f[2]));
                o.put("kmh", r1((float) (f[5] * 3.6)));
                if (!Double.isNaN(f[6])) o.put("bearing", r1((float) f[6]));
                o.put("ve", r2((float) f[3]));
                o.put("vn", r2((float) f[4]));
                if (!Double.isNaN(f[7]) && f[9] == 1) o.put("altMsl", r1((float) f[7]));
                o.put("kf", kf.state);
                o.put("kfInfo", kf.describe());
                JSONObject raw = new JSONObject();
                raw.put("lat", l.getLatitude()); raw.put("lon", l.getLongitude());
                if (l.hasAccuracy()) raw.put("acc", r1(l.getAccuracy()));
                if (l.hasSpeed()) raw.put("kmh", r1(l.getSpeed() * 3.6f));
                o.put("raw", raw);
            } else {
                if (l.hasAccuracy()) o.put("acc", r1(l.getAccuracy()));
                if (l.hasSpeed()) o.put("kmh", r1(l.getSpeed() * 3.6f));
                if (l.hasBearing()) o.put("bearing", r1(l.getBearing()));
            }
            o.put("ageS", (System.currentTimeMillis() - fixTime) / 1000);
        } else {
            o.put("fix", false);
        }
        return o;
    }

    public JSONObject batteryJson() { return battery; }

    public JSONObject wifiJson() { return wifiJson; }

    public JSONArray sensorList() {
        try { return new JSONArray(sensorList); } catch (JSONException e) { return new JSONArray(); }
    }

    static double r1(float v) { return Math.round(v * 10) / 10.0; }
    static double r2(float v) { return Math.round(v * 100) / 100.0; }
    static double r3(float v) { return Math.round(v * 1000) / 1000.0; }
}
