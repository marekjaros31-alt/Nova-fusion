package cz.maros.phonemodule;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.util.Locale;

/**
 * Prostorový sken z 2D lidarů (panel 3D lidar v aplikaci operátora). Běží v modulu, aby se použila každá otáčka.
 *
 * Konfigurace:
 *  - JEDEN lidar (z ruky / dron): náklon a kurz z IMU zařízení s lidarem (blok AT a IM paketu MLD1),
 *    poloha volitelně z GPS (jinak stojí na místě a mění se jen orientace).
 *  - DVA lidary: jeden vodorovně pro SLAM (poloha a kurz robota), druhý skenuje svisle - pevně, nebo se otáčí kolem svislé osy
 *    (krk LiDAR Bridge; úhel z rozdílu kurzů IMU obou lidarů). Poloha ze SLAM, venku volitelně z GPS.
 * Bod roviny lidaru (úhel a po směru hodin od předku, vzdálenost r): x0 = r·sin a (vpravo), y0 = r·cos a (vpřed), z0 = 0;
 * dál montáž (roll, pitch, yaw) a náklon / kurz jako 3D oblak v kokpitu (cockpit_ui.h lidar3d_add_scan), svět x = východ, y = sever, z = nahoru.
 * Body se ukládají do voxelů (výchozí 5 cm, jeden bod na voxel) - mračno roste jen o nový prostor.
 */
public final class Lidar3D {
    public interface Pose {
        /** SLAM: {x, y, kurz [st]} nebo null. */
        double[] slam();
        /** GPS: {lat, lon, alt, přesnost [m]} nebo null. */
        double[] gps();
    }

    // ---- konfigurace
    public volatile boolean running;
    public volatile int lidars = 1;            // 1 = jeden lidar (IMU + GPS), 2 = vodorovný pro SLAM + skenovací
    public volatile int scanSrc = 0;           // skenovací lidar: 0 LiDAR Bridge (LDS), 1 STL-27L (Sensor Hub Drone)
    public volatile boolean rotating;          // dva lidary: skenovací se otáčí kolem svislé osy (krk)
    public volatile double mountRoll = 0, mountPitch = 90, mountYaw = 90;   // rovina lidaru vůči IMU / robotu (výchozí svislá napříč)
    public volatile double height = 0.30;      // výška středu skenovacího lidaru nad zemí [m]
    public volatile double fwd = 0;            // skenovací lidar před středem robota [m]
    // poloha z GNSS (bez SLAM): anténa vůči středu skenovacího lidaru v rámci robota [m] (vpravo, vpřed, nahoru), výška z RTK, kurz IMU vůči severu z jízdy
    public volatile double antR = 0, antF = 0, antU = 0; public volatile boolean gpsAlt = true, northLearn = false;   // northLearn: IMU bez kompasu (gyro) – zaměřit z jízdy
    public double yawOff; public int yawOffN; private double yE0 = Double.NaN, yN0, yYaw0;
    public volatile int posSrc = 0;            // 0 automaticky, 1 SLAM, 2 GPS, 3 bez polohy (stojí), 4 optický tok (MTF-01P) + IMU, bez SLAM
    // otáčení skenovacího lidaru krokovým motorem (krk LiDAR Bridge, DRV8825)
    public volatile boolean neckSteps;         // úhel otáčení z kroků motoru (jinak z IMU na otočné části / rozdílu kurzů)
    public volatile int spr = 3200;            // kroků (mikrokroků) na otáčku včetně převodu
    public volatile boolean neckOn, neckCw = true; public volatile double neckDps = 20;   // řízení motoru z panelu
    // optický tok: osy a měřítko
    public volatile int flowRot = 0; public volatile boolean flowMirror; public volatile double flowScale = 1.0; public volatile int flowMinQ = 30;
    public volatile double voxel = 0.05, minR = 0.12, maxR = 12;
    public volatile int binStep = 1;           // každý n-tý bin otáčky

    // ---- data
    public static final int MAX = 600000;
    private float[] p = new float[3 * 4096];
    private byte[] tag = new byte[4096];       // 0 = jeden lidar, 1 = svislý, 2 = GPS
    private int n;
    private final LongSet vox = new LongSet(1 << 16);
    public long scans, binsUsed, skipImu, skipPose, seenScanSrc, seenSlamSrc;
    private long lastScanAt, lastSlamAt;
    private double lat0 = Double.NaN, lon0, alt0;
    private final double[] lastAtt = new double[6];   // roll, pitch, kurz poslední otáčky + platnost
    private double hdgA = Double.NaN; private long hdgAAt;   // kurz IMU vodorovného lidaru
    private final Pose pose;
    public String lastPos = "";
    private long neck0; private boolean neck0Set; public volatile double neckDeg = Double.NaN;
    // optický tok
    private double fx, fy, flowH = Double.NaN, lastHdg = Double.NaN; private long flowAt, flowT; public volatile long flowPackets;
    private final Object flowLock = new Object();

    public Lidar3D(Pose pose) { this.pose = pose; }

    public synchronized void reset() { n = 0; vox.clear(); scans = binsUsed = skipImu = skipPose = 0; lat0 = Double.NaN; yE0 = Double.NaN; neck0Set = false; synchronized (flowLock) { fx = fy = 0; flowT = 0; } }

    /** Rychlý paket senzorů dronu (MTF-01P přes FC, 10×/s): fx, fy = tok [°/s], bx, by = rotace těla [°/s], rf = výška [cm], fq = kvalita. */
    public void onFlow(JSONObject o, long now) {
        if (!o.has("fx")) return;
        int rf = o.optInt("rf", -1), q = o.optInt("fq", -1);
        synchronized (flowLock) {
            flowPackets++;
            double dt = flowT == 0 ? 0 : (now - flowT) / 1000.0; flowT = now;
            if (rf <= 0 || q < flowMinQ || dt <= 0 || dt > 0.5 || lastHdg != lastHdg) { if (rf > 0) flowH = rf / 100.0; return; }
            double h = rf / 100.0; flowH = h;
            double vx = Math.toRadians(o.optInt("fx") - o.optInt("bx")) * h * flowScale, vy = Math.toRadians(o.optInt("fy") - o.optInt("by")) * h * flowScale;
            double[] v = flowAxes(vx, vy, flowRot, flowMirror);                   // {vpravo, vpřed} [m/s]
            double hd = Math.toRadians(lastHdg);
            fx += (v[0] * Math.cos(hd) + v[1] * Math.sin(hd)) * dt; fy += (-v[0] * Math.sin(hd) + v[1] * Math.cos(hd)) * dt; flowAt = now;
        }
    }
    /** Osy toku senzoru -> {vpravo, vpřed}: výchozí X = vpřed, Y = vpravo (INAV), otočení po 90° a zrcadlení podle montáže. */
    static double[] flowAxes(double x, double y, int rot, boolean mirror) {
        double r = y, f = x;
        if (mirror) r = -r;
        for (int k = ((rot / 90) % 4 + 4) % 4; k > 0; k--) { double t = r; r = -f; f = t; }
        return new double[] { r, f };
    }
    public synchronized int count() { return n; }

    /**
     * Otáčka z paketu MLD1 (všechny zdroje, před výběrem pro SLAM).
     * imu = {kurz, spojitý kurz, příznaky} nebo null; att = {roll, pitch, dRoll, dPitch, dYaw, příznaky} nebo null.
     */
    public void onScan(int src, int[] mm, long now, double[] imu, double[] att) {
        if (!running) return;
        boolean scanning = src == scanSrc;
        if (lidars == 2 && !scanning) {                                   // vodorovný lidar: jen kurz jeho IMU (úhel krku)
            seenSlamSrc++; lastSlamAt = now;
            if (imu != null && ((int) imu[2] & 1) != 0) { hdgA = imu[0]; hdgAAt = now; }
            return;
        }
        if (!scanning) return;
        seenScanSrc++; lastScanAt = now;
        boolean imuOk = imu != null && ((int) imu[2] & 1) != 0;
        boolean attOk = att != null && ((int) att[5] & 1) != 0;
        // orientace na konci otáčky a změna během ní
        double roll, pitch, yaw, dR = 0, dP = 0, dY = 0;
        double ox, oy, oz;
        double[] sl = lidars == 2 || posSrc == 1 ? pose.slam() : null;
        double[] g = posSrc == 2 || posSrc == 0 ? pose.gps() : null;
        if (lidars == 2 && now - lastSlamAt > 1500) { skipPose++; return; }   // vodorovný lidar pro SLAM neposílá
        boolean stepOk = attOk && att.length > 7 && ((int) att[5] & 4) != 0;
        double stepDeg = 0, dStep = 0;
        if (stepOk) {
            long pos = (long) att[6];
            if (!neck0Set) { neck0 = pos; neck0Set = true; }
            stepDeg = (pos - neck0) * 360.0 / Math.max(1, spr); dStep = att[7] * 360.0 / Math.max(1, spr);
            neckDeg = ((stepDeg % 360) + 360) % 360;
        }
        if (imuOk) lastHdg = imu[0];
        if (neckSteps && rotating && !stepOk) { skipImu++; return; }
        if (lidars == 1) {
            if (!imuOk || !attOk) { skipImu++; return; }
            roll = att[0]; pitch = att[1]; yaw = imu[0]; dR = att[2]; dP = att[3]; dY = att[4];
            if (rotating && neckSteps) { yaw = imu[0] + stepDeg; dY = att[4] + dStep; }   // IMU na pevné základně, úhel z kroků motoru
        } else {
            if (sl == null) { skipPose++; return; }
            roll = attOk ? att[0] : 0; pitch = attOk ? att[1] : 0; dR = attOk ? att[2] : 0; dP = attOk ? att[3] : 0;
            if (rotating) {                                               // krk: úhel = kurz skenovacího lidaru proti kurzu robota, nebo z kroků motoru
                if (!imuOk && !neckSteps) { skipImu++; return; }
                if (neckSteps) { yaw = sl[2] + stepDeg; dY = dStep; }
                else {
                    double neck = hdgA == hdgA && now - hdgAAt < 1500 ? wrap180(imu[0] - hdgA) : wrap180(imu[0] - sl[2]);
                    yaw = sl[2] + neck; dY = attOk ? att[4] : 0;
                }
            } else yaw = sl[2];
        }
        // poloha
        boolean useGps = g != null && (posSrc == 2 || (posSrc == 0 && (lidars == 1 || sl == null)));
        if (posSrc == 2 && g == null) { skipPose++; return; }
        double[] fl = null;
        if (posSrc == 4) { synchronized (flowLock) { if (flowAt != 0 && now - flowAt < 1000) fl = new double[] { fx, fy, flowH }; } if (fl == null) { skipPose++; return; } }
        if (fl != null) {
            ox = fl[0]; oy = fl[1]; oz = fl[2] == fl[2] ? fl[2] + height : height; useGps = false;
            lastPos = String.format(Locale.US, "optický tok %.2f, %.2f m, výška %.2f m", fl[0], fl[1], oz);
        } else if (useGps) {
            if (lat0 != lat0) { lat0 = g[0]; lon0 = g[1]; alt0 = g[2]; }
            double ge = (g[1] - lon0) * Math.cos(Math.toRadians(lat0)) * 111320.0, gn = (g[0] - lat0) * 111320.0;
            boolean canLearn = northLearn && (!rotating || neckSteps);
            if (canLearn) {
                double yb = rotating && neckSteps ? yaw - stepDeg : yaw;          // kurz základny (bez otáčení krku)
                learnYaw(ge, gn, yb, g[3]);
                if (yawOffN == 0) { skipPose++; lastPos = "GPS: zaměřuji kurz IMU – popojeď rovně 2 m"; return; }
                yaw += yawOff;
            }
            double[] L = body(antR, antF, antU, roll, pitch, yaw);           // anténa → lidar (náklon a kurz z IMU)
            boolean useAlt = gpsAlt && g[3] > 0 && g[3] < 0.15 && g[2] == g[2] && g[2] != 0;
            ox = ge - L[0]; oy = gn - L[1];
            oz = (useAlt ? g[2] - alt0 : 0) + height + antU - L[2];
            lastPos = String.format(Locale.US, "GPS ±%.2f m%s%s", g[3], useAlt ? " · výška z RTK" : "", canLearn ? String.format(Locale.US, " · kurz IMU %+.0f°", yawOff) : "");
        } else if (sl != null && posSrc != 3) {
            double h = Math.toRadians(sl[2]);
            ox = sl[0] + fwd * Math.sin(h); oy = sl[1] + fwd * Math.cos(h); oz = height; lastPos = "SLAM";
        } else { ox = 0; oy = 0; oz = height; lastPos = "stojí (bez polohy)"; }
        lastAtt[0] = roll; lastAtt[1] = pitch; lastAtt[2] = yaw; lastAtt[3] = 1;
        add(mm, roll, pitch, yaw, dR, dP, dY, ox, oy, oz, (byte) (useGps ? 2 : lidars == 2 ? 1 : 0));
    }

    private synchronized void add(int[] mm, double roll, double pitch, double yaw, double dR, double dP, double dY, double ox, double oy, double oz, byte tg) {
        scans++;
        double mr = Math.toRadians(mountRoll), mp = Math.toRadians(mountPitch), my = Math.toRadians(mountYaw);
        double mcr = Math.cos(mr), msr = Math.sin(mr), mcp = Math.cos(mp), msp = Math.sin(mp), mcy = Math.cos(my), msy = Math.sin(my);
        double vs = voxel, lo = minR * 1000, hi = maxR * 1000;
        int st = Math.max(1, binStep);
        for (int a = 0; a < 360; a += st) {
            int v = mm[a];
            if (v < lo || v > hi) continue;
            double k = 1 - a / 359.0;                                       // bin 0 nejstarší: orientace o kus dřív
            double r0 = Math.toRadians(roll - dR * k), p0 = Math.toRadians(pitch - dP * k), y0 = Math.toRadians(yaw - dY * k);
            double[] w = point(a, v * 0.001, mcr, msr, mcp, msp, mcy, msy, Math.cos(r0), Math.sin(r0), Math.cos(p0), Math.sin(p0), Math.cos(y0), Math.sin(y0));
            double x = w[0] + ox, y = w[1] + oy, z = w[2] + oz;
            long key = key((int) Math.floor(x / vs), (int) Math.floor(y / vs), (int) Math.floor(z / vs));
            binsUsed++;
            if (n >= MAX || !vox.add(key)) continue;
            if (3 * n + 3 > p.length) { float[] q = new float[p.length * 2]; System.arraycopy(p, 0, q, 0, 3 * n); p = q; byte[] t = new byte[tag.length * 2]; System.arraycopy(tag, 0, t, 0, n); tag = t; }
            p[3 * n] = (float) x; p[3 * n + 1] = (float) y; p[3 * n + 2] = (float) z; tag[n] = tg; n++;
        }
    }

    /** Kurz IMU vůči severu z polohy GNSS při rovné jízdě ≥ 1,5 m (kurz se nezměnil o víc než 8°). */
    void learnYaw(double ge, double gn, double imuYaw, double acc) {
        if (acc > 0.5) return;
        if (Double.isNaN(yE0) || Math.abs(wrap180(imuYaw - yYaw0)) > 8) { yE0 = ge; yN0 = gn; yYaw0 = imuYaw; return; }
        double d = Math.hypot(ge - yE0, gn - yN0);
        if (d < Math.max(1.5, 6 * acc)) return;
        if (d < 8) {
            double course = Math.toDegrees(Math.atan2(ge - yE0, gn - yN0)), o = wrap180(course - (yYaw0 + wrap180(imuYaw - yYaw0) / 2));
            yawOff = yawOffN == 0 ? o : wrap180(yawOff + 0.3 * wrap180(o - yawOff)); yawOffN++;
        }
        yE0 = ge; yN0 = gn; yYaw0 = imuYaw;
    }
    /** Vektor v rámci robota (vpravo, vpřed, nahoru) -> svět stejnými rotacemi jako point() (roll, pitch, kurz). */
    static double[] body(double x, double y, double z, double roll, double pitch, double yaw) {
        double cr = Math.cos(Math.toRadians(roll)), sr = Math.sin(Math.toRadians(roll)), cp = Math.cos(Math.toRadians(pitch)), sp = Math.sin(Math.toRadians(pitch)), cy = Math.cos(Math.toRadians(yaw)), sy = Math.sin(Math.toRadians(yaw));
        double x1 = x, y1 = cr * y - sr * z, z1 = sr * y + cr * z;
        double x2 = cp * x1 + sp * z1, y2 = y1, z2 = -sp * x1 + cp * z1;
        return new double[] { cy * x2 + sy * y2, -sy * x2 + cy * y2, z2 };
    }
    /** Bod roviny lidaru -> svět bez posunu (stejné pořadí rotací jako cockpit_ui.h). */
    static double[] point(int a, double r, double mcr, double msr, double mcp, double msp, double mcy, double msy,
                          double cr, double sr, double cp, double sp, double cy, double sy) {
        double az = Math.toRadians(a), x0 = r * Math.sin(az), y0 = r * Math.cos(az);
        double xm = x0, ym = mcr * y0, zm = msr * y0;
        double xp = mcp * xm + msp * zm, yp = ym, zp = -msp * xm + mcp * zm;
        double xmy = mcy * xp - msy * yp, ymy = msy * xp + mcy * yp, zmy = zp;
        double x1 = xmy, y1 = cr * ymy - sr * zmy, z1 = sr * ymy + cr * zmy;
        double x2 = cp * x1 + sp * z1, y2 = y1, z2 = -sp * x1 + cp * z1;
        return new double[] { cy * x2 + sy * y2, -sy * x2 + cy * y2, z2 };
    }

    static long key(int x, int y, int z) { return ((long) (x & 0x1FFFFF) << 42) | ((long) (y & 0x1FFFFF) << 21) | (long) (z & 0x1FFFFF); }
    static double wrap180(double d) { d %= 360; if (d > 180) d -= 360; if (d <= -180) d += 360; return d; }

    /** Body od indexu: [u32 celkem][u32 od][u32 počet] + počet × (x, y, z v cm jako i16, tag u8). Little-endian. */
    public synchronized byte[] points(int from, int max) {
        from = Math.max(0, Math.min(from, n)); int c = Math.max(0, Math.min(max, n - from));
        byte[] b = new byte[12 + c * 7];
        put32(b, 0, n); put32(b, 4, from); put32(b, 8, c);
        for (int i = 0; i < c; i++) {
            int o = 12 + i * 7, j = from + i;
            put16(b, o, Math.round(p[3 * j] * 100)); put16(b, o + 2, Math.round(p[3 * j + 1] * 100)); put16(b, o + 4, Math.round(p[3 * j + 2] * 100)); b[o + 6] = tag[j];
        }
        return b;
    }

    /** Kopie bodů (x východ, y sever, z nahoru [m]) pro uložení průjezdu trasy. */
    public synchronized float[] snapshot() { return java.util.Arrays.copyOf(p, 3 * n); }
    /** Celé mračno jako PLY (binární, x východ, y sever, z nahoru [m]). */
    public synchronized byte[] ply() {
        String h = "ply\nformat binary_little_endian 1.0\ncomment MAROS 3D lidar (x vychod, y sever, z nahoru, m)\nelement vertex " + n
                + "\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
        ByteArrayOutputStream bo = new ByteArrayOutputStream(h.length() + n * 12);
        try { bo.write(h.getBytes("US-ASCII")); } catch (Exception ignored) { }
        byte[] r = new byte[12];
        for (int i = 0; i < n; i++) { for (int k = 0; k < 3; k++) { int f = Float.floatToIntBits(p[3 * i + k]); r[4 * k] = (byte) f; r[4 * k + 1] = (byte) (f >> 8); r[4 * k + 2] = (byte) (f >> 16); r[4 * k + 3] = (byte) (f >> 24); } bo.write(r, 0, 12); }
        return bo.toByteArray();
    }

    static void put32(byte[] b, int o, int v) { b[o] = (byte) v; b[o + 1] = (byte) (v >> 8); b[o + 2] = (byte) (v >> 16); b[o + 3] = (byte) (v >> 24); }
    static void put16(byte[] b, int o, int v) { if (v > 32767) v = 32767; if (v < -32768) v = -32768; b[o] = (byte) v; b[o + 1] = (byte) (v >> 8); }

    public synchronized JSONObject json(long now) throws JSONException {
        JSONObject o = new JSONObject();
        o.put("running", running); o.put("lidars", lidars); o.put("scanSrc", scanSrc); o.put("rotating", rotating);
        o.put("mountRoll", mountRoll); o.put("mountPitch", mountPitch); o.put("mountYaw", mountYaw);
        o.put("antR", antR); o.put("antF", antF); o.put("antU", antU); o.put("gpsAlt", gpsAlt); o.put("northLearn", northLearn);
        if (yawOffN > 0) { o.put("imuNorth", r1(yawOff)); o.put("imuNorthN", yawOffN); }
        o.put("height", height); o.put("fwd", fwd); o.put("posSrc", posSrc); o.put("voxel", voxel); o.put("minR", minR); o.put("maxR", maxR); o.put("binStep", binStep);
        o.put("points", n); o.put("max", MAX); o.put("scans", scans); o.put("skipImu", skipImu); o.put("skipPose", skipPose);
        o.put("scanAgeMs", lastScanAt == 0 ? -1 : now - lastScanAt); o.put("slamAgeMs", lastSlamAt == 0 ? -1 : now - lastSlamAt);
        o.put("pos", lastPos); o.put("neckSteps", neckSteps); o.put("spr", spr); o.put("neckOn", neckOn); o.put("neckCw", neckCw); o.put("neckDps", neckDps);
        if (neckDeg == neckDeg) o.put("neckDeg", r1(neckDeg));
        o.put("flowRot", flowRot); o.put("flowMirror", flowMirror); o.put("flowScale", flowScale); o.put("flowPackets", flowPackets);
        if (lastAtt[3] > 0) { o.put("roll", r1(lastAtt[0])); o.put("pitch", r1(lastAtt[1])); o.put("yaw", r1(lastAtt[2])); }
        return o;
    }

    /** Nastavení z parametrů (null = beze změny). */
    public synchronized void configure(String k, String v) {
        if (v == null) return;
        try {
            if (k.equals("lidars")) lidars = Integer.parseInt(v) == 2 ? 2 : 1;
            else if (k.equals("scanSrc")) scanSrc = Integer.parseInt(v) == 1 ? 1 : 0;
            else if (k.equals("rotating")) rotating = "1".equals(v) || "true".equals(v);
            else if (k.equals("mountRoll")) mountRoll = Double.parseDouble(v);
            else if (k.equals("mountPitch")) mountPitch = Double.parseDouble(v);
            else if (k.equals("mountYaw")) mountYaw = Double.parseDouble(v);
            else if (k.equals("height")) height = Double.parseDouble(v);
            else if (k.equals("fwd")) fwd = Double.parseDouble(v);
            else if (k.equals("antR")) antR = Math.max(-5, Math.min(5, Double.parseDouble(v)));
            else if (k.equals("antF")) antF = Math.max(-5, Math.min(5, Double.parseDouble(v)));
            else if (k.equals("antU")) antU = Math.max(-5, Math.min(5, Double.parseDouble(v)));
            else if (k.equals("gpsAlt")) gpsAlt = "1".equals(v) || "true".equals(v);
            else if (k.equals("northLearn")) { northLearn = "1".equals(v) || "true".equals(v); if (!northLearn) { yawOff = 0; yawOffN = 0; } }
            else if (k.equals("posSrc")) posSrc = Math.max(0, Math.min(4, Integer.parseInt(v)));
            else if (k.equals("neckSteps")) neckSteps = "1".equals(v) || "true".equals(v);
            else if (k.equals("spr")) spr = Math.max(4, Math.min(1000000, Integer.parseInt(v)));
            else if (k.equals("neckOn")) neckOn = "1".equals(v) || "true".equals(v);
            else if (k.equals("neckCw")) neckCw = "1".equals(v) || "true".equals(v);
            else if (k.equals("neckDps")) neckDps = Math.max(0.5, Math.min(360, Double.parseDouble(v)));
            else if (k.equals("flowRot")) flowRot = ((Integer.parseInt(v) / 90) % 4 + 4) % 4 * 90;
            else if (k.equals("flowMirror")) flowMirror = "1".equals(v) || "true".equals(v);
            else if (k.equals("flowScale")) flowScale = Math.max(0.1, Math.min(10, Double.parseDouble(v)));
            else if (k.equals("voxel")) voxel = Math.max(0.01, Math.min(0.5, Double.parseDouble(v)));
            else if (k.equals("minR")) minR = Math.max(0.02, Double.parseDouble(v));
            else if (k.equals("maxR")) maxR = Math.max(0.5, Double.parseDouble(v));
            else if (k.equals("binStep")) binStep = Math.max(1, Math.min(10, Integer.parseInt(v)));
        } catch (NumberFormatException ignored) { }
    }
    public static final String[] KEYS = { "lidars", "scanSrc", "rotating", "mountRoll", "mountPitch", "mountYaw", "height", "fwd", "posSrc", "voxel", "minR", "maxR", "binStep",
            "neckSteps", "spr", "neckOn", "neckCw", "neckDps", "flowRot", "flowMirror", "flowScale", "antR", "antF", "antU", "gpsAlt", "northLearn" };

    /** Povel krku pro LiDAR Bridge (UDP 4210, opakovat po 500 ms): rychlost ve krocích/s z °/s a kroků na otáčku. */
    public String neckJson(int seq) {
        int sps = (int) Math.round(neckDps / 360.0 * spr); sps = Math.max(25, Math.min(1600, sps));
        return "{\"maros\":\"neck\",\"seq\":" + (seq & 0xff) + ",\"en\":" + (neckOn ? 1 : 0) + ",\"run\":" + (neckOn ? 1 : 0) + ",\"cw\":" + (neckCw ? 1 : 0) + ",\"sps\":" + sps + "}";
    }

    static double r1(double v) { return Math.round(v * 10) / 10.0; }

    /** Množina long (otevřené adresování), bez boxování. */
    static final class LongSet {
        long[] k; boolean[] u; int size;
        LongSet(int cap) { k = new long[cap]; u = new boolean[cap]; }
        void clear() { java.util.Arrays.fill(u, false); size = 0; }
        boolean add(long x) {
            if (size * 2 >= k.length) grow();
            int m = k.length - 1, i = (int) (mix(x) & m);
            while (u[i]) { if (k[i] == x) return false; i = (i + 1) & m; }
            u[i] = true; k[i] = x; size++; return true;
        }
        private void grow() {
            long[] ok = k; boolean[] ou = u; k = new long[ok.length * 2]; u = new boolean[ok.length * 2]; size = 0;
            for (int i = 0; i < ok.length; i++) if (ou[i]) add(ok[i]);
        }
        static long mix(long x) { x ^= x >>> 33; x *= 0xff51afd7ed558ccdL; x ^= x >>> 33; return x; }
    }
}
