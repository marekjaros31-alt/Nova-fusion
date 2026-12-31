package cz.maros.phonemodule.operator;

import cz.maros.phonemodule.NavCore;
import cz.maros.phonemodule.RouteFollower;
import cz.maros.phonemodule.RoutePlan;

import android.content.Context;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.BitmapShader;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Matrix;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RadialGradient;
import android.graphics.Shader;
import android.graphics.Typeface;
import android.os.SystemClock;
import android.view.MotionEvent;
import android.view.View;

import cz.maros.phonemodule.CompatAccess;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Simulace ve 3D mape: letecka/OSM mapa na vyskovem terenu, OSM budovy a silnice, Slunce, Mesic a skutecny letecky provoz.
 * Rezimy: volna kamera, dron, robot na podvozku, RC auto 1:10, auto, letadlo. Pohled 3. osoby, z kokpitu nebo obeh kolem.
 * Souradnice: metry vychod/sever od startu, vyska = metry nad morem.
 */
/** Virtuální robot (skutečný SLAM a NavCore, simulovaný lidar a podvozek) a virtuální modul pro panel operátora. */
abstract class SimRobot extends SimPlace {
    SimRobot(Context c, double lat, double lon) { super(c, lat, lon); }

    // ============================================================ virtuální modul: simulace běží i pod panelem operátora
    /** Krok simulace, když není vidět (nahoře je panel operátora): fyzika a virtuální robot běží dál. */
    public void tickHidden() {
        long now = SystemClock.uptimeMillis();
        if (now - lastT < 15) return;
        double dt = lastT == 0 ? 0.016 : Math.min(0.1, (now - lastT) / 1000.0);
        lastT = now;
        int sub = (int) Math.ceil(dt / 0.02);
        for (int i = 0; i < sub; i++) step(dt / sub);
    }
    Bitmap camBmp; Canvas camCv;
    public String camErr;
    /** Snímek kamery modulu na robotu (telefon vpředu, 0,3 m nad zemí, ve směru jízdy) jako JPEG – video pro panel operátora. */
    public byte[] robotCam(int w, int h, int q) {
        if (camBmp == null || camBmp.getWidth() != w || camBmp.getHeight() != h) { camBmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888); camCv = new Canvas(camBmp); }
        int W0 = W, H0 = H; double x0 = cx, y0 = cy, z0 = cz, a0 = cyaw, p0 = cpitch, r0 = croll; GlTerrain g0 = gl;
        try {
            W = w; H = h; cx = e + Math.sin(yaw * D2R) * 0.14; cy = n + Math.cos(yaw * D2R) * 0.14; cz = u + 0.30;
            cyaw = yaw; cpitch = -4; croll = 0; gl = null; hideVeh = true;
            setupCam();
            sky(camCv); zbReset(); drawGround(camCv); drawScene(camCv);
            camErr = null;
        } catch (Throwable t) {
            camErr = t.getClass().getSimpleName() + ": " + t.getMessage();
            camCv.drawColor(0xFF101418);
        } finally {
            W = W0; H = H0; cx = x0; cy = y0; cz = z0; cyaw = a0; cpitch = p0; croll = r0; gl = g0; hideVeh = false; setupCam();
        }
        java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream(32768);
        camBmp.compress(Bitmap.CompressFormat.JPEG, q, bo);
        return bo.toByteArray();
    }
    /** Stav robota pro virtuální modul: {e, n, u, yaw, pitch, roll, spd, lat, lon}. */
    public double[] vehState() { return new double[] { e, n, u, yaw, pitch, roll, spd, lat(n), lon(e) }; }

    /** Spustí virtuálního robota na aktuálním místě (SLAM začíná zde, sever nahoře jako kompas). */
    public double[] world(double la, double lo) { return en(la, lo); }
    public VRobot vrStart(boolean lidar, boolean module, boolean chassis) { return vrStart(lidar, module, chassis, false); }
    /** car = RC auto 1:10: Ackermann (otáčí jen za jízdy), tělo 0,45 × 0,2 m (poloměr navigace 0,22 m), odometrie z optical flow. */
    public VRobot vrStart(boolean lidar, boolean module, boolean chassis, boolean car) {
        VRobot r = new VRobot(e, n); r.lidarOn = lidar; r.moduleOn = module; r.chassisOn = chassis; r.car = car;
        if (car) { r.core.radius = 0.22; r.core.margin = 0.12; }
        vr = r; return r;
    }
    boolean vrMode(VRobot r) { return r != null && (mode == ROBOT || (r.car && mode == RC)); }

    /** Společný svět lidaru i kolize virtuálního robota: mřížka patra domu (0,1 m) + křídla dveří, v souřadnicích modelu.
     *  Lidar i podvozek vidí přesně totéž – robot nenarazí do ničeho, co lidar neviděl. */
    final class VrWorld {
        Props.Prop q; double oe, on; boolean[] b; int gw, gh; double gx0, gy0, res;
        final java.util.List<double[]> leaves = new java.util.ArrayList<double[]>();
        double[] m(double ee, double nn) { return q.fromEN(ee - oe, nn - on); }
        boolean occ(double x, double y) {
            int ix = (int) Math.floor((x - gx0) / res), iy = (int) Math.floor((y - gy0) / res);
            if (ix >= 0 && iy >= 0 && ix < gw && iy < gh && b[iy * gw + ix]) return true;
            for (double[] lf : leaves) if (segDist(x, y, lf) < 0.025) return true;     // křídlo dveří ~5 cm
            return false;
        }
    }
    static double segDist(double x, double y, double[] s) {
        double dx = s[2] - s[0], dy = s[3] - s[1], l2 = dx * dx + dy * dy;
        double t = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, ((x - s[0]) * dx + (y - s[1]) * dy) / l2));
        return Math.hypot(x - s[0] - t * dx, y - s[1] - t * dy);
    }
    VrWorld vrWorld() {
        Object[] ip = inProp(e, n, u + 0.3);
        Object[] pn = ip != null ? ip : propNear(e, n, 6);
        if (pn == null) return null;
        VrWorld w = new VrWorld();
        Props.Prop q = w.q = (Props.Prop) pn[0];
        double[] o = en(q.lat, q.lon); w.oe = o[0]; w.on = o[1];
        double base = ground(o[0], o[1]) + q.alt - q.zGround();
        int st = q.storeyAt(u - base + 0.2);
        Object[] g = q.grid(st); if (g == null) return null;
        w.b = (boolean[]) g[0]; double[] mt = (double[]) g[1];
        w.gw = (int) mt[0]; w.gh = (int) mt[1]; w.gx0 = mt[2]; w.gy0 = mt[3]; w.res = mt[4];
        if (q.doors != null) for (PropDoors.Door d : q.doors.doors) {
            double fz = q.model.storeys.isEmpty() ? 0 : q.model.storeys.get(Math.max(0, Math.min(q.model.storeys.size() - 1, st))).z;
            if (fz + 0.3 < d.z0 - 0.4 || fz + 0.3 > d.z1) continue;
            double[] h = d.hinge(); double ang = (d.alongX ? 0 : Math.PI / 2) + (d.hingeEnd == 0 ? 0 : Math.PI) + d.rot();
            w.leaves.add(new double[] { h[0], h[1], h[0] + Math.cos(ang) * d.width(), h[1] + Math.sin(ang) * d.width() });
        }
        return w;
    }
    VrWorld vw; long vwAt;

    /** Lidar: paprsky po 1° (0 = vpřed, po směru hodin) proti mřížce překážek domu a křídlům dveří; dosah 8 m, šum 1 cm. */
    void vrScan(VRobot r) {
        java.util.Arrays.fill(r.mm, 0);
        VrWorld w = vw; if (w == null) return;
        double[] mr = w.m(e, n);
        for (int i = 0; i < 360; i++) {
            double az = (yaw + i) * D2R; double[] dm = w.q.fromEN(Math.sin(az), Math.cos(az));
            double hit = Double.NaN;
            for (double t = 0.05; t < 8.0; t += 0.02) {
                double x = mr[0] + dm[0] * t, y = mr[1] + dm[1] * t;
                int ix = (int) Math.floor((x - w.gx0) / w.res), iy = (int) Math.floor((y - w.gy0) / w.res);
                if (ix < 0 || iy < 0 || ix >= w.gw || iy >= w.gh) break;
                if (w.b[iy * w.gw + ix]) { hit = t; break; }
            }
            for (double[] lf : w.leaves) {                                        // průsečík paprsku s křídlem
                double sx = lf[2] - lf[0], sy = lf[3] - lf[1], den = dm[0] * sy - dm[1] * sx;
                if (Math.abs(den) < 1e-9) continue;
                double ax = lf[0] - mr[0], ay = lf[1] - mr[1], tt = (ax * sy - ay * sx) / den, uu = (ax * dm[1] - ay * dm[0]) / den;
                if (tt > 0.05 && uu >= 0 && uu <= 1 && (Double.isNaN(hit) || tt < hit)) hit = Math.max(0.05, tt - 0.025);
            }
            if (!Double.isNaN(hit) && hit < 8.0) r.mm[i] = (int) Math.round(hit * 1000 + r.rnd.nextGaussian() * 10);
        }
    }

    /** Je místo pro podvozek (kruh o poloměru rad) volné? Stejný svět jako lidar; mimo dům budovy. */
    boolean vrFree(double x, double y, double rad) {
        VrWorld w = vw;
        for (int k = 0; k < 9; k++) {
            double a = k * Math.PI / 4, rr = k == 8 ? 0 : rad, px = x + rr * Math.cos(a), py = y + rr * Math.sin(a);
            if (w != null) { double[] m = w.m(px, py); if (w.occ(m[0], m[1])) return false; }
            else if (hitsBuilding(px, py, u + 0.05, u + 0.4, 0.05)) return false;
        }
        return true;
    }

    /** Krok virtuálního robota (místo ruční jízdy): sken 5 Hz -> SLAM -> NavCore, povel do podvozku, kinematika s kolizí. */
    boolean vrStep(double dt) {
        VRobot r = vr;
        if (!vrMode(r)) return false;
        boolean sticks = Math.abs(lx) + Math.abs(ly) + Math.abs(rx) + Math.abs(ry) > 0.25;
        boolean ext = SystemClock.uptimeMillis() - r.extT < 600 && Math.abs(r.extX) + Math.abs(r.extY) > 0.02;
        if ((sticks || ext) && r.core.mode != NavCore.IDLE) { r.stop("ukončeno ručním řízením"); r.task = "ruční řízení"; }
        if (r.core.mode == NavCore.IDLE && r.v == 0 && r.w == 0) { r.task = r.core.success ? "hotovo" : r.task.startsWith("hotovo") ? r.task : "stojí"; }
        long now = SystemClock.uptimeMillis();
        if (now - vwAt > 250 || vw == null) { vw = vrWorld(); vwAt = now; }      // svět (patro, poloha dveří) 4× za s
        r.scanT += dt;
        if (r.scanT >= 0.2) {                                                    // LiDAR Bridge: sken 5×/s
            double sdt = r.scanT; r.scanT = 0;
            if (r.lidarOn) vrScan(r); else java.util.Arrays.fill(r.mm, 0);
            double gyro = Double.isNaN(r.lastYaw) ? Double.NaN : ((yaw - r.lastYaw + 540) % 360 - 180) * 1.02 + r.rnd.nextGaussian() * 0.15;
            r.lastYaw = yaw;
            double comp = r.chassisOn ? yaw + r.rnd.nextGaussian() * 1.5 : Double.NaN;       // kompas podvozku (kalibrovaný na sever z mapy) + šum
            double[] odo = r.chassisOn ? new double[] { r.odoF * (r.car ? 1.0 + r.rnd.nextGaussian() * 0.03 : 1.01), r.odoR, r.odoTh } : null; // robot: enkodéry + IMU; auto: optical flow (±3 %) + gyro
            r.odoF = r.odoR = r.odoTh = 0;
            if (r.slamRun) r.poseOk = r.slam.process(r.mm, comp, gyro, sdt, odo);
            r.lastScanMs = now;
            if (r.moduleOn) {                                                     // navigace v modulu (telefon) – stejně jako Navigator
                int nObs = 0;
                for (int i = 0; i < 360; i++) { int v = r.mm[i]; if (v < 60 || v > 12000) continue; double a = Math.toRadians(i); r.of[nObs] = (float) (v / 1000.0 * Math.cos(a)); r.orr[nObs] = (float) (v / 1000.0 * Math.sin(a)); nObs++; }
                r.core.step(now, r.map, r.pose(), r.poseOk, r.of, r.orr, r.lidarOn ? nObs : 0);
            }
        }
        float[] cmd = r.moduleOn ? r.core.control(now, r.slam.pth, Double.NaN) : new float[] { 0, 0 };
        if (r.core.mode == NavCore.IDLE) {                                       // ruční řízení: páčky simulace, nebo joystick panelu operátora
            if (ext) cmd = new float[] { r.extX, r.extY };
            else if (sticks) cmd = new float[] { (float) clamp(rx + lx, -1, 1), (float) clamp(ly != 0 ? ly : -ry, -1, 1) };
            else cmd = new float[] { 0, 0 };
        }
        // podvozek: povel x = zatáčení (+ vpravo), y = plyn; 1.0 = 0,5 m/s a 120 °/s, zpoždění 0,15 s
        final double kOvd = r.core.mode != NavCore.IDLE ? r.core.ovd : 1.0;        // rychlost autonomie (overdrive): podvozek násobí výkon jako u skutečného (povel "k")
        double vT = r.chassisOn ? cmd[1] * 0.5 * kOvd : 0, wT = r.chassisOn ? cmd[0] * 120 : 0, a = 1 - Math.exp(-dt / 0.15);
        if (r.car) {                                                              // RC auto: Ackermann (CarDrive), otočka = popojetí / couvnutí s plným rejdem
            cz.maros.phonemodule.CarDrive cd = r.cd;
            cd.k = kOvd; cd.step(cmd[0], cmd[1], r.core.mode != NavCore.IDLE, r.mm[0], r.mm[10], r.mm[350], now, dt, r.chassisOn);
            r.v = cd.v; r.w = cd.w; r.steer = cd.steer; r.manoeuvres = cd.manoeuvres; vT = r.v; wT = r.w;
        } else { r.v += (vT - r.v) * a; r.w += (wT - r.w) * a; }
        if (Math.abs(r.v) < 1e-3) r.v = 0; if (Math.abs(r.w) < 0.05) r.w = 0;
        double dyaw = r.w * dt, ne = e + r.v * dt * Math.sin(yaw * D2R), nn = n + r.v * dt * Math.cos(yaw * D2R);
        // tělo robota = poloměr navigace (NavCore.radius): navigace i kolize počítají se stejným robotem
        double rad = r.core.radius;
        if (r.v == 0 || vrFree(ne, nn, rad)) { e = ne; n = nn; r.odoF += r.v * dt; }
        else {                                                                    // náraz: sklouznout podél stěny (jen jedna složka), jinak stát
            double se = e + (ne - e), sn = n + (nn - n);
            if (vrFree(se, n, rad)) { r.odoF += Math.abs(ne - e) * Math.signum(r.v); e = se; }
            else if (vrFree(e, sn, rad)) { r.odoF += Math.abs(nn - n) * Math.signum(r.v); n = sn; }
            else { r.v = 0; }
            if (now - r.bumpAt > 1500) { r.bumps++; r.bumpAt = now; msg("Robot se dotkl překážky (náraz " + r.bumps + ")"); }
        }
        yaw = (yaw + dyaw + 360) % 360; r.odoTh += dyaw;
        u = surfaceAt(e, n, u + 0.3); spd = Math.abs(r.v); pitch = roll = 0; onGround = true;
        return true;
    }

    /** SLAM mapa (stěny červeně, volno zeleně), trasa podle SLAM, plánovaná trasa, cíl, hranice průzkumu, odhad polohy. */
    void drawVR(Canvas c) {
        VRobot r = vr; if (!vrMode(r)) return;
        long now = SystemClock.uptimeMillis();
        if (now - r.mapAt > 1000) {
            r.mapAt = now;
            double[] bm = r.slam.boundsM();
            if (bm != null) {
                double cs = 0.1; int w = (int) Math.ceil((bm[2] - bm[0]) / cs), h = (int) Math.ceil((bm[3] - bm[1]) / cs);
                if (w > 0 && h > 0 && w * h < 400000) {
                    byte[] g = r.slam.sample(bm[0], bm[1], cs, w, h);
                    int no = 0, nf = 0; for (byte bb : g) { if (bb == 2) no++; else if (bb == 1) nf++; }
                    float[] ox = new float[no], oy = new float[no], fx = new float[(nf + 3) / 4], fy = new float[(nf + 3) / 4]; int io = 0, iff = 0, kf = 0;
                    for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) { byte bb = g[j * w + i];
                        if (bb == 2) { ox[io] = (float) (bm[0] + (i + 0.5) * cs); oy[io++] = (float) (bm[1] + (j + 0.5) * cs); }
                        else if (bb == 1 && (kf++ & 3) == 0 && iff < fx.length) { fx[iff] = (float) (bm[0] + (i + 0.5) * cs); fy[iff++] = (float) (bm[1] + (j + 0.5) * cs); } }
                    r.occX = ox; r.occY = oy; r.nOcc = io; r.frX = fx; r.frY = fy; r.nFr = iff;
                }
            }
        }
        float[] o = new float[3]; double fl = u;
        plPaint.setStyle(Paint.Style.FILL);
        float ps = Math.max(1.5f, 1.4f * d);
        plPaint.setColor(0x5566BB6A);
        for (int i = 0; i < r.nFr; i++) if (proj(r.e0 + r.frX[i], r.n0 + r.frY[i], fl + 0.02, o) && o[2] < 40) c.drawRect(o[0] - ps, o[1] - ps, o[0] + ps, o[1] + ps, plPaint);
        plPaint.setColor(0xFFFF5252);
        for (int i = 0; i < r.nOcc; i++) if (proj(r.e0 + r.occX[i], r.n0 + r.occY[i], fl + 0.25, o) && o[2] < 40) c.drawRect(o[0] - ps, o[1] - ps, o[0] + ps, o[1] + ps, plPaint);
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d);
        plPaint.setColor(0xFF40C4FF);                                            // ujetá trasa podle SLAM
        java.util.List<float[]> tr = r.slam.traj;
        float[] a = new float[3], b = new float[3];
        synchronized (r.slam) { for (int i = Math.max(1, tr.size() - 1500); i < tr.size(); i++) { float[] p0 = tr.get(i - 1), p1 = tr.get(i);
            if (proj(r.e0 + p0[0], r.n0 + p0[1], fl + 0.05, a) && proj(r.e0 + p1[0], r.n0 + p1[1], fl + 0.05, b)) c.drawLine(a[0], a[1], b[0], b[1], plPaint); } }
        plPaint.setColor(0xFFFFEB3B);                                            // plánovaná trasa NavCore
        java.util.List<double[]> pth2 = new java.util.ArrayList<double[]>(r.core.path);
        for (int i = 1; i < pth2.size(); i++) { double[] p0 = pth2.get(i - 1), p1 = pth2.get(i);
            if (proj(r.e0 + p0[0], r.n0 + p0[1], fl + 0.08, a) && proj(r.e0 + p1[0], r.n0 + p1[1], fl + 0.08, b)) c.drawLine(a[0], a[1], b[0], b[1], plPaint); }
        if (!pth2.isEmpty()) { double[] gl2 = pth2.get(pth2.size() - 1); if (proj(r.e0 + gl2[0], r.n0 + gl2[1], fl + 0.3, a)) { plPaint.setStyle(Paint.Style.STROKE); c.drawCircle(a[0], a[1], 9 * d, plPaint); c.drawLine(a[0] - 13 * d, a[1], a[0] + 13 * d, a[1], plPaint); c.drawLine(a[0], a[1] - 13 * d, a[0], a[1] + 13 * d, plPaint); } }
        plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFFE040FB);       // hranice průzkumu
        for (double[] f : new java.util.ArrayList<double[]>(r.core.frontiers)) if (proj(r.e0 + f[0], r.n0 + f[1], fl + 0.1, a)) c.drawCircle(a[0], a[1], 3 * d, plPaint);
        double sx = r.e0 + r.slam.px, sy = r.n0 + r.slam.py, st = r.slam.pth * D2R;    // odhad polohy SLAM (šipka)
        if (proj(sx, sy, fl + 0.35, a) && proj(sx + 0.4 * Math.sin(st), sy + 0.4 * Math.cos(st), fl + 0.35, b)) {
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(3 * d); plPaint.setColor(r.poseOk ? 0xFF00E676 : 0xFFFF9100); c.drawLine(a[0], a[1], b[0], b[1], plPaint); c.drawCircle(a[0], a[1], 5 * d, plPaint);
        }
        String head = String.format(Locale.US, (r.car ? String.format(Locale.US, "Virtuální RC auto (rejd %.0f°, manévrů %d)", r.steer / D2R, r.manoeuvres) : "Virtuální robot") + " · %s · NavCore: %s · SLAM %d/%d skenů · chyba polohy %.2f m",
            r.task, r.core.state, (int) r.slam.accepted, (int) r.slam.scans, Math.hypot(sx - e, sy - n));
        plPaint.setStyle(Paint.Style.FILL); plPaint.setTextSize(12.5f * d);
        float tw = plPaint.measureText(head);
        plPaint.setColor(0xAA000000); c.drawRect(4 * d, 84 * d, tw + 16 * d, 104 * d, plPaint);
        plPaint.setColor(0xFFFFFFFF); c.drawText(head, 10 * d, 99 * d, plPaint);
        postInvalidateDelayed(100);
    }

    /** Level 1 krok 2: reálná poloha RTK base (z robota) jako plovoucí bod + šipka od pevného slotu base + odchylka [m]. */
    void drawBaseLink(Canvas c) {
        double[] b = basePos; if (b == null) return;
        MissionSlots.Slot s = slots().get(MissionSlots.BASE); if (!s.valid) return;
        double[] ws = en(s.lat, s.lon); double se = ws[0], sn = ws[1], sg = ground(se, sn);
        double[] wr = en(b[0], b[1]); double re = wr[0], rn = wr[1], rg = ground(re, rn);
        float[] oS = new float[3], oR = new float[3];
        boolean okS = proj(se, sn, sg + Math.max(0.1, s.heightM), oS);
        boolean okR = proj(re, rn, rg + 1.8, oR);          // plovoucí bod nad reálnou base
        double off = Math.hypot(re - se, rn - sn);
        if (okS && okR) {
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(0xFFFFC107);
            c.drawLine(oS[0], oS[1], oR[0], oR[1], plPaint);
            double ang = Math.atan2(oR[1] - oS[1], oR[0] - oS[0]); float ah = 11 * d;
            c.drawLine(oR[0], oR[1], (float) (oR[0] - ah * Math.cos(ang - 0.4)), (float) (oR[1] - ah * Math.sin(ang - 0.4)), plPaint);
            c.drawLine(oR[0], oR[1], (float) (oR[0] - ah * Math.cos(ang + 0.4)), (float) (oR[1] - ah * Math.sin(ang + 0.4)), plPaint);
        }
        if (okR) {
            float r = 6 * d; Path dia = new GPath();
            dia.moveTo(oR[0], oR[1] - r); dia.lineTo(oR[0] + r, oR[1]); dia.lineTo(oR[0], oR[1] + r); dia.lineTo(oR[0] - r, oR[1]); dia.close();
            plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFFFFEB3B); c.drawPath(dia, plPaint);
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setColor(0xFF000000); plPaint.setStrokeWidth(1.5f * d); c.drawPath(dia, plPaint);
            plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFFFFFFFF); plPaint.setTextSize(12 * d);
            c.drawText(String.format(java.util.Locale.US, "RTK base reál · Δ %.2f m", off), oR[0] + 9 * d, oR[1] - 6 * d, plPaint);
        }
    }

    /** Úsečka obtažená po terénu: navzorkuje body na zemi (+hAbove) a spojí je – paprsky protnou podlahu/terén. */
    void drapeSeg(Canvas c, double e1, double n1, double e2, double n2, double hAbove) {
        int k = 10; float[] o = new float[3]; float px = 0, py = 0; boolean have = false;
        for (int i = 0; i <= k; i++) {
            double t = (double) i / k, e = e1 + (e2 - e1) * t, n = n1 + (n2 - n1) * t;
            if (proj(e, n, groundVis(e, n) + hAbove, o)) {
                if (have) c.drawLine(px, py, o[0], o[1], plPaint);
                px = o[0]; py = o[1]; have = true;
            } else have = false;
        }
    }
    /** Úsečka mezi dvěma 3D body (svislá rovina nivelace). */
    void line3(Canvas c, double e1, double n1, double u1, double e2, double n2, double u2) {
        float[] a = new float[3], b = new float[3];
        if (proj(e1, n1, u1, a) && proj(e2, n2, u2, b)) c.drawLine(a[0], a[1], b[0], b[1], plPaint);
    }

    /** Kvádr L×W×H [m] se středem (e0,n0), spodkem ve výšce baseU, natočený o hd [rad]; horní stěna vyplněna, hrany obtaženy. */
    boolean drawBox(Canvas c, double e0, double n0, double baseU, double L, double W, double H, double hd, int topCol, int outline) {
        double aE = Math.sin(hd), aN = Math.cos(hd), pE = Math.cos(hd), pN = -Math.sin(hd);
        float[][] s = new float[8][2]; float[] o = new float[3];
        for (int sx = 0; sx < 2; sx++) for (int sy = 0; sy < 2; sy++) for (int sz = 0; sz < 2; sz++) {
            int i = sx * 4 + sy * 2 + sz;
            double dx = (sx == 0 ? -1 : 1) * L / 2, dy = (sy == 0 ? -1 : 1) * W / 2, dz = (sz == 0 ? 0 : H);
            if (!proj(e0 + aE * dx + pE * dy, n0 + aN * dx + pN * dy, baseU + dz, o)) return false;
            s[i][0] = o[0]; s[i][1] = o[1];
        }
        Path top = new GPath(); top.moveTo(s[1][0], s[1][1]); top.lineTo(s[3][0], s[3][1]); top.lineTo(s[7][0], s[7][1]); top.lineTo(s[5][0], s[5][1]); top.close();
        plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(topCol); c.drawPath(top, plPaint);
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2 * d); plPaint.setColor(outline);
        int[][] E = { {0,1},{2,3},{4,5},{6,7},{0,2},{1,3},{4,6},{5,7},{0,4},{1,5},{2,6},{3,7} };
        for (int[] e : E) c.drawLine(s[e[0]][0], s[e[0]][1], s[e[1]][0], s[e[1]][1], plPaint);
        return true;
    }

    /** RTK základna: bílá krabička (jako od bot) s LED stavu RTK, volitelně na stativu výšky tripodH. */
    void drawBaseStation(Canvas c, double e0, double n0, double groundU, double tripodH, double hd, int ledCol) {
        double baseU = groundU + Math.max(0, tripodH);
        if (tripodH > 0.05) {                                 // stativ: 3 nohy od země k spodku krabičky
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2 * d); plPaint.setColor(0xFFB0BEC5);
            for (int k = 0; k < 3; k++) { double a = k * 2 * Math.PI / 3; line3(c, e0 + 0.16 * Math.sin(a), n0 + 0.16 * Math.cos(a), groundU, e0, n0, baseU); }
        }
        drawBox(c, e0, n0, baseU, 0.30, 0.18, 0.12, hd, 0xFFECEFF1, 0xFF607D8B);   // bílá krabička 30×18×12 cm
        float[] o = new float[3];                             // LED na horní straně vpředu, barva = stav RTK
        double aE = Math.sin(hd), aN = Math.cos(hd);
        if (proj(e0 + aE * 0.10, n0 + aN * 0.10, baseU + 0.125, o)) { plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(ledCol); c.drawCircle(o[0], o[1], 3.5f * d, plPaint); }
    }

    /** Model vozidla na zemi (bod kalibrace / start mise): 0 robot, 1 RC auto, 2 letadlo, 3 vrtulník, 4 dron. Kvádr + šipka směru + specifika. */
    void drawVehicle(Canvas c, double e0, double n0, double groundU, double hd, int type) {
        double aE = Math.sin(hd), aN = Math.cos(hd), pE = Math.cos(hd), pN = -Math.sin(hd);
        double bodyTop;
        switch (type) {
            case 1: drawBox(c, e0, n0, groundU, 0.30, 0.16, 0.10, hd, 0xFF455A64, 0xFFCFD8DC); bodyTop = 0.10; break;   // RC auto
            case 2: {                                                                                                  // letadlo: trup + křídla
                drawBox(c, e0, n0, groundU + 0.05, 0.55, 0.08, 0.08, hd, 0xFF546E7A, 0xFFCFD8DC); bodyTop = 0.13;
                plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(3 * d); plPaint.setColor(0xFFCFD8DC);
                line3(c, e0 + pE * 0.32, n0 + pN * 0.32, groundU + 0.09, e0 - pE * 0.32, n0 - pN * 0.32, groundU + 0.09);   // křídla
                line3(c, e0 - aE * 0.26 + pE * 0.12, n0 - aN * 0.26 + pN * 0.12, groundU + 0.09, e0 - aE * 0.26 - pE * 0.12, n0 - aN * 0.26 - pN * 0.12, groundU + 0.09); // ocas
                break;
            }
            case 3: {                                                                                                  // vrtulník: tělo + rotor + ocas
                drawBox(c, e0, n0, groundU, 0.32, 0.16, 0.16, hd, 0xFF455A64, 0xFFCFD8DC); bodyTop = 0.16;
                plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(0xFFCFD8DC);
                line3(c, e0 + aE * 0.28, n0 + aN * 0.28, groundU + 0.22, e0 - aE * 0.28, n0 - aN * 0.28, groundU + 0.22);   // hlavní rotor
                line3(c, e0 + pE * 0.28, n0 + pN * 0.28, groundU + 0.22, e0 - pE * 0.28, n0 - pN * 0.28, groundU + 0.22);
                line3(c, e0 - aE * 0.16, n0 - aN * 0.16, groundU + 0.10, e0 - aE * 0.40, n0 - aN * 0.40, groundU + 0.10);   // ocas
                break;
            }
            case 4: {                                                                                                  // dron: tělo + 4 ramena s rotory
                drawBox(c, e0, n0, groundU + 0.03, 0.16, 0.16, 0.06, hd, 0xFF37474F, 0xFFCFD8DC); bodyTop = 0.09;
                plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2 * d); plPaint.setColor(0xFFCFD8DC);
                double[] dx = { 0.18, 0.18, -0.18, -0.18 }, dy = { 0.18, -0.18, 0.18, -0.18 };
                float[] ctr = new float[3], arm = new float[3];
                for (int i = 0; i < 4; i++) {
                    double re = e0 + aE * dx[i] + pE * dy[i], rn = n0 + aN * dx[i] + pN * dy[i];
                    if (proj(e0, n0, groundU + 0.06, ctr) && proj(re, rn, groundU + 0.06, arm)) { c.drawLine(ctr[0], ctr[1], arm[0], arm[1], plPaint); c.drawCircle(arm[0], arm[1], 5 * d, plPaint); }
                }
                break;
            }
            default: drawBox(c, e0, n0, groundU, 0.38, 0.30, 0.14, hd, 0xFF455A64, 0xFFCFD8DC); bodyTop = 0.14; break;  // robot
        }
        float[] a = new float[3], b = new float[3];                                                                     // šipka směru
        if (proj(e0, n0, groundU + bodyTop, a) && proj(e0 + aE * 0.3, n0 + aN * 0.3, groundU + bodyTop, b)) {
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(3 * d); plPaint.setColor(0xFF66BB6A);
            c.drawLine(a[0], a[1], b[0], b[1], plPaint);
            double ang = Math.atan2(b[1] - a[1], b[0] - a[0]); float ah = 8 * d;
            c.drawLine(b[0], b[1], (float) (b[0] - ah * Math.cos(ang - 0.5)), (float) (b[1] - ah * Math.sin(ang - 0.5)), plPaint);
            c.drawLine(b[0], b[1], (float) (b[0] - ah * Math.cos(ang + 0.5)), (float) (b[1] - ah * Math.sin(ang + 0.5)), plPaint);
        }
    }

    int rtkLedColor() {   // stav RTK base z robota: 2=fix zelená, >=0 oranžová, jinak červená; při umísťování oranžová
        double[] b = basePos; if (b == null || b.length < 5) return 0xFFFFB300;
        int st = (int) b[4]; return st >= 2 ? 0xFF00E676 : st >= 0 ? 0xFFFFB300 : 0xFFFF5252;
    }
}
