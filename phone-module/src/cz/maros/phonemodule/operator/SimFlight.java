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
/** Letová fyzika: natočení v prostoru, dron (režimy), letadla, vrtulníky, RC modely; Level 3 – start mise, dráha, reálný prostředek. */
abstract class SimFlight extends SimBase {
    SimFlight(Context c, double lat, double lon) { super(c, lat, lon); }

    // ============================================================ prostorové natočení (letadlo – akrobacie, dron – ACRO)
    // osy těla: F vpřed, Rt vpravo, Up nahoru (jako Model3D.tr); natočení se drží v nich, kurz/sklon/náklon se z nich dopočítají
    final double[] aF = new double[3], aR = new double[3], aU = new double[3];
    void eulerToAxes() {
        double sr = Math.sin(roll * D2R), cr = Math.cos(roll * D2R), sp = Math.sin(pitch * D2R), cp = Math.cos(pitch * D2R), sy = Math.sin(yaw * D2R), cy = Math.cos(yaw * D2R);
        aF[0] = cp * sy; aF[1] = cp * cy; aF[2] = sp;
        aR[0] = sr * sp * sy + cr * cy; aR[1] = sr * sp * cy - cr * sy; aR[2] = -sr * cp;
        aU[0] = -cr * sp * sy + sr * cy; aU[1] = -cr * sp * cy - sr * sy; aU[2] = cr * cp;
    }
    void axesToEuler() {
        double l = Math.sqrt(aF[0] * aF[0] + aF[1] * aF[1] + aF[2] * aF[2]); for (int i = 0; i < 3; i++) aF[i] /= l;
        double d0 = aR[0] * aF[0] + aR[1] * aF[1] + aR[2] * aF[2]; for (int i = 0; i < 3; i++) aR[i] -= d0 * aF[i];
        l = Math.sqrt(aR[0] * aR[0] + aR[1] * aR[1] + aR[2] * aR[2]); for (int i = 0; i < 3; i++) aR[i] /= l;
        aU[0] = aR[1] * aF[2] - aR[2] * aF[1]; aU[1] = aR[2] * aF[0] - aR[0] * aF[2]; aU[2] = aR[0] * aF[1] - aR[1] * aF[0];   // Up = Rt × F
        pitch = Math.asin(clamp(aF[2], -1, 1)) / D2R;
        double cp = Math.cos(pitch * D2R);
        if (cp > 1e-4) yaw = (Math.atan2(aF[0], aF[1]) / D2R + 360) % 360;
        else yaw = (Math.atan2(-aU[0] * Math.signum(aF[2]), -aU[1] * Math.signum(aF[2])) / D2R + 360) % 360;   // svisle: kurz podle "nahoru"
        roll = Math.atan2(-aR[2], aU[2]) / D2R;
    }
    /** Otočení o rychlosti těla p (náklon, + vpravo), q (sklon, + nos nahoru), r (bočení, + nos vpravo) [°/s]. */
    void bodyRates(double p, double q, double r, double dt) {
        double P = p * D2R * dt, Q = q * D2R * dt, R = r * D2R * dt;
        for (int i = 0; i < 3; i++) {
            double f = aF[i], rt = aR[i], up = aU[i];
            aF[i] = f + Q * up + R * rt; aR[i] = rt - P * up - R * f; aU[i] = up + P * rt - Q * f;
        }
    }
    /** Letadlo: vztlak podél "nahoru" (podle rychlosti), tíha, tah; dráha letu sleduje nos, přebytek síly kolmo na nos ho stáčí. */
    void aeroStep(double dt, double p, double q, double r, double VS, double TH, double DK, double VMAX, double vCap) {
        eulerToAxes();
        bodyRates(p, q, r, dt);
        double k = Math.min(1, Math.pow(spd / (VS * 1.2), 2));                  // pod pádovou rychlostí slábne vztlak
        double lift = G * k * aU[2];                                            // na zádech: záporný vztlak (potlačeno) drží výšku
        double ax = lift * aU[0], ay = lift * aU[1], az = lift * aU[2] - G;
        double along = ax * aF[0] + ay * aF[1] + az * aF[2];
        double px = ax - along * aF[0], py = ay - along * aF[1], pz = az - along * aF[2];
        double v = Math.max(3, spd);
        bodyRates(0, (px * aU[0] + py * aU[1] + pz * aU[2]) / v / D2R, (px * aR[0] + py * aR[1] + pz * aR[2]) / v / D2R, dt);
        axesToEuler();
        double a = thr * TH - DK * Math.pow(spd / VMAX, 2) - G * aF[2];
        spd = clamp(spd + a * dt, 0, vCap);
    }

    // ============================================================ dron: letové režimy ACRO / LEVEL / BARO / GPS HOLD / RTH
    public static final int D_ACRO = 0, D_LEVEL = 1, D_BARO = 2, D_GPS = 3, D_RTH = 4;
    public static final String[] DRONE_MODE = { "ACRO", "LEVEL", "BARO", "GPS HOLD", "RTH" };
    public int droneMode = D_BARO;
    double homeE = Double.NaN, homeN, homeU, holdE = Double.NaN, holdN, holdU = Double.NaN;
    public void setDroneMode(int m) {
        droneMode = m; holdE = Double.NaN; holdU = Double.NaN;
        if (m == D_RTH && Double.isNaN(homeE)) { droneMode = D_GPS; msg("RTH: domov není (místo vzletu) – GPS HOLD"); return; }
        if (m != D_ACRO && mode == DRONE) { roll = clamp(((roll + 540) % 360) - 180, -35, 35); pitch = clamp(pitch, -35, 35); }
        msg("Dron: " + DRONE_MODE[droneMode]);
    }
    /** Rate profil jako Betaflight: střed 200 °/s, na okraji 670 °/s. */
    static double fpvRate(double s) { double a = Math.abs(s); return Math.signum(s) * (200 * a + 470 * a * a * a); }
    /**
     * FPV dron 5" freestyle (akro): tah TWR 5 podél osy nahoru těla, plyn^1,3; odpor 0,045·v² + 0,08·v; rotace jen rychlostmi
     * (bez vyrovnání); dotek do 7 m/s se odrazí, rychlejší náraz = havárie. Kroky po 5 ms.
     */
    void stepFpv(double dt) {
        fpvThr = clamp((ly + 1) / 2, 0, 1);
        int steps = Math.max(1, (int) Math.ceil(dt / 0.005)); double h = dt / steps;
        eulerToAxes();
        for (int st = 0; st < steps; st++) {
            if (!(onGround && fpvThr < 0.08)) bodyRates(fpvRate(rx), -fpvRate(ry), fpvRate(lx) * 0.7, h);
            double tA = 5 * G * Math.pow(fpvThr, 1.3), vm = Math.sqrt(ve_ * ve_ + vn_ * vn_ + vu_ * vu_), dk = 0.045 * vm + 0.08;
            ve_ += (aU[0] * tA - ve_ * dk) * h; vn_ += (aU[1] * tA - vn_ * dk) * h; vu_ += (aU[2] * tA - G - vu_ * dk) * h;
            double ne = e + ve_ * h, nn = n + vn_ * h, nu = u + vu_ * h;
            if (hitsBuilding(ne, nn, nu, nu + 0.08, 0.13)) {
                if (vm > 7) { axesToEuler(); crash(String.format(Locale.US, "FPV: náraz %.0f km/h", vm * 3.6)); return; }
                ve_ *= -0.25; vn_ *= -0.25; vu_ *= -0.25; continue;
            }
            e = ne; n = nn; u = nu;
            double g = floorAt(e, n, u);
            if (u <= g) {
                if (vu_ < -7 || vm > 9) { u = g; axesToEuler(); crash(String.format(Locale.US, "FPV: dopad %.0f km/h", vm * 3.6)); return; }
                u = g; if (vu_ < 0) vu_ = 0; ve_ *= 0.9; vn_ *= 0.9; onGround = true;
            } else onGround = u <= g + 0.02;
        }
        axesToEuler();
        if (onGround && fpvThr < 0.08) { pitch *= 0.85; roll *= 0.85; }       // leží na zemi
        spd = Math.hypot(ve_, vn_);
    }

    @Override void racePose(RaceFly r) {
        for (int i = 0; i < 3; i++) { aF[i] = r.F[i]; aU[i] = r.U[i]; } aR[0] = aF[1] * aU[2] - aF[2] * aU[1]; aR[1] = aF[2] * aU[0] - aF[0] * aU[2]; aR[2] = aF[0] * aU[1] - aF[1] * aU[0]; axesToEuler(); fpvThr = r.throttle();
    }
    void stepDrone(double dt) {
        if (raceBusy) { raceBusy = false; return; }
        if (fpv) { stepFpv(dt); return; }
        if (mavic != null) { stepMavic(dt); return; }
        if (onGround) { homeE = e; homeN = n; homeU = u; }                     // domov = místo vzletu
        boolean sticks = Math.abs(rx) + Math.abs(ry) + Math.abs(lx) > 0.25;
        if (droneMode == D_RTH && sticks && !onGround) { droneMode = D_GPS; holdE = Double.NaN; msg("RTH zrušen páčkou – GPS HOLD"); }
        final double[] tv = trajV;                                              // let po trajektorii (planovac misi): rychlost misto pacek
        int m = tv != null ? D_GPS : droneMode;
        if (m == D_ACRO) {                                                      // rychlosti otáčení, plyn přímo, bez vyrovnání (přemety)
            eulerToAxes();
            bodyRates(rx * 400, -ry * 400, lx * 250, dt);
            axesToEuler();
            double T = onGround && ly < 0.05 ? 0 : G * (1 + ly * 0.95);          // páčka uprostřed = vznášení
            ve_ += (T * aU[0] - 0.3 * ve_) * dt; vn_ += (T * aU[1] - 0.3 * vn_) * dt; vu_ += (T * aU[2] - G - 0.3 * vu_) * dt;
            moveAir(dt, 0.2);
            if (onGround) { ve_ *= 0.8; vn_ *= 0.8; vu_ = Math.max(0, vu_); pitch *= 0.8; roll *= 0.8; }
            spd = Math.hypot(ve_, vn_);
            return;
        }
        double pT, rT, vuT = Double.NaN, s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
        if (m == D_LEVEL || m == D_BARO) { double mx = m == D_LEVEL ? 35 : 25; pT = -ry * mx; rT = rx * mx; if (m == D_BARO) vuT = ly * 5; }
        else {                                                                  // GPS HOLD / RTH: chtěná rychlost -> náklon
            double vE, vN;
            if (tv != null) { vE = tv[0]; vN = tv[1]; vuT = tv[2]; yaw = (yaw + clamp(((tv[3] - yaw + 540) % 360) - 180, -120 * dt, 120 * dt) + 360) % 360; holdE = Double.NaN; }
            else if (m == D_RTH) {
                double dx = homeE - e, dy = homeN - n, dist = Math.hypot(dx, dy), safe = Math.max(homeU + 20, ground(e, n) + 5);
                if (dist > 2 && u < safe - 0.8) { vE = 0; vN = 0; vuT = 3; msg(String.format(Locale.US, "RTH: stoupám na %.0f m", safe - homeU)); }
                else if (dist > 1.2) { double v = Math.min(8, dist * 0.6); vE = dx / dist * v; vN = dy / dist * v; vuT = clamp((safe - u) * 0.8, -2, 2); yaw = (yaw + clamp((((Math.atan2(dx, dy) / D2R) - yaw + 540) % 360) - 180, -90 * dt, 90 * dt) + 360) % 360; msg(String.format(Locale.US, "RTH: domů %.0f m", dist)); }
                else { vE = dx; vN = dy; vuT = u - ground(e, n) > 3 ? -2 : -0.8; if (onGround) { droneMode = D_GPS; msg("RTH: přistáno"); } }
            } else {
                double vf = -ry * 8, vr = rx * 8;
                if (Math.abs(rx) + Math.abs(ry) > 0.08) { holdE = Double.NaN; vE = vf * s + vr * c; vN = vf * c - vr * s; }
                else { if (Double.isNaN(holdE)) { holdE = e + ve_ * 0.6; holdN = n + vn_ * 0.6; } vE = clamp((holdE - e) * 0.9, -4, 4); vN = clamp((holdN - n) * 0.9, -4, 4); }   // páčka puštěná: zabrzdit a držet místo
                vuT = ly * 4;
            }
            double aE = clamp((vE - ve_) * 1.6, -6, 6), aN = clamp((vN - vn_) * 1.6, -6, 6);
            double aFw = aE * s + aN * c, aRt = aE * c - aN * s;
            pT = clamp(-Math.atan(aFw / G) / D2R, -30, 30); rT = clamp(Math.atan(aRt / G) / D2R, -30, 30);
        }
        double a = 1 - Math.exp(-dt / 0.15);
        pitch += (pT - pitch) * a; roll += (rT - roll) * a;
        if (m != D_RTH) yaw = (yaw + lx * 120 * dt + 360) % 360;
        double af = G * Math.tan(-pitch * D2R), ar = G * Math.tan(roll * D2R);
        s = Math.sin(yaw * D2R); c = Math.cos(yaw * D2R);
        ve_ += (af * s + ar * c - 0.3 * ve_) * dt;
        vn_ += (af * c - ar * s - 0.3 * vn_) * dt;
        if (m == D_LEVEL) {                                                     // plyn přímo: náklonem dron klesá (výška se nedrží)
            double T = onGround && ly < 0.05 ? 0 : G * (1 + ly * 0.9);
            vu_ += (T * Math.cos(pitch * D2R) * Math.cos(roll * D2R) - G - 0.4 * vu_) * dt;
        } else {                                                                // BARO / GPS / RTH: drží výšku, páčka = stoupání
            if (tv == null && Math.abs(vuT) < 0.15 && !onGround) { if (Double.isNaN(holdU)) holdU = u; vuT = clamp((holdU - u) * 1.2, -2, 2); } else holdU = Double.NaN;
            vu_ += (vuT - vu_) * (1 - Math.exp(-dt / 0.3));
        }
        moveAir(dt, 0.2);
        if (onGround) { ve_ *= 0.8; vn_ *= 0.8; if (ly <= 0.05) { pitch *= 0.8; roll *= 0.8; } }
        spd = Math.hypot(ve_, vn_);
    }

    /** Mavic Pro z planovace: model Mavic (odezva, naklon, vitr, baterie). Packy jako na ovladaci DJI v rezimu P: rychlost do 16 m/s, po pusteni brzdi a drzi misto. */
    void stepMavic(double dt) {
        Mavic q = mavic; if (onGround) { homeE = e; homeN = n; homeU = u; }
        q.v[0] = ve_; q.v[1] = vn_; q.v[2] = vu_; double vE = 0, vN = 0, vU = 0, ty = Double.NaN, s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R), h = u - ground(e, n), me = e + q.errE(), mn = n + q.errN(); double[] tv = trajV;
        boolean sticks = Math.abs(rx) + Math.abs(ry) + Math.abs(lx) > 0.25; if (droneMode == D_RTH && sticks && !onGround) { droneMode = D_GPS; holdE = Double.NaN; msg("Návrat zrušen páčkou"); }
        if (q.bat < 0.1 && !onGround && tv == null && droneMode != D_RTH) { vU = -1.5; }
        else if (tv != null) { vE = tv[0]; vN = tv[1]; vU = tv[2]; ty = tv[3]; holdE = holdU = Double.NaN; }
        else if (droneMode == D_RTH) {                                          // navrat jako DJI: dal nez 20 m nejdriv do 30 m nad start
            double dx = homeE - me, dy = homeN - mn, dist = Math.hypot(dx, dy), top = homeU + 30;
            if (dist > 20 && u < top - 1 && !mavicHome) vU = 3;
            else if (dist > 1) { mavicHome = true; double v = Math.min(10, dist * 0.5); vE = dx / dist * v; vN = dy / dist * v; if (dist > 5) ty = (Math.atan2(dx, dy) / D2R + 360) % 360; }
            else { vE = dx * 0.6; vN = dy * 0.6; vU = h > 6 ? -3 : h > 1.5 ? -1 : -0.5; if (onGround) { droneMode = D_GPS; mavicHome = false; msg("Doma, přistáno"); return; } }
        } else {
            double f = -ry * Math.abs(ry) * 0.4 - ry * 0.6, r = rx * Math.abs(rx) * 0.4 + rx * 0.6; vE = 16 * (f * s + r * c); vN = 16 * (f * c - r * s); vU = ly > 0 ? ly * 4 : ly * 3; ty = Math.abs(lx) > 0.05 ? (yaw + lx * 40 + 360) % 360 : Double.NaN;
            if (Math.hypot(rx, ry) < 0.08) { if (Math.hypot(ve_, vn_) > 1) holdE = Double.NaN; else { if (Double.isNaN(holdE)) { holdE = me; holdN = mn; } vE = (holdE - me) * 0.8; vN = (holdN - mn) * 0.8; } } else holdE = Double.NaN;
            if (Math.abs(ly) < 0.05 && !onGround) { if (Double.isNaN(holdU)) holdU = u; vU = clamp(holdU - u, -1, 1); } else holdU = Double.NaN;
        }
        if (onGround && vU < 0.05) { q.ground(); q.yaw = yaw; ve_ = vn_ = 0; vu_ = -0.2; moveAir(dt, 0.15); pitch *= 0.8; roll *= 0.8; spd = 0; return; }
        if (!onGround && vU < -0.8 && h < 0.7) vU = -0.8;                        // tesne nad zemi dosedne zvolna sam
        q.yaw = yaw; q.step(vE, vN, vU, ty, false, h, dt); ve_ = q.v[0]; vn_ = q.v[1]; vu_ = q.v[2]; yaw = q.yaw; s = Math.sin(yaw * D2R); c = Math.cos(yaw * D2R);
        pitch = -Math.atan((q.aE * s + q.aN * c) / G) / D2R; roll = Math.atan((q.aE * c - q.aN * s) / G) / D2R; moveAir(dt, 0.2); spd = Math.hypot(ve_, vn_);
        int w = q.bat < 0.1 ? 2 : q.bat < 0.25 ? 1 : 0; if (w > mavicWarn) { mavicWarn = w; msg(w == 1 ? "Baterie 25 % – je čas vrátit se" : "Baterie 10 % – Mavic přistává sám"); if (w == 2) { trajAp = false; droneMode = D_GPS; } }
    }
    private int mavicWarn;
    @Override void planRth(boolean on) { if (on) droneMode = D_RTH; else if (mode == DRONE) droneMode = D_GPS; holdE = holdU = Double.NaN; }
    @Override void mavicReset() { mavicHome = false; mavicWarn = 0; }

    void stepHeli(double dt) {
        if (rcModel()) { stepRcHeli(dt); return; }
        double pT = -ry * 22, rT = rx * 32, a = 1 - Math.exp(-dt / 0.5);
        pitch += (pT - pitch) * a; roll += (rT - roll) * a;
        double hv = Math.hypot(ve_, vn_);
        double turn = onGround ? 0 : G * Math.tan(roll * D2R) / Math.max(12, hv) / D2R * Math.min(1, hv / 15);   // koordinovana zatacka
        yaw = (yaw + (lx * 70 + turn) * dt + 360) % 360;
        double af = G * Math.tan(-pitch * D2R), ar = G * Math.tan(roll * D2R), s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
        double kd = rcModel() ? 0.15 + 0.01 * hv : 0.02 + 0.0004 * hv;        // odpor: max ~280 km/h pri plnem predklonu (RC vrtulník ~15 m/s)
        if (!onGround) {
            ve_ += (af * s + ar * c - kd * ve_) * dt;
            vn_ += (af * c - ar * s - kd * vn_) * dt;
        }
        double vt = ly * (rcModel() ? 4 : 10) + (onGround && ly < 0.05 ? -1 : 0);
        vu_ += (vt - vu_) * (1 - Math.exp(-dt / 0.8));
        if (onGround && vu_ <= 0) { ve_ *= 0.85; vn_ *= 0.85; pitch *= 0.85; roll *= 0.85; }
        moveAir(dt, rcModel() ? 0.5 : 1.5);
        spd = Math.hypot(ve_, vn_);
        double rt = onGround && ly <= 0.05 ? 3.0 : 4.6;                       // otacky rotoru (ot/s)
        rotorRps += (rt - rotorRps) * Math.min(1, dt * 0.8);
        rotorPh = (rotorPh + rotorRps * 2 * Math.PI * dt) % (Math.PI * 2);
    }

    /** RC vrtulník T-Rex 450 / 250 (flybarless): 3D = páčky jsou rychlosti otáčení a kolektiv ± (dole záporný tah → let na zádech);
     *  stabilizace = úhel páčkou se samovyrovnáním, kolektiv = stoupání. Na zemi s kolektivem dole stojí. */
    void stepRcHeli(double dt) {
        boolean t250 = rcType == RC_TREX250;
        double RR = t250 ? 480 : 400, YR = t250 ? 700 : 600, climb = t250 ? 7 : 9, hv = Math.hypot(ve_, vn_);
        if (heli3D) {
            eulerToAxes();
            bodyRates(onGround ? 0 : rx * RR, onGround ? 0 : -ry * RR, lx * YR * (onGround ? 0.2 : 1), dt);
            axesToEuler();
            double T = ly >= 0 ? G * (1 + ly * 1.8) : G * (1 + ly * 2.6);       // kolektiv: střed = vznášení, dole -1,6 g
            if (onGround && ly <= 0.05) T = 0;
            double kd = 0.25 + 0.02 * Math.sqrt(hv * hv + vu_ * vu_);
            ve_ += (T * aU[0] - kd * ve_) * dt; vn_ += (T * aU[1] - kd * vn_) * dt; vu_ += (T * aU[2] - G - kd * vu_) * dt;
            moveAir(dt, 0.4);
            if (onGround) { ve_ *= 0.8; vn_ *= 0.8; vu_ = Math.max(0, vu_); pitch *= 0.8; roll *= 0.8; }
        } else {
            double pT = -ry * 35, rT = rx * 40, a = 1 - Math.exp(-dt / 0.2);
            pitch += (pT - pitch) * a; roll += (rT - roll) * a;
            double turn = onGround ? 0 : G * Math.tan(roll * D2R) / Math.max(5, hv) / D2R * Math.min(1, hv / 6);
            yaw = (yaw + (lx * YR * 0.4 + turn) * dt + 360) % 360;
            double af = G * Math.tan(-pitch * D2R), ar = G * Math.tan(roll * D2R), sn = Math.sin(yaw * D2R), cs = Math.cos(yaw * D2R), kd = 0.25 + 0.012 * hv;
            if (!onGround) { ve_ += (af * sn + ar * cs - kd * ve_) * dt; vn_ += (af * cs - ar * sn - kd * vn_) * dt; }
            double vt = ly * climb + (onGround && ly < 0.05 ? -1 : 0);
            vu_ += (vt - vu_) * (1 - Math.exp(-dt / 0.35));
            if (onGround && vu_ <= 0) { ve_ *= 0.85; vn_ *= 0.85; pitch *= 0.85; roll *= 0.85; }
            moveAir(dt, 0.4);
        }
        spd = Math.hypot(ve_, vn_);
        double rt = onGround && ly <= 0.05 ? 6 : 11;                           // otáčky pro animaci (ot/s, obraz)
        rotorRps += (rt - rotorRps) * Math.min(1, dt * 1.5);
        rotorPh = (rotorPh + rotorRps * 2 * Math.PI * dt) % (Math.PI * 2);
    }

    /** Pohyb ve vzduchu se srazkou s terenem a budovami. */
    void moveAir(double dt, double rad) {
        double ne = e + ve_ * dt, nn = n + vn_ * dt, nu = u + vu_ * dt;
        if (hitsBuilding(ne, nn, nu, nu + rad, rad)) {
            if (airplane() || Math.hypot(ve_, vn_) > 6) { crash("Náraz do budovy"); return; }
            ve_ = -ve_ * 0.3; vn_ = -vn_ * 0.3; msg("Budova!"); return;
        }
        e = ne; n = nn; u = nu;
        double g = floorAt(e, n, u);
        onGround = u <= g + 0.02;
        if (onGround) { if (vu_ < -6 && mode == DRONE || vu_ < -5 && mode == HELI) { crash("Tvrdý dopad"); return; } u = g; vu_ = Math.max(0, vu_); }
    }

    /**
     * Pozemni vozidla (kinematicky "bicycle" model s prilnavosti): robot = diferencialni podvozek (otaceni na miste),
     * RC auto a auto = Ackermann, prilnavost mu*g omezuje boční zrychleni (pri prekroceni auto klouze).
     */
    void stepGround(double dt, double vmax, double wheelbase, double maxSteer, double mu, double rad, boolean diff) {
        if (mode == CAR) { stepCarDyn(dt); return; }
        double s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
        double vl = ve_ * s + vn_ * c, vt = ve_ * c - vn_ * s;            // podelna a pricna rychlost
        double steerIn = Math.abs(rx) > 0.05 ? rx : lx;
        if (diff) {
            double vt0 = ly * vmax;
            vl += clamp(vt0 - vl, -2 * dt, 2 * dt);
            double wt = steerIn * 90;
            wrate += clamp(wt - wrate, -360 * dt, 360 * dt);
            vt = 0;
        } else {
            double acc = mode == BIKE ? 1.6 : mode == MOTO ? 6.5 : mode == CAR ? 8.0 : vmax > 20 ? 4.5 : 9, brk = mode == BIKE ? 4 : mode == CAR ? 11 : vmax > 20 ? 9 : 12, a;
            if (ly > 0.02) a = vl < -0.3 ? brk * ly : acc * ly * (1 - vl / vmax);
            else if (ly < -0.02) a = vl > 0.3 ? brk * ly : acc * 0.5 * ly * (1 + vl / (vmax * 0.3));
            else a = -Math.signum(vl) * Math.min(Math.abs(vl) / dt, 0.4);
            // tření převodů a odpor valení: RC auto má na prázdno velký odpor převodovky (na mírném kopci stojí), auto menší
            double fr = mode == RC ? 1.6 : mode == CAR ? 0.25 : mode == BIKE || mode == MOTO ? 0.15 : 0.3, gs = G * Math.sin(pitch * D2R);
            boolean coast = Math.abs(ly) <= 0.02;
            if (coast && Math.abs(vl) < 0.25 && Math.abs(gs) <= fr) { vl = 0; a = 0; gs = 0; }                 // stojí: tření udrží
            else if (coast) a -= Math.signum(vl) * Math.min(fr, Math.abs(vl) / dt);
            a -= gs + 0.002 * vl * Math.abs(vl) * (vmax > 20 ? 0.2 : 1);
            vl += a * dt;
            double st = steerIn * maxSteer / (1 + (vmax > 20 ? vl * vl / 300 : vl * vl / 400));
            double wKin = vl / wheelbase * Math.tan(st * D2R) / D2R;          // st/s
            double latDemand = Math.abs(vl * wKin * D2R), grip = mu * G;
            wrate = latDemand > grip * 1.5 ? wKin * grip * 1.5 / latDemand : wKin;
            slip = (float) clamp((latDemand - grip) / grip, 0, 1) + (float) (Math.abs(a) > (vmax > 20 ? 7.5 : 10) && Math.abs(vl) > 3 ? 0.4 : 0);
            vt *= Math.exp(-dt * (latDemand > grip ? 2 : 10));                // smyk: pricna rychlost dobiha pomaleji
        }
        yaw = (yaw + wrate * dt + 360) % 360;
        s = Math.sin(yaw * D2R); c = Math.cos(yaw * D2R);
        double nve = vl * s + vt * c, nvn = vl * c - vt * s;
        double ne = e + nve * dt, nn = n + nvn * dt;
        double g = surfaceAt(ne, nn, u);
        if (hitsBuilding(ne, nn, g + 0.05, g + 1, rad)) {
            if (Math.abs(vl) > 8) msg("Náraz do budovy!"); else msg("Překážka");
            if (audio != null && Math.abs(vl) > 1) audio.bang++;
            ve_ = -nve * 0.3; vn_ = -nvn * 0.3; return;
        }
        e = ne; n = nn; ve_ = nve; vn_ = nvn;
        u = g; onGround = true;
        double L = Math.max(0.3, size() * 0.5);                             // sklon podle terenu pod vozidlem
        pitch = Math.atan2(floorAt(e + L * s, n + L * c, u) - floorAt(e - L * s, n - L * c, u), 2 * L) / D2R;     // i na mostě (ne podle údolí)
        roll = Math.atan2(floorAt(e - L * c * 0.5, n + L * s * 0.5, u) - floorAt(e + L * c * 0.5, n - L * s * 0.5, u), L) / D2R;
        spd = vl;
    }

    /**
     * Auto hráče s plnou fyzikou {@link VehicleDyn}: sportovní liftback 4×4 (~440 kW, 1 700 kg, 0–100 ~3,7 s), pneumatiky
     * s třecí elipsou (smyk, přetáčivost na plyn), přenos zatížení, srážky s budovami jako tuhé těleso (odraz + roztočení)
     * a s policejními auty v honičce. Páčky: nahoru plyn, dolů brzda (stojí → couvání), volant pravou nebo levou vodorovně.
     */
    double carThr, carBrk;
    void stepCarDyn(double dt) {
        VehicleDyn d = pcar;
        double psi = (90 - yaw) * D2R;
        if (d == null || Math.hypot(d.x - e, d.y - n) > 0.6 || Math.abs(VehicleDyn.wrap(d.psi - psi)) > 0.05) {   // první krok / teleport
            if (d == null) {
                d = new VehicleDyn(); d.m = 1700; d.iz = 2900; d.a = 1.4; d.b = 1.53; d.h = 0.5; d.halfL = 2.4; d.halfW = 0.93;
                d.mu = 1.25; d.cf = 135000; d.cr = 130000; d.power = 440000; d.fMax = 16000; d.brakeMax = 17000; d.cd = 0.62; d.awd = true;
                d.maxSteer = Math.toRadians(34);
                pcar = d;
            }
            d.x = e; d.y = n; d.psi = psi; d.setWorldVel(ve_, vn_); d.r = -wrate * D2R; d.steer = 0;
        }
        double[] sf = surfaceGrip(e, n);                                      // asfalt drží, tráva a polňačka kloužou
        double kk = Math.min(1, dt / 0.25); d.mu += (sf[0] - d.mu) * kk; d.crr += (sf[1] - d.crr) * kk;
        double steerIn = SimBase.dz(Math.abs(rx) > 0.05 ? rx : lx, 0.04);
        double si = Math.signum(steerIn) * (0.3 * Math.abs(steerIn) + 0.7 * steerIn * steerIn);   // jemně kolem středu, naplno na kraji
        double lyd = SimBase.dz(ly, 0.03), thrT = 0, brkT = 0;
        if (lyd > 0) { if (d.vx < -0.5) brkT = lyd; else { d.reverse = false; thrT = Math.pow(lyd, 1.4); } }
        else if (lyd < 0) { if (d.vx > 0.5 && !d.reverse) brkT = -lyd; else if (Math.abs(d.vx) < 0.6 || d.reverse) { d.reverse = true; thrT = -lyd * 0.7; } else brkT = -lyd; }
        else brkT = Math.abs(d.vx) < 0.8 ? 0.3 : 0.02;
        carThr += (thrT - carThr) * Math.min(1, dt / 0.1); carBrk += (brkT - carBrk) * Math.min(1, dt / 0.06);   // plyn a brzda plynule (bez cukání)
        d.handbrake = ly < -0.95 && d.vx > 8 && Math.abs(steerIn) > 0.6;        // ruční jen brzda na doraz + volant na doraz (smyk záměrně)
        double cmd = -si;
        if (d.vx > 4 && !d.handbrake) {                                       // stabilizace: protismyk a omezení přetáčivosti
            double beta = Math.atan2(d.vy, d.vx);
            if (Math.abs(beta) > 0.07) cmd += clamp(beta / d.maxSteer * 0.9, -0.6, 0.6);
            double rMax = d.mu * G / d.vx * 1.15;
            if (Math.abs(d.r) > rMax && Math.signum(d.r) == Math.signum(cmd)) cmd *= 0.6;
        }
        d.steerCmd = clamp(cmd, -1, 1);
        double tcs = !d.handbrake && d.slipR > 1.08 ? clamp(1 - (d.slipR - 1.08) * 2.5, 0.35, 1) : 1;   // protiprokluz
        d.throttle = carThr * tcs; d.brake = carBrk;
        final double gU = u;
        VehicleDyn.Ground gr = new VehicleDyn.Ground() {
            public double slopeX(double x, double y) { return (floorAt(x + 1, y, gU) - floorAt(x - 1, y, gU)) / 2; }
            public double slopeY(double x, double y) { return (floorAt(x, y + 1, gU) - floorAt(x, y - 1, gU)) / 2; }
        };
        VehicleDyn.Solid sol = new VehicleDyn.Solid() { public boolean inside(double x, double y) { double g = surfaceAt(x, y, gU); return hitsBuilding(x, y, g + 0.15, g + 1.1, 0); } };
        int sub = Math.max(1, (int) Math.ceil(dt / 0.006)); double h = dt / sub, imp = 0;
        for (int k = 0; k < sub; k++) { d.step(h, gr); imp = Math.max(imp, d.collideStatic(sol)); }
        double wd = wade(dt);
        if (wd > 0.3) { double k = Math.exp(-dt * (wd - 0.2) * 2.2); d.vx *= k; d.vy *= k; d.r *= k; }     // brod / hluboká voda brzdí
        if (imp > 1) { if (audio != null) audio.bang++; msg(imp > 8 ? String.format(Locale.US, "Náraz do budovy %.0f km/h – poškození %.0f %%", imp * 3.6, d.damage) : "Překážka"); }
        syncCar();
    }
    /** Stav auta hráče z fyziky do simulace (poloha, kurz, rychlost, sklon terénu, náklon karoserie). */
    void syncCar() {
        VehicleDyn d = pcar; if (d == null) return;
        e = d.x; n = d.y; yaw = ((90 - d.psi / D2R) % 360 + 360) % 360; ve_ = d.ve(); vn_ = d.vn(); wrate = -d.r / D2R; spd = d.vx;
        double g = surfaceAt(e, n, u); u = g; onGround = true;
        double s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R), L = 2.2;
        pitch = Math.atan2(floorAt(e + L * s, n + L * c, u) - floorAt(e - L * s, n - L * c, u), 2 * L) / D2R - clamp(d.ax * 0.25, -3, 3);
        roll = Math.atan2(floorAt(e - L * c * 0.5, n + L * s * 0.5, u) - floorAt(e + L * c * 0.5, n - L * s * 0.5, u), L) / D2R + clamp(-d.ay * 0.45, -5, 5);
        slip = (float) clamp(Math.max(d.slipF, d.slipR) - 1, 0, 1) + (d.handbrake ? 0.5f : 0);
    }

    /** Letadlo: tah, odpor, prepadnuti pod 26 m/s, koordinovana zatacka podle naklonu, vzlet od 30 m/s. */
    void stepPlane(double dt) {
        final boolean jet = mode == JET, rcp = rcModel();
        final int rt = rcp ? rcType : 0;
        final double VS = jet ? 65 : rcp ? RC_VS[rt] : 26, VR = jet ? 75 : rcp ? RC_VR[rt] : 30, VMAX = jet ? 320 : rcp ? RC_VMAX[rt] : 70, TH = jet ? 16 : rcp ? RC_TH[rt] : 4.2, DK = jet ? 15.5 : rcp ? RC_TH[rt] : 4;
        final double ROLLR = jet ? 200 : rcp ? RC_ROLL[rt] : 70, PITCHR = jet ? 45 : rcp ? RC_PITCH[rt] : 25, ROLLMAX = jet ? 85 : 75, PITCHMAX = jet ? 85 : rcp ? 70 : 60;
        if (invPitch) ry = -ry;                                             // obrácená výškovka (páčka nahoru = nos nahoru)
        if (apOn && !onGround && (Math.abs(ry) > 0.3 || Math.abs(rx) > 0.3)) {   // pilot sáhl na páčku: autopilot pryč, řídí ručně
            apOn = false; atOn = false; aimPending = false;
            msg(routeAp ? "Řídíš ručně – autopilot trasy převezme za 3 s bez páčky" : "Autopilot vypnut – řídíš ručně");
        }
        // stíhačka: podvozek sám ven nízko a pomalu, zasune se po vzletu; s vysunutým podvozkem a klapkami menší pádová rychlost
        double agl0 = u - ground(e, n);
        if (jet) {
            boolean want = onGround || agl0 < 25 && gearDown || agl0 < 400 && spd < 125;
            if (!onGround && agl0 > 60 && vu_ > 2 && spd > 95) want = false;
            if (want != gearDown) { gearDown = want; msg(want ? "Podvozek a klapky ven" : "Podvozek zasunut"); }
            gearPos += clamp((gearDown ? 1 : 0) - gearPos, -dt / 4, dt / 4);
        }
        final double VSx = jet && gearPos > 0.5 ? 50 : VS;
        if (Math.abs(ly) > 0.05) { lever = (float) clamp(lever + ly * (rcp ? 1.2 : 0.4) * dt, 0, 1); atOn = false; }
        if (atOn && !onGround) {                                            // A/T: potrebny tah + korekce rychlosti, paka se pohybuje sama
            double need = (DK * Math.pow(spd / VMAX, 2) + G * Math.sin(pitch * D2R)) / TH + (jet ? 0.015 : 0.06) * (apSpd - spd);
            lever = (float) clamp(lever + clamp(need - lever, -0.3 * dt, 0.3 * dt), 0.05, 1);
        }
        thr += clamp(lever - thr, -0.6 * dt, 0.6 * dt);                   // motor se roztaci/ubira s mirnym zpozdenim
        double g = ground(e, n);
        if (onGround && rcp && !RC_GEAR[rt]) {                               // bez podvozku: leží na břiše, startuje z ruky operátora
            spd = Math.max(0, spd - 5 * dt); roll *= 0.8; pitch *= 0.8; u = g;
            if (thr > 0.3 && spd < 0.5) msg(RC_NAME[rt] + " nemá podvozek – start z ruky operátora (tlačítko Z ruky)");
        } else if (onGround) {
            double brake = ly < -0.3 && lever <= 0.01 ? (rcp ? 3 : 6) * (-ly) : 0;  // plyn na nule a dál dolů = brzdy
            double a = thr * TH - DK * Math.pow(spd / VMAX, 2) * (jet && gearPos > 0.5 ? 2.5 : 1) - (thr < 0.05 ? 1.5 : 0.15) * Math.signum(spd) - brake * Math.signum(spd);
            spd = Math.max(0, spd + a * dt);
            yaw = (yaw + (lx + rx) * (spd < (rcp ? 6 : 20) ? (rcp ? 60 : 25) : (rcp ? 20 : 6)) * dt + 360) % 360;
            roll *= 0.9;
            double pr = -ry * 12;
            pitch = spd > VR ? clamp(pitch + pr * dt, 0, 15) : Math.max(0, pitch - 5 * dt);
            if (spd > VR && pitch > 5) onGround = false;
            if (spd > VR * 1.1 && pitch < 1 && Math.abs(ry) < 0.1) msg(invPitch ? "Vzlet: pravou páčku nahoru (nos nahoru)" : "Vzlet: přitáhni pravou páčku k sobě (dolů) – nos nahoru");
            u = g;
        } else {
            if (apOn) {                                                     // autopilot: packy meni cilovy kurz a vysku
                apHdg = (apHdg + rx * 25 * dt + 360) % 360;
                apAlt = Math.max(ground(e, n) + (jet ? 150 : rcp ? 15 : 60), apAlt - ry * (jet ? 40 : rcp ? 5 : 12) * dt);
                double he = ((apHdg - yaw + 540) % 360) - 180;
                double rollT = clamp(he * 1.2, jet ? -45 : -25, jet ? 45 : 25);
                roll += clamp(rollT - roll, (jet ? -40 : -15) * dt, (jet ? 40 : 15) * dt);
                double vsT = clamp((apAlt - u) * 0.12, jet ? -40 : -6, jet ? 40 : 6);
                if (spd < VS + 6) vsT = Math.min(vsT, -1);                  // ochrana proti preetazeni
                double pT = clamp(Math.asin(clamp(vsT / Math.max(20, spd), -0.5, 0.5)) / D2R + 1.5, -12, 15);
                pitch += clamp(pT - pitch, -4 * dt, 4 * dt);
            } else {
                // AKROBACIE: natočení v prostoru (bez omezení náklonu a sklonu) – výkrut, přemet, let na zádech
                double rollR = ROLLR * (jet ? 1.6 : rcp ? 1 : 1.4);
                aeroStep(dt, rx * rollR, -ry * PITCHR * (rcp ? 1 : 1.6), lx * (rcp ? RC_YAW[rt] : 20), VSx, TH, DK * (jet && gearPos > 0.5 ? 1.6 : 1), VMAX, jet ? 420 : rcp ? VMAX * 1.5 : 120);
                if (spd < VSx) msg("PŘETAŽENÍ – potlač, přidej plyn");
            }
            if (apOn) {
            if (spd < VS) { pitch -= (VS - spd) * 3 * dt; msg("PŘETAŽENÍ – potlač, přidej plyn"); }
            double a = thr * TH - DK * Math.pow(spd / VMAX, 2) - G * Math.sin(pitch * D2R);
            spd = clamp(spd + a * dt, 0, jet ? 420 : rcp ? 45 : 120);
            yaw = (yaw + (G * Math.tan(roll * D2R) / Math.max(10, spd) / D2R + lx * 10) * dt + 360) % 360;
            }
        }
        double cp = Math.cos(pitch * D2R);
        ve_ = spd * cp * Math.sin(yaw * D2R); vn_ = spd * cp * Math.cos(yaw * D2R);
        vu_ = onGround ? 0 : spd * Math.sin(pitch * D2R) - (spd < VSx ? (VSx - spd) * 0.6 : 0);
        double ne = e + ve_ * dt, nn = n + vn_ * dt, nu = u + vu_ * dt;
        if (hitsBuilding(ne, nn, nu + (onGround ? (rcp ? 0.1 : 0.5) : 0), nu + (jet ? 4 : rcp ? 0.3 : 2), onGround ? (rcp ? 0.4 : 1.5) : jet ? 6 : rcp ? 0.7 : 4)) { crash("Náraz do budovy"); return; }
        e = ne; n = nn; u = nu;
        g = ground(e, n);
        if (!onGround && u <= g) {
            if (jet && gearPos < 0.9) { u = g; crash("Přistání bez podvozku (moc rychle – zpomal pod 450 km/h, podvozek vyjede sám)"); return; }
            if (vu_ < (jet ? -7.5 : rcp ? -3 : -4) || Math.abs(roll) > (rcp ? 30 : jet ? 25 : 20) || pitch < -10) { u = g; crash(String.format(Locale.US, "Havárie při dosednutí (klesání %.1f m/s, náklon %.0f°)", -vu_, roll)); return; }
            u = g; onGround = true; msg(String.format(Locale.US, "Přistání – dosednutí %.1f m/s · brzdi levou páčkou dolů", -vu_));
        }
        if (onGround) u = g;
    }
    static final double[] RC_ROLL = { 0, 160, 420, 260 }, RC_PITCH = { 0, 80, 260, 140 }, RC_YAW = { 0, 45, 0, 70 };   // Toro: bez směrovky (jen elevony)
    public void setRcType(int t) { rcType = t; rcK = t == 0 ? 1 : 0.1; }
    boolean rcModel() { return rcType != 0 && (mode == PLANE && rcType <= 3 || mode == HELI && rcType >= 4); }
    public boolean isRcModel() { return rcModel(); }
    public boolean onGroundNow() { return onGround; }
    public double modelScale() { return rcModel() ? 0.1 : 1; }                 // RC modely jsou stavěné 10:1
    public String modeName() { return rcModel() ? RC_NAME[rcType] : mode == DRONE && fpv ? MODE_NAME[FPV] : MODE_NAME[mode]; }
    /** Dálkově řízený prostředek (operátor stojí za ním s mobilem): dron, robot, RC auto, RC letadlo, RC vrtulník. */
    public boolean remoteVeh() { return mode == DRONE || mode == ROBOT || mode == RC || rcModel(); }
    public float stickLX() { return lx; } public float stickLY() { return ly; } public float stickRX() { return rx; } public float stickRY() { return ry; }
    public double posLat() { return mode == FREE ? lat(cy) : camMode(mode) ? lat(spotN) : lat(n); }
    public double posLon() { return mode == FREE ? lon(cx) : camMode(mode) ? lon(spotE) : lon(e); }
    /** Kam uložit bod zájmu: ve volné kameře bod, kam se díváš (ne kde visí kamera), jinak poloha prostředku. */
    public double[] poiHere() {
        if (mode == FREE) { double[] q = lookPoint(); return new double[] { lat(q[1]), lon(q[0]) }; }
        if (fig && figCtl && !camMode(mode)) return new double[] { lat(figN), lon(figE) };     // řídíš operátora: bod u něj, ne u robota
        return new double[] { posLat(), posLon() };
    }
    public double posHdg() { return mode == FREE ? cyaw : yaw; }

    /** Přesun na zeměpisné místo (start z bodu zájmu, z mapy, z adresy) v aktuálním režimu; hdg NaN = zachovat směr. */
    public void moveTo(double la, double lo, double hdg) {
        double[] w = en(la, lo);
        if (mode == FREE) { cx = w[0]; cy = w[1]; cz = ground(cx, cy) + 40; if (!Double.isNaN(hdg)) cyaw = hdg; cpitch = -25; postInvalidate(); return; }
        if (camMode(mode)) { spotE = w[0]; spotN = w[1]; postInvalidate(); return; }
        e = w[0]; n = w[1]; if (!Double.isNaN(hdg)) yaw = hdg;
        place(false);
        if (!Double.isNaN(hdg)) { e = w[0]; n = w[1]; yaw = hdg; u = ground(e, n); roadPending = false; }    // přesně na bodu (ne na silnici / volné místo)
        runway = null;
        postInvalidate();
    }

    /** Mise: prostředek na bodu ve směru, na zemi, připraven ke startu (bez autopilota). */
    public void prepareAt(int m, int rcT, double la, double lo, double hdg) { prepareAt(m, rcT, la, lo, hdg, Double.NaN); }
    void prepareAtAlt(int m, double la, double lo, double hdg, double alt) { prepareAt(m, rcType, la, lo, hdg, alt); }
    public void prepareAt(int m, int rcT, double la, double lo, double hdg, double alt) {
        setRcType(rcT);
        if (mode != m) setMode(m);
        double[] w = en(la, lo);
        e = w[0]; n = w[1]; yaw = Double.isNaN(hdg) ? yaw : hdg;
        place(false);
        e = w[0]; n = w[1]; yaw = Double.isNaN(hdg) ? yaw : hdg; u = Double.isNaN(alt) ? surfaceAt(e, n, ground(e, n) + 0.3) : surfaceAt(e, n, alt + 0.3); onGround = true; roadPending = false; aimPending = false;
        vr = null;
        spd = 0; thr = 0; lever = 0; apOn = atOn = false; ve_ = vn_ = vu_ = 0;
        if (remoteVeh()) figPlace(); else { fig = false; figCtl = false; }      // operátor s mobilem stojí za prostředkem
        postInvalidate();
    }

    // ---- startovací dráha letadla
    /** {e0, n0, směr°, délka, polovina šířky, 1 = volná / 0 = nejlepší možná, volná délka}; null = bez dráhy. */
    public volatile double[] runway;
    /** Potřebná délka rozjezdu [m]: z rychlosti odlepení a tahu modelu, ×1,5 + rezerva na zastavení / vzlet. */
    public double runwayLen() { return rcModel() ? 1.5 * RC_VR[rcType] * RC_VR[rcType] / (2 * RC_TH[rcType] * 0.7) + 12 : 1.5 * 30 * 30 / (2 * 3.6) + 120; }
    public boolean rcHasGear() { return rcModel() && RC_GEAR[rcType]; }
    public double runwayHalfW() { return rcModel() ? 1.5 : 8; }

    /** Najde v terénu u bodu nejlepší dráhu: bez budov a s malým sklonem, s volným stoupáním za koncem; přednost má směr pref. */
    public double[] planRunway(double pe, double pn, double pref) {
        double L = runwayLen(), hw = runwayHalfW(), climb = rcModel() ? 0.15 : 0.08;
        double bestFree = -1; double[] best = null;
        for (int k = 0; k < 36; k++) {
            int step = (k + 1) / 2 * (k % 2 == 0 ? 1 : -1);                         // pref, pref+10, pref-10, pref+20…
            double h = ((Double.isNaN(pref) ? 0 : pref) + step * 10 + 720) % 360, s = Math.sin(h * D2R), c = Math.cos(h * D2R);
            double g0 = ground(pe, pn), free = 0; boolean ok = true;
            double ds = Math.max(1, L / 50);
            for (double t = 0; t <= L * 2.5; t += ds) {
                double x = pe + s * t, y = pn + c * t, g = ground(x, y);
                boolean onRwy = t <= L;
                if (onRwy) {
                    if (Math.abs(g - g0) > 0.05 * t + 0.4) { ok = false; break; }   // sklon do 5 %
                    if (hitsBuilding(x, y, g + 0.1, g + (rcModel() ? 1.2 : 3), hw)) { ok = false; break; }
                    free = t;
                } else {
                    double need = (t - L) * climb + (rcModel() ? 1 : 10);               // stoupání za koncem dráhy
                    if (hitsBuilding(x, y, g, g + need, hw)) { ok = false; break; }
                }
            }
            if (ok) return new double[] { pe, pn, h, L, hw, 1, L };
            if (free > bestFree) { bestFree = free; best = new double[] { pe, pn, h, L, hw, 0, free }; }
        }
        return best;
    }

    /** Letadlo na začátek dráhy ve směru dráhy, na zemi (vzlet plynem + přitažením po dosažení rychlosti). */
    public void runwayStart(double[] rw) {
        runway = rw; groundStart = true;
        e = rw[0]; n = rw[1]; yaw = rw[2]; u = ground(e, n); onGround = true; spd = 0; pitch = roll = 0; thr = 0; lever = 0;
        apOn = atOn = false; ve_ = vn_ = vu_ = 0;
        msg(String.format(Locale.US, "Dráha %.0f m, směr %.0f° – plný plyn, při rychlosti přitáhni", rw[3], rw[2]));
    }

    /** Start z ruky (RC letadlo): vyhozeno ve výšce 1,8 m rychlostí těsně nad odlepením. */
    public void handLaunch(double hdg) {
        runway = null;
        yaw = Double.isNaN(hdg) ? yaw : hdg; double g = ground(e, n);
        if (fig && rcModel()) { e = figE + Math.sin(yaw * D2R) * 0.6; n = figN + Math.cos(yaw * D2R) * 0.6; g = figU; }   // z ruky operátora
        u = g + 1.8; onGround = false; spd = rcModel() ? RC_VR[rcType] * 1.3 : 32; pitch = 6; roll = 0; thr = lever = rcModel() ? 0.75f : 0.9f;
        apOn = atOn = false;
        msg("Start z ruky – drž mírně nahoru, plný plyn");
    }

    void drawRunway(Canvas c) {
        double[] rw = runway; if (rw == null) return;
        double s = Math.sin(rw[2] * D2R), co = Math.cos(rw[2] * D2R), re = Math.cos(rw[2] * D2R), rn = -Math.sin(rw[2] * D2R);
        double e0 = rw[0], n0 = rw[1], L = rw[3], hw = rw[4];
        int col = rw[5] > 0 ? 0xFFEEEEEE : 0xFFFFB300;
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(col);
        double[][] k = { { e0 - re * hw, n0 - rn * hw }, { e0 + re * hw, n0 + rn * hw }, { e0 + re * hw + s * L, n0 + rn * hw + co * L }, { e0 - re * hw + s * L, n0 - rn * hw + co * L } };
        for (int i = 0; i < 4; i++) drapeSeg(c, k[i][0], k[i][1], k[(i + 1) % 4][0], k[(i + 1) % 4][1], 0.05);
        plPaint.setPathEffect(dash); drapeSeg(c, e0, n0, e0 + s * L, n0 + co * L, 0.05); plPaint.setPathEffect(null);     // osa dráhy
        for (int i = 1; i <= 3; i++) { double t = L * i / 4; drapeSeg(c, e0 - re * hw * 0.5 + s * t, n0 - rn * hw * 0.5 + co * t, e0 + re * hw * 0.5 + s * t, n0 + rn * hw * 0.5 + co * t, 0.05); }
        // předpokládaná dráha vzletu a stoupání za koncem
        double climb = rcModel() ? 0.15 : 0.08, g1 = ground(e0 + s * L, n0 + co * L);
        plPaint.setColor(0xFF4FC3F7); plPaint.setStrokeWidth(2 * d);
        line3(c, e0 + s * L * 0.6, n0 + co * L * 0.6, ground(e0 + s * L * 0.6, n0 + co * L * 0.6) + 0.1, e0 + s * L * 2.5, n0 + co * L * 2.5, g1 + L * 1.5 * climb + (rcModel() ? 1 : 10));
        float[] o = new float[3];
        if (proj(e0 + s * L * 0.5, n0 + co * L * 0.5, ground(e0 + s * L * 0.5, n0 + co * L * 0.5) + (rcModel() ? 1 : 5), o)) {
            plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(col); plPaint.setTextSize(13 * d);
            c.drawText(String.format(Locale.US, "Dráha %.0f m · %03.0f°%s", L, rw[2], rw[5] > 0 ? "" : String.format(Locale.US, " · volných jen %.0f m!", rw[6])), o[0] + 6 * d, o[1], plPaint);
        }
    }

    // ---- výběr bodu na mapě (pohled shora, klepnutí na terén)
    public interface PickUi { void picked(double lat, double lon); }
    public PickUi pickUi;
    public java.util.List<Props.Prop> props() { return propList(); }
    int pickPrevMode = -1;
    public void pickStart(PickUi cb) {
        pickUi = cb; pickPrevMode = mode;
        double pe = posLonE(), pn2 = posLatN();
        if (mode != FREE) setMode(FREE);
        cx = pe; cy = pn2; cz = ground(cx, cy) + 350; cpitch = -89; cyaw = 0;
        msg("Klepni na místo v mapě (posun levou páčkou, ▲▼ výška)");
        postInvalidate();
    }
    public double posLonE() { return mode == FREE ? cx : camMode(mode) ? spotE : e; }
    public double posLatN() { return mode == FREE ? cy : camMode(mode) ? spotN : n; }
    /** Paprsek z kamery na terén. */
    void pickAt(float sx, float sy) {
        double X = sx - W / 2.0, Y = H / 2.0 - sy, xr = X * cR + Y * sR, yr = -X * sR + Y * cR;
        double de = xr * cY + yr * (-sY * sP) + F * (sY * cP), dn = xr * (-sY) + yr * (-cY * sP) + F * (cY * cP), du = yr * cP + F * sP;
        double l = Math.sqrt(de * de + dn * dn + du * du); de /= l; dn /= l; du /= l;
        double t = 0;
        for (int i = 0; i < 4000 && t < 20000; i++) { double x = cx + de * t, y = cy + dn * t, z = cz + du * t; if (z <= ground(x, y)) break; t += Math.max(0.5, t * 0.004); }
        double pe = cx + de * t, pn2 = cy + dn * t;
        PickUi cb = pickUi; pickUi = null;
        if (pickPrevMode >= 0 && pickPrevMode != FREE) setMode(pickPrevMode);
        pickPrevMode = -1;
        if (cb != null) cb.picked(lat(pn2), lon(pe));
    }

    // ---- reálný prostředek: poloha a kurz z robota / dronu (synchronizace v reálném čase)
    public volatile boolean followReal;
    volatile double realLat = Double.NaN, realLon, realHdg = Double.NaN, realAlt = Double.NaN; volatile long realAt;
    public void feedReal(double la, double lo, double hdg, double altAgl) { realLat = la; realLon = lo; realHdg = hdg; realAlt = altAgl; realAt = SystemClock.uptimeMillis(); }
    boolean followStep(double dt) {
        if (!followReal || Double.isNaN(realLat) || SystemClock.uptimeMillis() - realAt > 5000) return false;
        double[] w = en(realLat, realLon); double a = 1 - Math.exp(-dt / 0.3);
        e += (w[0] - e) * a; n += (w[1] - n) * a;
        if (!Double.isNaN(realHdg)) yaw = (yaw + (((realHdg - yaw + 540) % 360) - 180) * a + 360) % 360;
        double g = ground(e, n); u = Double.isNaN(realAlt) ? g : g + Math.max(0, realAlt); onGround = Double.isNaN(realAlt) || realAlt < 0.2;
        spd = 0; ve_ = vn_ = vu_ = 0;
        return true;
    }
}
