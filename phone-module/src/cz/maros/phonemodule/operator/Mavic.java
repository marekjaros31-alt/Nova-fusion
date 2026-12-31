package cz.maros.phonemodule.operator;

import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Letovy model DJI Mavic Pro (2016) pro planovac: odezva na povel, naklon, odpor vzduchu, vitr s narazy, nepresnost GPS a spotreba.
 * Vychazi z udaju vyrobce (734 g, 65 km/h ve Sportu, +5 / -3 m/s, 43,6 Wh, viseni 24 min, 27 min pri 25 km/h); casove konstanty regulace jsou odhad.
 * Cista Java (test MavicTest). Souradnice E, N, U [m], naklon jako vodorovne zrychleni.
 */
public final class Mavic {
    public static final double G = 9.81, MASS = 0.734, WH = 43.6, V_MISSION = 15, V_WIND = 10.7, RESERVE = 0.15;
    /** Nejvetsi naklon v misi (rezim P) a ve Sportu [st]. */
    static final double TILT_P = 30, TILT_S = 35;
    /** Odpor jako zrychleni [m/s2]: pri 18 m/s drzi rovnovahu s naklonem 35 st. */
    static double drag(double v) { return 0.08 * v + 0.01676 * v * v; }
    /** Nejvyssi rychlost vuci vzduchu pri naklonu [st]. */
    static double vAir(double tilt) { double a = G * Math.tan(Math.toRadians(tilt)); return (-0.08 + Math.sqrt(0.0064 + 4 * 0.01676 * a)) / (2 * 0.01676); }

    // ------------------------------------------------------------ spotreba
    private static final double VH4 = Math.pow(4.6, 4);                              // indukovana rychlost ve viseni 4,6 m/s (vrtule 8,3")
    /** Prikon [W]: elektronika a profil + indukovany (za letu klesa) + odpor + stoupani. va = rychlost vuci vzduchu. */
    public static double power(double va, double vz) {
        double d = drag(va), load = Math.pow(1 + d * d / (G * G), 0.75), vi = Math.sqrt((-va * va + Math.sqrt(va * va * va * va + 4 * VH4)) / 2) / 4.6;
        return 43 + 66 * vi * load + MASS * d * va / 0.55 + (vz > 0 ? MASS * G * vz / 0.55 : MASS * G * vz * 0.5);
    }
    /** Odhad celeho letu. */
    public static final class Est { public double time, wh, used, back; /** nejmensi rychlost vuci zemi, kterou vitr dovoli */ public double vMin = 1e9; public boolean stuck; }
    /** Rychlost vuci zemi ve smeru (de, dn), kterou dron pri vetru jeste udrzi; ne vic nez v. */
    static double ground(double v, double de, double dn, double wE, double wN) {
        double al = wE * de + wN * dn, cr2 = wE * wE + wN * wN - al * al, a = vAir(TILT_P); return cr2 >= a * a ? 0 : Math.max(0, Math.min(v, al + Math.sqrt(a * a - cr2)));
    }
    /** Vitr planu jako vektor pohybu vzduchu (windDir = odkud fouka). */
    static double[] wind(FlightPlan f) { double a = Math.toRadians(f.windDir); return new double[] { -f.wind * Math.sin(a), -f.wind * Math.cos(a) }; }
    private static void leg(Est e, double de, double dn, double dz, double v, double[] w) {
        double h = Math.hypot(de, dn), l = Math.sqrt(h * h + dz * dz); if (l < 1e-9) return; double k = 1;
        if (h > 1e-9) { double vg = v * h / l, r = ground(vg, de / h, dn / h, w[0], w[1]); if (r < 0.5) { e.stuck = true; r = 0.5; } e.vMin = Math.min(e.vMin, r); k = r / vg; }
        double s = v * k, t = l / Math.max(0.1, s), vE = de / l * s, vN = dn / l * s; e.time += t; e.wh += t * power(Math.hypot(vE - w[0], vN - w[1]), dz / l * s) / 3600;
    }
    private static void hover(Est e, double t, double[] w) { e.time += t; e.wh += t * power(Math.hypot(w[0], w[1]), 0) / 3600; }
    /** Vzlet, let na zacatek, trasa (vsechna kola), cekani a navrat domu. */
    public static Est estimate(Traj t) {
        Est e = new Est(); if (t.n < 2) return e; FlightPlan f = t.f; double[] w = wind(f); double h0 = t.U == null ? 0 : t.homeG; double[] z = t.U == null ? t.A : t.U; int l = t.n - 1;
        hover(e, 10, w); leg(e, 0, 0, Math.max(0, z[0] - h0), 2.5, w); leg(e, t.E[0], t.N[0], 0, 5, w);
        for (int k = 0; k < f.loops; k++) {
            for (int i = 1; i < t.n; i++) leg(e, t.E[i] - t.E[i - 1], t.N[i] - t.N[i - 1], z[i] - z[i - 1], Math.max(0.3, (t.V[i] + t.V[i - 1]) / 2), w);
            for (FlightPlan.P p : f.pts) { int q = f.stop(p); if (q > 0) hover(e, q + 1.5, w); }
            if (k + 1 < f.loops) leg(e, t.E[0] - t.E[l], t.N[0] - t.N[l], z[0] - z[l], 5, w);
        }
        double b = e.wh; Est x = new Est(); leg(x, -t.E[l], -t.N[l], 0, 10, w); double top = Math.max(z[l], h0 + 30); if (Math.hypot(t.E[l], t.N[l]) > 20) leg(x, 0, 0, top - z[l], 3, w); else top = z[l]; leg(x, 0, 0, -(top - h0), 2, w);
        e.back = x.wh / WH; if (f.end != FlightPlan.E_LAND) { e.time += x.time; e.wh = b + x.wh; } else e.back = 0;
        if (x.stuck && f.end != FlightPlan.E_LAND) e.stuck = true; e.used = e.wh / WH; return e;
    }
    /** Pripominky ke kontrole planu. */
    static void check(Traj t, List<Traj.Issue> o) {
        FlightPlan f = t.f; Est e = estimate(t); double lim = 1 - RESERVE;
        if (e.stuck) o.add(new Traj.Issue(true, String.format(Locale.US, "Proti větru %.0f m/s se Mavic nedostane dál. Leť jindy, nebo jiným směrem", f.wind), 0));
        else if (e.used > lim) o.add(new Traj.Issue(true, String.format(Locale.US, "Let by spotřeboval asi %.0f %% baterie, bezpečně je do %.0f %%. Zkrať trasu nebo ji rozděl", e.used * 100, lim * 100), 0));
        else if (e.used > 0.65) o.add(new Traj.Issue(false, String.format(Locale.US, "Let spotřebuje asi %.0f %% baterie, se starší nebo studenou to nemusí vyjít", e.used * 100), 0));
        if (f.wind > V_WIND) o.add(new Traj.Issue(true, String.format(Locale.US, "Vítr %.0f m/s je víc, než Mavic zvládá (%.1f m/s)", f.wind, V_WIND), 0));
        else if (!e.stuck && e.vMin < 0.8 * Math.min(f.speed, t.vMax) && f.wind > 4) o.add(new Traj.Issue(false, "Proti větru poletí pomaleji, než je v plánu", 0));
        Litchi.check(t, o);
    }

    // ------------------------------------------------------------ dynamika
    public final double[] v = new double[3];                                           // rychlost vuci zemi
    /** Skutecny naklon jako zrychleni E, N [m/s2]; vitr; zbyva baterie 0..1; prikon [W]. */
    public double aE, aN, wE, wN, bat = 1, watt; public double yaw, yawRate; public boolean fly;
    private double rE, rN, rU, iE, iN, gE, gN, oE, oN, oU; private final Random rnd = new Random(7);
    /** Prumerny vitr [m/s]. */
    public double mE, mN; public boolean noise = true;
    /** Chyba polohy, kterou ma dron z GPS (nad 13 m; niz pomaha kamera dole). */
    public double errE() { return oE; } public double errN() { return oN; } public double errU() { return oU; }
    public void reset(double y) { v[0] = v[1] = v[2] = aE = aN = rE = rN = rU = iE = iN = gE = gN = oE = oN = oU = yawRate = 0; yaw = y; bat = 1; fly = false; }
    public double tilt() { return Math.toDegrees(Math.atan(Math.hypot(aE, aN) / G)); }
    static double cl(double x, double a, double b) { return Math.max(a, Math.min(b, x)); }
    /**
     * Krok: vE, vN, vU = pozadovana rychlost, y = pozadovany kurz [st] (NaN = drzet), sport = plny naklon, h = vyska nad zemi [m].
     * Povel se nejdriv vyhladi (rozjezd 4, brzdeni 5 m/s2), pak ho sleduje regulator rychlosti pres naklon se zpozdenim.
     */
    public void step(double vE, double vN, double vU, double y, boolean sport, double h, double dt) {
        double lim = sport ? 18 : 16, m = Math.hypot(vE, vN); if (m > lim) { vE *= lim / m; vN *= lim / m; }
        double dx = vE - rE, dy = vN - rN, q = Math.hypot(dx, dy), am = (Math.hypot(vE, vN) < Math.hypot(rE, rN) ? 5 : 4) * dt; if (q > am) { dx *= am / q; dy *= am / q; } rE += dx; rN += dy;
        rU += cl(cl(vU, -3, sport ? 5 : 4) - rU, -3 * dt, 3 * dt);
        // vitr: prumer + narazy (Gauss-Markov, asi 20 % prumeru, 3 s); u zeme slabsi
        double sh = cl(0.45 + h / 25, 0.45, 1), sg = 0.2 * Math.hypot(mE, mN), k = Math.exp(-dt / 3), s = sg * Math.sqrt(1 - k * k); if (noise && sg > 0) { gE = gE * k + s * rnd.nextGaussian(); gN = gN * k + s * rnd.nextGaussian(); } wE = (mE + gE) * sh; wN = (mN + gN) * sh;
        if (noise) { double sp = h > 13 ? 0.5 : 0.12, kp = Math.exp(-dt / 25), n = Math.sqrt(1 - kp * kp); oE = oE * kp + sp * n * rnd.nextGaussian(); oN = oN * kp + sp * n * rnd.nextGaussian(); oU = oU * kp + 0.4 * sp * n * rnd.nextGaussian(); }
        // regulator rychlosti: P + I (I se nauci vitr), odpor pri pozadovane rychlosti dopredu
        double rv = Math.hypot(rE, rN), ff = rv < 1e-6 ? 0 : drag(rv) / rv, mx = G * Math.tan(Math.toRadians(sport ? TILT_S : TILT_P)), cE = 2.2 * (rE - v[0]) + ff * rE + iE, cN = 2.2 * (rN - v[1]) + ff * rN + iN, c = Math.hypot(cE, cN);
        cE += dx / dt; cN += dy / dt; c = Math.hypot(cE, cN); if (c > mx) { cE *= mx / c; cN *= mx / c; } else { iE = cl(iE + 1.2 * (rE - v[0]) * dt, -6, 6); iN = cl(iN + 1.2 * (rN - v[1]) * dt, -6, 6); }
        double a = 1 - Math.exp(-dt / 0.16); aE += (cE - aE) * a; aN += (cN - aN) * a;                                      // naklon ma zpozdeni
        double rx = v[0] - wE, ry = v[1] - wN, ra = Math.hypot(rx, ry), kd = ra < 1e-6 ? 0 : drag(ra) / ra;
        v[0] += (aE - kd * rx) * dt; v[1] += (aN - kd * ry) * dt; v[2] += (rU - v[2]) * (1 - Math.exp(-dt / 0.3));
        if (!Double.isNaN(y)) { double e = ((y - yaw + 540) % 360) - 180; yawRate += cl(cl(e * 2.5, -100, 100) - yawRate, -300 * dt, 300 * dt); } else yawRate += cl(-yawRate, -300 * dt, 300 * dt); yaw = (yaw + yawRate * dt + 360) % 360;
        watt = power(ra, v[2]); bat = Math.max(0, bat - watt * dt / 3600 / WH);
    }
    /** Na zemi: motory na volnobeh, povely se nehromadi. */
    public void ground() { v[0] = v[1] = 0; v[2] = Math.max(0, v[2]); aE = aN = rE = rN = iE = iN = 0; watt = 20; }
    public String text() { return String.format(Locale.US, " · baterie %.0f %%%s", bat * 100, Math.hypot(mE, mN) > 0.5 ? String.format(Locale.US, " · vítr %.0f m/s", Math.hypot(wE, wN)) : ""); }
}
