package cz.maros.phonemodule.operator;

import java.util.Locale;

/**
 * Zavodni 3D let: dron rizeny smerem a velikosti tahu (ne naklonem do 30 st.), proto umi premet, Split-S i let vzhuru nohama.
 * Rychlost po krivce urcuje celkovy tah: dostredive zrychleni + gravitace se musi vejit do f.aLat [m/s2]. Rizeni = poloha, rychlost a dopredna vazba
 * na zakriveni; skutecny postoj se otaci omezenou rychlosti jako u zavodni kvadrokoptery. Cista Java (DemoTest), v simulaci pohani rezim FPV.
 */
public final class RaceFly {
    static final double G = 9.81, RATE = 14, YAW = 7, LAG = 0.035;           // otaceni tahu a kurzu [rad/s], zpozdeni motoru [s]
    public final Traj t; public final double[] p = new double[3], v = new double[3], F = { 0, 1, 0 }, U = { 0, 0, 1 };
    public double s, err, errMax, vMax, tilt, tiltMax, time, lapTime, bestLap; public int st, lap = 1, gatesOk, gatesMiss; public String last = "";
    private final double[][] X, D, K, V; private final int n, laps; private final double ds, Tm; private double th = G, lapT; private int nextPt = 0, wait;
    public RaceFly(Traj t) {
        this.t = t; n = t.n; ds = t.ds; laps = Math.max(1, t.f.loops); Tm = t.f.aLat;
        X = new double[][] { t.E, t.N, t.U != null ? t.U : t.A }; D = new double[3][]; K = new double[3][]; geo(X, ds, D, K, laps > 1 && closed());
        V = profile(D, K, ds, Math.min(3, closed() ? laps : 1), t.f, caps(t));
        p[0] = X[0][0]; p[1] = X[1][0]; p[2] = t.G != null ? t.G[0] : 0; double h = Math.max(1e-6, Math.hypot(D[0][0], D[1][0])); F[0] = D[0][0] / h; F[1] = D[1][0] / h;
    }
    private static double[] caps(Traj t) { double[] c = new double[t.n]; for (int i = 0; i < t.n; i++) { FlightPlan.P p = t.f.pts.get(Math.min(t.f.pts.size() - 1, t.seg[i] + 1)); c[i] = p.speed > 0 ? p.speed : 99; } return c; }
    private boolean closed() { return Math.hypot(t.E[n - 1] - t.E[0], t.N[n - 1] - t.N[0]) < 0.5 && Math.abs(t.A[n - 1] - t.A[0]) < 0.5; }
    /** Tecna a vektor zakriveni [1/m], vyhlazene na ~0,75 m. */
    static void geo(double[][] X, double ds, double[][] D, double[][] K, boolean loop) {
        int n = X[0].length, w = Math.max(1, (int) Math.round(0.4 / ds)); for (int c = 0; c < 3; c++) { D[c] = new double[n]; K[c] = new double[n]; }
        for (int i = 0; i < n; i++) { int a = ix(i - w, n, loop), b = ix(i + w, n, loop); double l = 0; for (int c = 0; c < 3; c++) { D[c][i] = X[c][b] - X[c][a]; l += D[c][i] * D[c][i]; } l = Math.sqrt(Math.max(1e-12, l)); for (int c = 0; c < 3; c++) D[c][i] /= l; }
        for (int i = 0; i < n; i++) { int a = ix(i - w, n, loop), b = ix(i + w, n, loop); double l = loop ? 2 * w * ds : Math.max(ds, (b - a) * ds); for (int c = 0; c < 3; c++) K[c][i] = (D[c][b] - D[c][a]) / l; }
    }
    private static int ix(int i, int n, boolean loop) { return loop ? ((i % (n - 1)) + n - 1) % (n - 1) : Math.max(0, Math.min(n - 1, i)); }
    /** Rychlosti pro prvni, prostredni a posledni kolo (nebo jen jedno). */
    static double[][] profile(double[][] D, double[][] K, double ds, int laps, FlightPlan f, double[] cap) {
        int n = D[0].length, m = n * laps; double Tm = f.aLat, al = f.aLong; double[] q = new double[m];
        for (int i = 0; i < m; i++) { int j = i % n; double k2 = K[0][j] * K[0][j] + K[1][j] * K[1][j] + K[2][j] * K[2][j], v = Math.min(f.speed, f.vCap()); if (cap != null) v = Math.min(v, cap[j]); if (k2 > 1e-6) { double kz = K[2][j]; v = Math.min(v, Math.sqrt(Math.max(0.25, (-kz * G + Math.sqrt(kz * kz * G * G + k2 * Math.max(1, Tm * Tm - G * G))) / k2))); } q[i] = v; }
        q[0] = Math.min(q[0], 0.8); q[m - 1] = Math.min(q[m - 1], 0.5);
        for (int i = 1; i < m; i++) q[i] = Math.min(q[i], Math.sqrt(q[i - 1] * q[i - 1] + 2 * ds * acc(D, K, (i - 1) % n, q[i - 1], Tm, al, 1)));
        for (int i = m - 2; i >= 0; i--) q[i] = Math.min(q[i], Math.sqrt(q[i + 1] * q[i + 1] + 2 * ds * acc(D, K, (i + 1) % n, q[i + 1], Tm, al, -1)));
        double[][] o = new double[laps][n]; for (int i = 0; i < m; i++) o[i / n][i % n] = q[i]; return o;
    }
    /** Podelne zrychleni, na ktere zbyva tah (dir 1 rozjezd, -1 brzdeni). */
    private static double acc(double[][] D, double[][] K, int j, double v, double Tm, double al, int dir) {
        double tz = D[2][j], a = v * v * K[0][j] - G * tz * D[0][j], b = v * v * K[1][j] - G * tz * D[1][j], c = v * v * K[2][j] + G * (1 - tz * tz), r = Math.sqrt(Math.max(0, Tm * Tm - a * a - b * b - c * c)); return Math.max(0.5, Math.min(al, r - dir * G * tz));
    }
    private double at(double[] a, double x) { double i = Math.max(0, Math.min(n - 1.001, x / ds)); int k = (int) i; return a[k] + (a[k + 1] - a[k]) * (i - k); }
    /** Krok do 5 ms. Kdyz st == 0, stoupa na zacatek; 1 = zavod; 2 = cil, visi. */
    public void step(double dt) {
        if (st == 0 && ++wait * dt > 4 || st == 0 && Math.abs(p[2] - X[2][0]) < 0.3 && Math.abs(v[2]) < 1) { st = 1; s = 0; }
        double[] a = new double[3], r = new double[3], vr = new double[3]; double vs = 0;
        if (st == 1) {
            int i0 = (int) (s / ds), bi = i0, hi = Math.min(n - 1, i0 + (int) Math.ceil(1.6 / ds)); double bd = 1e18; for (int i = i0; i <= hi; i++) { double q = sq(X[0][i] - p[0]) + sq(X[1][i] - p[1]) + sq(X[2][i] - p[2]); if (q < bd) { bd = q; bi = i; } }
            double al = 0; for (int c = 0; c < 3; c++) al += (p[c] - X[c][bi]) * D[c][bi]; s = Math.max(s, Math.min(t.len, bi * ds + Math.max(-ds, Math.min(ds, al))));
            time += dt; lapT += dt; double e2 = 0; for (int c = 0; c < 3; c++) e2 += sq(p[c] - at(X[c], s)); err = Math.sqrt(e2); if (s > 1) errMax = Math.max(errMax, err);
            while (nextPt < t.f.pts.size() && s >= t.ptS[nextPt]) { FlightPlan.P g = t.f.pts.get(nextPt); if (g.gate) { if (err < g.gateW / 2 - 0.12) gatesOk++; else gatesMiss++; } nextPt++; }
            if (s > t.len - 0.6) { lapTime = lapT; lapT = 0; if (bestLap == 0 || lapTime < bestLap) bestLap = lapTime; last = String.format(Locale.US, "kolo %d: %.2f s", lap, lapTime); if (lap < laps && closed()) { lap++; s = 0; nextPt = 0; } else st = 2; }
            double q = Math.min(t.len, s + Math.sqrt(sq(v[0]) + sq(v[1]) + sq(v[2])) * LAG); double[] Vl = V[V.length == 1 ? 0 : lap >= laps ? V.length - 1 : lap == 1 ? 0 : 1]; vs = Math.max(0.6, at(Vl, Math.min(t.len, q + 0.15)));
            double dv = (at(Vl, Math.min(t.len, q + 0.6)) - at(Vl, q)) / 0.6 * vs;
            for (int c = 0; c < 3; c++) { r[c] = at(X[c], s); double d = at(D[c], q); vr[c] = d * vs; a[c] = vs * vs * at(K[c], q) + d * Math.max(-t.f.aLong, Math.min(t.f.aLong, dv)); }
        } else { int i = st == 0 ? 0 : n - 1; for (int c = 0; c < 3; c++) r[c] = X[c][i]; }
        double sp = Math.sqrt(sq(v[0]) + sq(v[1]) + sq(v[2])), dk = 0.045 * sp + 0.08, l = 0; double[] w = new double[3];
        double kp = st == 1 ? 22 : 5, kv = st == 1 ? 8 : 4; for (int c = 0; c < 3; c++) { double e = Math.max(-1.2, Math.min(1.2, r[c] - p[c])); w[c] = a[c] + kp * e + kv * (vr[c] - v[c]) + dk * v[c]; } w[2] += G;
        for (int c = 0; c < 3; c++) l += w[c] * w[c]; l = Math.sqrt(l); double hard = Math.max(Tm * 1.25, 2 * G); if (l > hard) { for (int c = 0; c < 3; c++) w[c] *= hard / l; l = hard; }
        if (l > 1) turn(U, w[0] / l, w[1] / l, w[2] / l, RATE * dt);
        double T = Math.max(0.5, w[0] * U[0] + w[1] * U[1] + w[2] * U[2]); th += (Math.min(hard, T) - th) * Math.min(1, dt / LAG);
        // nos po smeru letu (promitnuty do roviny vrtuli)
        double[] h = sp > 1.5 ? new double[] { v[0], v[1], v[2] } : new double[] { D[0][Math.min(n - 1, (int) (s / ds))], D[1][Math.min(n - 1, (int) (s / ds))], 0 }; double d = dot(h, U); for (int c = 0; c < 3; c++) h[c] -= d * U[c]; double hl = Math.sqrt(dot(h, h)); d = dot(F, U); for (int c = 0; c < 3; c++) F[c] -= d * U[c]; norm(F); if (hl > 0.3) turn(F, h[0] / hl, h[1] / hl, h[2] / hl, YAW * dt); d = dot(F, U); for (int c = 0; c < 3; c++) F[c] -= d * U[c]; norm(F);
        for (int c = 0; c < 3; c++) { v[c] += (U[c] * th - (c == 2 ? G : 0) - v[c] * dk) * dt; p[c] += v[c] * dt; } double gr = t.G != null ? t.G[Math.min(n - 1, (int) (s / ds))] : 0; if (st == 0 && p[2] < gr) { p[2] = gr; v[2] = Math.max(0, v[2]); }
        tilt = Math.toDegrees(Math.acos(Math.max(-1, Math.min(1, U[2])))); if (st == 1) { tiltMax = Math.max(tiltMax, tilt); vMax = Math.max(vMax, sp); }
    }
    private static double sq(double x) { return x * x; }
    private static double dot(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
    private static void norm(double[] a) { double l = Math.sqrt(Math.max(1e-12, dot(a, a))); for (int c = 0; c < 3; c++) a[c] /= l; }
    /** Otoci jednotkovy vektor a k cili nejvys o uhel m. */
    private static void turn(double[] a, double x, double y, double z, double m) {
        double c = Math.max(-1, Math.min(1, a[0] * x + a[1] * y + a[2] * z)), g = Math.acos(c); if (g < 1e-6) return; if (g > Math.PI - 0.01) { x += 0.05; y -= 0.03; double l = Math.sqrt(x * x + y * y + z * z); x /= l; y /= l; z /= l; c = a[0] * x + a[1] * y + a[2] * z; g = Math.acos(Math.max(-1, Math.min(1, c))); }
        double k = Math.min(1, m / g), sg = Math.sin(g), p = Math.sin((1 - k) * g) / sg, q = Math.sin(k * g) / sg; a[0] = p * a[0] + q * x; a[1] = p * a[1] + q * y; a[2] = p * a[2] + q * z; norm(a);
    }
    /** Plyn 0..1 stejného dronu v ručním řízení (pro zvuk motorů). */
    public double throttle() { return Math.min(1, Math.pow(Math.max(0, th) / (5 * G), 1 / 1.3)); }
    public String text() {
        double sp = Math.sqrt(dot(v, v)); return st == 0 ? "Závod: start" : String.format(Locale.US, "%s · kolo %d/%d · %.0f km/h · náklon %.0f° · brány %d/%d%s", st == 2 ? "V cíli" : "Závod", lap, laps, (st == 2 ? vMax : sp) * 3.6, st == 2 ? tiltMax : tilt, gatesOk, gatesOk + gatesMiss, bestLap > 0 ? String.format(Locale.US, " · nejlepší %.2f s", bestLap) : "");
    }
}
