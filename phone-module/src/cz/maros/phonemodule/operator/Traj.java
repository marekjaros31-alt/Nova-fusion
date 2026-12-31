package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Trajektorie z planu: vzorky krivky po stejne delce, rychlostni profil podle moznosti stroje, kontrola terenu a budov.
 * Cista Java; navadeni je {@link Guide}. Stejny vypocet ma pozdeji bezet v Sensor Hubu Drone a ve Fly Unit.
 */
public final class Traj {
    /** Prostredi: teren a horni hrana prekazky [m n. m.], NaN = nevim / nic. */
    public interface Env { double ground(double lat, double lon); double top(double lat, double lon); }
    /** Prostredi, ktere zna i vysku prekazky (cvicne mapy): vrsek prekazky v miste letu, bez tramu nad nim. */
    public interface Env3 extends Env { double topAt(double lat, double lon, double u); }

    public static final int MAX = 6000;
    public final FlightPlan f;
    public int n;
    public double[] E, N, A, S, V, T, Y;                 // vychod, sever, vyska podle altRef, draha, rychlost, cas, kurz [st]
    public int[] seg;                                     // cislo bodu na zacatku useku
    public double[] ptS;                                  // draha v bode planu
    public double[] G, U, O;                              // teren, let, prekazka [m n. m.] (po resolve; bez dat teren 0)
    public double homeG; public boolean noTerrain, noBld;
    /** Letadlo: misto, ktere je na nejmensi rychlost moc ostre nebo strme (-1 = zadne). */
    public int tight = -1; private double tightV;
    public double len, time, vMax, aMin, aMax, ds;

    public Traj(FlightPlan plan) { f = plan; build(); }

    // ------------------------------------------------------------ krivka
    private double[][] X;                                 // ridici body {E, N, A}
    private double[][] M;                                 // tecny (Bezier vektory: X + M, X - M) [m]

    static double dist(double[] a, double[] b) { return Math.sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2])); }

    /** Automaticke tecny: pruchod body bez smycek (dostredive uzly), uzavrena trasa plynule i pres start. */
    static double[][] tangents(double[][] x, boolean closed) {
        int k = x.length; double[][] m = new double[k][3];
        for (int i = 0; i < k; i++) {
            double[] p = i > 0 ? x[i - 1] : closed ? x[k - 2] : null, q = i < k - 1 ? x[i + 1] : closed ? x[1] : null;
            if (p == null && q == null) continue;
            double d0 = p == null ? 0 : Math.sqrt(dist(p, x[i])), d1 = q == null ? 0 : Math.sqrt(dist(x[i], q)); if (d0 + d1 < 1e-6) continue;
            for (int c = 0; c < 3; c++) {
                double a = d0 < 1e-6 ? 0 : (x[i][c] - p[c]) / d0, b = d1 < 1e-6 ? 0 : (q[c] - x[i][c]) / d1;
                m[i][c] = p == null || d0 < 1e-6 ? b : q == null || d1 < 1e-6 ? a : (a * d1 + b * d0) / (d0 + d1);          // derivace podle uzlu
            }
        }
        return m;
    }

    private double[] eval(int i, double t) {
        double[] a = X[i], b = X[i + 1], r = new double[3];
        if (f.curve == FlightPlan.C_BSPLINE) {
            int k = X.length; double[] p = X[Math.max(0, i - 1)], q = X[Math.min(k - 1, i + 2)];
            boolean closed = closed(); if (closed && i == 0) p = X[k - 2]; if (closed && i == k - 2) q = X[1];
            double[] p0 = p, p3 = q; if (!closed && i == 0) p0 = new double[] { 2 * a[0] - b[0], 2 * a[1] - b[1], 2 * a[2] - b[2] };      // krajni body = zacatek a konec
            if (!closed && i == k - 2) p3 = new double[] { 2 * b[0] - a[0], 2 * b[1] - a[1], 2 * b[2] - a[2] };
            double w0 = (1 - t) * (1 - t) * (1 - t) / 6, w1 = (3 * t * t * t - 6 * t * t + 4) / 6, w2 = (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6, w3 = t * t * t / 6;
            for (int c = 0; c < 3; c++) r[c] = w0 * p0[c] + w1 * a[c] + w2 * b[c] + w3 * p3[c];
            return r;
        }
        if (f.curve == FlightPlan.C_LINE) { for (int c = 0; c < 3; c++) r[c] = a[c] + (b[c] - a[c]) * t; return r; }
        double dt = Math.sqrt(dist(a, b)) / 3, u = 1 - t;
        FlightPlan.P pa = f.pts.get(i), pb = f.pts.get(i + 1); boolean bz = f.curve == FlightPlan.C_BEZIER;
        double[] ha = bz && pa.hSet ? new double[] { pa.hE, pa.hN, pa.hU } : null, hb = bz && pb.hSet ? new double[] { pb.hE, pb.hN, pb.hU } : null;
        for (int c = 0; c < 3; c++) {
            double p1 = a[c] + (ha != null ? ha[c] : M[i][c] * dt), p2 = b[c] - (hb != null ? hb[c] : M[i + 1][c] * dt);
            r[c] = u * u * u * a[c] + 3 * u * u * t * p1 + 3 * u * t * t * p2 + t * t * t * b[c];
        }
        return r;
    }
    boolean closed() { int k = X.length; return k > 3 && dist(X[0], X[k - 1]) < 0.3; }

    /** Vektor tecny v bode [m] (rucni, nebo automaticky) pro kresleni a upravy. */
    public double[] handle(int i) {
        FlightPlan.P p = f.pts.get(i); if (p.hSet) return new double[] { p.hE, p.hN, p.hU };
        if (M == null || M.length < 2) return new double[3];
        double l = i < X.length - 1 ? dist(X[i], X[i + 1]) : dist(X[i - 1], X[i]), dt = Math.sqrt(l) / 3; return new double[] { M[i][0] * dt, M[i][1] * dt, M[i][2] * dt };
    }

    private void build() {
        int k = f.pts.size(); X = new double[k][];
        for (int i = 0; i < k; i++) { FlightPlan.P p = f.pts.get(i); X[i] = new double[] { f.e(p.lon), f.n(p.lat), f.ground() ? 0 : p.alt }; }
        ptS = new double[k]; if (k < 2) { n = 0; if (k == 1) aMin = aMax = X[0][2]; return; }
        M = tangents(X, closed());
        List<double[]> q = new ArrayList<double[]>();                                         // jemne vzorky {E,N,A,S,usek}
        double s = 0; double[] pr = null; double rough = 0; for (int i = 0; i + 1 < k; i++) rough += dist(X[i], X[i + 1]);
        double fine = Math.max(0.1, rough / 20000);
        for (int i = 0; i + 1 < k; i++) {
            int m = (int) Math.max(8, Math.min(2000, dist(X[i], X[i + 1]) * 1.3 / fine));
            if (f.curve == FlightPlan.C_LINE) m = Math.max(1, Math.min(m, 8));
            if (i == 0) { pr = eval(0, 0); q.add(new double[] { pr[0], pr[1], pr[2], 0, 0 }); }
            ptS[i] = s;
            for (int j = 1; j <= m; j++) { double[] x = eval(i, j / (double) m); s += dist(pr, x); q.add(new double[] { x[0], x[1], x[2], s, i }); pr = x; }
        }
        ptS[k - 1] = s; len = s; if (s < 0.05) { n = 0; return; }
        ds = Math.max(0.25, s / (MAX - 1)); n = (int) Math.max(2, Math.ceil(s / ds) + 1); ds = s / (n - 1);
        E = new double[n]; N = new double[n]; A = new double[n]; S = new double[n]; V = new double[n]; T = new double[n]; Y = new double[n]; seg = new int[n];
        int j = 0;
        for (int i = 0; i < n; i++) {
            double t = Math.min(s, i * ds); while (j < q.size() - 2 && q.get(j + 1)[3] < t) j++;
            double[] a = q.get(j), b = q.get(j + 1); double L = b[3] - a[3], u = L < 1e-9 ? 0 : Math.max(0, Math.min(1, (t - a[3]) / L));
            E[i] = a[0] + u * (b[0] - a[0]); N[i] = a[1] + u * (b[1] - a[1]); A[i] = a[2] + u * (b[2] - a[2]); S[i] = t; seg[i] = (int) b[4];
        }
        aMin = 1e9; aMax = -1e9; for (double a : A) { aMin = Math.min(aMin, a); aMax = Math.max(aMax, a); }
        profile(); yaw();
    }

    /** Rychlost: zadana, omezena zatackou (bocni zrychleni), stoupanim, rozjezdem a brzdenim; v bode s cekanim nula. */
    private void profile() {
        if (f.veh == FlightPlan.V_RACE) {                                                    // zavodni 3D: rychlost urcuje celkovy tah (RaceFly)
            double[][] D = new double[3][], K = new double[3][]; double[] cap = new double[n]; for (int i = 0; i < n; i++) { FlightPlan.P p = f.pts.get(Math.min(f.pts.size() - 1, seg[i] + 1)); cap[i] = p.speed > 0 ? p.speed : 99; }
            boolean lp = f.loops > 1 && dist(X[0], X[X.length - 1]) < 0.5; RaceFly.geo(new double[][] { E, N, A }, ds, D, K, lp); double[][] v = RaceFly.profile(D, K, ds, lp ? 3 : 1, f, cap); V = v[lp ? 1 : 0];
            T[0] = 0; vMax = V[0]; for (int i = 1; i < n; i++) { T[i] = T[i - 1] + ds / Math.max(0.15, (V[i] + V[i - 1]) / 2); vMax = Math.max(vMax, V[i]); } time = T[n - 1]; return;
        }
        int w = (int) Math.max(1, Math.round(1.0 / ds));                                     // zakriveni na oblouku ~1 m (roh primek = maly polomer)
        for (int i = 0; i < n; i++) {
            FlightPlan.P p = f.pts.get(Math.min(f.pts.size() - 1, seg[i] + 1)); double v = Math.max(f.vMin(), Math.min(f.vCap(), p.speed > 0 ? p.speed : f.speed));
            int a = Math.max(0, i - w), b = Math.min(n - 1, i + w);
            if (a < i && b > i) {
                double x1 = E[i] - E[a], y1 = N[i] - N[a], z1 = A[i] - A[a], x2 = E[b] - E[i], y2 = N[b] - N[i], z2 = A[b] - A[i];
                double l1 = Math.sqrt(x1 * x1 + y1 * y1 + z1 * z1), l2 = Math.sqrt(x2 * x2 + y2 * y2 + z2 * z2);
                if (l1 > 1e-6 && l2 > 1e-6) {
                    double c = Math.max(-1, Math.min(1, (x1 * x2 + y1 * y2 + z1 * z2) / l1 / l2)), kap = Math.acos(c) / ((l1 + l2) / 2);
                    if (kap > 1e-5) v = Math.min(v, Math.max(0.3, Math.sqrt(f.aLat / kap)));
                }
            }
            int g = Math.min(n - 2, i); double sl = (A[g + 1] - A[g]) / ds; if (sl > 1e-4) v = Math.min(v, f.vUp / sl); else if (sl < -1e-4) v = Math.min(v, f.vDown / -sl);
            V[i] = v;
            if (v < f.vMin()) { if (tight < 0 || v < tightV) { tight = i; tightV = v; } V[i] = f.vMin(); }
        }
        if (f.plane()) { T[0] = 0; vMax = V[0]; for (int i = 1; i < n; i++) { T[i] = T[i - 1] + ds / ((V[i] + V[i - 1]) / 2); vMax = Math.max(vMax, V[i]); } time = T[n - 1]; return; }      // letadlo nezastavuje
        V[0] = Math.min(V[0], 0.3); V[n - 1] = Math.min(V[n - 1], 0.3);
        for (int i = 0; i < f.pts.size(); i++) if (f.stop(f.pts.get(i)) > 0) { int q = idx(ptS[i]);
            V[q] = Math.min(V[q], f.veh == FlightPlan.V_MAVIC ? 1.2 : 0.3); }
        for (int i = 1; i < n; i++) V[i] = Math.min(V[i], Math.sqrt(V[i - 1] * V[i - 1] + 2 * f.aLong * ds));
        for (int i = n - 2; i >= 0; i--) V[i] = Math.min(V[i], Math.sqrt(V[i + 1] * V[i + 1] + 2 * f.aLong * ds));
        T[0] = 0; vMax = V[0]; for (int i = 1; i < n; i++) { T[i] = T[i - 1] + ds / Math.max(0.15, (V[i] + V[i - 1]) / 2); vMax = Math.max(vMax, V[i]); }
        double h = 0; for (FlightPlan.P p : f.pts) h += f.stop(p); time = T[n - 1] + h;
    }
    private void yaw() {
        double last = f.yawFix;
        for (int i = 0; i < n; i++) {
            int a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1); double de = E[b] - E[a], dn = N[b] - N[a];
            if (Math.hypot(de, dn) > 0.15 * (S[b] - S[a])) last = hdg(de, dn); else if (i == 0) for (int j = 1; j < n; j++) if (Math.hypot(E[j] - E[0], N[j] - N[0]) > 0.5) { last = hdg(E[j] - E[0], N[j] - N[0]); break; }
            Y[i] = f.yawMode == FlightPlan.Y_FIXED ? f.yawFix : f.yawMode == FlightPlan.Y_POI && !Double.isNaN(f.poiLat) ? hdg(f.e(f.poiLon) - E[i], f.n(f.poiLat) - N[i]) : last;
        }
    }
    static double hdg(double e, double n) { return (Math.toDegrees(Math.atan2(e, n)) + 360) % 360; }
    public int idx(double s) { return n < 1 ? 0 : (int) Math.max(0, Math.min(n - 1, Math.round(s / ds))); }

    // ------------------------------------------------------------ prostredi
    /** Doplni teren, absolutni vysku letu a prekazky; bez dat terenu pocita s rovinou 0. */
    public void resolve(Env env) {
        if (n < 2) return;
        G = new double[n]; U = new double[n]; O = new double[n]; noTerrain = false;
        homeG = env == null ? Double.NaN : env.ground(f.oLat(), f.oLon()); if (Double.isNaN(homeG)) { homeG = 0; noTerrain = true; }
        for (int i = 0; i < n; i++) {
            double la = f.lat(N[i]), lo = f.lon(E[i]), g = noTerrain ? Double.NaN : env.ground(la, lo); if (Double.isNaN(g)) { g = homeG; noTerrain = true; }
            G[i] = g; U[i] = f.ground() ? g : (f.altRef == FlightPlan.AGL ? g : homeG) + A[i]; double t = env == null ? Double.NaN : env instanceof Env3 ? ((Env3) env).topAt(la, lo, U[i]) : env.top(la, lo); O[i] = Double.isNaN(t) ? g : Math.max(g, noTerrain && env != null ? g : t);
        }
    }

    public static final class Issue { public boolean bad; public String text; public double s; Issue(boolean b, String t, double s) { bad = b; text = t; this.s = s; } }

    /** Kontrola: vzdalenost od terenu a budov, vyska, brany, delka. */
    public List<Issue> check(double maxAlt, double maxDist) {
        List<Issue> o = new ArrayList<Issue>();
        if (n < 2) { o.add(new Issue(true, "Plán potřebuje aspoň dva body", 0)); return o; }
        if (U != null) {
            if (noTerrain) o.add(new Issue(false, "Výšky terénu nejsou v telefonu – kontrola počítá s rovinou", 0));
            if (noBld) o.add(new Issue(true, "Budovy v okolí ještě nejsou stažené – kontrola je nevidí. Připoj internet a chvíli počkej", 0));
            int from = -1; double worst = 0; boolean bld = false;
            for (int i = 0; i <= n; i++) {
                boolean low = i < n && (f.ground() ? O[i] - G[i] > 0.5 : U[i] - O[i] < f.clear) && !(S[i] > len - 2 && f.end == FlightPlan.E_LAND);
                if (low) { if (from < 0) { from = i; worst = 1e9; bld = false; } worst = Math.min(worst, U[i] - O[i]); if (O[i] - G[i] > 0.5) bld = true; }
                else if (from >= 0) { if (f.ground()) o.add(new Issue(true, String.format(Locale.US, "Úsek %d→%d (%.0f m od startu): trasa vede budovou", seg[from] + 1, seg[from] + 2, S[from]), S[from])); else o.add(new Issue(true, String.format(Locale.US, "Úsek %d→%d (%.0f m od startu): %s %.1f m (chci %.1f m)", seg[from] + 1, seg[from] + 2, S[from], worst < 0 ? (bld ? "trasa vede budovou, chybí" : "trasa vede pod zemí, chybí") : (bld ? "od budovy jen" : "nad zemí jen"), Math.abs(worst), f.clear), S[from])); from = -1; }
            }
            double hi = 0; int hiI = 0; for (int i = 0; i < n; i++) if (U[i] - G[i] > hi) { hi = U[i] - G[i]; hiI = i; }
            if (hi > maxAlt) o.add(new Issue(true, String.format(Locale.US, "Výška %.0f m nad zemí je víc než %.0f m", hi, maxAlt), S[hiI]));
        }
        double far = 0; for (int i = 0; i < n; i++) far = Math.max(far, Math.hypot(E[i], N[i])); if (far > maxDist) o.add(new Issue(true, String.format(Locale.US, "Nejdál %.0f m od startu, limit je %.0f m", far, maxDist), 0));
        if (f.plane()) {
            if (tight >= 0) o.add(new Issue(true, String.format(Locale.US, "U bodu %d je to pro letadlo moc ostré nebo strmé. Při %.0f m/s potřebuje poloměr aspoň %.0f m a stoupání nejvýš %.0f°", seg[tight] + 1, f.vMin(), f.vMin() * f.vMin() / f.aLat, Math.toDegrees(Math.asin(Math.min(1, f.vUp / f.vMin())))), S[tight]));
            for (int i = 0; i < f.pts.size(); i++) if (f.pts.get(i).hold > 0) { o.add(new Issue(false, "Letadlo neumí čekat na místě – čekání v bodě " + (i + 1) + " se přeskočí", ptS[i])); break; }
        }
        if (f.veh == FlightPlan.V_MAVIC) Mavic.check(this, o);
        double slow = 1e9; int si = 0; for (int i = 0; i < n; i++) if (S[i] > 5 && S[i] < len - 5 && V[i] < slow) { slow = V[i]; si = i; }
        if (!f.plane() && f.curve != FlightPlan.C_LINE && slow < 0.35 * f.speed && slow < 1e8) o.add(new Issue(false, String.format(Locale.US, "Ostré místo u bodu %d: zpomalení na %.1f m/s", seg[si] + 1, slow), S[si]));
        return o;
    }

    /** Zvedne body tak, aby trasa mela odstup clear od terenu a budov; vraci pocet kroku (-1 = nepovedlo se). */
    public static int lift(FlightPlan f, Env env) {
        for (int it = 0; it < 25; it++) {
            Traj t = new Traj(f); t.resolve(env); if (t.n < 2) return 0;
            double[] need = new double[f.pts.size()]; boolean any = false;
            for (int i = 0; i < t.n; i++) { double miss = f.clear - (t.U[i] - t.O[i]); if (miss > 0.02 && !(t.S[i] > t.len - 2 && f.end == FlightPlan.E_LAND)) { any = true; int a = t.seg[i], b = Math.min(need.length - 1, a + 1); need[a] = Math.max(need[a], miss); need[b] = Math.max(need[b], miss); } }
            if (!any) return it;
            for (int i = 0; i < need.length; i++) f.pts.get(i).alt += need[i] * 1.02;
        }
        return -1;
    }

    /** Zjednoduseni krivky na nejvys max bodu (Douglas-Peucker ve 3D, body s cekanim a brany zustavaji). Vraci indexy vzorku. */
    public int[] simplify(int max, double tol) {
        java.util.TreeSet<Integer> keep = new java.util.TreeSet<Integer>(); keep.add(0); keep.add(n - 1);
        for (int i = 0; i < f.pts.size(); i++) if (f.pts.get(i).hold > 0 || f.pts.get(i).gate) keep.add(idx(ptS[i]));
        for (double e = tol; ; e *= 1.3) {
            java.util.TreeSet<Integer> k = new java.util.TreeSet<Integer>(keep); Integer a = null; for (Integer b : keep) { if (a != null) dp(a, b, e, k); a = b; }
            if (k.size() <= max || e > 1e5) { int[] r = new int[Math.min(max, k.size())]; int i = 0; for (Integer x : k) if (i < r.length) r[i++] = x; if (r.length > 0) r[r.length - 1] = n - 1; return r; }
        }
    }
    /** Bezier a B-spline -> obycejne body (rezimy, ktere vektory neumi). Cekani, brany a rychlosti bodu zustanou. */
    public static void flatten(FlightPlan p, int max, double tol) {
        if (p.curve <= FlightPlan.C_SMOOTH) return; Traj t = new Traj(p); if (t.n < 2) { p.curve = FlightPlan.C_SMOOTH; return; }
        int[] k = t.simplify(max, tol); List<FlightPlan.P> o = new ArrayList<FlightPlan.P>(); double[] la = new double[k.length], lo = new double[k.length]; for (int i = 0; i < k.length; i++) { la[i] = p.lat(t.N[k[i]]); lo[i] = p.lon(t.E[k[i]]); }
        for (int i = 0; i < k.length; i++) {
            FlightPlan.P q = new FlightPlan.P(la[i], lo[i], t.A[k[i]]); q.speed = p.pts.get(Math.min(p.pts.size() - 1, t.seg[k[i]])).speed;
            for (int j = 0; j < p.pts.size(); j++) if (t.idx(t.ptS[j]) == k[i]) { FlightPlan.P w = p.pts.get(j); q.hold = w.hold; q.act = w.act; q.gate = w.gate; q.gateW = w.gateW; q.speed = w.speed; }
            o.add(q);
        }
        p.pts.clear(); p.pts.addAll(o); p.curve = p.plane() ? FlightPlan.C_SMOOTH : FlightPlan.C_LINE;
    }
    private void dp(int a0, int b0, double e, java.util.Set<Integer> k) {
        java.util.ArrayDeque<int[]> st = new java.util.ArrayDeque<int[]>(); st.push(new int[] { a0, b0 });
        while (!st.isEmpty()) {
            int[] q = st.pop(); int a = q[0], b = q[1]; if (b - a < 2) continue;
            double dx = E[b] - E[a], dy = N[b] - N[a], dz = A[b] - A[a], l2 = dx * dx + dy * dy + dz * dz, m = -1; int mi = -1;
            for (int i = a + 1; i < b; i++) { double x = E[i] - E[a], y = N[i] - N[a], z = A[i] - A[a], t = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, (x * dx + y * dy + z * dz) / l2)); x -= t * dx; y -= t * dy; z -= t * dz; double d = x * x + y * y + z * z; if (d > m) { m = d; mi = i; } }
            if (m > e * e) { k.add(mi); st.push(new int[] { a, mi }); st.push(new int[] { mi, b }); }
        }
    }

    // ------------------------------------------------------------ navadeni
    /**
     * Vektorove pole kolem krivky: pozadovana rychlost = tecna x rychlostni profil + navrat ke krivce. Postup po krivce jen dopredu, takze krizeni
     * (osmicka) a zavity nad sebou (spirala) se nepletou. Vstup a vystup v E, N, U [m n. m.].
     */
    public static final class Guide {
        public static final int CLIMB = 0, JOIN = 1, FOLLOW = 2, WAIT = 3, DONE = 4;
        public static final String[] NAME = { "stoupám do výšky", "letím na začátek", "po trajektorii", "čekám v bodě", "v cíli" };
        public final Traj t; public int st = CLIMB; public double s, err, errMax, errSum, wait; public int nErr, gatesOk, gatesMiss, stop;
        public double vE, vN, vU, yaw; public double kp = 1.2, vMaxCorr = 4, lead = 0.35, joinR = 0.8, eps = 0.4; public int loop = 1;
        private final boolean[] gate;
        public Guide(Traj t) { this.t = t; gate = new boolean[t.f.pts.size()]; yaw = t.n > 0 ? t.Y[0] : 0; if (t.f.plane()) { joinR = 20; lead = 1.6; eps = 6; } else if (t.f.ground()) { joinR = 1.5; lead = 0.5; } else if (t.f.veh == FlightPlan.V_MAVIC) { kp = 0.9; lead = 0.75; joinR = 1.5; eps = 1; } }
        private void to(double e, double n, double u, double x, double y, double z, double v) {
            double dx = x - e, dy = y - n, dz = z - u, h = Math.hypot(dx, dy), k = h < 1e-6 ? 0 : Math.min(v, h * kp) / h; vE = dx * k; vN = dy * k; vU = Math.max(-t.f.vDown, Math.min(t.f.vUp, dz * kp)); if (t.f.plane() && h > 1e-6) { vE = dx / h * v; vN = dy / h * v; }
        }
        public void step(double e, double n, double u, double dt) {
            if (t.n < 2 || t.U == null) { st = DONE; vE = vN = vU = 0; return; }
            int last = t.n - 1;
            if (st == CLIMB) { double z = Math.max(t.U[0], u); vE = vN = 0; vU = Math.min(t.f.vUp, (t.U[0] - u) * kp + 0.3); yaw = t.Y[0]; if (u >= t.U[0] - 0.4) st = JOIN; else return; }
            if (st == JOIN) { to(e, n, u, t.E[0], t.N[0], t.U[0], Math.max(1, t.f.speed)); yaw = t.Y[0]; if (Math.hypot(t.E[0] - e, t.N[0] - n) < joinR && (t.f.ground() || Math.abs(t.U[0] - u) < joinR)) { st = FOLLOW; s = 0; } else return; }
            int i = t.idx(s);
            if (st == FOLLOW) {
                int hi = t.idx(s + Math.max(2, t.V[i] * 1.0)), bi = i; double bd = 1e18;                     // nejblizsi misto jen kousek dopredu
                if (t.f.plane()) stop = t.f.pts.size();
                if (stop < t.f.pts.size()) { while (stop < t.f.pts.size() && t.f.stop(t.f.pts.get(stop)) <= 0) stop++; if (stop < t.f.pts.size()) hi = Math.min(hi, t.idx(t.ptS[stop])); }
                for (int j = i; j <= hi; j++) { double d = sq(t.E[j] - e) + sq(t.N[j] - n) + sq(t.U[j] - u); if (d < bd) { bd = d; bi = j; } }
                i = bi; s = t.S[i]; err = Math.sqrt(bd); errMax = Math.max(errMax, err); errSum += err; nErr++;
                for (int k = 0; k < gate.length; k++) if (t.f.pts.get(k).gate && !gate[k] && s >= t.ptS[k]) { gate[k] = true; if (err <= t.f.pts.get(k).gateW / 2) gatesOk++; else gatesMiss++; }
                if (stop < t.f.pts.size() && s >= t.ptS[stop] - 0.5) { st = WAIT; wait = t.f.stop(t.f.pts.get(stop)); }
                else if (i >= last - 1 || s > t.len - eps) { if (loop < t.f.loops) { loop++; s = 0; stop = 0; st = Math.hypot(t.E[0] - e, t.N[0] - n) < joinR * 2 && (t.f.ground() || Math.abs(t.U[0] - u) < joinR * 2) ? FOLLOW : JOIN; } else st = DONE; }
            }
            if (st == WAIT) { int q = t.idx(t.ptS[stop]); to(e, n, u, t.E[q], t.N[q], t.U[q], 1.5); yaw = t.Y[q]; wait -= dt; if (wait <= 0) { stop++; s = Math.max(s, t.S[q]); st = FOLLOW; } return; }
            if (st == DONE) { to(e, n, u, t.E[last], t.N[last], t.U[last], 1.5); yaw = t.Y[last]; return; }
            if (t.f.plane()) {                                                                                             // letadlo: miri na bod pred sebou (naklon ma zpozdeni), vyska podle krivky
                double L = Math.max(12, t.V[i] * lead); int q = t.idx(s + L); double x = t.E[q], y = t.N[q]; if (s + L > t.len) { double m = s + L - t.len, de = t.E[last] - t.E[last - 1], dn = t.N[last] - t.N[last - 1], l = Math.max(1e-6, Math.hypot(de, dn)); if (loop < t.f.loops && closed()) { q = t.idx(m); x = t.E[q]; y = t.N[q]; } else { x += de / l * m; y += dn / l * m; } }
                double dx = x - e, dy = y - n, h = Math.max(1e-6, Math.hypot(dx, dy)), v = t.V[i]; vE = dx / h * v; vN = dy / h * v; int z = t.idx(s + t.V[i] * 0.8);
                vU = Math.max(-t.f.vDown, Math.min(t.f.vUp, (t.U[z] - u) * 0.8)); yaw = t.Y[i]; return;
            }
            int a = t.idx(s + t.V[i] * lead); if (stop < t.f.pts.size()) a = Math.min(a, Math.max(i, t.idx(t.ptS[stop]) - 1)); int b = Math.min(last, a + 1);      // pred zastavkou se nezataci do dalsiho useku
            if (b == a) a = b - 1;
            double v = Math.max(t.V[t.idx(s + Math.max(0.5, t.V[i] * lead))], 0.5), L = t.ds; double uu = (t.U[b] - t.U[a]) / L;
            double cx = (t.E[i] - e) * kp, cy = (t.N[i] - n) * kp, cz = (t.U[i] - u) * kp, c = Math.sqrt(cx * cx + cy * cy + cz * cz); if (c > vMaxCorr) { cx *= vMaxCorr / c; cy *= vMaxCorr / c; cz *= vMaxCorr / c; }
            double slow = 1 / (1 + Math.max(0, err - 0.5));                                                                   // daleko od krivky: nejdriv zpet
            vE = (t.E[b] - t.E[a]) / L * v * slow + cx; vN = (t.N[b] - t.N[a]) / L * v * slow + cy; vU = uu * v * slow + cz; yaw = t.Y[a];
        }
        private boolean closed() { int l = t.n - 1; return Math.hypot(t.E[l] - t.E[0], t.N[l] - t.N[0]) < 1 && Math.abs(t.U[l] - t.U[0]) < 1; }
        static double sq(double x) { return x * x; }
        public double errAvg() { return nErr == 0 ? 0 : errSum / nErr; }
        public String text() {
            String g = gatesOk + gatesMiss > 0 ? String.format(Locale.US, " · brány %d/%d", gatesOk, gatesOk + gatesMiss) : ""; if (t.f.loops > 1) g += " · kolo " + loop + "/" + t.f.loops;
            return String.format(Locale.US, "Trajektorie: %s · %.0f / %.0f m · odchylka %.2f m (max %.2f)%s", NAME[st], s, t.len, err, errMax, g);
        }
    }
}
