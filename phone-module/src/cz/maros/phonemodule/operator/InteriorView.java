package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.LinearGradient;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Shader;
import android.graphics.Typeface;
import android.os.Handler;
import android.view.MotionEvent;
import android.view.View;

import org.json.JSONObject;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Interierova mapa nemovitosti: 2,5D (rovnobezne promitani shora sikmo, rez patrem ve vysce 1,3 m – pudorys se stenami)
 * a 3D (perspektiva, rez nad patrem). Patra, mistnosti s nazvy a plochou, body zajmu, poloha robotu a dronu
 * (SLAM navazany na model, jinak GPS), navigace robota uvnitr (cesta A* po patre, cil do navigatoru modulu).
 * Ovladani: tahnuti = posun (2,5D) / otaceni (3D), dva prsty = priblizeni a otoceni, klepnuti = nabidka mista.
 */
public class InteriorView extends View {
    private final PropertyActivity act;
    private final Props.Prop p;
    private final float d;
    private final Paint pa = new Paint(Paint.ANTI_ALIAS_FLAG), tx = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Path pth = new Path();
    private final PropRender rend = new PropRender();
    private final Handler h = new Handler();
    private final RemoteApi api;
    private final String[] urls, names;

    int storey, mode;                       // mode 0 = 2,5D, 1 = 3D
    boolean all;                            // cely dum bez rezu
    double cx, cy, yaw = 0, pitch = 55, scale = 30, dist = 30;   // 2,5D: px na m; 3D: vzdalenost kamery
    private final List<RectF> btn = new ArrayList<RectF>();
    private final List<Runnable> act2 = new ArrayList<Runnable>();

    /** Robot / dron v interieru. */
    static final class Bot { String name, url, src = ""; double x = Double.NaN, y, hdg = Double.NaN, alt = Double.NaN; long at; JSONObject slam; boolean hasSlam; }
    private final Map<String, Bot> bots = new HashMap<String, Bot>();
    private double[] path;                  // cesta v m modelu
    private int pathStorey = -1;
    private String navMsg = "";
    private double tgtX = Double.NaN, tgtY;

    // ---- simulace pohybu v dome (panel Simulace)
    boolean simOn, lidarOn = true, follow = true;
    int pick;                               // 1 = klepnuti nastavi start, 2 = cil
    int simSpeed = 1;
    final InteriorSim sim;
    private long simLast;
    private final Runnable simTick = new Runnable() { public void run() {
        long now = android.os.SystemClock.uptimeMillis();
        double dt = simLast == 0 ? 0.03 : Math.min(0.1, (now - simLast) / 1000.0);
        simLast = now;
        for (int i = 0; i < simSpeed; i++) sim.step(dt);
        if (follow && !Double.isNaN(sim.x)) { cx += (sim.x - cx) * 0.15; cy += (sim.y - cy) * 0.15; if (sim.storey != storey && !all) storey = sim.storey; }
        invalidate();
        if (sim.running) h.postDelayed(this, 30); else simLast = 0;
    } };

    public InteriorView(PropertyActivity a, Props.Prop prop, String[] urls, String[] names) {
        super(a);
        act = a; p = prop; this.urls = urls; this.names = names;
        d = getResources().getDisplayMetrics().density;
        api = new RemoteApi(h);
        PropModel m = p.model;
        cx = (m.minX + m.maxX) / 2; cy = (m.minY + m.maxY) / 2;
        dist = Math.max(m.maxX - m.minX, m.maxY - m.minY) * 1.6;
        double zg = p.zGround();
        for (int i = 0; i < m.storeys.size(); i++) if (Math.abs(m.storeys.get(i).z - zg) < 0.3) storey = i;
        if (m.storeys.isEmpty()) all = true;
        yaw = -p.yaw;                                          // sever nahoru
        setBackgroundColor(Ui.BG);
        sim = new InteriorSim(p);
        h.post(poll);
    }

    void stop() { h.removeCallbacks(poll); h.removeCallbacks(simTick); h.removeCallbacks(walkTick); h.removeCallbacks(moveTick); sim.running = false; }

    // ---- prochazeni: kamera a ovladani
    static final int CAM_FIRST = 0, CAM_THIRD = 1, CAM_FREE = 2;
    int walkCam = CAM_FIRST;
    double fcx, fcy, fcz;                   // volna kamera (m modelu)
    private final ZRender zr = new ZRender();
    private double pxCap = 600000;          // pocet bodu z-bufferu (prizpusobi se rychlosti telefonu)
    private int joyId = -1, lookId = -1;
    private float joyCx, joyCy, joyR, joyX, joyY, lookX, lookY, lookDownX, lookDownY;
    private boolean lookMoved;
    private long moveLast;

    // ------------------------------------------------------------ kamera

    private double fx, fy, fz, rx, ry, ux, uy, uz, ex, ey, ez, F;

    private double floorZ() { return p.model.storeys.isEmpty() ? p.model.minZ : p.model.storeys.get(storey).z; }

    // ---- chuze: vyska nohou (schody, podesty, venku teren)
    private Walk wk;
    double feet = Double.NaN, feetVis;
    private PropModel groundOf;
    private PropModel ground;

    Walk wk() { if (wk == null) wk = new Walk(p); return wk; }

    /** Nohy chodce na plose pod (cx, cy) – pri vstupu, zmene patra, navratu z volne kamery. */
    private void settle(double from) {
        double g = wk().ground(cx, cy, from);
        feet = Double.isNaN(g) ? from - 0.3 : g;
        feetVis = feet;
        storey = storeyOf(feet);
    }

    private int storeyOf(double z) {
        List<PropModel.Storey> ss = p.model.storeys;
        int k = 0;
        for (int i = 0; i < ss.size(); i++) if (z >= ss.get(i).z - 0.25) k = i;
        return k;
    }

    private double fz() { return Double.isNaN(feet) ? floorZ() : feetVis; }

    /** Teren kolem domu (prstence kolem pudorysu, vyska podle vychodu z domu – svah) – jen pri prochazeni. */
    private PropModel groundRing() {
        Walk w = wk();
        if (Double.isNaN(w.terrain) || p.foot == null || p.foot.length < 6) return null;
        if (ground != null && groundOf == p.model) return ground;
        double[] f = p.foot, rr = { 0, 1.5, 4, 9, 20, 60 };
        int n = f.length / 2, nr = rr.length;
        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) { mx += f[i * 2]; my += f[i * 2 + 1]; }
        mx /= n; my /= n;
        double[][] px = new double[n][nr], py = new double[n][nr], pz = new double[n][nr];
        for (int i = 0; i < n; i++) {
            double ax = f[i * 2], ay = f[i * 2 + 1], al = Math.max(1e-6, Math.hypot(ax - mx, ay - my));
            for (int k = 0; k < nr; k++) {
                px[i][k] = ax + (ax - mx) / al * rr[k]; py[i][k] = ay + (ay - my) / al * rr[k];
                double tz = w.terrainAt(px[i][k], py[i][k]);
                pz[i][k] = (Double.isNaN(tz) ? w.terrain : tz) - 0.03;
            }
        }
        PropModel g = new PropModel();
        int nt = n * (nr - 1) * 2;
        g.v = new float[nt * 9]; g.col = new int[nt]; g.kind = new byte[nt];
        int t = 0;
        for (int i = 0; i < n; i++) {
            int j = (i + 1) % n;
            for (int k = 0; k + 1 < nr; k++) {
                int col = k == 0 ? 0xFF8A9A78 : 0xFF7FA36B;                    // u domu chodnik
                float[] q = { (float) px[i][k], (float) py[i][k], (float) pz[i][k], (float) px[j][k], (float) py[j][k], (float) pz[j][k], (float) px[j][k + 1], (float) py[j][k + 1], (float) pz[j][k + 1],
                              (float) px[i][k], (float) py[i][k], (float) pz[i][k], (float) px[j][k + 1], (float) py[j][k + 1], (float) pz[j][k + 1], (float) px[i][k + 1], (float) py[i][k + 1], (float) pz[i][k + 1] };
                System.arraycopy(q, 0, g.v, t * 9, 18);
                g.col[t++] = col; g.col[t++] = col;
            }
        }
        g.group = new int[nt];
        ground = g; groundOf = p.model;
        return g;
    }

    /** Spodni strana stropu nad chodcem (nejnizsi plocha nad hlavou), jinak vrchol modelu. */
    private double ceilAbove() {
        double c = p.model.maxZ + 5;
        for (PropModel.Storey st : p.model.storeys) if (st.z > fz() + 1.9) { c = Math.min(c, st.z - 0.25); }
        return c;
    }

    private double cutZ() {
        if (all || p.model.storeys.isEmpty()) return Double.NaN;
        double z = floorZ();
        if (mode == 0) return z + 1.3;
        if (mode == 2 && walkCam != CAM_FREE) return Double.NaN;             // chuze: cely dum (strop zakryje horni patra, schodistem je videt)
        if (mode == 2) {
            double top = storey + 1 < p.model.storeys.size() ? p.model.storeys.get(storey + 1).z - 0.02 : p.model.maxZ + 1;
            return top;
        }
        double top = storey + 1 < p.model.storeys.size() ? p.model.storeys.get(storey + 1).z - 0.45 : p.model.maxZ + 1;   // pod stropem
        return top;
    }

    private void setupCam(int W, int H) {
        double ps = Math.toRadians(yaw), th = Math.toRadians(mode == 0 ? pitch : mode == 2 ? (walkCam == CAM_THIRD ? Math.max(-5, Math.min(70, walkPitch + 14)) : walkPitch) : Math.min(pitch, 80));
        fx = Math.cos(th) * Math.sin(ps); fy = Math.cos(th) * Math.cos(ps); fz = -Math.sin(th);
        rx = Math.cos(ps); ry = -Math.sin(ps);
        ux = ry * fz - 0 * fy; uy = 0 * fx - rx * fz; uz = rx * fy - ry * fx;
        if (uz < 0) { ux = -ux; uy = -uy; uz = -uz; }
        if (mode == 2) {
            F = Math.max(W, H) * 0.5;
            if (walkCam == CAM_FREE) { ex = fcx; ey = fcy; ez = fcz; return; }
            if (walkCam == CAM_FIRST) { ex = cx; ey = cy; ez = fz() + 1.6; return; }      // oci chodce
            double back = thirdDist(th);                                       // 3. osoba: za postavou, ne za stenou
            ex = cx - fx * back; ey = cy - fy * back; ez = fz() + 1.35 - fz * back;
            if (p.inside(cx, cy)) ez = Math.max(fz() + 0.4, Math.min(Math.max(fz() + 1.2, ceilAbove() - 0.3), ez));
            return;
        }
        double tz = floorZ() + 1;
        ex = cx - fx * dist; ey = cy - fy * dist; ez = tz - fz * dist;
        F = Math.max(W, H) * 0.9;
    }

    private final PropRender.ClipProj proj = new PropRender.ClipProj() {
        public boolean proj(double x, double y, double z, float[] o) { return project(x, y, z, o); }
        public void cam(double x, double y, double z, double[] o) {
            double vx = x - ex, vy = y - ey, vz = z - ez;
            o[0] = vx * rx + vy * ry; o[1] = vx * ux + vy * uy + vz * uz; o[2] = vx * fx + vy * fy + vz * fz;
        }
        public void screen(double r, double u, double f, float[] o) {
            int W = getWidth(), H = getHeight();
            if (mode == 0) { o[0] = (float) (W / 2 + r * scale); o[1] = (float) (H / 2 - u * scale); o[2] = (float) f; return; }
            o[0] = (float) (W / 2 + F * r / f); o[1] = (float) (H / 2 - F * u / f); o[2] = (float) f;
        }
        public double near() { return mode == 2 ? 0.08 : 0.3; }
    };

    private double ceilZ() { return storey + 1 < p.model.storeys.size() ? p.model.storeys.get(storey + 1).z : p.model.maxZ + 1; }

    /** 3. osoba: vzdalenost kamery za postavou (zkrati se pred stenou). */
    private double thirdDist(double th) {
        double a = Math.toRadians(yaw), bx = -Math.sin(a), by = -Math.cos(a), r = 0.25;
        double g = Double.isNaN(feet) ? floorZ() : feet;
        while (r < 2.6 && !wk().wall(cx + bx * r, cy + by * r, g)) r += 0.05;
        return Math.max(0.3, r - 0.25) / Math.max(0.35, Math.cos(th));
    }

    // ---- postava (3. osoba): kloubova figurka s krokem podle usle vzdalenosti
    private double animPhase, animAmp, animX = Double.NaN, animY;
    private final List<Integer> grp = new ArrayList<Integer>();
    double walkerYaw;
    private long animT;
    private double fsx, fsy, frx, fry, fz0a;                 // smer dopredu / vpravo, vyska chodidel

    /** Bod postavy (s = vpravo, f = dopredu, h = nahoru od chodidel) ve svete. */
    private double[] bw(double s, double f, double h) { return new double[] { cx + frx * s + fsx * f, cy + fry * s + fsy * f, fz0a + h }; }

    /** Postava chodce: hlava s vlasy a oci, trup, pas, ruce a nohy v kloubech; pri chuzi se kyvaji (krok 0,7 m). */
    private PropModel avatar() {
        long now = android.os.SystemClock.uptimeMillis();
        double dt = animT == 0 ? 0.03 : Math.max(0.001, Math.min(0.2, (now - animT) / 1000.0));
        animT = now;
        double dd = Double.isNaN(animX) ? 0 : Math.hypot(cx - animX, cy - animY);
        if (dd > 1.5) dd = 0;                                                   // preskok (patro, vstup)
        animX = cx; animY = cy;
        animPhase = (animPhase + dd / 0.7 * Math.PI) % (Math.PI * 2);
        double target = Math.min(1, dd / dt / 1.1);
        animAmp += (target - animAmp) * Math.min(1, dt * (target > animAmp ? 10 : 5));
        if (animAmp < 0.01) animAmp = 0;
        double ph = animPhase, a = animAmp;
        double ya = Math.toRadians(walkCam == CAM_FREE ? walkerYaw : yaw);       // volna kamera: postava drzi svuj smer
        fsx = Math.sin(ya); fsy = Math.cos(ya); frx = Math.cos(ya); fry = -Math.sin(ya);
        fz0a = fz();
        List<float[]> tv = new ArrayList<float[]>();
        List<Integer> tc = new ArrayList<Integer>();
        grp.clear();
        final int SKIN = 0xFFE0AC69, HAIR = 0xFF4E342E, JACKET = 0xFF1E88E5, JEANS = 0xFF283593, SHOES = 0xFF263238, BELT = 0xFF3E2723;
        double bob = 0.025 * a * Math.abs(Math.cos(ph)), hip = 0.93 - 0.02 * a + bob, lean = 0.06 * a;
        // nohy
        for (int side = -1; side <= 1; side += 2) {
            double sw = side < 0 ? Math.sin(ph) : -Math.sin(ph), sv = side < 0 ? Math.cos(ph) : -Math.cos(ph);
            double th = 0.42 * a * sw, kn = 0.85 * a * Math.max(0, sv) + 0.05;
            double hs = side * 0.095;
            double kz = hip - Math.cos(th) * 0.46, kf = Math.sin(th) * 0.46;
            double az = kz - Math.cos(th - kn) * 0.43, af = kf + Math.sin(th - kn) * 0.43;
            limb(tv, tc, bw(hs, 0, hip), bw(hs, kf, kz), 0.085, 0.065, 0.085, 0.07, JEANS, JEANS);
            limb(tv, tc, bw(hs, kf, kz), bw(hs, af, az), 0.065, 0.05, 0.065, 0.05, JEANS, JEANS);
            double fa = (th - kn) * 0.5;                                        // spicka sleduje holen
            limb(tv, tc, bw(hs, af - 0.06 * Math.cos(fa), az - 0.04), bw(hs, af + 0.19 * Math.cos(fa), az - 0.04 + 0.19 * Math.sin(fa) * 0.3), 0.05, 0.045, 0.04, 0.035, SHOES, SHOES);
        }
        // pas, trup
        limb(tv, tc, bw(0, 0, hip - 0.08), bw(0, lean * 0.3, hip + 0.1), 0.16, 0.17, 0.1, 0.11, JEANS, JEANS);
        limb(tv, tc, bw(0, lean * 0.3, hip + 0.1), bw(0, lean * 0.35, hip + 0.14), 0.175, 0.175, 0.115, 0.115, BELT, BELT);
        limb(tv, tc, bw(0, lean * 0.35, hip + 0.14), bw(0, lean, hip + 0.5), 0.175, 0.2, 0.115, 0.12, JACKET, JACKET);
        limb(tv, tc, bw(0, lean, hip + 0.5), bw(0, lean, hip + 0.56), 0.2, 0.08, 0.12, 0.06, JACKET, JACKET);   // ramena
        // ruce (proti nohou)
        double sz = hip + 0.5;
        for (int side = -1; side <= 1; side += 2) {
            double sw = side < 0 ? -Math.sin(ph) : Math.sin(ph);
            double al = 0.5 * a * sw, el = 0.25 + 0.35 * a * Math.max(0, sw);
            double ss = side * 0.225;
            double ez1 = sz - Math.cos(al) * 0.29, ef = lean + Math.sin(al) * 0.29;
            double hz = ez1 - Math.cos(al + el) * 0.26, hf = ef + Math.sin(al + el) * 0.26;
            limb(tv, tc, bw(ss, lean, sz), bw(ss * 1.04, ef, ez1), 0.06, 0.05, 0.06, 0.05, JACKET, JACKET);
            limb(tv, tc, bw(ss * 1.04, ef, ez1), bw(ss * 1.05, hf, hz), 0.05, 0.04, 0.05, 0.04, JACKET, JACKET);
            limb(tv, tc, bw(ss * 1.05, hf, hz), bw(ss * 1.05, hf + Math.sin(al + el) * 0.09, hz - Math.cos(al + el) * 0.09), 0.04, 0.03, 0.03, 0.025, SKIN, SKIN);
        }
        // krk a hlava (vlasy vzadu a nahore, oci vpredu)
        double hz0 = hip + 0.56, hf0 = lean * 1.1;
        limb(tv, tc, bw(0, hf0, hz0), bw(0, hf0, hz0 + 0.06), 0.05, 0.05, 0.05, 0.05, SKIN, SKIN);
        limb(tv, tc, bw(0, hf0, hz0 + 0.06), bw(0, hf0 + 0.01, hz0 + 0.13), 0.075, 0.095, 0.085, 0.1, SKIN, HAIR);
        limb(tv, tc, bw(0, hf0 + 0.01, hz0 + 0.13), bw(0, hf0 + 0.01, hz0 + 0.21), 0.095, 0.09, 0.1, 0.098, SKIN, HAIR);
        limb(tv, tc, bw(0, hf0 + 0.01, hz0 + 0.21), bw(0, hf0, hz0 + 0.26), 0.092, 0.04, 0.1, 0.045, HAIR, HAIR);
        for (int side = -1; side <= 1; side += 2) {
            double[] e0 = bw(side * 0.035 - 0.012, hf0 + 0.104, hz0 + 0.165), e1 = bw(side * 0.035 + 0.012, hf0 + 0.104, hz0 + 0.165), e2 = bw(side * 0.035, hf0 + 0.104, hz0 + 0.185);
            tv.add(new float[] { (float) e0[0], (float) e0[1], (float) e0[2], (float) e1[0], (float) e1[1], (float) e1[2], (float) e2[0], (float) e2[1], (float) e2[2] }); tc.add(0xFF1A1A1A); grp.add(100 + side);
        }
        PropModel m = new PropModel();
        m.v = new float[tv.size() * 9]; m.col = new int[tv.size()]; m.kind = new byte[tv.size()]; m.group = new int[tv.size()];
        for (int i = 0; i < tv.size(); i++) { System.arraycopy(tv.get(i), 0, m.v, i * 9, 9); m.col[i] = tc.get(i); m.group[i] = grp.get(i); }
        if (animAmp > 0 && joyId < 0 && walkPath == null) postInvalidateDelayed(30);   // dojit do klidu
        return m;
    }

    /**
     * Cast postavy: komoly elipticky kuzel z A do B (polomery vpravo rs, dopredu rf na obou koncich), s viky.
     * colBack = barva zadni poloviny (vlasy).
     */
    private void limb(List<float[]> tv, List<Integer> tc, double[] A, double[] B, double rsA, double rsB, double rfA, double rfB, int col, int colBack) {
        int n = 10;
        double ax = B[0] - A[0], ay = B[1] - A[1], az = B[2] - A[2], al = Math.sqrt(ax * ax + ay * ay + az * az);
        if (al < 1e-6) return;
        int gid = grp.isEmpty() ? 1 : grp.get(grp.size() - 1) + 1;
        ax /= al; ay /= al; az /= al;
        double d = frx * ax + fry * ay, rx_ = frx - d * ax, ry_ = fry - d * ay, rz_ = -d * az, rl = Math.sqrt(rx_ * rx_ + ry_ * ry_ + rz_ * rz_);   // vpravo kolmo na osu
        rx_ /= rl; ry_ /= rl; rz_ /= rl;
        double qx = ay * rz_ - az * ry_, qy = az * rx_ - ax * rz_, qz = ax * ry_ - ay * rx_;        // dopredu
        if (qx * fsx + qy * fsy < 0 && Math.abs(az) > 0.5) { qx = -qx; qy = -qy; qz = -qz; }
        float[][] pa = new float[n][], pb = new float[n][];
        for (int k = 0; k < n; k++) {
            double t = k * Math.PI * 2 / n, c = Math.cos(t), s = Math.sin(t);
            pa[k] = new float[] { (float) (A[0] + c * rsA * rx_ + s * rfA * qx), (float) (A[1] + c * rsA * ry_ + s * rfA * qy), (float) (A[2] + c * rsA * rz_ + s * rfA * qz) };
            pb[k] = new float[] { (float) (B[0] + c * rsB * rx_ + s * rfB * qx), (float) (B[1] + c * rsB * ry_ + s * rfB * qy), (float) (B[2] + c * rsB * rz_ + s * rfB * qz) };
        }
        for (int k = 0; k < n; k++) {
            int j = (k + 1) % n;
            double mid = Math.sin((k + 0.5) * Math.PI * 2 / n);
            int cc = mid < -0.2 ? colBack : col;
            tv.add(new float[] { pa[k][0], pa[k][1], pa[k][2], pa[j][0], pa[j][1], pa[j][2], pb[j][0], pb[j][1], pb[j][2] }); tc.add(cc);
            tv.add(new float[] { pa[k][0], pa[k][1], pa[k][2], pb[j][0], pb[j][1], pb[j][2], pb[k][0], pb[k][1], pb[k][2] }); tc.add(cc);
            tv.add(new float[] { (float) A[0], (float) A[1], (float) A[2], pa[j][0], pa[j][1], pa[j][2], pa[k][0], pa[k][1], pa[k][2] }); tc.add(col);
            tv.add(new float[] { (float) B[0], (float) B[1], (float) B[2], pb[k][0], pb[k][1], pb[k][2], pb[j][0], pb[j][1], pb[j][2] }); tc.add(colBack);
            for (int q = 0; q < 4; q++) grp.add(gid);
        }
    }

    boolean project(double x, double y, double z, float[] o) {
        int W = getWidth(), H = getHeight();
        double vx = x - ex, vy = y - ey, vz = z - ez;
        double f = vx * fx + vy * fy + vz * fz, r = vx * rx + vy * ry, u = vx * ux + vy * uy + vz * uz;
        if (mode == 0) { o[0] = (float) (W / 2 + r * scale); o[1] = (float) (H / 2 - u * scale); o[2] = (float) f; return true; }
        if (f < (mode == 2 ? 0.08 : 0.3)) return false;
        o[0] = (float) (W / 2 + F * r / f); o[1] = (float) (H / 2 - F * u / f); o[2] = (float) f;
        return true;
    }

    /** Obrazovka -> bod v rovine z (m modelu) nebo null. */
    double[] unproject(float sx, float sy, double z) {
        int W = getWidth(), H = getHeight();
        double ox, oy, oz, dx, dy, dz;
        if (mode == 0) {
            double a = (sx - W / 2) / scale, b = -(sy - H / 2) / scale;
            ox = ex + rx * a + ux * b; oy = ey + ry * a + uy * b; oz = ez + uz * b; dx = fx; dy = fy; dz = fz;
        } else {
            double a = (sx - W / 2) / F, b = -(sy - H / 2) / F;
            ox = ex; oy = ey; oz = ez; dx = fx + rx * a + ux * b; dy = fy + ry * a + uy * b; dz = fz + uz * b;
        }
        if (Math.abs(dz) < 1e-6) return null;
        double t = (z - oz) / dz;
        if (t < 0) return null;
        return new double[] { ox + dx * t, oy + dy * t };
    }

    // ------------------------------------------------------------ kresleni

    @Override
    protected void onDraw(Canvas c) {
        int W = getWidth(), H = getHeight();
        btn.clear(); act2.clear();
        pa.setColor(mode == 2 ? 0xFFAACBEA : 0xFF0B1015);
        pa.setShader(mode == 2 ? new LinearGradient(0, 0, 0, H, 0xFF7FB2E5, 0xFFDDE9F2, Shader.TileMode.CLAMP)
                : new LinearGradient(0, 0, 0, H, 0xFF0E1620, 0xFF05080B, Shader.TileMode.CLAMP));
        pa.setStyle(Paint.Style.FILL); c.drawRect(0, 0, W, H, pa); pa.setShader(null);
        setupCam(W, H);
        PropModel m = p.model;
        double fz0 = floorZ(), cut = cutZ();
        // podkladova mrizka v urovni patra
        pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(1); pa.setColor(0x22FFFFFF);
        float[] a = new float[3], b = new float[3];
        double gx0 = Math.floor(m.minX) - 3, gx1 = Math.ceil(m.maxX) + 3, gy0 = Math.floor(m.minY) - 3, gy1 = Math.ceil(m.maxY) + 3;
        if (mode != 2) {
            for (double gx = gx0; gx <= gx1; gx += 1) if (project(gx, gy0, fz0, a) && project(gx, gy1, fz0, b)) c.drawLine(a[0], a[1], b[0], b[1], pa);
            for (double gy = gy0; gy <= gy1; gy += 1) if (project(gx0, gy, fz0, a) && project(gx1, gy, fz0, b)) c.drawLine(a[0], a[1], b[0], b[1], pa);
        }
        // model
        double[] lv = lightModel();
        if (mode == 0) {
            rend.cutLines = true; rend.smooth = true;
            rend.edgeColor = 0x55263238;
            rend.draw(c, pa, pth, p.inner != null ? p.inner : m, proj, lv[0], lv[1], lv[2], cut, all ? Double.NaN : fz0, 1f, false);
        } else {                                                              // perspektiva: z-buffer (spravne kouty)
            boolean busy = joyId >= 0 || lookId >= 0 || walkPath != null;
            float s = (float) Math.min(1, Math.sqrt((busy ? pxCap * 0.55 : pxCap) / ((double) W * H)));
            zr.begin(W, H, s, true);
            zr.model(m, proj, lv[0], lv[1], lv[2], fx, fy, fz, cut, 0);
            PropModel gr = mode == 2 ? groundRing() : null;
            if (gr != null) zr.model(gr, proj, lv[0], lv[1], lv[2], fx, fy, fz, Double.NaN, 1 << 25);
            if (mode == 2 && walkCam != CAM_FIRST && Math.hypot(ex - cx, ey - cy) > 0.7) zr.model(avatar(), proj, lv[0], lv[1], lv[2], fx, fy, fz, Double.NaN, 1 << 24);
            zr.end(c, W, H, mode == 2 ? 0x99202020 : 0x77263238);
            if (zr.ms > 70) pxCap = Math.max(120000, pxCap * 0.85);                 // pomaly telefon: mene bodu
            else if (zr.ms < 25 && !busy) pxCap = Math.min(1500000, pxCap * 1.1);
        }
        // mistnosti patra (podlaha)
        List<PropModel.Room> rs = new ArrayList<PropModel.Room>();
        if (!all) for (PropModel.Room r : m.rooms) if (r.storey == storey) rs.add(r);
        boolean fills = mode != 2;
        int ri = 0;
        for (PropModel.Room r : rs) {
            pth.reset();
            boolean okp = true;
            for (int i = 0; i < r.x.length; i++) { if (!project(r.x[i], r.y[i], fz0 + 0.02, a)) { okp = false; break; } if (i == 0) pth.moveTo(a[0], a[1]); else pth.lineTo(a[0], a[1]); }
            if (!okp) continue;
            pth.close();
            pa.setStyle(Paint.Style.FILL); pa.setColor(ROOM_COL[ri++ % ROOM_COL.length]); if (fills) c.drawPath(pth, pa);
        }
        // popisky mistnosti
        tx.setTypeface(Typeface.DEFAULT_BOLD); tx.setTextSize(12 * d); tx.setShadowLayer(2 * d, 0, 0, Color.BLACK);
        for (PropModel.Room r : rs) {
            if (!project(r.cx, r.cy, fz0 + (mode == 2 ? 1.9 : 1.35), a)) continue;
            if (hidden(a)) continue;                                          // za stenou
            String s1 = r.name, s2 = (r.number.length() > 0 ? r.number + " · " : "") + (r.area > 0 ? String.format(Locale.US, "%.1f m²", r.area) : "");
            tx.setTextSize(12 * d); tx.setColor(Color.WHITE); tx.setTypeface(Typeface.DEFAULT_BOLD);
            c.drawText(s1, a[0] - tx.measureText(s1) / 2, a[1], tx);
            tx.setTextSize(10 * d); tx.setColor(0xFFB0BEC5); tx.setTypeface(Typeface.DEFAULT);
            c.drawText(s2, a[0] - tx.measureText(s2) / 2, a[1] + 13 * d, tx);
        }
        // cesta navigace
        if (path != null && pathStorey == storey && !all) {
            pth.reset();
            for (int i = 0; i + 1 < path.length; i += 2) { if (!project(path[i], path[i + 1], fz0 + 0.12, a)) continue; if (i == 0) pth.moveTo(a[0], a[1]); else pth.lineTo(a[0], a[1]); }
            pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(5 * d); pa.setColor(0xCC7C4DFF); pa.setStrokeCap(Paint.Cap.ROUND); pa.setStrokeJoin(Paint.Join.ROUND); c.drawPath(pth, pa);
            pa.setStrokeWidth(2 * d); pa.setColor(0xFFE1D5FF); c.drawPath(pth, pa);
        }
        if (!Double.isNaN(tgtX) && pathStorey == storey && !all && project(tgtX, tgtY, fz0 + 0.1, a)) {
            pa.setStyle(Paint.Style.FILL); pa.setColor(0xFFE53935); c.drawCircle(a[0], a[1], 7 * d, pa);
            pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(2 * d); pa.setColor(Color.WHITE); c.drawCircle(a[0], a[1], 7 * d, pa);
        }
        // body zajmu
        poiHit.clear(); poiObj.clear();
        for (Props.Poi q : p.pois) {
            if (q.storey != storey && !all) continue;
            if (!project(q.x, q.y, fz0 + 1.0, a)) continue;
            if (hidden(a)) continue;
            int col = poiCol(q.type);
            pa.setStyle(Paint.Style.FILL); pa.setColor(col); c.drawCircle(a[0], a[1], 11 * d, pa);
            pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(2 * d); pa.setColor(Color.WHITE); c.drawCircle(a[0], a[1], 11 * d, pa);
            String ic = q.type.length() > 0 ? q.type.substring(0, 1).toUpperCase(Locale.ROOT) : "•";
            tx.setTextSize(12 * d); tx.setTypeface(Typeface.DEFAULT_BOLD); tx.setColor(Color.WHITE);
            c.drawText(ic, a[0] - tx.measureText(ic) / 2, a[1] + 4.5f * d, tx);
            tx.setTextSize(11 * d); tx.setTypeface(Typeface.DEFAULT);
            c.drawText(q.name, a[0] + 15 * d, a[1] + 4 * d, tx);
            poiHit.add(new float[] { a[0], a[1] }); poiObj.add(q);
        }
        // roboty a drony
        long now = System.currentTimeMillis();
        for (Bot bt : bots.values()) {
            if (Double.isNaN(bt.x) || now - bt.at > 15000) continue;
            int bs = bt.hasSlam ? storeyOfSlam() : storey;
            if (bs != storey && !all) continue;
            if (!project(bt.x, bt.y, fz0 + 0.3, a)) continue;
            float rot = 0;
            if (!Double.isNaN(bt.hdg) && project(bt.x + Math.cos(Math.toRadians(bt.hdg)) * 0.6, bt.y + Math.sin(Math.toRadians(bt.hdg)) * 0.6, fz0 + 0.3, b))
                rot = (float) Math.toDegrees(Math.atan2(b[0] - a[0], -(b[1] - a[1])));
            c.save(); c.translate(a[0], a[1]);
            c.rotate(rot);
            pth.reset(); pth.moveTo(0, -16 * d); pth.lineTo(-10 * d, 10 * d); pth.lineTo(0, 5 * d); pth.lineTo(10 * d, 10 * d); pth.close();
            pa.setStyle(Paint.Style.FILL); pa.setColor(bt.hasSlam ? 0xFFFFB300 : 0xFF4FC3F7); c.drawPath(pth, pa);
            pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(1.5f * d); pa.setColor(Color.BLACK); c.drawPath(pth, pa);
            c.restore();
            tx.setTextSize(11.5f * d); tx.setTypeface(Typeface.DEFAULT_BOLD); tx.setColor(Color.WHITE);
            c.drawText(bt.name + " · " + bt.src, a[0] + 16 * d, a[1] - 8 * d, tx);
        }
        if (simOn) drawSim(c, fz0);
        drawUi(c, W, H);
    }

    /** Bod (obrazovka + hloubka) je zakryty modelem (jen perspektiva se z-bufferem). */
    private boolean hidden(float[] a) {
        if (mode == 0) return false;
        double dz = zr.depthAt(a[0], a[1]);
        return !Double.isNaN(dz) && a[2] > dz + 0.35;
    }

    private void drawSim(Canvas c, double fz0) {
        float[] a = new float[3], b = new float[3];
        // plan (useky na zobrazenem patre)
        pa.setStrokeCap(Paint.Cap.ROUND); pa.setStrokeJoin(Paint.Join.ROUND);
        for (int li = 0; li < sim.legs.size(); li++) {
            InteriorSim.Leg l = sim.legs.get(li);
            if (l.vertical) {
                if ((l.storey == storey || l.toStorey == storey) && project(l.pts[0], l.pts[1], fz0 + 0.1, a)) {
                    pa.setStyle(Paint.Style.FILL); pa.setColor(0xFF00BFA5); c.drawCircle(a[0], a[1], 9 * d, pa);
                    tx.setTextSize(11 * d); tx.setColor(Color.WHITE); tx.setTypeface(Typeface.DEFAULT_BOLD);
                    String sgn = l.toStorey > l.storey ? "↑" : "↓";
                    c.drawText(sgn, a[0] - tx.measureText(sgn) / 2, a[1] + 4 * d, tx);
                }
                continue;
            }
            if (l.storey != storey || all) continue;
            pth.reset();
            for (int i = 0; i + 1 < l.pts.length; i += 2) { if (!project(l.pts[i], l.pts[i + 1], fz0 + 0.1, a)) continue; if (i == 0) pth.moveTo(a[0], a[1]); else pth.lineTo(a[0], a[1]); }
            pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(4 * d); pa.setColor(li < sim.leg ? 0x5500BFA5 : 0xCC00BFA5); c.drawPath(pth, pa);
        }
        // start a cil
        if (!Double.isNaN(sim.gx) && sim.gStorey == storey && project(sim.gx, sim.gy, fz0 + 0.1, a)) {
            pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(3 * d); pa.setColor(0xFF00E5FF); c.drawCircle(a[0], a[1], 10 * d, pa); c.drawCircle(a[0], a[1], 4 * d, pa);
        }
        if (Double.isNaN(sim.x) || sim.storey != storey && !all) return;
        double vz = sim.vehicle == InteriorSim.DRONE ? sim.z : fz0 + 0.15;
        // lidar
        if (lidarOn && sim.lidar.length > 0 && project(sim.x, sim.y, vz, a)) {
            pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(1);
            for (int i = 0; i < sim.lidar.length; i++) {
                double ang = Math.toRadians(sim.hdg + i * 360.0 / sim.lidar.length), r = sim.lidar[i];
                if (!project(sim.x + Math.cos(ang) * r, sim.y + Math.sin(ang) * r, vz, b)) continue;
                pa.setColor(0x22FF5252); c.drawLine(a[0], a[1], b[0], b[1], pa);
                if (r < sim.lidarMax - 0.01) { pa.setStyle(Paint.Style.FILL); pa.setColor(0xFFFF5252); c.drawCircle(b[0], b[1], 2 * d, pa); pa.setStyle(Paint.Style.STROKE); }
            }
        }
        // vozidlo
        if (!project(sim.x, sim.y, vz, a)) return;
        float rot = 0;
        if (project(sim.x + Math.cos(Math.toRadians(sim.hdg)) * 0.6, sim.y + Math.sin(Math.toRadians(sim.hdg)) * 0.6, vz, b)) rot = (float) Math.toDegrees(Math.atan2(b[0] - a[0], -(b[1] - a[1])));
        float rr = (float) Math.max(9 * d, sim.radius * (mode == 0 ? scale : F / Math.max(1, dist)));
        c.save(); c.translate(a[0], a[1]); c.rotate(rot);
        if (sim.vehicle == InteriorSim.DRONE) {
            pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(3 * d); pa.setColor(0xFF263238);
            c.drawLine(-rr, -rr, rr, rr, pa); c.drawLine(-rr, rr, rr, -rr, pa);
            pa.setStyle(Paint.Style.FILL); pa.setColor(0xCC00BFA5);
            for (int k = 0; k < 4; k++) c.drawCircle((k % 2 == 0 ? -rr : rr), (k < 2 ? -rr : rr), rr * 0.55f, pa);
            pa.setColor(0xFFFFFFFF); c.drawCircle(0, 0, rr * 0.35f, pa);
        } else {
            pa.setStyle(Paint.Style.FILL); pa.setColor(0xFF00BFA5); c.drawCircle(0, 0, rr, pa);
            pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(2 * d); pa.setColor(Color.WHITE); c.drawCircle(0, 0, rr, pa);
        }
        pa.setStyle(Paint.Style.FILL); pa.setColor(Color.WHITE);
        pth.reset(); pth.moveTo(0, -rr - 7 * d); pth.lineTo(-5 * d, -rr + 1 * d); pth.lineTo(5 * d, -rr + 1 * d); pth.close(); c.drawPath(pth, pa);
        c.restore();
    }

    // ---- ovladani simulace
    void simToggle() {
        simOn = !simOn;
        if (!simOn) { sim.running = false; h.removeCallbacks(simTick); }
        else if (Double.isNaN(sim.x)) {                                   // start: robot (SLAM/GPS), jinak stred patra
            Bot b = null;
            for (Bot q : bots.values()) if (!Double.isNaN(q.x)) { b = q; break; }
            if (b != null) sim.place(storey, b.x, b.y); else pick = 1;
            sim.msg = b != null ? "Start na poloze " + b.name + " – zvol cíl (Cíl, nebo Seznam)" : "Klepni na místo startu";
            if (b != null) pick = 2;
        }
        invalidate();
    }

    /** Cil simulace (klepnuti, seznam, bod zajmu). */
    void simGoal(int st, double x, double y) {
        if (sim.plan(st, x, y)) { sim.running = true; simLast = 0; h.removeCallbacks(simTick); h.post(simTick); }
        pick = 0;
        invalidate();
    }

    private void simPlay() {
        if (sim.done || sim.legs.isEmpty()) { if (!Double.isNaN(sim.gx)) { sim.plan(sim.gStorey, sim.gx, sim.gy); } else { pick = 2; sim.msg = "Zvol cíl"; invalidate(); return; } }
        sim.running = !sim.running;
        if (sim.running) { simLast = 0; h.removeCallbacks(simTick); h.post(simTick); }
        invalidate();
    }

    private final List<float[]> poiHit = new ArrayList<float[]>();
    private final List<Props.Poi> poiObj = new ArrayList<Props.Poi>();

    private static final int[] ROOM_COL = { 0x2842A5F5, 0x2866BB6A, 0x28FFCA28, 0x28AB47BC, 0x2826C6DA, 0x28EF5350, 0x288D6E63, 0x28FF7043 };

    static int poiCol(String t) {
        switch (t) { case "zařízení": return 0xFF5E35B1; case "čidlo": return 0xFF00897B; case "kamera": return 0xFF3949AB; case "světlo": return 0xFFF9A825; case "zásuvka": return 0xFF6D4C41;
            case "nabíječka robota": return 0xFF2E7D32; case "Foxtrot": return 0xFFC62828; case "dveře": return 0xFF8D6E63; default: return 0xFF1E88E5; }
    }

    /** Svetlo (Slunce odpoledne) v souradnicich modelu. */
    private double[] lightModel() {
        double az = Math.toRadians(215 - p.yaw), el = Math.toRadians(40);
        return new double[] { Math.cos(el) * Math.sin(az), Math.cos(el) * Math.cos(az), Math.sin(el) };
    }

    private void drawUi(Canvas c, int W, int H) {
        PropModel m = p.model;
        float bh = 38 * d, gap = 6 * d, x = 8 * d, y = 8 * d;
        x = btn(c, x, y, bh, "◀ " + p.name, false, new Runnable() { public void run() { act.onBackPressed(); } }) + gap;
        x = btn(c, x, y, bh, "2,5D", mode == 0, new Runnable() { public void run() { mode = 0; invalidate(); } }) + gap;
        x = btn(c, x, y, bh, "3D", mode == 1, new Runnable() { public void run() { mode = 1; invalidate(); } }) + gap;
        x = btn(c, x, y, bh, "Procházet", mode == 2, new Runnable() { public void run() { enterWalk(); } }) + gap;
        for (int i = m.storeys.size() - 1; i >= 0; i--) {
            final int k = i;
            if (x + 80 * d > W) { x = 8 * d; y += bh + gap; }
            x = btn(c, x, y, bh, m.storeys.get(i).name, i == storey && !all, new Runnable() { public void run() { goStorey(k); } }) + gap;
        }
        if (x + 80 * d > W) { x = 8 * d; y += bh + gap; }
        x = btn(c, x, y, bh, "Celý dům", all, new Runnable() { public void run() { all = !all; invalidate(); } }) + gap;
        if (x + 100 * d > W) { x = 8 * d; y += bh + gap; }
        x = btn(c, x, y, bh, "Simulace", simOn, new Runnable() { public void run() { simToggle(); } }) + gap;
        // vpravo dole: otaceni, sklon, priblizeni, seznam
        float by = H - bh - 8 * d, bx = W - 8 * d;
        if (mode == 2) { by = walkPad(c, W, H, bh, gap); }
        String[] bl = mode == 2 ? new String[] { "Seznam", "Stop" } : new String[] { "+", "−", "↻", "↺", "Sklon", "Seznam", "Stop" };
        Runnable[] ba = mode == 2 ? new Runnable[] { new Runnable() { public void run() { act.listMenu(p); } }, new Runnable() { public void run() { stopRobot(); } } } : new Runnable[] {
                new Runnable() { public void run() { if (mode == 0) scale *= 1.3; else dist /= 1.3; invalidate(); } },
                new Runnable() { public void run() { if (mode == 0) scale /= 1.3; else dist *= 1.3; invalidate(); } },
                new Runnable() { public void run() { yaw = (yaw + 30) % 360; invalidate(); } },
                new Runnable() { public void run() { yaw = (yaw - 30 + 360) % 360; invalidate(); } },
                new Runnable() { public void run() { pitch = pitch >= 85 ? 35 : pitch + 15; invalidate(); } },
                new Runnable() { public void run() { act.listMenu(p); } },
                new Runnable() { public void run() { stopRobot(); } } };
        for (int i = 0; i < bl.length; i++) {
            tx.setTextSize(13 * d); tx.setTypeface(Typeface.DEFAULT_BOLD);
            float w = Math.max(bh, tx.measureText(bl[i]) + 22 * d);
            bx -= w;
            btnAt(c, new RectF(bx, by, bx + w, by + bh), bl[i], i == bl.length - 1, ba[i]);
            bx -= gap;
        }
        if (simOn) by = simPanel(c, W, by, bh, gap);
        // informace dole vlevo
        List<String> ln = new ArrayList<String>();
        ln.add(m.info);
        for (Bot bt : bots.values()) {
            if (Double.isNaN(bt.x)) continue;
            PropModel.Room r = p.roomAt(bt.x, bt.y, bt.hasSlam ? storeyOfSlam() : -1);
            ln.add(bt.name + ": " + (r != null ? r.name : "mimo místnosti") + " · " + bt.src);
        }
        if (!p.slamSet) ln.add("SLAM robota není navázaný na model – klepni, kde robot stojí › navázat");
        if (navMsg.length() > 0) ln.add(navMsg);
        tx.setTextSize(11.5f * d); tx.setTypeface(Typeface.DEFAULT); tx.setColor(0xFFCFD8DC);
        if (mode == 2) ln.remove(0);                                           // pri prochazeni bez technickych udaju modelu
        float ly = (mode == 2 ? Math.min(by, joyCy - joyR) : by) - 10 * d - (ln.size() - 1) * 15 * d;
        if (mode == 2 && !ln.isEmpty()) {
            float mw = 0; for (String q : ln) mw = Math.max(mw, tx.measureText(q));
            pa.setStyle(Paint.Style.FILL); pa.setColor(0xA0101820);
            c.drawRoundRect(new RectF(4 * d, ly - 15 * d, 16 * d + mw, ly + (ln.size() - 1) * 15 * d + 6 * d), 8 * d, 8 * d, pa);
        }
        for (String s : ln) { c.drawText(s, 10 * d, ly, tx); ly += 15 * d; }
    }

    // ------------------------------------------------------------ prochazeni (pohled chodce)

    double walkPitch = 8;
    private double[] walkPath;
    private int walkSeg;
    private final Runnable walkTick = new Runnable() { public void run() {
        if (walkPath == null) return;
        int n = walkPath.length / 2;
        if (walkSeg >= n) { walkPath = null; invalidate(); return; }
        double tx = walkPath[walkSeg * 2], ty = walkPath[walkSeg * 2 + 1], dx = tx - cx, dy = ty - cy, dd = Math.hypot(dx, dy);
        double step = 1.3 * 0.03;                                             // 1,3 m/s
        double want = (Math.toDegrees(Math.atan2(dx, dy)) + 360) % 360;      // azimut (yaw: 0 = +y)
        double e = ((want - yaw + 540) % 360) - 180;
        if (dd > 0.05) yaw = (yaw + Math.max(-6, Math.min(6, e)) + 360) % 360;
        double ox = cx, oy = cy;
        if (dd <= step) { moveBy(dx, dy); walkSeg++; } else moveBy(dx / dd * step, dy / dd * step);
        smoothFeet(0.03);
        if (Math.hypot(cx - ox, cy - oy) < 1e-4 && dd > 0.05) { walkPath = null; invalidate(); return; }   // stena v ceste
        invalidate();
        h.postDelayed(this, 30);
    } };

    /** Vstup do domu: na poloze robota, jinak do haly / predsine / nejvetsi mistnosti patra. */
    void enterWalk() {
        mode = 2; all = false; walkPitch = 8;
        double[] at = null;
        for (Bot b : bots.values()) if (!Double.isNaN(b.x) && p.inside(b.x, b.y)) at = new double[] { b.x, b.y };
        if (at == null) {
            PropModel.Room best = null;
            for (PropModel.Room r : p.model.rooms) {
                if (r.storey != storey) continue;
                String n = r.name.toLowerCase(Locale.ROOT);
                boolean hall = n.startsWith("hala") || n.startsWith("předsíň") || n.startsWith("zádveří") || n.startsWith("chodba");
                if (best == null || hall && !isHall(best) || hall == isHall(best) && r.area > best.area) best = r;
            }
            at = best != null && canStand(best.cx, best.cy) ? new double[] { best.cx, best.cy } : bestSpot();
        }
        cx = at[0]; cy = at[1];
        free();
        settle(floorZ() + 0.3);
        lookOpen();
        if (walkCam == CAM_FREE) { fcx = cx; fcy = cy; fcz = floorZ() + 1.6; }
        invalidate();
    }

    /** Nejvolnejsi misto patra uvnitr domu (nejdal od sten) – start u modelu bez mistnosti. */
    private double[] bestSpot() {
        PropModel m = p.model;
        double bx = (m.minX + m.maxX) / 2, by = (m.minY + m.maxY) / 2, bs = -1;
        for (double x = m.minX + 0.5; x < m.maxX; x += 0.4)
            for (double y = m.minY + 0.5; y < m.maxY; y += 0.4) {
                if (!p.inside(x, y) || p.blocked(storey, x, y)) continue;
                double r = 0.1;
                outer:
                while (r < 3) { for (int k = 0; k < 8; k++) { double a = k * Math.PI / 4; if (p.blocked(storey, x + Math.cos(a) * r, y + Math.sin(a) * r) || !p.inside(x + Math.cos(a) * r, y + Math.sin(a) * r)) break outer; } r += 0.1; }
                if (r > bs) { bs = r; bx = x; by = y; }
            }
        return new double[] { bx, by };
    }

    /** Natocit pohled tam, kam je nejvic volneho mista (ne do steny). */
    private void lookOpen() {
        double best = -1, by = yaw;
        for (int k = 0; k < 36; k++) {
            double a = Math.toRadians(k * 10), r = 0.2;
            while (r < 12 && !p.blocked(storey, cx + Math.sin(a) * r, cy + Math.cos(a) * r)) r += 0.1;
            if (r > best) { best = r; by = k * 10; }
        }
        yaw = by;
    }

    /** Vidi chodec na bod (zadna stena mezi nim a bodem v mrizce patra)? */
    private boolean visible(double x, double y) {
        double dx = x - cx, dy = y - cy, dd = Math.hypot(dx, dy);
        for (double r = 0.3; r < dd - 0.3; r += 0.1) if (p.blocked(storey, cx + dx / dd * r, cy + dy / dd * r)) return false;
        return true;
    }

    private static boolean isHall(PropModel.Room r) { String n = r.name.toLowerCase(Locale.ROOT); return n.startsWith("hala") || n.startsWith("předsíň") || n.startsWith("zádveří") || n.startsWith("chodba"); }

    /** Posun mimo stenu. */
    private void free() {
        for (double r = 0; r < 2 && p.blocked(storey, cx, cy); r += 0.05)
            for (int k = 0; k < 16; k++) { double a = k * Math.PI / 8; if (!p.blocked(storey, cx + Math.cos(a) * r, cy + Math.sin(a) * r)) { cx += Math.cos(a) * r; cy += Math.sin(a) * r; return; } }
    }

    /** Krok vpred (zaporny = vzad) ve smeru pohledu; stena zastavi. */
    void walkStep(double m) {
        double a = Math.toRadians(yaw);
        moveBy(Math.sin(a) * m, Math.cos(a) * m);
        invalidate();
    }

    /** Dojit na misto (cesta po patre). */
    void walkTo(double x, double y) {
        double[] pp = Props.path(p, storey, cx, cy, x, y, 0.2);
        if (pp == null) pp = new double[] { cx, cy, x, y };                     // bez cesty: primo (stena zastavi)
        walkPath = pp; walkSeg = 1;
        h.removeCallbacks(walkTick); h.post(walkTick);
    }

    /** Prechod do patra: v chuzi na schodiste ciloveho patra (nebo na stejne misto). */
    void goStorey(int k) {
        if (k == storey && !all) return;
        all = false;
        if (mode == 2) {
            PropModel.Room st = sim.stair(k);
            int old = storey;
            storey = k;
            if (st != null && sim.stair(old) != null && p.roomAt(cx, cy, old) == sim.stair(old)) { cx = st.cx; cy = st.cy; }
            else if (st != null) { cx = st.cx; cy = st.cy; }
            if (walkCam == CAM_FREE) { fcz = p.model.storeys.get(k).z + 1.6; invalidate(); return; }
            feet = Double.NaN;
            if (!canStand(cx, cy)) { double[] b = bestSpot(); if (st == null) { cx = b[0]; cy = b[1]; } }
            free();
            settle(p.model.storeys.get(k).z + 0.3);
            storey = k;
            lookOpen();
        } else storey = k;
        invalidate();
    }

    /** Ovladani chuze: joystick, prepinac kamery, schody / vyska volne kamery; vraci horni hranu spodni rady tlacitek. */
    private float walkPad(Canvas c, int W, int H, float bh, float gap) {
        // joystick vlevo dole
        joyR = 58 * d; joyCx = 14 * d + joyR; joyCy = H - 14 * d - joyR;
        pa.setStyle(Paint.Style.FILL); pa.setColor(0x66101820); c.drawCircle(joyCx, joyCy, joyR, pa);
        pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(1.5f * d); pa.setColor(0x9990CAF9); c.drawCircle(joyCx, joyCy, joyR, pa);
        tx.setTextSize(10 * d); tx.setTypeface(Typeface.DEFAULT_BOLD); tx.setColor(0x99FFFFFF);
        c.drawText("▲", joyCx - tx.measureText("▲") / 2, joyCy - joyR + 14 * d, tx);
        c.drawText("▼", joyCx - tx.measureText("▼") / 2, joyCy + joyR - 6 * d, tx);
        float kx = joyCx + (joyId >= 0 ? joyX : 0), ky = joyCy + (joyId >= 0 ? joyY : 0);
        pa.setStyle(Paint.Style.FILL); pa.setColor(joyId >= 0 ? 0xEE1565C0 : 0xCC37474F); c.drawCircle(kx, ky, joyR * 0.42f, pa);
        pa.setStyle(Paint.Style.STROKE); pa.setColor(0xFF90CAF9); c.drawCircle(kx, ky, joyR * 0.42f, pa);
        // prepinac kamery nad spodni radou vpravo
        float by = H - bh - 8 * d, row = by - bh - gap, bx = W - 8 * d;
        String[] cl = { "Volná", "3. osoba", "1. osoba" };
        final int[] cm = { CAM_FREE, CAM_THIRD, CAM_FIRST };
        for (int i = 0; i < cl.length; i++) {
            final int k = cm[i];
            tx.setTextSize(13 * d); tx.setTypeface(Typeface.DEFAULT_BOLD);
            float w = tx.measureText(cl[i]) + 22 * d;
            btnAt(c, new RectF(bx - w, row, bx, row + bh), cl[i], walkCam == k, new Runnable() { public void run() { setCam(k); } });
            bx -= w + gap;
        }
        // schody (chodec na schodisti) nebo vyska (volna kamera)
        float r2 = row - bh - gap; bx = W - 8 * d;
        PropModel.Room here = walkCam == CAM_FREE ? null : p.roomAt(cx, cy, storey);
        if (walkCam == CAM_FREE) {
            float w = 104 * d;
            btnAt(c, new RectF(bx - w, r2, bx, r2 + bh), "Nahoru ▲", true, new Runnable() { public void run() { fcz += 0.5; freeStorey(); invalidate(); } }); bx -= w + gap;
            btnAt(c, new RectF(bx - w, r2, bx, r2 + bh), "Dolů ▼", true, new Runnable() { public void run() { fcz -= 0.5; freeStorey(); invalidate(); } });
        } else {
            boolean onStair = here != null && here.name.toLowerCase(Locale.ROOT).startsWith("schodi");
            if (onStair || p.model.rooms.isEmpty()) {
                if (storey + 1 < p.model.storeys.size()) { float w = 120 * d; btnAt(c, new RectF(bx - w, r2, bx, r2 + bh), "Patro výš ▲", true, new Runnable() { public void run() { goStorey(storey + 1); } }); bx -= w + gap; }
                if (storey > 0) { float w = 120 * d; btnAt(c, new RectF(bx - w, r2, bx, r2 + bh), "Patro níž ▼", true, new Runnable() { public void run() { goStorey(storey - 1); } }); }
            }
        }
        // kde jsem
        tx.setTextSize(15 * d); tx.setTypeface(Typeface.DEFAULT_BOLD); tx.setColor(Color.WHITE);
        if (walkCam == CAM_FREE) here = p.roomAt(fcx, fcy, storey);
        boolean out = walkCam == CAM_FREE ? !p.inside(fcx, fcy) : !p.inside(cx, cy);
        String where = out ? "venku" : (here != null ? here.name : "chodba / mimo místnosti") + " · " + (p.model.storeys.isEmpty() ? "" : p.model.storeys.get(storey).name);
        if (!out && walkCam != CAM_FREE && !Double.isNaN(feet) && !p.model.storeys.isEmpty() && Math.abs(feet - p.model.storeys.get(storey).z) > 0.3) where += String.format(Locale.US, " · %+.1f m", feet - p.model.storeys.get(storey).z);
        float ty = 76 * d + (W < 700 * d ? 44 * d : 0);
        String hint = walkCam == CAM_FREE ? "joystick = let · táhni = rozhlédnout · Nahoru/Dolů = výška · bez kolizí"
                : "joystick = chůze · táhni = rozhlédnout · klepni na podlahu = dojít tam";
        float ww = tx.measureText(where);
        tx.setTextSize(11 * d); tx.setTypeface(Typeface.DEFAULT);
        float hw = Math.max(ww, tx.measureText(hint)) + 28 * d;
        pa.setStyle(Paint.Style.FILL); pa.setColor(0xB0101820);
        c.drawRoundRect(new RectF(W / 2f - hw / 2, ty - 20 * d, W / 2f + hw / 2, ty + 25 * d), 12 * d, 12 * d, pa);
        tx.setColor(0xFFCFD8DC);
        c.drawText(hint, W / 2f - tx.measureText(hint) / 2, ty + 17 * d, tx);
        tx.setTextSize(15 * d); tx.setTypeface(Typeface.DEFAULT_BOLD); tx.setColor(Color.WHITE);
        c.drawText(where, W / 2f - ww / 2, ty, tx);
        return by;
    }

    /** Prepnuti kamery; volna startuje z aktualniho pohledu. */
    void setCam(int k) {
        if (k == CAM_FREE && walkCam != CAM_FREE) {
            setupCam(getWidth(), getHeight());
            fcx = ex; fcy = ey; fcz = ez;
            walkerYaw = yaw;
        } else if (k != CAM_FREE && walkCam == CAM_FREE) {                    // zpet k chodci: tam, kde je volna kamera (je-li tam misto)
            double g = wk().ground(fcx, fcy, fcz - 1.3);
            if (!Double.isNaN(g) && !wk().wall(fcx, fcy, g)) { cx = fcx; cy = fcy; feet = feetVis = g; storey = storeyOf(g); }
        }
        walkCam = k;
        invalidate();
    }

    /** Volna kamera: patro podle vysky (rez nad nim). */
    private void freeStorey() {
        List<PropModel.Storey> ss = p.model.storeys;
        int k = 0;
        for (int i = 0; i < ss.size(); i++) if (fcz >= ss.get(i).z + 0.3) k = i;
        storey = k;
    }

    /** Muze chodec stat v bode (polomer 0,18 m bez steny)? */
    private boolean canStand(double x, double y) {
        double f = Double.isNaN(feet) ? floorZ() : feet;
        double g = wk().ground(x, y, f + 0.3);
        return !Double.isNaN(g) && !wk().wall(x, y, g);
    }

    /** Posun chodce o (dx, dy) m s klouzanim podel steny; uvizly chodec se muze pohnout kamkoli. */
    private void moveBy(double dx, double dy) {
        double l = Math.hypot(dx, dy);
        int n = Math.max(1, (int) Math.ceil(l / 0.04));
        double sx = dx / n, sy = dy / n;
        Walk w = wk();
        if (Double.isNaN(feet)) settle(floorZ() + 0.3);
        for (int i = 0; i < n; i++) {
            double g = w.stand(cx + sx, cy + sy, feet);
            if (!Double.isNaN(g)) { cx += sx; cy += sy; feet = g; continue; }
            boolean stuck = Double.isNaN(w.stand(cx, cy, feet));
            if (stuck) { double g2 = w.ground(cx + sx, cy + sy, feet); if (!Double.isNaN(g2)) { cx += sx; cy += sy; feet = g2; continue; } }
            g = w.stand(cx + sx, cy, feet);
            if (!Double.isNaN(g)) { cx += sx; feet = g; continue; }
            g = w.stand(cx, cy + sy, feet);
            if (!Double.isNaN(g)) { cy += sy; feet = g; continue; }
            break;
        }
        storey = storeyOf(feet);
    }

    /** Plynuly pohyb kamery po schodech. */
    private void smoothFeet(double dt) {
        if (Double.isNaN(feet)) return;
        feetVis += (feet - feetVis) * Math.min(1, dt * 12);
        if (Math.abs(feet - feetVis) < 0.005) feetVis = feet;
    }

    /** Pohyb joystickem (opakuje se, dokud je joystick drzeny). */
    private final Runnable moveTick = new Runnable() { public void run() {
        if (joyId < 0) { moveLast = 0; invalidate(); return; }
        long now = android.os.SystemClock.uptimeMillis();
        double dt = moveLast == 0 ? 0.03 : Math.min(0.1, (now - moveLast) / 1000.0);
        moveLast = now;
        double fw = -joyY / joyR, st = joyX / joyR;
        if (Math.abs(fw) < 0.12) fw = 0;
        if (Math.abs(st) < 0.12) st = 0;
        double a = Math.toRadians(yaw), sx = Math.sin(a), sy = Math.cos(a);
        if (walkCam == CAM_FREE) {
            double v = 2.5 * dt, th = Math.toRadians(walkPitch);
            fcx += (sx * Math.cos(th) * fw + sy * st) * v; fcy += (sy * Math.cos(th) * fw - sx * st) * v; fcz += -Math.sin(th) * fw * v;
            freeStorey();
        } else {
            double v = 1.4 * dt;
            moveBy((sx * fw + sy * st * 0.7) * v, (sy * fw - sx * st * 0.7) * v);
            smoothFeet(dt);
        }
        invalidate();
        h.postDelayed(this, 25);
    } };

    /** Panel simulace nad spodnimi tlacitky; vraci novou horni hranu. */
    private float simPanel(Canvas c, int W, float by, float bh, float gap) {
        String[] bl = { sim.vehicle == InteriorSim.ROBOT ? "Robot" : "Dron", pick == 1 ? "Start ◉" : "Start", pick == 2 ? "Cíl ◉" : "Cíl", sim.running ? "Pauza" : "Spustit",
                simSpeed + "×", lidarOn ? "Lidar ●" : "Lidar", follow ? "Sledovat ●" : "Sledovat", "Poslat robotu" };
        boolean[] on = { false, pick == 1, pick == 2, sim.running, simSpeed > 1, lidarOn, follow, false };
        Runnable[] ra = {
                new Runnable() { public void run() { sim.setVehicle(1 - sim.vehicle); if (!Double.isNaN(sim.x)) sim.place(sim.storey, sim.x, sim.y); invalidate(); } },
                new Runnable() { public void run() { pick = pick == 1 ? 0 : 1; invalidate(); } },
                new Runnable() { public void run() { pick = pick == 2 ? 0 : 2; invalidate(); } },
                new Runnable() { public void run() { simPlay(); } },
                new Runnable() { public void run() { simSpeed = simSpeed >= 4 ? 1 : simSpeed * 2; invalidate(); } },
                new Runnable() { public void run() { lidarOn = !lidarOn; invalidate(); } },
                new Runnable() { public void run() { follow = !follow; invalidate(); } },
                new Runnable() { public void run() { if (Double.isNaN(sim.gx)) act.toast("Nejdřív zvol cíl"); else navigate(sim.gStorey, sim.gx, sim.gy, "cíl simulace"); } } };
        // rozlozeni tlacitek do radku
        tx.setTextSize(13 * d); tx.setTypeface(Typeface.DEFAULT_BOLD);
        List<float[]> rows = new ArrayList<float[]>();
        float x = 0; int rowsN = 1;
        float[] wd = new float[bl.length];
        for (int i = 0; i < bl.length; i++) { wd[i] = Math.max(bh, tx.measureText(bl[i]) + 22 * d); if (x > 0 && x + wd[i] > W - 36 * d) { rowsN++; x = 0; } x += wd[i] + gap; }
        String route = sim.roomsVisited.isEmpty() ? "" : join(sim.roomsVisited);
        float ph = 12 * d + rowsN * (bh + gap) + 40 * d + (route.length() > 0 ? 16 * d : 0);
        RectF card = new RectF(8 * d, by - gap - ph, W - 8 * d, by - gap);
        pa.setStyle(Paint.Style.FILL); pa.setColor(0xE6101820); c.drawRoundRect(card, 14 * d, 14 * d, pa);
        pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(1.2f * d); pa.setColor(0x6600BFA5); c.drawRoundRect(card, 14 * d, 14 * d, pa);
        tx.setTextSize(12.5f * d); tx.setTypeface(Typeface.DEFAULT_BOLD); tx.setColor(0xFF80CBC4);
        c.drawText("Simulace pohybu v domě · " + (sim.vehicle == InteriorSim.ROBOT ? String.format(Locale.US, "robot %.1f m/s", sim.speedMax) : String.format(Locale.US, "dron %.1f m/s", sim.speedMax)), card.left + 12 * d, card.top + 20 * d, tx);
        tx.setTypeface(Typeface.DEFAULT); tx.setColor(0xFFE0E0E0); tx.setTextSize(12 * d);
        c.drawText(sim.msg, card.left + 12 * d, card.top + 37 * d, tx);
        if (route.length() > 0) { tx.setColor(0xFF90A4AE); tx.setTextSize(11 * d); c.drawText("Trasa: " + route, card.left + 12 * d, card.top + 53 * d, tx); }
        float yy = card.top + 40 * d + (route.length() > 0 ? 16 * d : 0) + 6 * d;
        x = card.left + 10 * d;
        for (int i = 0; i < bl.length; i++) {
            if (x > card.left + 10 * d && x + wd[i] > card.right - 10 * d) { x = card.left + 10 * d; yy += bh + gap; }
            btnAt(c, new RectF(x, yy, x + wd[i], yy + bh), bl[i], on[i], ra[i]);
            x += wd[i] + gap;
        }
        return card.top;
    }

    private static String join(List<String> l) { StringBuilder b = new StringBuilder(); for (String s : l) b.append(b.length() > 0 ? " → " : "").append(s); return b.toString(); }

    private float btn(Canvas c, float x, float y, float h, String s, boolean on, Runnable r) {
        tx.setTextSize(13 * d); tx.setTypeface(Typeface.DEFAULT_BOLD);
        float w = Math.max(h, tx.measureText(s) + 22 * d);
        btnAt(c, new RectF(x, y, x + w, y + h), s, on, r);
        return x + w;
    }

    private void btnAt(Canvas c, RectF r, String s, boolean on, Runnable a) {
        pa.setStyle(Paint.Style.FILL); pa.setColor(on ? 0xEE1565C0 : 0xCC101820); c.drawRoundRect(r, 10 * d, 10 * d, pa);
        pa.setStyle(Paint.Style.STROKE); pa.setStrokeWidth(1.2f * d); pa.setColor(on ? 0xFF90CAF9 : 0xFF37474F); c.drawRoundRect(r, 10 * d, 10 * d, pa);
        tx.setTextSize(13 * d); tx.setTypeface(Typeface.DEFAULT_BOLD); tx.setColor(Color.WHITE); tx.setShadowLayer(0, 0, 0, 0);
        c.drawText(s, r.centerX() - tx.measureText(s) / 2, r.centerY() + 4.5f * d, tx);
        tx.setShadowLayer(2 * d, 0, 0, Color.BLACK);
        btn.add(r); act2.add(a);
    }

    // ------------------------------------------------------------ dotyk

    private float lx0, ly0, downX, downY, pd0, pa0;
    private boolean moved, two;

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        if (mode == 2) return touchWalk(e);
        int act0 = e.getAction() & MotionEvent.ACTION_MASK;
        switch (act0) {
            case MotionEvent.ACTION_DOWN: downX = lx0 = e.getX(); downY = ly0 = e.getY(); moved = false; two = false; return true;
            case MotionEvent.ACTION_POINTER_DOWN:
                if (e.getPointerCount() >= 2) { two = true; pd0 = spread(e); pa0 = angle(e); }
                return true;
            case MotionEvent.ACTION_MOVE:
                if (two && e.getPointerCount() >= 2) {
                    float sp = spread(e), an = angle(e);
                    if (pd0 > 10) { double k = sp / pd0; if (mode == 0) scale = Math.max(3, Math.min(400, scale * k)); else dist = Math.max(3, Math.min(400, dist / k)); }
                    yaw = (yaw - (an - pa0) + 360) % 360;
                    pd0 = sp; pa0 = an; moved = true; invalidate();
                    return true;
                }
                float dx = e.getX() - lx0, dy = e.getY() - ly0;
                if (Math.hypot(e.getX() - downX, e.getY() - downY) > 10 * d) moved = true;
                if (moved && !two) {
                    if (mode == 2) {                                          // rozhlizeni
                        yaw = (yaw - dx * 0.25 + 360) % 360; walkPitch = Math.max(-40, Math.min(60, walkPitch + dy * 0.15));
                    } else if (mode == 0) {                                   // posun v rovine patra
                        double a = -dx / scale, b = dy / scale / Math.max(0.3, Math.sin(Math.toRadians(pitch)));
                        double hl = Math.max(1e-6, Math.hypot(fx, fy));
                        cx += rx * a + fx / hl * b; cy += ry * a + fy / hl * b;
                    } else { yaw = (yaw - dx * 0.3 + 360) % 360; pitch = Math.max(10, Math.min(85, pitch + dy * 0.2)); }
                    invalidate();
                }
                lx0 = e.getX(); ly0 = e.getY();
                return true;
            case MotionEvent.ACTION_UP:
                if (!moved && !two) tap(e.getX(), e.getY());
                return true;
        }
        return true;
    }

    /** Prochazeni: joystick (vlevo dole) + rozhlizeni tazenim, vice prstu zaroven; klepnuti = tlacitko / dojit. */
    private boolean touchWalk(MotionEvent e) {
        int a = e.getAction() & MotionEvent.ACTION_MASK, ix = e.getActionIndex(), pid = e.getPointerId(ix);
        switch (a) {
            case MotionEvent.ACTION_DOWN:
            case MotionEvent.ACTION_POINTER_DOWN: {
                float x = e.getX(ix), y = e.getY(ix);
                boolean onBtn = false;
                for (RectF r : btn) if (r.contains(x, y)) onBtn = true;
                if (!onBtn && joyId < 0 && Math.hypot(x - joyCx, y - joyCy) < joyR * 1.3) {
                    joyId = pid; joyX = 0; joyY = 0; walkPath = null; moveLast = 0;
                    setJoy(x, y);
                    h.removeCallbacks(moveTick); h.post(moveTick);
                } else if (lookId < 0) { lookId = pid; lookX = lookDownX = x; lookY = lookDownY = y; lookMoved = false; }
                invalidate();
                return true;
            }
            case MotionEvent.ACTION_MOVE:
                for (int i = 0; i < e.getPointerCount(); i++) {
                    int id = e.getPointerId(i);
                    float x = e.getX(i), y = e.getY(i);
                    if (id == joyId) setJoy(x, y);
                    else if (id == lookId) {
                        if (Math.hypot(x - lookDownX, y - lookDownY) > 10 * d) lookMoved = true;
                        if (lookMoved) {
                            yaw = (yaw + (x - lookX) * 0.25 + 360) % 360;              // tah doprava = pohled doprava
                            walkPitch = Math.max(-60, Math.min(70, walkPitch + (y - lookY) * 0.15));
                        }
                        lookX = x; lookY = y;
                    }
                }
                invalidate();
                return true;
            case MotionEvent.ACTION_UP:
            case MotionEvent.ACTION_POINTER_UP:
            case MotionEvent.ACTION_CANCEL:
                if (a == MotionEvent.ACTION_CANCEL) { joyId = -1; lookId = -1; invalidate(); return true; }
                if (pid == joyId) { joyId = -1; joyX = joyY = 0; }
                else if (pid == lookId) { lookId = -1; if (!lookMoved) tap(e.getX(ix), e.getY(ix)); }
                if (a == MotionEvent.ACTION_UP) { joyId = -1; lookId = -1; }
                invalidate();
                return true;
        }
        return true;
    }

    private void setJoy(float x, float y) {
        float dx = x - joyCx, dy = y - joyCy, l = (float) Math.hypot(dx, dy);
        if (l > joyR) { dx *= joyR / l; dy *= joyR / l; }
        joyX = dx; joyY = dy;
    }

    /** Klepnuti pri prochazeni: bod na plose z hloubky obrazu – podlaha = dojit tam, stena = dojit k ni. */
    private double[] walkTarget(float sx, float sy) {
        double f = zr.depthAt(sx, sy);
        if (Double.isNaN(f)) return unproject(sx, sy, fz());
        int W = getWidth(), H = getHeight();
        double r = (sx - W / 2) * f / F, u = -(sy - H / 2) * f / F;
        double x = ex + rx * r + ux * u + fx * f, y = ey + ry * r + uy * u + fy * f, z = ez + uz * u + fz * f;
        if (z > fz() + Walk.STEP) {                                             // stena / nabytek: kousek pred ni
            double hx = x - cx, hy = y - cy, hl = Math.hypot(hx, hy);
            if (hl < 0.5) return null;
            x = cx + hx / hl * (hl - 0.4); y = cy + hy / hl * (hl - 0.4);
        }
        return new double[] { x, y };
    }

    private static float spread(MotionEvent e) { return (float) Math.hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1)); }
    private static float angle(MotionEvent e) { return (float) Math.toDegrees(Math.atan2(e.getY(1) - e.getY(0), e.getX(1) - e.getX(0))); }

    private void tap(float x, float y) {
        for (int i = btn.size() - 1; i >= 0; i--) if (btn.get(i).contains(x, y)) { act2.get(i).run(); return; }
        for (int i = 0; i < poiHit.size(); i++) if (Math.hypot(poiHit.get(i)[0] - x, poiHit.get(i)[1] - y) < 18 * d) { act.poiMenu(p, poiObj.get(i)); return; }
        if (mode == 2 && walkCam == CAM_FREE && !simOn) return;
        double[] g = mode == 2 ? walkTarget(x, y) : unproject(x, y, floorZ());
        if (g == null) return;
        if (mode == 2 && !simOn) { walkTo(g[0], g[1]); return; }
        if (simOn && pick == 1) { sim.place(storey, g[0], g[1]); pick = 2; sim.msg = "Start nastaven – klepni na cíl"; invalidate(); return; }
        if (simOn && pick == 2) { simGoal(storey, g[0], g[1]); return; }
        act.tapMenu(p, storey, g[0], g[1]);
    }

    void focusRoom(PropModel.Room r) { if (r.storey >= 0) { storey = r.storey; all = false; } cx = r.cx; cy = r.cy; invalidate(); }

    void focus(int st, double x, double y) { storey = st; all = false; cx = x; cy = y; invalidate(); }

    // ------------------------------------------------------------ roboty

    private int storeyOfSlam() { return p.slamStorey >= 0 ? p.slamStorey : storey; }

    private final Runnable poll = new Runnable() { public void run() {
        for (int i = 0; i < urls.length; i++) {
            final String u = urls[i], nm = names[i];
            Bot b0 = bots.get(u);
            if (b0 == null) { b0 = new Bot(); b0.url = u; b0.name = nm; bots.put(u, b0); }
            final Bot b = b0;
            api.getFrom(u, "/api/slam", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                b.slam = o;
                JSONObject ps = o != null ? o.optJSONObject("pose") : null;
                b.hasSlam = p.slamSet && ps != null && o.optBoolean("running", true) && o.optLong("scans", 0) > 0;
                if (b.hasSlam) {
                    double[] mm = p.slamToModel(ps.optDouble("x"), ps.optDouble("y"));
                    b.x = mm[0]; b.y = mm[1];
                    b.hdg = 90 - ps.optDouble("th") + p.slamRot;             // azimut SLAM (od +y po smeru hodin) -> matematicky uhel v modelu
                    b.src = "SLAM"; b.at = System.currentTimeMillis();
                    JSONObject nav = o.optJSONObject("nav");
                    if (nav != null && nav.optString("state", "").length() > 0) navMsg = b.name + " – navigace: " + nav.optString("state") + (nav.has("msg") ? " · " + nav.optString("msg") : "");
                }
                invalidate();
            } });
            api.getFrom(u, "/api/status", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                if (o == null || b.hasSlam) return;
                JSONObject g = o.optJSONObject("gps");
                if (g != null && g.optBoolean("fix") && p.placed()) {
                    double[] mm = p.fromLL(g.optDouble("lat"), g.optDouble("lon"));
                    b.x = mm[0]; b.y = mm[1]; b.alt = g.optDouble("altMsl", Double.NaN);
                    JSONObject imu = o.optJSONObject("imu");
                    b.hdg = imu != null && imu.has("heading") ? 90 - imu.optDouble("heading") + p.yaw : Double.NaN;
                    b.src = String.format(Locale.US, "GPS ±%.0f m", g.optDouble("acc", 0));
                    b.at = System.currentTimeMillis();
                    invalidate();
                }
            } });
        }
        h.postDelayed(this, 1000);
    } };

    /** Robot se SLAM stoji v (x, y) modelu: navazat jeho mapu (smer dodat). */
    void anchorSlam(final int st, final double x, final double y) {
        Bot b = slamBot();
        if (b == null || b.slam == null || b.slam.optJSONObject("pose") == null) { act.toast("Žádný robot neposílá SLAM (spusť SLAM v modulu)"); return; }
        final JSONObject ps = b.slam.optJSONObject("pose");
        final String[] dirs = { "na sever", "na východ", "na jih", "na západ" };
        new android.app.AlertDialog.Builder(getContext()).setTitle("Kam se robot teď dívá?").setItems(cz.maros.phonemodule.compat.Look.items(dirs), new android.content.DialogInterface.OnClickListener() {
            public void onClick(android.content.DialogInterface dd, int w) {
                double bearing = w * 90;                                         // svetova azimut
                double alpha = 90 - bearing + p.yaw;                             // matematicky uhel v modelu
                p.slamRot = alpha - (90 - ps.optDouble("th"));               // SLAM: th je azimut od +y po smeru hodin
                double a = Math.toRadians(p.slamRot), c = Math.cos(a), s = Math.sin(a), sx = ps.optDouble("x"), sy = ps.optDouble("y");
                p.slamOx = x - (sx * c - sy * s); p.slamOy = y - (sx * s + sy * c);
                p.slamStorey = st; p.slamSet = true;
                PropertyActivity.store.save(p);
                act.toast("SLAM navázán na model (" + p.model.storeys.get(Math.max(0, Math.min(p.model.storeys.size() - 1, st))).name + ")");
                invalidate();
            }
        }).show();
    }

    private Bot slamBot() {
        for (Bot b : bots.values()) if (b.slam != null && b.slam.optLong("scans", 0) > 0) return b;
        for (Bot b : bots.values()) if (b.slam != null) return b;
        return null;
    }

    /** Navigace na misto: cesta A* po patre (nahled) a cil do navigatoru modulu (SLAM). */
    void navigate(int st, double x, double y, String what) {
        tgtX = x; tgtY = y; pathStorey = st;
        Bot b = null;
        for (Bot q : bots.values()) if (!Double.isNaN(q.x)) { b = q; break; }
        if (b != null) {
            path = Props.path(p, st, b.x, b.y, x, y, 0.25);
            navMsg = path == null ? "Cesta k cíli " + what + " nenalezena (zavřené dveře? jiné patro?)" : String.format(Locale.US, "Cesta k %s: %.1f m", what, len(path));
        } else navMsg = "Cíl " + what + " – poloha robota zatím neznámá";
        if (b != null && b.hasSlam && p.slamSet) {
            double[] s = p.modelToSlam(x, y);
            java.util.Map<String, String> q = new java.util.LinkedHashMap<String, String>();
            q.put("goto", String.format(Locale.US, "%.2f,%.2f", s[0], s[1]));
            api.postTo(b.url, "/api/nav", q);
            navMsg += " · cíl odeslán robotu " + b.name;
        } else if (b != null) navMsg += " · robot nemá navázaný SLAM – jen náhled cesty";
        invalidate();
    }

    void stopRobot() {
        for (Bot b : bots.values()) { java.util.Map<String, String> q = new java.util.LinkedHashMap<String, String>(); q.put("stop", "1"); api.postTo(b.url, "/api/nav", q); }
        path = null; tgtX = Double.NaN; navMsg = "Navigace zastavena";
        invalidate();
    }

    private static double len(double[] pp) { double l = 0; for (int i = 2; i + 1 < pp.length; i += 2) l += Math.hypot(pp[i] - pp[i - 2], pp[i + 1] - pp[i - 1]); return l; }
}
