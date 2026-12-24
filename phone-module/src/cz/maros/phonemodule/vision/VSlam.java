package cz.maros.phonemodule.vision;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;

/**
 * Opticka odometrie a vizualni SLAM pro robota / dron s jednou kamerou se znamou montazi (CamModel):
 *  - ODOMETRIE: body obrazu pod horizontem se promitnou na zem (vyska kamery dava meritko v metrech), sparuji se s predchozim
 *    snimkem a RANSAC najde tuhy pohyb robota (posun + otoceni). Volitelne se otoceni spoji s kurzem IMU.
 *  - 3D SKEN: body nad zemi (steny, predmety) se sleduji pres vice snimku a z pohybu kamery se trianguluji (stred nejblizsich bodu paprsku).
 *  - VIZUALNI SLAM: klicove snimky (poloha + body na zemi s deskriptory) po 25 cm / 12 deg; novy klicovy snimek se porovna se starsimi
 *    v okoli - kdyz sedi (uzavreni smycky), chyba se rozlozi zpet po trajektorii. Pri ztrate se robot znovu najde podle vsech klicovych snimku.
 *  - MAPA PROSTORU: body na zemi a 3D body ve voxelech 10 cm; prekazky = 3D body ve vysce 0,1 - 2 m.
 * Ciste Java, testovano na PC syntetickou scenou (tests VisionTest).
 */
public final class VSlam {

    public static final class Pose { public double e, n, hdg; public long t; Pose(double e, double n, double h, long t) { this.e = e; this.n = n; this.hdg = h; this.t = t; } }

    public static final class Kf {
        public int id; public double e, n, hdg;
        final float[] gf, gl; final long[][] d;          // body na zemi (vpred, vlevo) a deskriptory
        Kf(int id, double e, double n, double h, List<Features.Kp> kps) {
            this.id = id; this.e = e; this.n = n; this.hdg = h;
            int c = 0; for (Features.Kp k : kps) if (!Float.isNaN(k.gx)) c++;
            c = Math.min(c, 200);
            gf = new float[c]; gl = new float[c]; d = new long[c][];
            int i = 0; for (Features.Kp k : kps) { if (Float.isNaN(k.gx) || i >= c) continue; gf[i] = k.gx; gl[i] = k.gy; d[i] = k.d.clone(); i++; }
        }
        public int size() { return gf.length; }
        public double[] world(int i) { return toWorld(e, n, hdg, gf[i], gl[i]); }
    }

    public static final class P3 { public float e, n, u; public int rgb, kf; }

    static final class Track { float u, v; double e, n, hdg; int rgb, count; boolean done; }

    // ---- nastaveni
    public final CamModel cam = new CamModel();
    public int fastT = 18;
    public double kfDist = 0.25, kfAngle = 12, loopRadius = 3.0, maxGroundM = 6.0;
    public boolean imuFuse = true, do3d = true, doSlam = true;
    public double imuWeight = 0.7;

    // ---- stav
    public double e, n, hdg;                                // poloha robota
    public final List<Pose> path = new ArrayList<Pose>();
    public final List<Kf> kfs = new ArrayList<Kf>();
    public final List<P3> pts = new ArrayList<P3>();
    public final Map<Long, Integer> voxels = new HashMap<Long, Integer>();
    public List<Features.Kp> cur = new ArrayList<Features.Kp>(), prev;
    public int[] matchPrev = new int[0];                    // index paru v prev pro kazdy bod cur (-1)
    public boolean[] inlier = new boolean[0];
    public int lastInliers, lostFrames, loops, relocs, frames, still;
    public double lastRms, dist;
    public String state = "start";
    private Double lastImu;
    private int nextTrack = 1;
    private final Map<Integer, Track> tracks = new HashMap<Integer, Track>();
    private final Random rnd = new Random(7);
    private Kf lastKf;
    private int relocIdx;

    public void reset() {
        e = n = hdg = 0; path.clear(); kfs.clear(); pts.clear(); voxels.clear(); cur = new ArrayList<Features.Kp>(); prev = null;
        lastInliers = lostFrames = loops = relocs = frames = 0; dist = 0; lastImu = null; tracks.clear(); lastKf = null; state = "start";
    }

    /** Nastav polohu (napr. po relokalizaci); dosavadni mapa zustane, kde je. */
    public void setPose(double e, double n, double hdg) { this.e = e; this.n = n; this.hdg = hdg; }

    /**
     * Prevede celou mapu (trajektorie, klicove snimky, 3D body) do jinych souradnic tak, aby aktualni poloha byla (e2, n2, hdg2) -
     * napr. do souradnic lidaroveho SLAM modulu. Na rozdil od setPose trasa neskoci.
     */
    public void align(double e2, double n2, double hdg2) {
        double dh = wrap180(hdg2 - hdg), r = Math.toRadians(-dh), c = Math.cos(r), s = Math.sin(r);   // azimut + = po smeru hodin = otoceni -dh v (E,N)
        double e0 = e, n0 = n;
        for (Pose p : path) { double x = p.e - e0, y = p.n - n0; p.e = e2 + c * x - s * y; p.n = n2 + s * x + c * y; p.hdg = (p.hdg + dh + 360) % 360; }
        for (Kf k : kfs) { double x = k.e - e0, y = k.n - n0; k.e = e2 + c * x - s * y; k.n = n2 + s * x + c * y; k.hdg = (k.hdg + dh + 360) % 360; }
        for (P3 q : pts) { double x = q.e - e0, y = q.n - n0; q.e = (float) (e2 + c * x - s * y); q.n = (float) (n2 + s * x + c * y); }
        voxels.clear(); for (P3 q : pts) voxel(q.e, q.n, q.u);
        e = e2; n = n2; hdg = (hdg2 + 360) % 360;
    }

    static double[] toWorld(double e, double n, double hdg, double f, double l) {
        double h = Math.toRadians(hdg), s = Math.sin(h), c = Math.cos(h);
        return new double[] { e + f * s - l * c, n + f * c + l * s };            // vpred = (sin, cos), vlevo = (-cos, sin)
    }

    public static double wrap180(double a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }

    /** Zpracuj snimek. imuHdg = kurz z IMU robota (azimut) nebo null. */
    public void process(Img im, long tMs, Double imuHdg) {
        frames++;
        if (cam.w != im.w || cam.h != im.h) cam.set(im.w, im.h);
        List<Features.Kp> kps = Features.detect(im, fastT, 32, 8);
        double hv = cam.horizonV() + 4;
        for (Features.Kp k : kps) {
            if (k.y <= hv) continue;
            double[] g = cam.ground(k.x, k.y, maxGroundM);
            if (g != null) { k.gx = (float) g[0]; k.gy = (float) g[1]; }
        }
        prev = cur; cur = kps;
        matchPrev = new int[kps.size()]; java.util.Arrays.fill(matchPrev, -1);
        inlier = new boolean[kps.size()];
        if (prev.isEmpty()) { addPose(tMs); maybeKeyframe(true); lastImu = imuHdg; state = "inicializace"; return; }
        int[] m = Features.match(kps, prev, 64, 0.85f, null, Math.max(40, im.w / 5));
        matchPrev = m;
        // tuhy pohyb z bodu na zemi
        List<Integer> idx = new ArrayList<Integer>();
        for (int i = 0; i < kps.size(); i++) if (m[i] >= 0 && !Float.isNaN(kps.get(i).gx) && !Float.isNaN(prev.get(m[i]).gx)) idx.add(i);
        double[] ax = new double[idx.size()], ay = new double[idx.size()], bx = new double[idx.size()], by = new double[idx.size()];
        for (int k = 0; k < idx.size(); k++) { Features.Kp c = kps.get(idx.get(k)), p = prev.get(m[idx.get(k)]); ax[k] = c.gx; ay[k] = c.gy; bx[k] = p.gx; by[k] = p.gy; }
        Rigid2 r = Rigid2.ransac(ax, ay, bx, by, 0.05, 120, 8, rnd);
        for (int i = 0; i < kps.size(); i++) if (m[i] >= 0) { Features.Kp p = prev.get(m[i]); kps.get(i).track = p.track; }
        if (r != null && Math.hypot(r.tx, r.ty) < 1.0 && Math.abs(r.phi) < Math.toRadians(45)) {
            for (int k = 0; k < idx.size(); k++) inlier[idx.get(k)] = r.mask[k];
            // mrtve pasmo: pohyb pod sumem mereni (robot stoji) se nescita - jinak by poloha pomalu ujizdela
            double noise = Math.max(0.0015, r.rms / Math.sqrt(Math.max(1, r.inliers)) * 2);
            if (Math.hypot(r.tx, r.ty) < noise && Math.abs(r.phi) < Math.toRadians(0.15)) { r.tx = 0; r.ty = 0; r.phi = 0; still++; } else still = 0;
            double dYawAz = -Math.toDegrees(r.phi);
            if (imuFuse && imuHdg != null && lastImu != null) dYawAz = (1 - imuWeight) * dYawAz + imuWeight * wrap180(imuHdg - lastImu);
            double h = Math.toRadians(hdg), s = Math.sin(h), c = Math.cos(h);
            e += r.tx * s - r.ty * c; n += r.tx * c + r.ty * s;
            hdg = (hdg + dYawAz + 360) % 360;
            dist += Math.hypot(r.tx, r.ty);
            lastInliers = r.inliers; lastRms = r.rms; lostFrames = 0; state = "sleduje";
        } else {
            lastInliers = r == null ? 0 : r.inliers; lostFrames++;
            if (imuHdg != null && lastImu != null) hdg = (hdg + wrap180(imuHdg - lastImu) + 360) % 360;
            state = lostFrames > 5 ? "ztraceno" : "slabé body";
            if (lostFrames > 5 && doSlam && kfs.size() > 3) relocalize(kps);
        }
        lastImu = imuHdg;
        for (Features.Kp k : kps) if (k.track < 0) k.track = nextTrack++;
        tracks(im, kps);
        addPose(tMs);
        maybeKeyframe(false);
    }

    void addPose(long t) {
        path.add(new Pose(e, n, hdg, t));
        if (path.size() > 20000) path.subList(0, 5000).clear();
    }

    // ------------------------------------------------------------ 3D body z pohybu
    void tracks(Img im, List<Features.Kp> kps) {
        if (!do3d) return;
        Map<Integer, Track> live = new HashMap<Integer, Track>();
        for (int i = 0; i < kps.size(); i++) {
            Features.Kp k = kps.get(i);
            Track t = tracks.get(k.track);
            if (t == null) {
                t = new Track(); t.u = k.x; t.v = k.y; t.e = e; t.n = n; t.hdg = hdg; t.rgb = im.rgb != null ? im.rgb[(int) k.y * im.w + (int) k.x] : 0xFF808080;
            } else if (!t.done && !(inlier.length > i && inlier[i])) {
                t.count++;
                double base = Math.hypot(e - t.e, n - t.n);
                if (base >= 0.12 && t.count >= 3) triangulate(t, k, i);
            }
            live.put(k.track, t);
        }
        tracks.clear(); tracks.putAll(live);
    }

    void triangulate(Track t, Features.Kp k, int i) {
        double[] a = cam.worldRay(t.u, t.v, t.e, t.n, t.hdg), b = cam.worldRay(k.x, k.y, e, n, hdg);
        double[] p = midpoint(a, b);
        if (p == null) return;
        double[] pr = cam.projectWorld(p[0], p[1], p[2], e, n, hdg);
        if (pr == null || Math.hypot(pr[0] - k.x, pr[1] - k.y) > 3) return;
        double d = Math.hypot(p[0] - e, p[1] - n);
        if (d < 0.25 || d > 12 || p[2] < -0.3 || p[2] > 4) return;
        t.done = true;
        if (pts.size() >= 30000) return;
        P3 q = new P3(); q.e = (float) p[0]; q.n = (float) p[1]; q.u = (float) p[2]; q.rgb = t.rgb; q.kf = lastKf != null ? lastKf.id : 0;
        pts.add(q);
        voxel(p[0], p[1], p[2]);
    }

    /** Stred nejkratsi spojnice dvou paprsku {ox,oy,oz,dx,dy,dz}; null pri malem uhlu nebo bodu za kamerou. */
    static double[] midpoint(double[] a, double[] b) {
        double[] u = { a[3], a[4], a[5] }, v = { b[3], b[4], b[5] }, w = { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
        double A = dot(u, u), B = dot(u, v), C = dot(v, v), D = dot(u, w), E = dot(v, w), den = A * C - B * B;
        if (den < 1e-9) return null;
        double cosang = B / Math.sqrt(A * C);
        if (cosang > Math.cos(Math.toRadians(1.5))) return null;               // maly paralaxni uhel = nepresne
        double s = (B * E - C * D) / den, tt = (A * E - B * D) / den;
        if (s <= 0 || tt <= 0) return null;
        return new double[] { (a[0] + s * u[0] + b[0] + tt * v[0]) / 2, (a[1] + s * u[1] + b[1] + tt * v[1]) / 2, (a[2] + s * u[2] + b[2] + tt * v[2]) / 2 };
    }

    static double dot(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

    void voxel(double e, double n, double u) {
        long k = ((long) Math.floor(e / 0.1) & 0x1FFFFF) | (((long) Math.floor(n / 0.1) & 0x1FFFFF) << 21) | (((long) Math.floor(u / 0.1) & 0x1FFFFF) << 42);
        Integer c = voxels.get(k); voxels.put(k, c == null ? 1 : c + 1);
    }

    // ------------------------------------------------------------ klicove snimky, smycky, relokalizace
    void maybeKeyframe(boolean force) {
        if (!doSlam) return;
        if (!force && lastKf != null && Math.hypot(e - lastKf.e, n - lastKf.n) < kfDist && Math.abs(wrap180(hdg - lastKf.hdg)) < kfAngle) return;
        Kf k = new Kf(kfs.size(), e, n, hdg, cur);
        if (k.size() < 10 && !force) return;
        kfs.add(k); lastKf = k;
        if (kfs.size() > 600) kfs.remove(0);
        if (kfs.size() > 10) closeLoop(k);
    }

    /** Relativni poloha kf b vuci a podle paru bodu na zemi; vraci {inliers, tx, ty, phi} nebo null. */
    Rigid2 relate(Kf a, Kf b, int minIn) {
        List<double[]> pr = new ArrayList<double[]>();
        for (int i = 0; i < a.size(); i++) {
            int b1 = -1, d1 = 999, d2 = 999;
            for (int j = 0; j < b.size(); j++) { int d = Features.hamming(a.d[i], b.d[j]); if (d < d1) { d2 = d1; d1 = d; b1 = j; } else if (d < d2) d2 = d; }
            if (b1 >= 0 && d1 <= 56 && d1 < 0.8 * d2) pr.add(new double[] { a.gf[i], a.gl[i], b.gf[b1], b.gl[b1] });
        }
        double[] ax = new double[pr.size()], ay = new double[pr.size()], bx = new double[pr.size()], by = new double[pr.size()];
        for (int i = 0; i < pr.size(); i++) { ax[i] = pr.get(i)[0]; ay[i] = pr.get(i)[1]; bx[i] = pr.get(i)[2]; by[i] = pr.get(i)[3]; }
        return Rigid2.ransac(ax, ay, bx, by, 0.08, 200, minIn, rnd);
    }

    /** Rychle predbezne skore podobnosti dvou kf: pocet z az 24 vzorovych deskriptoru a, ktere maji v b souseda do 48 bitu. */
    static int quickScore(Kf a, Kf b) {
        int n = a.size(), step = Math.max(1, n / 24), c = 0;
        for (int i = 0; i < n; i += step) { for (int j = 0; j < b.size(); j++) if (Features.hamming(a.d[i], b.d[j]) <= 48) { c++; break; } }
        return c;
    }

    /** Kde je robot podle stareho kf: pozice cur v ramci kf (vpred tx, vlevo ty, otoceni phi). */
    static double[] poseFrom(Kf old, Rigid2 r) {
        double[] p = toWorld(old.e, old.n, old.hdg, r.tx, r.ty);
        return new double[] { p[0], p[1], (old.hdg - Math.toDegrees(r.phi) + 360) % 360 };
    }

    void closeLoop(Kf k) {
        // kandidati podle vzhledu (ne podle odhadu polohy - ten muze byt po driftu nebo prenesu robota spatne):
        // rychle skore = kolik ze 24 vzorovych deskriptoru ma v kf blizkeho souseda; plna shoda RANSAC jen u 6 nejlepsich
        List<double[]> sc = new ArrayList<double[]>();
        for (int i = 0; i < kfs.size() - 10; i++) sc.add(new double[] { quickScore(k, kfs.get(i)), i });
        java.util.Collections.sort(sc, new java.util.Comparator<double[]>() { public int compare(double[] a, double[] b) { return Double.compare(b[0], a[0]); } });
        Kf best = null; Rigid2 br = null;
        for (int j = 0; j < sc.size() && j < 6 && sc.get(j)[0] >= 5; j++) {
            Kf c = kfs.get((int) sc.get(j)[1]);
            boolean far = Math.hypot(c.e - k.e, c.n - k.n) > loopRadius;
            Rigid2 r = relate(k, c, far ? 22 : 15);                            // daleko od odhadu: prisnejsi (vic shodnych bodu)
            if (r != null && (br == null || r.inliers > br.inliers)) { best = c; br = r; }
        }
        if (best == null) return;
        double[] p = poseFrom(best, br);
        double dE = p[0] - k.e, dN = p[1] - k.n, dH = wrap180(p[2] - k.hdg);
        if (Math.hypot(dE, dN) < 0.02 && Math.abs(dH) < 0.5) return;
        int i0 = kfs.indexOf(best), i1 = kfs.size() - 1;
        for (int i = i0 + 1; i <= i1; i++) {                                  // rozlozit chybu po trajektorii
            double f = (double) (i - i0) / (i1 - i0);
            Kf q = kfs.get(i); q.e += dE * f; q.n += dN * f; q.hdg = (q.hdg + dH * f + 360) % 360;
        }
        int bestId = best.id, curId = k.id;
        for (P3 q : pts) if (q.kf > bestId) { double f = Math.min(1, (double) (q.kf - bestId) / Math.max(1, curId - bestId)); q.e += dE * f; q.n += dN * f; }
        e = k.e; n = k.n; hdg = k.hdg;
        loops++;
        state = "smyčka uzavřena";
    }

    void relocalize(List<Features.Kp> kps) {
        Kf probe = new Kf(-1, e, n, hdg, kps);
        if (probe.size() < 12) return;
        Kf best = null; Rigid2 br = null;
        int nk = kfs.size(), per = Math.min(nk, 40);                       // nejvys 40 klicovych snimku na snimek (telefon), dokola po vsech
        for (int j = 0; j < per; j++) { Kf c = kfs.get((relocIdx + j) % nk); Rigid2 r = relate(probe, c, 15); if (r != null && (br == null || r.inliers > br.inliers)) { best = c; br = r; } }
        relocIdx = (relocIdx + per) % Math.max(1, nk);
        if (best == null) return;
        double[] p = poseFrom(best, br);
        e = p[0]; n = p[1]; hdg = p[2]; lostFrames = 0; relocs++; state = "znovu nalezen";
    }

    // ------------------------------------------------------------ export
    /** Mracno bodu PLY (ASCII): 3D body z pohybu a body na zemi z klicovych snimku. Souradnice x = vychod, y = sever, z = nahoru [m]. */
    public String ply() {
        StringBuilder b = new StringBuilder();
        int ng = 0; for (Kf k : kfs) ng += k.size();
        b.append("ply\nformat ascii 1.0\ncomment MAROS Phone vizualni SLAM\nelement vertex ").append(pts.size() + ng)
         .append("\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n");
        for (P3 q : pts) b.append(String.format(Locale.US, "%.3f %.3f %.3f %d %d %d\n", q.e, q.n, q.u, (q.rgb >> 16) & 255, (q.rgb >> 8) & 255, q.rgb & 255));
        for (Kf k : kfs) for (int i = 0; i < k.size(); i++) { double[] w = k.world(i); b.append(String.format(Locale.US, "%.3f %.3f 0.000 120 120 120\n", w[0], w[1])); }
        return b.toString();
    }

    public String trajectoryCsv() {
        StringBuilder b = new StringBuilder("t_ms,vychod_m,sever_m,kurz_deg\n");
        for (Pose p : path) b.append(String.format(Locale.US, "%d,%.3f,%.3f,%.1f\n", p.t, p.e, p.n, p.hdg));
        return b.toString();
    }

    /** Mapa prekazek pro navigaci: bunky 10 cm s 3D body ve vysce 0,1 - 2 m (E, N indexy bunek). */
    public List<int[]> obstacleCells() {
        Map<Long, int[]> m = new HashMap<Long, int[]>();
        for (P3 q : pts) {
            if (q.u < 0.1 || q.u > 2.0) continue;
            int ix = (int) Math.floor(q.e / 0.1), iy = (int) Math.floor(q.n / 0.1);
            long k = ((long) ix << 32) ^ (iy & 0xFFFFFFFFL); k ^= k >>> 29; k *= 0xbf58476d1ce4e5b9L;  // promíchat (jen klíč mapy)
            int[] c = m.get(k); if (c == null) { c = new int[] { ix, iy, 0 }; m.put(k, c); } c[2]++;
        }
        return new ArrayList<int[]>(m.values());
    }

    public String summary() {
        return String.format(Locale.US, "%s · body %d · inliery %d · chyba %.1f cm · ujeto %.2f m · klíčové snímky %d · smyčky %d · 3D body %d",
                state, cur.size(), lastInliers, lastRms * 100, dist, kfs.size(), loops, pts.size());
    }
}
