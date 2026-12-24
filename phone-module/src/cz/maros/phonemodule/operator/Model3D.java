package cz.maros.phonemodule.operator;

import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Path;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;

/**
 * 3D modely vozidel podle skutecnych vzoru, slozene z konvexnich dilu (kvadr, zuzujici se kvadr, valec / kuzel, kridlo
 * se sipem a vzepetim, svisla ocasni plocha, nosnik). Kazda stena ma normalu ven: steny odvracene od kamery se vynechaji,
 * ostatni se stinuji podle Slunce a kresli od nejvzdalenejsi (malirsky algoritmus). Souradnice tela: x vpred, y vpravo, z nahoru [m].
 * Vzory: Airbus A320 (radar), Cessna 172 (simulace letadla), kvadrokoptera typu DJI Mavic, robot MAROS, RC auto 1:10
 * (cestovni karoserie), osobni auto typu Skoda Octavia liftback; pro pohled z kokpitu interier auta a letadla.
 */
public final class Model3D {
    private Model3D() { }

    public interface Proj { boolean proj(double e, double n, double u, float[] out); }

    /** Hotovy model: steny (polygony) s barvou a normalou. */
    public static final class Mesh {
        final float[] v;          // x, y, z vrcholu vsech sten za sebou
        final int[] st, cnt, col;
        final float[] nrm, ctr;   // normala a stred kazde steny
        public final float size;  // nejvetsi rozmer (pro urovne detailu)
        /** Pohyblivé díly: číslo dílu u stěny (0 = pevná), druh, osa a kanál ovládání. */
        final int[] tag; final int[] pKind, pCh; final float[] pPiv, pAx, pR; final int nPart;
        Mesh(Builder b) {
            int n = b.faces.size(), nv = 0;
            for (double[][] f : b.faces) nv += f.length;
            v = new float[nv * 3]; st = new int[n]; cnt = new int[n]; col = new int[n]; nrm = new float[n * 3]; ctr = new float[n * 3];
            int k = 0;
            float mn = 1e9f, mx = -1e9f;
            for (int i = 0; i < n; i++) {
                double[][] f = b.faces.get(i);
                st[i] = k / 3; cnt[i] = f.length; col[i] = b.cols.get(i);
                double cx = 0, cy = 0, cz = 0;
                for (double[] q : f) { v[k++] = (float) q[0]; v[k++] = (float) q[1]; v[k++] = (float) q[2]; cx += q[0]; cy += q[1]; cz += q[2]; mn = Math.min(mn, (float) Math.min(q[0], Math.min(q[1], q[2]))); mx = Math.max(mx, (float) Math.max(q[0], Math.max(q[1], q[2]))); }
                ctr[i * 3] = (float) (cx / f.length); ctr[i * 3 + 1] = (float) (cy / f.length); ctr[i * 3 + 2] = (float) (cz / f.length);
                double[] nn = newell(f);
                nrm[i * 3] = (float) nn[0]; nrm[i * 3 + 1] = (float) nn[1]; nrm[i * 3 + 2] = (float) nn[2];
            }
            size = mx - mn;
            boolean any = false; for (int t : b.tags) if (t != 0) any = true;
            if (any) { tag = new int[n]; for (int i = 0; i < n; i++) tag[i] = b.tags.get(i); } else tag = null;
            nPart = b.nPart; pKind = java.util.Arrays.copyOf(b.pKind, nPart + 1); pCh = java.util.Arrays.copyOf(b.pCh, nPart + 1);
            pPiv = java.util.Arrays.copyOf(b.pPiv, (nPart + 1) * 3); pAx = java.util.Arrays.copyOf(b.pAx, (nPart + 1) * 3); pR = java.util.Arrays.copyOf(b.pR, nPart + 1);
        }
        /** Kopie s jinými barvami (nepřátelské maskování): světlé plochy do barvy c, skla a tmavé díly zůstanou. */
        Mesh(Mesh o, int c) {
            v = o.v; st = o.st; cnt = o.cnt; nrm = o.nrm; ctr = o.ctr; size = o.size; tag = o.tag; nPart = o.nPart; pKind = o.pKind; pCh = o.pCh; pPiv = o.pPiv; pAx = o.pAx; pR = o.pR;
            col = new int[o.col.length];
            for (int i = 0; i < col.length; i++) {
                int q = o.col[i], r = (q >> 16) & 255, g = (q >> 8) & 255, bl = q & 255, l = (r * 3 + g * 6 + bl) / 10;
                boolean glass = bl > r + 30 && bl > g;
                if (glass || l < 70) { col[i] = q; continue; }
                double k = 0.55 + 0.45 * l / 255.0;
                col[i] = (q & 0xFF000000) | (int) Math.min(255, ((c >> 16) & 255) * k) << 16 | (int) Math.min(255, ((c >> 8) & 255) * k) << 8 | (int) Math.min(255, (c & 255) * k);
            }
        }
    }
    public static Mesh M_JET_E, M_HELI_E;

    // ---------------------------------------------------------------- animace dílů (kola, řízení, pérování, kormidla)
    public static final int P_WHEEL = 1, P_SURF = 2;
    /** Kanály ovládacích ploch: 0 křidélko levé, 1 křidélko pravé, 2 výškovka, 3 směrovka. */
    public static final int CH_AIL_L = 0, CH_AIL_R = 1, CH_ELEV = 2, CH_RUD = 3, CH_EVN_L = 4, CH_EVN_R = 5, CH_ELEV_L = 6;
    /** Stav animace pro příští draw(): ujetá dráha [m], natočení předních kol [rad], výchylky ploch [rad], pérování kol [m] (PL, PP, ZL, ZP). */
    public static boolean animOn; public static double animOdo, animSteer; public static final double[] animSurf = new double[8], animSusp = new double[4];
    /** Osy závěsů vedou od kořene ke konci: na levé straně míří doleva, takže stejný úhel = opačná výchylka (křidélka);
     *  výškovka a elevony mají proto na levé straně opačné znaménko. */
    public static void anim(double odo, double steer, double ail, double elev, double rud) {
        animOn = true; animOdo = odo; animSteer = steer;
        animSurf[0] = ail; animSurf[1] = ail; animSurf[2] = elev; animSurf[3] = rud; animSurf[4] = ail - elev; animSurf[5] = ail + elev; animSurf[6] = -elev;
        java.util.Arrays.fill(animSusp, 0);
    }
    public static void animOff() { animOn = false; }
    private static double[] pm = new double[0];                                 // 12 čísel na díl: matice 3×3 + posun
    /** Matice dílů pro aktuální stav animace. */
    private static void partMats(Mesh m) {
        if (pm.length < (m.nPart + 1) * 12) pm = new double[(m.nPart + 1) * 12];
        for (int t = 1; t <= m.nPart; t++) {
            double[] R;
            double px = m.pPiv[t * 3], py = m.pPiv[t * 3 + 1], pz = m.pPiv[t * 3 + 2], dz = 0;
            if (m.pKind[t] == P_WHEEL) {
                double th = animOdo / Math.max(0.01, m.pR[t]), c = Math.cos(th), s2 = Math.sin(th);
                double[] spin = { c, 0, s2, 0, 1, 0, -s2, 0, c };                // kutálení kolem osy y
                double st = (m.pCh[t] & 1) != 0 ? animSteer : 0, cs = Math.cos(st), ss = Math.sin(st);
                double[] steer = { cs, -ss, 0, ss, cs, 0, 0, 0, 1 };             // natočení kolem svislé osy
                R = mul(steer, spin); dz = animSusp[(m.pCh[t] >> 1) & 3];
            } else {
                double a = animSurf[m.pCh[t] & 7], ux = m.pAx[t * 3], uy = m.pAx[t * 3 + 1], uz = m.pAx[t * 3 + 2], c = Math.cos(a), s2 = Math.sin(a), k = 1 - c;
                R = new double[] { c + ux * ux * k, ux * uy * k - uz * s2, ux * uz * k + uy * s2, uy * ux * k + uz * s2, c + uy * uy * k, uy * uz * k - ux * s2, uz * ux * k - uy * s2, uz * uy * k + ux * s2, c + uz * uz * k };
            }
            int o = t * 12; System.arraycopy(R, 0, pm, o, 9);
            pm[o + 9] = px - (R[0] * px + R[1] * py + R[2] * pz); pm[o + 10] = py - (R[3] * px + R[4] * py + R[5] * pz); pm[o + 11] = pz - (R[6] * px + R[7] * py + R[8] * pz) + dz;
        }
    }
    private static double[] mul(double[] a, double[] b) { double[] r = new double[9]; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j]; return r; }
    private static final double[] lv = new double[3];
    /** Vrchol / normála dílu t po animaci (místní souřadnice modelu). */
    private static double[] loc(int t, double x, double y, double z, boolean normal) {
        int o = t * 12;
        lv[0] = pm[o] * x + pm[o + 1] * y + pm[o + 2] * z; lv[1] = pm[o + 3] * x + pm[o + 4] * y + pm[o + 5] * z; lv[2] = pm[o + 6] * x + pm[o + 7] * y + pm[o + 8] * z;
        if (!normal) { lv[0] += pm[o + 9]; lv[1] += pm[o + 10]; lv[2] += pm[o + 11]; }
        return lv;
    }

    static double[] newell(double[][] f) {
        double x = 0, y = 0, z = 0;
        for (int i = 0; i < f.length; i++) {
            double[] a = f[i], b = f[(i + 1) % f.length];
            x += (a[1] - b[1]) * (a[2] + b[2]); y += (a[2] - b[2]) * (a[0] + b[0]); z += (a[0] - b[0]) * (a[1] + b[1]);
        }
        double l = Math.sqrt(x * x + y * y + z * z);
        return l < 1e-12 ? new double[] { 0, 0, 0 } : new double[] { x / l, y / l, z / l };
    }

    /** Stavba modelu z konvexnich dilu; steny kazdeho dilu se otoci normalou ven od jeho stredu. */
    static final class Builder {
        final List<double[][]> faces = new ArrayList<double[][]>();
        final List<Integer> cols = new ArrayList<Integer>();
        final List<Integer> tags = new ArrayList<Integer>(); int curTag;
        int nPart; int[] pKind = new int[16], pCh = new int[16]; float[] pPiv = new float[48], pAx = new float[48], pR = new float[16];
        /** Nový pohyblivý díl – stěny přidané do untag() k němu patří. Kolo: ch = bit 0 přední (řídí), bity 1–2 index kola. */
        Builder wheelPart(double px, double py, double pz, double r, boolean front, int idx) { return newPart(P_WHEEL, (front ? 1 : 0) | (idx << 1), px, py, pz, 0, 1, 0, r); }
        /** Ovládací plocha: závěs z bodu a podél osy (ax, ay, az), kanál ch. */
        Builder surfPart(int ch, double px, double py, double pz, double ax, double ay, double az) { double l = Math.sqrt(ax * ax + ay * ay + az * az); return newPart(P_SURF, ch, px, py, pz, ax / l, ay / l, az / l, 0); }
        Builder newPart(int kind, int ch, double px, double py, double pz, double ax, double ay, double az, double r) {
            nPart++; int t = nPart;
            if (t >= pKind.length) { pKind = java.util.Arrays.copyOf(pKind, t * 2); pCh = java.util.Arrays.copyOf(pCh, t * 2); pR = java.util.Arrays.copyOf(pR, t * 2); pPiv = java.util.Arrays.copyOf(pPiv, t * 6); pAx = java.util.Arrays.copyOf(pAx, t * 6); }
            pKind[t] = kind; pCh[t] = ch; pR[t] = (float) r; pPiv[t * 3] = (float) px; pPiv[t * 3 + 1] = (float) py; pPiv[t * 3 + 2] = (float) pz; pAx[t * 3] = (float) ax; pAx[t * 3 + 1] = (float) ay; pAx[t * 3 + 2] = (float) az;
            curTag = t; return this;
        }
        Builder untag() { curTag = 0; return this; }
        /** Kolo jako pohyblivý díl: pneumatika (24 stran), ráfek, 5 paprsků a náboj na vnější straně – je vidět, že se točí. */
        Builder wheel(double x, double z, double yIn, double yOut, double r, boolean front, int idx, int tire, int rim, int spoke) {
            double sgn = Math.signum(yOut - yIn), yo = yOut + sgn * 0.002 * Math.max(1, r * 3);
            wheelPart(x, (yIn + yOut) / 2, z, r, front, idx);
            cylY(x, z, Math.min(yIn, yOut), Math.max(yIn, yOut), r, 24, tire, tire);
            cylY(x, z, Math.min(yOut, yo), Math.max(yOut, yo), r * 0.72, 18, rim, rim);
            double ys = yo + sgn * 0.002 * Math.max(1, r * 3), hw = r * 0.1;
            for (int k = 0; k < 5; k++) { double a = k * 2 * Math.PI / 5; beam(x, ys, z, x + Math.cos(a) * r * 0.68, ys, z + Math.sin(a) * r * 0.68, hw, hw * 0.5, spoke); }
            cylY(x, z, Math.min(ys, ys + sgn * hw), Math.max(ys, ys + sgn * hw), r * 0.16, 8, spoke, spoke);
            return untag();
        }
        private final List<double[][]> part = new ArrayList<double[][]>();
        private final List<Integer> pcol = new ArrayList<Integer>();

        void face(int c, double[]... pts) {
            double[][] f = pts.clone();
            double[] n = newell(f);
            if (n[0] == 0 && n[1] == 0 && n[2] == 0) return;     // zdegenerovana
            part.add(f); pcol.add(c);
        }

        /** Uzavre dil: steny natocene ven od stredu vsech jeho vrcholu. */
        Builder end() {
            double cx = 0, cy = 0, cz = 0; int k = 0;
            for (double[][] f : part) for (double[] q : f) { cx += q[0]; cy += q[1]; cz += q[2]; k++; }
            cx /= k; cy /= k; cz /= k;
            for (int i = 0; i < part.size(); i++) {
                double[][] f = part.get(i);
                double[] n = newell(f);
                double fx = 0, fy = 0, fz = 0;
                for (double[] q : f) { fx += q[0] / f.length; fy += q[1] / f.length; fz += q[2] / f.length; }
                if (n[0] * (fx - cx) + n[1] * (fy - cy) + n[2] * (fz - cz) < 0) {
                    double[][] r = new double[f.length][];
                    for (int j = 0; j < f.length; j++) r[j] = f[f.length - 1 - j];
                    f = r;
                }
                faces.add(f); cols.add(pcol.get(i)); tags.add(curTag);
            }
            part.clear(); pcol.clear();
            return this;
        }

        private static double[] p(double x, double y, double z) { return new double[] { x, y, z }; }

        /** Kvadr se stredem (x, y, z) a rozmery. */
        Builder box(double x, double y, double z, double dx, double dy, double dz, int c) {
            return loft(x - dx / 2, y, z, dy, dz, x + dx / 2, y, z, dy, dz, c);
        }

        /** Zuzujici se kvadr podel x: prurez (sirka w, vyska h, stred y, z) v x0 a x1. */
        Builder loft(double x0, double y0, double z0, double w0, double h0, double x1, double y1, double z1, double w1, double h1, int c) {
            double[][] a = { p(x0, y0 - w0 / 2, z0 - h0 / 2), p(x0, y0 + w0 / 2, z0 - h0 / 2), p(x0, y0 + w0 / 2, z0 + h0 / 2), p(x0, y0 - w0 / 2, z0 + h0 / 2) };
            double[][] b = { p(x1, y1 - w1 / 2, z1 - h1 / 2), p(x1, y1 + w1 / 2, z1 - h1 / 2), p(x1, y1 + w1 / 2, z1 + h1 / 2), p(x1, y1 - w1 / 2, z1 + h1 / 2) };
            if (w0 > 1e-6 && h0 > 1e-6) face(c, a[0], a[1], a[2], a[3]);
            if (w1 > 1e-6 && h1 > 1e-6) face(c, b[3], b[2], b[1], b[0]);
            for (int i = 0; i < 4; i++) { int j = (i + 1) % 4; face(c, a[i], b[i], b[j], a[j]); }
            return end();
        }

        /** Valec / kuzel podel x s elipsovym prurezem (polomery r0 -> r1, zplosteni sz, stred z0 -> z1), n stran. */
        Builder tubeX(double x0, double r0, double z0, double x1, double r1, double z1, double y, double sz, int n, int c, int capCol) {
            double[][] a = new double[n][], b = new double[n][];
            for (int i = 0; i < n; i++) {
                double t = 2 * Math.PI * i / n, cs = Math.cos(t), sn = Math.sin(t);
                a[i] = p(x0, y + r0 * cs, z0 + r0 * sz * sn); b[i] = p(x1, y + r1 * cs, z1 + r1 * sz * sn);
            }
            for (int i = 0; i < n; i++) { int j = (i + 1) % n; if (r0 > 1e-6 || r1 > 1e-6) face(c, a[i], b[i], b[j], a[j]); }
            if (r0 > 1e-6 && capCol != 0) face(capCol, a);
            if (r1 > 1e-6 && capCol != 0) face(capCol, b);
            return end();
        }

        /** Valec podel y (kolo): stred (x, z), od y0 do y1, polomer r. */
        Builder cylY(double x, double z, double y0, double y1, double r, int n, int c, int capCol) {
            double[][] a = new double[n][], b = new double[n][];
            for (int i = 0; i < n; i++) {
                double t = 2 * Math.PI * i / n;
                a[i] = p(x + r * Math.cos(t), y0, z + r * Math.sin(t)); b[i] = p(x + r * Math.cos(t), y1, z + r * Math.sin(t));
            }
            for (int i = 0; i < n; i++) { int j = (i + 1) % n; face(c, a[i], b[i], b[j], a[j]); }
            face(capCol, a); face(capCol, b);
            return end();
        }

        /** Valec svisle (z0 -> z1), stred (x, y), polomer r. */
        Builder cylZ(double x, double y, double z0, double z1, double r, int n, int c) {
            double[][] a = new double[n][], b = new double[n][];
            for (int i = 0; i < n; i++) {
                double t = 2 * Math.PI * i / n;
                a[i] = p(x + r * Math.cos(t), y + r * Math.sin(t), z0); b[i] = p(x + r * Math.cos(t), y + r * Math.sin(t), z1);
            }
            for (int i = 0; i < n; i++) { int j = (i + 1) % n; face(c, a[i], b[i], b[j], a[j]); }
            face(c, a); face(c, b);
            return end();
        }

        /**
         * Kridlo / vodorovna plocha: koren na (xLE, y, z) s hloubkou cr, konec o span dal (y + span, znamenko = strana),
         * hloubka ct, sip nabezne hrany sweep [st] (dozadu), vzepeti dih [st], tloustka th.
         */
        Builder wing(double xLE, double y, double z, double cr, double ct, double span, double sweep, double dih, double th, int c) {
            double s = Math.abs(span), xt = xLE - s * Math.tan(Math.toRadians(sweep)), zt = z + s * Math.tan(Math.toRadians(dih)), yt = y + span;
            double[] r1 = p(xLE, y, z + th / 2), r2 = p(xLE - cr, y, z + th / 4), r3 = p(xLE - cr, y, z - th / 4), r4 = p(xLE, y, z - th / 2);
            double[] t1 = p(xt, yt, zt + th / 4), t2 = p(xt - ct, yt, zt + th / 8), t3 = p(xt - ct, yt, zt - th / 8), t4 = p(xt, yt, zt - th / 4);
            face(c, r1, t1, t2, r2); face(c, r4, r3, t3, t4); face(c, r1, r4, t4, t1); face(c, r2, t2, t3, r3);
            face(c, r1, r2, r3, r4); face(c, t1, t4, t3, t2);
            return end();
        }

        /** Svisla plocha (smerovka, winglet): koren (xLE, y, z) hloubka cr, vyska h nahoru, konec ct, sip sweep. */
        Builder fin(double xLE, double y, double z, double cr, double ct, double h, double sweep, double th, int c) {
            double xt = xLE - h * Math.tan(Math.toRadians(sweep)), zt = z + h;
            double[] r1 = p(xLE, y - th / 2, z), r2 = p(xLE - cr, y - th / 4, z), r3 = p(xLE - cr, y + th / 4, z), r4 = p(xLE, y + th / 2, z);
            double[] t1 = p(xt, y - th / 4, zt), t2 = p(xt - ct, y - th / 8, zt), t3 = p(xt - ct, y + th / 8, zt), t4 = p(xt, y + th / 4, zt);
            face(c, r1, t1, t2, r2); face(c, r4, r3, t3, t4); face(c, r1, r4, t4, t1); face(c, r2, t2, t3, r3);
            face(c, r1, r2, r3, r4); face(c, t1, t4, t3, t2);
            return end();
        }

        /** Nosnik (vzpera, rameno, noha) mezi dvema body, prurez w x h. */
        Builder beam(double x0, double y0, double z0, double x1, double y1, double z1, double w, double h, int c) {
            double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0, l = Math.sqrt(dx * dx + dy * dy + dz * dz);
            dx /= l; dy /= l; dz /= l;
            double ux = 0, uy = 0, uz = 1;
            if (Math.abs(dz) > 0.9) { ux = 1; uz = 0; }
            double ax = dy * uz - dz * uy, ay = dz * ux - dx * uz, az = dx * uy - dy * ux, al = Math.sqrt(ax * ax + ay * ay + az * az);
            ax /= al; ay /= al; az /= al;
            double bx = ay * dz - az * dy, by = az * dx - ax * dz, bz = ax * dy - ay * dx;
            double[][] a = new double[4][], b = new double[4][];
            double[][] o = { { -w / 2, -h / 2 }, { w / 2, -h / 2 }, { w / 2, h / 2 }, { -w / 2, h / 2 } };
            for (int i = 0; i < 4; i++) {
                double ox = ax * o[i][0] + bx * o[i][1], oy = ay * o[i][0] + by * o[i][1], oz = az * o[i][0] + bz * o[i][1];
                a[i] = p(x0 + ox, y0 + oy, z0 + oz); b[i] = p(x1 + ox, y1 + oy, z1 + oz);
            }
            face(c, a[0], a[1], a[2], a[3]); face(c, b[3], b[2], b[1], b[0]);
            for (int i = 0; i < 4; i++) { int j = (i + 1) % 4; face(c, a[i], b[i], b[j], a[j]); }
            return end();
        }

        /** Komoly kuzel mezi dvema body (konecky postavy, trubky ramu), polomery r0 -> r1, n stran, s viky. */
        Builder limb(double x0, double y0, double z0, double x1, double y1, double z1, double r0, double r1, int n, int c) {
            double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0, l = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (l < 1e-6) return this;
            dx /= l; dy /= l; dz /= l;
            double ux = 0, uy = 1, uz = 0;                                            // pricna osa: vpravo (y), u svislych dilu
            if (Math.abs(dy) > 0.9) { ux = 1; uy = 0; }
            double ax = dy * uz - dz * uy, ay = dz * ux - dx * uz, az = dx * uy - dy * ux, al = Math.sqrt(ax * ax + ay * ay + az * az);
            ax /= al; ay /= al; az /= al;
            double bx = ay * dz - az * dy, by = az * dx - ax * dz, bz = ax * dy - ay * dx;
            double[][] a = new double[n][], b = new double[n][];
            for (int i = 0; i < n; i++) {
                double t = 2 * Math.PI * i / n, cs = Math.cos(t), sn = Math.sin(t);
                double ox = ax * cs + bx * sn, oy = ay * cs + by * sn, oz = az * cs + bz * sn;
                a[i] = p(x0 + ox * r0, y0 + oy * r0, z0 + oz * r0); b[i] = p(x1 + ox * r1, y1 + oy * r1, z1 + oz * r1);
            }
            for (int i = 0; i < n; i++) { int j = (i + 1) % n; face(c, a[i], b[i], b[j], a[j]); }
            face(c, a); face(c, b);
            return end();
        }

        /** Sikma ocasni plocha (vybocena o cant st ven od osy, znamenko podle y). */
        Builder finCant(double xLE, double y, double z, double cr, double ct, double h, double sweep, double th, double cant, int c) {
            double sgn = y >= 0 ? 1 : -1, ca = Math.toRadians(cant);
            double xt = xLE - h * Math.tan(Math.toRadians(sweep)), yt = y + sgn * h * Math.sin(ca), zt = z + h * Math.cos(ca);
            double nyy = Math.cos(ca), nzz = -sgn * Math.sin(ca);                       // tloustka kolmo na plochu
            double[] r1 = p(xLE, y - nyy * th / 2, z - nzz * th / 2), r2 = p(xLE - cr, y - nyy * th / 4, z - nzz * th / 4), r3 = p(xLE - cr, y + nyy * th / 4, z + nzz * th / 4), r4 = p(xLE, y + nyy * th / 2, z + nzz * th / 2);
            double[] t1 = p(xt, yt - nyy * th / 4, zt - nzz * th / 4), t2 = p(xt - ct, yt - nyy * th / 8, zt - nzz * th / 8), t3 = p(xt - ct, yt + nyy * th / 8, zt + nzz * th / 8), t4 = p(xt, yt + nyy * th / 4, zt + nzz * th / 4);
            face(c, r1, t1, t2, r2); face(c, r4, r3, t3, t4); face(c, r1, r4, t4, t1); face(c, r2, t2, t3, r3);
            face(c, r1, r2, r3, r4); face(c, t1, t4, t3, t2);
            return end();
        }

        /**
         * Ovládací plocha za odtokovou hranou křídla (stejné parametry jako wing): od podílu rozpětí f0 do f1, hloubka depth.
         * Závěs vede po odtokové hraně, kanál ch (křidélko / výškovka / elevon).
         */
        Builder ctrlWing(int ch, double xLE, double y, double z, double cr, double ct, double span, double sweep, double dih, double f0, double f1, double depth, double th, int c) {
            double s = Math.abs(span), ts = Math.tan(Math.toRadians(sweep)), td = Math.tan(Math.toRadians(dih));
            double ax = xLE - f0 * s * ts - (cr + (ct - cr) * f0), ay = y + span * f0, az = z + f0 * s * td;
            double bx = xLE - f1 * s * ts - (cr + (ct - cr) * f1), by = y + span * f1, bz = z + f1 * s * td;
            double sp = span * (f1 - f0), sw = Math.toDegrees(Math.atan2(ax - bx, Math.abs(sp)));
            surfPart(ch, ax, ay, az, bx - ax, by - ay, bz - az);
            wing(ax - 0.005 * Math.max(1, cr), ay, az, depth, depth * 0.85, sp, sw, dih, th, c);
            return untag();
        }
        /** Směrovka za odtokovou hranou kýlu (parametry jako fin), od podílu výšky f0 do f1. */
        Builder ctrlFin(int ch, double xLE, double y, double z, double cr, double ct, double h, double sweep, double f0, double f1, double depth, double th, int c) {
            double ts = Math.tan(Math.toRadians(sweep));
            double ax = xLE - f0 * h * ts - (cr + (ct - cr) * f0), az = z + f0 * h, bx = xLE - f1 * h * ts - (cr + (ct - cr) * f1), bz = z + f1 * h;
            double hh = h * (f1 - f0), sw = Math.toDegrees(Math.atan2(ax - bx, hh));
            surfPart(ch, ax, y, az, bx - ax, 0, bz - az);
            fin(ax - 0.005 * Math.max(1, cr), y, az, depth, depth * 0.85, hh, sw, th, c);
            return untag();
        }

        Mesh mesh() { return new Mesh(this); }
    }

    // ------------------------------------------------------------ postava (chodec, cyklista, motorkar)
    private static final int SKIN = 0xFFE0AC69, HAIR = 0xFF4E342E, JACKET = 0xFF1E88E5, JEANS = 0xFF283593, SHOES = 0xFF263238, BELT = 0xFF3E2723;

    /** Koleno / loket ze dvou delek (IK v rovine x-z tela): vraci bod kloubu, ohyb ve smeru (fx, fz). */
    private static double[] joint(double[] a, double[] b, double l1, double l2, double fx, double fz) {
        double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2], dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
        dd = Math.max(1e-3, Math.min(dd, (l1 + l2) * 0.999));
        double t = (l1 * l1 - l2 * l2 + dd * dd) / (2 * dd), h = Math.sqrt(Math.max(0, l1 * l1 - t * t));
        double ux = dx / dd, uy = dy / dd, uz = dz / dd;
        double px = fx - ux * (fx * ux + fz * uz), pz = fz - uz * (fx * ux + fz * uz), py = -uy * (fx * ux + fz * uz), pl = Math.sqrt(px * px + py * py + pz * pz);
        if (pl < 1e-6) { px = 0; py = 0; pz = 1; pl = 1; }
        return new double[] { a[0] + ux * t + px / pl * h, a[1] + uy * t + py / pl * h, a[2] + uz * t + pz / pl * h };
    }

    private static void seg(Builder b, double[] a, double[] c, double r0, double r1, int col) { b.limb(a[0], a[1], a[2], c[0], c[1], c[2], r0, r1, 8, col); }

    /** Hlava s vlasy (zezadu a nahore), oci vpredu; stred krku (x, z). */
    private static void head(Builder b, double x, double z, boolean helmet) {
        b.limb(x, 0, z, x, 0, z + 0.07, 0.05, 0.05, 8, SKIN);
        if (helmet) {
            b.limb(x, 0, z + 0.05, x, 0, z + 0.3, 0.135, 0.12, 10, 0xFFD32F2F);
            b.box(x + 0.11, 0, z + 0.16, 0.04, 0.17, 0.08, 0xFF15181A);                 // stit
            return;
        }
        b.limb(x, 0, z + 0.07, x + 0.01, 0, z + 0.2, 0.095, 0.1, 10, SKIN);
        b.limb(x - 0.012, 0, z + 0.09, x - 0.002, 0, z + 0.25, 0.098, 0.098, 10, HAIR);     // vlasy vzadu (prekryti)
        b.limb(x, 0, z + 0.2, x, 0, z + 0.27, 0.1, 0.05, 10, HAIR);
        b.box(x + 0.098, 0.035, z + 0.165, 0.01, 0.024, 0.016, 0xFF1A1A1A).box(x + 0.098, -0.035, z + 0.165, 0.01, 0.024, 0.016, 0xFF1A1A1A);
    }

    /** Chodec v kroku: faze ph [rad], amplituda a (0 = stoji, 1 = chuze). Chodidla v z = 0, x vpred. */
    static void walker(Builder b, double ph, double a) {
        double bob = 0.025 * a * Math.abs(Math.cos(ph)), hip = 0.93 - 0.02 * a + bob, lean = 0.06 * a;
        for (int side = -1; side <= 1; side += 2) {
            double sw = side < 0 ? Math.sin(ph) : -Math.sin(ph), sv = side < 0 ? Math.cos(ph) : -Math.cos(ph);
            double th = 0.42 * a * sw, kn = 0.85 * a * Math.max(0, sv) + 0.05, y = side * 0.095;
            double[] H = { 0, y, hip }, K = { Math.sin(th) * 0.46, y, hip - Math.cos(th) * 0.46 };
            double[] A = { K[0] + Math.sin(th - kn) * 0.43, y, K[2] - Math.cos(th - kn) * 0.43 };
            seg(b, H, K, 0.085, 0.065, JEANS); seg(b, K, A, 0.065, 0.05, JEANS);
            b.limb(A[0] - 0.06, y, A[2] - 0.035, A[0] + 0.19, y, A[2] - 0.035, 0.05, 0.04, 8, SHOES);
        }
        torso(b, hip, lean);
        double sz = hip + 0.5;
        for (int side = -1; side <= 1; side += 2) {
            double sw = side < 0 ? -Math.sin(ph) : Math.sin(ph), al = 0.5 * a * sw, el = 0.25 + 0.35 * a * Math.max(0, sw), y = side * 0.225;
            double[] S = { lean, y, sz }, E = { lean + Math.sin(al) * 0.29, y * 1.04, sz - Math.cos(al) * 0.29 };
            double[] Hd = { E[0] + Math.sin(al + el) * 0.26, y * 1.05, E[2] - Math.cos(al + el) * 0.26 };
            seg(b, S, E, 0.06, 0.05, JACKET); seg(b, E, Hd, 0.05, 0.04, JACKET);
            b.limb(Hd[0], Hd[1], Hd[2], Hd[0] + Math.sin(al + el) * 0.09, Hd[1], Hd[2] - Math.cos(al + el) * 0.09, 0.04, 0.03, 8, SKIN);
        }
        head(b, lean * 1.1, hip + 0.56, false);
    }

    private static void torso(Builder b, double hip, double lean) {
        b.limb(0, 0, hip - 0.08, lean * 0.3, 0, hip + 0.1, 0.165, 0.17, 10, JEANS);
        b.limb(lean * 0.3, 0, hip + 0.1, lean * 0.35, 0, hip + 0.14, 0.175, 0.175, 10, BELT);
        b.limb(lean * 0.35, 0, hip + 0.14, lean, 0, hip + 0.5, 0.17, 0.2, 10, JACKET);
        b.limb(lean, 0, hip + 0.5, lean, 0, hip + 0.56, 0.2, 0.08, 10, JACKET);
    }

    /** Sedici jezdec: pánev P, ramena S (x, z), chodidla na pedalech / stupackach, ruce na riditkach. */
    private static void rider(Builder b, double[] P, double[] S, double[][] feet, double[][] hands, boolean helmet, int jacket) {
        for (int i = 0; i < 2; i++) {
            double[] H = { P[0], (i == 0 ? -1 : 1) * 0.1, P[2] }, F = feet[i];
            double[] K = joint(H, F, 0.46, 0.45, 1, 0.3);
            seg(b, H, K, 0.085, 0.065, JEANS); seg(b, K, F, 0.065, 0.05, JEANS);
            b.limb(F[0] - 0.07, F[1], F[2] - 0.03, F[0] + 0.15, F[1], F[2] - 0.03, 0.05, 0.04, 8, SHOES);
        }
        b.limb(P[0], 0, P[2] - 0.05, P[0], 0, P[2] + 0.12, 0.16, 0.17, 10, JEANS);
        double[] T0 = { P[0], 0, P[2] + 0.1 };
        b.limb(T0[0], 0, T0[2], S[0], 0, S[2], 0.17, 0.2, 10, jacket);
        for (int i = 0; i < 2; i++) {
            double y = (i == 0 ? -1 : 1) * 0.22;
            double[] Sh = { S[0], y, S[2] }, Hd = hands[i];
            double[] E = joint(Sh, Hd, 0.29, 0.27, -0.2, -1);
            seg(b, Sh, E, 0.06, 0.05, jacket); seg(b, E, Hd, 0.05, 0.04, jacket);
            b.limb(Hd[0], Hd[1], Hd[2], Hd[0] + 0.06, Hd[1], Hd[2] - 0.02, 0.045, 0.035, 6, helmet ? 0xFF212121 : SKIN);
        }
        double dx = S[0] - T0[0], dz = S[2] - T0[2], l = Math.hypot(dx, dz);
        head(b, S[0] + dx / l * 0.06 + 0.04, S[2] + dz / l * 0.04, helmet);
    }

    private static final Mesh[][] WALK = new Mesh[5][24];
    private static final Mesh[] BIKE = new Mesh[24];

    /** Chodec (z mezipameti 5 amplitud x 24 fazi). */
    public static Mesh walker(double ph, double a) {
        int ia = (int) Math.round(Math.max(0, Math.min(1, a)) * 4), ip = ((int) Math.round(ph / (2 * Math.PI) * 24) % 24 + 24) % 24;
        Mesh m = WALK[ia][ip];
        if (m == null) { Builder b = new Builder(); walker(b, ip * 2 * Math.PI / 24, ia / 4.0); WALK[ia][ip] = m = b.mesh(); }
        return m;
    }

    /** Jizdni kolo s cyklistou, kliky v uhlu crank [rad] (24 poloh). Kola r = 0,34 m, rozvor 1,05 m. */
    public static Mesh bike(double crank) {
        int ip = ((int) Math.round(crank / (2 * Math.PI) * 24) % 24 + 24) % 24;
        Mesh m = BIKE[ip];
        if (m != null) return m;
        Builder b = new Builder();
        int FRAME = 0xFFC62828;
        double r = 0.34, xr = -0.52, xf = 0.53;
        b.cylY(xr, r, -0.02, 0.02, r, 16, TIRE, 0xFF9E9E9E).cylY(xf, r, -0.02, 0.02, r, 16, TIRE, 0xFF9E9E9E);
        double[] bb = { -0.05, 0, 0.3 }, seat = { -0.22, 0, 0.82 }, head = { 0.38, 0, 0.78 };
        b.limb(bb[0], 0, bb[2], seat[0], 0, seat[2], 0.02, 0.02, 6, FRAME);                    // sedlova trubka
        b.limb(bb[0], 0, bb[2], head[0], 0, head[2] - 0.08, 0.025, 0.025, 6, FRAME);           // spodni
        b.limb(seat[0] + 0.02, 0, seat[2] - 0.06, head[0], 0, head[2], 0.02, 0.02, 6, FRAME);  // horni
        b.limb(bb[0], 0.04, bb[2], xr, 0.05, r, 0.012, 0.012, 6, FRAME).limb(bb[0], -0.04, bb[2], xr, -0.05, r, 0.012, 0.012, 6, FRAME);
        b.limb(seat[0], 0.03, seat[2] - 0.05, xr, 0.05, r, 0.01, 0.01, 6, FRAME).limb(seat[0], -0.03, seat[2] - 0.05, xr, -0.05, r, 0.01, 0.01, 6, FRAME);
        b.limb(head[0], 0, head[2] + 0.12, xf, 0, r, 0.018, 0.015, 6, 0xFF424242);              // vidlice
        b.limb(head[0] - 0.02, -0.26, head[2] + 0.14, head[0] - 0.02, 0.26, head[2] + 0.14, 0.014, 0.014, 6, 0xFF212121);   // riditka
        b.box(seat[0] - 0.02, 0, seat[2] + 0.04, 0.25, 0.1, 0.05, 0xFF212121);                   // sedlo
        double cr = ip * 2 * Math.PI / 24, cl = 0.17;
        double[][] ped = new double[2][];
        for (int i = 0; i < 2; i++) {
            double a = cr + i * Math.PI, y = (i == 0 ? -1 : 1) * 0.11;
            ped[i] = new double[] { bb[0] + Math.cos(a) * cl, y, bb[2] - Math.sin(a) * cl };
            b.limb(bb[0], y * 0.7, bb[2], ped[i][0], y * 0.7, ped[i][2], 0.012, 0.012, 6, 0xFF9E9E9E);
            b.box(ped[i][0], y, ped[i][2], 0.1, 0.08, 0.02, 0xFF212121);
        }
        double[][] feet = { { ped[0][0], -0.11, ped[0][2] + 0.06 }, { ped[1][0], 0.11, ped[1][2] + 0.06 } };
        double[][] hands = { { head[0] - 0.02, -0.24, head[2] + 0.15 }, { head[0] - 0.02, 0.24, head[2] + 0.15 } };
        rider(b, new double[] { seat[0] - 0.03, 0, seat[2] + 0.1 }, new double[] { 0.05, 0, 1.38 }, feet, hands, false, JACKET);
        return BIKE[ip] = b.mesh();
    }

    /** Svetovy bod z bodu tela vozidla (x vpred, y vpravo, z nahoru) pri kurzu, klopeni a naklonu [st]. */
    public static double[] toWorld(double x, double y, double z, double yaw, double pitch, double roll, double e, double n, double u, double[] o) {
        return tr(x, y, z, Math.sin(roll * D2R), Math.cos(roll * D2R), Math.sin(pitch * D2R), Math.cos(pitch * D2R), Math.sin(yaw * D2R), Math.cos(yaw * D2R), 1, e, n, u, o);
    }

    // ------------------------------------------------------------ barvy
    private static final int WHITE = 0xFFF2F4F5, LGRAY = 0xFFCFD8DC, GRAY = 0xFF90A4AE, DGRAY = 0xFF455A64, BLACK = 0xFF15181A, TIRE = 0xFF1C1C1C,
            GLASS = 0xFF26323A, RIM = 0xFFB0BEC5, RED = 0xFFD32F2F, GREEN = 0xFF2E7D32, NAVY = 0xFF0D3B78, ORANGE = 0xFFF57C00, LAMP = 0xFFFFF6C8, TAIL = 0xFFB71C1C;

    // ------------------------------------------------------------ dopravni letadlo (A320), pocatek ve stredu trupu
    public static final Mesh M_AIRLINER;
    /** Zjednoduseny (do ~25 px na obrazovce). */
    public static final Mesh M_AIRLINER_LOW;

    // ------------------------------------------------------------ Cessna 172, pocatek na zemi pod tezistem
    public static final Mesh M_PLANE, M_PLANE_INT;
    public static final Mesh M_FPV5;
    public static final Mesh M_DRONE, M_ROBOT, M_RC, M_CAR, M_CAR_INT;
    public static final Mesh M_MOTO, M_JET, M_JET_GEAR, M_MISSILE, M_BOMB;
    /** Bitevni vrtulnik (vlastni navrh, tandem 2 mista), utocny dron (delta, tlacna vrtule), stredni strela s plochymi kridly. */
    public static final Mesh M_HELI, M_ATKDRONE, M_CRUISE, M_FPV;
    /** Vrtulnik: raketnice (x, y, z) a hlaven kanonu. */
    public static final double[][] HELI_POD = { { 1.1, -2.05, 1.05 }, { 1.1, 2.05, 1.05 } };
    public static final double[] HELI_GUN = { 5.6, 0, 0.55 };
    private static final Mesh[] ROTOR = new Mesh[16];

    /** Nosny a vyrovnavaci rotor vrtulniku v uhlu a [rad] (16 poloh). Osa nosneho rotoru x 0,4, z 3,05; polomer 7 m. */
    public static Mesh heliRotor(double a) {
        int ip = ((int) Math.floor(a / (Math.PI / 2) * 16) % 16 + 16) % 16;
        Mesh m = ROTOR[ip];
        if (m != null) return m;
        Builder b = new Builder();
        double ang = ip * (Math.PI / 2) / 16;
        for (int k = 0; k < 4; k++) {
            double t = ang + k * Math.PI / 2, cs = Math.cos(t), sn = Math.sin(t);
            b.beam(0.4 + cs * 0.4, sn * 0.4, 3.05, 0.4 + cs * 7.0, sn * 7.0, 3.0, 0.42, 0.05, 0xFF2B2F2A);
        }
        for (int k = 0; k < 2; k++) {                                     // vyrovnavaci rotor vlevo na kyli
            double t = ang * 4 + k * Math.PI, cs = Math.cos(t), sn = Math.sin(t);
            b.beam(-8.35 + cs * 0.1, -0.45, 2.35 + sn * 0.1, -8.35 + cs * 1.35, -0.45, 2.35 + sn * 1.35, 0.06, 0.22, 0xFF2B2F2A);
        }
        return ROTOR[ip] = b.mesh();
    }
    // ============================================================ RC modely (stavěné v měřítku 10:1, kreslí se ×0,1 = skutečná velikost)
    /** RC letadla a vrtulníky: 1 Bixler 2, 2 Toro 300, 3 F4U Corsair, 4 T-Rex 450, 5 T-Rex 250. */
    public static final Mesh M_BIXLER, M_TORO, M_CORSAIR, M_TREX450, M_TREX250;
    private static final Mesh[][] RC_ROTOR = new Mesh[6][16];
    static {
        // ---- Bixler 2: rozpětí 1,5 m, délka 0,96 m, horní křídlo, tlačná vrtule nad trupem, bez podvozku (přistává na břicho)
        Builder b = new Builder();
        int FW = 0xFFF5F5F5, FB = 0xFF1976D2, FG = 0xFF9E9E9E;
        b.loft(4.2, 0, 0.75, 0.35, 0.45, 3.3, 0, 0.8, 0.95, 1.05, FW);                 // nos
        b.loft(3.3, 0, 0.8, 0.95, 1.05, -0.6, 0, 0.9, 0.75, 0.9, FW);                  // trup (pod)
        b.loft(2.9, 0, 1.25, 0.7, 0.3, 1.6, 0, 1.38, 0.8, 0.26, 0xFF263238);           // kryt / kabina
        b.loft(-0.6, 0, 0.9, 0.75, 0.9, -1.6, 0, 1.05, 0.3, 0.35, FW);
        b.tubeX(-1.6, 0.16, 1.05, -5.9, 0.12, 1.1, 0, 1, 8, FG, 0);                    // ocasní trubka
        b.wing(1.9, 0.35, 1.45, 2.0, 1.25, 7.15, 1, 3, 0.2, FW).wing(1.9, -0.35, 1.45, 2.0, 1.25, -7.15, 1, 3, 0.2, FW);
        b.box(0.6, 5.5, 1.75, 0.9, 1.4, 0.03, FB).box(0.6, -5.5, 1.75, 0.9, 1.4, 0.03, FB);   // modré konce
        b.loft(0.1, 0, 1.75, 0.5, 0.45, -0.7, 0, 1.75, 0.45, 0.4, 0xFF37474F);         // motor nad křídlem
        b.tubeX(-0.75, 0.12, 1.75, -0.95, 0.03, 1.75, 0, 1, 8, 0xFF212121, 0);
        b.tubeX(-0.78, 0.75, 1.75, -0.8, 0.75, 1.75, 0, 1, 16, 0x55CFD8DC, 0x55CFD8DC);   // vrtule 6"
        b.wing(-5.0, 0.1, 1.15, 1.05, 0.7, 1.9, 8, 0, 0.08, FW).wing(-5.0, -0.1, 1.15, 1.05, 0.7, -1.9, 8, 0, 0.08, FW);
        b.fin(-4.9, 0, 1.2, 1.15, 0.6, 1.5, 32, 0.08, FB);
        b.ctrlWing(CH_AIL_R, 1.9, 0.35, 1.45, 2.0, 1.25, 7.15, 1, 3, 0.45, 0.9, 0.45, 0.06, FB).ctrlWing(CH_AIL_L, 1.9, -0.35, 1.45, 2.0, 1.25, -7.15, 1, 3, 0.45, 0.9, 0.45, 0.06, FB);
        b.ctrlWing(CH_ELEV, -5.0, 0.1, 1.15, 1.05, 0.7, 1.9, 8, 0, 0.0, 1.0, 0.35, 0.05, FB).ctrlWing(CH_ELEV_L, -5.0, -0.1, 1.15, 1.05, 0.7, -1.9, 8, 0, 0.0, 1.0, 0.35, 0.05, FB);
        b.ctrlFin(CH_RUD, -4.9, 0, 1.2, 1.15, 0.6, 1.5, 32, 0.05, 1.0, 0.4, 0.05, FW);
        M_BIXLER = b.mesh();
        // ---- Toro 300 (Telink, ČR): EPP samokřídlo, rozpětí 0,92 m, šíp, winglety, elevony, tlačná vrtule 8" – zde silný brushless
        b = new Builder();
        int TY = 0xFFFFD600, TR = 0xFFE53935;
        b.wing(2.3, 0, 0.42, 3.3, 1.35, 4.6, 28, 0, 0.3, TY).wing(2.3, 0, 0.42, 3.3, 1.35, -4.6, 28, 0, 0.3, TY);
        double tw = Math.tan(Math.toRadians(28));
        b.ctrlWing(CH_EVN_R, 2.3, 0, 0.42, 3.3, 1.35, 4.6, 28, 0, 0.1, 0.92, 0.6, 0.1, TR).ctrlWing(CH_EVN_L, 2.3, 0, 0.42, 3.3, 1.35, -4.6, 28, 0, 0.1, 0.92, 0.6, 0.1, TR);   // elevony (křidélka + výškovka)
        b.loft(2.75, 0, 0.55, 0.25, 0.25, 1.2, 0, 0.6, 0.75, 0.5, 0xFF263238);       // pouzdro baterie
        b.loft(1.2, 0, 0.6, 0.75, 0.5, -0.9, 0, 0.6, 0.45, 0.4, 0xFF263238);
        b.tubeX(-0.9, 0.22, 0.6, -1.25, 0.18, 0.6, 0, 1, 10, 0xFF9E9E9E, 0xFF424242);   // brushless motor vzadu
        b.tubeX(-1.3, 1.0, 0.6, -1.32, 1.0, 0.6, 0, 1, 16, 0x55CFD8DC, 0x55CFD8DC);    // vrtule 8"
        for (int sd = -1; sd <= 1; sd += 2) b.fin(2.3 - 4.6 * tw, sd * 4.6, 0.42, 1.35, 0.75, 1.05, 32, 0.08, TR);   // winglety
        M_TORO = b.mesh();
        // ---- F4U Corsair: rozpětí 1,1 m, délka 0,9 m, lomené „racčí“ křídlo, třílistá vrtule, podvozek v lomu křídla
        b = new Builder();
        int CB = 0xFF1C3557, CD = 0xFF132640;
        b.tubeX(2.7, 0.66, 1.35, 3.7, 0.62, 1.35, 0, 1, 14, CB, 0);
        b.tubeX(3.7, 0.22, 1.35, 4.05, 0.03, 1.35, 0, 1, 10, CD, 0);
        b.tubeX(3.78, 1.65, 1.35, 3.8, 1.65, 1.35, 0, 1, 18, 0x55CFD8DC, 0x55CFD8DC);
        b.loft(2.7, 0, 1.38, 1.25, 1.25, -0.5, 0, 1.5, 1.05, 1.2, CB);
        b.loft(-0.5, 0, 1.5, 1.05, 1.2, -4.4, 0, 1.6, 0.15, 0.4, CB);
        b.loft(0.9, 0, 2.15, 0.6, 0.2, -0.6, 0, 2.2, 0.62, 0.38, 0xAA90A4AE);          // kabina za křídlem
        b.wing(2.2, 0.55, 1.05, 2.5, 2.25, 1.55, 0, -17, 0.32, CB).wing(2.2, -0.55, 1.05, 2.5, 2.25, -1.55, 0, -17, 0.32, CB);
        b.wing(2.2, 2.1, 0.58, 2.25, 1.05, 3.4, 4, 9, 0.24, CB).wing(2.2, -2.1, 0.58, 2.25, 1.05, -3.4, 4, 9, 0.24, CB);
        for (int sd = -1; sd <= 1; sd += 2) {
            b.cylY(0.9, 1.25, sd * 3.6, sd * 3.62, 0.32, 12, 0xFF1565C0, 0xFFF5F5F5);    // výsostný znak
            b.beam(1.6, sd * 2.1, 0.55, 1.75, sd * 2.1, 0.3, 0.1, 0.1, 0xFF90A4AE);
            b.cylY(1.75, 0.3, sd * 1.98, sd * 2.22, 0.3, 12, TIRE, DGRAY);
        }
        b.wing(-3.7, 0.1, 1.55, 1.35, 0.8, 1.9, 6, 0, 0.1, CB).wing(-3.7, -0.1, 1.55, 1.35, 0.8, -1.9, 6, 0, 0.1, CB);
        b.fin(-3.6, 0, 1.75, 1.5, 0.75, 1.4, 25, 0.1, CB);
        b.ctrlWing(CH_AIL_R, 2.2, 2.1, 0.58, 2.25, 1.05, 3.4, 4, 9, 0.35, 0.92, 0.45, 0.08, CD).ctrlWing(CH_AIL_L, 2.2, -2.1, 0.58, 2.25, 1.05, -3.4, 4, 9, 0.35, 0.92, 0.45, 0.08, CD);
        b.ctrlWing(CH_ELEV, -3.7, 0.1, 1.55, 1.35, 0.8, 1.9, 6, 0, 0.0, 1.0, 0.4, 0.06, CD).ctrlWing(CH_ELEV_L, -3.7, -0.1, 1.55, 1.35, 0.8, -1.9, 6, 0, 0.0, 1.0, 0.4, 0.06, CD);
        b.ctrlFin(CH_RUD, -3.6, 0, 1.75, 1.5, 0.75, 1.4, 25, 0.05, 1.0, 0.45, 0.06, CD);
        b.beam(-3.9, 0, 1.3, -4.0, 0, 0.1, 0.05, 0.05, 0xFF607D8B).cylY(-4.0, 0.1, -0.05, 0.05, 0.1, 8, TIRE, DGRAY);
        M_CORSAIR = b.mesh();
        M_TREX450 = trex(1.0, 0xFFFF8F00);
        M_TREX250 = trex(0.65, 0xFF43A047);
    }
    /** Align T-Rex (450: délka 0,64 m, rotor 0,71 m; 250: ×0,65): kabina, rám, ocasní trubka, ližiny, stabilizátory. */
    private static Mesh trex(double k, int canopy) {
        Builder b = new Builder();
        b.loft(2.6 * k, 0, 1.05 * k, 0.3 * k, 0.45 * k, 1.5 * k, 0, 1.15 * k, 0.75 * k, 0.95 * k, canopy);
        b.loft(1.5 * k, 0, 1.15 * k, 0.75 * k, 0.95 * k, -0.4 * k, 0, 1.25 * k, 0.7 * k, 0.9 * k, canopy);
        b.loft(1.6 * k, 0, 1.38 * k, 0.5 * k, 0.2 * k, 0.9 * k, 0, 1.52 * k, 0.55 * k, 0.16 * k, 0xFF212121);   // okno
        b.box(-0.6 * k, 0, 1.05 * k, 1.4 * k, 0.5 * k, 0.75 * k, 0xFF37474F);       // rám, motor, baterie
        b.cylZ(0.3 * k, 0, 1.55 * k, 2.15 * k, 0.07 * k, 8, 0xFF9E9E9E);            // hřídel
        b.tubeX(-1.2 * k, 0.13 * k, 1.25 * k, -5.95 * k, 0.1 * k, 1.25 * k, 0, 1, 8, 0xFFB0BEC5, 0);   // ocasní trubka
        b.wing(-3.9 * k, 0.05 * k, 1.2 * k, 0.55 * k, 0.4 * k, 0.9 * k, 10, 0, 0.04 * k, canopy).wing(-3.9 * k, -0.05 * k, 1.2 * k, 0.55 * k, 0.4 * k, -0.9 * k, 10, 0, 0.04 * k, canopy);
        b.fin(-5.55 * k, 0, 1.3 * k, 0.7 * k, 0.4 * k, 0.75 * k, 35, 0.04 * k, canopy);
        b.fin(-5.55 * k, 0, 0.6 * k, 0.5 * k, 0.6 * k, 0.65 * k, -20, 0.04 * k, 0xFF263238);
        b.beam(-4.7 * k, 0.05 * k, 1.2 * k, -0.9 * k, 0.05 * k, 1.75 * k, 0.04 * k, 0.04 * k, 0xFF212121);   // táhlo ocasu
        for (int sd = -1; sd <= 1; sd += 2) {                                        // ližiny
            b.beam(-1.3 * k, sd * 0.62 * k, 0.05 * k, 1.5 * k, sd * 0.62 * k, 0.05 * k, 0.07 * k, 0.07 * k, 0xFF212121);
            b.beam(1.5 * k, sd * 0.62 * k, 0.05 * k, 1.75 * k, sd * 0.62 * k, 0.2 * k, 0.07 * k, 0.07 * k, 0xFF212121);
            b.beam(-0.8 * k, sd * 0.3 * k, 0.75 * k, -0.8 * k, sd * 0.62 * k, 0.05 * k, 0.06 * k, 0.06 * k, 0xFF212121);
            b.beam(0.7 * k, sd * 0.3 * k, 0.75 * k, 0.7 * k, sd * 0.62 * k, 0.05 * k, 0.06 * k, 0.06 * k, 0xFF212121);
        }
        return b.mesh();
    }
    /** Rotory T-Rexu: hlavní dvoulistý (450: průměr 0,71 m), ocasní na pravé straně; type 4 = 450, 5 = 250. */
    public static Mesh rcRotor(int type, double a) {
        int ip = ((int) Math.floor(a / Math.PI * 16) % 16 + 16) % 16;
        Mesh m = RC_ROTOR[type][ip];
        if (m != null) return m;
        double k = type == 5 ? 0.65 : 1.0, R = type == 5 ? 2.3 : 3.55, ang = ip * Math.PI / 16;
        Builder b = new Builder();
        b.box(0.3 * k, 0, 2.17 * k, 0.25 * k, 0.6 * k, 0.1 * k, 0xFF616161);        // hlava rotoru
        for (int bl = 0; bl < 2; bl++) {
            double t = ang + bl * Math.PI, cs = Math.cos(t), sn = Math.sin(t);
            b.beam(0.3 * k + cs * 0.25 * k, sn * 0.25 * k, 2.2 * k, 0.3 * k + cs * R, sn * R, 2.2 * k, 0.32 * k, 0.03 * k, bl == 0 ? 0xFF212121 : 0xFFFFC107);
        }
        b.box(0.3 * k, 0, 2.32 * k, 0.05 * k, 0.9 * k, 0.04 * k, 0xFF424242);       // stabilizační tyčka (paddle)
        for (int bl = 0; bl < 2; bl++) {                                              // ocasní rotor (vpravo)
            double t = ang * 3 + bl * Math.PI, cs = Math.cos(t), sn = Math.sin(t), tr = 0.58 * k;
            b.beam(-5.95 * k + cs * 0.05 * k, 0.2 * k, 1.25 * k + sn * 0.05 * k, -5.95 * k + cs * tr, 0.2 * k, 1.25 * k + sn * tr, 0.03 * k, 0.12 * k, 0xFF212121);
        }
        return RC_ROTOR[type][ip] = b.mesh();
    }

    // ============================================================ figurína operátora s mobilem (stojí za prostředkem, běh, skok)
    private static final Mesh[][][][] OPFIG = new Mesh[3][2][5][24];
    /** Operátor: nohy jako chodec (fáze ph, amplituda a), ruce před sebou drží telefon; air = ve skoku (pokrčené nohy). */
    public static Mesh operator(double ph, double a, boolean air) { return operator(ph, a, air, 0); }
    /** wpn: 0 telefon v rukou (puška a tubus na zádech), 1 puška v rukou, 2 raketomet na rameni (Javelin / PVO). */
    public static Mesh operator(double ph, double a, boolean air, int wpn) {
        int ia = (int) Math.round(Math.max(0, Math.min(1, a)) * 4), ip = ((int) Math.round(ph / (2 * Math.PI) * 24) % 24 + 24) % 24, ij = air ? 1 : 0;
        wpn = Math.max(0, Math.min(2, wpn));
        Mesh m = OPFIG[wpn][ij][ia][ip];
        if (m != null) return m;
        Builder b = new Builder();
        double phs = ip * 2 * Math.PI / 24, aa = ia / 4.0;
        double bob = 0.03 * aa * Math.abs(Math.cos(phs)), hip = 0.93 - 0.04 * aa + bob - (air ? 0.12 : 0), lean = 0.12 * aa;
        for (int side = -1; side <= 1; side += 2) {
            double sw = side < 0 ? Math.sin(phs) : -Math.sin(phs), sv = side < 0 ? Math.cos(phs) : -Math.cos(phs);
            double th = air ? 0.55 : 0.6 * aa * sw, kn = air ? 1.1 : 1.1 * aa * Math.max(0, sv) + 0.05, y = side * 0.095;
            double[] H = { 0, y, hip }, K = { Math.sin(th) * 0.46, y, hip - Math.cos(th) * 0.46 };
            double[] A = { K[0] + Math.sin(th - kn) * 0.43, y, K[2] - Math.cos(th - kn) * 0.43 };
            seg(b, H, K, 0.085, 0.065, JEANS); seg(b, K, A, 0.065, 0.05, JEANS);
            b.limb(A[0] - 0.06, y, A[2] - 0.035, A[0] + 0.19, y, A[2] - 0.035, 0.05, 0.04, 8, SHOES);
        }
        torso(b, hip, lean);
        double sz = hip + 0.5, px = lean + 0.34, pz = sz - 0.2;
        int GUN = 0xFF1F1F1F, TUBE = 0xFF55603A;
        if (wpn == 0) {
            for (int side = -1; side <= 1; side += 2) {                               // ruce k telefonu před hrudí
                double y = side * 0.225;
                double[] S = { lean, y, sz }, Hd = { px - 0.02, side * 0.06, pz - 0.04 };
                double[] E = { lean + 0.12, y * 1.05, sz - 0.27 };
                seg(b, S, E, 0.06, 0.05, JACKET); seg(b, E, Hd, 0.05, 0.04, JACKET);
                b.limb(Hd[0], Hd[1], Hd[2], Hd[0] + 0.05, Hd[1] * 0.6, Hd[2] + 0.02, 0.04, 0.03, 8, SKIN);
            }
            b.box(px, 0, pz, 0.012, 0.085, 0.165, 0xFF111111);                      // telefon operátora
            b.box(px - 0.008, 0, pz, 0.004, 0.072, 0.14, 0xFF4FC3F7);                // displej (k operátorovi)
            b.beam(lean - 0.2, 0.2, sz + 0.08, lean - 0.22, -0.18, hip + 0.02, 0.05, 0.06, GUN);   // puška přes záda
            b.beam(lean - 0.28, 0.08, hip - 0.05, lean - 0.28, 0.08, sz + 0.4, 0.12, 0.12, TUBE);  // tubus Javelinu na zádech
        } else if (wpn == 1) {                                                         // puška v rukou, míří
            double gz = sz - 0.06;
            for (int side = -1; side <= 1; side += 2) {
                double[] S = { lean, side * 0.225, sz }, Hd = { lean + (side < 0 ? 0.45 : 0.18), side < 0 ? -0.02 : 0.05, gz - 0.03 };
                double[] E = { lean + 0.15, side * 0.27, sz - 0.25 };
                seg(b, S, E, 0.06, 0.05, JACKET); seg(b, E, Hd, 0.05, 0.04, JACKET);
            }
            b.beam(lean + 0.02, 0.0, gz, lean + 0.95, 0.0, gz, 0.045, 0.08, GUN);
            b.box(lean + 0.35, 0, gz - 0.1, 0.06, 0.03, 0.14, GUN);                   // zásobník
            b.beam(lean - 0.28, 0.08, hip - 0.05, lean - 0.28, 0.08, sz + 0.4, 0.12, 0.12, TUBE);
        } else {                                                                       // raketomet na pravém rameni
            double tz = sz + 0.1, ty = -0.17;
            for (int side = -1; side <= 1; side += 2) {
                double[] S = { lean, side * 0.225, sz }, Hd = { lean + (side < 0 ? 0.35 : 0.1), ty + 0.06, tz - 0.08 };
                double[] E = { lean + 0.12, side * 0.27, sz - 0.25 };
                seg(b, S, E, 0.06, 0.05, JACKET); seg(b, E, Hd, 0.05, 0.04, JACKET);
            }
            b.tubeX(lean - 0.65, 0.075, tz, lean + 0.6, 0.075, tz, ty, 1, 10, TUBE, 0xFF2E3320);
            b.box(lean + 0.12, ty + 0.12, tz + 0.03, 0.22, 0.1, 0.16, 0xFF2E3320);    // zaměřovač
            b.beam(lean - 0.2, 0.2, sz + 0.08, lean - 0.22, -0.18, hip + 0.02, 0.05, 0.06, GUN);
        }
        head(b, lean * 1.1 + 0.02, hip + 0.56, false);
        return OPFIG[wpn][ij][ia][ip] = b.mesh();
    }

    // ============================================================ pozemní jednotky cvičného útoku (vlastní obecné tvary, ne konkrétní typy)
    public static final Mesh M_TANK, M_TANK_WRECK, M_APC, M_APC_WRECK;
    static {
        M_TANK = tank(0xFF5B6B3A, 0xFF3E4A28); M_TANK_WRECK = tank(0xFF2B2B2B, 0xFF1A1A1A);
        M_APC = apc(0xFF66704A, 0xFF454D31); M_APC_WRECK = apc(0xFF2E2E2E, 0xFF1C1C1C);
    }
    /** Tank: korba 6,8 m, pásy, věž, kanón 4,6 m (vpřed = x). */
    private static Mesh tank(int c, int dk) {
        Builder b = new Builder();
        b.loft(-3.4, 0, 1.05, 3.3, 0.8, 2.9, 0, 1.0, 3.3, 0.7, c);
        b.loft(2.9, 0, 1.0, 3.3, 0.7, 3.5, 0, 0.85, 3.1, 0.35, c);                    // šikmý příď
        for (int sd = -1; sd <= 1; sd += 2) {
            b.box(0, sd * 1.55, 0.5, 6.6, 0.62, 0.95, dk);                            // pásy
            for (int k = 0; k < 6; k++) b.cylY(-2.6 + k * 1.04, 0.42, sd * 1.25, sd * 1.86, 0.34, 8, 0xFF2A2A2A, dk);
        }
        b.loft(-1.4, 0, 1.75, 2.4, 0.7, 1.3, 0, 1.8, 2.0, 0.6, c);                    // věž
        b.loft(1.3, 0, 1.8, 2.0, 0.6, 1.6, 0, 1.8, 1.0, 0.45, c);
        b.tubeX(1.5, 0.13, 1.85, 6.1, 0.09, 1.85, 0, 1, 8, dk, dk);                    // kanón
        b.cylZ(-0.6, 0.55, 2.1, 2.35, 0.3, 8, dk);                                     // poklop
        return b.mesh();
    }
    /** Bojové vozidlo pěchoty: korba 6,7 m s klínovou přídí, pásy, malá věž s automatickým kanónem. */
    private static Mesh apc(int c, int dk) {
        Builder b = new Builder();
        b.loft(-3.3, 0, 1.25, 3.0, 1.2, 1.6, 0, 1.25, 3.0, 1.2, c);
        b.loft(1.6, 0, 1.25, 3.0, 1.2, 3.4, 0, 0.95, 2.8, 0.45, c);
        for (int sd = -1; sd <= 1; sd += 2) {
            b.box(-0.2, sd * 1.45, 0.45, 6.2, 0.5, 0.85, dk);
            for (int k = 0; k < 6; k++) b.cylY(-2.6 + k * 0.95, 0.38, sd * 1.2, sd * 1.72, 0.3, 8, 0xFF2A2A2A, dk);
        }
        b.cylZ(0.2, 0, 1.85, 2.35, 0.75, 10, c);                                       // věž
        b.tubeX(0.7, 0.05, 2.15, 3.3, 0.04, 2.15, 0, 1, 6, dk, dk);                    // automatický kanón
        return b.mesh();
    }
    private static final Mesh[][] SOLDIER = new Mesh[5][24];
    /** Voják (olivová uniforma, přilba, puška v rukou): nohy jako chodec, fáze ph, amplituda a. */
    public static Mesh soldier(double ph, double a) {
        int ia = (int) Math.round(Math.max(0, Math.min(1, a)) * 4), ip = ((int) Math.round(ph / (2 * Math.PI) * 24) % 24 + 24) % 24;
        Mesh m = SOLDIER[ia][ip];
        if (m != null) return m;
        int OL = 0xFF55603A, OD = 0xFF3F4829, BT = 0xFF2B2B2B;
        Builder b = new Builder();
        double phs = ip * 2 * Math.PI / 24, aa = ia / 4.0;
        double hip = 0.93 - 0.04 * aa + 0.03 * aa * Math.abs(Math.cos(phs)), lean = 0.12 * aa;
        for (int side = -1; side <= 1; side += 2) {
            double sw = side < 0 ? Math.sin(phs) : -Math.sin(phs), sv = side < 0 ? Math.cos(phs) : -Math.cos(phs);
            double th = 0.6 * aa * sw, kn = 1.1 * aa * Math.max(0, sv) + 0.05, y = side * 0.095;
            double[] H = { 0, y, hip }, K = { Math.sin(th) * 0.46, y, hip - Math.cos(th) * 0.46 };
            double[] A = { K[0] + Math.sin(th - kn) * 0.43, y, K[2] - Math.cos(th - kn) * 0.43 };
            seg(b, H, K, 0.085, 0.065, OL); seg(b, K, A, 0.065, 0.05, OL);
            b.limb(A[0] - 0.06, y, A[2] - 0.035, A[0] + 0.19, y, A[2] - 0.035, 0.05, 0.04, 8, BT);
        }
        b.limb(0, 0, hip - 0.08, lean * 0.3, 0, hip + 0.14, 0.165, 0.175, 10, OL);
        b.limb(lean * 0.3, 0, hip + 0.14, lean, 0, hip + 0.5, 0.19, 0.21, 10, OD);    // vesta
        double sz = hip + 0.5;
        double[] gr = { lean + 0.3, 0.02, sz - 0.12 };                                 // puška v rukou
        for (int side = -1; side <= 1; side += 2) {
            double[] S = { lean, side * 0.225, sz }, Hd = { gr[0] - (side < 0 ? 0.05 : 0.3), side * 0.08, gr[2] + (side < 0 ? 0 : 0.02) };
            double[] E = { lean + 0.1, side * 0.25, sz - 0.27 };
            seg(b, S, E, 0.06, 0.05, OL); seg(b, E, Hd, 0.05, 0.04, OL);
        }
        b.beam(lean - 0.05, 0.02, sz - 0.05, lean + 0.75, 0.02, sz - 0.1, 0.04, 0.07, 0xFF1F1F1F);
        head(b, lean * 1.1, hip + 0.56, true);
        return SOLDIER[ia][ip] = b.mesh();
    }

    // ============================================================ obrana: věžička s kanónem, laser (podstavec + hlava otáčená kolem čepu)
    public static final Mesh M_TURRET_BASE, M_TURRET_HEAD, M_LASER_HEAD, M_INTERCEPTOR;
    static {
        Builder b = new Builder();
        b.cylZ(0, 0, 0, 0.25, 0.9, 10, 0xFF4E5B49).cylZ(0, 0, 0.25, 1.05, 0.35, 8, 0xFF39433A);
        M_TURRET_BASE = b.mesh();
        b = new Builder();
        b.box(0, 0, 0, 1.0, 0.95, 0.6, 0xFF5B6B3A);
        b.tubeX(0.4, 0.07, 0.05, 2.3, 0.06, 0.05, 0.18, 1, 8, 0xFF212121, 0xFF111111).tubeX(0.4, 0.07, 0.05, 2.3, 0.06, 0.05, -0.18, 1, 8, 0xFF212121, 0xFF111111);
        b.box(-0.35, 0.55, 0.05, 0.6, 0.2, 0.4, 0xFF39433A);                           // zásobník
        b.box(0.2, 0, 0.42, 0.3, 0.3, 0.25, 0xFF263238);                               // radar / kamera
        M_TURRET_HEAD = b.mesh();
        b = new Builder();
        b.box(0, 0, 0, 0.9, 0.75, 0.75, 0xFFCFD8DC);
        b.tubeX(0.45, 0.28, 0, 0.75, 0.28, 0, 0, 1, 14, 0xFF37474F, 0xFF1A237E);      // čočka
        b.box(-0.2, 0, 0.5, 0.35, 0.35, 0.25, 0xFF263238);
        M_LASER_HEAD = b.mesh();
        b = new Builder();                                                              // obranný dron (malý kvadrokoptéra 0,35 m)
        b.box(0, 0, 0, 0.16, 0.1, 0.05, 0xFF263238);
        b.beam(-0.13, -0.13, 0, 0.13, 0.13, 0, 0.025, 0.02, 0xFF37474F).beam(-0.13, 0.13, 0, 0.13, -0.13, 0, 0.025, 0.02, 0xFF37474F);
        for (int k = 0; k < 4; k++) { double a = Math.PI / 4 + k * Math.PI / 2; b.cylZ(Math.cos(a) * 0.17, Math.sin(a) * 0.17, 0.02, 0.03, 0.08, 8, 0x5590A4AE); }
        b.box(0.09, 0, -0.01, 0.03, 0.04, 0.03, 0xFF4FC3F7);
        M_INTERCEPTOR = b.mesh();
    }

    /** Bezpilotní letoun (pozorovací / bojový): rozpětí 3 m, trup 1,8 m, tlačná vrtule, V-ocas. */
    public static final Mesh M_UAV, M_UAV_ARMED;
    static { M_UAV = uav(0xFFECEFF1, false); M_UAV_ARMED = uav(0xFF78909C, true); }
    private static Mesh uav(int c, boolean armed) {
        Builder b = new Builder();
        b.tubeX(-0.9, 0.12, 0, 0.75, 0.13, 0, 0, 1, 10, c, 0);
        b.tubeX(0.75, 0.13, 0, 0.95, 0.03, 0, 0, 1, 10, c, 0);
        b.box(0.62, 0, -0.12, 0.16, 0.12, 0.1, 0xFF263238);                             // kamera (gimbal)
        b.cylZ(0.62, 0, -0.2, -0.12, 0.06, 8, 0xFF1A237E);
        b.wing(0.2, 0.1, 0.08, 0.38, 0.24, 1.45, 3, 2, 0.05, c).wing(0.2, -0.1, 0.08, 0.38, 0.24, -1.45, 3, 2, 0.05, c);
        b.wing(-0.75, 0.05, 0.05, 0.28, 0.18, 0.55, 15, 35, 0.03, c).wing(-0.75, -0.05, 0.05, 0.28, 0.18, -0.55, 15, 35, 0.03, c);   // V-ocas
        b.tubeX(-0.95, 0.4, 0, -0.97, 0.4, 0, 0, 1, 14, 0x5590A4AE, 0x5590A4AE);
        if (armed) for (int sd = -1; sd <= 1; sd += 2) b.tubeX(-0.1, 0.035, -0.06, 0.5, 0.03, -0.06, sd * 0.6, 1, 6, 0xFF37474F, 0xFFB71C1C);   // rakety pod křídlem
        return b.mesh();
    }

    /** Zavesy vyzbroje stihacky (x, y, z v tele): 4 rakety, 2 bomby. */
    public static final double[][] JET_MSL = { { 0.2, -4.3, 1.6 }, { 0.2, 4.3, 1.6 }, { 0.9, -3.3, 1.5 }, { 0.9, 3.3, 1.5 } };
    public static final double[][] JET_BOMB = { { 1.0, -2.25, 1.32 }, { 1.0, 2.25, 1.32 } };
    /** Verejna doprava (IDS JMK): tramvaj (3 clanky, 31 m), trolejbus, autobus MHD, regionalni autobus, vlak (2 vozy). */
    public static final Mesh M_TRAM, M_TROLLEY, M_BUS, M_REGBUS, M_TRAIN;

    /** Model vozu podle druhu IDS JMK (Transit.TRAM …). */
    public static Mesh transit(int type) {
        switch (type) { case 0: return M_TRAM; case 1: return M_TROLLEY; case 4: return M_REGBUS; case 5: return M_TRAIN; default: return M_BUS; }
    }

    /** Skrin vozu verejne dopravy: delka L se stredem x, okna, dvere, kola. */
    private static boolean coachRail;
    private static void coach(Builder b, double x, double L, double W, double H, double floor, int body, int band, int nAxles, boolean frontCab, boolean rearCab) {
        boolean rail = coachRail;                                                                       // tramvaj / vlak: podvozky místo pneumatik
        double rr = Math.min(W, H) * 0.06;
        b.box(x, 0, floor + H * 0.47, L, W, H * 0.94, body);                                               // skříň
        b.loft(x - L / 2 + 0.05, 0, floor + H * 0.97, W * 0.86, H * 0.06, x + L / 2 - 0.05, 0, floor + H * 0.97, W * 0.86, H * 0.06, body);   // zaoblený přechod ke střeše
        for (int sd = -1; sd <= 1; sd += 2) b.loft(x - L / 2, sd * (W / 2 - rr), floor + H * 0.94, rr * 2, rr * 2, x + L / 2, sd * (W / 2 - rr), floor + H * 0.94, rr * 2, rr * 2, body);
        for (int sd = -1; sd <= 1; sd += 2) {
            double yw = sd * (W / 2 + 0.005);
            b.box(x, yw, floor + H * 0.62, L * 0.92, 0.01, H * 0.42, GLASS);                                // okna
            int nw = Math.max(3, (int) Math.round(L / 1.6));
            for (int k = 0; k <= nw; k++) b.box(x - L * 0.46 + L * 0.92 * k / nw, sd * (W / 2 + 0.009), floor + H * 0.62, 0.09, 0.01, H * 0.44, DGRAY);   // sloupky mezi okny
            b.box(x, sd * (W / 2 + 0.008), floor + H * 0.2, L * 0.98, 0.01, H * 0.1, band);                 // pruh
            b.box(x, sd * (W / 2 + 0.006), floor + H * 0.06, L * 0.99, 0.01, H * 0.05, DGRAY);               // spodní lišta
        }
        int nd = Math.max(1, (int) Math.round(L / 4.5));                                                    // dveře vpravo (y < 0 = vlevo, y > 0 = vpravo)
        for (int k = 0; k < nd; k++) {
            double dx = x - L / 2 + L * (k + 0.5) / nd;
            b.box(dx, W / 2 + 0.012, floor + H * 0.45, 1.25, 0.01, H * 0.86, 0xFF37474F);                    // rám
            b.box(dx - 0.31, W / 2 + 0.016, floor + H * 0.5, 0.56, 0.01, H * 0.72, GLASS).box(dx + 0.31, W / 2 + 0.016, floor + H * 0.5, 0.56, 0.01, H * 0.72, GLASS);
        }
        b.box(x, 0, floor + H + 0.06, L * 0.86, W * 0.72, 0.12, LGRAY);                                    // střecha / klimatizace
        if (!rail) b.box(x - L * 0.3, 0, floor + H + 0.22, 1.8, W * 0.6, 0.22, LGRAY);
        if (frontCab) {
            double xf = x + L / 2;
            b.box(xf + 0.005, 0, floor + H * 0.6, 0.01, W * 0.88, H * 0.56, GLASS);                          // čelní sklo
            b.box(xf + 0.012, 0, floor + H * 0.9, 0.01, W * 0.7, H * 0.08, 0xFFFF8F00);                      // cílová tabule
            b.box(xf + 0.01, W * 0.32, floor + H * 0.12, 0.01, 0.3, 0.12, LAMP).box(xf + 0.01, -W * 0.32, floor + H * 0.12, 0.01, 0.3, 0.12, LAMP);
            b.box(xf + 0.03, 0, floor + H * 0.04, 0.06, W * 0.96, H * 0.06, DGRAY);                          // nárazník
            b.beam(xf + 0.015, -W * 0.1, floor + H * 0.34, xf + 0.015, W * 0.25, floor + H * 0.6, 0.03, 0.015, BLACK);   // stěrač
            if (!rail) for (int sd = -1; sd <= 1; sd += 2) { b.beam(xf - 0.1, sd * W / 2, floor + H * 0.8, xf + 0.25, sd * (W / 2 + 0.3), floor + H * 0.8, 0.04, 0.04, BLACK); b.box(xf + 0.28, sd * (W / 2 + 0.32), floor + H * 0.68, 0.06, 0.18, 0.36, BLACK); }   // zrcátka
        }
        if (rearCab) {
            double xr = x - L / 2;
            b.box(xr - 0.005, 0, floor + H * 0.62, 0.01, W * 0.8, H * 0.4, GLASS);
            b.box(xr - 0.01, W * 0.34, floor + H * 0.14, 0.01, 0.25, 0.12, TAIL).box(xr - 0.01, -W * 0.34, floor + H * 0.14, 0.01, 0.25, 0.12, TAIL);
            b.box(xr - 0.03, 0, floor + H * 0.04, 0.06, W * 0.96, H * 0.06, DGRAY);
        }
        for (int i = 0; i < nAxles; i++) {
            double ax = x - L / 2 + L * (i + 0.5) / nAxles;
            if (rail) {                                                                                     // podvozek se dvěma dvojkolími
                b.box(ax, 0, floor * 0.5 + 0.15, 2.6, W * 0.8, Math.max(0.3, floor * 0.6), 0xFF263238);
                for (int k = -1; k <= 1; k += 2) for (int sd = -1; sd <= 1; sd += 2) b.wheel(ax + k * 0.9, 0.38, sd * W * 0.32, sd * W * 0.41, 0.38, false, sd > 0 ? 1 : 0, 0xFF3E3E3E, 0xFF6D6D6D, 0xFF9E9E9E);
            } else {
                boolean front = i == nAxles - 1 && frontCab;
                b.wheel(ax, 0.5, W / 2 - 0.32, W / 2 + 0.01, 0.5, front, (front ? 0 : 2) + 1, TIRE, DGRAY, 0xFFB0B4B8);
                b.wheel(ax, 0.5, -W / 2 + 0.32, -W / 2 - 0.01, 0.5, front, front ? 0 : 2, TIRE, DGRAY, 0xFFB0B4B8);
                b.loft(ax - 0.75, 0, floor + 0.3, W + 0.04, 0.12, ax + 0.75, 0, floor + 0.3, W + 0.04, 0.12, body);   // podběhy
            }
        }
    }

    static {
        Builder b = new Builder();
        // trup: valec, nos a zuzena zad (zad nahoru) – A320 37,6 m, prumer 3,95 m
        b.tubeX(-11, 1.98, 0, 12.5, 1.98, 0, 0, 1.03, 14, WHITE, 0);
        b.tubeX(12.5, 1.98, 0, 16.6, 1.55, -0.25, 0, 1.03, 14, WHITE, 0);
        b.tubeX(16.6, 1.55, -0.25, 18.8, 0.15, -0.55, 0, 1.0, 14, WHITE, 0);
        b.loft(15.9, 0, 0.95, 2.4, 0.42, 16.9, 0, 0.62, 2.1, 0.30, GLASS);                    // okna kokpitu
        b.tubeX(-11, 1.98, 0, -18.7, 0.30, 1.25, 0, 1.03, 14, WHITE, 0);
        b.box(0.5, 1.985, 0.55, 26, 0.02, 0.22, DGRAY).box(0.5, -1.985, 0.55, 26, 0.02, 0.22, DGRAY);   // rady oken
        b.loft(-3.5, 0, -1.55, 2.6, 1.0, 5.5, 0, -1.55, 3.2, 1.1, LGRAY);                       // podtrupi kridla
        // kridla: sip 25°, vzepeti 5°, rozpeti 34,1 m, winglety (sharklet)
        b.wing(5.4, 1.6, -1.35, 6.4, 1.5, 15.45, 27, 5, 0.45, LGRAY);
        b.wing(5.4, -1.6, -1.35, 6.4, 1.5, -15.45, 27, 5, 0.45, LGRAY);
        double tipX = 5.4 - 15.45 * Math.tan(Math.toRadians(27)), tipZ = -1.35 + 15.45 * Math.tan(Math.toRadians(5));
        b.fin(tipX - 0.1, 17.05, tipZ, 1.4, 0.5, 2.2, 40, 0.12, NAVY);
        b.fin(tipX - 0.1, -17.05, tipZ, 1.4, 0.5, 2.2, 40, 0.12, NAVY);
        // motory CFM56 na pylonech
        for (int s = -1; s <= 1; s += 2) {
            b.tubeX(1.6, 0.85, -2.35, 6.2, 1.08, -2.35, s * 5.75, 1, 12, GRAY, 0);
            b.tubeX(6.2, 1.08, -2.35, 6.45, 0.98, -2.35, s * 5.75, 1, 12, LGRAY, BLACK);
            b.tubeX(1.6, 0.6, -2.35, 0.9, 0.25, -2.35, s * 5.75, 1, 8, DGRAY, 0);
            b.loft(1.6, s * 5.75, -1.5, 0.35, 0.6, 5.0, s * 5.75, -1.5, 0.35, 0.5, LGRAY);
        }
        // ocasni plochy
        b.wing(-13.6, 0.5, 1.0, 3.7, 1.4, 6.0, 30, 6, 0.28, WHITE);
        b.wing(-13.6, -0.5, 1.0, 3.7, 1.4, -6.0, 30, 6, 0.28, WHITE);
        b.fin(-12.6, 0, 1.6, 5.6, 2.0, 5.9, 38, 0.38, NAVY);
        M_AIRLINER = b.mesh();

        b = new Builder();
        b.tubeX(-18.7, 0.4, 1.0, 18.8, 1.8, -0.3, 0, 1, 6, WHITE, 0);
        b.wing(5.4, 0, -1.35, 6.4, 1.5, 17, 27, 5, 0.5, LGRAY).wing(5.4, 0, -1.35, 6.4, 1.5, -17, 27, 5, 0.5, LGRAY);
        b.wing(-13.6, 0, 1.0, 3.7, 1.4, 6.5, 30, 6, 0.3, WHITE).wing(-13.6, 0, 1.0, 3.7, 1.4, -6.5, 30, 6, 0.3, WHITE);
        b.fin(-12.6, 0, 1.6, 5.6, 2.0, 5.9, 38, 0.4, NAVY);
        M_AIRLINER_LOW = b.mesh();

        // ---- Cessna 172: delka 8,3 m, rozpeti 11 m, horni kridlo se vzperami, pevny podvozek
        b = new Builder();
        b.loft(2.55, 0, 1.40, 1.05, 0.95, 3.55, 0, 1.38, 0.75, 0.70, WHITE);                    // kryt motoru
        b.tubeX(3.55, 0.17, 1.40, 3.95, 0.02, 1.40, 0, 1, 10, RED, 0);                         // vrtulovy kuzel
        b.tubeX(3.60, 0.95, 1.40, 3.62, 0.95, 1.40, 0, 1, 16, 0x55CFD8DC, 0x55CFD8DC);        // kotouc vrtule
        b.loft(-0.35, 0, 1.55, 1.12, 1.30, 2.55, 0, 1.45, 1.10, 1.05, WHITE);                   // kabina
        b.loft(2.05, 0, 1.98, 1.06, 0.44, 2.62, 0, 1.86, 1.0, 0.08, GLASS);                    // celni sklo
        b.box(1.0, 0.565, 1.98, 2.0, 0.02, 0.42, GLASS).box(1.0, -0.565, 1.98, 2.0, 0.02, 0.42, GLASS);   // bocni okna
        b.loft(-0.35, 0, 1.55, 1.12, 1.30, -4.35, 0, 1.78, 0.24, 0.40, WHITE);                  // trup k ocasu
        b.box(-1.8, 0.0, 1.10, 3.0, 1.10, 0.04, NAVY);                                          // pruh
        b.wing(1.95, 0.5, 2.25, 1.62, 1.12, 5.0, 0, 1.7, 0.16, WHITE).wing(1.95, -0.5, 2.25, 1.62, 1.12, -5.0, 0, 1.7, 0.16, WHITE);
        b.box(1.4, 5.52, 2.40, 1.1, 0.06, 0.12, RED).box(1.4, -5.52, 2.40, 1.1, 0.06, 0.12, GREEN);
        b.beam(1.2, 0.55, 1.05, 1.25, 2.6, 2.28, 0.07, 0.04, WHITE).beam(1.2, -0.55, 1.05, 1.25, -2.6, 2.28, 0.07, 0.04, WHITE);
        b.wing(-3.55, 0.1, 1.72, 1.05, 0.72, 1.75, 5, 0, 0.10, WHITE).wing(-3.55, -0.1, 1.72, 1.05, 0.72, -1.75, 5, 0, 0.10, WHITE);
        // křidélka (za odtokovou hranou vnějšího křídla), výškovka a směrovka – pohyblivé
        for (int sd = -1; sd <= 1; sd += 2) {
            double y0 = 2.7, z0 = 2.25 + (y0 - 0.5) * Math.tan(Math.toRadians(1.7)), x0 = 1.95 - (1.62 - 0.5 * (y0 - 0.5) / 5 * 1.0) + 0.02;
            b.surfPart(sd > 0 ? CH_AIL_R : CH_AIL_L, x0, sd * y0, z0, 0.2, sd * 2.2, 2.2 * Math.tan(Math.toRadians(1.7)));
            b.wing(x0, sd * y0, z0, 0.30, 0.28, sd * 2.2, -5, 1.7, 0.06, 0xFFECEFF1).untag();
            double ye = 0.12, xe = -3.55 - 1.05 + 0.02;
            b.surfPart(CH_ELEV, xe, sd * ye, 1.72, 0.18 * sd, 1.63, 0);
            b.wing(xe, sd * ye, 1.72, 0.34, 0.28, sd * 1.63, -6, 0, 0.05, 0xFFECEFF1).untag();
        }
        b.fin(-3.0, 0, 1.92, 1.45, 0.75, 1.30, 35, 0.10, WHITE);
        b.surfPart(CH_RUD, -4.05, 0, 2.05, -1.05 * Math.tan(Math.toRadians(30)), 0, 1.05);
        b.fin(-4.05, 0, 2.05, 0.55, 0.45, 1.05, 30, 0.11, RED).untag();
        b.beam(1.05, 0.5, 0.95, 0.95, 1.22, 0.30, 0.10, 0.05, GRAY).beam(1.05, -0.5, 0.95, 0.95, -1.22, 0.30, 0.10, 0.05, GRAY);
        b.wheel(0.95, 0.24, 1.17, 1.33, 0.24, false, 3, TIRE, WHITE, DGRAY).wheel(0.95, 0.24, -1.17, -1.33, 0.24, false, 2, TIRE, WHITE, DGRAY);
        b.beam(3.0, 0, 0.98, 3.12, 0, 0.26, 0.07, 0.07, GRAY).wheel(3.12, 0.20, -0.07, 0.07, 0.20, true, 0, TIRE, WHITE, DGRAY);
        M_PLANE = b.mesh();
        b = new Builder();                                                                       // kokpit (pilot vlevo)
        b.loft(1.98, 0, 1.60, 1.05, 0.30, 2.12, 0, 1.62, 1.05, 0.26, 0xFF2B2B2B);               // pristrojova deska
        b.box(2.10, 0, 1.76, 0.22, 1.05, 0.03, 0xFF1E1E1E);                                     // stitek
        b.box(1.96, -0.25, 1.60, 0.02, 0.36, 0.15, 0xFF37474F);                                 // pristroje
        b.beam(2.25, 0.52, 1.92, 1.92, 0.56, 2.30, 0.05, 0.05, WHITE).beam(2.25, -0.52, 1.92, 1.92, -0.56, 2.30, 0.05, 0.05, WHITE);
        b.beam(1.70, -0.25, 1.45, 1.92, -0.25, 1.62, 0.04, 0.04, BLACK).box(1.68, -0.25, 1.52, 0.03, 0.26, 0.05, BLACK);   // knipl
        M_PLANE_INT = b.mesh();

        // ---- kvadrokoptera typu DJI Mavic (0,35 m), pocatek na zemi
        b = new Builder();
        b.loft(-0.12, 0, 0.085, 0.085, 0.055, 0.12, 0, 0.088, 0.065, 0.048, 0xFF3A3F44);
        b.loft(-0.08, 0, 0.115, 0.07, 0.01, 0.07, 0, 0.115, 0.055, 0.012, 0xFF2B2F33);
        for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) {
            double mx = sx * 0.13, my = sy * 0.155;
            b.beam(sx * 0.045, sy * 0.03, 0.085, mx, my, 0.09, 0.022, 0.016, 0xFF3A3F44);
            b.cylZ(mx, my, 0.078, 0.105, 0.018, 8, BLACK);
            b.cylZ(mx, my, 0.107, 0.109, 0.075, 12, 0x5590A4AE);
            b.beam(mx, my, 0.08, mx, my, 0.0, 0.008, 0.008, 0xFF2B2F33);
            if (sx > 0) b.box(mx + 0.01, my, 0.07, 0.012, 0.012, 0.01, sy > 0 ? GREEN : RED);
        }
        b.box(0.135, 0, 0.055, 0.03, 0.04, 0.035, BLACK).tubeX(0.15, 0.012, 0.055, 0.156, 0.012, 0.055, 0, 1, 8, 0xFF1565C0, 0xFF0D47A1);
        M_DRONE = b.mesh();

        // ---- FPV dron 5" freestyle (~ 0,25 m): karbonový rám X, kamera skloněná nahoru, baterie nahoře, LED vzadu
        b = new Builder();
        b.box(0, 0, 0.012, 0.12, 0.05, 0.008, 0xFF1C1C1C);                                      // středová deska
        for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) {
            double mx = sx * 0.085, my = sy * 0.09;
            b.beam(0, 0, 0.012, mx, my, 0.012, 0.022, 0.006, 0xFF1C1C1C);                         // rameno
            b.cylZ(mx, my, 0.015, 0.035, 0.013, 8, 0xFF424242);                                   // motor
            b.cylZ(mx, my, 0.036, 0.040, 0.0635, 14, 0x66E53935);                                  // vrtule 5" (rozmazaná)
        }
        b.box(0.005, 0, 0.045, 0.07, 0.034, 0.03, 0xFF37474F);                                   // baterie 4S/6S
        b.box(0.005, 0, 0.062, 0.072, 0.03, 0.004, 0xFFFFD600);                                  // popruh
        b.box(0.055, 0, 0.03, 0.025, 0.028, 0.024, 0xFF212121);                                  // kamera v kleci
        b.box(0.069, 0, 0.034, 0.004, 0.012, 0.012, 0xFF0D47A1);                                 // objektiv
        b.beam(-0.05, 0.01, 0.06, -0.09, 0.012, 0.12, 0.003, 0.003, 0xFF111111);                // anténa
        b.box(-0.062, 0, 0.012, 0.004, 0.03, 0.006, RED);                                        // LED
        M_FPV5 = b.mesh();

        // ---- robot MAROS: ctyrkolovy diferencialni podvozek s LiDARem a telefonem na stozaru
        b = new Builder();
        b.box(0, 0, 0.125, 0.46, 0.30, 0.10, ORANGE).box(-0.02, 0, 0.185, 0.36, 0.26, 0.02, BLACK);
        b.box(0.24, 0, 0.10, 0.025, 0.29, 0.05, DGRAY).box(-0.24, 0, 0.10, 0.025, 0.29, 0.05, DGRAY);
        for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) {
            b.wheel(sx * 0.16, 0.065, sy * 0.165, sy * 0.225, 0.065, false, (sx > 0 ? 0 : 2) + (sy > 0 ? 1 : 0), TIRE, GRAY, 0xFFFF9800);
        }
        b.cylZ(0.07, 0, 0.195, 0.235, 0.05, 12, 0xFF263238).cylZ(0.07, 0, 0.235, 0.25, 0.038, 10, BLACK);
        b.box(-0.13, 0, 0.27, 0.025, 0.025, 0.15, DGRAY).box(-0.13, 0, 0.375, 0.01, 0.075, 0.15, BLACK);
        b.box(-0.124, 0.02, 0.43, 0.004, 0.012, 0.012, 0xFF90CAF9);
        b.box(0.255, 0.09, 0.115, 0.006, 0.03, 0.018, LAMP).box(0.255, -0.09, 0.115, 0.006, 0.03, 0.018, LAMP);
        M_ROBOT = b.mesh();

        // ---- RC auto 1:10 (cestovni karoserie, rozvor 0,26 m)
        b = new Builder();
        b.box(0, 0, 0.028, 0.40, 0.17, 0.006, BLACK);
        int rcBody = 0xFF1E88E5;
        b.loft(-0.215, 0, 0.068, 0.19, 0.05, 0.11, 0, 0.068, 0.2, 0.056, rcBody);
        b.loft(0.11, 0, 0.068, 0.2, 0.056, 0.225, 0, 0.052, 0.18, 0.026, rcBody);
        b.loft(-0.11, 0, 0.115, 0.16, 0.04, 0.055, 0, 0.11, 0.155, 0.035, GLASS);
        b.loft(0.055, 0, 0.11, 0.155, 0.035, 0.11, 0, 0.098, 0.17, 0.006, GLASS);
        b.box(-0.06, 0, 0.134, 0.09, 0.14, 0.006, rcBody);
        b.box(-0.205, 0, 0.14, 0.05, 0.2, 0.005, 0xFF0D47A1).box(-0.205, 0.07, 0.115, 0.03, 0.004, 0.045, 0xFF0D47A1).box(-0.205, -0.07, 0.115, 0.03, 0.004, 0.045, 0xFF0D47A1);
        for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) b.wheel(sx * 0.13, 0.034, sy * 0.082, sy * 0.112, 0.034, sx > 0, (sx > 0 ? 0 : 2) + (sy > 0 ? 1 : 0), TIRE, RIM, 0xFFFFD600);
        b.box(0.225, 0.06, 0.055, 0.004, 0.03, 0.012, LAMP).box(0.225, -0.06, 0.055, 0.004, 0.03, 0.012, LAMP);
        b.box(-0.217, 0.07, 0.07, 0.004, 0.03, 0.012, TAIL).box(-0.217, -0.07, 0.07, 0.004, 0.03, 0.012, TAIL);
        M_RC = b.mesh();

        // ---- osobni auto: sportovni liftback (5,01 x 1,95 x 1,42 m, rozvor 2,93 m, kola 21"), bez znacek
        b = new Builder();
        int car = 0xFF6E7478, CB = 0xFF1B1D1F;
        b.loft(-2.5, 0, 0.6, 1.86, 0.48, -2.05, 0, 0.64, 1.95, 0.62, car);                      // zadni naraznik
        b.box(-0.1, 0, 0.64, 3.9, 1.95, 0.62, car);                                              // spodek
        b.loft(1.85, 0, 0.64, 1.95, 0.62, 2.5, 0, 0.55, 1.86, 0.4, car);                         // predek (nizky)
        b.box(-0.1, 0, 0.3, 3.9, 1.7, 0.08, BLACK);                                              // podvozek
        b.loft(-2.4, 0, 0.98, 1.6, 0.06, -0.7, 0, 1.24, 1.42, 0.38, GLASS);                      // dlouhe zadni okno (liftback)
        b.box(-0.2, 0, 1.25, 1.05, 1.42, 0.36, car);                                             // strecha
        b.box(-0.35, 0.722, 1.18, 1.45, 0.02, 0.28, GLASS).box(-0.35, -0.722, 1.18, 1.45, 0.02, 0.28, GLASS);   // bocni okna
        b.loft(0.32, 0, 1.25, 1.42, 0.36, 1.45, 0, 0.97, 1.7, 0.04, GLASS);                      // celni sklo (sikme)
        b.box(-0.35, 0.73, 1.33, 1.6, 0.03, 0.04, CB).box(-0.35, -0.73, 1.33, 1.6, 0.03, 0.04, CB);   // cerne listy
        for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) {
            b.loft(sx * 1.465 - 0.5, sy * 0.92, 0.72, 0.12, 0.28, sx * 1.465 + 0.5, sy * 0.92, 0.72, 0.12, 0.28, car);   // rozsirene blatniky
            b.wheel(sx * 1.465, 0.36, sy * 0.72, sy * 0.97, 0.36, sx > 0, (sx > 0 ? 0 : 2) + (sy > 0 ? 1 : 0), TIRE, 0xFF3A3D40, 0xFFB0B4B8);   // kolo 21": tmavý disk, světlé paprsky
            b.cylY(sx * 1.465, 0.36, sy * 0.70, sy * 0.72, 0.2, 10, 0xFF8D2A1E, 0xFF8D2A1E);   // brzdový kotouč a třmen
        }
        b.box(2.45, 0.66, 0.78, 0.04, 0.42, 0.06, LAMP).box(2.45, -0.66, 0.78, 0.04, 0.42, 0.06, LAMP);   // uzke svetlomety
        b.box(2.5, 0, 0.5, 0.03, 1.2, 0.3, CB);                                                  // velka cerna mrizka a sani
        b.box(2.47, 0.75, 0.42, 0.03, 0.3, 0.16, CB).box(2.47, -0.75, 0.42, 0.03, 0.3, 0.16, CB);
        b.box(-2.5, 0, 0.88, 0.04, 1.7, 0.06, TAIL);                                             // svetelny pruh vzadu
        b.box(-2.52, 0, 0.42, 0.03, 1.3, 0.14, CB);                                              // difuzor
        b.cylY(-2.52, 0.4, 0.5, 0.72, 0.07, 8, 0xFF9E9E9E, BLACK).cylY(-2.52, 0.4, -0.72, -0.5, 0.07, 8, 0xFF9E9E9E, BLACK);  // ovalne vyfuky
        b.box(-2.3, 0, 1.0, 0.25, 1.3, 0.03, car);                                               // spoiler na vika
        b.box(0.95, 1.03, 1.03, 0.12, 0.18, 0.1, CB).box(0.95, -1.03, 1.03, 0.12, 0.18, 0.1, CB);
        // detaily podle skutečného auta: kliky, spáry dveří, prahy, sloupky, SPZ, mlhovky, stěrače, ploutvička antény, zaoblení kapoty
        for (int sd = -1; sd <= 1; sd += 2) {
            b.box(0.25, sd * 0.978, 0.98, 0.18, 0.02, 0.035, 0xFFB0B4B8).box(-0.95, sd * 0.978, 0.98, 0.18, 0.02, 0.035, 0xFFB0B4B8);   // kliky
            b.box(0.55, sd * 0.977, 0.85, 0.012, 0.01, 0.62, CB).box(-0.55, sd * 0.977, 0.85, 0.012, 0.01, 0.62, CB).box(-1.62, sd * 0.977, 0.85, 0.012, 0.01, 0.62, CB);   // spáry
            b.box(-0.1, sd * 0.96, 0.36, 2.2, 0.06, 0.1, CB);                                   // prah
            b.box(-0.35, sd * 0.722, 1.18, 0.08, 0.025, 0.3, CB);                                 // B-sloupek
            b.box(2.47, sd * 0.62, 0.36, 0.03, 0.16, 0.06, LAMP);                                 // mlhovky
            b.loft(1.3, sd * 0.9, 0.95, 0.15, 0.06, 2.4, sd * 0.84, 0.86, 0.14, 0.05, car);      // zaoblená hrana kapoty
            b.beam(1.40, sd * 0.05, 0.99, 1.33, sd * 0.62, 1.04, 0.02, 0.012, BLACK);            // stěrač
        }
        b.box(2.53, 0, 0.62, 0.015, 0.52, 0.12, 0xFFF5F5F5).box(2.536, -0.23, 0.62, 0.006, 0.05, 0.11, 0xFF1565C0);   // SPZ vpředu
        b.box(-2.535, 0, 0.66, 0.015, 0.52, 0.12, 0xFFF5F5F5).box(-2.541, -0.23, 0.66, 0.006, 0.05, 0.11, 0xFF1565C0);
        b.loft(-0.75, 0, 1.45, 0.06, 0.08, -0.45, 0, 1.43, 0.05, 0.02, CB);                    // ploutvička antény
        b.box(2.45, 0, 0.27, 0.06, 1.6, 0.05, CB);                                               // spodní spoiler
        M_CAR = b.mesh();
        b = new Builder();                                                                       // interier (ridic vlevo)
        b.loft(0.62, 0, 0.86, 1.6, 0.18, 1.02, 0, 0.92, 1.6, 0.06, 0xFF262626);                  // palubni deska
        b.box(0.66, -0.37, 0.92, 0.03, 0.30, 0.14, 0xFF101010);                                  // pristroje
        b.beam(0.50, -0.55, 0.96, 0.50, -0.19, 0.96, 0.035, 0.035, 0xFF111111).beam(0.50, -0.55, 1.12, 0.50, -0.19, 1.12, 0.035, 0.035, 0xFF111111);
        b.beam(0.50, -0.55, 0.96, 0.50, -0.55, 1.12, 0.035, 0.035, 0xFF111111).beam(0.50, -0.19, 0.96, 0.50, -0.19, 1.12, 0.035, 0.035, 0xFF111111);
        b.beam(1.15, 0.72, 0.98, 0.28, 0.70, 1.46, 0.07, 0.07, car).beam(1.15, -0.72, 0.98, 0.28, -0.70, 1.46, 0.07, 0.07, car);   // A-sloupky
        b.box(0.75, 0, 1.42, 0.02, 0.22, 0.06, 0xFF222222);                                      // zrcatko
        M_CAR_INT = b.mesh();

        // ---- motorka (cestovni naked, rozvor 1,45 m) s jezdcem v helme
        b = new Builder();
        int MB = 0xFF1565C0;
        b.cylY(-0.72, 0.31, -0.07, 0.07, 0.31, 16, TIRE, 0xFF757575).cylY(0.73, 0.3, -0.06, 0.06, 0.3, 16, TIRE, 0xFF757575);
        b.loft(-0.35, 0, 0.5, 0.3, 0.38, 0.25, 0, 0.5, 0.34, 0.4, 0xFF37474F);                   // motor
        b.loft(0.05, 0, 0.88, 0.3, 0.2, 0.5, 0, 0.92, 0.26, 0.18, MB);                          // nadrz
        b.loft(-0.55, 0, 0.86, 0.26, 0.1, 0.05, 0, 0.86, 0.3, 0.1, 0xFF212121);                 // sedlo
        b.loft(-0.85, 0, 0.84, 0.12, 0.08, -0.55, 0, 0.85, 0.24, 0.12, MB);                      // zadni blatnik
        b.limb(0.55, 0, 1.05, 0.73, 0, 0.3, 0.03, 0.03, 6, 0xFF9E9E9E);                           // vidlice
        b.limb(-0.3, 0.1, 0.45, -0.72, 0.1, 0.31, 0.03, 0.03, 6, 0xFF424242);                     // kyvka
        b.limb(-0.2, 0.18, 0.4, -0.85, 0.18, 0.5, 0.045, 0.05, 8, 0xFFB0BEC5);                     // vyfuk
        b.limb(0.5, -0.36, 1.1, 0.5, 0.36, 1.1, 0.015, 0.015, 6, 0xFF212121);                      // riditka
        b.limb(0.66, 0, 1.0, 0.72, 0, 1.0, 0.09, 0.08, 10, LAMP);                                   // svetlo
        b.box(-0.88, 0, 0.88, 0.03, 0.12, 0.05, TAIL);
        rider(b, new double[] { -0.25, 0, 0.98 }, new double[] { 0.12, 0, 1.45 },
                new double[][] { { -0.05, -0.2, 0.42 }, { -0.05, 0.2, 0.42 } }, new double[][] { { 0.48, -0.32, 1.12 }, { 0.48, 0.32, 1.12 } }, true, 0xFF212121);
        M_MOTO = b.mesh();

        // ---- stihacka typu F-22 (delka 18,9 m, rozpeti 13,6 m), pocatek pod stredem na zemi
        b = new Builder();
        int JG = 0xFF8A939A, JD = 0xFF6B747B, JC = 0xFF6D5F2E;
        double zc = 1.95;
        b.loft(9.45, 0, zc, 0.06, 0.05, 6.0, 0, zc, 1.25, 1.0, JG);                                // nos
        b.loft(6.0, 0, zc, 1.25, 1.0, 3.0, 0, zc, 1.7, 1.15, JG);
        b.loft(6.1, 0, zc + 0.62, 0.15, 0.08, 4.4, 0, zc + 0.85, 0.85, 0.5, JC);                    // kabina
        b.loft(4.4, 0, zc + 0.85, 0.85, 0.5, 2.6, 0, zc + 0.6, 0.6, 0.25, JC);
        b.loft(3.0, 0, zc, 3.3, 1.15, -1.5, 0, zc, 3.8, 1.1, JG);                                   // stred trupu s naporniky
        b.loft(-1.5, 0, zc, 3.8, 1.1, -7.6, 0, zc, 2.6, 0.85, JG);
        for (int sd = -1; sd <= 1; sd += 2) {
            b.loft(4.0, sd * 1.5, zc - 0.15, 0.9, 1.0, 2.6, sd * 1.6, zc - 0.1, 1.0, 1.05, JG);      // naporniky (kosoctverec)
            b.box(4.02, sd * 1.5, zc - 0.15, 0.04, 0.7, 0.75, 0xFF1C1F22);
            b.loft(-7.6, sd * 0.68, zc, 1.0, 0.8, -8.7, sd * 0.68, zc, 0.95, 0.55, JD);            // trysky
            b.box(-8.72, sd * 0.68, zc, 0.04, 0.8, 0.45, 0xFF2B2B2B);
        }
        b.wing(2.4, 1.7, zc - 0.1, 6.2, 1.2, 5.1, 42, -2, 0.3, JG).wing(2.4, -1.7, zc - 0.1, 6.2, 1.2, -5.1, 42, -2, 0.3, JG);
        b.surfPart(CH_EVN_R, -6.4, 1.2, zc - 0.05, 0, 1, 0).wing(-5.4, 1.2, zc - 0.05, 2.9, 1.0, 2.7, 42, 0, 0.16, JD).untag();       // celopohyblivé stabilizátory (výškovka + klonění)
        b.surfPart(CH_EVN_L, -6.4, -1.2, zc - 0.05, 0, -1, 0).wing(-5.4, -1.2, zc - 0.05, 2.9, 1.0, -2.7, 42, 0, 0.16, JD).untag();
        b.ctrlWing(CH_AIL_R, 2.4, 1.7, zc - 0.1, 6.2, 1.2, 5.1, 42, -2, 0.45, 0.95, 0.55, 0.08, JD).ctrlWing(CH_AIL_L, 2.4, -1.7, zc - 0.1, 6.2, 1.2, -5.1, 42, -2, 0.45, 0.95, 0.55, 0.08, JD);
        b.finCant(-3.6, 1.5, zc + 0.5, 3.4, 1.3, 2.6, 40, 0.16, 28, JD).finCant(-3.6, -1.5, zc + 0.5, 3.4, 1.3, 2.6, 40, 0.16, 28, JD);
        for (int sd = -1; sd <= 1; sd += 2) {                                                       // směrovky na odtokové hraně skloněných kýlů
            double xLE = -3.6, y = sd * 1.5, z = zc + 0.5, cr = 3.4, ct = 1.3, h = 2.6, ca = Math.toRadians(28);
            double xt = xLE - h * Math.tan(Math.toRadians(40)), ax = xLE - cr, bx = xt - ct, by = y + sd * h * Math.sin(ca), bz = z + h * Math.cos(ca);
            b.surfPart(CH_RUD, ax, y, z, bx - ax, by - y, bz - z);
            b.finCant(ax - 0.01, y, z, 0.7, 0.45, h * 0.95, Math.toDegrees(Math.atan2(ax - bx, h)), 0.1, 28, JG).untag();
        }
        for (double[] q : JET_MSL) b.box(q[0], q[1], q[2] + 0.22, 1.2, 0.06, 0.25, JD);            // zavesy
        for (double[] q : JET_BOMB) b.box(q[0], q[1], q[2] + 0.3, 1.4, 0.08, 0.3, JD);
        M_JET = b.mesh();
        b = new Builder();                                                                            // podvozek (jen na zemi a nizko)
        b.beam(6.2, 0, 1.45, 6.3, 0, 0.32, 0.12, 0.12, LGRAY).cylY(6.3, 0.32, -0.08, 0.08, 0.32, 10, TIRE, GRAY);
        for (int sd = -1; sd <= 1; sd += 2) b.beam(-0.8, sd * 1.4, 1.45, -0.9, sd * 1.75, 0.4, 0.14, 0.14, LGRAY).cylY(-0.9, 0.4, sd * 1.65, sd * 1.9, 0.4, 10, TIRE, GRAY);
        M_JET_GEAR = b.mesh();
        b = new Builder();                                                                            // rizena strela (3 m)
        b.tubeX(-1.5, 0.065, 0, 1.25, 0.065, 0, 0, 1, 8, 0xFFECEFF1, 0xFF424242);
        b.tubeX(1.25, 0.065, 0, 1.6, 0.0, 0, 0, 1, 8, 0xFF90A4AE, 0);
        for (int k = 0; k < 4; k++) { double a = k * Math.PI / 2; b.beam(-1.5, Math.cos(a) * 0.06, Math.sin(a) * 0.06, -1.15, Math.cos(a) * 0.2, Math.sin(a) * 0.2, 0.02, 0.01, 0xFF90A4AE); }
        M_MISSILE = b.mesh();
        b = new Builder();                                                                            // bomba (2 m)
        b.tubeX(-0.7, 0.13, 0, 0.6, 0.18, 0, 0, 1, 10, 0xFF5B6440, 0);
        b.tubeX(0.6, 0.18, 0, 1.05, 0.03, 0, 0, 1, 10, 0xFF5B6440, 0);
        b.tubeX(-0.7, 0.13, 0, -1.0, 0.06, 0, 0, 1, 10, 0xFF4A5234, 0xFF2E3320);
        for (int k = 0; k < 4; k++) { double a = Math.PI / 4 + k * Math.PI / 2; b.beam(-1.0, Math.cos(a) * 0.05, Math.sin(a) * 0.05, -0.75, Math.cos(a) * 0.26, Math.sin(a) * 0.26, 0.02, 0.012, 0xFF4A5234); }
        M_BOMB = b.mesh();

        // ---- bitevni vrtulnik (vlastni navrh: tandemovy kokpit, kratka kridla s raketnicemi, kanon pod nosem)
        b = new Builder();
        int HC = 0xFF4E5B49, HD = 0xFF39433A;
        b.loft(2.2, 0, 1.45, 1.25, 1.55, 4.6, 0, 1.2, 0.9, 1.05, HC);                              // predek
        b.loft(4.6, 0, 1.2, 0.9, 1.05, 5.9, 0, 1.0, 0.25, 0.35, HC);                               // nos
        b.loft(-1.6, 0, 1.6, 1.35, 1.75, 2.2, 0, 1.45, 1.25, 1.55, HC);                            // trup
        b.loft(1.2, 0, 2.45, 0.85, 0.5, 4.3, 0, 1.95, 0.75, 0.3, GLASS);                           // kokpit (tandem)
        b.box(2.75, 0, 2.47, 0.06, 0.86, 0.4, HD);                                                 // ram mezi sedadly
        b.loft(-1.6, 0, 1.75, 1.1, 1.2, -1.6, 0, 2.55, 0.7, 0.4, HD);                              // motory nad trupem
        b.loft(-0.9, 0, 2.6, 1.3, 0.55, 1.7, 0, 2.65, 1.0, 0.5, HD);
        b.cylZ(0.4, 0, 2.6, 3.05, 0.14, 8, BLACK);                                                 // hridel rotoru
        b.loft(-1.6, 0, 1.75, 1.0, 1.1, -8.0, 0, 2.05, 0.32, 0.38, HC);                            // ocasni nosnik
        b.fin(-7.2, 0, 2.1, 1.6, 0.9, 1.6, 35, 0.12, HC);                                          // kyl
        b.wing(-6.6, 0.15, 2.05, 0.8, 0.5, 1.2, 10, 0, 0.08, HC).wing(-6.6, -0.15, 2.05, 0.8, 0.5, -1.2, 10, 0, 0.08, HC);
        b.wing(1.6, 0.6, 1.3, 1.1, 0.8, 1.6, 5, -6, 0.14, HC).wing(1.6, -0.6, 1.3, 1.1, 0.8, -1.6, 5, -6, 0.14, HC);   // kratka kridla
        for (double[] q : HELI_POD) {                                                              // raketnice (19 trubic v jednom valci)
            b.tubeX(q[0] - 1.0, 0.26, q[2], q[0] + 0.7, 0.26, q[2], q[1], 1, 10, HD, BLACK);
            b.box(q[0] - 0.15, q[1], q[2] + 0.3, 0.5, 0.08, 0.3, HD);
        }
        b.cylZ(5.0, 0, 0.55, 0.85, 0.22, 8, HD);                                                   // vez kanonu
        b.tubeX(5.0, 0.05, 0.55, 6.6, 0.04, 0.55, 0, 1, 6, BLACK, BLACK);
        for (int sd = -1; sd <= 1; sd += 2) {                                                      // ostruhy (lyze)
            b.beam(-1.4, sd * 1.15, 0.12, 3.2, sd * 1.15, 0.12, 0.09, 0.09, BLACK);
            b.beam(-0.6, sd * 0.5, 0.95, -0.6, sd * 1.15, 0.12, 0.07, 0.07, BLACK).beam(2.2, sd * 0.5, 0.95, 2.2, sd * 1.15, 0.12, 0.07, 0.07, BLACK);
        }
        b.box(-8.05, 0, 2.05, 0.06, 0.14, 0.14, TAIL);
        M_HELI = b.mesh();
        // ---- utocny dron (delta 2,5 m, delka 3,5 m, tlacna vrtule) – terc v cvicnem naletu
        b = new Builder();
        b.tubeX(-1.5, 0.22, 0, 1.7, 0.18, 0, 0, 1, 8, 0xFF5F6368, 0xFF3C4043);
        b.tubeX(1.7, 0.18, 0, 2.0, 0.0, 0, 0, 1, 8, 0xFF5F6368, 0);
        b.wing(1.2, 0.15, 0, 2.6, 0.3, 1.2, 55, 0, 0.08, 0xFF6B7075).wing(1.2, -0.15, 0, 2.6, 0.3, -1.2, 55, 0, 0.08, 0xFF6B7075);
        b.fin(-0.95, 1.33, 0, 0.35, 0.25, 0.45, 20, 0.04, 0xFF6B7075).fin(-0.95, -1.33, 0, 0.35, 0.25, 0.45, 20, 0.04, 0xFF6B7075);
        b.box(-1.6, 0, 0, 0.04, 0.9, 0.08, BLACK);
        M_ATKDRONE = b.mesh();
        // ---- FPV dron (kvadrokoptera X, rozpeti ~0,5 m, 7" vrtule) – terc v cvicnem naletu
        b = new Builder();
        b.box(0, 0, 0.04, 0.22, 0.09, 0.04, 0xFF263238);                                         // ram
        b.box(-0.02, 0, 0.09, 0.14, 0.06, 0.05, 0xFFFFA000);                                      // baterie
        b.box(0.12, 0, 0.05, 0.04, 0.04, 0.04, BLACK);                                            // kamera
        b.box(-0.02, 0, -0.01, 0.16, 0.07, 0.05, 0xFF556B2F);                                     // naklad pod ramem
        b.beam(-0.12, 0, 0.08, -0.2, 0, 0.18, 0.01, 0.01, BLACK);                                 // anteny
        for (int i = 0; i < 4; i++) {
            double sx = (i & 1) == 0 ? 1 : -1, sy = (i & 2) == 0 ? 1 : -1, mx = sx * 0.17, my = sy * 0.17;
            b.beam(0, 0, 0.04, mx, my, 0.04, 0.025, 0.012, 0xFF263238);                               // rameno
            b.cylZ(mx, my, 0.04, 0.08, 0.022, 8, 0xFF90A4AE);                                         // motor
            b.cylZ(mx, my, 0.08, 0.085, 0.09, 12, 0xFF37474F);                                        // vrtule (kotouc)
        }
        M_FPV = b.mesh();
        // ---- strela s plochymi kridly (6,5 m) – terc v cvicnem naletu
        b = new Builder();
        b.tubeX(-3.0, 0.26, 0, 2.6, 0.26, 0, 0, 1, 10, 0xFFB0B5B9, 0xFF3C4043);
        b.tubeX(2.6, 0.26, 0, 3.4, 0.0, 0, 0, 1, 10, 0xFF8D9399, 0);
        b.wing(0.3, 0.2, -0.05, 0.6, 0.45, 1.3, 15, 0, 0.05, 0xFF8D9399).wing(0.3, -0.2, -0.05, 0.6, 0.45, -1.3, 15, 0, 0.05, 0xFF8D9399);
        b.fin(-2.5, 0, 0.2, 0.6, 0.3, 0.55, 35, 0.04, 0xFF8D9399);
        b.box(-2.9, 0, -0.3, 0.4, 0.3, 0.22, 0xFF3C4043);
        M_CRUISE = b.mesh();

        // ---- tramvaj (Skoda 13T / Vario: 3 clanky, ~31 m, 2,46 m, cervena s bilym pruhem)
        int tred = 0xFFC62828, cream = 0xFFF5F0E1;
        b = new Builder();
        coachRail = true;
        coach(b, 10.6, 9.6, 2.46, 2.9, 0.4, tred, cream, 2, true, false);
        coach(b, 0, 10.4, 2.46, 2.9, 0.4, tred, cream, 2, false, false);
        coach(b, -10.6, 9.6, 2.46, 2.9, 0.4, tred, cream, 2, false, true);
        b.box(5.25, 0, 1.85, 0.8, 2.2, 2.6, DGRAY).box(-5.25, 0, 1.85, 0.8, 2.2, 2.6, DGRAY);           // mechy klouby
        b.beam(0, 0.5, 3.45, 0.9, 0, 4.4, 0.05, 0.05, BLACK).beam(0.9, 0, 4.4, 0, -0.5, 3.45, 0.05, 0.05, BLACK);   // sberac
        b.box(0.9, 0, 4.42, 0.12, 1.4, 0.04, DGRAY);
        coachRail = false;
        M_TRAM = b.mesh();
        // ---- trolejbus (Skoda 27Tr, 12 m, zelena) se sberaci
        b = new Builder();
        coach(b, 0, 12, 2.55, 2.75, 0.35, 0xFF2E7D32, WHITE, 2, true, true);
        b.beam(-1.5, 0.35, 3.25, 4.5, 0.35, 5.0, 0.05, 0.05, BLACK).beam(-1.5, -0.35, 3.25, 4.5, -0.35, 5.0, 0.05, 0.05, BLACK);
        M_TROLLEY = b.mesh();
        // ---- autobus MHD (12 m, modra / bila)
        b = new Builder();
        coach(b, 0, 12, 2.55, 2.8, 0.35, 0xFF1565C0, WHITE, 2, true, true);
        M_BUS = b.mesh();
        // ---- regionalni autobus (12 m, oranzovo-bila)
        b = new Builder();
        coach(b, 0, 12, 2.55, 3.0, 0.4, 0xFFF2F4F5, 0xFFEF6C00, 2, true, true);
        M_REGBUS = b.mesh();
        // ---- vlak (elektricka jednotka 2 vozy, 2 x 26 m, modrobila CD)
        b = new Builder();
        coachRail = true;
        coach(b, 13.2, 26, 2.82, 3.2, 1.1, 0xFFE8ECEF, 0xFF1E5FB4, 2, true, false);
        coach(b, -13.2, 26, 2.82, 3.2, 1.1, 0xFFE8ECEF, 0xFF1E5FB4, 2, false, true);
        b.loft(26.2, 0, 2.7, 2.6, 3.0, 27.2, 0, 2.4, 1.6, 2.0, 0xFF1E5FB4);                              // nos
        b.beam(8, 0.6, 4.4, 9.2, 0, 5.4, 0.05, 0.05, BLACK).beam(9.2, 0, 5.4, 8, -0.6, 4.4, 0.05, 0.05, BLACK);
        coachRail = false;
        M_TRAIN = b.mesh();
    }

    // ------------------------------------------------------------ kresleni

    private static final double D2R = Math.PI / 180;
    private static int[] order = new int[256];
    private static long[] keys = new long[256];
    private static double[] depth = new double[256];
    private static float[] sp = new float[512];
    private static final float[] pt = new float[3];

    /** Bez stinovani: barva plochy beze zmeny (pozadavek – zadne svetlo ani zatmavovani). */
    public static final boolean SHADING = false;
    /** Budovy (OSM v simulaci a 3D mape): stinovani sten podle pevneho svetla (ne podle slunce) – plasticke, ne mdle. */
    public static final boolean BLD_SHADING = true;

    public static int shade(int col, double s) {
        if (!SHADING) return col;
        s = Math.max(0.3, Math.min(1.2, s));
        int r = (int) Math.min(255, ((col >> 16) & 255) * s), g = (int) Math.min(255, ((col >> 8) & 255) * s), b = (int) Math.min(255, (col & 255) * s);
        return (col & 0xFF000000) | (r << 16) | (g << 8) | b;
    }

    // ============================================================ honička: policejní auto a policejní vrtulník (2 fáze majáků)
    /** Policejní auto (kombi ~ 4,7 × 1,8 m, bílá, modrý a reflexní žlutozelený pruh, maják); A / B = střídání modrých světel. */
    public static final Mesh M_POLICE_A, M_POLICE_B;
    /** Policejní vrtulník (~ EC135, modrostříbrný); A / B = záblesk protisrážkových světel. Rotor: {@link #heliRotor} v měřítku 0,75. */
    public static final Mesh M_PHELI_A, M_PHELI_B;
    static final int P_ON = 0xFF2E6BFF, P_OFF = 0xFF0B1E52, P_NEON = 0xFFC6E000, P_BLUE = 0xFF0D47A1, P_HB = 0xFF1565C0, P_HS = 0xFFD5DDE2;
    static Mesh police(boolean a) {
        Builder b = new Builder();
        b.loft(-2.35, 0, 0.62, 1.72, 0.46, -2.0, 0, 0.64, 1.8, 0.58, WHITE);                    // zadek
        b.box(-0.2, 0, 0.64, 3.6, 1.8, 0.58, WHITE);                                             // spodek karoserie
        b.loft(1.6, 0, 0.64, 1.8, 0.58, 2.35, 0, 0.56, 1.7, 0.4, WHITE);                         // předek
        b.box(-0.25, 0.905, 0.6, 4.1, 0.012, 0.15, P_BLUE).box(-0.25, -0.905, 0.6, 4.1, 0.012, 0.15, P_BLUE);   // pruhy
        b.box(-0.25, 0.907, 0.72, 4.1, 0.012, 0.08, P_NEON).box(-0.25, -0.907, 0.72, 4.1, 0.012, 0.08, P_NEON);
        b.box(-0.75, 0, 1.17, 2.5, 1.6, 0.46, GLASS);                                            // kabina
        b.loft(0.5, 0, 1.17, 1.6, 0.46, 1.25, 0, 0.95, 1.7, 0.03, GLASS);                       // čelní sklo
        b.box(-0.8, 0, 1.42, 2.35, 1.56, 0.05, WHITE);                                           // střecha
        b.box(-0.45, 0, 1.47, 0.36, 1.2, 0.05, BLACK);                                           // maják
        b.box(-0.45, 0.32, 1.56, 0.3, 0.55, 0.13, a ? P_ON : P_OFF).box(-0.45, -0.32, 1.56, 0.3, 0.55, 0.13, a ? P_OFF : P_ON);
        b.box(2.37, 0.16, 0.5, 0.02, 0.2, 0.06, a ? P_OFF : P_ON).box(2.37, -0.16, 0.5, 0.02, 0.2, 0.06, a ? P_ON : P_OFF);   // modrá v masce
        b.box(2.33, 0.6, 0.72, 0.04, 0.34, 0.12, LAMP).box(2.33, -0.6, 0.72, 0.04, 0.34, 0.12, LAMP);
        b.box(-2.36, 0.64, 0.78, 0.03, 0.26, 0.16, TAIL).box(-2.36, -0.64, 0.78, 0.03, 0.26, 0.16, TAIL);
        b.box(-2.38, 0, 0.42, 0.06, 1.7, 0.14, BLACK).box(2.38, 0, 0.42, 0.06, 1.7, 0.14, BLACK);   // nárazníky
        for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) b.wheel(sx * 1.4, 0.33, sy * 0.72, sy * 0.95, 0.33, sx > 0, (sx > 0 ? 0 : 2) + (sy > 0 ? 1 : 0), TIRE, RIM, 0xFFE0E0E0);
        b.box(0.55, 0.92, 1.08, 0.12, 0.16, 0.09, BLACK).box(0.55, -0.92, 1.08, 0.12, 0.16, 0.09, BLACK);   // zrcátka
        b.box(-0.3, 0.902, 0.95, 0.04, 0.01, 0.4, 0xFF263238).box(-0.3, -0.902, 0.95, 0.04, 0.01, 0.4, 0xFF263238);   // spáry dveří
        b.box(0.9, 0.902, 0.95, 0.04, 0.01, 0.4, 0xFF263238).box(0.9, -0.902, 0.95, 0.04, 0.01, 0.4, 0xFF263238);
        return b.mesh();
    }
    static Mesh policeHeli(boolean a) {
        Builder b = new Builder();
        b.loft(-1.4, 0, 1.0, 1.6, 0.9, 1.4, 0, 1.0, 1.7, 0.95, P_HB);                            // trup dole modrý
        b.loft(-1.2, 0, 1.75, 1.5, 0.6, 1.1, 0, 1.75, 1.6, 0.6, P_HS);                           // horní stříbrná část
        b.loft(1.4, 0, 1.25, 1.6, 1.45, 2.6, 0, 1.05, 0.7, 0.75, GLASS);                         // prosklená příď
        b.box(-0.2, 0, 2.15, 1.4, 1.0, 0.22, P_HS);                                              // kapota motorů
        b.cylZ(0.3, 0, 2.2, 2.32, 0.1, 8, BLACK);                                                // stožár rotoru (náboj 0,3 / 2,29)
        b.loft(-1.4, 0, 1.4, 0.7, 0.6, -6.3, 0, 1.6, 0.26, 0.28, P_HB);                          // ocasní nosník
        b.box(-2.6, 0, 1.5, 1.4, 0.56, 0.12, P_NEON);                                            // reflexní pruh
        b.box(-6.3, 0, 1.95, 0.9, 0.12, 1.1, P_HB);                                              // ploutev
        b.box(-4.9, 0, 1.55, 0.4, 2.0, 0.06, P_HS);                                              // stabilizátor
        b.box(-4.9, 1.02, 1.55, 0.2, 0.05, 0.1, 0xFF00E676).box(-4.9, -1.02, 1.55, 0.2, 0.05, 0.1, 0xFFFF1744);   // poziční
        b.box(-6.3, 0, 2.55, 0.2, 0.14, 0.08, a ? 0xFFFF5252 : 0xFF5A1010);                     // protisrážkový záblesk
        b.box(-0.1, 0, 0.52, 0.3, 0.2, 0.06, a ? 0xFFFFFFFF : 0xFF6A6A6A);
        for (int sd = -1; sd <= 1; sd += 2) {                                                    // ližiny
            b.beam(-1.3, sd * 1.0, 0.06, 1.8, sd * 1.0, 0.06, 0.08, 0.08, BLACK);
            b.beam(-0.7, sd * 0.6, 0.6, -0.7, sd * 1.0, 0.06, 0.06, 0.06, BLACK).beam(1.0, sd * 0.6, 0.6, 1.0, sd * 1.0, 0.06, 0.06, 0.06, BLACK);
        }
        b.box(1.7, 0, 0.45, 0.3, 0.3, 0.22, BLACK);                                              // reflektor pod přídí
        b.box(1.86, 0, 0.45, 0.02, 0.24, 0.18, LAMP);
        return b.mesh();
    }
    static { M_POLICE_A = police(true); M_POLICE_B = police(false); M_PHELI_A = policeHeli(true); M_PHELI_B = policeHeli(false); }
    static { M_JET_E = new Mesh(M_JET, 0xFF8A8F7A); M_HELI_E = new Mesh(M_HELI, 0xFF6B6A4A); }   // nepřítel: šedozelená / khaki

    /**
     * Nakresli model v (e, n, u) natoceny kurzem/klopenim/naklonem [st], zvetseny scale; kamera v (ce, cn, cu) pro odvracene steny;
     * (lx, ly, lz) = smer ke svetlu. Vola se z UI vlakna.
     */
    public static void draw(Canvas c, Paint p, Path pth, Proj pr, double ce, double cn, double cu, Mesh m,
                            double e, double n, double u, double yaw, double pitch, double roll, double scale, double lx, double ly, double lz) {
        draw(c, p, pth, pr, ce, cn, cu, m, e, n, u, yaw, pitch, roll, scale, lx, ly, lz, false);
    }

    /** OpenGL (SimView v rezimu GL): modely misto platna do trojuhelniku snimku; null = kreslit na platno. */
    public static GlTerrain.Frame gl;
    private static double[] ge = new double[16], gn = new double[16], gu = new double[16];

    /** inside = pohled zevnitr (kokpit): skla se nekresli, at je videt ven. */
    public static void draw(Canvas c, Paint p, Path pth, Proj pr, double ce, double cn, double cu, Mesh m,
                            double e, double n, double u, double yaw, double pitch, double roll, double scale, double lx, double ly, double lz, boolean inside) {
        {                                                                       // výkon: drobný nebo celý za kamerou model nekreslit
            double dx0 = e - ce, dy0 = n - cn, dz0 = u - cu, d2 = dx0 * dx0 + dy0 * dy0 + dz0 * dz0, R = Math.max(0.05, m.size * scale);
            if (R * R < d2 * 2.5e-6) return;                                    // pod ~1–2 px
            if (d2 > 4 * R * R + 4 && !pr.proj(e, n, u + R * 0.3, pt)) return;  // střed daleko za rovinou kamery
        }
        double sr = Math.sin(roll * D2R), cr = Math.cos(roll * D2R), spi = Math.sin(pitch * D2R), cp = Math.cos(pitch * D2R);
        double sy = Math.sin(yaw * D2R), cy = Math.cos(yaw * D2R);
        int nf = m.st.length;
        final boolean an = animOn && m.tag != null;
        if (an) partMats(m);
        final GlTerrain.Frame g = gl;
        if (g != null) {                                                        // GPU: hloubku resi graficky cip, bez razeni
            for (int f = 0; f < nf; f++) {
                if (inside && m.col[f] == GLASS) continue;
                int tg = an ? m.tag[f] : 0;
                double[] w = tg == 0 ? tr(m.nrm[f * 3], m.nrm[f * 3 + 1], m.nrm[f * 3 + 2], sr, cr, spi, cp, sy, cy, 1, 0, 0, 0, tw) : trL(tg, m.nrm, f * 3, true, sr, cr, spi, cp, sy, cy, 1, 0, 0, 0, tw);
                double wx = w[0], wy = w[1], wz = w[2];
                double[] cc = tg == 0 ? tr(m.ctr[f * 3], m.ctr[f * 3 + 1], m.ctr[f * 3 + 2], sr, cr, spi, cp, sy, cy, scale, e, n, u, tc) : trL(tg, m.ctr, f * 3, false, sr, cr, spi, cp, sy, cy, scale, e, n, u, tc);
                if (wx * (ce - cc[0]) + wy * (cn - cc[1]) + wz * (cu - cc[2]) <= 0) continue;     // odvracene steny
                int s0 = m.st[f], cnt = m.cnt[f];
                if (ge.length < cnt) { ge = new double[cnt * 2]; gn = new double[cnt * 2]; gu = new double[cnt * 2]; }
                for (int i = 0; i < cnt; i++) {
                    double[] q = tg == 0 ? tr(m.v[(s0 + i) * 3], m.v[(s0 + i) * 3 + 1], m.v[(s0 + i) * 3 + 2], sr, cr, spi, cp, sy, cy, scale, e, n, u, tc) : trL(tg, m.v, (s0 + i) * 3, false, sr, cr, spi, cp, sy, cy, scale, e, n, u, tc);
                    ge[i] = q[0]; gn[i] = q[1]; gu[i] = q[2];
                }
                g.poly(ge, gn, gu, cnt, shade(m.col[f], 0.58 + 0.5 * Math.max(-0.25, wx * lx + wy * ly + wz * lz)));
            }
            return;
        }
        if (order.length < nf) { order = new int[nf]; depth = new double[nf]; }
        int vis = 0;
        for (int f = 0; f < nf; f++) {
            if (inside && m.col[f] == GLASS) continue;
            int tg = an ? m.tag[f] : 0;
            double[] w = tg == 0 ? tr(m.nrm[f * 3], m.nrm[f * 3 + 1], m.nrm[f * 3 + 2], sr, cr, spi, cp, sy, cy, 1, 0, 0, 0, tw) : trL(tg, m.nrm, f * 3, true, sr, cr, spi, cp, sy, cy, 1, 0, 0, 0, tw);
            double[] cc = tg == 0 ? tr(m.ctr[f * 3], m.ctr[f * 3 + 1], m.ctr[f * 3 + 2], sr, cr, spi, cp, sy, cy, scale, e, n, u, tc) : trL(tg, m.ctr, f * 3, false, sr, cr, spi, cp, sy, cy, scale, e, n, u, tc);
            if (w[0] * (ce - cc[0]) + w[1] * (cn - cc[1]) + w[2] * (cu - cc[2]) <= 0) continue;
            order[vis] = f;
            depth[vis] = (cc[0] - ce) * (cc[0] - ce) + (cc[1] - cn) * (cc[1] - cn) + (cc[2] - cu) * (cc[2] - cu);
            vis++;
        }
        // od nejvzdalenejsi: malo sten vlozenim, hodne sten razenim klicu (hloubka|index) – O(n log n) misto O(n²)
        if (vis <= 48) {
            for (int i = 1; i < vis; i++) {
                int fo = order[i]; double dd = depth[i]; int j = i - 1;
                while (j >= 0 && depth[j] < dd) { order[j + 1] = order[j]; depth[j + 1] = depth[j]; j--; }
                order[j + 1] = fo; depth[j + 1] = dd;
            }
        } else {
            if (keys.length < vis) keys = new long[vis * 2];
            for (int i = 0; i < vis; i++) keys[i] = ((long) Float.floatToIntBits((float) depth[i]) << 32) | (order[i] & 0xFFFFFFFFL);
            java.util.Arrays.sort(keys, 0, vis);
            for (int i = 0; i < vis; i++) order[i] = (int) keys[vis - 1 - i];
        }
        p.setStyle(Paint.Style.FILL);
        for (int k = 0; k < vis; k++) {
            int f = order[k], s0 = m.st[f], cnt = m.cnt[f], tg = an ? m.tag[f] : 0;
            if (sp.length < cnt * 2) sp = new float[cnt * 2];
            boolean ok = true;
            for (int i = 0; i < cnt && ok; i++) {
                double[] q = tg == 0 ? tr(m.v[(s0 + i) * 3], m.v[(s0 + i) * 3 + 1], m.v[(s0 + i) * 3 + 2], sr, cr, spi, cp, sy, cy, scale, e, n, u, tc) : trL(tg, m.v, (s0 + i) * 3, false, sr, cr, spi, cp, sy, cy, scale, e, n, u, tc);
                ok = pr.proj(q[0], q[1], q[2], pt);
                sp[i * 2] = pt[0]; sp[i * 2 + 1] = pt[1];
            }
            if (!ok) continue;
            double[] w = tg == 0 ? tr(m.nrm[f * 3], m.nrm[f * 3 + 1], m.nrm[f * 3 + 2], sr, cr, spi, cp, sy, cy, 1, 0, 0, 0, tw) : trL(tg, m.nrm, f * 3, true, sr, cr, spi, cp, sy, cy, 1, 0, 0, 0, tw);
            double lam = w[0] * lx + w[1] * ly + w[2] * lz;
            pth.reset();
            pth.moveTo(sp[0], sp[1]);
            for (int i = 1; i < cnt; i++) pth.lineTo(sp[i * 2], sp[i * 2 + 1]);
            pth.close();
            p.setColor(shade(m.col[f], 0.58 + 0.5 * Math.max(-0.25, lam)));
            c.drawPath(pth, p);
        }
    }

    private static final double[] tw = new double[3], tc = new double[3];
    /** Jako tr(), ale vrchol / normála pohyblivého dílu t nejdřív projde animací dílu. */
    private static double[] trL(int t, float[] a, int i, boolean normal, double sr, double cr, double sp, double cp, double sy, double cy, double s, double e, double n, double u, double[] o) {
        double[] q = loc(t, a[i], a[i + 1], a[i + 2], normal);
        return tr(q[0], q[1], q[2], sr, cr, sp, cp, sy, cy, s, e, n, u, o);
    }

    /** Telo (x vpred, y vpravo, z nahoru) * meritko -> svet (vychod, sever, vyska) + posun. */
    private static double[] tr(double x, double y, double z, double sr, double cr, double sp, double cp, double sy, double cy, double s, double e, double n, double u, double[] o) {
        x *= s; y *= s; z *= s;
        double y1 = y * cr + z * sr, z1 = z * cr - y * sr;
        double x2 = x * cp - z1 * sp, z2 = x * sp + z1 * cp;
        o[0] = e + x2 * sy + y1 * cy; o[1] = n + x2 * cy - y1 * sy; o[2] = u + z2;
        return o;
    }
}
