package cz.maros.phonemodule;

import java.util.ArrayList;
import java.util.List;

/**
 * Plan pokryti plochy (vysavani, sekani travy): soubezne pasy tam a zpet (boustrophedon) po volne plose mapy.
 *
 * - Volne = zname volno s odstupem od prekazek >= polomer robota (+2 cm), uvnitr zony (mnohouhelnik) nebo cele mapy.
 * - Pasy po roztecich spacing (sirka nastroje minus prekryti); smer se vybere sam (nejmene useku = nejmene otoceni)
 *   nebo pevne (napr. podel tracniku travy).
 * - Pas rozdeleny prekazkou = vic useku; poradi useku chamtive od robota s prednosti sousedniho pasu.
 * - Prejezdy mezi useky: rovne, kdyz je volno, jinak A* po mape.
 * - Volitelne nejdriv obvod (okraje u sten): pro vysavani.
 * Vystup: body trasy (m SLAM) pro NavCore.follow (robot drzi caru, objede nove prekazky a vrati se).
 */
public final class Coverage {
    public double spacing = 0.25, angleDeg = Double.NaN, minSeg = 0.20;
    public boolean edges;                        // nejdriv objet obvod
    public double[] zone;                        // mnohouhelnik {x0,y0,x1,y1,...} v m SLAM; null = cela mapa
    public String reason = "";
    public int lanes, segments;
    public double length, area, angleUsed;

    private NavPlanner p;
    private double rr;

    private boolean free(double x, double y) {
        int cx = p.cx(x), cy = p.cy(y);
        if (!p.in(cx, cy) || p.cat(cx, cy) != 1) return false;
        if (p.clearance(x, y) - p.cs * 0.5 < rr) return false;      // vzdalenost od stredu bunky prekazky -> od jejiho okraje (skutecna stena)
        return zone == null || zone.length < 6 || NavMap.inPoly(zone, x, y);
    }

    private boolean lineFree(double ax, double ay, double bx, double by) {
        double L = Math.hypot(bx - ax, by - ay); int n = Math.max(1, (int) Math.ceil(L / (p.cs * 0.5)));
        for (int k = 0; k <= n; k++) { double x = ax + (bx - ax) * k / n, y = ay + (by - ay) * k / n; if (p.clearance(x, y) < rr - 0.01) return false; }
        return true;
    }

    /** Useky pasu pro smer a (azimut st): {pas, x0, y0, x1, y1}. */
    private List<double[]> lanesFor(double a, double[] bb) {
        double t = Math.toRadians(a), dx = Math.sin(t), dy = Math.cos(t), nx = Math.cos(t), ny = -Math.sin(t);
        double[] cx = { bb[0], bb[2], bb[2], bb[0] }, cy = { bb[1], bb[1], bb[3], bb[3] };
        double nmin = 1e9, nmax = -1e9, tmin = 1e9, tmax = -1e9;
        for (int i = 0; i < 4; i++) {
            double nn = cx[i] * nx + cy[i] * ny, tt = cx[i] * dx + cy[i] * dy;
            nmin = Math.min(nmin, nn); nmax = Math.max(nmax, nn); tmin = Math.min(tmin, tt); tmax = Math.max(tmax, tt);
        }
        List<double[]> out = new ArrayList<double[]>();
        double st = p.cs * 0.5;
        int lane = 0;
        for (double nn = nmin + spacing / 2; nn <= nmax; nn += spacing, lane++) {
            double s0 = Double.NaN;
            for (double tt = tmin; tt <= tmax + st; tt += st) {
                double x = nn * nx + tt * dx, y = nn * ny + tt * dy;
                boolean f = tt <= tmax && free(x, y);
                if (f && Double.isNaN(s0)) s0 = tt;
                if (!f && !Double.isNaN(s0)) {
                    double s1 = tt - st;
                    if (s1 - s0 >= minSeg) out.add(new double[] { lane, nn * nx + s0 * dx, nn * ny + s0 * dy, nn * nx + s1 * dx, nn * ny + s1 * dy });
                    s0 = Double.NaN;
                }
            }
        }
        return out;
    }

    /** Hranice volne plochy {x0, y0, x1, y1}. */
    private double[] bounds() {
        double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
        for (int j = 0; j < p.h; j++) for (int i = 0; i < p.w; i++) {
            double x = p.wx(i), y = p.wy(j);
            if (!free(x, y)) continue;
            x0 = Math.min(x0, x); y0 = Math.min(y0, y); x1 = Math.max(x1, x); y1 = Math.max(y1, y);
        }
        return x1 < x0 ? null : new double[] { x0 - p.cs, y0 - p.cs, x1 + p.cs, y1 + p.cs };
    }

    /** Obvod volne plochy: okrajove bunky (volne se sousedem, ktery volny neni), serazene chamtive do cesty. */
    private List<double[]> edgeLoop(double sx, double sy) {
        List<double[]> e = new ArrayList<double[]>();
        int step = Math.max(1, (int) Math.round(0.10 / p.cs));
        for (int j = 1; j < p.h - 1; j += step) for (int i = 1; i < p.w - 1; i += step) {
            double x = p.wx(i), y = p.wy(j);
            if (!free(x, y)) continue;
            if (!free(x + p.cs * step, y) || !free(x - p.cs * step, y) || !free(x, y + p.cs * step) || !free(x, y - p.cs * step)) e.add(new double[] { x, y });
        }
        List<double[]> out = new ArrayList<double[]>();
        boolean[] used = new boolean[e.size()];
        double cx = sx, cy = sy;
        for (int k = 0; k < e.size(); k++) {
            int bi = -1; double bd = 1e9;
            for (int i = 0; i < e.size(); i++) { if (used[i]) continue; double d = Math.hypot(e.get(i)[0] - cx, e.get(i)[1] - cy); if (d < bd) { bd = d; bi = i; } }
            if (bi < 0) break;
            used[bi] = true;
            double[] q = e.get(bi);
            if (bd > 0.6 && !out.isEmpty()) connect(out, cx, cy, q[0], q[1]);
            out.add(q); cx = q[0]; cy = q[1];
        }
        return out;
    }

    private void connect(List<double[]> out, double ax, double ay, double bx, double by) {
        if (lineFree(ax, ay, bx, by)) return;
        List<double[]> pa = p.plan(ax, ay, bx, by);
        if (pa != null) for (int i = 1; i < pa.size() - 1; i++) out.add(pa.get(i));
    }

    /** Trasa pokryti od polohy robota (sx, sy), nebo null (reason). radius = polomer robota [m]. */
    public List<double[]> plan(NavPlanner planner, double radius, double sx, double sy) {
        p = planner; rr = radius + 0.05;              // pas 5 cm od prekazky: nevadi zaokrouhleni mrizky a hlidac robota nezastavi
        double[] bb = bounds();
        if (bb == null) { reason = zone != null ? "v zóně není známá volná plocha (projeď ji nejdřív při mapování)" : "mapa nemá volnou plochu"; return null; }
        area = 0;
        for (int j = 0; j < p.h; j++) for (int i = 0; i < p.w; i++) if (free(p.wx(i), p.wy(j))) area += p.cs * p.cs;
        // smer pasu: nejmene useku (otoceni), pri shode delsi useky
        List<double[]> best = null; double bestA = 0, bestScore = 1e18;
        double[] cand;
        if (!Double.isNaN(angleDeg)) cand = new double[] { angleDeg };
        else { cand = new double[18]; for (int i = 0; i < 18; i++) cand[i] = i * 10; }
        for (double a : cand) {
            List<double[]> l = lanesFor(a, bb);
            if (l.isEmpty()) continue;
            double sc = l.size();
            if (sc < bestScore) { bestScore = sc; best = l; bestA = a; }
        }
        if (best == null) { reason = "plocha je užší než robot – pásy se nevejdou"; return null; }
        angleUsed = bestA; segments = best.size();
        int maxLane = 0; for (double[] s : best) maxLane = Math.max(maxLane, (int) s[0]);
        lanes = maxLane + 1;
        List<double[]> out = new ArrayList<double[]>();
        double cx = sx, cy = sy;
        if (edges) { List<double[]> e = edgeLoop(sx, sy); out.addAll(e); if (!e.isEmpty()) { cx = e.get(e.size() - 1)[0]; cy = e.get(e.size() - 1)[1]; } }
        boolean[] used = new boolean[best.size()];
        int lastLane = -100;
        for (int k = 0; k < best.size(); k++) {
            int bi = -1; boolean rev = false; double bd = 1e18;
            for (int i = 0; i < best.size(); i++) {
                if (used[i]) continue;
                double[] s = best.get(i);
                double d0 = Math.hypot(s[1] - cx, s[2] - cy), d1 = Math.hypot(s[3] - cx, s[4] - cy);
                double pen = lastLane < -50 ? 0 : Math.abs(s[0] - lastLane) <= 1 ? 0 : 0.5 * Math.abs(s[0] - lastLane) * spacing + 1.0;
                if (d0 + pen < bd) { bd = d0 + pen; bi = i; rev = false; }
                if (d1 + pen < bd) { bd = d1 + pen; bi = i; rev = true; }
            }
            used[bi] = true;
            double[] s = best.get(bi);
            double ax = rev ? s[3] : s[1], ay = rev ? s[4] : s[2], bx = rev ? s[1] : s[3], by = rev ? s[2] : s[4];
            if (!out.isEmpty()) connect(out, cx, cy, ax, ay);
            out.add(new double[] { ax, ay }); out.add(new double[] { bx, by });
            cx = bx; cy = by; lastLane = (int) s[0];
        }
        length = 0;
        for (int i = 1; i < out.size(); i++) length += Math.hypot(out.get(i)[0] - out.get(i - 1)[0], out.get(i)[1] - out.get(i - 1)[1]);
        reason = "";
        return out;
    }
}
