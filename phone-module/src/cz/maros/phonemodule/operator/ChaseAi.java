package cz.maros.phonemodule.operator;

import java.util.Random;

/**
 * Honička v simulaci: policejní auta a vrtulník s reflektorem pronásledují to, co řídíš (dron, auto, robot, letadlo…).
 * Souřadnice simulace: e = východ, n = sever [m], u = výška nad mořem; terén a překážky dodá {@link World}.
 * Auta: model kola (rozvor 2,7 m, rejd 35°, do 108 km/h), míří na předpokládané místo, kolem budov hledají cestu mřížkou
 * (BFS, buňky 3 m s pamětí), sondy šířky auta, couvání, zaklíněné auto přijede jinudy.
 * Vrtulník: krouží nad cílem, reflektor se natáčí omezenou rychlostí; cíl v kuželu s volným výhledem → roste zaměření.
 * Zadržení: zaměření 3,5 s, nebo auto u cíle nízko nad zemí 1,5 s (obklíčení).
 */
final class ChaseAi {
    interface World {
        /** Překážka pro auto (budova / model) v místě (e, n) s poloměrem r. */
        boolean blocked(double e, double n, double r);
        double ground(double e, double n);
        /** Volný výhled mezi dvěma body. */
        boolean los(double ae, double an, double au, double be, double bn, double bu);
    }

    static final double L = 2.7, MAX_STEER = Math.toRadians(35), CAR_VMAX = 30, CAR_ACC = 6.5, CAR_BRAKE = 9;
    static final double HELI_V = 30, HELI_ACC = 7, BEAM = Math.toRadians(9), BEAM_RANGE = 140, BEAM_SLEW = Math.toRadians(45);
    static final double LOCK_T = 3.5, GRACE = 5, BOX_T = 1.5, CELL = 3;

    static final class Car {
        double e, n, yaw, v, steer, stuck, reverse, wheel, we, wn, replan, ae, an, idle, flash, turnE, turnN; boolean turn;
        boolean hasWp;
        double hdg() { return 90 - Math.toDegrees(yaw); }                    // kurz pro Model3D (0 = sever)
    }
    final Car[] cars;
    boolean heliOn;
    /** Silniční síť (OSM): auta jezdí po silnicích (vpravo), mimo ně jen zkracují k blízkému cíli. */
    volatile RoadGraph roads;
    double he, hn, hu, hve, hvn, hvu, hyaw, rotor, orbit;                   // vrtulník
    double le = 1, ln, lu = -1;                                              // směr reflektoru (jednotkový)
    double lock, box;
    boolean inBeam, losFree;
    double t, best, caughtT; String caughtBy; int caught;
    final Random rnd;
    final java.util.HashMap<Long, Boolean> occ = new java.util.HashMap<Long, Boolean>();
    double occAge;

    ChaseAi(int nCars, boolean heli, long seed) { cars = new Car[nCars]; for (int i = 0; i < nCars; i++) cars[i] = new Car(); heliOn = heli; rnd = new Random(seed); }

    /** Nové kolo: auta 70–110 m od cíle na volném místě, vrtulník 150 m daleko. */
    void reset(double pe, double pn, World w) {
        t = 0; lock = 0; box = 0; caughtT = 0; caughtBy = null; occ.clear();
        for (int i = 0; i < cars.length; i++) place(cars[i], pe, pn, w, 70, 40, i);
        double a = rnd.nextDouble() * Math.PI * 2;
        he = pe + 150 * Math.cos(a); hn = pn + 150 * Math.sin(a); hu = w.ground(he, hn) + 45; hve = hvn = hvu = 0;
        orbit = a; hyaw = Math.atan2(pn - hn, pe - he);
        le = Math.cos(a + 2); ln = Math.sin(a + 2); lu = -0.5; double l = Math.sqrt(le * le + ln * ln + lu * lu); le /= l; ln /= l; lu /= l;
    }
    void place(Car c, double pe, double pn, World w, double r0, double rr, int slot) {
        RoadGraph rg = roads;
        if (rg != null && rg.nn > 0) {                                           // na silnici v daném odstupu
            for (int k = 0; k < 300; k++) {
                int i = rnd.nextInt(rg.nn); double d = Math.hypot(rg.e[i] - pe, rg.n[i] - pn);
                if (d >= r0 && d <= r0 + rr * 2 && rg.deg[i] > 0 && !w.blocked(rg.e[i], rg.n[i], 1.0)) {
                    c.e = rg.e[i]; c.n = rg.n[i];
                    c.yaw = Math.atan2(pn - c.n, pe - c.e); c.v = 0; c.steer = 0; c.stuck = 0; c.reverse = 0; c.ae = c.e; c.an = c.n; c.idle = 0; c.hasWp = false;
                    return;
                }
            }
        }
        for (int k = 0; k < 120; k++) {
            double a = slot >= 0 && k < 30 ? Math.PI * 2 * (slot + rnd.nextDouble() * 0.7) / cars.length : rnd.nextDouble() * Math.PI * 2;
            double r = r0 + rnd.nextDouble() * rr, e = pe + r * Math.cos(a), n = pn + r * Math.sin(a);
            if (!cellBlocked(w, (int) Math.floor(e / CELL), (int) Math.floor(n / CELL))) { c.e = Math.floor(e / CELL) * CELL + CELL / 2; c.n = Math.floor(n / CELL) * CELL + CELL / 2; break; }
        }
        c.yaw = Math.atan2(pn - c.n, pe - c.e); c.v = 0; c.steer = 0; c.stuck = 0; c.reverse = 0; c.ae = c.e; c.an = c.n; c.idle = 0; c.hasWp = false;
    }

    /**
     * Krok hry: cíl v (pe, pn, pu), rychlost (ve, vn, vu), velikost size [m]. Vrací true při zadržení v tomto kroku.
     */
    boolean step(double dt, double pe, double pn, double pu, double ve, double vn, double vu, double size, World w) {
        if (caughtT > 0) { caughtT -= dt; return false; }
        t += dt;
        occAge += dt; if (occAge > 8) { occAge = 0; occ.clear(); }                // budovy se mohly donačíst
        for (Car c : cars) stepCar(c, dt, pe, pn, ve, vn, w);
        separate(w);
        if (heliOn) stepHeli(dt, pe, pn, pu, ve, vn, w);
        double alt = pu - w.ground(pe, pn); boolean near = false;
        for (Car c : cars) if (Math.hypot(c.e - pe, c.n - pn) < 4.0 + size * 0.5 && alt < 2.5 + size * 0.3) near = true;
        box = near ? box + dt : Math.max(0, box - dt);
        if (box >= BOX_T) return catchBy("policejní auta");
        if (lock >= LOCK_T) return catchBy("vrtulník – reflektor");
        return false;
    }
    boolean catchBy(String who) { caught++; caughtBy = who; caughtT = 3; if (t > best) best = t; return true; }

    void stepCar(Car c, double dt, double pe, double pn, double ve, double vn, World w) {
        double dist = Math.hypot(pe - c.e, pn - c.n);
        double lead = Math.min(2.5, dist / Math.max(8, c.v + 1));
        double te = pe + ve * lead, tn = pn + vn * lead;
        RoadGraph rg = roads;
        boolean direct = clear(w, c.e, c.n, te, tn) && (rg == null || dist < 45);  // blízko a volno: zkratka přímo
        if (!direct) {
            c.replan -= dt;
            if (c.replan <= 0 || !c.hasWp || Math.hypot(c.we - c.e, c.wn - c.n) < 4) {
                double[] q = rg != null ? roadWaypoint(rg, w, c, te, tn) : null;     // po silnici
                if (q == null && !clear(w, c.e, c.n, te, tn)) q = route(w, c.e, c.n, te, tn);   // jinak mřížkou kolem budov
                c.replan = 0.8; c.hasWp = q != null; if (q != null) { c.we = q[0]; c.wn = q[1]; }
            }
            if (c.hasWp) { te = c.we; tn = c.wn; }
        } else c.hasWp = false;
        double want = Math.atan2(tn - c.n, te - c.e), err = wrap(want - c.yaw);
        double vT = dist < 12 ? Math.max(4, Math.hypot(ve, vn)) : CAR_VMAX * (1 - Math.min(0.7, Math.abs(err) / 2.2));
        if (c.hasWp && c.turn) vT = Math.min(vT, 9 + 0.7 * Math.hypot(c.turnE - c.e, c.turnN - c.n));   // brzdit před zatáčkou
        double look = Math.max(4, Math.abs(c.v) * 0.9);
        boolean front = probe(w, c, 0, look), left = probe(w, c, 0.6, look * 0.8), right = probe(w, c, -0.6, look * 0.8);
        double sc = clamp(err * 1.6, -MAX_STEER, MAX_STEER);
        if (front) { sc = !left ? MAX_STEER : !right ? -MAX_STEER : (err >= 0 ? MAX_STEER : -MAX_STEER); vT = Math.min(vT, 7); }
        else if (left && !right) sc = Math.min(sc, -0.25);
        else if (right && !left) sc = Math.max(sc, 0.25);
        if (c.reverse > 0) { c.reverse -= dt; vT = -5; sc = -sc; }
        c.steer += clamp(sc - c.steer, -2.5 * dt, 2.5 * dt);
        c.v += clamp(vT - c.v, -CAR_BRAKE * dt, CAR_ACC * dt);
        c.yaw = wrap(c.yaw + c.v / L * Math.tan(c.steer) * dt);
        double ne = c.e + Math.cos(c.yaw) * c.v * dt, nn = c.n + Math.sin(c.yaw) * c.v * dt;
        double fe = ne + Math.cos(c.yaw) * 1.8 * Math.signum(c.v), fn = nn + Math.sin(c.yaw) * 1.8 * Math.signum(c.v);
        if (w.blocked(ne, nn, 0.9) || w.blocked(fe, fn, 0.9)) {
            c.v *= -0.2; c.stuck += dt;
            if (c.stuck > 0.6 && c.reverse <= 0) { c.reverse = 1.4; c.stuck = 0; }
        } else { c.e = ne; c.n = nn; if (Math.abs(c.v) > 2) c.stuck = Math.max(0, c.stuck - dt); else if (c.reverse <= 0 && vT > 3) { c.stuck += dt; if (c.stuck > 2) { c.reverse = 1.2; c.stuck = 0; } } }
        c.wheel += c.v * dt / 0.34; c.flash += dt;
        if (Math.hypot(c.e - c.ae, c.n - c.an) > 1.5) { c.ae = c.e; c.an = c.n; c.idle = 0; }
        else if ((c.idle += dt) > 5) place(c, pe, pn, w, 60, 30, -1);           // zaklíněné auto přijede jinudy
        if (dist > 400) place(c, pe, pn, w, 90, 40, -1);                         // cíl ujel daleko (letadlo): policie přijede za ním
    }
    /** Další bod jízdy po silnici k cíli: nejvzdálenější viditelný uzel cesty A* do 30 m, posunutý 1,6 m doprava (jízda vpravo). */
    double[] roadWaypoint(RoadGraph rg, World w, Car c, double te, double tn) {
        int s = rg.nearest(c.e, c.n, 80), t = rg.nearest(te, tn, 150);
        if (s < 0 || t < 0) return null;
        if (Math.hypot(rg.e[s] - c.e, rg.n[s] - c.n) > 8 && s != t) return new double[] { rg.e[s], rg.n[s] };   // nejdřív na silnici
        int[] p = rg.path(s, t, 6000);
        if (p == null) return null;
        if (p.length == 1) return Math.hypot(te - c.e, tn - c.n) < 60 ? null : new double[] { rg.e[t], rg.n[t] };   // na konci silnice: dál mřížkou
        int pick = 1;
        for (int i = 1; i < p.length; i++) {
            double x = rg.e[p[i]], y = rg.n[p[i]];
            if (Math.hypot(x - c.e, y - c.n) > 30 || !clear(w, c.e, c.n, x, y) || !alongRoad(rg, c.e, c.n, x, y)) break;
            pick = i;
        }
        double ax = rg.e[p[pick - 1]], ay = rg.n[p[pick - 1]], bx = rg.e[p[pick]], by = rg.n[p[pick]], l = Math.hypot(bx - ax, by - ay);
        c.turn = false;                                                          // zatáčka / křižovatka za bodem: zpomalit
        for (int i = pick; i + 1 < p.length && i < pick + 4; i++) {
            double x0 = rg.e[p[i - 1]], y0 = rg.n[p[i - 1]], x1 = rg.e[p[i]], y1 = rg.n[p[i]], x2 = rg.e[p[i + 1]], y2 = rg.n[p[i + 1]];
            double a1 = Math.atan2(y1 - y0, x1 - x0), a2 = Math.atan2(y2 - y1, x2 - x1);
            if (Math.abs(wrap(a2 - a1)) > Math.toRadians(35)) { c.turn = true; c.turnE = x1; c.turnN = y1; break; }
        }
        if (l < 1e-3) return new double[] { bx, by };
        double ox = (by - ay) / l * 1.6, oy = -(bx - ax) / l * 1.6;                 // doprava od směru jízdy
        return w.blocked(bx + ox, by + oy, 0.9) ? new double[] { bx, by } : new double[] { bx + ox, by + oy };
    }
    /** Přímka auto → bod vede po silnici (nesřízne roh přes dvůr / náměstí). */
    static boolean alongRoad(RoadGraph rg, double ax, double ay, double bx, double by) {
        for (int k = 1; k <= 3; k++) { double f = k / 4.0; if (rg.distToRoad(ax + (bx - ax) * f, ay + (by - ay) * f, 6) > 3.5) return false; }
        return true;
    }
        boolean probe(World w, Car c, double da, double d) {
        double a = c.yaw + da, ca = Math.cos(a), sa = Math.sin(a);
        for (double k = 2; k <= d; k += 1.0) if (w.blocked(c.e + ca * k, c.n + sa * k, 1.0)) return true;
        return false;
    }
    /** Volná cesta pro auto (po 1 m, poloměr = půl šířky auta). */
    boolean clear(World w, double ae, double an, double be, double bn) {
        double dx = be - ae, dy = bn - an, d = Math.hypot(dx, dy); if (d < 1e-3) return true;
        for (double k = 1.5; k < d; k += 1.0) if (w.blocked(ae + dx * k / d, an + dy * k / d, 1.0)) return false;
        return true;
    }
    boolean cellBlocked(World w, int i, int j) {
        long k = ((long) i << 32) ^ (j & 0xFFFFFFFFL); Boolean b = occ.get(k); if (b != null) return b;
        boolean r = w.blocked((i + 0.5) * CELL, (j + 0.5) * CELL, 1.6);
        if (occ.size() > 300000) occ.clear();
        occ.put(k, r); return r;
    }
    /** BFS v okně kolem auta a cíle (nejvýš 70 × 70 buněk); vrací nejvzdálenější viditelný bod cesty (do 20 m), nebo null. */
    double[] route(World w, double ae, double an, double be, double bn) {
        int si = (int) Math.floor(ae / CELL), sj = (int) Math.floor(an / CELL), ti = (int) Math.floor(be / CELL), tj = (int) Math.floor(bn / CELL);
        int W = Math.min(70, Math.abs(si - ti) + 21), H = Math.min(70, Math.abs(sj - tj) + 21);
        int i0 = (si + ti) / 2 - W / 2, j0 = (sj + tj) / 2 - H / 2;
        if (si < i0 || sj < j0 || si >= i0 + W || sj >= j0 + H) { i0 = si - W / 2; j0 = sj - H / 2; }   // daleký cíl: okno kolem auta
        int[] prev = new int[W * H]; java.util.Arrays.fill(prev, -2);
        int[] q = new int[W * H]; int qh = 0, qt = 0;
        int s0 = (sj - j0) * W + (si - i0);
        prev[s0] = -1; q[qt++] = s0; int best = s0; double bestD = Double.MAX_VALUE;
        int[] di = { 1, -1, 0, 0, 1, 1, -1, -1 }, dj = { 0, 0, 1, -1, 1, -1, 1, -1 };
        while (qh < qt) {
            int c = q[qh++]; int ci = c % W, cj = c / W;
            double dd = Math.hypot(ci + i0 - ti, cj + j0 - tj); if (dd < bestD) { bestD = dd; best = c; if (dd == 0) break; }
            for (int k = 0; k < 8; k++) {
                int ni = ci + di[k], nj = cj + dj[k]; if (ni < 0 || nj < 0 || ni >= W || nj >= H) continue;
                int nb = nj * W + ni; if (prev[nb] != -2) continue;
                if (cellBlocked(w, ni + i0, nj + j0)) { prev[nb] = -3; continue; }
                if (k >= 4 && (cellBlocked(w, ci + di[k] + i0, cj + j0) || cellBlocked(w, ci + i0, cj + dj[k] + j0))) continue;
                prev[nb] = c; q[qt++] = nb;
            }
        }
        if (best == s0) return null;
        java.util.ArrayList<Integer> path = new java.util.ArrayList<Integer>();
        for (int c = best; c >= 0; c = prev[c]) path.add(c);
        double[] out = null;
        for (int k = path.size() - 2; k >= 0; k--) {
            int c = path.get(k); double x = (c % W + i0 + 0.5) * CELL, y = (c / W + j0 + 0.5) * CELL;
            if (out != null && (Math.hypot(x - ae, y - an) > 20 || !clear(w, ae, an, x, y))) break;
            out = new double[] { x, y };
        }
        return out;
    }
    void separate(World w) {
        for (int i = 0; i < cars.length; i++) for (int j = i + 1; j < cars.length; j++) {
            Car a = cars[i], b = cars[j]; double dx = b.e - a.e, dy = b.n - a.n, d = Math.hypot(dx, dy);
            if (d < 4.6 && d > 1e-3) { double k = (4.6 - d) / 2 / d;
                double ax = a.e - dx * k, ay = a.n - dy * k, bx = b.e + dx * k, by = b.n + dy * k;
                if (!w.blocked(ax, ay, 0.9)) { a.e = ax; a.n = ay; }
                if (!w.blocked(bx, by, 0.9)) { b.e = bx; b.n = by; } }
        }
    }

    void stepHeli(double dt, double pe, double pn, double pu, double ve, double vn, World w) {
        orbit += 0.16 * dt;
        double R = 35, te = pe + ve * 1.5 + R * Math.cos(orbit), tn = pn + vn * 1.5 + R * Math.sin(orbit);
        double tu = Math.max(w.ground(he, hn) + 35, Math.max(w.ground(te, tn) + 35, pu + 22));
        double wve = clamp((te - he) * 0.6, -HELI_V, HELI_V), wvn = clamp((tn - hn) * 0.6, -HELI_V, HELI_V), wvu = clamp((tu - hu) * 0.8, -8, 8);
        double sp = Math.hypot(wve, wvn), vmax = Math.max(HELI_V, Math.hypot(ve, vn) * 1.1);   // za rychlým cílem přidá
        if (sp > vmax) { wve *= vmax / sp; wvn *= vmax / sp; }
        hve += clamp(wve - hve, -HELI_ACC * dt, HELI_ACC * dt); hvn += clamp(wvn - hvn, -HELI_ACC * dt, HELI_ACC * dt); hvu += clamp(wvu - hvu, -5 * dt, 5 * dt);
        if (!w.los(he, hn, hu, he + hve * 2, hn + hvn * 2, hu - 2)) hvu = Math.max(hvu, 9);   // přes střechy výš
        he += hve * dt; hn += hvn * dt; hu += hvu * dt;
        hu = Math.max(hu, w.ground(he, hn) + 15);
        double wy = Math.atan2(pn - hn, pe - he); hyaw = wrap(hyaw + clamp(wrap(wy - hyaw), -1.2 * dt, 1.2 * dt));
        rotor += dt * 2 * Math.PI * 6.5;
        double dx = pe - he, dy = pn - hn, dz = pu - hu, d = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (d > 1e-3) {
            dx /= d; dy /= d; dz /= d;
            double ang = Math.acos(clamp(le * dx + ln * dy + lu * dz, -1, 1)), mx = BEAM_SLEW * dt;
            if (ang <= mx) { le = dx; ln = dy; lu = dz; }
            else { double k = mx / ang; le += (dx - le) * k; ln += (dy - ln) * k; lu += (dz - lu) * k; double l = Math.sqrt(le * le + ln * ln + lu * lu); le /= l; ln /= l; lu /= l; }
            inBeam = d < BEAM_RANGE && Math.acos(clamp(le * dx + ln * dy + lu * dz, -1, 1)) < BEAM;
            losFree = inBeam && w.los(he, hn, hu - 1, pe, pn, pu + 0.3);
        } else inBeam = losFree = false;
        double gain = clamp(1.5 - d / 90, 0.35, 1);
        if (inBeam && losFree && t > GRACE) lock = Math.min(LOCK_T, lock + dt * gain); else lock = Math.max(0, lock - 0.6 * dt);
    }
    /** Kde reflektor dopadá na terén: {e, n, u, vzdálenost} nebo null. */
    double[] spot(World w) {
        if (lu > -0.03) return null;
        double k = 2;
        for (; k < BEAM_RANGE * 1.3; k += 2) { double e = he + le * k, n = hn + ln * k, u = hu + lu * k; if (u <= w.ground(e, n)) break; }
        return new double[] { he + le * k, hn + ln * k, hu + lu * k, k };
    }
    double nearestCar(double pe, double pn) { double m = Double.MAX_VALUE; for (Car c : cars) m = Math.min(m, Math.hypot(c.e - pe, c.n - pn)); return m; }

    static double wrap(double a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }
    static double clamp(double v, double a, double b) { return v < a ? a : v > b ? b : v; }
}
