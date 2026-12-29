package cz.maros.phonemodule.operator;

import java.util.Random;

/**
 * Honička v simulaci: policejní auta a vrtulník pronásledují to, co řídíš (auto, motorka, RC, robot, chodec, dron…).
 * Souřadnice simulace: e = východ, n = sever [m], u = výška; terén a překážky dodá {@link World}.
 *
 * Pravidla (jako ve skutečnosti):
 *  - Vrtulník nikoho nezadrží – jen HLEDÁ reflektorem a hlásí polohu autům. Když tě ztratí, prohledává okolí poslední polohy.
 *  - Auta o tobě vědí, jen když tě vidí ona sama (přímý výhled do 150 m) nebo vrtulník; jinak jedou na poslední známé místo
 *    a pak hledají po okolních silnicích.
 *  - Zadržení: tvoje vozidlo musí STÁT (pod 1,2 m/s) 3 s a policejní auto musí být u něj (zablokované / sevřené).
 *  - Útěk: 30 s tě nikdo nevidí = UNIKL JSI.
 * Policejní auta jsou fyzikální ({@link VehicleDyn}): pneumatiky, smyk, srážky s budovami, mezi sebou i s tvým autem
 * (taktika: najetí do zadní části – PIT, předjetí a zablokování zepředu, sevření z boku).
 */
final class ChaseAi {
    interface World {
        /** Překážka pro auto (budova / model) v místě (e, n) s poloměrem r. */
        boolean blocked(double e, double n, double r);
        double ground(double e, double n);
        /** Volný výhled mezi dvěma body. */
        boolean los(double ae, double an, double au, double be, double bn, double bu);
    }

    static final double CAR_VMAX = 42, HELI_V = 30, HELI_ACC = 7, BEAM = Math.toRadians(9), BEAM_RANGE = 160, BEAM_SLEW = Math.toRadians(50);
    static final double STOP_V = 1.2, ARREST_T = 3, ESCAPE_T = 30, SEE_CAR = 150, CELL = 3;

    static final class Car {
        final VehicleDyn d = new VehicleDyn();
        { d.mu = 1.2; }                                                       // policejní auta jezdí po asfaltu
        double e, n, yaw, v, steer, stuck, reverse, wheel, we, wn, replan, ae, an, idle, flash, turnE, turnN, roll, pitch, searchT, bumped;
        boolean turn, hasWp, sees;
        int role;
        Tgt tg;                                                             // koho právě honí (multiplayer: nejbližší známý cíl)
        double hdg() { return 90 - Math.toDegrees(yaw); }                    // kurz pro Model3D (0 = sever)
        void sync() { e = d.x; n = d.y; yaw = d.psi; v = d.vx; roll += (-d.ay * 0.55 - roll) * 0.2; pitch += (d.ax * 0.35 - pitch) * 0.2; }
    }
    /**
     * Cíl honičky. {@link #me} = hráč na tomto telefonu (jeho stav drží i staré pole ke, kn, seen, unseen…),
     * {@link #others} = další hráči v multiplayeru (nastaví volající před každým krokem; stav honičky si nesou sami).
     */
    static final class Tgt {
        long id; String name = "";
        double e, n, u, ve, vn, vu, size = 4.6;
        VehicleDyn car;                                                    // auto cíle → fyzická srážka s policií (jinak jen odstup)
        double ke, kn, kve, kvn, unseen, stopT, t, best, pause;
        boolean seen = true, heliSees;
        boolean[] sees;                                                    // vidí ho auto i
        int out, outSeq, caught, escaped;                                  // out: 1 = zadržen, 2 = unikl (poslední výsledek, outSeq ho čísluje)
        void know() { ke = e; kn = n; kve = kvn = 0; unseen = 0; seen = true; stopT = 0; }
    }
    final Tgt me = new Tgt();
    final java.util.ArrayList<Tgt> others = new java.util.ArrayList<Tgt>();
    private final java.util.ArrayList<Tgt> all = new java.util.ArrayList<Tgt>();
    private Tgt heliT;
    private void load(Tgt T) { ke = T.ke; kn = T.kn; kve = T.kve; kvn = T.kvn; seen = T.seen; unseen = T.unseen; heliSees = T.heliSees; stopT = T.stopT; }
    private void store(Tgt T) { T.ke = ke; T.kn = kn; T.kve = kve; T.kvn = kvn; T.seen = seen; T.unseen = unseen; T.heliSees = heliSees; T.stopT = stopT; }
    /** Živé cíle posledního kroku (bez těch, co právě stojí po zadržení / útěku). */
    java.util.List<Tgt> active() { return all; }

    final Car[] cars;
    boolean heliOn;
    /** Silniční síť (OSM): auta jezdí po silnicích (vpravo), mimo ně jen zkracují k blízkému cíli. */
    volatile RoadGraph roads;
    /** Auto hráče (když řídí auto) – srážky s policií; jinak null. */
    VehicleDyn player;
    double he, hn, hu, hve, hvn, hvu, hyaw, rotor, orbit, sweep;           // vrtulník
    double le = 1, ln, lu = -1;                                              // směr reflektoru (jednotkový)
    boolean inBeam, losFree, heliSees, seen;
    double ke, kn, kve, kvn, unseen;                                         // poslední známá poloha a rychlost cíle, čas od posledního spatření
    double stopT, t, best, caughtT; String caughtBy; int caught, escaped;
    boolean escapedNow;
    double nearestBlock;                                                      // vzdálenost nejbližšího auta od cíle (pro HUD)
    final Random rnd;
    final java.util.HashMap<Long, Boolean> occ = new java.util.HashMap<Long, Boolean>();
    double occAge, losT;

    ChaseAi(int nCars, boolean heli, long seed) {
        cars = new Car[nCars]; for (int i = 0; i < nCars; i++) { cars[i] = new Car(); cars[i].role = i; }
        heliOn = heli; rnd = new Random(seed);
    }

    /** Nové kolo: auta 80–140 m od cíle (na silnici), vrtulník 180 m daleko; poloha cíle je známá (nahlášení). */
    void reset(double pe, double pn, World w) {
        t = 0; stopT = 0; caughtT = 0; caughtBy = null; escapedNow = false; occ.clear();
        ke = pe; kn = pn; kve = kvn = 0; unseen = 0; seen = true;
        for (int i = 0; i < cars.length; i++) place(cars[i], pe, pn, w, 80, 60, i);
        double a = rnd.nextDouble() * Math.PI * 2;
        he = pe + 180 * Math.cos(a); hn = pn + 180 * Math.sin(a); hu = w.ground(he, hn) + 50; hve = hvn = hvu = 0;
        orbit = a; hyaw = Math.atan2(pn - hn, pe - he);
        le = Math.cos(a + 2); ln = Math.sin(a + 2); lu = -0.5; double l = Math.sqrt(le * le + ln * ln + lu * lu); le /= l; ln /= l; lu /= l;
    }
    void place(Car c, double pe, double pn, World w, double r0, double rr, int slot) {
        RoadGraph rg = roads; boolean ok = false;
        if (rg != null && rg.nn > 0) {
            for (int k = 0; k < 300 && !ok; k++) {
                int i = rnd.nextInt(rg.nn); double d = Math.hypot(rg.e[i] - pe, rg.n[i] - pn);
                if (d >= r0 && d <= r0 + rr * 2 && rg.deg[i] > 0 && !w.blocked(rg.e[i], rg.n[i], 1.2)) { c.d.x = rg.e[i]; c.d.y = rg.n[i]; ok = true; }
            }
        }
        for (int k = 0; k < 120 && !ok; k++) {
            double a = slot >= 0 && k < 30 ? Math.PI * 2 * (slot + rnd.nextDouble() * 0.7) / cars.length : rnd.nextDouble() * Math.PI * 2;
            double r = r0 + rnd.nextDouble() * rr, e = pe + r * Math.cos(a), n = pn + r * Math.sin(a);
            if (!cellBlocked(w, (int) Math.floor(e / CELL), (int) Math.floor(n / CELL))) { c.d.x = Math.floor(e / CELL) * CELL + CELL / 2; c.d.y = Math.floor(n / CELL) * CELL + CELL / 2; ok = true; }
        }
        c.d.psi = Math.atan2(pn - c.d.y, pe - c.d.x); c.d.vx = c.d.vy = c.d.r = 0; c.d.steer = 0; c.d.damage = 0;
        c.stuck = 0; c.reverse = 0; c.idle = 0; c.hasWp = false; c.sync(); c.ae = c.e; c.an = c.n;
    }

    /**
     * Krok hry: cíl v (pe, pn, pu), rychlost (ve, vn, vu), kurz cíle hdgT [rad, od východu], velikost size [m].
     * Vrací 1 = zadržen, 2 = unikl, 0 = nic.
     */
    int step(double dt, double pe, double pn, double pu, double ve, double vn, double vu, double size, World w) {
        me.e = pe; me.n = pn; me.u = pu; me.ve = ve; me.vn = vn; me.vu = vu; me.size = size; me.car = player;
        store(me);                                                               // staré pole = stav hráče tohoto telefonu
        boolean mePause = caughtT > 0;
        if (mePause) { caughtT -= dt; if (others.isEmpty()) return 0; }
        else t += dt;
        all.clear();
        if (!mePause) all.add(me);
        for (Tgt o : others) {
            if (o.pause > 0) { o.pause -= dt; if (o.pause <= 0) { o.know(); o.t = 0; } continue; }
            o.t += dt; all.add(o);
        }
        if (all.isEmpty()) { load(me); return 0; }
        occAge += dt; if (occAge > 8) { occAge = 0; occ.clear(); }               // budovy se mohly donačíst
        // --- kdo koho vidí (výhled počítán 5× za s)
        losT -= dt;
        boolean doLos = losT <= 0; if (doLos) losT = 0.2;
        for (Tgt T : all) {
            if (T.sees == null || T.sees.length != cars.length) { T.sees = new boolean[cars.length]; doLos = true; }
            if (!doLos) continue;
            double g = w.ground(T.e, T.n);
            for (int i = 0; i < cars.length; i++) { Car c = cars[i]; double d = Math.hypot(c.e - T.e, c.n - T.n);
                T.sees[i] = d < 18 || d < SEE_CAR && w.los(c.e, c.n, w.ground(c.e, c.n) + 1.4, T.e, T.n, Math.max(T.u, g) + 0.5); }
        }
        // --- vrtulník: jeden cíl (ten, který drží v reflektoru, jinak nejbližší / naposledy viděný)
        if (heliOn) {
            Tgt F = heliT != null && heliT.heliSees && all.contains(heliT) ? heliT : null;
            if (F == null) { double bs = Double.MAX_VALUE; for (Tgt T : all) { double sc = Math.hypot(T.ke - he, T.kn - hn) + (T.seen ? 0 : 200 + T.unseen * 20); if (sc < bs) { bs = sc; F = T; } } }
            for (Tgt T : all) if (T != F) T.heliSees = false;
            if (F != heliT && heliT != null) heliT.heliSees = false;
            heliT = F;
            load(F); stepHeli(dt, F.e, F.n, F.u, w); store(F);
        }
        for (Tgt T : all) {
            boolean any = T.heliSees; for (boolean b : T.sees) any |= b;
            T.seen = any;
            if (any) { T.ke = T.e; T.kn = T.n; T.kve += (T.ve - T.kve) * Math.min(1, dt * 3); T.kvn += (T.vn - T.kvn) * Math.min(1, dt * 3); T.unseen = 0; }
            else T.unseen += dt;
        }
        // --- auta: každé honí nejbližší známý cíl (držet se svého, dokud není jiný o 30 m blíž); řízení a fyzika po 8 ms, srážky
        for (int i = 0; i < cars.length; i++) {
            Car c = cars[i]; Tgt best0 = null; double bs = Double.MAX_VALUE, cur = Double.MAX_VALUE;
            for (Tgt T : all) { double sc = Math.hypot(T.ke - c.e, T.kn - c.n) + (T.seen ? 0 : 150); if (sc < bs) { bs = sc; best0 = T; } if (T == c.tg) cur = sc; }
            if (c.tg == null || cur == Double.MAX_VALUE || cur > bs + 30) c.tg = best0;
            Tgt T = c.tg; load(T); c.sees = T.sees[i];
            drive(c, dt, T.e, T.n, T.ve, T.vn, T.size, w);
        }
        int sub = Math.max(1, (int) Math.ceil(dt / 0.008)); double h = dt / sub;
        VehicleDyn.Ground gr = slope(w);
        VehicleDyn.Solid sol = solid(w);
        for (int k = 0; k < sub; k++) {
            for (Car c : cars) c.d.step(h, gr);
            for (Car c : cars) c.d.collideStatic(sol);
            for (int i = 0; i < cars.length; i++) for (int j = i + 1; j < cars.length; j++) VehicleDyn.collide(cars[i].d, cars[j].d);
            for (Tgt T : all) {
                if (T.car != null) { for (Car c : cars) VehicleDyn.collide(c.d, T.car); }
                else for (Car c : cars) pushOut(c, T.e, T.n, T.size);
            }
        }
        nearestBlock = 1e9;
        for (Car c : cars) { c.sync(); c.wheel += c.v * dt / 0.33; c.flash += dt; nearestBlock = Math.min(nearestBlock, Math.hypot(c.e - pe, c.n - pn)); }
        // --- zadržení: cíl stojí a policie je u něj; útěk: 30 s ho nikdo nevidí
        int res = 0;
        for (Tgt T : all) {
            double alt = T.u - w.ground(T.e, T.n), spd = Math.sqrt(T.ve * T.ve + T.vn * T.vn + T.vu * T.vu);
            boolean blocked = false; for (Car c : cars) if (Math.hypot(c.e - T.e, c.n - T.n) < T.size * 0.5 + 3.4) blocked = true;
            if (alt < 1.0 && spd < STOP_V && blocked) T.stopT += dt; else T.stopT = Math.max(0, T.stopT - dt * 2);
            int r = T.stopT >= ARREST_T ? 1 : T.unseen >= ESCAPE_T ? 2 : 0;
            if (r == 0) continue;
            if (T == me) {
                load(me);
                if (r == 1) { caught++; caughtBy = "zablokován policií"; }
                else { escaped++; caughtBy = "UNIKL JSI – policie tě ztratila"; escapedNow = true; }
                caughtT = 3; if (t > best) best = t; res = r;
                store(me);
            } else {
                T.out = r; T.outSeq++; T.pause = 3; T.stopT = 0;
                if (r == 1) T.caught++; else T.escaped++;
                if (T.t > T.best) T.best = T.t;
            }
        }
        load(me);
        return res;
    }
    /** Cíl, který není auto (robot, chodec, RC): policejní auto do něj nevjede, zastaví u něj. */
    void pushOut(Car c, double pe, double pn, double size) {
        double r = size * 0.5 + 1.0, dx = c.d.x - pe, dy = c.d.y - pn, d = Math.hypot(dx, dy);
        if (d < r + 1.6 && d > 1e-3) { double k = (r + 1.6 - d) / d; c.d.x += dx * k; c.d.y += dy * k; double vr = (c.d.ve() * dx + c.d.vn() * dy) / d; if (vr < 0) c.d.setWorldVel(c.d.ve() - vr * dx / d, c.d.vn() - vr * dy / d); }
    }
    VehicleDyn.Ground slope(final World w) {
        return new VehicleDyn.Ground() {
            public double slopeX(double x, double y) { return (w.ground(x + 1, y) - w.ground(x - 1, y)) / 2; }
            public double slopeY(double x, double y) { return (w.ground(x, y + 1) - w.ground(x, y - 1)) / 2; }
        };
    }
    VehicleDyn.Solid solid(final World w) { return new VehicleDyn.Solid() { public boolean inside(double x, double y) { return w.blocked(x, y, 0); } }; }

    /** Řízení policejního auta: cíl podle taktiky, cesta po silnici / mřížkou, plyn / brzda / volant pro fyziku. */
    void drive(Car c, double dt, double pe, double pn, double ve, double vn, double size, World w) {
        c.e = c.d.x; c.n = c.d.y; c.yaw = c.d.psi; c.v = c.d.vx;
        // kam jet: přímo za cílem (vidí ho), na poslední známé místo, nebo hledání po okolí
        double tvE = kve, tvN = kvn, ts = Math.hypot(tvE, tvN), th = ts > 1 ? Math.atan2(tvN, tvE) : c.yaw;
        double te, tn, vT; boolean tactic = false;
        if (seen) {
            double dist = Math.hypot(pe - c.e, pn - c.n);
            double lead = Math.min(2.0, dist / Math.max(10, c.v + 1));
            te = pe + tvE * lead; tn = pn + tvN * lead; vT = CAR_VMAX;
            if (dist < 40 && c.sees) {                                          // taktika na blízko
                tactic = true;
                double fx = Math.cos(th), fy = Math.sin(th), lx = -fy, ly = fx;
                double side = ((c.e - pe) * lx + (c.n - pn) * ly) >= 0 ? 1 : -1, along = (c.e - pe) * fx + (c.n - pn) * fy;
                if (ts < 3) { te = pe; tn = pn; vT = Math.max(2, Math.min(9, dist * 0.6)); }          // stojí: sevřít
                else if (c.role % 3 == 0) { te = pe - fx * 1.6 + lx * side * 1.1; tn = pn - fy * 1.6 + ly * side * 1.1; vT = ts + 5; }   // PIT do zádi
                else if (c.role % 3 == 1) {                                     // předjet a zablokovat zepředu
                    if (along < 5) { te = pe + fx * 16 + lx * side * 2.5; tn = pn + fy * 16 + ly * side * 2.5; vT = ts + 10; }
                    else { te = pe + fx * 7; tn = pn + fy * 7; vT = Math.max(0, ts * 0.4); }
                } else { te = pe + lx * side * 2.6; tn = pn + ly * side * 2.6; vT = ts + 3; }      // z boku
            }
        } else {
            double pred = Math.min(unseen, 4);
            te = ke + kve * pred; tn = kn + kvn * pred; vT = 24;
            if (Math.hypot(te - c.e, tn - c.n) < 18) {                          // na místě: projíždět okolní silnice
                c.searchT -= dt;
                if (c.searchT <= 0 || !c.hasWp) { c.searchT = 10; RoadGraph rg = roads; if (rg != null && rg.nn > 0) for (int k = 0; k < 40; k++) { int i = rnd.nextInt(rg.nn); if (Math.hypot(rg.e[i] - ke, rg.n[i] - kn) < 160) { c.we = rg.e[i]; c.wn = rg.n[i]; break; } } }
                te = c.we; tn = c.wn; vT = 14;
            }
        }
        double dist = Math.hypot(te - c.e, tn - c.n);
        if (!tactic) {
            RoadGraph rg = roads;
            boolean direct = clear(w, c.e, c.n, te, tn) && (rg == null || dist < 45);
            if (!direct) {
                c.replan -= dt;
                if (c.replan <= 0 || !c.hasWp || Math.hypot(c.we - c.e, c.wn - c.n) < 5) {
                    double[] q = rg != null ? roadWaypoint(rg, w, c, te, tn) : null;
                    if (q == null && !clear(w, c.e, c.n, te, tn)) q = route(w, c.e, c.n, te, tn);
                    c.replan = 0.8; c.hasWp = q != null; if (q != null) { c.we = q[0]; c.wn = q[1]; }
                }
                if (c.hasWp) { te = c.we; tn = c.wn; }
            } else c.hasWp = false;
        }
        double want = Math.atan2(tn - c.n, te - c.e), err = wrap(want - c.yaw);
        if (!tactic) vT = Math.min(vT, CAR_VMAX * (1 - Math.min(0.75, Math.abs(err) / 2.0)));
        if (c.hasWp && c.turn && !tactic) vT = Math.min(vT, 9 + 0.7 * Math.hypot(c.turnE - c.e, c.turnN - c.n));
        // sondy překážek (ne v taktice – tam se do cíle najíždí schválně)
        boolean front = !tactic && probe(w, c, 0, Math.max(4, Math.abs(c.v) * 0.9)), left = probe(w, c, 0.6, 5), right = probe(w, c, -0.6, 5);
        double L = c.d.a + c.d.b, ld = Math.max(5, Math.abs(c.v) * 0.7);
        double sc = Math.atan2(2 * L * Math.sin(err), ld) / c.d.maxSteer;    // pure pursuit
        double R = ld / Math.max(1e-3, 2 * Math.abs(Math.sin(err)));          // poloměr oblouku k cíli → rychlost bez smyku
        if (!tactic || ts > 3) vT = Math.min(vT, Math.max(5, Math.sqrt(0.75 * c.d.mu * VehicleDyn.G * R)));
        if (front) { sc = !left ? 1 : !right ? -1 : (err >= 0 ? 1 : -1); vT = Math.min(vT, 7); }
        else if (left && !right) sc = Math.min(sc, -0.3); else if (right && !left) sc = Math.max(sc, 0.3);
        // zaseknutí: couvat s opačným volantem
        if (Math.hypot(c.e - c.ae, c.n - c.an) > 3) { c.ae = c.e; c.an = c.n; c.idle = 0; c.stuck = 0; }
        else if (vT > 3) { c.idle += dt; c.stuck += dt; if (c.idle > 1.2 && c.reverse <= 0 && (c.bumped > 0 || front)) { c.reverse = 1.3; c.idle = 0; } }
        if (c.stuck > 6) { place(c, ke, kn, w, 70, 40, -1); c.stuck = 0; return; }   // beznadějně zaklíněné (6 s na místě): přijede jinudy
        if (Math.hypot(c.e - ke, c.n - kn) > 600) { place(c, ke, kn, w, 120, 40, -1); return; }
        VehicleDyn d = c.d;
        c.bumped = d.lastImpact > 0.5 ? 2 : Math.max(0, c.bumped - dt); d.lastImpact = 0;
        if (c.reverse > 0) { c.reverse -= dt; d.reverse = true; d.throttle = 0.7; d.brake = d.vx > 0.5 ? 1 : 0; d.steerCmd = -clamp(sc, -1, 1); d.handbrake = false; return; }
        d.reverse = false; d.steerCmd = clamp(sc, -1, 1);
        double dv = vT - d.vx;
        if (dv > 0.3) { d.throttle = clamp(dv * 0.35, 0.15, 1); d.brake = 0; }
        else if (dv < -1) { d.throttle = 0; d.brake = clamp(-dv * 0.18, 0, 1); }
        else { d.throttle = 0.1; d.brake = 0; }
        d.handbrake = false;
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


    /** Vrtulník: když cíl vidí, krouží nad ním; jinak letí na poslední známé místo a reflektorem prohledává okolí. Nikoho nezadrží. */
    void stepHeli(double dt, double pe, double pn, double pu, World w) {
        orbit += 0.16 * dt; sweep += dt;
        double fe, fn;                                                           // kam se dívá / kolem čeho krouží
        if (heliSees) { fe = pe; fn = pn; } else { double pr = Math.min(unseen, 6); fe = ke + kve * pr; fn = kn + kvn * pr; }
        double R = heliSees ? 35 : 55, te = fe + R * Math.cos(orbit), tn = fn + R * Math.sin(orbit);
        double tu = Math.max(w.ground(he, hn) + 40, Math.max(w.ground(te, tn) + 40, pu + 25));
        double wve = clamp((te - he) * 0.6, -HELI_V, HELI_V), wvn = clamp((tn - hn) * 0.6, -HELI_V, HELI_V), wvu = clamp((tu - hu) * 0.8, -8, 8);
        double sp = Math.hypot(wve, wvn), vmax = Math.max(HELI_V, Math.hypot(kve, kvn) * 1.1);
        if (sp > vmax) { wve *= vmax / sp; wvn *= vmax / sp; }
        hve += clamp(wve - hve, -HELI_ACC * dt, HELI_ACC * dt); hvn += clamp(wvn - hvn, -HELI_ACC * dt, HELI_ACC * dt); hvu += clamp(wvu - hvu, -5 * dt, 5 * dt);
        if (!w.los(he, hn, hu, he + hve * 2, hn + hvn * 2, hu - 2)) hvu = Math.max(hvu, 9);
        he += hve * dt; hn += hvn * dt; hu += hvu * dt; hu = Math.max(hu, w.ground(he, hn) + 15);
        double wy = Math.atan2(fn - hn, fe - he); hyaw = wrap(hyaw + clamp(wrap(wy - hyaw), -1.2 * dt, 1.2 * dt));
        rotor += dt * 2 * Math.PI * 6.5;
        // kam míří reflektor: na cíl, nebo hledací spirála kolem poslední polohy
        double ae, an, au;
        if (heliSees) { ae = pe; an = pn; au = pu; }
        else { double rr = 8 + 22 * (0.5 + 0.5 * Math.sin(sweep * 0.35)), aa = sweep * 0.9; ae = fe + rr * Math.cos(aa); an = fn + rr * Math.sin(aa); au = w.ground(ae, an); }
        double dx = ae - he, dy = an - hn, dz = au - hu, d = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (d > 1e-3) {
            dx /= d; dy /= d; dz /= d;
            double ang = Math.acos(clamp(le * dx + ln * dy + lu * dz, -1, 1)), mx = BEAM_SLEW * dt;
            if (ang <= mx) { le = dx; ln = dy; lu = dz; }
            else { double k = mx / ang; le += (dx - le) * k; ln += (dy - ln) * k; lu += (dz - lu) * k; double l = Math.sqrt(le * le + ln * ln + lu * lu); le /= l; ln /= l; lu /= l; }
        }
        // je skutečný cíl v kuželu a viditelný?
        double tx = pe - he, ty = pn - hn, tz = pu - hu, td = Math.sqrt(tx * tx + ty * ty + tz * tz);
        inBeam = td < BEAM_RANGE && td > 1e-3 && Math.acos(clamp((le * tx + ln * ty + lu * tz) / td, -1, 1)) < BEAM * 1.15;
        losFree = inBeam && w.los(he, hn, hu - 1, pe, pn, pu + 0.3);
        boolean was = heliSees;
        heliSees = inBeam && losFree || was && td < BEAM_RANGE * 0.8 && w.los(he, hn, hu - 1, pe, pn, pu + 0.3) && unseen < 0.01;   // jednou zachycený cíl drží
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
