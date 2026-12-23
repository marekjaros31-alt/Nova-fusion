package cz.maros.phonemodule.ar;

import java.util.Random;

/**
 * Honička: policejní auta a vrtulník s reflektorem pronásledují dron (metry, z nahoru).
 * Auta: model kola (rozvor 2,7 m, rejd 35°), zrychlení / brzdy, obcházení překážek sondami, couvání ze zaseknutí.
 * Vrtulník: krouží nad dronem, reflektor se natáčí omezenou rychlostí; dron v kuželu s volným výhledem → roste „zaměření“.
 * Úkryt pod střechou nebo za budovou výhled přeruší. Zadržení: zaměření 3,5 s, nebo auto u dronu nízko nad zemí.
 */
final class Chase {
    interface Solid { boolean hit(float x, float y, float z); }

    static final float L = 2.7f, MAX_STEER = (float) Math.toRadians(35), CAR_VMAX = 30f, CAR_ACC = 6.5f, CAR_BRAKE = 9f;
    static final float HELI_V = 30f, HELI_ACC = 7f, BEAM = (float) Math.toRadians(9), BEAM_RANGE = 130f, BEAM_SLEW = (float) Math.toRadians(45);
    static final float LOCK_T = 3.5f;

    static final class Car { float x, y, yaw, v, steer, stuck, reverse; float wheel; float wx, wy, replan; boolean hasWp; float ax, ay, idle; }
    final Car[] cars;
    float hx, hy, hz, hvx, hvy, hvz, hyaw, rotor, orbit;                 // vrtulník
    float lx = 1, ly, lz = -1;                                           // směr reflektoru (jednotkový)
    float lock;                                                          // zaměření 0..LOCK_T
    boolean inBeam, losFree;
    float t, best, caughtT; String caughtBy; int rounds, caught;
    float ground;
    final Random rnd = new Random(); Solid solidRef;
    static final float GRACE = 5f;                                       // první sekundy kola reflektor nezaměřuje

    Chase(int nCars, long seed) { this(nCars); rnd.setSeed(seed); }
    Chase(int nCars) { cars = new Car[nCars]; for (int i = 0; i < nCars; i++) cars[i] = new Car(); }

    /** Nové kolo: auta 45–70 m od dronu na volné zemi, vrtulník 90 m daleko ve 40 m. */
    void reset(float dx, float dy, float groundZ, Solid s) {
        ground = groundZ; t = 0; lock = 0; caughtT = 0; caughtBy = null; rounds++;
        for (int i = 0; i < cars.length; i++) {
            Car c = cars[i];
            for (int k = 0; k < 60; k++) {
                double a = Math.PI * 2 * (i + rnd.nextFloat() * 0.6) / cars.length; float r = 45 + rnd.nextFloat() * 25;
                c.x = dx + (float) (r * Math.cos(a)); c.y = dy + (float) (r * Math.sin(a));
                if (!blocked(s, c.x, c.y)) break;
            }
            c.yaw = (float) Math.atan2(dy - c.y, dx - c.x); c.v = 0; c.steer = 0; c.stuck = 0; c.reverse = 0; c.ax = c.x; c.ay = c.y; c.idle = 0; c.hasWp = false;
        }
        double a = rnd.nextFloat() * Math.PI * 2;
        hx = dx + (float) (90 * Math.cos(a)); hy = dy + (float) (90 * Math.sin(a)); hz = groundZ + 40; hvx = hvy = hvz = 0;
        orbit = (float) a; hyaw = (float) Math.atan2(dy - hy, dx - hx);
        lx = (float) Math.cos(a + 2); ly = (float) Math.sin(a + 2); lz = -0.5f; float n = (float) Math.sqrt(lx * lx + ly * ly + lz * lz); lx /= n; ly /= n; lz /= n;
    }
    void place(Car c, float dx, float dy, Solid s, float r0, float rr) {
        for (int k = 0; k < 80; k++) {
            double a = rnd.nextFloat() * Math.PI * 2; float r = r0 + rnd.nextFloat() * rr;
            float x = dx + (float) (r * Math.cos(a)), y = dy + (float) (r * Math.sin(a));
            if (!cellBlocked(s, (int) Math.floor(x / CELL), (int) Math.floor(y / CELL))) { c.x = (float) Math.floor(x / CELL) * CELL + CELL / 2; c.y = (float) Math.floor(y / CELL) * CELL + CELL / 2; break; }
        }
        c.yaw = (float) Math.atan2(dy - c.y, dx - c.x); c.v = 0; c.steer = 0; c.stuck = 0; c.reverse = 0; c.ax = c.x; c.ay = c.y; c.idle = 0; c.hasWp = false;
    }
    boolean blocked(Solid s, float x, float y) { return s != null && (s.hit(x, y, ground + 0.6f) || s.hit(x, y, ground + 1.3f)); }

    /** Krok hry; vrací true při zadržení v tomto kroku. */
    boolean step(float dt, float px, float py, float pz, float vx, float vy, float vz, Solid s) {
        if (caughtT > 0) { caughtT -= dt; return false; }
        t += dt;
        solidRef = s;
        for (Car c : cars) stepCar(c, dt, px, py, vx, vy, s);
        separate();
        stepHeli(dt, px, py, pz, vx, vy, s);
        float alt = pz - ground;
        for (Car c : cars) {
            float d2 = (c.x - px) * (c.x - px) + (c.y - py) * (c.y - py);
            if (d2 < 3.2f * 3.2f && alt < 2.2f) return catchBy("policejní auto");
        }
        if (lock >= LOCK_T) return catchBy("vrtulník – reflektor");
        return false;
    }
    boolean catchBy(String who) { caught++; caughtBy = who; caughtT = 3f; if (t > best) best = t; return true; }

    void stepCar(Car c, float dt, float px, float py, float vx, float vy, Solid s) {
        float dist = (float) Math.hypot(px - c.x, py - c.y);
        float lead = Math.min(2.5f, dist / Math.max(8f, c.v + 1));            // míří tam, kde dron bude
        float tx = px + vx * lead, ty = py + vy * lead;
        if (s != null && !clear(s, c.x, c.y, tx, ty)) {                      // přímo nejde: cesta mřížkou kolem překážek
            c.replan -= dt;
            if (c.replan <= 0 || !c.hasWp || Math.hypot(c.wx - c.x, c.wy - c.y) < 3) { float[] w = route(s, c.x, c.y, tx, ty); c.replan = 0.7f; c.hasWp = w != null; if (w != null) { c.wx = w[0]; c.wy = w[1]; } }
            if (c.hasWp) { tx = c.wx; ty = c.wy; }
        } else c.hasWp = false;
        float want = (float) Math.atan2(ty - c.y, tx - c.x), err = wrap(want - c.yaw);
        float vTarget = dist < 10 ? Math.max(4, (float) Math.hypot(vx, vy)) : CAR_VMAX * (1 - Math.min(0.7f, Math.abs(err) / 2.2f));
        // sondy překážek před autem
        float look = Math.max(3.5f, Math.abs(c.v) * 0.9f);
        boolean front = probe(s, c, 0, look), left = probe(s, c, 0.6f, look * 0.8f), right = probe(s, c, -0.6f, look * 0.8f);
        float steerCmd = clamp(err * 1.6f, -MAX_STEER, MAX_STEER);
        if (front) { steerCmd = !left ? MAX_STEER : !right ? -MAX_STEER : (err >= 0 ? MAX_STEER : -MAX_STEER); vTarget = Math.min(vTarget, 7); }
        else if (left && !right) steerCmd = Math.min(steerCmd, -0.25f);
        else if (right && !left) steerCmd = Math.max(steerCmd, 0.25f);
        if (c.reverse > 0) { c.reverse -= dt; vTarget = -5; steerCmd = -steerCmd; }
        c.steer += clamp(steerCmd - c.steer, -2.5f * dt, 2.5f * dt);
        float a = vTarget > c.v ? CAR_ACC : -CAR_BRAKE; c.v += clamp(vTarget - c.v, -CAR_BRAKE * dt, CAR_ACC * dt); if (a == 0) c.v += 0;
        c.yaw = wrap(c.yaw + c.v / L * (float) Math.tan(c.steer) * dt);
        float nx = c.x + (float) Math.cos(c.yaw) * c.v * dt, ny = c.y + (float) Math.sin(c.yaw) * c.v * dt;
        float fx = nx + (float) Math.cos(c.yaw) * 2.2f * Math.signum(c.v), fy = ny + (float) Math.sin(c.yaw) * 2.2f * Math.signum(c.v);
        float px2 = -(float) Math.sin(c.yaw) * 0.85f, py2 = (float) Math.cos(c.yaw) * 0.85f;   // přední rohy
        if (blocked(s, nx, ny) || blocked(s, fx, fy) || blocked(s, fx + px2, fy + py2) || blocked(s, fx - px2, fy - py2)
                || blocked(s, fx + px2 * 0.5f, fy + py2 * 0.5f) || blocked(s, fx - px2 * 0.5f, fy - py2 * 0.5f)) {                       // náraz: zastavit, při zaseknutí couvat
            c.v *= -0.2f; c.stuck += dt;
            if (c.stuck > 0.6f && c.reverse <= 0) { c.reverse = 1.4f; c.stuck = 0; }
        } else { c.x = nx; c.y = ny; if (Math.abs(c.v) > 2) c.stuck = Math.max(0, c.stuck - dt); else if (c.reverse <= 0 && vTarget > 3) { c.stuck += dt; if (c.stuck > 2f) { c.reverse = 1.2f; c.stuck = 0; } } }
        c.wheel += c.v * dt / 0.34f;
        if (Math.hypot(c.x - c.ax, c.y - c.ay) > 1.5f) { c.ax = c.x; c.ay = c.y; c.idle = 0; }
        else if ((c.idle += dt) > 5f) place(c, px, py, s, 50, 25);           // zaklíněné auto: přijede jinudy (mimo dohled)
    }
    boolean probe(Solid s, Car c, float da, float d) {
        if (s == null) return false; float a = c.yaw + da;
        float ca = (float) Math.cos(a), sa = (float) Math.sin(a);
        for (float k = 1.5f; k <= d; k += 0.5f) for (float w = -1f; w <= 1.01f; w += 0.333f)    // celá šířka auta
            if (blocked(s, c.x + ca * k - sa * w, c.y + sa * k + ca * w)) return true;
        return false;
    }
    // ---- hledání cesty: mřížka 2 m, buňka zablokovaná, když je překážka do 1,1 m od středu (šířka auta); výsledky se pamatují
    static final float CELL = 2f;
    final java.util.HashMap<Long, Boolean> occ = new java.util.HashMap<Long, Boolean>();
    boolean cellBlocked(Solid s, int i, int j) {
        long k = ((long) i << 32) ^ (j & 0xFFFFFFFFL); Boolean b = occ.get(k); if (b != null) return b;
        float cx = (i + 0.5f) * CELL, cy = (j + 0.5f) * CELL; boolean r = false;
        outer:
        for (float dx = -1.1f; dx <= 1.11f; dx += 0.3f) for (float dy = -1.1f; dy <= 1.11f; dy += 0.3f)   // hustě – i tenký sloupek brány
            if (dx * dx + dy * dy <= 1.25f && blocked(s, cx + dx, cy + dy)) { r = true; break outer; }
        if (occ.size() > 400000) occ.clear();
        occ.put(k, r); return r;
    }
    /** Volná cesta pro auto (střed a boky po 1 m). */
    boolean clear(Solid s, float ax, float ay, float bx, float by) {
        float dx = bx - ax, dy = by - ay, d = (float) Math.hypot(dx, dy); if (d < 1e-3f) return true; float ux = dx / d, uy = dy / d;
        for (float k = 1.0f; k < d; k += 0.3f) for (float w = -0.95f; w <= 0.96f; w += 0.3166f) if (blocked(s, ax + ux * k - uy * w, ay + uy * k + ux * w)) return false;
        return true;
    }
    /** BFS v okně kolem auta a cíle; vrací nejvzdálenější viditelný bod cesty (nejvýš 16 m), nebo null. */
    float[] route(Solid s, float ax, float ay, float bx, float by) {
        int si = (int) Math.floor(ax / CELL), sj = (int) Math.floor(ay / CELL), ti = (int) Math.floor(bx / CELL), tj = (int) Math.floor(by / CELL);
        int i0 = Math.min(si, ti) - 25, j0 = Math.min(sj, tj) - 25, W = Math.min(200, Math.abs(si - ti) + 51), H = Math.min(200, Math.abs(sj - tj) + 51);
        int[] prev = new int[W * H]; java.util.Arrays.fill(prev, -2);
        int[] q = new int[W * H]; int qh = 0, qt = 0;
        int s0 = (sj - j0) * W + (si - i0); if (s0 < 0 || s0 >= W * H) return null;
        prev[s0] = -1; q[qt++] = s0; int best = s0; float bestD = Float.MAX_VALUE;
        int[] di = { 1, -1, 0, 0, 1, 1, -1, -1 }, dj = { 0, 0, 1, -1, 1, -1, 1, -1 };
        while (qh < qt) {
            int c = q[qh++]; int ci = c % W, cj = c / W;
            float dd = (float) Math.hypot(ci + i0 - ti, cj + j0 - tj); if (dd < bestD) { bestD = dd; best = c; if (dd == 0) break; }
            for (int k = 0; k < 8; k++) {
                int ni = ci + di[k], nj = cj + dj[k]; if (ni < 0 || nj < 0 || ni >= W || nj >= H) continue;
                int n = nj * W + ni; if (prev[n] != -2) continue;
                if (cellBlocked(s, ni + i0, nj + j0)) { prev[n] = -3; continue; }
                if (k >= 4 && (cellBlocked(s, ci + di[k] + i0, cj + j0) || cellBlocked(s, ci + i0, cj + dj[k] + j0))) continue;   // úhlopříčně ne přes roh
                prev[n] = c; q[qt++] = n;
            }
        }
        if (best == s0) return null;
        java.util.ArrayList<Integer> path = new java.util.ArrayList<Integer>();
        for (int c = best; c >= 0; c = prev[c]) path.add(c);
        float[] out = null;
        for (int k = path.size() - 2; k >= 0; k--) {                         // od auta dál po cestě
            int c = path.get(k); float x = (c % W + i0 + 0.5f) * CELL, y = (c / W + j0 + 0.5f) * CELL;
            if (out != null && (Math.hypot(x - ax, y - ay) > 16 || !clear(s, ax, ay, x, y))) break;
            out = new float[] { x, y };
        }
        return out;
    }

    void separate() {
        for (int i = 0; i < cars.length; i++) for (int j = i + 1; j < cars.length; j++) {
            Car a = cars[i], b = cars[j]; float dx = b.x - a.x, dy = b.y - a.y, d = (float) Math.hypot(dx, dy);
            if (d < 4.6f && d > 1e-3f) { float k = (4.6f - d) / 2 / d;
                float ax = a.x - dx * k, ay = a.y - dy * k, bx = b.x + dx * k, by = b.y + dy * k;   // odstrčit jen tam, kde není zeď
                if (!blocked(solidRef, ax, ay)) { a.x = ax; a.y = ay; }
                if (!blocked(solidRef, bx, by)) { b.x = bx; b.y = by; } }
        }
    }

    void stepHeli(float dt, float px, float py, float pz, float vx, float vy, Solid s) {
        orbit += 0.16f * dt;
        float R = 32, tx = px + vx * 1.5f + R * (float) Math.cos(orbit), ty = py + vy * 1.5f + R * (float) Math.sin(orbit), tz = Math.max(ground + 32, pz + 20);
        float ex = tx - hx, ey = ty - hy, ez = tz - hz;
        float wvx = clamp(ex * 0.6f, -HELI_V, HELI_V), wvy = clamp(ey * 0.6f, -HELI_V, HELI_V), wvz = clamp(ez * 0.8f, -8, 8);
        float sp = (float) Math.hypot(wvx, wvy); if (sp > HELI_V) { wvx *= HELI_V / sp; wvy *= HELI_V / sp; }
        hvx += clamp(wvx - hvx, -HELI_ACC * dt, HELI_ACC * dt); hvy += clamp(wvy - hvy, -HELI_ACC * dt, HELI_ACC * dt); hvz += clamp(wvz - hvz, -5 * dt, 5 * dt);
        if (s != null && (s.hit(hx + hvx * 1.5f, hy + hvy * 1.5f, hz - 1) || s.hit(hx, hy, hz - 3))) hvz = Math.max(hvz, 9);   // přes střechy výš
        hx += hvx * dt; hy += hvy * dt; hz += hvz * dt;
        float wantYaw = (float) Math.atan2(py - hy, px - hx); hyaw = wrap(hyaw + clamp(wrap(wantYaw - hyaw), -1.2f * dt, 1.2f * dt));
        rotor += dt * 2 * (float) Math.PI * 6.5f;
        // reflektor: natáčení k dronu omezenou rychlostí
        float dx = px - hx, dy = py - hy, dz = pz - hz, d = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (d > 1e-3f) {
            dx /= d; dy /= d; dz /= d;
            float cos = clamp(lx * dx + ly * dy + lz * dz, -1, 1), ang = (float) Math.acos(cos), maxA = BEAM_SLEW * dt;
            if (ang <= maxA) { lx = dx; ly = dy; lz = dz; }
            else { float k = maxA / ang; lx += (dx - lx) * k; ly += (dy - ly) * k; lz += (dz - lz) * k; float n = (float) Math.sqrt(lx * lx + ly * ly + lz * lz); lx /= n; ly /= n; lz /= n; }
            inBeam = d < BEAM_RANGE && (float) Math.acos(clamp(lx * dx + ly * dy + lz * dz, -1, 1)) < BEAM;
            losFree = inBeam && los(s, hx, hy, hz, px, py, pz);
        } else { inBeam = losFree = false; }
        float gain = clamp(1.5f - d / 90f, 0.35f, 1f);                       // zblízka zaměří rychleji
        if (inBeam && losFree && t > GRACE) lock = Math.min(LOCK_T, lock + dt * gain); else lock = Math.max(0, lock - 0.6f * dt);
    }
    /** Volný výhled (vzorky po 0,8 m, poslední metr u dronu se nepočítá). */
    static boolean los(Solid s, float ax, float ay, float az, float bx, float by, float bz) {
        if (s == null) return true;
        float dx = bx - ax, dy = by - ay, dz = bz - az, d = (float) Math.sqrt(dx * dx + dy * dy + dz * dz); int n = (int) ((d - 1) / 0.8f);
        for (int i = 1; i < n; i++) { float k = i * 0.8f / d; if (s.hit(ax + dx * k, ay + dy * k, az + dz * k)) return false; }
        return true;
    }
    /** Kde reflektor dopadá na zem (nebo null, když míří nad obzor). */
    float[] spot() { if (lz > -0.05f) return null; float k = (ground - hz) / lz; return new float[] { hx + lx * k, hy + ly * k, k }; }
    float nearestCar(float px, float py) { float m = Float.MAX_VALUE; for (Car c : cars) m = Math.min(m, (float) Math.hypot(c.x - px, c.y - py)); return m; }

    static float wrap(float a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }
    static float clamp(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
}
