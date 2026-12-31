package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;

import org.json.JSONArray;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/** Režim Hra: herní logika (scénáře, ničení, oheň, nástroje, provoz, multiplayer párty) a kreslení. Data v {@link SimGame}. */
abstract class SimGamePlay extends SimGame {
    SimGamePlay(Context c, double lat, double lon) { super(c, lat, lon); }

    // ================================================================ krok simulace
    @Override void step(double dt) {
        if (game) preStep(dt);
        super.step(dt);
    }
    private double pvx, pvy, pr0, px0, py0, ppsi; private boolean pAir;
    @Override void stepCarDyn(double dt) {
        if (!game) { super.stepCarDyn(dt); return; }
        VehicleDyn d = pcar;
        pAir = air && d != null;
        if (pAir) { pvx = d.vx; pvy = d.vy; pr0 = d.r; px0 = d.x; py0 = d.y; ppsi = d.psi; }
        double u0 = u;
        super.stepCarDyn(dt);
        airPost(dt, u0);
    }
    @Override void stepShots(double dt) { super.stepShots(dt); if (game) gameStep(dt); }
    @Override void drawRaid(Canvas c) { super.drawRaid(c); if (game) { try { drawGame(c); } catch (RuntimeException ex) { lastGameErr = ex.toString(); } } }
    String lastGameErr;

    // ---------------------------------------------------------------- skoky auta (balistický let z rampy / hrany)
    private double vzG, uPrev = Double.NaN;
    void airPost(double dt, double u0) {
        VehicleDyn d = pcar; if (d == null || dt <= 0) return;
        double g = u;                                                             // super.syncCar: povrch pod autem
        if (pAir) {                                                               // ve vzduchu: bez trakce, jen mírné natáčení volantem
            double steer = Math.abs(rx) > 0.05 ? rx : lx;
            d.vx = pvx; d.vy = pvy; d.r = pr0 * 0.998 - steer * 2.6 * dt;
            double c = Math.cos(ppsi), s = Math.sin(ppsi);
            d.x = px0 + (pvx * c - pvy * s) * dt; d.y = py0 + (pvx * s + pvy * c) * dt; d.psi = ppsi + d.r * dt;
            super.syncCar();
            g = u;
            airVu -= G * dt; airU += airVu * dt; airT += dt;
            double yw = yaw; airSpin += Math.abs(((yw - lastYawAir + 540) % 360) - 180); lastYawAir = yw;
            if (airU <= g) {                                                      // dopad
                double imp = -airVu; air = false; u = g; onGround = true;
                if (imp > 11) { d.hurt(imp - 6); if (audio != null) audio.bang++; burst(K_DIRT, e, n, g, 18, 5, 0.9, 0.3, 0xFF8D6E63); }
                landStunt(imp);
            } else { u = airU; onGround = false; pitch = Math.atan2(airVu, Math.max(3, Math.abs(d.vx))) / D2R * 0.6; }
            uPrev = u; vzG = airVu;
            return;
        }
        if (!Double.isNaN(uPrev) && Math.abs(g - uPrev) > 2.5) { uPrev = g; vzG = 0; return; }   // přesun / obnova: žádný falešný skok
        if (!Double.isNaN(uPrev)) {
            double pred = uPrev + vzG * dt - 0.5 * G * dt * dt;
            if (vzG > 1.2 && g < pred - 0.04 && Math.abs(d.vx) > 5) {              // povrch utekl pod kolama rychleji než gravitace: vzlet
                air = true; airU = pred; airVu = vzG - G * dt; airT = 0; airSpin = 0; lastYawAir = yaw; u = airU; onGround = false;
                uPrev = u; return;
            }
            vzG = VehicleDyn.clamp(vzG + (((g - uPrev) / dt) - vzG) * Math.min(1, dt * 30), -20, 15);
        }
        uPrev = g;
    }
    void landStunt(double imp) {
        if (airT < 0.45) return;
        int pts = (int) (airT * 150);
        String s = String.format(Locale.US, "SKOK %.1f s", airT);
        int spins = (int) Math.round(airSpin / 360 - 0.15);
        if (spins >= 1) { pts += 500 * spins; s += " · OTOČKA " + (spins * 360) + "°"; }
        if (imp > 13) { pts /= 2; s += " · tvrdý dopad"; } else if (airT > 1.2) { pts += 100; s += " · čistý dopad"; }
        if (comboT > 0) stuntCombo = Math.min(5, stuntCombo + 1); else stuntCombo = 1;
        comboT = 3.5;
        pts = (int) (pts * stuntCombo);
        if (stuntCombo > 1) s += " · COMBO ×" + (int) stuntCombo;
        points(pts, null); pop(s + "  +" + pts, e, n, u + 3.5, 0xFF69F0AE); ding(2);
        if (airT > 2) say("🤸 " + s);
    }

    // ---------------------------------------------------------------- nárazy do ničitelných věcí, nitro, bagr
    void preStep(double dt) {
        if (mode == CAR && pcar != null) {
            VehicleDyn d = pcar;
            if (gVeh == V_BAGR) { d.power = 70000; d.mu = Math.max(d.mu, 1.2); if (Math.abs(d.vx) > 4.2) d.vx *= 0.94; }
            if (gVeh == V_FIRE && d.vx > 30) d.vx *= 0.995;
            if (nitroOn && nitroTank > 0.01 && d.vx > -1 && !air && gVeh != V_BAGR) {
                d.vx += 8.5 * dt; nitroTank = Math.max(0, nitroTank - dt / 3.2);
                double s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
                if (gr.nextInt(2) == 0) part(K_NITRO, e - s * 2.5, n - c * 2.5, u + 0.5, -s * 6 + gr.nextGaussian(), -c * 6 + gr.nextGaussian(), gr.nextGaussian() * 0.5, 0.35, 0.35, 0xFF40C4FF);
            } else nitroTank = Math.min(1, nitroTank + dt * 0.05);
        }
        if (air || crashed || mode == FREE || camMode(mode)) return;
        boolean groundVeh = mode == CAR || mode == MOTO || mode == BIKE || mode == WALK || mode == ROBOT || mode == RC;
        if (!groundVeh && !(mode == HELI || mode == DRONE) || mode != CAR && mode != MOTO && u - ground(e, n) > 1.5) return;
        double vs = Math.abs(spd), R = mode == CAR ? 2.5 : mode == WALK ? 0.6 : 1.3;
        double s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
        for (GObj o : new ArrayList<GObj>(near(e, n, R + 4))) {
            if (o.down || o.gone) continue;
            double dx = o.e - e, dy = o.n - n, ahead = dx * s + dy * c;
            if (mode == CAR && ahead < -0.5) continue;
            boolean hit = false;
            for (double k = 0; k <= 1.01; k += 0.5) if (inObj(o, e + s * R * k, n + c * R * k, mode == CAR ? 1.05 : 0.35)) hit = true;
            if (!hit) continue;
            double force = vs * (gVeh == V_BAGR ? 4 : 1);
            switch (o.kind) {
                case GameWorld.O_TREE: case GameWorld.O_PINE: case GameWorld.O_LAMP:
                    if (force > (o.kind == GameWorld.O_LAMP ? 5 : 3.5) && mode == CAR) { fell(o, yaw, vs); if (pcar != null && gVeh != V_BAGR) pcar.vx *= 0.78; }
                    break;
                case GameWorld.O_CRATE: case GameWorld.O_BENCH: if (vs > 1.2) { smash(o, yaw, vs); if (pcar != null) pcar.vx *= 0.93; } break;
                case GameWorld.O_BARREL: if (vs > 1.2) explodeBarrel(o); break;
                case GameWorld.O_CONE: if (vs > 0.8) { o.down = true; o.fallDir = yaw; o.vx = s * vs * 0.8; o.vy = c * vs * 0.8; points(1, null); } break;
                case GameWorld.O_FENCE: if (force > 2.5 && !o.ruin) { o.ruin = true; burst(K_CHUNK, o.e, o.n, objBase(o) + 0.6, 6, 4, 1.4, 0.4, GameMeshes.WOOD); points(3, "plot"); if (audio != null) audio.bang++; } break;
                default: break;
            }
        }
    }
    void fell(GObj o, double dir, double force) {
        o.down = true; o.fallDir = dir; o.fall = 0; o.fallV = 20 + force * 3;
        double b = objBase(o);
        for (int i = 0; i < 14; i++) part(K_LEAF, o.e + gr.nextGaussian() * 2, o.n + gr.nextGaussian() * 2, b + 4 + gr.nextDouble() * 3, gr.nextGaussian(), gr.nextGaussian(), 0.5, 3, 0.28, gr.nextBoolean() ? GameMeshes.LEAF1 : GameMeshes.LEAF3);
        if (audio != null) audio.bang++;
        if (scen != S_FIRE) points(o.kind == GameWorld.O_LAMP ? 5 : 10, o.kind == GameWorld.O_LAMP ? "lampa" : "strom");
    }
    void smash(GObj o, double dir, double force) {
        o.gone = true;
        double b = objBase(o);
        for (int i = 0; i < 9; i++) { double a = (dir + gr.nextGaussian() * 40) * D2R, v = force * (0.4 + gr.nextDouble() * 0.6); part(K_CHUNK, o.e, o.n, b + 0.6, Math.sin(a) * v, Math.cos(a) * v, 2 + gr.nextDouble() * 3, 2.5, 0.35, gr.nextBoolean() ? GameMeshes.WOOD : GameMeshes.WOOD_D); }
        if (audio != null) audio.bang++;
        points(5, o.kind == GameWorld.O_BENCH ? "lavička" : "bedna");
        if (o.kind == GameWorld.O_CRATE && gr.nextInt(3) == 0) { Pick p = new Pick(); p.kind = gr.nextInt(4) == 0 ? P_NITRO : P_COIN; p.e = o.e; p.n = o.n; p.u = b; picks.add(p); }
    }
    void explodeBarrel(GObj o) { o.gone = true; explode(o.e, o.n, objBase(o) + 0.6, 0.7, false); points(15, "sud"); }

    // ================================================================ hlavní krok hry
    double fireTimer, partyT;
    void gameStep(double dt) {
        if (gRunning) {
            gTime += dt;
            if (gLimit > 0 && gTime >= gLimit) timeUp();
        }
        if (bannerT > 0) bannerT -= dt;
        if (comboT > 0) comboT -= dt;
        for (int i = pops.size() - 1; i >= 0; i--) { Pop q = pops.get(i); q.t += dt; q.u += dt * 1.2; if (q.t > 1.8) pops.remove(i); }
        stepObjects(dt);
        stepPicks(dt);
        if (actionDown) useTool(dt); else if (audio != null) audio.hiss = 0;
        toolCool -= dt;
        stepRockets(dt);
        stepMarbles(dt);
        if (ball != null) stepBall(dt);
        stepBots(dt);
        stepPeds(dt);
        stepParts(dt);
        if (gRunning) scenStep(dt);
        if (mpOn()) { partyT -= dt; if (partyT <= 0) { partyT = 0.07; partyNet(); } }
    }

    // ---------------------------------------------------------------- objekty: pád, oheň, posun
    void stepObjects(double dt) {
        fireTimer -= dt; boolean spread = fireTimer <= 0; if (spread) fireTimer = 0.5;
        for (int i = 0; i < objs.size(); i++) {
            GObj o = objs.get(i); if (o.gone) continue;
            if (o.down && o.fall < 88 && (o.tree() || o.kind == GameWorld.O_LAMP)) {
                o.fallV += (90 + o.fall * 3) * dt; o.fall = Math.min(88, o.fall + o.fallV * dt);
                if (o.fall >= 88) { double b = objBase(o), s = Math.sin(o.fallDir * D2R), c = Math.cos(o.fallDir * D2R); burst(K_DIRT, o.e + s * 5 * o.sc, o.n + c * 5 * o.sc, b + 0.3, 12, 4, 0.8, 0.3, 0xFF8D6E63); }
            }
            if (o.kind == GameWorld.O_CONE && o.down && (Math.abs(o.vx) + Math.abs(o.vy) > 0.05)) { omove(o, o.e + o.vx * dt, o.n + o.vy * dt); o.vx *= 1 - 2 * dt; o.vy *= 1 - 2 * dt; o.spin += dt * 400; }
            if (o.fire > 0) {
                o.fire = Math.min(1, o.fire + dt * 0.22); o.burnT += dt;
                if (Math.hypot(o.e - cx, o.n - cy) < 300 && gr.nextDouble() < dt * (o.building() ? 24 : 12) * o.fire) {
                    double b = objBase(o), hh = o.down ? 1 : o.h * (o.building() ? 1.0 : 0.75), sz = o.building() ? 4 : 1.6;
                    part(K_FIRE, o.e + gr.nextGaussian() * sz * 0.6, o.n + gr.nextGaussian() * sz * 0.6, b + hh * (0.4 + gr.nextDouble() * 0.6), gr.nextGaussian() * 0.3, gr.nextGaussian() * 0.3, 2 + gr.nextDouble(), 0.8 + gr.nextDouble() * 0.6, sz * (0.5 + gr.nextDouble() * 0.5), 0);
                    if (gr.nextInt(3) == 0) part(K_SMOKE, o.e, o.n, b + hh + 1, gr.nextGaussian() * 0.5 + 0.8, gr.nextGaussian() * 0.5, 2.5, 4 + gr.nextDouble() * 3, sz * 1.2, 0);
                }
                if (spread && o.fire > 0.55) for (GObj q : near(o.e, o.n, 9)) {
                    if (q == o || !q.burnable() || q.fire > 0) continue;
                    double dd = Math.hypot(q.e - o.e, q.n - o.n) - (q.building() ? q.hx : 0) - (o.building() ? o.hx : 0);
                    if (dd < 6 && gr.nextDouble() < (scen == S_FIRE ? 0.05 : 0.09)) q.fire = 0.05;
                }
                double life = o.building() ? 34 : o.tree() ? 20 : 9;
                if (o.burnT > life) {
                    o.fire = 0; o.burnt = true;
                    if (o.tree() && !o.down) fell(o, gr.nextDouble() * 360, 2);
                    if (o.kind == GameWorld.O_CRATE || o.kind == GameWorld.O_BENCH || o.kind == GameWorld.O_FENCE) o.gone = true;
                    if (o.building()) { if (scen == S_FIRE && gRunning) { fireLost++; say("🔥 Dům shořel (" + fireLost + "/4)"); } if (audio != null) audio.bang++; }
                }
            }
        }
    }
    /** Zapálit / přidat oheň v okolí bodu (plamenomet, výbuch). */
    void ignite(double pe, double pn, double r, double amt) {
        for (GObj o : near(pe, pn, r + 6)) {
            if (!o.burnable()) continue;
            double dd = o.building() ? (inObj(o, pe, pn, r) ? 0 : 99) : Math.hypot(o.e - pe, o.n - pn) - r;
            if (dd > 0.5) continue;
            if (o.fire <= 0) { o.fire = Math.max(o.fire, amt); o.burnT = 0; if (scen == S_FREE) points(2, null); } else o.fire = Math.min(1, o.fire + amt * 0.2);
        }
    }
    /** Hasit v okolí bodu. */
    void douse(double pe, double pn, double pu, double r, double amt) {
        for (GObj o : near(pe, pn, r + 7)) {
            if (o.fire <= 0) continue;
            boolean in = o.building() ? inObj(o, pe, pn, r + 1.5) : Math.hypot(o.e - pe, o.n - pn) < r + 1.8;
            if (!in) continue;
            o.fire -= amt;
            if (o.fire <= 0) {
                o.fire = 0; o.burnT = Math.max(0, o.burnT - 6);
                burst(K_SMOKE, o.e, o.n, objBase(o) + o.h * 0.6, 6, 1.5, 2.5, 3, 0);
                int pts = o.building() ? 50 : 15; points(pts, "uhašeno"); ding(3);
                if (o.building() && scen == S_FIRE) fireSaved++;
            }
        }
    }

    // ---------------------------------------------------------------- výbuch: kráter, ničení, oheň, odhození
    void explode(double pe, double pn, double pu, double power, boolean mine) {
        Boom b = new Boom(); b.e = pe; b.n = pn; b.u = pu; b.size = 6 * power + 2; booms.add(b);
        if (audio != null) audio.bang++;
        double g = ground(pe, pn);
        if (pu - g < 2.5) { gw.crater(pe, pn, 2.6 + 1.6 * power, 0.7 + 1.1 * power); dirtyTex(pe, pn, 8); burst(K_DIRT, pe, pn, g + 0.3, 30, 9 * power, 1.4, 0.4, 0xFF6D4C41); }
        burst(K_SPARK, pe, pn, pu, 24, 14 * power, 0.6, 0.25, 0xFFFFD54F);
        burst(K_SMOKE, pe, pn, pu + 1, 8, 2, 3, 4, 0);
        double R = 4 + 3 * power;
        for (GObj o : new ArrayList<GObj>(near(pe, pn, R + 8))) {
            if (o.gone) continue;
            double dd = o.building() ? (inObj(o, pe, pn, R * 0.7) ? 0 : 99) : Math.hypot(o.e - pe, o.n - pn);
            if (dd > R) continue;
            double dir = Math.atan2(o.e - pe, o.n - pn) / D2R;
            if (o.tree() || o.kind == GameWorld.O_LAMP) { if (!o.down) fell(o, dir, 12); }
            else if (o.kind == GameWorld.O_CRATE || o.kind == GameWorld.O_BENCH) smash(o, dir, 10);
            else if (o.kind == GameWorld.O_BARREL) { o.gone = true; explode(o.e, o.n, objBase(o) + 0.6, 0.7, mine); }
            else if (o.kind == GameWorld.O_CONE || o.kind == GameWorld.O_FENCE || o.kind == GameWorld.O_WALL) { if (o.kind == GameWorld.O_CONE) { o.down = true; o.vx = Math.sin(dir * D2R) * 8; o.vy = Math.cos(dir * D2R) * 8; } else { o.ruin = true; if (o.kind == GameWorld.O_WALL) o.gone = true; } burst(K_CHUNK, o.e, o.n, objBase(o) + 0.5, 6, 6, 1.6, 0.35, o.kind == GameWorld.O_WALL ? 0xFFE53935 : GameMeshes.WOOD); }
            else if (o.building()) {
                o.hp -= 40 * power;
                burst(K_CHUNK, pe, pn, pu, 12, 9, 2.2, 0.5, 0xFF9E9E9E);
                if (o.hp <= 0 && !o.ruin) { o.ruin = true; o.fire = 0; burst(K_SMOKE, o.e, o.n, objBase(o) + 3, 16, 3, 4, 6, 0); burst(K_CHUNK, o.e, o.n, objBase(o) + 4, 30, 10, 2.5, 0.6, 0xFFBDBDBD); if (mine) points(80, "zbořeno"); }
            }
            if (o.burnable() && dd < R * 0.8 && gr.nextDouble() < 0.4) { o.fire = Math.max(o.fire, 0.2); }
        }
        for (Bot bt : bots) {                                                     // auta odhodí
            double dd = Math.hypot(bt.d.x - pe, bt.d.y - pn); if (dd > R + 2) continue;
            double k = (1 - dd / (R + 2)) * 9 * power, a = Math.atan2(bt.d.y - pn, bt.d.x - pe);
            bt.d.setWorldVel(bt.d.ve() + Math.cos(a) * k, bt.d.vn() + Math.sin(a) * k); bt.d.r += (gr.nextDouble() - 0.5) * 3; bt.d.hurt(k * 1.5); bt.stun = 2.5;
        }
        for (Ball m : marbles) { double dd = Math.hypot(m.e - pe, m.n - pn); if (dd < R + 3) { double a = Math.atan2(m.n - pn, m.e - pe), k = (1 - dd / (R + 3)) * 14; m.ve += Math.cos(a) * k; m.vn += Math.sin(a) * k; m.vu += k * 0.6; } }
        if (ball != null) { double dd = Math.hypot(ball.e - pe, ball.n - pn); if (dd < R + 3) { double a = Math.atan2(ball.n - pn, ball.e - pe), k = (1 - dd / (R + 3)) * 16; ball.ve += Math.cos(a) * k; ball.vn += Math.sin(a) * k; ball.vu += k * 0.7; } }
        for (Ped pd : peds) if (Math.hypot(pd.e - pe, pd.n - pn) < R + 10) { pd.hop = 0.7; pd.hopDir = Math.atan2(pd.e - pe, pd.n - pn) / D2R; }
        for (Threat t : new ArrayList<Threat>(threats)) if (Math.sqrt((t.e - pe) * (t.e - pe) + (t.n - pn) * (t.n - pn) + (t.u - pu) * (t.u - pu)) < R + 4) killThreat(t, "– raketa");
        if (mode != FREE && !camMode(mode) && !crashed && mine == false) {          // cizí výbuch u mě
            double dd = Math.sqrt((e - pe) * (e - pe) + (n - pn) * (n - pn) + (u - pu) * (u - pu));
            if (dd < R * 0.6 && mode != CAR) crash("Výbuch");
        }
    }

    // ---------------------------------------------------------------- nástroje
    double toolCool, digLift = 1, digT; boolean digFull, digDown;
    void useTool(double dt) {
        if (mode == FREE || camMode(mode) || crashed) return;
        double ay = aimYaw() * D2R, ap = aimPitch() * D2R;
        double fs = Math.sin(ay), fc = Math.cos(ay), cp = Math.cos(ap), sp = Math.sin(ap);
        double oe = e + fs * 2.6, on = n + fc * 2.6, ou = u + (mode == CAR ? (gVeh == V_FIRE ? 2.9 : 1.3) : mode == WALK ? 1.4 : -0.6);
        double ve0 = ve_(), vn0 = vn_();
        switch (tool) {
            case T_ROCKET:
                if (toolCool > 0) break;
                toolCool = 0.7;
                Rocket r = new Rocket(); r.e = oe; r.n = on; r.u = ou; r.mine = true; double v = 75;
                r.ve = fs * cp * v + ve0; r.vn = fc * cp * v + vn0; r.vu = sp * v; rockets.add(r);
                if (audio != null) audio.bang++;
                break;
            case T_FLAME:
                for (int i = 0; i < 4; i++) { double a = ay + gr.nextGaussian() * 0.1, vv = 13 + gr.nextDouble() * 5; part(K_FLAME, oe, on, ou, Math.sin(a) * vv * cp + ve0, Math.cos(a) * vv * cp + vn0, sp * vv + gr.nextGaussian() + 1, 0.7, 0.5, 0); }
                if (audio != null) audio.hiss = 0.8f;
                break;
            case T_WATER:
                for (int i = 0; i < 5; i++) { double a = ay + gr.nextGaussian() * 0.05, vv = 22 + gr.nextDouble() * 4, el = ap + 0.22 + gr.nextGaussian() * 0.04; part(K_WATER, oe, on, ou, Math.sin(a) * vv * Math.cos(el) + ve0, Math.cos(a) * vv * Math.cos(el) + vn0, Math.sin(el) * vv, 3, 0.25, 0xFF4FC3F7); }
                if (audio != null) audio.hiss = 0.5f;
                break;
            case T_MARBLE:
                if (toolCool > 0) break;
                toolCool = 0.35;
                if (scen == S_MARBLE) { releaseMarbles(); actionDown = false; break; }
                Ball m = new Ball(); m.R = 0.55; m.col = gr.nextInt(GameMeshes.MARBLE.length); m.e = oe; m.n = on; m.u = Math.max(ou, ground(oe, on) + m.R); m.ve = fs * 6 + ve0; m.vn = fc * 6 + vn0; marbles.add(m);
                if (marbles.size() > 40) marbles.remove(0);
                break;
            case T_DIG:
                if (toolCool > 0) break;
                toolCool = 1.1; digDown = true; digT = 0.55;
                double de = e + fs * 6.2, dn = n + fc * 6.2;
                if (!digFull) {
                    double vol = gw.deform(de, dn, 2.3, -0.55); digFull = true;
                    burst(K_DIRT, de, dn, ground(de, dn) + 0.4, 18, 3, 1, 0.35, 0xFF6D4C41);
                    for (GObj o : new ArrayList<GObj>(near(de, dn, 6))) {
                        if (o.gone) continue;
                        if (o.building() && inObj(o, de, dn, 1.8)) { o.hp -= 26; burst(K_CHUNK, de, dn, objBase(o) + 2.5, 10, 4, 1.8, 0.45, 0xFFBDBDBD); if (o.hp <= 0 && !o.ruin) { o.ruin = true; points(80, "zbořeno"); burst(K_SMOKE, o.e, o.n, objBase(o) + 3, 14, 3, 4, 6, 0); } if (audio != null) audio.bang++; }
                        else if ((o.tree() || o.kind == GameWorld.O_LAMP) && !o.down && Math.hypot(o.e - de, o.n - dn) < 3) fell(o, aimYaw(), 3);
                        else if ((o.kind == GameWorld.O_CRATE || o.kind == GameWorld.O_BENCH) && Math.hypot(o.e - de, o.n - dn) < 2.5) smash(o, aimYaw(), 4);
                        else if (o.kind == GameWorld.O_FENCE && Math.hypot(o.e - de, o.n - dn) < 3) o.ruin = true;
                    }
                    if (vol > 0.5) points(2, null);
                } else { gw.deform(de, dn, 2.3, 0.5); digFull = false; burst(K_DIRT, de, dn, ground(de, dn) + 1.4, 14, 2, 1, 0.35, 0xFF8D6E63); }
                dirtyTex(de, dn, 6);
                break;
            case T_BUILD:
                if (toolCool > 0) break;
                toolCool = 0.6; actionDown = false;
                build(e + fs * 9, n + fc * 9, yaw);
                break;
            default: break;
        }
    }
    double aimYaw() { return mode == WALK ? cyaw : yaw; }
    double aimPitch() { return mode == WALK ? Math.max(-10, cpitch + 8) : (mode == HELI || mode == DRONE) ? -14 : (mode == JET || mode == PLANE) ? pitch - 4 : gVeh == V_FIRE ? 4 : 2; }
    double ve_() { return mode == CAR && pcar != null ? pcar.ve() : mvE; }
    double vn_() { return mode == CAR && pcar != null ? pcar.vn() : mvN; }
    void stepRockets(double dt) {
        for (int i = rockets.size() - 1; i >= 0; i--) {
            Rocket r = rockets.get(i);
            r.t += dt; r.vu -= G * 0.15 * dt;
            int sub = 4; boolean hit = false;
            for (int k = 0; k < sub && !hit; k++) {
                r.e += r.ve * dt / sub; r.n += r.vn * dt / sub; r.u += r.vu * dt / sub;
                double g = ground(r.e, r.n);
                if (r.u <= g + 0.2 || hitsBuilding(r.e, r.n, r.u - 0.3, r.u + 0.3, 0.3)) hit = true;
                for (Bot b : bots) if (!hit && Math.hypot(b.d.x - r.e, b.d.y - r.n) < 2.4 && Math.abs(b.u + 0.8 - r.u) < 1.6) hit = true;
                for (Threat t : threats) if (!hit && Math.sqrt((t.e - r.e) * (t.e - r.e) + (t.n - r.n) * (t.n - r.n) + (t.u - r.u) * (t.u - r.u)) < 6) hit = true;
            }
            if (gr.nextInt(2) == 0) part(K_SMOKE, r.e, r.n, r.u, 0, 0, 0.4, 1.4, 0.7, 0);
            if (hit || r.t > 5) { rockets.remove(i); if (hit) explode(r.e, r.n, r.u, 1, r.mine); }
        }
    }

    // ---------------------------------------------------------------- stavění
    void build(double be, double bn, double hd) {
        int k = BUILD[buildKind];
        if (k == 100 || k == 101) { gw.ramps.add(new GameWorld.Ramp(be, bn, hd, k == 100 ? 12 : 22, k == 100 ? 7 : 10, k == 100 ? 2.4 : 5, 0)); dirtyTex(be, bn, 14); }
        else if (k == 102) { Pick p = new Pick(); p.kind = P_RING; p.e = be; p.n = bn; p.u = ground(be, bn); p.hdg = hd; p.idx = 1000 + picks.size(); picks.add(p); }
        else { GObj o = new GObj(); o.kind = k; o.e = be; o.n = bn; o.hdg = hd; o.built = true; o.col = 0xFFE53935; o.var = gr.nextInt(5); oadd(o); }
        burst(K_CONF, be, bn, ground(be, bn) + 1, 12, 3, 1, 0.2, 0xFFFFEB3B);
        ding(1); saveBuilt();
    }
    void saveBuilt() {
        if (!gw.arena) return;
        try {
            JSONArray a = new JSONArray();
            for (GObj o : objs) if (o.built && !o.gone) a.put(new JSONArray().put(o.kind).put(Math.round(o.e * 10) / 10.0).put(Math.round(o.n * 10) / 10.0).put(Math.round(o.hdg)));
            JSONArray r = new JSONArray();
            for (int i = 0; i < gw.ramps.size(); i++) { GameWorld.Ramp q = gw.ramps.get(i); if (i >= baseRamps) r.put(new JSONArray().put(q.e).put(q.n).put(q.hdg).put(q.len).put(q.wid).put(q.h).put(q.kind)); }
            gp.edit().putString("built", a.toString()).putString("ramps", r.toString()).apply();
        } catch (Exception ignored) { }
    }
    int baseRamps;
    @Override void loadBuilt() {
        baseRamps = gw.ramps.size();
        if (!gw.arena) return;
        try {
            JSONArray a = new JSONArray(gp.getString("built", "[]"));
            for (int i = 0; i < a.length(); i++) { JSONArray q = a.getJSONArray(i); GObj o = new GObj(); o.kind = q.getInt(0); o.e = q.getDouble(1); o.n = q.getDouble(2); o.hdg = q.getDouble(3); o.built = true; o.col = 0xFFE53935; oadd(o); }
            JSONArray r = new JSONArray(gp.getString("ramps", "[]"));
            for (int i = 0; i < r.length(); i++) { JSONArray q = r.getJSONArray(i); gw.ramps.add(new GameWorld.Ramp(q.getDouble(0), q.getDouble(1), q.getDouble(2), q.getDouble(3), q.getDouble(4), q.getDouble(5), q.getInt(6))); }
        } catch (Exception ignored) { }
    }
    /** Smazat vše postavené a vrátit terén (Pískoviště). */
    public void clearBuilt() {
        for (GObj o : objs) if (o.built) o.gone = true;
        while (gw.ramps.size() > baseRamps) gw.ramps.remove(gw.ramps.size() - 1);
        gw.resetDig(); texCache.clear(); texB.clear();
        gp.edit().remove("built").remove("ramps").apply();
        for (GObj o : objs) if (!o.built) { o.down = false; o.fall = 0; o.fire = 0; o.burnT = 0; o.burnt = false; o.ruin = false; o.hp = 100; if (o.kind != O_DOME) o.gone = false; }
        say("Svět obnoven");
    }

    // ---------------------------------------------------------------- mince a cíle
    @Override void scatterCoins(int cnt) {
        if (!gw.arena) { for (int i = 0; i < cnt; i++) { double a = gr.nextDouble() * 6.283, r = 10 + gr.nextDouble() * 160; coin(Math.sin(a) * r, Math.cos(a) * r); } return; }
        for (int i = 0; i < cnt; i++) {
            double[] rd = GameWorld.ROADS.get(i % 3 == 0 ? 1 : 0); int k = gr.nextInt(rd.length / 2 - 1) * 2;
            double t = gr.nextDouble(), pe = rd[k] + (rd[k + 2] - rd[k]) * t, pn = rd[k + 1] + (rd[k + 3] - rd[k + 1]) * t;
            coin(pe + gr.nextGaussian() * 1.5, pn + gr.nextGaussian() * 1.5);
        }
        for (int i = 0; i < 6; i++) { double a = gr.nextDouble() * 6.283; Pick p = new Pick(); p.kind = P_NITRO; p.e = Math.sin(a) * GameWorld.LOOP_R; p.n = Math.cos(a) * GameWorld.LOOP_R; p.u = ground(p.e, p.n); picks.add(p); }
    }
    void coin(double pe, double pn) { Pick p = new Pick(); p.kind = P_COIN; p.e = pe; p.n = pn; p.u = ground(pe, pn); picks.add(p); }
    void stepPicks(double dt) {
        if (mode == FREE || camMode(mode) || crashed) return;
        double pu = u + (mode == CAR ? 0.8 : 0.4);
        for (Pick p : picks) {
            if (p.got) continue;
            p.t += dt;
            double dh = Math.hypot(p.e - e, p.n - n);
            switch (p.kind) {
                case P_COIN: if (dh < 2.4 && Math.abs(p.u + 0.9 - pu) < 2.6) { p.got = true; coins++; points(10, null); ding(1); burst(K_SPARK, p.e, p.n, p.u + 0.9, 8, 3, 0.5, 0.2, 0xFFFFD54F); } break;
                case P_NITRO: if (dh < 2.8 && Math.abs(p.u + 1.2 - pu) < 3) { p.got = true; nitroTank = 1; ding(2); pop("NITRO!", p.e, p.n, p.u + 2, 0xFF40C4FF); } break;
                case P_RING: break;
                default: break;
            }
        }
    }

    // ================================================================ auta řízená počítačem
    final VehicleDyn.Ground botGround = new VehicleDyn.Ground() {
        public double slopeX(double x, double y) { return (ground(x + 1, y) - ground(x - 1, y)) / 2; }
        public double slopeY(double x, double y) { return (ground(x, y + 1) - ground(x, y - 1)) / 2; }
    };
    Bot newBot(int role, int col, double be, double bn, double hdgDeg) {
        Bot b = new Bot(); b.role = role; b.col = col; b.mesh = GameMeshes.carColor(col);
        b.d.x = be; b.d.y = bn; b.d.psi = (90 - hdgDeg) * D2R; b.d.m = 1500; b.d.power = 160000; b.d.mu = 1.15; b.d.awd = true; b.u = ground(be, bn);
        bots.add(b); return b;
    }
    @Override void spawnTraffic() {
        int[] cols = { 0xFFE53935, 0xFF1E88E5, 0xFFFDD835, 0xFF43A047, 0xFF8E24AA, 0xFFFF7043, 0xFFECEFF1, 0xFF00ACC1, 0xFF6D4C41, 0xFFEC407A };
        for (int i = 0; i < 10; i++) {                                              // okruh oběma směry
            double a = i * 2 * Math.PI / 10 + 0.2; boolean cw = i % 2 == 0;
            double lane = cw ? 2.1 : -2.1, r = GameWorld.LOOP_R + lane;
            Bot b = newBot(R_TRAFFIC, cols[i], Math.sin(a) * r, Math.cos(a) * r, (a / D2R + (cw ? 90 : 270)) % 360);
            b.path = 0; b.lane = lane; b.seg = cw ? 1 : -1; b.vT = 10 + (i % 3) * 2; b.name = "provoz";
        }
        for (int i = 0; i < 4; i++) {                                               // městečko
            double[] p = GameWorld.ROADS.get(1); int k = i * 2;
            Bot b = newBot(R_TRAFFIC, cols[(i + 3) % cols.length], (p[k] + p[k + 2]) / 2, (p[k + 1] + p[k + 3]) / 2, 0);
            b.path = 1; b.lane = 2.1; b.seg = 1; b.vT = 8; b.name = "provoz";
        }
    }
    /** Cíl na trase provozu: bod o kus dál po silnici (v pravém pruhu). */
    double[] trafficTarget(Bot b) {
        double x = b.d.x, y = b.d.y;
        if (b.path == 0) {
            double a = Math.atan2(x, y), r = GameWorld.LOOP_R + b.lane, step = 14 / r * b.seg;
            return new double[] { Math.sin(a + step) * r, Math.cos(a + step) * r };
        }
        double[] p = GameWorld.ROADS.get(b.path);
        int nseg = p.length / 2 - 1, best = 0; double bd = 1e9;
        for (int i = 0; i < nseg; i++) { double dx = p[i * 2 + 2] - p[i * 2], dy = p[i * 2 + 3] - p[i * 2 + 1], L2 = dx * dx + dy * dy, t = Math.max(0, Math.min(1, ((x - p[i * 2]) * dx + (y - p[i * 2 + 1]) * dy) / L2)); double d = Math.hypot(x - p[i * 2] - t * dx, y - p[i * 2 + 1] - t * dy); if (d < bd) { bd = d; best = i; } }
        double ax = p[best * 2], ay = p[best * 2 + 1], bx = p[best * 2 + 2], by = p[best * 2 + 3], L = Math.hypot(bx - ax, by - ay);
        double t = Math.max(0, Math.min(1, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / (L * L))) + 14 / L;
        while (t > 1) { t -= 1; best = (best + 1) % nseg; ax = p[best * 2]; ay = p[best * 2 + 1]; bx = p[best * 2 + 2]; by = p[best * 2 + 3]; double L2 = Math.hypot(bx - ax, by - ay); t = t * L / L2; L = L2; }
        double tx = ax + (bx - ax) * t, ty = ay + (by - ay) * t, nx = (by - ay) / L, ny = -(bx - ax) / L;
        return new double[] { tx + nx * b.lane, ty + ny * b.lane };
    }
    void drive(Bot b, double tE, double tN, double vT, double dt) {
        VehicleDyn d = b.d;
        double des = Math.atan2(tN - d.y, tE - d.x), err = VehicleDyn.wrap(des - d.psi);
        boolean back = b.revT > 0;
        if (back) { b.revT -= dt; d.reverse = true; d.throttle = 0.7; d.brake = 0; d.steerCmd = -Math.signum(err); return; }
        d.reverse = false;
        double v = d.vx, want = vT * (Math.abs(err) > 1.2 ? 0.45 : 1);
        d.steerCmd = VehicleDyn.clamp(err * 1.8, -1, 1);
        if (v < want) { d.throttle = Math.min(1, (want - v) * 0.5 + 0.2); d.brake = 0; } else { d.throttle = 0; d.brake = Math.min(1, (v - want) * 0.3); }
        if (Math.abs(v) < 0.8 && d.throttle > 0.4) { b.stuckT += dt; if (b.stuckT > 1.4) { b.stuckT = 0; b.revT = 1.2; } } else b.stuckT = 0;
    }
    void stepBots(double dt) {
        if (bots.isEmpty()) return;
        final VehicleDyn.Solid sol = new VehicleDyn.Solid() { public boolean inside(double x, double y) { double g = ground(x, y); return hitsBuilding(x, y, g + 0.15, g + 1.1, 0); } };
        for (Bot b : bots) {
            VehicleDyn d = b.d;
            if (b.immune > 0) b.immune -= dt;
            if (b.stun > 0) { b.stun -= dt; d.throttle = 0; d.brake = 0.4; d.steerCmd = 0; }
            else if (b.out) { d.throttle = 0; d.brake = 1; d.steerCmd = 0; b.outT += dt; if (gr.nextDouble() < dt * 6 && Math.hypot(d.x - cx, d.y - cy) < 250) part(K_SMOKE, d.x, d.y, b.u + 1.2, 0.6, 0, 1.5, 3, 1.4, 0); }
            else switch (b.role) {
                case R_TRAFFIC: {
                    double[] t = trafficTarget(b); double vT = b.vT;
                    double s = Math.cos(d.psi), c = Math.sin(d.psi);                // dopředu (vých., sev.)
                    for (Bot o : bots) { if (o == b) continue; double dx = o.d.x - d.x, dy = o.d.y - d.y, f = dx * s + dy * c, l = Math.abs(-dx * c + dy * s); if (f > 0 && f < 16 && l < 2.6) vT = Math.min(vT, Math.max(0, (f - 7) * 0.9)); }
                    if (mode != FREE && !camMode(mode)) { double dx = e - d.x, dy = n - d.y, f = dx * s + dy * c, l = Math.abs(-dx * c + dy * s); if (f > 0 && f < 16 && l < 3) vT = Math.min(vT, Math.max(0, (f - 7) * 0.9)); }
                    for (Ped p : peds) { double dx = p.e - d.x, dy = p.n - d.y, f = dx * s + dy * c, l = Math.abs(-dx * c + dy * s); if (f > 0 && f < 12 && l < 2.5) vT = Math.min(vT, Math.max(0, (f - 5) * 0.8)); }
                    if (Math.hypot(d.x, d.y) > GameWorld.LOOP_R + 40 && b.path == 0) { t = new double[] { d.x * 0.9, d.y * 0.9 }; }
                    drive(b, t[0], t[1], vT, dt); break;
                }
                case R_DERBY: {
                    double bd = 1e9, tE = 0, tN = 0;
                    if (!gameOut && mode == CAR && !crashed) { bd = Math.hypot(e - d.x, n - d.y); tE = e; tN = n; }
                    for (Bot o : bots) if (o != b && !o.out && o.role == R_DERBY) { double dd = Math.hypot(o.d.x - d.x, o.d.y - d.y) * 1.3; if (dd < bd) { bd = dd; tE = o.d.x; tN = o.d.y; } }
                    drive(b, tE, tN, 20, dt); break;
                }
                case R_THIEF: {
                    double ax = d.x - e, ay = d.y - n, l = Math.max(1, Math.hypot(ax, ay));
                    double tE = d.x + ax / l * 40 + Math.sin(gTime * 0.3) * 25, tN = d.y + ay / l * 40 + Math.cos(gTime * 0.27) * 25;
                    if (gw.arena) { double r = Math.hypot(tE, tN), lim = GameWorld.coast(Math.atan2(tN, tE)) - 60; if (r > lim) { tE *= lim / r; tN *= lim / r; double a = Math.atan2(d.x, d.y) + 0.6; tE = Math.sin(a) * lim * 0.8; tN = Math.cos(a) * lim * 0.8; } }
                    drive(b, tE, tN, 27, dt); break;
                }
                case R_SOCCER: {
                    if (ball == null) break;
                    double gE = GameWorld.STAD_E - GameWorld.STAD_HL, gN = GameWorld.STAD_N;            // bot útočí na modrou (západ)
                    double bx = ball.e - gE, by = ball.n - gN, bl = Math.max(1, Math.hypot(bx, by));
                    double pE = ball.e + bx / bl * 4, pN = ball.n + by / bl * 4;                          // za míč, směrem od branky
                    double dB = Math.hypot(ball.e - d.x, ball.n - d.y), dP = Math.hypot(pE - d.x, pN - d.y);
                    if (dP < 3 || dB < 6 && ((ball.e - d.x) * (gE - ball.e) + (ball.n - d.y) * (gN - ball.n)) > 0) drive(b, ball.e, ball.n, 18, dt); else drive(b, pE, pN, 16, dt);
                    break;
                }
                case R_TAG: {
                    boolean it = tagIt == bid(b);
                    if (it) {                                                                            // honí nejbližšího
                        double bd = 1e9, tE = e, tN = n;
                        if (mode != FREE) bd = Math.hypot(e - d.x, n - d.y);
                        for (Bot o : bots) if (o != b && o.role == R_TAG) { double dd = Math.hypot(o.d.x - d.x, o.d.y - d.y); if (dd < bd) { bd = dd; tE = o.d.x; tN = o.d.y; } }
                        drive(b, tE, tN, 19, dt);
                    } else {                                                                             // utíká od toho, kdo je na babě
                        double iE = e, iN = n; for (Bot o : bots) if (bid(o) == tagIt) { iE = o.d.x; iN = o.d.y; }
                        double ax = d.x - iE, ay = d.y - iN, l = Math.max(1, Math.hypot(ax, ay));
                        double tE = d.x + ax / l * 30 + Math.sin(gTime * 0.5 + b.col) * 15, tN = d.y + ay / l * 30 + Math.cos(gTime * 0.4 + b.col) * 15;
                        double cxT = GameWorld.TOWN_E, cyT = GameWorld.TOWN_N, rr = Math.hypot(tE - cxT, tN - cyT);
                        if (Math.abs(tE - cxT) > GameWorld.TOWN_HL + 10 || Math.abs(tN - cyT) > GameWorld.TOWN_HW + 10) { tE = cxT + (tE - cxT) * 0.5; tN = cyT + (tN - cyT) * 0.5; }
                        drive(b, tE, tN, l < 25 ? 17 : 11, dt);
                    }
                    break;
                }
                default: break;
            }
            double far = Math.hypot(d.x - cx, d.y - cy);
            if (far > 900 && b.role == R_TRAFFIC) continue;                                              // daleko: zastavit simulaci
            int sub = Math.max(1, (int) Math.ceil(dt / 0.01)); double h = dt / sub, imp = 0;
            for (int k = 0; k < sub; k++) { d.step(h, botGround); imp = Math.max(imp, d.collideStatic(sol)); }
            b.wheel += d.vx * dt;
            double g = ground(d.x, d.y); b.u = g;
            double hs = Math.cos(d.psi), hc = Math.sin(d.psi);
            b.pitch = Math.atan2(ground(d.x + hs * 2, d.y + hc * 2) - ground(d.x - hs * 2, d.y - hc * 2), 4) / D2R;
            b.roll = Math.atan2(ground(d.x - hc, d.y + hs) - ground(d.x + hc, d.y - hs), 2) / D2R;
            if (gw.arena && g < -0.6) { b.out = b.role == R_DERBY || b.out; if (b.role != R_DERBY) { double a = Math.atan2(d.x, d.y); d.x = Math.sin(a) * GameWorld.LOOP_R; d.y = Math.cos(a) * GameWorld.LOOP_R; d.vx = d.vy = 0; } }
        }
        // srážky: boti mezi sebou a s hráčem
        for (int i = 0; i < bots.size(); i++) {
            Bot a = bots.get(i);
            for (int j = i + 1; j < bots.size(); j++) { Bot b = bots.get(j); double imp = VehicleDyn.collide(a.d, b.d); if (imp > 0) botHit(a, b, imp); }
            if (mode == CAR && pcar != null && !crashed && !air) {
                double imp = VehicleDyn.collide(pcar, a.d);
                if (imp > 0) { syncCar(); playerHit(a, imp); }
            } else if (mode != FREE && !camMode(mode) && !crashed && Math.hypot(a.d.x - e, a.d.y - n) < 2.4 && Math.abs(a.u - u) < 1.8) {
                if (mode == WALK) { double ang = Math.atan2(e - a.d.x, n - a.d.y); e = a.d.x + Math.sin(ang) * 2.5; n = a.d.y + Math.cos(ang) * 2.5; if (Math.abs(a.d.vx) > 4) say("Pozor na auta! 🚗"); }
                else if (mode == MOTO || mode == BIKE || mode == ROBOT || mode == RC) { if (Math.abs(a.d.vx) > 5) crash("Srážka s autem"); }
                else if (mode == DRONE || mode == HELI) { if (!demo && u - ground(e, n) < 2) crash("Srážka s autem"); }
            }
        }
    }
    long bid(Bot b) { return 1000 + bots.indexOf(b); }
    void botHit(Bot a, Bot b, double imp) {
        if (imp > 3 && Math.hypot(a.d.x - cx, a.d.y - cy) < 120) { if (audio != null && imp > 5) audio.bang++; burst(K_SPARK, (a.d.x + b.d.x) / 2, (a.d.y + b.d.y) / 2, a.u + 0.8, (int) Math.min(20, imp * 2), 5, 0.5, 0.2, 0xFFFFD54F); }
        if (a.role == R_TRAFFIC && imp > 3) a.stun = 3; if (b.role == R_TRAFFIC && imp > 3) b.stun = 3;
        if (scen == S_DERBY) { if (a.role == R_DERBY && a.d.damage >= 100 && !a.out) botOut(a); if (b.role == R_DERBY && b.d.damage >= 100 && !b.out) botOut(b); }
        if (scen == S_TAG && gRunning) tagTouch(bid(a), bid(b));
    }
    void playerHit(Bot b, double imp) {
        if (imp > 2.5) { if (audio != null) audio.bang++; burst(K_SPARK, (e + b.d.x) / 2, (n + b.d.y) / 2, u + 0.8, (int) Math.min(26, imp * 3), 6, 0.5, 0.2, 0xFFFFD54F); }
        if (b.role == R_TRAFFIC && imp > 3) { b.stun = 3; if (scen == S_FREE) points((int) Math.min(30, imp * 2), "bum"); }
        switch (scen) {
            case S_DERBY:
                if (imp > 3) points((int) (imp * 10), "náraz");
                if (b.d.damage >= 100 && !b.out) { botOut(b); points(250, "vyřazen"); }
                if (pcar.damage >= 100 && !gameOut) { gameOut = true; finish(false, "Tvoje auto je na šrot 💥"); }
                break;
            case S_COP: if (b.role == R_THIEF && imp > 4) { thiefDmg += imp * 6; say(String.format(Locale.US, "Zloděj poškozen %.0f %%", Math.min(100, thiefDmg))); } break;
            case S_TAG: if (gRunning) tagTouch(0, bid(b)); break;
            default: break;
        }
    }
    void botOut(Bot b) {
        b.out = true; burst(K_SMOKE, b.d.x, b.d.y, b.u + 1, 10, 2, 3, 3, 0); burst(K_SPARK, b.d.x, b.d.y, b.u + 1, 20, 8, 0.6, 0.25, 0xFFFF7043); if (audio != null) audio.bang++;
        int left = 0; for (Bot o : bots) if (o.role == R_DERBY && !o.out) left++;
        say(left == 0 ? "Všichni soupeři vyřazeni!" : "Soupeř vyřazen – zbývá " + left);
    }

    // ================================================================ chodci (ruch v městečku a na náměstí)
    @Override void spawnPeds() {
        for (int i = 0; i < 22; i++) {
            Ped p = new Ped(); p.path = i < 14 ? 1 : 2; p.pos = gr.nextDouble(); p.side = gr.nextBoolean() ? 1 : -1; p.spd = 1.1 + gr.nextDouble() * 0.6; p.ph = gr.nextDouble() * 6;
            pedPos(p, 0); peds.add(p);
        }
    }
    void pedPos(Ped p, double dt) {
        if (p.path == 2) {                                                          // náměstí: kruh r 28–36 m
            double r = 32 + p.side * 3; p.pos += dt * p.spd / (2 * Math.PI * r) * p.side;
            double a = p.pos * 2 * Math.PI; double ne = Math.sin(a) * r, nn = Math.cos(a) * r;
            if (dt > 0) p.hdg = Math.atan2(ne - p.e, nn - p.n) / D2R; p.e = ne; p.n = nn; return;
        }
        double hl = GameWorld.TOWN_HL - 6.5 * p.side, hw = GameWorld.TOWN_HW - 6.5 * p.side, per = 4 * (hl + hw);   // chodník kolem bloku ulic
        p.pos = (p.pos + dt * p.spd / per + 1) % 1; double s = p.pos * per, ne, nn;
        if (s < 2 * hl) { ne = -hl + s; nn = hw; } else if (s < 2 * hl + 2 * hw) { ne = hl; nn = hw - (s - 2 * hl); } else if (s < 4 * hl + 2 * hw) { ne = hl - (s - 2 * hl - 2 * hw); nn = -hw; } else { ne = -hl; nn = -hw + (s - 4 * hl - 2 * hw); }
        ne += GameWorld.TOWN_E; nn += GameWorld.TOWN_N;
        if (dt > 0) p.hdg = Math.atan2(ne - p.e, nn - p.n) / D2R; p.e = ne; p.n = nn;
    }
    double pedHop(Ped p) { return p.hop > 0 ? Math.sin(Math.PI * (1 - p.hop / 0.7)) * 0.9 : 0; }
    void stepPeds(double dt) {
        boolean me = mode != FREE && !camMode(mode) && !crashed && mode != WALK;
        double mvx = ve_(), mvy = vn_();
        for (Ped p : peds) {
            if (p.fallT > 0) { p.fallT -= dt; continue; }
            p.ph += dt * p.spd * 3;
            double ox = p.e, oy = p.n;
            pedPos(p, dt);
            if (p.hop > 0) { p.hop -= dt; double a = p.hopDir * D2R; double k = dt * 6; p.e = ox + Math.sin(a) * k; p.n = oy + Math.cos(a) * k; p.pos -= dt * p.spd / 500; }
            p.u = ground(p.e, p.n) + pedHop(p);
            if (me) {                                                                // auto se blíží: uskočí
                double dx = p.e - e, dy = p.n - n, dd = Math.hypot(dx, dy), cl = -(dx * mvx + dy * mvy) / Math.max(0.1, dd);
                if (dd < 9 && cl > 3 && p.hop <= 0) { p.hop = 0.7; double side = Math.signum(dx * mvy - dy * mvx); p.hopDir = Math.atan2(mvy * side, -mvx * side) / D2R; if (gr.nextInt(3) == 0) pop(gr.nextBoolean() ? "Pozor!" : "Hej!", p.e, p.n, p.u + 2.2, 0xFFFFFFFF); }
                if (dd < 1.6 && Math.abs(spd) > 3 && p.hop <= 0.2) { p.fallT = 3; pop("Au!", p.e, p.n, p.u + 2, 0xFFFF8A80); if (scen != S_FREE || true) points(-20, null); }
            }
        }
    }

    // ================================================================ částice
    void stepParts(double dt) {
        for (int i = parts.size() - 1; i >= 0; i--) {
            Part q = parts.get(i);
            q.t += dt; if (q.t > q.life) { parts.remove(i); continue; }
            switch (q.kind) {
                case K_FIRE: q.vu += 2.5 * dt; break;
                case K_SMOKE: q.vu = 1.6; q.size += dt * 1.2; break;
                case K_LEAF: q.vu = Math.max(q.vu - 2 * dt, -1.2); q.ve += Math.sin(q.t * 3 + q.rot) * dt * 2; break;
                case K_CONF: q.vu -= G * 0.35 * dt; q.ve *= 1 - dt; q.vn *= 1 - dt; break;
                case K_NITRO: break;
                default: q.vu -= G * dt;
            }
            q.e += q.ve * dt; q.n += q.vn * dt; q.u += q.vu * dt;
            if (q.kind == K_WATER || q.kind == K_FLAME || q.kind == K_DIRT || q.kind == K_CHUNK || q.kind == K_SPARK) {
                double g = ground(q.e, q.n);
                boolean hitB = (q.kind == K_WATER || q.kind == K_FLAME) && hitsBuilding(q.e, q.n, q.u - 0.2, q.u + 0.2, 0.2);
                if (q.u <= g || hitB) {
                    if (q.kind == K_WATER) { douse(q.e, q.n, q.u, 1.4, 0.06); if (gr.nextInt(3) == 0) part(K_SMOKE, q.e, q.n, Math.max(g, q.u), 0, 0, 0.5, 0.6, 0.5, 0xFFB3E5FC); parts.remove(q); continue; }
                    if (q.kind == K_FLAME) { ignite(q.e, q.n, 1.2, 0.25); parts.remove(q); continue; }
                    if (q.kind == K_CHUNK || q.kind == K_DIRT) { q.u = g; q.ve *= 0.5; q.vn *= 0.5; q.vu = -q.vu * 0.3; }
                    else { parts.remove(q); continue; }
                }
                if (q.kind == K_FLAME) { q.vu += 3 * dt; if (gr.nextInt(4) == 0) ignite(q.e, q.n, 0.9, 0.12); for (Bot b : bots) if (Math.hypot(b.d.x - q.e, b.d.y - q.n) < 2) { b.d.hurt(4.2); b.stun = Math.max(b.stun, 0.8); } }
                if (q.kind == K_WATER) { for (Ball m : marbles) if (Math.hypot(m.e - q.e, m.n - q.n) < 1) { m.ve += q.ve * 0.03; m.vn += q.vn * 0.03; } if (ball != null && Math.hypot(ball.e - q.e, ball.n - q.n) < ball.R + 0.3) { ball.ve += q.ve * 0.02; ball.vn += q.vn * 0.02; } }
            }
        }
    }

    // ================================================================ kuličky a míč
    void stepMarbles(double dt) {
        int sub = 3; double h = dt / sub;
        for (int s = 0; s < sub; s++) {
            for (int i = 0; i < marbles.size(); i++) {
                Ball m = marbles.get(i);
                if (m.fin) { m.finT += h; m.ve *= 0.97; m.vn *= 0.97; }
                double gx = (ground(m.e + 0.5, m.n) - ground(m.e - 0.5, m.n)), gy = (ground(m.e, m.n + 0.5) - ground(m.e, m.n - 0.5));
                double g = ground(m.e, m.n) + m.R;
                if (m.u <= g + 0.05) {                                                // valí se: složka tíže po svahu (valení 5/7)
                    m.ve -= G * gx / Math.sqrt(1 + gx * gx) * 5 / 7 * h; m.vn -= G * gy / Math.sqrt(1 + gy * gy) * 5 / 7 * h;
                    double sp = Math.hypot(m.ve, m.vn), fr = 0.35 * h; if (sp > fr) { m.ve -= m.ve / sp * fr; m.vn -= m.vn / sp * fr; } else { m.ve = m.vn = 0; }
                    double slopeVu = m.ve * gx + m.vn * gy;
                    if (m.vu < slopeVu - 1.5) { m.vu = -m.vu * 0.35; if (Math.abs(m.vu) < 0.5) m.vu = slopeVu; } else m.vu = slopeVu;
                    m.u = Math.max(m.u, g);
                } else m.vu -= G * h;
                double ne = m.e + m.ve * h, nn = m.n + m.vn * h;
                for (GObj o : near(ne, nn, 4)) if (!o.gone && !o.down && (solid(o) || o.kind == GameWorld.O_CRATE || o.kind == GameWorld.O_BARREL) && m.u < objBase(o) + o.h && inObj(o, ne, nn, m.R)) {
                    double dx = ne - o.e, dy = nn - o.n, l = Math.max(0.01, Math.hypot(dx, dy)), nx = dx / l, ny = dy / l, vn = m.ve * nx + m.vn * ny;
                    if (vn < 0) { m.ve -= 1.6 * vn * nx; m.vn -= 1.6 * vn * ny; } ne = m.e; nn = m.n; if (Math.abs(vn) > 3 && Math.hypot(m.e - cx, m.n - cy) < 60) ding(3);
                }
                m.e = ne; m.n = nn; m.u += m.vu * h;
                if (m.u < g) m.u = g;
                double sp = Math.hypot(m.ve, m.vn); if (sp > 38) { m.ve *= 38 / sp; m.vn *= 38 / sp; }
                m.spinA += sp * h / m.R; if (sp > 0.05) { m.spinAx = m.ve / sp; m.spinAy = m.vn / sp; }
                if (gw.arena && g < -1) { m.vu -= 3 * h; m.ve *= 0.95; m.vn *= 0.95; }
            }
            for (int i = 0; i < marbles.size(); i++) for (int j = i + 1; j < marbles.size(); j++) {      // kuličky do sebe
                Ball a = marbles.get(i), b = marbles.get(j);
                double dx = b.e - a.e, dy = b.n - a.n, dz = b.u - a.u, dd = Math.sqrt(dx * dx + dy * dy + dz * dz), md = a.R + b.R;
                if (dd >= md || dd < 1e-4) continue;
                double nx = dx / dd, ny = dy / dd, nz = dz / dd, ov = (md - dd) / 2;
                a.e -= nx * ov; a.n -= ny * ov; b.e += nx * ov; b.n += ny * ov;
                double rv = (b.ve - a.ve) * nx + (b.vn - a.vn) * ny + (b.vu - a.vu) * nz;
                if (rv < 0) { double j2 = -rv * 0.92; a.ve -= j2 * nx; a.vn -= j2 * ny; b.ve += j2 * nx; b.vn += j2 * ny; }
            }
            // auto / chodec do kuliček
            if (mode != FREE && !camMode(mode)) for (Ball m : marbles) {
                double dx = m.e - e, dy = m.n - n, dd = Math.hypot(dx, dy), rr = (mode == CAR ? 1.8 : 0.6) + m.R;
                if (dd < rr && dd > 0.01 && Math.abs(m.u - u) < 2.2) { double nx = dx / dd, ny = dy / dd, vrel = (m.ve - ve_()) * nx + (m.vn - vn_()) * ny; m.e = e + nx * rr; m.n = n + ny * rr; if (vrel < 0) { m.ve -= 1.8 * vrel * nx; m.vn -= 1.8 * vrel * ny; } }
            }
        }
    }
    void stepBall(double dt) {
        Ball b = ball; int sub = 4; double h = dt / sub;
        boolean mirror = partyGuest;                                                 // host: míč počítá hostitel, tady jen let mezi pakety
        for (int s = 0; s < sub; s++) {
            b.vu -= G * h;
            b.e += b.ve * h; b.n += b.vn * h; b.u += b.vu * h;
            double g = ground(b.e, b.n) + b.R;
            if (b.u < g) { b.u = g; if (b.vu < 0) b.vu = -b.vu * 0.62; if (Math.abs(b.vu) < 0.6) b.vu = 0; double fr = Math.exp(-h * 0.45); b.ve *= fr; b.vn *= fr; }
            else { double fr = Math.exp(-h * 0.05); b.ve *= fr; b.vn *= fr; }
            if (mirror) continue;
            double x = b.e - GameWorld.STAD_E, y = b.n - GameWorld.STAD_N, hl = GameWorld.STAD_HL - 0.5, hw = GameWorld.STAD_HW - 0.5;
            if (Math.abs(x) > hl - b.R) {
                if (Math.abs(y) < 7 - b.R && b.u - ground(b.e, b.n) < 6) { if (Math.abs(x) > hl + 1.5) goal(x > 0); }
                else { b.e = GameWorld.STAD_E + Math.signum(x) * (hl - b.R); b.ve = -b.ve * 0.75; }
            }
            if (Math.abs(x) > hl + 4) { b.e = GameWorld.STAD_E + Math.signum(x) * (hl + 4); b.ve = 0; }
            if (Math.abs(y) > hw - b.R) { b.n = GameWorld.STAD_N + Math.signum(y) * (hw - b.R); b.vn = -b.vn * 0.75; }
            // auta: hráč, boti, ostatní hráči
            if (mode == CAR && pcar != null) kick(b, pcar, h);
            for (Bot bt : bots) if (bt.role == R_SOCCER) kick(b, bt.d, h);
            for (VehicleDyn gh : ghosts) kick(b, gh, h);
        }
        b.spinA += Math.hypot(b.ve, b.vn) * dt / b.R; double sp = Math.hypot(b.ve, b.vn); if (sp > 0.05) { b.spinAx = b.ve / sp; b.spinAy = b.vn / sp; }
    }
    final List<VehicleDyn> ghosts = new ArrayList<VehicleDyn>();
    /** Míč × auto: nejbližší bod kvádru auta, odraz a nakopnutí nahoru. */
    void kick(Ball b, VehicleDyn d, double h) {
        double c = Math.cos(d.psi), s = Math.sin(d.psi), dx = b.e - d.x, dy = b.n - d.y;
        double lx = dx * c + dy * s, ly = -dx * s + dy * c, lz = b.u - (ground(d.x, d.y) + 0.75);
        double qx = VehicleDyn.clamp(lx, -d.halfL, d.halfL), qy = VehicleDyn.clamp(ly, -d.halfW, d.halfW), qz = VehicleDyn.clamp(lz, -0.75, 0.75);
        double ex = lx - qx, ey = ly - qy, ez = lz - qz, dd = Math.sqrt(ex * ex + ey * ey + ez * ez);
        if (dd >= b.R || dd < 1e-5) return;
        double nx = (ex * c - ey * s) / dd, ny = (ex * s + ey * c) / dd, nz = ez / dd;
        double push = b.R - dd; b.e += nx * push; b.n += ny * push; b.u += nz * push;
        double[] pv = d.pointVel(d.x + qx * c - qy * s, d.y + qx * s + qy * c);
        double rv = (b.ve - pv[0]) * nx + (b.vn - pv[1]) * ny + b.vu * nz;
        if (rv < 0) {
            double j = -(1 + 0.7) * rv;
            b.ve += j * nx; b.vn += j * ny; b.vu += j * nz + Math.min(6, -rv * 0.25);
            d.setWorldVel(d.ve() - j * nx * 0.06, d.vn() - j * ny * 0.06);
            if (-rv > 4 && Math.hypot(b.e - cx, b.n - cy) < 80) { ding(1); burst(K_SPARK, b.e, b.n, b.u, 6, 3, 0.3, 0.15, 0xFFFFFFFF); }
        }
    }
    void goal(boolean east) {
        if (east) goalsA++; else goalsB++;
        say(east ? "⚽ GÓÓÓL! " + goalsA + " : " + goalsB : "Gól soupeře… " + goalsA + " : " + goalsB);
        confetti(ball.e, ball.n, ball.u + 2); if (audio != null) audio.bang++; ding(3);
        if (east) points(300, "gól");
        resetBall();
    }
    void resetBall() { ball.e = GameWorld.STAD_E; ball.n = GameWorld.STAD_N; ball.u = ground(ball.e, ball.n) + 6; ball.ve = ball.vn = ball.vu = 0; }

    // ================================================================ scénáře – příprava
    double thiefDmg, thiefStop;
    @Override void spawnThief() {
        double s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
        Bot b = newBot(R_THIEF, 0xFFD50000, e + s * 45, n + c * 45, yaw); b.name = "zloděj"; b.d.power = 150000; thiefDmg = 0; thiefStop = 0;
        say("🚓 Zloděj ujíždí!");
    }
    @Override void spawnDerby(int i) {
        int[] cols = { 0xFFFFD600, 0xFF00E676, 0xFFAA00FF, 0xFFFF6D00, 0xFF00B0FF };
        double a = i * 2 * Math.PI / 5 + 0.6, r = 26;
        Bot b = newBot(R_DERBY, cols[i % 5], GameWorld.STAD_E + Math.cos(a) * r * 1.4, GameWorld.STAD_N + Math.sin(a) * r * 0.8, (90 - a / D2R + 180 + 360) % 360);
        b.name = "soupeř " + (i + 1); b.d.restitution = 0.35;
    }
    @Override void setupRace() {
        picks.clear(); ringNext = 0; lap = 1;
        boolean fly = mode == DRONE || mode == HELI || mode == PLANE || mode == JET;
        int N = 16;
        for (int i = 0; i < N; i++) {
            Pick p = new Pick(); p.kind = P_RING; p.idx = i;
            if (gw.arena) {
                double a = Math.PI / 2 + (i + 1) * 2 * Math.PI / N, r = fly ? 330 + 120 * Math.sin(i * 1.7) : GameWorld.LOOP_R;
                p.e = Math.sin(a) * r; p.n = Math.cos(a) * r; p.hdg = (a / D2R + 90) % 360;
            } else { double a = (i + 1) * 2 * Math.PI / N, r = fly ? 180 : 110; p.e = Math.sin(a) * r; p.n = Math.cos(a) * r; p.hdg = (a / D2R + 90) % 360; }
            p.u = ground(p.e, p.n) + (fly ? 18 + 14 * (1 + Math.sin(i * 2.3)) : -0.5); p.air = fly;
            picks.add(p);
        }
        if (gw.arena && !fly) { e = GameWorld.LOOP_R - 2; n = -10; yaw = 0; place(false); }
        raceLen = 0; for (int i = 0; i < N; i++) { Pick a = picks.get(i), b = picks.get((i + 1) % N); raceLen += Math.hypot(b.e - a.e, b.n - a.n); }
        raceLen *= 2;
    }
    double raceLen;
    double pkTime;
    @Override void newPackage() {
        picks.clear(); carrying = false;
        double[] pa = randomSpot(), pb = randomSpot();
        for (int t = 0; t < 10 && Math.hypot(pa[0] - pb[0], pa[1] - pb[1]) < 180; t++) pb = randomSpot();
        Pick a = new Pick(); a.kind = P_PACK; a.e = pa[0]; a.n = pa[1]; a.u = ground(pa[0], pa[1]); picks.add(a);
        Pick b = new Pick(); b.kind = P_DROP; b.e = pb[0]; b.n = pb[1]; b.u = ground(pb[0], pb[1]); picks.add(b);
        pkTime = 75;
    }
    double[] randomSpot() {
        if (!gw.arena) { double a = gr.nextDouble() * 6.283, r = 60 + gr.nextDouble() * 200; return new double[] { Math.sin(a) * r, Math.cos(a) * r }; }
        for (int t = 0; t < 40; t++) {
            double[] rd = GameWorld.ROADS.get(gr.nextInt(GameWorld.ROADS.size())); int k = gr.nextInt(rd.length / 2 - 1) * 2; double f = gr.nextDouble();
            double pe = rd[k] + (rd[k + 2] - rd[k]) * f, pn = rd[k + 1] + (rd[k + 3] - rd[k + 1]) * f;
            if (Math.hypot(pe - e, pn - n) > 60) return new double[] { pe + 6, pn + 6 };
        }
        return new double[] { 100, 100 };
    }
    @Override void setupSoccer() {
        ball = new Ball(); ball.R = 1.6; resetBall();
        if (!mpOn() || mpPeers() == 0) { Bot b = newBot(R_SOCCER, 0xFFFF1744, GameWorld.STAD_E + 40, GameWorld.STAD_N, 270); b.name = "soupeř"; }
        goalsA = goalsB = 0;
    }
    @Override void setupTag() {
        int[] cols = { 0xFF00E5FF, 0xFFFFEA00, 0xFF76FF03 };
        if (!mpOn() || mpPeers() == 0) for (int i = 0; i < 3; i++) { Bot b = newBot(R_TAG, cols[i], GameWorld.TOWN_E - 60 + i * 60, GameWorld.TOWN_N, 90); b.name = "hráč " + (i + 1); }
        tagIt = gr.nextBoolean() ? 0 : 1000 + bots.size() - 1; tagImmune = 2; notItT = 0;
        if (!gw.arena) for (Bot b : bots) if (b.role == R_TAG) { b.d.x = e + gr.nextGaussian() * 40; b.d.y = n + gr.nextGaussian() * 40; }
        say(tagIt == 0 ? "🏃 Jsi na babě! Naraž do někoho" : "🏃 Uteč – na babě je " + botByBid(tagIt).name);
    }
    Bot botByBid(long id) { int i = (int) (id - 1000); return i >= 0 && i < bots.size() ? bots.get(i) : null; }
    @Override void setupRescue() {
        picks.clear(); aboard = 0; rescued = 0;
        double[][] spots = gw.arena ? new double[][] { { GameWorld.HILL_E, GameWorld.HILL_N }, { -560, -80 }, { 420, 380 }, { GameWorld.TOWN_E + 60, GameWorld.TOWN_N - 40 }, { -300, -420 }, { 520, -260 } }
                : new double[][] { { 120, 80 }, { -150, 60 }, { 60, -180 }, { -90, -120 }, { 200, -40 } };
        for (double[] sp : spots) { Pick p = new Pick(); p.kind = P_PERSON; p.e = sp[0]; p.n = sp[1]; p.u = roofAt(sp[0], sp[1]); picks.add(p); }
        Pick h = new Pick(); h.kind = P_FINISH; h.e = gw.arena ? 30 : 15; h.n = gw.arena ? 30 : 15; h.u = roofAt(h.e, h.n); picks.add(h);
    }
    /** Výška střechy nebo terénu (lidé čekají na střeše). */
    double roofAt(double pe, double pn) {
        double g = ground(pe, pn);
        for (GObj o : near(pe, pn, 15)) if (o.building() && !o.ruin && inObj(o, pe, pn, 0)) return objBase(o) + (o.kind == GameWorld.O_HOUSE ? o.h * 0.64 : o.h);
        return g;
    }
    @Override void setupMarbles() {
        marbles.clear(); marbleGo = false; myMarble = gr.nextInt(8);
        double[] st = GameWorld.marbleStart(), fin = GameWorld.marbleFinish();
        if (!gw.arena) { st = new double[] { e + 6, n + 6 }; fin = new double[] { e + 60, n + 60, 45 }; }
        for (int i = 0; i < 8; i++) {
            Ball m = new Ball(); m.R = 0.55; m.col = i; m.mine = i == myMarble;
            m.e = st[0] + (i % 4 - 1.5) * 1.3; m.n = st[1] + (i / 4) * 1.3; m.u = ground(m.e, m.n) + m.R; marbles.add(m);
        }
        finE = fin[0]; finN = fin[1]; finHdg = fin[2]; marblePlace = 0;
        say("🔮 Tvoje kulička: " + GameMeshes.MARBLE_NAME[myMarble] + " · Akce = pustit");
    }
    boolean marbleGo; int myMarble, marblePlace; double finE, finN, finHdg, marbleBlock;
    void releaseMarbles() {
        if (marbleGo) return;
        marbleGo = true; for (Ball m : marbles) { m.ve = gr.nextGaussian() * 0.6; m.vn = gr.nextGaussian() * 0.6; }
        say("Kuličky jedou! 🔮"); ding(2);
    }

    // ================================================================ scénáře – průběh
    void scenStep(double dt) {
        switch (scen) {
            case S_ESCAPE: {
                ChaseAi a = ai;
                if (a != null && a.caughtT > 2.9) { if (a.escapedNow) finish(true, "Unikl jsi policii! 🏃"); else finish(gTime >= 60, "Zadržen po " + clock(gTime)); }
                break;
            }
            case S_COP: {
                Bot t = null; for (Bot b : bots) if (b.role == R_THIEF) t = b; if (t == null) break;
                double dd = Math.hypot(t.d.x - e, t.d.y - n);
                if (dd < 9 && Math.abs(t.d.vx) < 3) thiefStop += dt; else thiefStop = Math.max(0, thiefStop - dt * 0.5);
                if (thiefStop > 2 || thiefDmg >= 100) { t.out = true; finish(true, "Zloděj dopaden za " + clock(gTime) + " 🚓"); }
                break;
            }
            case S_DERBY: {
                if (gameOut) break;
                int left = 0; for (Bot b : bots) if (b.role == R_DERBY && !b.out) left++;
                int peersLeft = 0; if (partyHost || partyGuest) for (SimMulti.Player q : multi.players(System.currentTimeMillis())) if ((q.flags & SimMulti.F_PARTY) != 0 && (q.flags & SimMulti.F_OUT) == 0) peersLeft++;
                boolean anyOpp = left > 0 || peersLeft > 0, hadOpp = !bots.isEmpty() || partyHost || partyGuest;
                if (hadOpp && !anyOpp && gTime > 3) finish(true, "Vyhrál jsi demolici! 🏆");
                if (mode == CAR && pcar != null && pcar.damage >= 100) { gameOut = true; finish(false, "Tvoje auto je na šrot 💥"); }
                if (gw.arena && !GameWorld.inStadium(e, n, 6) && gTime > 5 && gRunning) { say("Vrať se do arény!"); }
                break;
            }
            case S_DEFENSE: if (baseHp <= 0) finish(false, "Kupole zničena 💥"); break;
            case S_RACE: {
                Pick p = null; for (Pick q : picks) if (q.kind == P_RING && q.idx == ringNext) p = q; if (p == null) break;
                double dz = (u + 1) - (p.u + 5), dh = Math.hypot(p.e - e, p.n - n);
                if (dh < 5.5 && Math.abs(dz) < (p.air ? 5.5 : 7)) {
                    ding(2); burst(K_CONF, p.e, p.n, p.u + 5, 20, 4, 1.2, 0.2, 0xFFFFEB3B);
                    ringNext++;
                    int N = 0; for (Pick q : picks) if (q.kind == P_RING) N++;
                    if (ringNext >= N) { if (lap >= 2) { finish(true, "Cíl! Čas " + clock(gTime)); } else { lap++; ringNext = 0; say("🏁 Kolo " + lap + " / 2"); } }
                }
                break;
            }
            case S_COURIER: {
                pkTime -= dt;
                Pick a = picks.size() > 0 ? picks.get(0) : null, b = picks.size() > 1 ? picks.get(1) : null; if (a == null || b == null) break;
                double low = mode == DRONE || mode == HELI ? 7 : 3;
                if (!carrying && Math.hypot(a.e - e, a.n - n) < 5 && u - a.u < low) { carrying = true; a.got = true; ding(2); say("📦 Balík naložen – vez ho na oranžový cíl"); pkTime = Math.max(pkTime, 20) + 40; }
                else if (carrying && Math.hypot(b.e - e, b.n - n) < 5 && u - b.u < low) {
                    delivered++; int pts = 100 + (int) Math.max(0, pkTime) * 5; points(pts, "doručeno"); confetti(b.e, b.n, b.u + 2); ding(3);
                    if (delivered >= 5) finish(true, "Všech 5 balíků doručeno za " + clock(gTime)); else { newPackage(); say("📦 Další balík (" + (delivered + 1) + "/5)"); }
                }
                if (pkTime <= 0 && gRunning) finish(delivered >= 2, "Došel čas na doručení (" + delivered + "/5)");
                break;
            }
            case S_SOCCER: break;
            case S_TAG: {
                if (tagImmune > 0) tagImmune -= dt;
                if (tagIt != 0) notItT += dt;
                if (tagIt != 0 && tagIt >= 1000 && mode == CAR) { Bot it = botByBid(tagIt); if (it != null && Math.hypot(it.d.x - e, it.d.y - n) < 5.2) tagTouch(tagIt, 0); }
                if (tagIt == 0) for (Bot b : bots) if (b.role == R_TAG && Math.hypot(b.d.x - e, b.d.y - n) < 5.2) tagTouch(0, bid(b));
                for (Bot a : bots) for (Bot b : bots) if (a != b && a.role == R_TAG && b.role == R_TAG && tagIt == bid(a) && Math.hypot(a.d.x - b.d.x, a.d.y - b.d.y) < 5.2) tagTouch(bid(a), bid(b));
                break;
            }
            case S_FIRE: {
                fireNext -= dt;
                if (fireNext <= 0) {
                    fireNext = 14 + gr.nextDouble() * 8 - Math.min(8, gTime / 25);
                    List<GObj> hs = new ArrayList<GObj>(); for (GObj o : objs) if ((o.kind == GameWorld.O_HOUSE || o.kind == GameWorld.O_BIGHOUSE) && !o.burnt && !o.ruin && o.fire <= 0 && (!gw.arena || GameWorld.inTown(o.e, o.n, 30))) hs.add(o);
                    if (!gw.arena && hs.isEmpty()) for (GObj o : objs) if (o.tree() && !o.down && o.fire <= 0) hs.add(o);
                    if (!hs.isEmpty()) { GObj o = hs.get(gr.nextInt(hs.size())); o.fire = 0.15; o.burnT = 0; say("🔥 Hoří! Rychle k ohni"); if (audio != null) audio.siren = true; }
                }
                if (fireLost >= 4) finish(false, "Shořely 4 domy 🔥");
                break;
            }
            case S_RESCUE: {
                Pick h = null; for (Pick q : picks) if (q.kind == P_FINISH) h = q;
                for (Pick p : picks) {
                    if (p.kind != P_PERSON || p.got) continue;
                    double dh = Math.hypot(p.e - e, p.n - n), hgt = u - p.u;
                    if (dh < 7 && hgt > -1 && hgt < 6 && Math.hypot(ve_(), vn_()) < 4 && aboard < 2) { p.t += dt * 2; if (p.t > 3) { p.got = true; aboard++; ding(2); say("🚁 Na palubě " + aboard + " · leť k nemocnici"); } }
                }
                if (h != null && aboard > 0 && Math.hypot(h.e - e, h.n - n) < 7 && Math.abs(u - h.u) < 2.5 && Math.hypot(ve_(), vn_()) < 3) {
                    rescued += aboard; points(200 * aboard, "zachráněno"); confetti(h.e, h.n, h.u + 2); aboard = 0; ding(3);
                    int left = 0; for (Pick p : picks) if (p.kind == P_PERSON && !p.got) left++;
                    if (left == 0 || rescued >= 5) finish(true, "Zachráněno " + rescued + " lidí za " + clock(gTime));
                    else say("Zachráněno " + rescued + " · zbývá " + left);
                }
                break;
            }
            case S_MARBLE: {
                if (!marbleGo) { for (Ball m : marbles) { m.ve = m.vn = 0; } break; }
                double fs = Math.sin(finHdg * D2R), fc = Math.cos(finHdg * D2R);
                for (Ball m : marbles) {
                    if (m.fin) continue;
                    double along = (m.e - finE) * fs + (m.n - finN) * fc;
                    if (along > 0 && Math.abs(-(m.e - finE) * fc + (m.n - finN) * fs) < 40) {
                        m.fin = true; m.place = ++marblePlace;
                        pop(m.place + ". " + GameMeshes.MARBLE_NAME[m.col], m.e, m.n, m.u + 2, GameMeshes.MARBLE[m.col]);
                        if (m.mine) { confetti(m.e, m.n, m.u + 1); finish(m.place <= 3, "Tvoje kulička doběhla " + m.place + ". z 8"); }
                    }
                }
                if (gTime > 150 && gRunning) finish(false, "Kulička uvízla – zkus bagrem upravit dráhu");
                break;
            }
            default: break;
        }
        if (mode == CAR && pcar != null && pcar.damage >= 100 && scen != S_DERBY && !crashed) { crash("Auto na šrot"); }
    }
    void tagTouch(long a, long b) {
        if (tagImmune > 0) return;
        if (tagIt == a) { tagIt = b; } else if (tagIt == b) { tagIt = a; } else return;
        tagImmune = 2.5;
        Bot nb = botByBid(tagIt);
        say(tagIt == 0 ? "🏃 Jsi na babě!" : "Na babě je " + (nb != null ? nb.name : "hráč"));
        ding(tagIt == 0 ? 1 : 3);
        if (nb != null) nb.stun = 1.2;
    }
    void timeUp() {
        switch (scen) {
            case S_ESCAPE: finish(true, "Vydržel jsi 3:00! 🚨"); break;
            case S_COP: finish(false, "Zloděj ujel"); break;
            case S_DEFENSE: finish(baseHp > 0, baseHp > 0 ? "Kupole ubráněna (" + Math.round(baseHp) + " %) 🛡" : "Kupole zničena"); break;
            case S_STUNT: finish(gScore >= 1500, "Konec – " + gScore + " bodů"); break;
            case S_SOCCER: finish(goalsA > goalsB, goalsA > goalsB ? "Vyhrál jsi " + goalsA + " : " + goalsB + " ⚽" : goalsA == goalsB ? "Remíza " + goalsA + " : " + goalsB : "Prohra " + goalsA + " : " + goalsB); break;
            case S_TAG: finish(tagIt != 0, tagIt != 0 ? "Konec – nebyl jsi na babě " + Math.round(notItT / gLimit * 100) + " % času" : "Konec – zůstal jsi na babě"); break;
            case S_FIRE: finish(fireLost < 4, "Konec směny – zachráněno " + fireSaved + ", shořelo " + fireLost); break;
            case S_RESCUE: finish(rescued >= 3, "Došel čas – zachráněno " + rescued); break;
            default: finish(true, "Konec"); break;
        }
    }
    /** Konec scénáře: hvězdy, rekord, konfety. */
    void finish(boolean win, String why) {
        if (gOver) return;
        gOver = true; gRunning = false; gWin = win; gResult = why;
        int st = 0;
        if (win) switch (scen) {
            case S_ESCAPE: st = ai != null && ai.escapedNow ? 3 : 3; break;
            case S_COP: st = gTime < 60 ? 3 : gTime < 120 ? 2 : 1; break;
            case S_DERBY: st = pcar == null ? 1 : pcar.damage < 40 ? 3 : pcar.damage < 75 ? 2 : 1; break;
            case S_DEFENSE: st = baseHp > 70 ? 3 : baseHp > 35 ? 2 : 1; break;
            case S_RACE: st = gTime < raceLen / 30 ? 3 : gTime < raceLen / 21 ? 2 : 1; break;
            case S_COURIER: st = gTime < 240 ? 3 : gTime < 360 ? 2 : 1; break;
            case S_STUNT: st = gScore >= 8000 ? 3 : gScore >= 4000 ? 2 : 1; break;
            case S_SOCCER: st = goalsA - goalsB >= 3 ? 3 : goalsA - goalsB >= 2 ? 2 : 1; break;
            case S_TAG: st = notItT / gLimit > 0.7 ? 3 : notItT / gLimit > 0.45 ? 2 : 1; break;
            case S_FIRE: st = fireLost == 0 ? 3 : fireLost == 1 ? 2 : 1; break;
            case S_RESCUE: st = rescued >= 5 && gTime < 200 ? 3 : rescued >= 4 ? 2 : 1; break;
            case S_MARBLE: { int pl = 9; for (Ball m : marbles) if (m.mine && m.fin) pl = m.place; st = pl == 1 ? 3 : pl <= 2 ? 2 : 1; break; }
            default: st = 1;
        }
        else if (scen == S_ESCAPE && gTime >= 60) st = gTime >= 120 ? 2 : 1;
        gStars = st;
        if (st > 0) gScore += st * 250;
        String k = "s" + scen + (gw.arena ? "a" : "r");
        if (st > gp.getInt(k + "_stars", 0)) gp.edit().putInt(k + "_stars", st).apply();
        if (gScore > gp.getInt(k + "_best", 0)) gp.edit().putInt(k + "_best", gScore).apply();
        gp.edit().putInt("coins", gp.getInt("coins", 0) + coins).apply();
        if (win) confetti(e, n, u + 3);
        if (chase) setChase(false);
        if (raid) setRaid(false);
        if (audio != null) { audio.siren = false; audio.bang++; }
        ding(win ? 3 : 1);
    }
    static String clock(double t) { return String.format(Locale.US, "%d:%02d", (int) t / 60, (int) t % 60); }

    // ================================================================ multiplayer párty (demolice, fotbal, honěná, závody)
    @Override void partyStart() {
        SimMulti m = multi; if (m == null) return;
        SimMulti.Game g = m.game(SimMulti.G_PARTY, System.currentTimeMillis());
        if (g != null && g.host != m.id) {
            int gs = -1; for (SimMulti.Ent x : g.ents) if (x.type == SimMulti.E_INFO) gs = (int) x.a;
            if (gs == scen) { partyGuest = true; partyHostId = g.host; say("Připojeno ke hře hráče " + g.hostName); for (int i = bots.size() - 1; i >= 0; i--) if (bots.get(i).role != R_TRAFFIC) bots.remove(i); return; }
        }
        partyHost = true;
    }
    void partyNet() {
        SimMulti m = multi; if (m == null) return;
        long now = System.currentTimeMillis();
        List<SimMulti.Player> ps = m.players(now);
        ghosts.clear();
        for (SimMulti.Player q : ps) if (q.type == CAR && (q.flags & SimMulti.F_PARTY) != 0) { VehicleDyn g = new VehicleDyn(); double[] w = en(q.lat, q.lon); SimCoop.setGhost(g, w[0], w[1], q.yaw, q.ve, q.vn); ghosts.add(g); }
        if (!gRunning || !party(scen)) return;
        if (partyHost) {
            SimMulti.Game g = new SimMulti.Game(); g.lat0 = lat0; g.lon0 = lon0;
            SimMulti.Ent in = new SimMulti.Ent(); in.id = 1; in.type = SimMulti.E_INFO; in.a = scen; in.b = (float) Math.max(0, gLimit - gTime); in.c = goalsA; in.yaw = goalsB; g.ents.add(in);
            if (ball != null) { SimMulti.Ent b = new SimMulti.Ent(); b.id = 2; b.type = SimMulti.E_BALL; b.e = (float) ball.e; b.n = (float) ball.n; b.u = (float) ball.u; b.ve = (float) ball.ve; b.vn = (float) ball.vn; b.vu = (float) ball.vu; g.ents.add(b); }
            if (scen == S_TAG) {                                                            // honěná: kdo je na babě (já = id hostitele)
                for (SimMulti.Player q : ps) if ((q.flags & SimMulti.F_PARTY) != 0) {
                    SimMulti.Note x = new SimMulti.Note(); x.player = q.id; x.flags = tagIt == q.id ? 1 : 0; g.notes.add(x);
                    if (tagImmune <= 0) { double[] w = en(q.lat, q.lon); if (tagIt == 0 && Math.hypot(w[0] - e, w[1] - n) < 5.2) tagTouch(0, q.id); else if (tagIt == q.id && Math.hypot(w[0] - e, w[1] - n) < 5.2) tagTouch(q.id, 0);
                        for (SimMulti.Player o : ps) if (o != q && tagIt == q.id) { double[] w2 = en(o.lat, o.lon); if (Math.hypot(w2[0] - w[0], w2[1] - w[1]) < 5.2) { tagIt = o.id; tagImmune = 2.5; } } }
                }
            }
            m.setGame(SimMulti.G_PARTY, g);
        } else if (partyGuest) {
            SimMulti.Game g = null; for (SimMulti.Game x : m.games(now)) if (x.kind == SimMulti.G_PARTY && x.host == partyHostId) g = x;
            if (g == null) return;
            double[] w0 = en(g.lat0, g.lon0);
            for (SimMulti.Ent x : g.ents) {
                if (x.type == SimMulti.E_INFO) { gTime = gLimit - x.b; goalsB = (int) x.c; goalsA = (int) x.yaw; }   // u hosta naopak: já útočím na druhou stranu
                if (x.type == SimMulti.E_BALL && ball != null) { ball.e = w0[0] + x.e; ball.n = w0[1] + x.n; ball.u = x.u; ball.ve = x.ve; ball.vn = x.vn; ball.vu = x.vu; }
            }
            if (scen == S_TAG) { SimMulti.Note me = g.note(m.id); boolean it = me != null && (me.flags & 1) != 0; long was = tagIt; tagIt = it ? 0 : -1; if (was != tagIt) say(it ? "🏃 Jsi na babě!" : "Předal jsi babu 👍"); }
        }
    }

    // ================================================================ kreslení světa
    final float[] gpt = new float[3], gpt2 = new float[3];
    final ArrayList<GObj> drawList = new ArrayList<GObj>();
    void drawGame(Canvas c) {
        double[] l = sunVec();
        long now = SystemClock_now(); double tt = now / 1000.0;
        double vr = gw.arena ? 420 : 300;
        drawList.clear(); drawList.addAll(near(cx, cy, vr));
        final double[] dist = new double[1];
        Collections.sort(drawList, new Comparator<GObj>() { public int compare(GObj a, GObj b) { return Double.compare(Math.hypot(b.e - cx, b.n - cy), Math.hypot(a.e - cx, a.n - cy)); } });
        double fs = Math.sin(cyaw * D2R), fc = Math.cos(cyaw * D2R);
        for (GObj o : drawList) {
            double dx = o.e - cx, dy = o.n - cy, dd = Math.hypot(dx, dy);
            if (dd > 30 && (dx * fs + dy * fc) < -25) continue;                           // za kamerou
            double b = objBase(o);
            Model3D.Mesh m = objMesh(o, dd);
            if (m == null) continue;
            double pitch = 0, roll = 0, hd = o.hdg;
            if ((o.tree() || o.kind == GameWorld.O_LAMP) && o.down) { hd = o.fallDir; pitch = -o.fall; }
            if (o.kind == GameWorld.O_CONE && o.down) { hd = o.fallDir + o.spin; pitch = -90; b += 0.2; }
            Model3D.draw(c, p, pth, projector, cx, cy, cz, m, o.e, o.n, b, hd, pitch, roll, o.sc, l[0], l[1], l[2]);
        }
        // mince, bonusy, kruhy, cíle
        for (Pick q : picks) {
            if (q.got && q.kind != P_RING) continue;
            double dd = Math.hypot(q.e - cx, q.n - cy); if (dd > 600) continue;
            switch (q.kind) {
                case P_COIN: if (dd < 250) Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.coin(), q.e, q.n, q.u + 0.25 * Math.sin(tt * 3 + q.e), (tt * 160 + q.e * 7) % 360, 0, 0, 1, l[0], l[1], l[2]); break;
                case P_NITRO: if (dd < 300) Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.bonus(0xFF40C4FF), q.e, q.n, q.u + 0.3 * Math.sin(tt * 2), (tt * 90) % 360, 0, 0, 1, l[0], l[1], l[2]); break;
                case P_RING: {
                    boolean on = scen == S_RACE && q.idx == ringNext || q.idx >= 1000;
                    if (scen == S_RACE && q.idx < ringNext && q.idx != ringNext) { if (dd > 200) break; }
                    Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.ring(on), q.e, q.n, q.u, q.hdg, 0, 0, 1, l[0], l[1], l[2]);
                    if (on && scen == S_RACE) arrowTo(c, q.e, q.n, q.u + 5, String.format(Locale.US, "%d/%d  %.0f m", q.idx + 1, 16, dd), 0xFFFFEA00);
                    break;
                }
                case P_PACK: if (!carrying) { Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.beacon(0xFF00E676), q.e, q.n, q.u, tt * 40 % 360, 0, 0, 1, l[0], l[1], l[2]); Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.crate(), q.e, q.n, q.u, 0, 0, 0, 0.8, l[0], l[1], l[2]); arrowTo(c, q.e, q.n, q.u + 4, String.format(Locale.US, "📦 %.0f m", Math.hypot(q.e - e, q.n - n)), 0xFF00E676); } break;
                case P_DROP: if (carrying) { Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.beacon(0xFFFF9100), q.e, q.n, q.u, tt * 40 % 360, 0, 0, 1, l[0], l[1], l[2]); arrowTo(c, q.e, q.n, q.u + 4, String.format(Locale.US, "🎯 %.0f m", Math.hypot(q.e - e, q.n - n)), 0xFFFF9100); } break;
                case P_PERSON: {
                    Model3D.anim(0, 0, 0, 0, 0); Model3D.animOff();
                    Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.walker(tt * 4, 0.6 + 0.4 * Math.sin(tt * 6)), q.e, q.n, q.u, (tt * 30) % 360, 0, 0, 1, l[0], l[1], l[2]);
                    if (dd < 600) arrowTo(c, q.e, q.n, q.u + 2.5, String.format(Locale.US, "🙋 %.0f m%s", Math.hypot(q.e - e, q.n - n), q.t > 0 ? String.format(Locale.US, " · %.0f %%", Math.min(100, q.t / 3 * 100)) : ""), 0xFFFF80AB);
                    break;
                }
                case P_FINISH: Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.pad(0xFFE53935), q.e, q.n, q.u + 0.05, 0, 0, 0, 1, l[0], l[1], l[2]); if (aboard > 0) arrowTo(c, q.e, q.n, q.u + 3, String.format(Locale.US, "🏥 %.0f m", Math.hypot(q.e - e, q.n - n)), 0xFFFF5252); break;
                default: break;
            }
        }
        // auta (provoz, soupeři)
        for (Bot b : bots) {
            double dd = Math.hypot(b.d.x - cx, b.d.y - cy); if (dd > 500) continue;
            double hd = 90 - b.d.psi / D2R;
            Model3D.Mesh m = b.mesh;
            if (b.role == R_THIEF) m = GameMeshes.carColor(0xFFD50000);
            if (b.role == R_TAG && tagIt == bid(b) && (now % 600) < 300) m = GameMeshes.carColor(0xFFFF1744);
            Model3D.anim(b.wheel, -b.d.steer, 0, 0, 0);
            try { Model3D.draw(c, p, pth, projector, cx, cy, cz, m, b.d.x, b.d.y, b.u, hd, b.pitch, b.roll, 1, l[0], l[1], l[2]); } finally { Model3D.animOff(); }
            if (b.role != R_TRAFFIC && dd > 12 && dd < 400 && proj(b.d.x, b.d.y, b.u + 2.4, gpt)) {
                String s = b.role == R_THIEF ? String.format(Locale.US, "ZLODĚJ %.0f m", dd) : b.role == R_TAG && tagIt == bid(b) ? "NA BABĚ" : b.out ? "✖" : b.role == R_DERBY ? String.format(Locale.US, "%.0f %%", 100 - b.d.damage) : b.name;
                tag(c, gpt[0], gpt[1], s, b.role == R_THIEF || tagIt == bid(b) ? 0xFFFF5252 : 0xFFFFFFFF);
            }
        }
        // chodci
        for (Ped pd : peds) {
            double dd = Math.hypot(pd.e - cx, pd.n - cy); if (dd > 160) continue;
            Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.walker(pd.ph, pd.fallT > 0 ? 0 : 1), pd.e, pd.n, pd.u, pd.hdg, pd.fallT > 0 ? -85 : 0, 0, 1, l[0], l[1], l[2]);
        }
        // kuličky a míč
        for (Ball m : marbles) {
            if (Math.hypot(m.e - cx, m.n - cy) > 200) continue;
            double rot = m.spinA / D2R % 360;
            Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.marble(m.col, m.R), m.e, m.n, m.u, Math.atan2(m.spinAx, m.spinAy) / D2R, -rot, 0, 1, l[0], l[1], l[2]);
            if (m.mine && proj(m.e, m.n, m.u + 1.6, gpt)) tag(c, gpt[0], gpt[1], m.fin ? m.place + ". TVOJE" : "TVOJE", GameMeshes.MARBLE[m.col]);
        }
        if (scen == S_MARBLE && gRunning) {
            Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.ring(true), finE, finN, ground(finE, finN), finHdg, 0, 0, 3, l[0], l[1], l[2]);
        }
        if (ball != null) {
            Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.ball(ball.R), ball.e, ball.n, ball.u, Math.atan2(ball.spinAx, ball.spinAy) / D2R, -(ball.spinA / D2R % 360), 0, 1, l[0], l[1], l[2]);
            if (proj(ball.e, ball.n, ball.u + ball.R + 1, gpt) && Math.hypot(ball.e - cx, ball.n - cy) > 30) tag(c, gpt[0], gpt[1], "⚽", 0xFFFFFFFF);
        }
        // bagr: rameno
        if (gVeh == V_BAGR && mode == CAR && !hideVeh) {
            if (digT > 0) { digT -= 0.016; } double target = digT > 0 ? 0 : 1;
            digLift += (target - digLift) * 0.2;
            Model3D.draw(c, p, pth, projector, cx, cy, cz, GameMeshes.bagrArm((int) Math.round(digLift * 8), digFull), e, n, u, yaw, pitch, roll, 1, l[0], l[1], l[2]);
        }
        // rakety
        for (Rocket r : rockets) if (proj(r.e, r.n, r.u, gpt)) { p.setStyle(Paint.Style.FILL); p.setColor(0xFFFFF59D); c.drawCircle(gpt[0], gpt[1], Math.max(2.5f, 30 * d / Math.max(1, gpt[2])), p); }
        drawParts(c);
        drawPops(c);
        drawHud(c);
    }
    Model3D.Mesh objMesh(GObj o, double dd) {
        boolean lod = dd > 110;
        switch (o.kind) {
            case GameWorld.O_TREE: return GameMeshes.tree(o.var % 3, o.burnt || o.fire > 0.85, lod);
            case GameWorld.O_PINE: return GameMeshes.pine(o.burnt || o.fire > 0.85, lod);
            case GameWorld.O_HOUSE: return GameMeshes.house(o.col == 0 ? 0xFFE53935 : o.col, o.var, o.ruin, o.burnt);
            case GameWorld.O_BIGHOUSE: return GameMeshes.bigHouse(o.col == 0 ? 0xFF1E88E5 : o.col, o.ruin, o.burnt);
            case GameWorld.O_HOSPITAL: return o.ruin ? GameMeshes.house(0xFFFFFFFF, 0, true, false) : GameMeshes.hospital();
            case GameWorld.O_TOWER: return o.ruin ? GameMeshes.house(0xFFE53935, 1, true, false) : GameMeshes.station();
            case GameWorld.O_CRATE: return dd < 220 ? GameMeshes.crate() : null;
            case GameWorld.O_BARREL: return dd < 220 ? GameMeshes.barrel() : null;
            case GameWorld.O_CONE: return dd < 180 ? GameMeshes.cone() : null;
            case GameWorld.O_FENCE: return dd < 220 ? GameMeshes.fence(o.ruin) : null;
            case GameWorld.O_WALL: return dd < 300 ? wallMesh() : null;
            case GameWorld.O_LAMP: return dd < 220 ? GameMeshes.lamp() : null;
            case GameWorld.O_BENCH: return dd < 140 ? GameMeshes.bench() : null;
            case GameWorld.O_GOAL: return GameMeshes.goal(o.col);
            case O_DOME: return GameMeshes.baseDome(baseHp < 50 && (SystemClock_now() % 800) < 400);
            default: return null;
        }
    }
    Model3D.Mesh wallMesh() {
        Model3D.Mesh m = GameMeshes.get("wall"); if (m != null) return m;
        Model3D.Builder b = new Model3D.Builder();
        b.box(0, 0, 0.55, 3, 0.6, 1.1, 0xFFE53935);
        for (int i = 0; i < 3; i++) b.box(-1 + i, 0, 0.55, 0.5, 0.62, 1.12, 0xFFFFFFFF);
        return GameMeshes.put("wall", b.mesh());
    }
    void tag(Canvas c, float x, float y, String s, int col) {
        txt.setTextSize(12 * d); float w = txt.measureText(s);
        p.setStyle(Paint.Style.FILL); p.setColor(0x99000000); c.drawRoundRect(new RectF(x - w / 2 - 5 * d, y - 13 * d, x + w / 2 + 5 * d, y + 4 * d), 6 * d, 6 * d, p);
        txt.setColor(col); c.drawText(s, x - w / 2, y, txt); txt.setColor(Color.WHITE);
    }
    /** Ukazatel k cíli: popisek nad místem, mimo obraz šipka u okraje. */
    void arrowTo(Canvas c, double te, double tn, double tu, String s, int col) {
        boolean on = proj(te, tn, tu, gpt) && gpt[0] > 0 && gpt[0] < W && gpt[1] > 0 && gpt[1] < H;
        if (on) { tag(c, gpt[0], gpt[1], s, col); return; }
        double rel = (Math.atan2(te - cx, tn - cy) / D2R - cyaw) * D2R;
        float x = (float) (W / 2 + Math.sin(rel) * W * 0.4), y = (float) (H / 2 - Math.cos(rel) * H * 0.36);
        Path a = new GPath(); float r = 14 * d;
        a.moveTo(x + (float) Math.sin(rel) * r, y - (float) Math.cos(rel) * r);
        a.lineTo(x + (float) Math.cos(rel) * r * 0.6f, y + (float) Math.sin(rel) * r * 0.6f);
        a.lineTo(x - (float) Math.cos(rel) * r * 0.6f, y - (float) Math.sin(rel) * r * 0.6f); a.close();
        p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawPath(a, p);
        tag(c, x, y + 26 * d, s, col);
    }
    void drawParts(Canvas c) {
        p.setStyle(Paint.Style.FILL);
        for (int i = 0; i < parts.size(); i++) {
            Part q = parts.get(i);
            if (!proj(q.e, q.n, q.u, gpt) || gpt[2] < 0.3) continue;
            float f = (float) (F / Math.max(0.5, gpt[2])), r = (float) Math.max(1.2, q.size * f * 0.5);
            if (r > 220 * d) continue;
            double age = q.t / q.life; int col;
            switch (q.kind) {
                case K_FIRE: case K_FLAME: {
                    col = age < 0.3 ? 0xFFFFF59D : age < 0.6 ? 0xFFFFB300 : 0xFFFF5722;
                    int a = (int) (230 * (1 - age)); p.setColor((a << 24) | (col & 0xFFFFFF));
                    Path fl = new GPath(); float x = gpt[0], y = gpt[1];
                    fl.moveTo(x, y - r * 1.8f); fl.quadTo(x + r, y - r * 0.2f, x, y + r * 0.6f); fl.quadTo(x - r, y - r * 0.2f, x, y - r * 1.8f); c.drawPath(fl, p);
                    continue;
                }
                case K_SMOKE: { int a = (int) (120 * (1 - age)); p.setColor((a << 24) | (q.col != 0 ? q.col & 0xFFFFFF : 0x6D6D6D)); c.drawCircle(gpt[0], gpt[1], r, p); continue; }
                case K_WATER: col = 0xCC4FC3F7; break;
                case K_NITRO: col = (((int) (200 * (1 - age))) << 24) | 0x40C4FF; break;
                case K_SPARK: col = 0xFFFFE082; break;
                default: col = q.col;
            }
            p.setColor(col);
            if (q.kind == K_CONF || q.kind == K_CHUNK || q.kind == K_LEAF) { c.save(); c.translate(gpt[0], gpt[1]); c.rotate((float) ((q.rot + q.t * 6) / D2R)); c.translate(-gpt[0], -gpt[1]); c.drawRect(gpt[0] - r, gpt[1] - r * 0.6f, gpt[0] + r, gpt[1] + r * 0.6f, p); c.restore(); }
            else c.drawCircle(gpt[0], gpt[1], r, p);
        }
    }
    void drawPops(Canvas c) {
        for (Pop q : pops) {
            if (!proj(q.e, q.n, q.u, gpt)) continue;
            int a = (int) (255 * Math.max(0, 1 - q.t / 1.8));
            txt.setTextSize(16 * d); txt.setFakeBoldText(true);
            float w = txt.measureText(q.s);
            txt.setColor((a << 24) | 0x000000); c.drawText(q.s, gpt[0] - w / 2 + 2 * d, gpt[1] + 2 * d, txt);
            txt.setColor((a << 24) | (q.col & 0xFFFFFF)); c.drawText(q.s, gpt[0] - w / 2, gpt[1], txt);
            txt.setFakeBoldText(false);
        }
        txt.setColor(Color.WHITE);
    }

    // ================================================================ HUD
    void drawHud(Canvas c) {
        if (demo) return;
        float w = W, top = 8 * d;
        // horní panel: scénář · čas · skóre · mince
        String t1 = S_ICON[scen] + " " + S_NAME[scen];
        String t2 = gLimit > 0 ? "⏱ " + clock(Math.max(0, gLimit - gTime)) : "⏱ " + clock(gTime);
        if (scen == S_RACE) t2 = "⏱ " + clock(gTime) + "  🏁 kolo " + lap + "/2";
        String t3 = "⭐ " + gScore + "   🪙 " + coins;
        switch (scen) {
            case S_DERBY: if (pcar != null) t3 += String.format(Locale.US, "   ❤ %.0f %%", 100 - pcar.damage); break;
            case S_DEFENSE: t3 += String.format(Locale.US, "   🛡 %.0f %%  · sestřeleno %d", Math.max(0, baseHp), raidDown); break;
            case S_COURIER: t3 += "   📦 " + delivered + "/5 · " + clock(Math.max(0, pkTime)); break;
            case S_SOCCER: t3 = "⚽  " + goalsA + " : " + goalsB + "   " + t3; break;
            case S_TAG: t3 += tagIt == 0 ? "   🏃 NA BABĚ!" : "   🏃 " + Math.round(notItT) + " s volný"; break;
            case S_FIRE: t3 += "   🔥 shořelo " + fireLost + "/4 · uhašeno " + fireSaved; break;
            case S_RESCUE: t3 += "   🙋 " + rescued + " · na palubě " + aboard + "/2"; break;
            case S_STUNT: if (stuntCombo > 1 && comboT > 0) t3 += "   COMBO ×" + (int) stuntCombo; break;
            default: break;
        }
        txt.setFakeBoldText(true);
        txt.setTextSize(13 * d); float w1 = txt.measureText(t1); txt.setTextSize(15 * d); float w2 = txt.measureText(t2), w3 = txt.measureText(t3);
        float pw = Math.max(w1, Math.max(w2, w3)) + 28 * d, ph = 64 * d, x0 = w / 2 - pw / 2;
        p.setStyle(Paint.Style.FILL); p.setColor(0xB01A237E); c.drawRoundRect(new RectF(x0, top, x0 + pw, top + ph), 16 * d, 16 * d, p);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFF7C4DFF); c.drawRoundRect(new RectF(x0, top, x0 + pw, top + ph), 16 * d, 16 * d, p); p.setStyle(Paint.Style.FILL);
        txt.setTextSize(13 * d); txt.setColor(0xFFB3E5FC); c.drawText(t1, w / 2 - w1 / 2, top + 17 * d, txt);
        txt.setTextSize(15 * d); txt.setColor(0xFFFFFFFF); c.drawText(t2, w / 2 - w2 / 2, top + 36 * d, txt);
        txt.setColor(0xFFFFEB3B); c.drawText(t3, w / 2 - w3 / 2, top + 56 * d, txt);
        // nitro a nástroj
        if (mode == CAR && gVeh != V_BAGR) {
            float bx = 14 * d, by = H - 205 * d, bw = 14 * d, bh = 70 * d;
            p.setColor(0x88000000); c.drawRoundRect(new RectF(bx, by, bx + bw, by + bh), 6 * d, 6 * d, p);
            p.setColor(nitroOn ? 0xFF00E5FF : 0xFF40C4FF); c.drawRoundRect(new RectF(bx, by + bh * (float) (1 - nitroTank), bx + bw, by + bh), 6 * d, 6 * d, p);
            txt.setTextSize(10 * d); txt.setColor(0xFFB3E5FC); c.drawText("NITRO", bx - 2 * d, by - 4 * d, txt);
        }
        if (tool != T_NONE) { txt.setTextSize(13 * d); txt.setColor(0xFFFFFFFF); String s = T_ICON[tool] + " " + T_NAME[tool] + (tool == T_BUILD ? ": " + BUILD_NAME[buildKind] : tool == T_DIG ? (digFull ? " (plná – Akce = vysypat)" : " (Akce = kopat)") : ""); tag(c, w / 2, H - 14 * d, s, 0xFFFFFFFF); }
        if (air && airT > 0.3) { txt.setTextSize(20 * d); txt.setColor(0xFF69F0AE); String s = String.format(Locale.US, "✈ %.1f s", airT); c.drawText(s, w / 2 - txt.measureText(s) / 2, H * 0.3f, txt); }
        // banner
        if (bannerT > 0 && banner.length() > 0) {
            float a = (float) Math.min(1, bannerT / 0.4);
            txt.setTextSize(24 * d); float bw = txt.measureText(banner) + 36 * d, by = H * 0.38f;
            p.setColor(((int) (200 * a) << 24) | 0x311B92); c.drawRoundRect(new RectF(w / 2 - bw / 2, by - 30 * d, w / 2 + bw / 2, by + 14 * d), 20 * d, 20 * d, p);
            txt.setColor(((int) (255 * a) << 24) | 0xFFFFFF); c.drawText(banner, w / 2 - (bw - 36 * d) / 2, by, txt);
        }
        // konec hry
        if (gOver) {
            float bw = Math.min(w - 40 * d, 380 * d), bh = 150 * d, bx = w / 2 - bw / 2, by = H * 0.28f;
            p.setColor(0xE0120B3A); c.drawRoundRect(new RectF(bx, by, bx + bw, by + bh), 22 * d, 22 * d, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(3 * d); p.setColor(gWin ? 0xFF69F0AE : 0xFFFF5252); c.drawRoundRect(new RectF(bx, by, bx + bw, by + bh), 22 * d, 22 * d, p); p.setStyle(Paint.Style.FILL);
            txt.setTextSize(26 * d); txt.setColor(gWin ? 0xFF69F0AE : 0xFFFF8A80); String s = gWin ? "VÝHRA!" : "KONEC"; c.drawText(s, w / 2 - txt.measureText(s) / 2, by + 34 * d, txt);
            txt.setTextSize(30 * d); String stars = ""; for (int i = 0; i < 3; i++) stars += i < gStars ? "★" : "☆"; txt.setColor(0xFFFFD740); c.drawText(stars, w / 2 - txt.measureText(stars) / 2, by + 72 * d, txt);
            txt.setTextSize(14 * d); txt.setColor(Color.WHITE); txt.setFakeBoldText(false);
            String r = gResult; if (txt.measureText(r) > bw - 20 * d) r = r.substring(0, Math.min(r.length(), 46)) + "…"; c.drawText(r, w / 2 - txt.measureText(r) / 2, by + 100 * d, txt);
            String sc = "Body " + gScore + " · mince " + coins; c.drawText(sc, w / 2 - txt.measureText(sc) / 2, by + 124 * d, txt);
        }
        txt.setFakeBoldText(false); txt.setColor(Color.WHITE); txt.setTextSize(12 * d);
        if (lastGameErr != null) { txt.setColor(0xFFFF8A80); c.drawText(lastGameErr, 10 * d, H - 30 * d, txt); txt.setColor(Color.WHITE); }
    }
}
