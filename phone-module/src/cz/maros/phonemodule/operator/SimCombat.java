package cz.maros.phonemodule.operator;

import cz.maros.phonemodule.NavCore;
import cz.maros.phonemodule.RouteFollower;
import cz.maros.phonemodule.RoutePlan;

import android.content.Context;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.BitmapShader;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Matrix;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RadialGradient;
import android.graphics.Shader;
import android.graphics.Typeface;
import android.os.SystemClock;
import android.view.MotionEvent;
import android.view.View;

import cz.maros.phonemodule.CompatAccess;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Simulace ve 3D mape: letecka/OSM mapa na vyskovem terenu, OSM budovy a silnice, Slunce, Mesic a skutecny letecky provoz.
 * Rezimy: volna kamera, dron, robot na podvozku, RC auto 1:10, auto, letadlo. Pohled 3. osoby, z kokpitu nebo obeh kolem.
 * Souradnice: metry vychod/sever od startu, vyska = metry nad morem.
 */
/** Cvičný útok a obrana: zbraně, nálet, pozemní jednotky, figurína operátora, věžičky, laser, roje, drony. */
abstract class SimCombat extends SimRobot {
    SimCombat(Context c, double lat, double lon) { super(c, lat, lon); }
    int nextMsl;

    void rearm() { java.util.Arrays.fill(mslOn, true); java.util.Arrays.fill(bombOn, true); nextMsl = 0; rockets = ROCKETS; ammo = AMMO; guided = GUIDED; }
    static final double LOCK_RANGE = 8000, LOCK_COS = 0.70;  // do 8 km, kuzel ~45 st. od nosu

    public int guidedLeft() { return guided; }

    /** Cil v zamerovaci: nejblizsi cil naletu v kuzelu pred nosem. */
    Threat lockTarget() {
        if (threats.isEmpty() || !(mode == HELI || mode == JET)) return null;
        double cp = Math.cos(pitch * D2R), fx = cp * Math.sin(yaw * D2R), fy = cp * Math.cos(yaw * D2R), fz = Math.sin(pitch * D2R);
        Threat best = null; double bd = LOCK_RANGE;
        for (Threat t : threats) {
            double dx = t.e - e, dy = t.n - n, dz = t.u - u, dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (dd < 1 || dd > bd) continue;
            if ((dx * fx + dy * fy + dz * fz) / dd < LOCK_COS) continue;
            best = t; bd = dd;
        }
        return best;
    }

    /** Odpal navadenou raketu na zamceny cil (jen kdyz neco je v zamerovaci). */
    public void fireGuided() {
        if (!(mode == HELI || mode == JET)) return;
        if (guided <= 0) { msg("Naváděné rakety došly – přistaň a zastav (doplní se)"); return; }
        Threat t = lockTarget();
        if (t == null) { msg(threats.isEmpty() ? "Žádný cíl – zapni cvičný nálet" : "Žádný cíl v zaměřovači – natoč nos k cíli (do 8 km)"); return; }
        double[] q = mode == HELI ? Model3D.HELI_POD[nextPod] : Model3D.JET_MSL[nextPod * 3];
        nextPod ^= 1;
        launch(false, mode == HELI ? new double[] { q[0] + 0.8, q[1], q[2] } : q);
        Shot s = shots.get(shots.size() - 1);
        s.guided = true; s.tgt = t;
        guided--;
        msg(String.format(Locale.US, "Naváděná raketa na %s %.1f km (zbývá %d)", t.name4(),
                Math.sqrt((t.e - e) * (t.e - e) + (t.n - n) * (t.n - n) + (t.u - u) * (t.u - u)) / 1000, guided));
    }

    /** Navedeni: mireni na predpokladane misto setkani, otaceni nejvyse TURN st./s, rychlost ~450 m/s. */
    static final double G_SPEED = 450, G_TURN = 35, G_LIFE = 16;

    void steerGuided(Shot s, double dt) {
        double v = Math.sqrt(s.ve * s.ve + s.vn * s.vn + s.vu * s.vu);
        double vt = s.t < 0.3 ? v : Math.min(G_SPEED, Math.max(v, s.v0) + 350 * dt);
        if (v < 1) return;
        double ux = s.ve / v, uy = s.vn / v, uz = s.vu / v;
        Threat t = s.tgt;
        if (t != null && !threats.contains(t)) t = s.tgt = null;          // cil uz zmizel (sestrelen / dopad): leti rovne
        if (t != null && s.t > 0.3) {
            double tv = t.v, th = t.hdg * D2R, tp = t.pitch * D2R;
            double tve = tv * Math.cos(tp) * Math.sin(th), tvn = tv * Math.cos(tp) * Math.cos(th), tvu = tv * Math.sin(tp);
            double dx = t.e - s.e, dy = t.n - s.n, dz = t.u - s.u, dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double tgo = dd / Math.max(50, vt);
            double ax = dx + tve * tgo, ay = dy + tvn * tgo, az = dz + tvu * tgo, al = Math.sqrt(ax * ax + ay * ay + az * az);
            if (al > 1e-6) {
                ax /= al; ay /= al; az /= al;
                double cosA = clamp(ux * ax + uy * ay + uz * az, -1, 1), ang = Math.acos(cosA), mx = G_TURN * D2R * dt;
                if (ang > 1e-6) {
                    double k = Math.min(1, mx / ang);                     // otocit cast uhlu smerem k cili
                    ux += (ax - ux) * k; uy += (ay - uy) * k; uz += (az - uz) * k;
                    double ul = Math.sqrt(ux * ux + uy * uy + uz * uz); ux /= ul; uy /= ul; uz /= ul;
                }
            }
        }
        s.ve = ux * vt; s.vn = uy * vt; s.vu = uz * vt;
    }

    public int missiles() { return mode == HELI ? rockets : count(mslOn); }
    public int bombs() { return mode == HELI ? ammo : count(bombOn); }

    /** Odpal rakety (stridave z leve a prave strany), leti rovne ve smeru letadla. */
    public void fireMissile() {
        if (mode == HELI) {                                                  // neridene rakety strídave z raketnic, po dvou
            if (rockets <= 0) { msg("Rakety došly – přistaň a zastav rotor (doplní se)"); return; }
            for (int k = 0; k < 2 && rockets > 0; k++) {
                double[] q = Model3D.HELI_POD[nextPod]; nextPod ^= 1;
                launch(false, new double[] { q[0] + 0.8, q[1], q[2] });
                rockets--;
            }
            msg(String.format(Locale.US, "Rakety (zbývá %d)", rockets));
            return;
        }
        if (mode != JET) return;
        for (int k = 0; k < 4; k++) {
            int i = (nextMsl + k) % 4;
            if (!mslOn[i]) continue;
            mslOn[i] = false; nextMsl = i + 1;
            launch(false, Model3D.JET_MSL[i]);
            msg(String.format(Locale.US, "Raketa odpálena (zbývá %d)", missiles()));
            return;
        }
        msg("Rakety došly – přistaň a zastav (doplní se)");
    }

    /** Shoz bomby: pada s rychlosti letadla. */
    public void dropBomb() {
        if (mode == HELI) {                                                  // kanon: davka 20 ran (15 ran/s), stopovky
            if (ammo <= 0) { msg("Munice došla – přistaň a zastav (doplní se)"); return; }
            burst = Math.min(ammo, burst + 20);
            return;
        }
        if (mode != JET) return;
        for (int i = 0; i < 2; i++) {
            if (!bombOn[i]) continue;
            if (onGround) { msg("Bomby až ve vzduchu"); return; }
            bombOn[i] = false;
            launch(true, Model3D.JET_BOMB[i]);
            msg(String.format(Locale.US, "Bomba shozena (zbývá %d)", bombs()));
            return;
        }
        msg("Bomby došly – přistaň a zastav (doplní se)");
    }

    void launch(boolean bomb, double[] q) {
        Shot s = new Shot();
        s.bomb = bomb;
        Model3D.toWorld(q[0], q[1], q[2], yaw, pitch, roll, e, n, u, tw3);
        s.e = tw3[0]; s.n = tw3[1]; s.u = tw3[2];
        double cp = Math.cos(pitch * D2R), dx = cp * Math.sin(yaw * D2R), dy = cp * Math.cos(yaw * D2R), dz = Math.sin(pitch * D2R);
        s.v0 = mode == HELI ? Math.max(spd, 40) : spd;
        if (mode == HELI) { s.ve = ve_ + dx * 40; s.vn = vn_ + dy * 40; s.vu = vu_ + dz * 40; }
        else { s.ve = dx * spd; s.vn = dy * spd; s.vu = dz * spd - (bomb ? 1.5 : 0.5); }
        shots.add(s);
        if (audio != null && !bomb) audio.bang++;
    }

    /** Jedna strela kanonu z hlavne pod nosem (1000 m/s + rychlost vrtulniku, maly rozptyl). */
    void gunRound() {
        double[] q = Model3D.HELI_GUN;
        Model3D.toWorld(q[0] + 1.0, q[1], q[2], yaw, pitch, roll, e, n, u, tw3);
        double cp = Math.cos(pitch * D2R), dx = cp * Math.sin(yaw * D2R), dy = cp * Math.cos(yaw * D2R), dz = Math.sin(pitch * D2R), v = 1000;
        Shot s = new Shot();
        s.gun = true; s.dmg = 60; s.e = tw3[0]; s.n = tw3[1]; s.u = tw3[2];
        s.ve = ve_ + dx * v + rnd.nextGaussian() * 3; s.vn = vn_ + dy * v + rnd.nextGaussian() * 3; s.vu = vu_ + dz * v + rnd.nextGaussian() * 3;
        shots.add(s);
        ammo--;
    }

    void stepShots(double dt) {
        if (unlimited && (mode == JET || mode == HELI)) { java.util.Arrays.fill(mslOn, true); java.util.Arrays.fill(bombOn, true); rockets = ROCKETS; ammo = AMMO; guided = GUIDED; }   // neomezená munice
        if (figBurst > 0) { figBurstT += dt; while (figBurstT > 1 / 11.0 && figBurst > 0) { figBurstT -= 1 / 11.0; figBurst--; figRound(); } } else figBurstT = 0;
        stepUnits(dt);
        stepDefense(dt);
        stepUavs(dt);
        if (mode == JET && onGround && Math.abs(spd) < 3 && (count(mslOn) < 4 || count(bombOn) < 2)) { rearm(); msg("Výzbroj doplněna"); }
        if (mode == HELI && onGround && spd < 1 && rotorRps < 3.3 && (rockets < ROCKETS || ammo < AMMO)) { rearm(); msg("Výzbroj doplněna"); }
        if (mode == HELI && burst > 0) {
            burstT += dt;
            while (burstT > 1 / 15.0 && burst > 0 && ammo > 0) { burstT -= 1 / 15.0; burst--; gunRound(); }
            if (ammo <= 0) burst = 0;
            if (audio != null && burst % 5 == 0) audio.bang++;
        } else burstT = 0;
        stepRaid(dt);
        for (int i = booms.size() - 1; i >= 0; i--) { Boom b = booms.get(i); b.t += dt; if (b.t > 4) booms.remove(i); }
        for (int i = shots.size() - 1; i >= 0; i--) {
            Shot s = shots.get(i);
            s.t += dt;
            if (s.jav) {
                steerJav(s, dt);
            } else if (s.guided) {
                steerGuided(s, dt);
            } else if (s.gun) {
                s.vu -= G * dt;
            } else if (s.bomb) {
                s.vu -= G * dt;
                double k = Math.exp(-0.01 * dt); s.ve *= k; s.vn *= k;
            } else if (s.t > 0.4) {                                              // motor rakety: zrychli na ~750 m/s
                double v = Math.sqrt(s.ve * s.ve + s.vn * s.vn + s.vu * s.vu), vt = Math.min(750, Math.max(v, s.v0) + 300 * dt);
                if (v > 1) { s.ve *= vt / v; s.vn *= vt / v; s.vu *= vt / v; }
                s.vu -= 0.5 * G * dt;
            } else s.vu -= G * dt;
            double ne = s.e + s.ve * dt, nn = s.n + s.vn * dt, nu = s.u + s.vu * dt;
            if (s.enemy) {                                                       // střela pozemní jednotky: zásah cíle (operátor / prostředek)
                double[] q = prey();
                if (preyOn() && segPoint(s.e, s.n, s.u, ne, nn, nu, q[0], q[1], q[2] + Math.max(0.3, q[3] * 0.4)) < Math.max(0.45, q[3] * 0.35)) {
                    shots.remove(i);
                    if (s.shell) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = nu; b.size = 7; booms.add(b); if (audio != null) audio.bang++; }
                    preyDamage(s.dmg, s.shell ? "Zásah tankovým granátem" : s.dmg > 35 ? "Zásah kanónem BVP" : "Zásah střelbou pěchoty");
                    continue;
                }
                Object ha = null;
                for (Uav a : uavs) if (segPoint(s.e, s.n, s.u, ne, nn, nu, a.e, a.n, a.u) < 1.6) ha = a;
                if (ha == null) for (Def dd2 : defs) if (segPoint(s.e, s.n, s.u, ne, nn, nu, dd2.e, dd2.n, dd2.u + 1.1) < 1.1) ha = dd2;
                if (ha == null) for (Ic c2 : swarm) if (c2.alive && segPoint(s.e, s.n, s.u, ne, nn, nu, c2.e, c2.n, c2.u) < 0.5) ha = c2;
                if (ha != null) {
                    shots.remove(i);
                    if (s.shell) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = nu; b.size = 7; booms.add(b); if (audio != null) audio.bang++; }
                    assetDamage(ha, s.dmg);
                    continue;
                }
                if (s.t > (s.shell ? 6 : 3) || nu <= ground(ne, nn) || hitsBuilding(ne, nn, nu - 0.3, nu + 0.3, 0.3)) {
                    if (s.shell || nu <= ground(ne, nn) + 1) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = Math.max(nu, ground(ne, nn)); b.size = s.shell ? 7 : 1.2; booms.add(b); }
                    if (s.shell) { if (audio != null) audio.bang++; double dq = Math.sqrt((ne - q[0]) * (ne - q[0]) + (nn - q[1]) * (nn - q[1]) + (nu - q[2]) * (nu - q[2])); if (preyOn() && dq < 7) preyDamage(s.dmg * (1 - dq / 7), "Zasažen střepinami granátu"); }
                    shots.remove(i);
                    continue;
                }
                s.e = ne; s.n = nn; s.u = nu;
                continue;
            }
            Unit hu = s.bomb ? null : hitUnit(s.e, s.n, s.u, ne, nn, nu, s.jav ? 2.5 : 0);
            if (hu != null) {                                                    // zásah pozemní jednotky
                damageUnit(hu, s.jav ? 450 : s.manpad ? 120 : s.gun ? (s.dmg > 35 ? 60 : s.dmg) : 160, s.jav ? "Javelinem" : s.gun ? "střelbou" : "raketou");
                if (!s.gun) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = nu; b.size = s.jav ? 8 : 6; booms.add(b); splash(ne, nn, nu, 6, 120, hu); if (audio != null) audio.bang++; }
                shots.remove(i);
                continue;
            }
            Threat th = s.bomb || s.jav ? null : hitThreat(s.e, s.n, s.u, ne, nn, nu, s.gun ? (s.dmg < 40 ? 1.5 : 3.5) : 12);
            if (th != null) {                                                    // sestrel cile cvicneho naletu
                killThreat(th, s.gun ? "kanónem" : s.guided ? "naváděnou raketou" : "raketou");
                shots.remove(i);
                continue;
            }
            if (s.gun && (s.t > 2.5 || nu <= ground(ne, nn) || hitsBuilding(ne, nn, nu - 0.5, nu + 0.5, 0.5))) {
                if (nu <= ground(ne, nn) + 1 && s.t < 2.5) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = ground(ne, nn); b.size = 1.5; booms.add(b); }
                shots.remove(i);
                continue;
            }
            boolean hit = nu <= ground(ne, nn) || hitsBuilding(ne, nn, nu - 1, nu + 1, 1) || !s.bomb && s.t > (s.guided || s.jav ? G_LIFE + 6 : 8);
            if (s.tn < 20) s.tn++;
            System.arraycopy(s.trail, 0, s.trail, 3, 57);
            s.trail[0] = (float) s.e; s.trail[1] = (float) s.n; s.trail[2] = (float) s.u;
            s.e = ne; s.n = nn; s.u = hit ? Math.max(nu, ground(ne, nn)) : nu;
            if (hit) {
                Boom b = new Boom(); b.e = s.e; b.n = s.n; b.u = s.u; b.size = s.bomb ? 28 : s.jav || s.manpad ? 6 : mode == HELI ? 7 : 12;
                booms.add(b); shots.remove(i);
                splash(s.e, s.n, s.u, s.bomb ? 30 : s.jav ? 6 : 8, s.bomb ? 600 : s.jav ? 300 : 150, null);       // tlaková vlna na pozemní jednotky
                if (s.jav || s.manpad) continue;
                if (audio != null) audio.bang++;
                double dd = Math.hypot(s.e - e, s.n - n);
                if (mode != HELI) msg((s.bomb ? "Výbuch bomby" : "Výbuch rakety") + String.format(Locale.US, " %.1f km od letadla", dd / 1000));
            }
        }
    }
    double pvE, pvN, pvU, ppE = Double.NaN, ppN, ppU;   // odhad rychlosti hrace (pro FPV)

    final List<Threat> threats = new ArrayList<Threat>();
    public boolean raid;
    double raidNext, raidT, sirenUntil;
    public int raidDown, raidHit, raidSpawned;

    /** Zapnout / vypnout cvicny nalet (sirena 60 s, prvni cile za ~20 s). */
    /** Volby útoku: vzdušné hrozby, pěchota, technika, cíl (0 = co právě řídíš, 1 = operátor, 2 = prostředek), intenzita 0–2, neomezená munice. */
    public boolean rShahed = true, rCruise = true, rFpv = true, rInf, rArmor, unlimited = true;
    public int raidTarget, raidLevel = 1;
    // ================================================================ cvičný režim (tutoriál): cíle krouží a hledají, neútočí
    public boolean train; double trainT, trainNext, trainCE, trainCN; public int trainStage;
    public final int[] trainKills = new int[7];                       // šáhid, střela, FPV, stíhačka, vrtulník, technika, pěchota
    static final String[] TRAIN_NAMES = { "šáhidy", "střely", "FPV drony", "stíhačky", "vrtulníky", "techniku", "pěchotu" };
    static final int[] TRAIN_POP = { 3, 2, 3, 2, 2, 3, 4 };
    static final String[][] TUT = {
        { "Cvičný režim", "Kolem tebe krouží nepřátelé – letadla, střely, drony, vrtulníky i technika. Hledají cíl, ale neútočí. Červené kosočtverce = vzdušné cíle, u nich druh a vzdálenost." },
        { "1 · Rozhlédni se", "Volnou kamerou nebo dronem se podívej kolem: stíhačky krouží vysoko a daleko, šáhidy a střely níž, vrtulníky a FPV drony nízko u země, technika jezdí po okolí." },
        { "2 · Zaměř a sestřel", "Přepni na Stíhačku nebo Vrtulník, natoč nos k cíli do 8 km – objeví se žlutý rámeček ZAMČENO – a odpal naváděnou raketu. Sestřel 1 vzdušný cíl." },
        { "3 · Pozemní technika", "Tank nebo BVP: vrtulníkem rakety / kanón, nebo pěšky Javelin (útok shora). Znič 1 kus techniky." },
        { "4 · Malé cíle", "FPV drony a šáhidy jsou malé a rychlé: pěšky puška nebo PVO, z vrtulníku kanón. Sestřel 1 dron." },
        { "Hotovo", "Základy umíš. Cíle se doplňují pořád – trénuj dál, nebo spusť ostrý Nálet." } };
    public void setTrain(boolean on) {
        if (on && raid && !train) setRaid(false);
        train = on; raid = on; threats.clear(); units.clear(); sirenUntil = 0;
        java.util.Arrays.fill(trainKills, 0); trainStage = 0; trainT = 0; trainNext = 1;
        double[] c = raidCenter(); trainCE = c[0]; trainCN = c[1];
        if (audio != null) audio.siren = false;
        msg(on ? "Cvičný režim: cíle jen krouží a hledají, neútočí" : "Cvičný režim ukončen");
    }
    int trainCount(int k) {
        int c = 0;
        if (k <= 4) { for (Threat t : threats) if (t.patrol && t.kind == k) c++; }
        else for (Unit u : units) if (u.patrol && !u.dead && (k == 5 ? u.kind != U_SOLDIER : u.kind == U_SOLDIER)) c++;
        return c;
    }
    void stepTrain(double dt) {
        trainT += dt;
        double[] c = raidCenter();
        if (Math.hypot(c[0] - trainCE, c[1] - trainCN) > 3000) { trainCE = c[0]; trainCN = c[1]; }   // hráč odletěl: hlídky se přesunou za ním
        if (trainT > trainNext) {
            trainNext = trainT + 2.5;
            for (int k = 0; k < 7; k++) if (trainCount(k) < TRAIN_POP[k]) { trainSpawn(k); break; }
        }
        if (trainStage == 0 && trainT > 12) trainStage = 1;
        else if (trainStage == 1 && trainT > 30) trainStage = 2;
        int air = trainKills[0] + trainKills[1] + trainKills[3] + trainKills[4];
        if (trainStage == 2 && air > 0) { trainStage = 3; msg("Výborně – vzdušný cíl sestřelen"); }
        if (trainStage == 3 && trainKills[5] > 0) { trainStage = 4; msg("Výborně – technika zničena"); }
        if (trainStage == 4 && trainKills[0] + trainKills[2] > 0) { trainStage = 5; msg("Výborně – tutoriál splněn"); }
    }
    void trainSpawn(int k) {
        if (k >= 5) {                                                          // technika / pěchota: hlídka v okolí 300–1500 m
            for (int tr = 0; tr < 12; tr++) {
                double a = rnd.nextDouble() * 2 * Math.PI, dist = (k == 6 ? 250 : 500) + rnd.nextDouble() * 1000;
                double ue = trainCE + dist * Math.sin(a), un = trainCN + dist * Math.cos(a), g = ground(ue, un);
                int uk = k == 6 ? U_SOLDIER : rnd.nextBoolean() ? U_TANK : U_APC;
                if (hitsBuilding(ue, un, g + 0.2, g + 2.5, uk == U_SOLDIER ? 0.4 : 2.5) || waterDepth(ue, un) > 0.3) continue;
                Unit t = new Unit(); t.kind = uk; t.e = ue; t.n = un; t.u = g; t.patrol = true; t.hdg = rnd.nextDouble() * 360;
                t.hp = uk == U_SOLDIER ? 100 : uk == U_APC ? 300 : 500; t.fireT = 1e9; trainWp(t);
                units.add(t); return;
            }
            return;
        }
        Threat t = new Threat(); t.kind = k; t.cruise = k == K_CRUISE; t.patrol = true;
        // poloměr kruhu, výška nad terénem, rychlost
        double r0, r1, a0, a1, v;
        if (k == K_JETE) { r0 = 3000; r1 = 6000; a0 = 1500; a1 = 3500; v = 190 + rnd.nextDouble() * 50; }
        else if (k == K_CRUISE) { r0 = 4000; r1 = 8000; a0 = 50; a1 = 110; v = 220 + rnd.nextDouble() * 30; }
        else if (k == K_SHAHED) { r0 = 1500; r1 = 4000; a0 = 150; a1 = 400; v = 45 + rnd.nextDouble() * 10; }
        else if (k == K_HELIE) { r0 = 900; r1 = 2500; a0 = 60; a1 = 200; v = 45 + rnd.nextDouble() * 15; }
        else { r0 = 250; r1 = 1200; a0 = 20; a1 = 60; v = 18; t.life = 1e9; }
        t.orbR = r0 + rnd.nextDouble() * (r1 - r0); t.alt = a0 + rnd.nextDouble() * (a1 - a0); t.v = v;
        t.orbDir = rnd.nextBoolean() ? 1 : -1; t.orbA = rnd.nextDouble() * 2 * Math.PI;
        double off = rnd.nextDouble() * t.orbR * 0.5, oa = rnd.nextDouble() * 2 * Math.PI;      // střed kruhu kolem hráče posunutý
        t.pcE = trainCE + off * Math.sin(oa); t.pcN = trainCN + off * Math.cos(oa);
        double far = t.orbR + (k == K_JETE || k == K_CRUISE ? 8000 : 2500);                     // přilétá zvenku
        t.e = t.pcE + far * Math.sin(t.orbA); t.n = t.pcN + far * Math.cos(t.orbA);
        t.u = ground(t.e, t.n) + t.alt; t.hdg = Math.atan2(t.pcE - t.e, t.pcN - t.n) / D2R;
        t.wpE = t.e; t.wpN = t.n; t.wpAlt = t.alt;
        threats.add(t); raidSpawned++;
    }
    void trainWp(Unit t) {
        for (int tr = 0; tr < 8; tr++) {
            double r = (t.kind == U_SOLDIER ? 60 : 200) + rnd.nextDouble() * (t.kind == U_SOLDIER ? 200 : 700), a = rnd.nextDouble() * 2 * Math.PI;
            double we = t.e + r * Math.sin(a), wn = t.n + r * Math.cos(a);
            if (Math.hypot(we - trainCE, wn - trainCN) > 1800) { we = trainCE + (we - trainCE) * 0.5; wn = trainCN + (wn - trainCN) * 0.5; }
            if (waterDepth(we, wn) > 0.3) continue;
            t.wpE = we; t.wpN = wn; return;
        }
        t.wpE = trainCE; t.wpN = trainCN;
    }
    /** Hlídka: kruží po kružnici (hledá), občas přeletí na nový kruh; vrtulník chvíli visí, FPV bloudí po bodech. Drží odstup od hráče. */
    void stepPatrol(Threat t, double dt) {
        t.pT += dt;
        double tx, ty;
        if (t.kind == K_FPV) {
            if (Math.hypot(t.wpE - t.e, t.wpN - t.n) < 40 || t.pT > 60) { t.pT = 0; double r = t.orbR * (0.3 + rnd.nextDouble()), a = rnd.nextDouble() * 2 * Math.PI; t.wpE = trainCE + r * Math.sin(a); t.wpN = trainCN + r * Math.cos(a); t.wpAlt = 20 + rnd.nextDouble() * 40; }
            tx = t.wpE; ty = t.wpN;
        } else {
            double w = t.v / Math.max(100, t.orbR);                           // úhlová rychlost po kružnici
            double dIn = Math.hypot(t.e - t.pcE, t.n - t.pcN);
            if (dIn < t.orbR * 1.3) t.orbA += t.orbDir * w * dt;
            double lead = t.orbDir * Math.min(0.6, 900 / t.orbR * 0.3 + 0.15);   // míří kus před sebe po kružnici
            tx = t.pcE + t.orbR * Math.sin(t.orbA + lead); ty = t.pcN + t.orbR * Math.cos(t.orbA + lead);
            if (t.pT > 40 + rnd.nextDouble() * 80 && dIn < t.orbR * 1.3) {      // přesun hledání jinam
                t.pT = 0; double off = rnd.nextDouble() * t.orbR * 0.6, oa = rnd.nextDouble() * 2 * Math.PI;
                t.pcE = trainCE + off * Math.sin(oa); t.pcN = trainCN + off * Math.cos(oa); if (rnd.nextInt(3) == 0) t.orbDir = -t.orbDir;
            }
        }
        double[] q = prey(); double minD = t.kind == K_JETE ? 900 : t.kind == K_CRUISE ? 500 : t.kind == K_HELIE ? 250 : 60;
        double pd = Math.hypot(q[0] - t.e, q[1] - t.n);
        if (preyOn() && pd < minD * 1.6) { double ax = t.e - q[0], ay = t.n - q[1]; tx = t.e + ax / Math.max(1, pd) * 500; ty = t.n + ay / Math.max(1, pd) * 500; }   // uhnout, nenaletět do hráče
        double want = Math.atan2(tx - t.e, ty - t.n) / D2R, dh = ((want - t.hdg + 540) % 360) - 180;
        double rate = t.kind == K_JETE ? 9 : t.kind == K_CRUISE ? 5 : t.kind == K_SHAHED ? 10 : t.kind == K_HELIE ? 25 : 90;
        double turn = clamp(dh, -rate * dt, rate * dt);
        t.hdg = (t.hdg + turn + 360) % 360;
        t.bank += (clamp(turn / Math.max(1e-3, dt) * (t.kind == K_HELIE ? 0.6 : 2.5), -55, 55) - t.bank) * Math.min(1, dt * 2);
        double vt = t.v;
        if (t.kind == K_HELIE) vt = (t.pT % 50) < 8 ? 3 : t.v;                  // vrtulník občas visí a rozhlíží se
        double g = ground(t.e, t.n), ahead = ground(t.e + Math.sin(t.hdg * D2R) * Math.max(30, vt * 4), t.n + Math.cos(t.hdg * D2R) * Math.max(30, vt * 4));
        double alt = t.kind == K_FPV ? t.wpAlt : t.alt, tu = Math.max(g, ahead) + alt;
        if (t.kind == K_JETE) tu = Math.max(tu, raidAltBase(t) + t.alt);
        double vz = clamp((tu - t.u) * 0.5, -Math.max(3, t.v * 0.15), Math.max(3, t.v * 0.2));
        double hv = Math.sqrt(Math.max(0, vt * vt - vz * vz));
        t.pitch = Math.atan2(vz, Math.max(1, hv)) / D2R;
        t.e += Math.sin(t.hdg * D2R) * hv * dt; t.n += Math.cos(t.hdg * D2R) * hv * dt; t.u += vz * dt;
        double gg = ground(t.e, t.n); if (t.u < gg + 5) t.u = gg + 5;
    }
    double raidAltBase(Threat t) { return ground(t.pcE, t.pcN); }
    void stepPatrolUnit(Unit t, double dt) {
        double dx = t.wpE - t.e, dy = t.wpN - t.n, dd = Math.hypot(dx, dy);
        double sp = t.kind == U_SOLDIER ? 1.4 : t.kind == U_APC ? 8 : 6, turn = t.kind == U_SOLDIER ? 180 : 30, v = 0;
        if (t.wait > 0) t.wait -= dt;
        else if (dd < (t.kind == U_SOLDIER ? 3 : 10)) { t.wait = 3 + rnd.nextDouble() * (t.kind == U_SOLDIER ? 12 : 8); trainWp(t); }
        else {
            double want = Math.atan2(dx, dy) / D2R, dh = ((want - t.hdg + 540) % 360) - 180;
            t.hdg = (t.hdg + clamp(dh, -turn * dt, turn * dt) + 360) % 360;
            v = Math.abs(dh) > 60 ? sp * 0.3 : sp;
            double ne = t.e + Math.sin(t.hdg * D2R) * v * dt, nn = t.n + Math.cos(t.hdg * D2R) * v * dt, g = ground(ne, nn);
            if (hitsBuilding(ne, nn, g + 0.3, g + 2.5, t.kind == U_SOLDIER ? 0.35 : 2.2) || waterDepth(ne, nn) > 0.5) { trainWp(t); v = 0; }
            else { t.e = ne; t.n = nn; t.u = g; }
        }
        t.ph = (t.ph + v * dt / 0.7 * Math.PI) % (Math.PI * 2); t.amp += (Math.min(1, v / 2.2) - t.amp) * Math.min(1, dt * 5);
    }
    /** Tutoriál: panel s aktuálním krokem a počty sestřelů. */
    void drawTrain(Canvas c) {
        if (!train) return;
        String[] st = TUT[Math.min(trainStage, TUT.length - 1)];
        float w = Math.min(c.getWidth() * 0.46f, 380 * d), x = c.getWidth() - w - 10 * d, y = 46 * d;
        txt.setTextSize(11 * d);
        List<String> lines = new ArrayList<String>(); String[] words = st[1].split(" "); StringBuilder ln = new StringBuilder();
        for (String wd : words) { if (txt.measureText(ln + " " + wd) > w - 16 * d && ln.length() > 0) { lines.add(ln.toString()); ln.setLength(0); } if (ln.length() > 0) ln.append(' '); ln.append(wd); }
        if (ln.length() > 0) lines.add(ln.toString());
        StringBuilder sc = new StringBuilder("Sestřeleno: ");
        int tot = 0; for (int k = 0; k < 7; k++) if (trainKills[k] > 0) { sc.append(tot > 0 ? ", " : "").append(trainKills[k]).append(' ').append(TRAIN_NAMES[k]); tot++; }
        if (tot == 0) sc.append("nic");
        float h = (lines.size() + 2.6f) * 14 * d;
        p.setStyle(Paint.Style.FILL); p.setColor(0xB0101820); c.drawRect(x, y, x + w, y + h, p);
        p.setColor(0xFF4FC3F7); c.drawRect(x, y, x + 3 * d, y + h, p);
        txt.setColor(0xFF4FC3F7); txt.setFakeBoldText(true); c.drawText("CVIČNÝ REŽIM · " + st[0], x + 10 * d, y + 15 * d, txt); txt.setFakeBoldText(false);
        txt.setColor(Color.WHITE);
        for (int i = 0; i < lines.size(); i++) c.drawText(lines.get(i), x + 10 * d, y + (i + 2.2f) * 14 * d, txt);
        txt.setColor(0xFFB0BEC5); c.drawText(sc.toString(), x + 10 * d, y + h - 6 * d, txt);
        txt.setColor(Color.WHITE); txt.setTextSize(12 * d);
    }

    public void setRaid(boolean on) {
        if (on && train) { train = false; threats.clear(); units.clear(); }
        raid = on;
        if (on) {
            raidNext = 4; raidT = 0; sirenUntil = rShahed || rCruise || rFpv ? 60 : 0; raidDown = raidHit = raidSpawned = 0; threats.clear(); units.clear(); unitNext = 3; figHp = vehHp = 100;
            String w = (rShahed || rCruise || rFpv ? "vzdušné hrozby" : "") + (rInf ? (rShahed || rCruise || rFpv ? ", " : "") + "pěchota" : "") + (rArmor ? ", technika" : "");
            msg("Cvičný útok: " + (w.length() == 0 ? "nic nevybráno – zapni hrozby v nastavení náletu" : w) + " · cíl: " + (raidTarget == 1 ? "operátor" : raidTarget == 2 ? "prostředek" : "co právě řídíš"));
        }
        else { threats.clear(); units.clear(); sirenUntil = 0; msg("Cvičný útok ukončen"); }
        if (audio != null) audio.siren = on;
    }

    double[] raidCenter() { if (mode == FREE || camMode(mode)) return new double[] { cx, cy }; double[] q = prey(); return new double[] { q[0], q[1] }; }

    void spawnThreat() {
        double k = rnd.nextDouble();
        if (rFpv && (k < 0.3 || !rShahed && !rCruise)) { spawnFpv(); return; }
        if (rCruise && (k < 0.5 || !rShahed)) { spawnOne(K_CRUISE, 0, 0, 0); return; }
        if (!rShahed) { if (rFpv) spawnFpv(); return; }
        int sw = 2 + rnd.nextInt(3);                                       // roj sahidu: 2-4 za sebou, kazdy na jine misto
        double brg = (50 + rnd.nextDouble() * 80) * D2R;
        for (int i = 0; i < sw; i++) spawnOne(K_SHAHED, brg, i * (250 + rnd.nextDouble() * 150), (rnd.nextDouble() - 0.5) * 400);
    }

    /** Sahid nebo strela: prilet z vychodu na nahodne misto kolem hrace. back / side = rozestup v roji [m]. */
    void spawnOne(int kind, double brg, double back, double side) {
        Threat t = new Threat();
        t.kind = kind; t.cruise = kind == K_CRUISE;
        double[] c = raidCenterFor(t);
        if (brg == 0) brg = (50 + rnd.nextDouble() * 80) * D2R;
        double dist = (t.cruise ? 16000 + rnd.nextDouble() * 6000 : 7000 + rnd.nextDouble() * 4000) + back;
        t.e = c[0] + dist * Math.sin(brg) + side * Math.cos(brg); t.n = c[1] + dist * Math.cos(brg) - side * Math.sin(brg);
        double tr = rnd.nextDouble() * (t.cruise ? 25 : 12), ta = rnd.nextDouble() * 2 * Math.PI;   // cíl = řízený prostředek (rozptyl do 12 / 25 m)
        t.oE = tr * Math.sin(ta); t.oN = tr * Math.cos(ta);
        t.tE = c[0] + t.oE; t.tN = c[1] + t.oN;
        t.alt = t.cruise ? 50 + rnd.nextDouble() * 40 : 120 + rnd.nextDouble() * 180;
        t.u = ground(t.e, t.n) + t.alt;
        t.v = t.cruise ? 220 + rnd.nextDouble() * 30 : 45 + rnd.nextDouble() * 10;
        t.hdg = Math.atan2(t.tE - t.e, t.tN - t.n) / D2R;
        threats.add(t);
        raidSpawned++;
    }

    /** FPV: prileti nizko z 2-3 km, krouzi a hleda koristi (hrace) v okoli; baterie ~5 min. */
    void spawnFpv() {
        Threat t = new Threat();
        t.kind = K_FPV;
        double[] c = raidCenterFor(t);
        double brg = rnd.nextDouble() * 2 * Math.PI, dist = 2000 + rnd.nextDouble() * 1000;
        t.e = c[0] + dist * Math.sin(brg); t.n = c[1] + dist * Math.cos(brg);
        t.alt = 25 + rnd.nextDouble() * 35; t.u = ground(t.e, t.n) + t.alt;
        t.v = 20; t.life = 240 + rnd.nextDouble() * 120;
        fpvWaypoint(t);
        t.hdg = Math.atan2(t.wpE - t.e, t.wpN - t.n) / D2R;
        threats.add(t);
        raidSpawned++;
    }

    void fpvWaypoint(Threat t) {
        double[] c = raidCenterFor(t);
        double r = 200 + rnd.nextDouble() * 1300, a = rnd.nextDouble() * 2 * Math.PI;
        t.wpE = c[0] + r * Math.sin(a); t.wpN = c[1] + r * Math.cos(a); t.wpAlt = 20 + rnd.nextDouble() * 40;
    }

    /** Je hrac kořist (sedi ve vozidle / letadle / jde pesky)? Ve volne kamere ne. */
    boolean preyOn() { return !(mode == FREE || camMode(mode)) && (preyIsFig() || !crashed); }
    /** Multiplayer (přepíše SimCoop): kolem koho se cíl objeví, na koho letí, jeho rychlost, je ve hře. Sám = já. */
    double[] raidCenterFor(Threat t) { return raidCenter(); }
    double[] preyFor(Threat t) { return prey(); }
    double[] preyVelFor(Threat t) { return new double[] { pvE, pvN, pvU }; }
    boolean preyOnFor(Threat t) { return preyOn(); }

    /** FPV: hledani (bloudi po bodech, rozhlizi se 700 m), pak lov (prima honicka s predstihem), konec baterie = pad. */
    boolean stepFpv(Threat t, double dt) {
        t.life -= dt;
        double g = ground(t.e, t.n);
        if (t.life <= 0) {                                                  // baterie dosla: strmy pad
            t.dive = true; t.hunt = false;
            t.pitch = -60; double hv = t.v * 0.5;
            t.e += Math.sin(t.hdg * D2R) * hv * dt; t.n += Math.cos(t.hdg * D2R) * hv * dt; t.u -= t.v * 0.86 * dt;
            return t.u <= g;
        }
        double[] pq = preyFor(t), pv = preyVelFor(t);
        double px = pq[0] - t.e, py = pq[1] - t.n, pz = pq[2] + Math.max(0.5, pq[3] * 0.3) - t.u, pd = Math.sqrt(px * px + py * py + pz * pz);
        if (preyOnFor(t)) {
            if (!t.hunt && pd < 700) { t.hunt = true; t.lostT = 0; if (t.tgt == 0) msg(String.format(Locale.US, "FPV dron tě zahlédl – %.0f m!", pd)); if (audio != null) audio.bang++; }
            if (t.hunt && pd > 1300) { t.lostT += dt; if (t.lostT > 4) { t.hunt = false; fpvWaypoint(t); } } else t.lostT = 0;
        } else t.hunt = false;
        double ax, ay, az, vt;
        if (t.hunt) {
            vt = 42;
            double tgo = pd / vt;
            ax = px + pv[0] * tgo; ay = py + pv[1] * tgo; az = pz + pv[2] * tgo;
        } else {
            vt = 20;
            ax = t.wpE - t.e; ay = t.wpN - t.n; az = g + t.wpAlt - t.u;
            if (Math.hypot(ax, ay) < 40) fpvWaypoint(t);
        }
        t.v += clamp(vt - t.v, -15 * dt, 12 * dt);
        double want = Math.atan2(ax, ay) / D2R, dh = ((want - t.hdg + 540) % 360) - 180;
        t.hdg += clamp(dh, -120 * dt, 120 * dt);
        double hl = Math.max(1, Math.hypot(ax, ay));
        double vz = clamp(az / Math.max(0.5, hl / t.v), -t.v * 0.8, t.v * 0.6);
        if (!t.hunt) vz = clamp(az * 0.8, -6, 6);
        double hv = Math.sqrt(Math.max(0, t.v * t.v - vz * vz));
        t.pitch = Math.atan2(vz, Math.max(1, hv)) / D2R;
        t.e += Math.sin(t.hdg * D2R) * hv * dt; t.n += Math.cos(t.hdg * D2R) * hv * dt; t.u += vz * dt;
        double gg = ground(t.e, t.n);
        if (!t.hunt && t.u < gg + 8) t.u = gg + 8;                          // pri hledani nad zemi
        return t.u <= gg || hitsBuilding(t.e, t.n, t.u - 0.3, t.u + 0.3, 0.3);
    }

    void stepRaid(double dt) {
        if (!raid) { if (audio != null) audio.siren = false; return; }
        raidT += dt;
        if (audio != null) audio.siren = raidT < sirenUntil;
        if (train) {
            stepTrain(dt);
            for (Threat t : threats) if (t.patrol) stepPatrol(t, dt);
            return;
        }
        if ((rShahed || rCruise || rFpv) && raidT > raidNext && threats.size() < 6 + raidLevel * 5) { spawnThreat(); raidNext = raidT + (10 - raidLevel * 3) + rnd.nextDouble() * 10; }
        double[] pq = prey(); double qe = pq[0], qn = pq[1], qu = pq[2], qs = pq[3];
        if (!Double.isNaN(ppE) && dt > 1e-4) {                              // rychlost cíle (pro předstih FPV), vyhlazená
            double k = Math.min(1, dt * 3);
            pvE += ((qe - ppE) / dt - pvE) * k; pvN += ((qn - ppN) / dt - pvN) * k; pvU += ((qu - ppU) / dt - pvU) * k;
            if (Math.abs(pvE) > 400 || Math.abs(pvN) > 400 || Math.abs(pvU) > 200) pvE = pvN = pvU = 0;   // skok (teleport, zmena rezimu)
        }
        ppE = qe; ppN = qn; ppU = qu;
        for (int i = threats.size() - 1; i >= 0; i--) {
            Threat t = threats.get(i);
            if (t.kind == K_FPV) {
                if (stepFpv(t, dt)) {
                    Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = Math.max(t.u, ground(t.e, t.n)); b.size = 5; b.hitR = t.life > 0 ? 5 : 0;
                    booms.add(b); threats.remove(i);
                    double dme = Math.sqrt((t.e - qe) * (t.e - qe) + (t.n - qn) * (t.n - qn) + (t.u - qu) * (t.u - qu));
                    if (t.life > 0 && preyOn() && dme < Math.max(2, qs * 0.5) + 4) { raidHit++; preyHit("Zasažen FPV dronem"); }   // vybuch tesne vedle
                    else if (t.life > 0) { raidHit++; msg(String.format(Locale.US, "FPV dron narazil %.0f m od cíle", Math.hypot(t.e - qe, t.n - qn))); }
                    else msg("FPV dronu došla baterie");
                    if (audio != null) audio.bang++;
                    continue;
                }
                if (preyOn() && Math.sqrt((t.e - qe) * (t.e - qe) + (t.n - qn) * (t.n - qn) + (t.u - qu - qs * 0.3) * (t.u - qu - qs * 0.3)) < Math.max(2, qs * 0.5) + 1) {
                    threats.remove(i);
                    Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u; b.size = 6; b.hitR = 3; booms.add(b);
                    raidHit++;
                    preyHit("Zasažen FPV dronem");
                }
                continue;
            }
            if (!t.dive && preyOnFor(t)) { double[] tq = preyFor(t); t.tE = tq[0] + t.oE; t.tN = tq[1] + t.oN; }       // navádění na řízený prostředek (do střemhlavého sestupu; multiplayer: na hráče t.tgt)
            double de = t.tE - t.e, dn = t.tN - t.n, hd = Math.hypot(de, dn);
            double want = Math.atan2(de, dn) / D2R, dh = ((want - t.hdg + 540) % 360) - 180, rate = t.cruise ? 6 : 12;
            t.hdg += clamp(dh, -rate * dt, rate * dt);
            if (!t.dive && hd < (t.cruise ? 1200 : 500)) t.dive = true;               // zaverecny strmy sestup
            double g = ground(t.e, t.n), hv = t.v * Math.cos(t.pitch * D2R);
            double ahead = ground(t.e + Math.sin(t.hdg * D2R) * t.v * 3, t.n + Math.cos(t.hdg * D2R) * t.v * 3);
            double tu = t.dive ? g - 5 : Math.max(g, ahead) + t.alt, vz = clamp((tu - t.u) * (t.dive ? 2 : 0.5), -t.v * 0.7, t.v * 0.25);
            if (t.dive) vz = -Math.max(-vz, t.v * clamp((t.u - g) / Math.max(30, hd), 0.15, 0.9));
            t.pitch = Math.atan2(vz, Math.max(1, hv)) / D2R;
            t.e += Math.sin(t.hdg * D2R) * hv * dt; t.n += Math.cos(t.hdg * D2R) * hv * dt; t.u += vz * dt;
            boolean hitB = hitsBuilding(t.e, t.n, t.u - 1, t.u + 1, 1);
            if (t.u <= ground(t.e, t.n) || hitB) {
                Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = Math.max(t.u, ground(t.e, t.n)); b.size = t.cruise ? 30 : 16; b.hitR = t.cruise ? 30 : 15;
                booms.add(b); threats.remove(i); raidHit++;
                if (audio != null) audio.bang++;
                if (preyOn() && Math.hypot(t.e - qe, t.n - qn) < (t.cruise ? 30 : 15) && Math.abs(Math.max(t.u, ground(t.e, t.n)) - qu) < 20) { preyHit("Zasažen výbuchem – " + t.name()); continue; }
                msg(String.format(Locale.US, "Dopad: %s %.1f km od tebe (dopadů %d)", t.name(), Math.hypot(t.e - raidCenter()[0], t.n - raidCenter()[1]) / 1000, raidHit));
                continue;
            }
            if (!(mode == FREE || camMode(mode)) && Math.sqrt((t.e - qe) * (t.e - qe) + (t.n - qn) * (t.n - qn) + (t.u - qu) * (t.u - qu)) < Math.max(3, qs * 0.5) + 2) {
                threats.remove(i);
                Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u; b.size = 14; b.hitR = 4; booms.add(b);
                preyHit("Srážka s " + t.name7());
            }
        }
    }

    /** Prolet strely usekem a -> b kolem nejakeho cile do vzdalenosti r. */
    Threat hitThreat(double ae, double an, double au, double be, double bn, double bu, double r) {
        double dx = be - ae, dy = bn - an, dz = bu - au, l2 = dx * dx + dy * dy + dz * dz;
        for (Threat t : threats) {
            double k = l2 < 1e-9 ? 0 : clamp(((t.e - ae) * dx + (t.n - an) * dy + (t.u - au) * dz) / l2, 0, 1);
            double qe = ae + dx * k - t.e, qn = an + dy * k - t.n, qu = au + dz * k - t.u;
            if (qe * qe + qn * qn + qu * qu < (r + t.radius()) * (r + t.radius())) return t;
        }
        return null;
    }

    void killThreat(Threat t, String how) {
        threats.remove(t);
        if (t.patrol && t.kind >= 0 && t.kind <= 4) trainKills[t.kind]++;
        Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u; b.size = t.cruise ? 18 : t.kind == K_FPV ? 4 : 9; booms.add(b);
        raidDown++;
        if (audio != null) audio.bang++;
        msg(String.format(Locale.US, "Sestřelen%s %s %s (celkem %d)", t.cruise ? "a" : "", t.name(), how, raidDown));
    }

    /** Cile naletu: model, blizko i znacka se vzdalenosti (vzdy viditelna, i za kopcem polopruhledne). */
    void drawRaid(Canvas c) {
        drawTrain(c);
        drawUnits(c);
        drawDefs(c);
        drawUavs(c);
        if (threats.isEmpty()) return;
        double[] l = sunVec();
        txt.setTextSize(11 * d);
        Threat lk = lockTarget();
        for (Threat t : threats) {
            double dd = Math.sqrt((t.e - cx) * (t.e - cx) + (t.n - cy) * (t.n - cy) + (t.u - cz) * (t.u - cz));
            if (dd < (t.kind == K_FPV ? 600 : t.kind == K_JETE ? 7000 : t.kind == K_HELIE ? 4000 : 2500)) Model3D.draw(c, p, pth, projector, cx, cy, cz,
                    t.cruise ? Model3D.M_CRUISE : t.kind == K_FPV ? Model3D.M_FPV : t.kind == K_JETE ? Model3D.M_JET_E : t.kind == K_HELIE ? Model3D.M_HELI_E : Model3D.M_ATKDRONE,
                    t.e, t.n, t.u, t.hdg, t.kind == K_FPV ? -Math.min(35, t.v) : t.kind == K_HELIE ? t.pitch - 4 : t.pitch, t.patrol ? t.bank : 0, 1, l[0], l[1], l[2]);   // FPV: nakloneny dopredu podle rychlosti
            if (!proj(t.e, t.n, t.u, pt)) continue;
            boolean hid = hidden(pt[0], pt[1], pt[2]);
            float x = pt[0], y = pt[1], rr = 9 * d;
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(hid ? 0x88FF5252 : 0xFFFF5252);
            pth.reset(); pth.moveTo(x, y - rr); pth.lineTo(x + rr, y); pth.lineTo(x, y + rr); pth.lineTo(x - rr, y); pth.close();
            c.drawPath(pth, p);
            if (t == lk) {                                                       // zamceno pro navadenou raketu
                float q = rr * 1.9f;
                p.setColor(0xFFFFEB3B); p.setStrokeWidth(2.5f * d);
                c.drawRect(x - q, y - q, x + q, y + q, p);
                txt.setColor(0xFFFFEB3B); c.drawText("ZAMČENO", x - q, y - q - 4 * d, txt);
            }
            p.setStyle(Paint.Style.FILL);
            txt.setColor(hid ? 0x99FFCDD2 : 0xFFFFCDD2);
            if (t.kind == K_FPV && t.hunt) txt.setColor(0xFFFF1744);
            c.drawText(String.format(Locale.US, dd < 1000 ? "%s%s %.0f m" : "%s%s %.1f km", t.name(), t.patrol ? " hledá" : t.kind == K_FPV ? (t.hunt ? " LOV" : " hledá") : "", dd < 1000 ? dd : dd / 1000), x + rr + 3 * d, y + 4 * d, txt);
        }
        txt.setColor(Color.WHITE);
        txt.setTextSize(12 * d);
    }

    /** Radek HUD naletu: pocty a nejblizsi cil (smer vuci pohledu). */
    String raidLine() {
        if (!raid) return null;
        Threat best = null; double bd = 1e18;
        for (Threat t : threats) { double dd = Math.hypot(t.e - cx, t.n - cy); if (dd < bd) { bd = dd; best = t; } }
        String near = "";
        if (best != null) {
            double rel = ((Math.atan2(best.e - cx, best.n - cy) / D2R - cyaw + 540) % 360) - 180;
            near = String.format(Locale.US, " · nejbližší %s %.1f km %s %.0f°", best.name(), bd / 1000, rel < 0 ? "vlevo" : "vpravo", Math.abs(rel));
        }
        int ua = 0; for (Unit t : units) if (!t.dead) ua++;
        String gnd = rInf || rArmor ? String.format(Locale.US, " · na zemi %d · vyřazeno %d", ua, unitsKilled) : "";
        String df = defs.isEmpty() && swarm.isEmpty() && !jammer && uavs.isEmpty() ? "" : String.format(Locale.US, " · obrana: věž %d, laser %d, interceptory %d, úderný roj %d%s%s%s, zničila %d", defCount(0), defCount(1), swarmCount(0), swarmCount(1), jammer ? ", rušička" : "",
                uavCount(0) > 0 ? String.format(Locale.US, ", pozorovací dron %.0f %% (nalezeno %d)", uavHp(0), spotted) : "", uavCount(1) > 0 ? String.format(Locale.US, ", bojový dron %.0f %%", uavHp(1)) : "", defKills);
        String hp = df + String.format(Locale.US, " · %s %.0f %%%s", preyIsFig() ? "operátor" : "prostředek", preyIsFig() ? figHp : vehHp, immortal ? " (nesmrtelný)" : "");
        return String.format(Locale.US, "ÚTOK (cvičení): ve vzduchu %d · sestřeleno %d · dopadů %d%s%s%s", threats.size(), raidDown, raidHit, gnd, hp, near);
    }
    public boolean figAuto;
    /** Postaví operátora za prostředek (3 m, u malých 2 m), čelem k němu. */
    public void figPlace() {
        double back = mode == ROBOT || mode == RC || mode == DRONE ? 2.0 : 3.0, s0 = Math.sin(yaw * D2R), c0 = Math.cos(yaw * D2R);
        figE = e - s0 * back; figN = n - c0 * back; figYaw = yaw;
        double g = walkerAt(figE, figN, u + 0.3);
        figU = Double.isNaN(g) ? ground(figE, figN) : g;
        figVz = figVf = figVs = 0; figAir = false; fig = true;
    }
    public void figJump() { if (fig && !figAir) { figVz = 3.8; figAir = true; } }
    public double[] figPos() { return new double[] { figE, figN, figU, figYaw }; }
    void stepFig(double dt, double sx, double sy, double sr) {
        figYaw = (figYaw + sr * 140 * dt + 360) % 360;
        double fw = Math.abs(sy) < 0.08 ? 0 : sy, st = Math.abs(sx) < 0.12 ? 0 : sx;
        boolean run = figRun || fw > 0.85;
        double vfT = fw * (fw > 0 ? (run ? 6.5 : 2.0) : 1.2), vsT = st * (run ? 3.0 : 1.3), acc = figAir ? 2 : run ? 9 : 5;
        figVf += clamp(vfT - figVf, -acc * dt, acc * dt); figVs += clamp(vsT - figVs, -acc * dt, acc * dt);
        double sn = Math.sin(figYaw * D2R), cs = Math.cos(figYaw * D2R);
        double dx = (figVf * sn + figVs * cs) * dt, dy = (figVf * cs - figVs * sn) * dt;
        int k = Math.max(1, (int) Math.ceil(Math.hypot(dx, dy) / 0.05));
        for (int i = 0; i < k; i++) {
            double g = walkerAt(figE + dx / k, figN + dy / k, figU + (figAir ? 0.5 : 0));
            if (Double.isNaN(g) || (!figAir && g > figU + 0.45) || (figAir && g > figU + 0.1)) { figVf *= 0.3; figVs *= 0.3; break; }   // zeď / vysoký schod
            figE += dx / k; figN += dy / k;
            if (!figAir) { if (g < figU - 0.6) { figAir = true; figVz = 0; } else figU = g; }    // sešlápnutí z hrany = pád
        }
        if (figAir) {
            figVz -= G * dt; figU += figVz * dt;
            double g = walkerAt(figE, figN, figU + 0.3); if (Double.isNaN(g)) g = ground(figE, figN);
            if (figU <= g && figVz <= 0) { figU = g; figVz = 0; figAir = false; }
        }
        double hv = Math.hypot(figVf, figVs);
        figPh = (figPh + hv * dt / 0.7 * Math.PI) % (Math.PI * 2);
        figAmp += (Math.min(1, hv / 2.2) - figAmp) * Math.min(1, dt * 6);
    }
    void drawFig(Canvas c) {
        if (!fig || mode == FREE || mode == WALK || camMode(mode)) return;
        double[] l = sunVec();
        Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.operator(figPh, figAmp, figAir, figWpnT > 0 ? figWpn : 0), figE, figN, figU, figYaw, 0, 0, 1, l[0], l[1], l[2]);
    }
    /** Cíl náletu = právě řízený prostředek (nebo operátor, když ho řídíš). {e, n, u, velikost} */
    boolean preyIsFig() { return fig && (raidTarget == 1 || raidTarget == 0 && figCtl); }
    double[] prey() { return preyIsFig() ? new double[] { figE, figN, figU, 1.8 } : new double[] { e, n, u, size() }; }
    public double figHp = 100, vehHp = 100;
    /** Nesmrtelnost: zásahy jen ubírají život (i do mínusu), operátor ani prostředek nezemře. */
    public boolean immortal;
    void preyDamage(double dmg, String why) {
        if (immortal) {
            if (preyIsFig()) figHp -= dmg; else vehHp -= dmg;
            msg(String.format(Locale.US, "%s – %s %.0f %% (nesmrtelnost)", why, preyIsFig() ? "operátor" : modeName(), preyIsFig() ? figHp : vehHp));
            return;
        }
        if (preyIsFig()) { figHp -= dmg; if (figHp <= 0) { figHp = 100; preyHit(why); } else msg(String.format(Locale.US, "%s – operátor zraněn (zdraví %.0f %%)", why, figHp)); }
        else { vehHp -= dmg; if (vehHp <= 0) { vehHp = 100; preyHit(why); } else msg(String.format(Locale.US, "%s – %s poškozen (%.0f %%)", why, modeName(), vehHp)); }
    }
    void preyHit(String why) {
        if (immortal) { preyDamage(100, why); if (audio != null) audio.bang++; return; }   // přímý zásah = −100 %
        if (preyIsFig()) { raidHit++; msg(why + " – operátor zasažen, znovu za prostředkem"); if (audio != null) audio.bang++; figPlace(); }
        else crash(why);
    }
    static final int U_SOLDIER = 0, U_TANK = 1, U_APC = 2;
    final List<Unit> units = new ArrayList<Unit>();
    double unitNext;
    public int unitsKilled;

    void spawnUnit(int kind) {
        double[] q = prey();
        for (int tr = 0; tr < 12; tr++) {
            double a = rnd.nextDouble() * 2 * Math.PI, dist = kind == U_SOLDIER ? 220 + rnd.nextDouble() * 250 : 600 + rnd.nextDouble() * 600;
            double ue = q[0] + dist * Math.sin(a), un = q[1] + dist * Math.cos(a), g = ground(ue, un);
            if (hitsBuilding(ue, un, g + 0.2, g + 2.5, kind == U_SOLDIER ? 0.4 : 2.5)) continue;
            Unit t = new Unit(); t.kind = kind; t.e = ue; t.n = un; t.u = g; t.hdg = Math.atan2(q[0] - ue, q[1] - un) / D2R;
            t.hp = kind == U_SOLDIER ? 100 : kind == U_APC ? 300 : 500; t.fireT = 2 + rnd.nextDouble() * 3;
            units.add(t); return;
        }
    }
    void stepUnits(double dt) {
        if (raid && train) {
            for (int i = units.size() - 1; i >= 0; i--) { Unit t = units.get(i); if (t.dead) { t.deadT += dt; if (t.deadT > (t.kind == U_SOLDIER ? 15 : 40)) units.remove(i); continue; } stepPatrolUnit(t, dt); }
            return;
        }
        if (!raid || !(rInf || rArmor)) { if (!raid) units.clear(); return; }
        int sol = 0, veh = 0;
        for (Unit t : units) if (!t.dead) { if (t.kind == U_SOLDIER) sol++; else veh++; }
        unitNext -= dt;
        if (unitNext <= 0) {
            unitNext = 6 - raidLevel * 1.5 + rnd.nextDouble() * 4;
            if (rInf && sol < 4 + raidLevel * 5) { int grp = 2 + rnd.nextInt(3); for (int k = 0; k < grp; k++) spawnUnit(U_SOLDIER); }
            if (rArmor && veh < 1 + raidLevel * 2 && rnd.nextDouble() < 0.5) spawnUnit(rnd.nextDouble() < 0.5 ? U_TANK : U_APC);
        }
        double[] q = prey();
        boolean on = preyOn();
        for (int i = units.size() - 1; i >= 0; i--) {
            Unit t = units.get(i);
            if (t.dead) { t.deadT += dt; if (t.deadT > (t.kind == U_SOLDIER ? 15 : 40)) units.remove(i); continue; }
            double dx = q[0] - t.e, dy = q[1] - t.n, dz = q[2] + q[3] * 0.4 - (t.u + (t.kind == U_SOLDIER ? 1.4 : 1.9)), d = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double range = t.kind == U_SOLDIER ? 160 : t.kind == U_APC ? 600 : 1300, sp = t.kind == U_SOLDIER ? 2.8 : t.kind == U_APC ? 9 : 7, turn = t.kind == U_SOLDIER ? 220 : 35;
            boolean los = on && d < range && los(t.e, t.n, t.u + 1.6, q[0], q[1], q[2] + q[3] * 0.4) && !smoked(t.e, t.n, t.u + 1.6, q[0], q[1], q[2] + q[3] * 0.4);
            double[] fq = new double[] { q[0], q[1], q[2], q[3], pvE, pvN, pvU }; double fd = d; boolean flos = los;
            t.selT -= dt;
            if (t.selT <= 0) { t.selT = 2; t.ftg = pickAsset(t, flos ? d : 1e9); }
            double[] ap = t.ftg != null ? assetPos(t.ftg) : null;
            if (ap == null) t.ftg = null;
            else {                                                               // palba na drony / věžičky / lasery
                double ad = Math.sqrt((ap[0] - t.e) * (ap[0] - t.e) + (ap[1] - t.n) * (ap[1] - t.n) + (ap[2] - t.u - 1.6) * (ap[2] - t.u - 1.6));
                if (los(t.e, t.n, t.u + 1.6, ap[0], ap[1], ap[2]) && !smoked(t.e, t.n, t.u + 1.6, ap[0], ap[1], ap[2])) { fq = new double[] { ap[0], ap[1], ap[2], 0, ap[4], ap[5], ap[6] }; fd = ad; flos = true; }
                else t.ftg = null;
            }
            double want = t.ftg != null ? Math.atan2(fq[0] - t.e, fq[1] - t.n) / D2R : Math.atan2(dx, dy) / D2R;
            double dh = ((want - t.hdg + 540) % 360) - 180;
            double v = 0;
            if (on && (!los || d > range * 0.7) && t.ftg == null) v = sp;         // přiblížit se na dostřel / do výhledu
            t.hdg = (t.hdg + clamp(dh, -turn * dt, turn * dt) + 360) % 360;
            if (v > 0) {
                double ne = t.e + Math.sin(t.hdg * D2R) * v * dt, nn = t.n + Math.cos(t.hdg * D2R) * v * dt, g = ground(ne, nn);
                if (hitsBuilding(ne, nn, g + 0.3, g + 2.5, t.kind == U_SOLDIER ? 0.35 : 2.2)) t.hdg = (t.hdg + (rnd.nextBoolean() ? 50 : -50) + 360) % 360;   // obejít budovu
                else { t.e = ne; t.n = nn; t.u = g; }
            }
            t.ph = (t.ph + v * dt / 0.7 * Math.PI) % (Math.PI * 2); t.amp += (Math.min(1, v / 2.2) - t.amp) * Math.min(1, dt * 5);
            if (t.burst > 0) {
                t.burstT += dt;
                double gap = t.kind == U_APC ? 0.25 : 0.1;
                while (t.burstT > gap && t.burst > 0) { t.burstT -= gap; t.burst--; enemyRound(t, fq, fd); }
            }
            t.fireT -= dt;
            if (flos && Math.abs(dh) < 8 && t.fireT <= 0) {
                if (t.kind == U_SOLDIER) { t.burst = 3; t.fireT = 1.8 + rnd.nextDouble() * 2.5; }
                else if (t.kind == U_APC) { t.burst = 5; t.fireT = 3.5 + rnd.nextDouble() * 2; }
                else { t.burst = 1; t.fireT = 7 + rnd.nextDouble() * 3; msg(String.format(Locale.US, "Tank střílí (%.0f m)%s", fd, t.ftg != null ? " na " + assetName(t.ftg).toLowerCase(Locale.ROOT) : "")); }
                t.burstT = 1;
            }
        }
    }
    /** Výstřel jednotky: pěchota 800 m/s ±0,8°, BVP 1000 m/s ±0,5°, tank 1200 m/s ±0,25°; míří s předstihem na pohyb cíle. */
    void enemyRound(Unit t, double[] q, double d) {
        boolean sol = t.kind == U_SOLDIER, tank = t.kind == U_TANK;
        double v = sol ? 800 : tank ? 1200 : 1000, sp = (sol ? 0.8 : tank ? 0.25 : 0.5) * D2R, tgo = d / v;
        double mh = sol ? 1.4 : tank ? 1.85 : 2.15, fwd = sol ? 0.7 : tank ? 6.0 : 3.3;
        double se = t.e + Math.sin(t.hdg * D2R) * fwd, sn = t.n + Math.cos(t.hdg * D2R) * fwd, su = t.u + mh;
        double ax = q[0] + q[4] * tgo - se, ay = q[1] + q[5] * tgo - sn, az = q[2] + q[3] * 0.4 + q[6] * tgo - su, al = Math.sqrt(ax * ax + ay * ay + az * az);
        if (al < 1) return;
        Shot s = new Shot(); s.gun = true; s.enemy = true; s.shell = tank; s.dmg = sol ? 25 : tank ? 100 : 45;
        s.e = se; s.n = sn; s.u = su;
        s.ve = ax / al * v + rnd.nextGaussian() * sp * v; s.vn = ay / al * v + rnd.nextGaussian() * sp * v; s.vu = az / al * v + rnd.nextGaussian() * sp * v;
        shots.add(s);
        if (audio != null && (!sol || rnd.nextInt(3) == 0)) audio.bang++;
    }
    // ------------------------------------------------------------ nepřítel útočí i na obranu (drony, věžičky, lasery, roje)
    /** Poloha prostředku obrany: {e, n, u, poloměr zásahu, ve, vn, vu}; null = už není. */
    double[] assetPos(Object o) {
        if (o instanceof Uav) { Uav a = (Uav) o; if (!uavs.contains(a)) return null; double v = a.kind == 0 ? 24 : 32; return new double[] { a.e, a.n, a.u, 1.6, Math.sin(a.yaw * D2R) * v, Math.cos(a.yaw * D2R) * v, 0 }; }
        if (o instanceof Def) { Def d = (Def) o; if (!defs.contains(d)) return null; return new double[] { d.e, d.n, d.u + 1.1, 1.1, 0, 0, 0 }; }
        if (o instanceof Ic) { Ic c = (Ic) o; if (!c.alive || !swarm.contains(c)) return null; return new double[] { c.e, c.n, c.u, 0.5, c.ve, c.vn, c.vu }; }
        return null;
    }
    String assetName(Object o) { return o instanceof Uav ? (((Uav) o).kind == 0 ? "Pozorovací dron" : "Bojový dron") : o instanceof Def ? (((Def) o).kind == 0 ? "Věžička" : "Laser") : "Dron roje"; }
    /** Zásah prostředku obrany; v nesmrtelnosti jen ubírá (i do mínusu), jinak při 0 zničen (dron roje znovu za 10 s). */
    void assetDamage(Object o, double dmg) {
        double hp;
        if (o instanceof Uav) hp = ((Uav) o).hp -= dmg; else if (o instanceof Def) hp = ((Def) o).hp -= dmg; else hp = ((Ic) o).hp -= dmg;
        double full = o instanceof Uav ? 100 : o instanceof Def ? (((Def) o).kind == 0 ? 300 : 200) : 30;
        if (immortal) { if (!(o instanceof Ic)) msg(String.format(Locale.US, "%s zasažen – %.0f %% (nesmrtelnost)", assetName(o), hp / full * 100)); return; }
        if (hp > 0) { if (!(o instanceof Ic)) msg(String.format(Locale.US, "%s zasažen – %.0f %%", assetName(o), hp / full * 100)); return; }
        double[] p0 = assetPos(o);
        if (p0 != null) { Boom b = new Boom(); b.e = p0[0]; b.n = p0[1]; b.u = Math.max(p0[2], ground(p0[0], p0[1])); b.size = o instanceof Ic ? 2.5 : 6; booms.add(b); if (audio != null) audio.bang++; }
        if (o instanceof Uav) { uavs.remove(o); if (((Uav) o).kind == 0) reconCam = false; msg(assetName(o) + " sestřelen"); }
        else if (o instanceof Def) { defs.remove(o); msg(assetName(o) + " zničen"); }
        else { Ic c = (Ic) o; c.alive = false; c.respawn = 10; c.tgt = null; }
    }
    /** Cíl palby jednotky mimo kořist: nejbližší prostředek obrany v dosahu (pěchota na drony do 500 m, BVP do 1200 m, tank jen pozemní). */
    Object pickAsset(Unit t, double preyD) {
        Object best = null; double bd = preyD * 0.9;
        double airR = t.kind == U_SOLDIER ? 500 : t.kind == U_APC ? 1200 : 0, gndR = t.kind == U_SOLDIER ? 200 : t.kind == U_APC ? 700 : 1400;
        for (Uav a : uavs) { double dd = Math.sqrt((a.e - t.e) * (a.e - t.e) + (a.n - t.n) * (a.n - t.n) + (a.u - t.u) * (a.u - t.u)); if (dd < airR && dd < bd) { bd = dd; best = a; } }
        for (Ic c : swarm) { if (!c.alive) continue; double dd = Math.hypot(c.e - t.e, c.n - t.n); if (dd < airR * 0.6 && dd < bd) { bd = dd; best = c; } }
        for (Def d : defs) { double dd = Math.hypot(d.e - t.e, d.n - t.n); if (dd < gndR && dd < bd) { bd = dd; best = d; } }
        return best;
    }

    /** Výhled mezi dvěma body (budovy). */
    boolean los(double ae, double an, double au, double be, double bn, double bu) {
        for (int k = 1; k < 10; k++) { double f = k / 10.0; if (hitsBuilding(ae + (be - ae) * f, an + (bn - an) * f, au + (bu - au) * f - 0.2, au + (bu - au) * f + 0.2, 0.2)) return false; }
        return true;
    }
    static double segPoint(double ae, double an, double au, double be, double bn, double bu, double pe, double pn, double pu) {
        double dx = be - ae, dy = bn - an, dz = bu - au, l2 = dx * dx + dy * dy + dz * dz;
        double k = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, ((pe - ae) * dx + (pn - an) * dy + (pu - au) * dz) / l2));
        double qe = ae + dx * k - pe, qn = an + dy * k - pn, qu = au + dz * k - pu;
        return Math.sqrt(qe * qe + qn * qn + qu * qu);
    }
    Unit hitUnit(double ae, double an, double au, double be, double bn, double bu, double extra) {
        for (Unit t : units) {
            if (t.dead) continue;
            double r = (t.kind == U_SOLDIER ? 0.5 : t.kind == U_APC ? 2.2 : 2.5) + extra, h = t.kind == U_SOLDIER ? 0.95 : 1.2;
            if (segPoint(ae, an, au, be, bn, bu, t.e, t.n, t.u + h) < r) return t;
        }
        return null;
    }
    void damageUnit(Unit t, double dmg, String how) {
        if (t.dead) return;
        if (t.kind != U_SOLDIER && dmg < 60) dmg *= 0.05;                        // pancíř: puška skoro nic
        t.hp -= dmg;
        if (t.hp <= 0) {
            t.dead = true; unitsKilled++;
            if (t.kind != U_SOLDIER) { Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u + 1.5; b.size = 10; booms.add(b); if (audio != null) audio.bang++; }
            if (t.patrol) trainKills[t.kind == U_SOLDIER ? 6 : 5]++;
            msg((t.kind == U_SOLDIER ? "Voják vyřazen " : t.kind == U_TANK ? "Tank zničen " : "BVP zničeno ") + how + String.format(Locale.US, " (vyřazeno %d)", unitsKilled));
        }
    }
    void splash(double se, double sn, double su, double r, double dmg, Unit except) {
        for (Unit t : units) {
            if (t.dead || t == except) continue;
            double dd = Math.sqrt((t.e - se) * (t.e - se) + (t.n - sn) * (t.n - sn) + (t.u + 1 - su) * (t.u + 1 - su));
            if (dd < r) damageUnit(t, dmg * (1 - dd / r), "výbuchem");
        }
    }
    void drawUnits(Canvas c) {
        if (units.isEmpty()) return;
        double[] l = sunVec();
        for (Unit t : units) {
            double dd = Math.hypot(t.e - cx, t.n - cy);
            if (t.spotted && !t.dead && dd > 300 && proj(t.e, t.n, t.u + 4, pt)) {      // nalezeno pozorovacím dronem: žlutý kosočtverec i z dálky
                float r = 6 * d; p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFFD600);
                pth.reset(); pth.moveTo(pt[0], pt[1] - r); pth.lineTo(pt[0] + r, pt[1]); pth.lineTo(pt[0], pt[1] + r); pth.lineTo(pt[0] - r, pt[1]); pth.close(); c.drawPath(pth, p);
                p.setStyle(Paint.Style.FILL); txt.setTextSize(10 * d);
                c.drawText(String.format(Locale.US, "%s %.0f m", t.kind == U_SOLDIER ? "pěchota" : t.kind == U_TANK ? "tank" : "BVP", Math.hypot(t.e - prey()[0], t.n - prey()[1])), pt[0] + r + 2 * d, pt[1] + 3 * d, txt);
            }
            if (dd > 2500) continue;
            if (t.kind == U_SOLDIER) {
                if (t.dead) Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.soldier(0, 0), t.e, t.n, t.u + 0.15, t.hdg, -88, 0, 1, l[0], l[1], l[2]);
                else Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.soldier(t.ph, t.amp), t.e, t.n, t.u, t.hdg, 0, 0, 1, l[0], l[1], l[2]);
            } else {
                Model3D.Mesh m = t.kind == U_TANK ? (t.dead ? Model3D.M_TANK_WRECK : Model3D.M_TANK) : (t.dead ? Model3D.M_APC_WRECK : Model3D.M_APC);
                Model3D.draw(c, p, pth, projector, cx, cy, cz, m, t.e, t.n, t.u, t.hdg, 0, 0, 1, l[0], l[1], l[2]);
                if (t.dead && t.deadT < 30 && proj(t.e, t.n, t.u + 3 + t.deadT * 0.3, pt)) { p.setStyle(Paint.Style.FILL); p.setColor(0x66333333); c.drawCircle(pt[0], pt[1], (float) (F * (2 + t.deadT * 0.15) / Math.max(5, dd)), p); }   // dým z vraku
            }
            if (!t.dead && dd > 60 && proj(t.e, t.n, t.u + (t.kind == U_SOLDIER ? 2.2 : 3.6), pt)) {          // značka nepřítele na dálku
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xCCFF5252);
                float r = 4 * d; c.drawRect(pt[0] - r, pt[1] - r, pt[0] + r, pt[1] + r, p); p.setStyle(Paint.Style.FILL);
            }
        }
    }

    // ============================================================ obrana a taktika přežití: věžička, laser, roje dronů, rušička, dýmovnice (jen v simulaci)
    static final class Def { int kind; double e, n, u, yaw, pitch, fireT, dwell, need, hp; Object tgt; }      // kind 0 věžička, 1 laser
    static final class Ic { int role; double e, n, u, ve, vn, vu, ph, respawn, chaseT, hp = 30; Object tgt; boolean alive = true; }   // role 0 interceptor (vzduch), 1 úderný (zem)
    static final class Smoke { double e, n, u, t; }
    final List<Def> defs = new ArrayList<Def>();
    final List<Ic> swarm = new ArrayList<Ic>();
    final List<Smoke> smokes = new ArrayList<Smoke>();
    public boolean jammer;
    public int defKills;

    /** Postaví věžičku (0) nebo laser (1) 3 m vpravo od chráněného (operátor / prostředek). */
    public void defPlace(int kind) {
        double[] q = prey(); double a = (preyIsFig() ? figYaw : yaw) + 90;
        Def d = new Def(); d.kind = kind; d.hp = kind == 0 ? 300 : 200; d.e = q[0] + Math.sin(a * D2R) * 3; d.n = q[1] + Math.cos(a * D2R) * 3;
        double g = walkerAt(d.e, d.n, q[2] + 0.3); d.u = Double.isNaN(g) ? ground(d.e, d.n) : g; d.yaw = preyIsFig() ? figYaw : yaw;
        defs.add(d);
        msg(kind == 0 ? "Věžička s kanónem postavena – sama střílí na drony, střely i pěchotu (1,5 km)" : "Laser postaven – pálí na vzdušné cíle do 3 km a na pěchotu do 1 km");
    }
    public void defClear() { defs.clear(); msg("Věžičky a lasery odstraněny"); }
    public int defCount(int kind) { int k = 0; for (Def d : defs) if (d.kind == kind) k++; return k; }
    public int swarmCount(int role) { int k = 0; for (Ic c : swarm) if (c.role == role) k++; return k; }
    /** Roj: 6 dronů kolem chráněného; role 0 = interceptory na vzdušné cíle, 1 = úderný roj na pěchotu a techniku. */
    public void setSwarm(int role, boolean on) {
        for (int i = swarm.size() - 1; i >= 0; i--) if (swarm.get(i).role == role) swarm.remove(i);
        if (on) { double[] q = prey(); for (int k = 0; k < 6; k++) { Ic c = new Ic(); c.role = role; c.ph = k * Math.PI / 3; c.e = q[0]; c.n = q[1]; c.u = q[2] + 2; swarm.add(c); } }
        msg(on ? (role == 0 ? "Roj 6 interceptorů – chytá šáhidy, střely a FPV" : "Úderný roj 6 dronů – útočí na pěchotu a techniku") : "Roj odvolán");
    }
    public void setJammer(boolean on) { jammer = on; msg(on ? "Rušička zapnuta – FPV do 800 m ztratí spojení, šáhidům se v 1,5 km zmate navigace" : "Rušička vypnuta"); }
    public void throwSmoke() {
        double[] q = prey(); double a = preyIsFig() ? figYaw : yaw;
        for (int k = 0; k < 3; k++) { Smoke m = new Smoke(); double o = (k - 1) * 8; m.e = q[0] + Math.sin((a + 90) * D2R) * o + Math.sin(a * D2R) * 6; m.n = q[1] + Math.cos((a + 90) * D2R) * o + Math.cos(a * D2R) * 6; m.u = ground(m.e, m.n); smokes.add(m); }
        msg("Dýmovnice – clona 40 s: pěchota a technika přes ni nevidí, FPV ztratí cíl");
    }
    double smokeR(Smoke m) { return Math.min(14, 3 + m.t * 3); }
    /** Prochází úsečka dýmem? */
    boolean smoked(double ae, double an, double au, double be, double bn, double bu) {
        for (Smoke m : smokes) { if (m.t > 40) continue; double r = smokeR(m); if (segPoint(ae, an, au, be, bn, bu, m.e, m.n, m.u + r * 0.4) < r) return true; }
        return false;
    }
    boolean inSmoke(double pe, double pn) { for (Smoke m : smokes) if (m.t < 40 && Math.hypot(pe - m.e, pn - m.n) < smokeR(m)) return true; return false; }

    Threat nearThreat(double pe, double pn, double pu, double range, Object skip) {
        Threat best = null; double bd = range;
        for (Threat t : threats) {
            if (t == skip) continue;
            double dd = Math.sqrt((t.e - pe) * (t.e - pe) + (t.n - pn) * (t.n - pn) + (t.u - pu) * (t.u - pu));
            if (dd < bd && los(pe, pn, pu, t.e, t.n, t.u)) { bd = dd; best = t; }
        }
        return best;
    }
    Unit nearUnit(double pe, double pn, double pu, double range, boolean infOnly) {
        Unit best = null; double bd = range;
        for (Unit t : units) {
            if (t.dead || infOnly && t.kind != U_SOLDIER) continue;
            double dd = Math.hypot(t.e - pe, t.n - pn);
            if (dd < bd && los(pe, pn, pu, t.e, t.n, t.u + 1)) { bd = dd; best = t; }
        }
        return best;
    }
    double[] tgtPos(Object o) {
        if (o instanceof Threat) { Threat t = (Threat) o; return new double[] { t.e, t.n, t.u, t.v * Math.cos(t.pitch * D2R) * Math.sin(t.hdg * D2R), t.v * Math.cos(t.pitch * D2R) * Math.cos(t.hdg * D2R), t.v * Math.sin(t.pitch * D2R) }; }
        Unit t = (Unit) o; double v = t.amp * (t.kind == U_SOLDIER ? 2.8 : 7);
        return new double[] { t.e, t.n, t.u + (t.kind == U_SOLDIER ? 1.0 : 1.3), v * Math.sin(t.hdg * D2R), v * Math.cos(t.hdg * D2R), 0 };
    }
    boolean tgtAlive(Object o) { return o instanceof Threat ? threats.contains(o) : o instanceof Unit && !((Unit) o).dead && units.contains(o); }

    void stepDefense(double dt) {
        figWpnT -= dt; figJavT -= dt; figPvoT -= dt; figAutoT -= dt;
        if (fig && figAuto && figAutoT <= 0 && !camMode(mode) && mode != FREE) {      // operátor se brání sám
            figAutoT = 0.5;
            boolean wasCtl = figCtl; figCtl = false;
            double sol = 1e18, veh = 1e18, air = 1e18;
            for (Unit t : units) if (!t.dead) { double dd = Math.hypot(t.e - figE, t.n - figN); if (!los(figE, figN, figU + 1.5, t.e, t.n, t.u + 1)) continue; if (t.kind == U_SOLDIER) sol = Math.min(sol, dd); else veh = Math.min(veh, dd); }
            for (Threat t : threats) air = Math.min(air, Math.sqrt((t.e - figE) * (t.e - figE) + (t.n - figN) * (t.n - figN) + (t.u - figU) * (t.u - figU)));
            if (air < 300 && figBurst == 0) figFire(0);                          // FPV blízko: puškou
            else if (air < 4000 && figPvoT <= 0) { figFire(2); figPvoT = 4; }
            else if (veh < 2000 && figJavT <= 0) { figFire(1); figJavT = 6; }
            else if (sol < 350 && figBurst == 0) figFire(0);
            figCtl = wasCtl;
        }
        for (int i = smokes.size() - 1; i >= 0; i--) { Smoke m = smokes.get(i); m.t += dt; if (m.t > 45) smokes.remove(i); }
        double[] q = prey();
        // rušička: FPV ztratí spojení (pád), šáhidům se posune cíl
        if (jammer) for (Threat t : threats) {
            double dd = Math.hypot(t.e - q[0], t.n - q[1]);
            if (t.kind == K_FPV && dd < 800 && t.life > 0) { t.life = 0; t.hunt = false; msg("FPV dron ztratil spojení (rušička) – padá"); }
            else if (t.kind == K_SHAHED && dd < 1500 && !t.jam) { t.jam = true; double a = rnd.nextDouble() * 2 * Math.PI, r = 250 + rnd.nextDouble() * 300; t.oE += Math.sin(a) * r; t.oN += Math.cos(a) * r; }
        }
        // FPV v dýmu ztratí cíl
        for (Threat t : threats) if (t.kind == K_FPV && t.hunt && inSmoke(q[0], q[1]) && Math.hypot(t.e - q[0], t.n - q[1]) > 40) { t.hunt = false; fpvWaypoint(t); }
        for (Def d : defs) {
            double pu = d.u + (d.kind == 0 ? 1.25 : 1.3);
            if (d.tgt != null && !tgtAlive(d.tgt)) { d.tgt = null; d.dwell = 0; }
            if (d.tgt == null) {
                Object t = nearThreat(d.e, d.n, pu, d.kind == 0 ? 1500 : 3000, null);
                if (t == null) t = nearUnit(d.e, d.n, pu, d.kind == 0 ? 1200 : 1000, d.kind == 1);
                d.tgt = t; d.dwell = 0;
                d.need = t instanceof Threat ? (((Threat) t).kind == K_FPV ? 1.0 : ((Threat) t).cruise ? 3.5 : 2.5) : 1.5;
            }
            if (d.tgt == null) continue;
            double[] tp = tgtPos(d.tgt);
            double dx = tp[0] - d.e, dy = tp[1] - d.n, dz = tp[2] - pu, dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (d.kind == 0) { double tgo = dd / 1100; dx += tp[3] * tgo; dy += tp[4] * tgo; dz += tp[5] * tgo + 0.5 * G * tgo * tgo; }
            double wy = Math.atan2(dx, dy) / D2R, wp = Math.atan2(dz, Math.hypot(dx, dy)) / D2R, sl = (d.kind == 0 ? 150 : 90) * dt;
            double ey = ((wy - d.yaw + 540) % 360) - 180, ep = wp - d.pitch;
            d.yaw = (d.yaw + clamp(ey, -sl, sl) + 360) % 360; d.pitch += clamp(ep, -sl, sl);
            boolean on = Math.abs(ey) < 2 && Math.abs(ep) < 2;
            if (d.kind == 0) {                                                       // kanón: 20 ran/s, stopovky
                d.fireT -= dt;
                while (on && d.fireT <= 0) {
                    d.fireT += 0.05;
                    double cp = Math.cos(d.pitch * D2R), ux = cp * Math.sin(d.yaw * D2R), uy = cp * Math.cos(d.yaw * D2R), uz = Math.sin(d.pitch * D2R), v = 1100, sp = 0.3 * D2R * v;
                    Shot s = new Shot(); s.gun = true; s.dmg = 60; s.e = d.e + ux * 2.3; s.n = d.n + uy * 2.3; s.u = pu + uz * 2.3;
                    s.ve = ux * v + rnd.nextGaussian() * sp; s.vn = uy * v + rnd.nextGaussian() * sp; s.vu = uz * v + rnd.nextGaussian() * sp;
                    shots.add(s);
                    if (audio != null && rnd.nextInt(4) == 0) audio.bang++;
                }
                if (!on) d.fireT = Math.max(d.fireT, 0);
            } else if (on) {                                                         // laser: ohřev cíle, po době působení zničen
                d.dwell += dt;
                if (d.dwell >= d.need) {
                    defKills++;
                    if (d.tgt instanceof Threat) killThreat((Threat) d.tgt, "laserem"); else damageUnit((Unit) d.tgt, 500, "laserem");
                    d.tgt = null; d.dwell = 0;
                }
            }
        }
        for (Ic c : swarm) {
            if (!c.alive) { c.respawn -= dt; if (c.respawn <= 0) { c.alive = true; c.hp = 30; c.e = q[0]; c.n = q[1]; c.u = q[2] + 2; c.ve = c.vn = c.vu = 0; c.tgt = null; } continue; }
            if (c.tgt != null && (!tgtAlive(c.tgt) || c.chaseT > 45)) c.tgt = null;
            if (c.tgt == null) {
                c.chaseT = 0;
                if (c.role == 0) { Threat t = nearThreat(c.e, c.n, c.u, 3000, null); boolean taken = false; for (Ic o : swarm) if (o != c && o.tgt == t) taken = true; if (t != null && (!taken || t.cruise)) c.tgt = t; }
                else { Unit best = null; double bd = 1e18; for (Unit t : units) { if (t.dead) continue; int n2 = 0; for (Ic o : swarm) if (o.tgt == t) n2++; double dd = Math.hypot(t.e - c.e, t.n - c.n); if (dd < (t.spotted ? 4000 : 1500) && dd < bd && n2 < (t.kind == U_SOLDIER ? 1 : 3)) { bd = dd; best = t; } } c.tgt = best; }
            }
            double ax, ay, az, vmax;
            if (c.tgt != null) {
                c.chaseT += dt;
                double[] tp = tgtPos(c.tgt);
                double dx = tp[0] - c.e, dy = tp[1] - c.n, dz = tp[2] - c.u, dd = Math.sqrt(dx * dx + dy * dy + dz * dz), tgo = dd / 55;
                if (dd < (c.role == 0 ? 3 : 2.2)) {                                  // zásah: obranný dron se obětuje
                    c.alive = false; c.respawn = 6; c.tgt = null; defKills++;
                    Boom b = new Boom(); b.e = c.e; b.n = c.n; b.u = c.u; b.size = 3; booms.add(b); if (audio != null) audio.bang++;
                    if (c.role == 0) { Threat t = nearThreat(c.e, c.n, c.u, 6, null); if (t != null) killThreat(t, "interceptorem"); }
                    else { Unit u2 = null; double bd = 4; for (Unit t : units) { if (t.dead) continue; double d2 = Math.hypot(t.e - c.e, t.n - c.n); if (d2 < bd) { bd = d2; u2 = t; } } if (u2 != null) damageUnit(u2, u2.kind == U_SOLDIER ? 200 : 260, "úderným dronem"); splash(c.e, c.n, c.u, 5, 120, u2); }
                    continue;
                }
                ax = dx + tp[3] * tgo; ay = dy + tp[4] * tgo; az = dz + tp[5] * tgo; vmax = c.role == 0 ? 60 : 35;
            } else {                                                                 // hlídka: kroužit nad chráněným
                c.ph += dt * 0.6;
                ax = q[0] + Math.cos(c.ph) * 7 - c.e; ay = q[1] + Math.sin(c.ph) * 7 - c.n; az = q[2] + 8 + Math.sin(c.ph * 2) - c.u; vmax = 8;
            }
            double al = Math.sqrt(ax * ax + ay * ay + az * az);
            if (al > 1e-3) { double vt = Math.min(vmax, al * 1.5); c.ve += (ax / al * vt - c.ve) * Math.min(1, dt * 3); c.vn += (ay / al * vt - c.vn) * Math.min(1, dt * 3); c.vu += (az / al * vt - c.vu) * Math.min(1, dt * 3); }
            c.e += c.ve * dt; c.n += c.vn * dt; c.u += c.vu * dt;
            double g = ground(c.e, c.n); if (c.u < g + 0.5 && c.tgt == null) c.u = g + 0.5;
        }
    }
    void drawDefs(Canvas c) {
        double[] l = sunVec();
        for (Def d : defs) {
            if (Math.hypot(d.e - cx, d.n - cy) > 3000) continue;
            Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.M_TURRET_BASE, d.e, d.n, d.u, d.yaw, 0, 0, 1, l[0], l[1], l[2]);
            Model3D.draw(c, p, pth, projector, cx, cy, cz, d.kind == 0 ? Model3D.M_TURRET_HEAD : Model3D.M_LASER_HEAD, d.e, d.n, d.u + (d.kind == 0 ? 1.25 : 1.3), d.yaw, d.pitch, 0, 1, l[0], l[1], l[2]);
            if (d.kind == 1 && d.tgt != null && d.dwell > 0 && proj(d.e, d.n, d.u + 1.3, pt)) {          // paprsek a žhnoucí bod
                float ax = pt[0], ay = pt[1]; double[] tp = tgtPos(d.tgt);
                if (proj(tp[0], tp[1], tp[2], pt)) {
                    p.setStyle(Paint.Style.STROKE); p.setStrokeCap(Paint.Cap.ROUND);
                    p.setStrokeWidth(5 * d0()); p.setColor(0x55FF1744); c.drawLine(ax, ay, pt[0], pt[1], p);
                    p.setStrokeWidth(1.6f * d0()); p.setColor(0xFFFFCDD2); c.drawLine(ax, ay, pt[0], pt[1], p);
                    p.setStyle(Paint.Style.FILL); p.setColor(0xCCFFEB3B); c.drawCircle(pt[0], pt[1], (float) (3 + 6 * d.dwell / d.need) * d0(), p);
                }
            }
        }
        for (Ic q : swarm) {
            if (!q.alive) continue;
            double yw = Math.atan2(q.ve, q.vn) / D2R;
            Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.M_INTERCEPTOR, q.e, q.n, q.u, yw, 0, 0, 1, l[0], l[1], l[2]);
            if (Math.hypot(q.e - cx, q.n - cy) > 40 && proj(q.e, q.n, q.u, pt)) { p.setStyle(Paint.Style.FILL); p.setColor(q.role == 0 ? 0xFF4FC3F7 : 0xFF69F0AE); c.drawCircle(pt[0], pt[1], 2.5f * d0(), p); }
        }
        for (Smoke m : smokes) {
            float a = (float) Math.max(0, Math.min(1, (45 - m.t) / 8));
            double r = smokeR(m);
            for (int k = 0; k < 3; k++) {
                if (!proj(m.e, m.n, m.u + r * (0.3 + k * 0.35), pt)) continue;
                float x0 = pt[0], y0 = pt[1];
                if (!proj(m.e, m.n, m.u + r * (0.3 + k * 0.35) + r, pt)) continue;
                p.setStyle(Paint.Style.FILL); p.setColor(((int) (0x88 * a) << 24) | 0xB0B6BA); c.drawCircle(x0, y0, Math.abs(pt[1] - y0) * (1.1f - k * 0.2f), p);
            }
        }
    }
    float d0() { return d; }

    // ============================================================ bezpilotní letouny obrany: pozorovací (hledá cíle) a bojový (krouží a útočí)
    static final class Uav { int kind; double e, n, u, yaw, roll, ph, fireT, rktT, breakT, scanT, hp = 100; Object tgt; }   // kind 0 pozorovací, 1 bojový
    final List<Uav> uavs = new ArrayList<Uav>();
    public boolean reconCam;
    double uavHp(int kind) { for (Uav a : uavs) if (a.kind == kind) return a.hp; return 0; }
    public int uavCount(int kind) { int k = 0; for (Uav a : uavs) if (a.kind == kind) k++; return k; }
    public void setUav(int kind, boolean on) {
        for (int i = uavs.size() - 1; i >= 0; i--) if (uavs.get(i).kind == kind) uavs.remove(i);
        if (on) { double[] q = prey(); Uav a = new Uav(); a.kind = kind; a.e = q[0]; a.n = q[1]; a.u = ground(q[0], q[1]) + 30; a.yaw = yaw; uavs.add(a); }
        if (!on && kind == 0) reconCam = false;
        msg(on ? (kind == 0 ? "Pozorovací dron vzlétl – krouží 120 m nad okolím (poloměr 350 m) a hledá cíle do 1,5 km" : "Bojový dron vzlétl – krouží nad tebou a útočí kanónem a raketami na nepřítele")
                : (kind == 0 ? "Pozorovací dron přistál" : "Bojový dron přistál"));
    }
    boolean isSpotted(Object o) { return o instanceof Unit ? ((Unit) o).spotted : o instanceof Threat && ((Threat) o).spotted; }
    void stepUavs(double dt) {
        if (uavs.isEmpty()) return;
        double[] q = prey();
        for (Uav a : uavs) {
            double ce = q[0], cn = q[1], R = a.kind == 0 ? 350 : 140, alt = a.kind == 0 ? 120 : 60, v = a.kind == 0 ? 24 : 32;
            double wantE, wantN, wantU;
            if (a.kind == 1 && a.tgt != null && !tgtAlive(a.tgt)) a.tgt = null;
            if (a.kind == 1 && a.tgt == null) {                                     // bojový: nejbližší nepřítel (pozorovací dron prodlužuje dosah na 3 km)
                double bd = 1e18;
                for (Unit t : units) { if (t.dead) continue; double dd = Math.hypot(t.e - ce, t.n - cn); if (dd < (t.spotted ? 3000 : 1500) && dd < bd) { bd = dd; a.tgt = t; } }
                for (Threat t : threats) { if (t.kind == K_CRUISE) continue; double dd = Math.hypot(t.e - ce, t.n - cn); if (dd < (t.spotted ? 3000 : 1200) && dd < bd && t.u - ground(t.e, t.n) < 400) { bd = dd; a.tgt = t; } }
            }
            if (a.kind == 1 && a.tgt != null) {
                double[] tp = tgtPos(a.tgt);
                double dx = tp[0] - a.e, dy = tp[1] - a.n, hd = Math.hypot(dx, dy), dz = tp[2] - a.u, dd = Math.sqrt(hd * hd + dz * dz);
                a.breakT -= dt;
                if (a.breakT > 0) { wantE = a.e + Math.sin((a.yaw) * D2R) * 200; wantN = a.n + Math.cos(a.yaw * D2R) * 200; wantU = ground(a.e, a.n) + alt; }   // odlet po náletu
                else {
                    wantE = tp[0]; wantN = tp[1]; wantU = Math.max(ground(a.e, a.n) + 25, tp[2] + Math.min(alt, hd * 0.12)); v = 40;
                    double ax = dx, ay = dy, az = dz;
                    if (dd < 700 && (dx * Math.sin(a.yaw * D2R) + dy * Math.cos(a.yaw * D2R)) / Math.max(1, hd) > 0.94) {   // na cíli: palba
                        double tgo = dd / 1000; ax += tp[3] * tgo; ay += tp[4] * tgo; az += tp[5] * tgo + 0.5 * G * tgo * tgo;
                        double al = Math.sqrt(ax * ax + ay * ay + az * az);
                        a.fireT -= dt;
                        while (a.fireT <= 0) {
                            a.fireT += 0.1;
                            Shot s = new Shot(); s.gun = true; s.dmg = 60; s.e = a.e; s.n = a.n; s.u = a.u - 0.2; double sp = 0.4 * D2R * 1000;
                            s.ve = ax / al * 1000 + rnd.nextGaussian() * sp; s.vn = ay / al * 1000 + rnd.nextGaussian() * sp; s.vu = az / al * 1000 + rnd.nextGaussian() * sp;
                            shots.add(s);
                        }
                        a.rktT -= dt;
                        if (a.rktT <= 0 && a.tgt instanceof Unit && ((Unit) a.tgt).kind != U_SOLDIER) {     // na techniku raketa
                            a.rktT = 3;
                            Shot s = new Shot(); s.e = a.e; s.n = a.n; s.u = a.u - 0.3; s.v0 = 60; s.ve = ax / al * 60; s.vn = ay / al * 60; s.vu = az / al * 60;
                            shots.add(s); if (audio != null) audio.bang++;
                        }
                    } else a.fireT = 0;
                    if (dd < 120) { a.breakT = 5; }                                  // přelet nad cílem a nový nálet
                }
            } else {                                                                 // kroužení nad chráněným
                a.ph += v / R * dt;
                wantE = ce + Math.cos(a.ph) * R; wantN = cn + Math.sin(a.ph) * R; wantU = ground(ce, cn) + alt;
            }
            double want = Math.atan2(wantE - a.e, wantN - a.n) / D2R, dh = ((want - a.yaw + 540) % 360) - 180, rate = clamp(dh * 1.5, -40, 40);
            a.yaw = (a.yaw + rate * dt + 360) % 360; a.roll = clamp(rate * 0.9, -40, 40);
            a.e += Math.sin(a.yaw * D2R) * v * dt; a.n += Math.cos(a.yaw * D2R) * v * dt;
            a.u += clamp(wantU - a.u, -6 * dt, 5 * dt); a.u = Math.max(a.u, ground(a.e, a.n) + 15);
            if (a.kind == 0) {                                                       // pozorování: senzory do 1,5 km
                a.scanT -= dt;
                if (a.scanT <= 0) {
                    a.scanT = 1;
                    int ns = 0, nv = 0, na = 0;
                    for (Unit t : units) { if (t.dead || t.spotted) continue; if (Math.hypot(t.e - a.e, t.n - a.n) < 1500 && los(a.e, a.n, a.u, t.e, t.n, t.u + 1)) { t.spotted = true; if (t.kind == U_SOLDIER) ns++; else nv++; } }
                    for (Threat t : threats) { if (t.spotted) continue; if (Math.sqrt((t.e - a.e) * (t.e - a.e) + (t.n - a.n) * (t.n - a.n) + (t.u - a.u) * (t.u - a.u)) < 2500) { t.spotted = true; na++; } }
                    if (ns + nv + na > 0) { spotted += ns + nv + na; msg("Pozorovací dron: nové cíle – " + (ns > 0 ? ns + "× pěchota " : "") + (nv > 0 ? nv + "× technika " : "") + (na > 0 ? na + "× ve vzduchu" : "")); if (audio != null) audio.bang++; }
                }
            }
        }
    }
    void drawUavs(Canvas c) {
        double[] l = sunVec();
        for (Uav a : uavs) {
            Model3D.draw(c, p, pth, projector, cx, cy, cz, a.kind == 0 ? Model3D.M_UAV : Model3D.M_UAV_ARMED, a.e, a.n, a.u, a.yaw, 0, a.roll, 1, l[0], l[1], l[2]);
            double dd = Math.sqrt((a.e - cx) * (a.e - cx) + (a.n - cy) * (a.n - cy) + (a.u - cz) * (a.u - cz));
            if (dd > 60 && proj(a.e, a.n, a.u, pt)) {
                p.setStyle(Paint.Style.FILL); p.setColor(a.kind == 0 ? 0xFF80DEEA : 0xFF81C784); c.drawCircle(pt[0], pt[1], 3 * d, p);
                txt.setTextSize(10 * d); c.drawText(a.kind == 0 ? "pozorovací" : "bojový", pt[0] + 5 * d, pt[1] - 4 * d, txt);
            }
        }
    }
    /** Kamera pozorovacího dronu: z dronu na nejbližší nalezený cíl, jinak šikmo dolů ve směru letu. */
    boolean reconCamera() {
        if (!reconCam) return false;
        Uav a = null; for (Uav q : uavs) if (q.kind == 0) a = q;
        if (a == null) { reconCam = false; return false; }
        cx = a.e; cy = a.n; cz = a.u - 0.3;
        Object best = null; double bd = 1e18;
        for (Unit t : units) if (!t.dead && t.spotted) { double dd = Math.hypot(t.e - a.e, t.n - a.n); if (dd < bd) { bd = dd; best = t; } }
        if (best != null) { double[] tp = tgtPos(best); lookAt(tp[0], tp[1], tp[2]); }
        else lookAt(a.e + Math.sin(a.yaw * D2R) * 150, a.n + Math.cos(a.yaw * D2R) * 150, ground(a.e, a.n));
        return true;
    }

    // ============================================================ zbraně operátora: puška, Javelin, PVO z ramene (neomezeně)
    int figBurst; double figBurstT;
    /** w: 0 puška (dávka 5 ran), 1 Javelin (na techniku / pěchotu, útok shora), 2 PVO (naváděná raketa na vzdušný cíl). */
    public void figFire(int w) {
        if (!fig) { msg("Operátor tu není – je u dronu, robota, RC auta a RC modelů"); return; }
        if (!figCtl) {                                                           // neřídíš ho: otočí se k nejbližšímu vhodnému cíli sám
            double[] tp = null; double bd = 1e18;
            if (w == 2) { for (Threat t : threats) { double dd = Math.hypot(t.e - figE, t.n - figN); if (dd < 6000 && dd < bd) { bd = dd; tp = new double[] { t.e, t.n }; } } }
            else for (Unit t : units) { if (t.dead || w == 0 && t.kind != U_SOLDIER && bd < 1e17) continue; double dd = Math.hypot(t.e - figE, t.n - figN) - (w == 1 && t.kind != U_SOLDIER ? 1000 : 0); if (dd < bd && dd < (w == 0 ? 500 : 2500)) { bd = dd; tp = new double[] { t.e, t.n }; } }
            if (tp == null && w == 0) for (Threat t : threats) { double dd = Math.hypot(t.e - figE, t.n - figN); if (dd < 400 && dd < bd) { bd = dd; tp = new double[] { t.e, t.n }; } }
            if (tp != null) figYaw = (Math.atan2(tp[0] - figE, tp[1] - figN) / D2R + 360) % 360;
        }
        figWpn = w == 0 ? 1 : 2; figWpnT = 3;
        if (w == 0) { figBurst += 5; return; }
        double se = figE + Math.sin(figYaw * D2R) * 0.3, sn = figN + Math.cos(figYaw * D2R) * 0.3, su = figU + 1.65;
        if (w == 1) {
            Unit best = null; double bd = 2500, bs = -1;
            for (Unit t : units) {
                if (t.dead) continue;
                double dx = t.e - figE, dy = t.n - figN, dd = Math.hypot(dx, dy);
                if (dd < 30 || dd > bd + 400) continue;
                double cs = (dx * Math.sin(figYaw * D2R) + dy * Math.cos(figYaw * D2R)) / dd;
                if (cs < 0.8) continue;                                              // zaměřovač ±37°
                double score = (t.kind == U_SOLDIER ? 0 : 1000) - dd;                // přednost technika
                if (score > bs) { bs = score; best = t; bd = dd; }
            }
            if (best == null) { msg("Javelin: žádný cíl v zaměřovači (pozemní jednotka 30–2500 m před tebou)"); return; }
            Shot s = new Shot(); s.jav = true; s.ut = best; s.ue = best.e; s.un = best.n; s.uu = best.u;
            s.e = se; s.n = sn; s.u = su; double c0 = Math.cos(35 * D2R);
            s.ve = Math.sin(figYaw * D2R) * 25 * c0; s.vn = Math.cos(figYaw * D2R) * 25 * c0; s.vu = 25 * Math.sin(35 * D2R); s.v0 = 25;
            shots.add(s); if (audio != null) audio.bang++;
            msg(String.format(Locale.US, "Javelin odpálen na %s %.0f m (útok shora)", best.kind == U_TANK ? "tank" : best.kind == U_APC ? "BVP" : "pěchotu", bd));
            return;
        }
        Threat best = null; double bd = 6000;
        for (Threat t : threats) {
            double dx = t.e - figE, dy = t.n - figN, dz = t.u - su, dd = Math.sqrt(dx * dx + dy * dy + dz * dz), hd = Math.hypot(dx, dy);
            if (dd > bd || hd < 1) continue;
            if ((dx * Math.sin(figYaw * D2R) + dy * Math.cos(figYaw * D2R)) / hd < 0.6) continue;   // zaměřovač ±53° (výška libovolná)
            best = t; bd = dd;
        }
        if (best == null) { msg(threats.isEmpty() ? "PVO: ve vzduchu nic není" : "PVO: žádný vzdušný cíl před tebou (do 6 km) – otoč se k němu"); return; }
        double dx = best.e - se, dy = best.n - sn, dz = best.u - su, dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
        Shot s = new Shot(); s.guided = true; s.manpad = true; s.tgt = best;
        s.e = se; s.n = sn; s.u = su; s.v0 = 60; s.ve = dx / dd * 60; s.vn = dy / dd * 60; s.vu = dz / dd * 60;
        shots.add(s); if (audio != null) audio.bang++;
        msg(String.format(Locale.US, "PVO raketa na %s %.1f km", best.name4(), dd / 1000));
    }
    /** Jedna rána z pušky: 900 m/s, míří na nejbližší cíl v ±30° (pěchota, technika, dron), jinak rovně. */
    void figRound() {
        double se = figE + Math.sin(figYaw * D2R) * 0.45, sn = figN + Math.cos(figYaw * D2R) * 0.45, su = figU + 1.45, v = 900;
        double ax = Math.sin(figYaw * D2R), ay = Math.cos(figYaw * D2R), az = 0, bd = 500;
        for (Unit t : units) {
            if (t.dead) continue;
            double dx = t.e - se, dy = t.n - sn, dz = t.u + (t.kind == U_SOLDIER ? 1.0 : 1.3) - su, hd = Math.hypot(dx, dy), dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (dd > bd || hd < 1 || (dx * Math.sin(figYaw * D2R) + dy * Math.cos(figYaw * D2R)) / hd < 0.87) continue;
            ax = dx / dd; ay = dy / dd; az = dz / dd; bd = dd;
        }
        for (Threat t : threats) {
            double dx = t.e - se, dy = t.n - sn, dz = t.u - su, hd = Math.hypot(dx, dy), dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (dd > Math.min(bd, 400) || hd < 1 || (dx * Math.sin(figYaw * D2R) + dy * Math.cos(figYaw * D2R)) / hd < 0.87) continue;
            ax = dx / dd; ay = dy / dd; az = dz / dd; bd = dd;
        }
        Shot s = new Shot(); s.gun = true; s.dmg = 35; s.e = se; s.n = sn; s.u = su;
        double sp = 0.35 * D2R * v;
        s.ve = ax * v + rnd.nextGaussian() * sp; s.vn = ay * v + rnd.nextGaussian() * sp; s.vu = az * v + rnd.nextGaussian() * sp;
        shots.add(s);
        if (audio != null && figBurst % 2 == 0) audio.bang++;
    }
    /** Javelin: měkký start, stoupání, pak střemhlav na cíl shora (290 m/s, zatáčí 60 °/s). */
    void steerJav(Shot s, double dt) {
        if (s.ut != null && !s.ut.dead) { s.ue = s.ut.e; s.un = s.ut.n; s.uu = s.ut.u; }
        double v = Math.sqrt(s.ve * s.ve + s.vn * s.vn + s.vu * s.vu);
        if (s.t < 0.35) { s.vu -= G * dt; return; }                             // vyhození z tubusu, pak motor
        double vt = Math.min(290, v + 180 * dt);
        double dx = s.ue - s.e, dy = s.un - s.n, hd = Math.hypot(dx, dy), top = Math.min(150, Math.max(40, hd * 0.25));
        double az = hd > (s.u - s.uu) * 1.1 ? s.uu + top - s.u : s.uu + 1.2 - s.u;   // nejdřív nad cíl, pak dolů
        double ax = dx, ay = dy, al = Math.sqrt(ax * ax + ay * ay + az * az);
        if (al < 1e-6 || v < 1) return;
        ax /= al; ay /= al; az /= al;
        double ux = s.ve / v, uy = s.vn / v, uz = s.vu / v, ang = Math.acos(clamp(ux * ax + uy * ay + uz * az, -1, 1)), mx = 60 * D2R * dt;
        if (ang > 1e-6) { double k = Math.min(1, mx / ang); ux += (ax - ux) * k; uy += (ay - uy) * k; uz += (az - uz) * k; double ul = Math.sqrt(ux * ux + uy * uy + uz * uz); ux /= ul; uy /= ul; uz /= ul; }
        s.ve = ux * vt; s.vn = uy * vt; s.vu = uz * vt;
    }
}
