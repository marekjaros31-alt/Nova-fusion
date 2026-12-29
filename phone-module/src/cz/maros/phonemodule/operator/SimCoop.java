package cz.maros.phonemodule.operator;

import android.content.Context;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Multiplayer ve hře: srážky hráčů a společná honička / nálet (stejná Wi-Fi, {@link SimMulti}).
 *
 * Srážky: každý telefon počítá náraz jen pro svůj stroj (druhý telefon udělá totéž pro svůj), takže se to sejde.
 * Auto × auto = fyzika ({@link VehicleDyn}: odraz, roztočení, poškození). Letadlo, vrtulník, stíhačka = havárie při dotyku,
 * dron při nárazu nad 3 m/s; chodce srazí auto / motorka nad 4 m/s; ostatní se jen odstrčí.
 *
 * Společná hra: kdo honičku nebo nálet spustí, je hostitel – policii a cíle počítá jen on a rozesílá jejich stav.
 * Ostatní se připojí stejným tlačítkem (Honička / Nálet), když už hra v místnosti běží: vidí stejnou policii a stejné cíle,
 * policie honí každého zapojeného (zadržení a útěk má každý svůj), cíle náletu letí na všechny zapojené a sestřelit je
 * může kdokoli (sestřel se pošle hostiteli). Pozemní jednotky, věžičky a roje se nesdílejí.
 */
abstract class SimCoop extends SimChase {
    SimCoop(Context c, double lat, double lon) { super(c, lat, lon); }

    static final long GAME_LOST_MS = 3000;
    private final List<SimMulti.Player> none = new ArrayList<SimMulti.Player>();
    private List<SimMulti.Player> peers = none;
    private long now;

    // ---------------------------------------------------------------- vlastní rychlost (z polohy, pro srážky a ostatní hráče)
    double mvE, mvN, mvU; private double mpE = Double.NaN, mpN, mpU;
    private void estVel(double dt) {
        if (mode == FREE || camMode(mode) || crashed) { mpE = Double.NaN; mvE = mvN = mvU = 0; return; }
        if (!Double.isNaN(mpE) && dt > 1e-4) {
            double ve = (e - mpE) / dt, vn = (n - mpN) / dt, vu = (u - mpU) / dt, k = Math.min(1, dt * 8);
            if (Math.abs(ve) > 600 || Math.abs(vn) > 600 || Math.abs(vu) > 300) { ve = vn = vu = 0; k = 1; }   // skok (teleport, obnova)
            mvE += (ve - mvE) * k; mvN += (vn - mvN) * k; mvU += (vu - mvU) * k;
        }
        mpE = e; mpN = n; mpU = u;
    }
    @Override double[] mpVel() { return new double[] { mvE, mvN, mvU }; }
    @Override int mpFlags() { return (chase ? SimMulti.F_CHASE : 0) | (raid || raidGuest ? SimMulti.F_RAID : 0); }

    @Override void stepShots(double dt) {
        SimMulti m = multi;
        boolean net = m != null && m.on;
        now = System.currentTimeMillis();
        peers = net ? m.players(now) : none;
        estVel(dt);
        if (!net) { if (chaseGuest) leaveChase("Multiplayer odpojen – honička ukončena"); if (raidGuest) leaveRaid("Multiplayer odpojen – nálet ukončen"); }
        if (net) { hint(m); raidHostIn(m); if (raidGuest) raidGuestIn(dt, m); }
        super.stepShots(dt);
        if (net) { collidePlayers(); hostOut(m); }
    }

    /** Jméno hostitele hry daného druhu v místnosti (null = žádná cizí hra běží). Pro nabídku tlačítek. */
    public String remoteGame(int kind) {
        SimMulti m = multi; if (m == null || !m.on) return null;
        SimMulti.Game g = m.game(kind, System.currentTimeMillis());
        return g == null ? null : g.hostName;
    }
    private final HashSet<String> hinted = new HashSet<String>();
    void hint(SimMulti m) {
        for (SimMulti.Game g : m.games(now)) {
            if (g.kind == SimMulti.G_CHASE && chase || g.kind == SimMulti.G_RAID && (raid || raidGuest)) continue;
            if (!hinted.add(g.host + ":" + g.kind)) continue;
            msg("Hráč " + g.hostName + (g.kind == SimMulti.G_CHASE ? " spustil honičku – připoj se tlačítkem Honička" : " spustil nálet – připoj se tlačítkem Nálet"));
        }
    }

    static double typeSize(int type) { return type >= 0 && type < SIZE.length ? SIZE[type] : 1; }
    SimMulti.Player peer(long id) { if (id == 0) return null; for (SimMulti.Player q : peers) if (q.id == id) return q; return null; }

    // ================================================================ srážky hráčů
    private final VehicleDyn ghost = new VehicleDyn();
    private final Map<Long, Long> bumpMsg = new HashMap<Long, Long>();
    private boolean bumpOk(long id) { Long t = bumpMsg.get(id); if (t != null && now - t < 1500) return false; bumpMsg.put(id, now); return true; }
    static void setGhost(VehicleDyn g, double e, double n, double yawDeg, double ve, double vn) {
        g.x = e; g.y = n; g.psi = (90 - yawDeg) * D2R; g.r = 0; g.steer = 0; g.setWorldVel(ve, vn); g.lastImpact = 0; g.damage = 0;
    }
    void collidePlayers() {
        if (mode == FREE || camMode(mode) || crashed || peers.isEmpty()) return;
        double ls = size() * 0.5;
        for (SimMulti.Player q : peers) {
            if (q.type == FREE) continue;
            double[] w = en(q.lat, q.lon); double qe = w[0], qn = w[1], qu = q.alt;
            double rs = (q.size > 0 ? q.size : typeSize(q.type)) * 0.5;
            if (mode == CAR && pcar != null && q.type == CAR) {                        // auto × auto: fyzika
                if (Math.abs(qu - u) > 2.5 || Math.hypot(qe - e, qn - n) > 8) continue;
                setGhost(ghost, qe, qn, q.yaw, q.ve, q.vn);
                double imp = VehicleDyn.collide(pcar, ghost);
                if (imp > 0) {
                    syncCar();
                    if (imp > 1.5 && bumpOk(q.id)) { msg(String.format(Locale.US, "Náraz do auta hráče %s %.0f km/h – poškození %.0f %%", q.name, imp * 3.6, pcar.damage)); if (audio != null) audio.bang++; }
                }
                continue;
            }
            double dh = Math.hypot(e - qe, n - qn), lim = ls + rs;
            if (dh > lim || Math.abs(u - qu) > Math.max(lim, 2.0)) continue;
            double rv = Math.sqrt((mvE - q.ve) * (mvE - q.ve) + (mvN - q.vn) * (mvN - q.vn) + (mvU - q.vu) * (mvU - q.vu));
            boolean bigRemote = q.type == CAR || q.type == PLANE || q.type == JET || q.type == HELI;
            String who = q.name.isEmpty() ? "hráčem" : "hráčem " + q.name;
            if (mode == PLANE || mode == JET || mode == HELI || mode == DRONE && rv > 3) { crash("Srážka s " + who); continue; }
            if (mode == WALK && (q.type == CAR || q.type == MOTO || q.type == BIKE) && rv > 4) { crash("Sražen " + who); continue; }
            if ((mode == BIKE || mode == MOTO || mode == ROBOT || mode == RC) && bigRemote && rv > 8) { crash("Srážka s " + who); continue; }
            if (mode == CAR && pcar != null) {                                         // auto × letadlo / vrtulník na zemi: pevná překážka
                if (!(q.type == PLANE || q.type == JET || q.type == HELI)) continue;      // chodec, kolo, robot… auto nezastaví
                double nx = (e - qe) / Math.max(1e-3, dh), ny = (n - qn) / Math.max(1e-3, dh), ov = lim - dh;
                pcar.x += nx * ov; pcar.y += ny * ov;
                double vr = pcar.ve() * nx + pcar.vn() * ny;
                if (vr < 0) { pcar.setWorldVel(pcar.ve() - 1.3 * vr * nx, pcar.vn() - 1.3 * vr * ny); pcar.hurt(-vr); }
                syncCar();
                if (-vr > 1.5 && bumpOk(q.id)) { msg(String.format(Locale.US, "Náraz do stroje hráče %s %.0f km/h", q.name, -vr * 3.6)); if (audio != null) audio.bang++; }
                continue;
            }
            if (dh > 1e-3) { double ov = lim - dh; e += (e - qe) / dh * ov; n += (n - qn) / dh * ov; }   // jen odstrčit
            if (rv > 2 && bumpOk(q.id)) msg("Dotyk s " + who);
        }
    }

    // ================================================================ honička
    boolean chaseGuest; long chaseHost; private long chaseSeen; private int chaseOutSeq = -1;
    private final Map<Long, ChaseAi.Tgt> chaseTg = new HashMap<Long, ChaseAi.Tgt>();
    private final Map<Long, Integer> chaseOutShown = new HashMap<Long, Integer>();

    @Override public void setChase(boolean on) {
        SimMulti m = multi; long t = System.currentTimeMillis();
        if (chaseGuest) { if (!on) leaveChase("Odpojeno od honičky"); return; }    // změna nastavení u hosta: nic
        if (on && m != null && m.on && !chase) {
            SimMulti.Game g = m.game(SimMulti.G_CHASE, t);
            if (g != null) {
                if (mode == FREE || camMode(mode)) { msg("Honička: nejdřív si vyber, co řídíš (dron, auto, robot, letadlo…)"); return; }
                chase = true; chaseGuest = true; chaseHost = g.host; chaseSeen = t; chaseOutSeq = -1; ai = null;
                msg("Připojeno k honičce hráče " + g.hostName + ": policie honí všechny zapojené – zadrží tě, jen když zastavíš a jsi zablokovaný.");
                return;
            }
        }
        chaseTg.clear(); chaseOutShown.clear();
        super.setChase(on);
    }
    void leaveChase(String why) { chaseGuest = false; chase = false; ai = null; if (audio != null) { audio.police = 0; audio.rotor = 0; } msg(why); }

    @Override void stepChase(double dt) {
        if (chaseGuest) { stepChaseGuest(dt); return; }
        ChaseAi a = ai;
        if (chase && a != null) hostTargets(a);
        super.stepChase(dt);
        if (chase && a != null) for (ChaseAi.Tgt T : a.others) {                        // výsledky ostatních hráčů
            Integer sh = chaseOutShown.get(T.id);
            if (T.outSeq > 0 && (sh == null || sh != T.outSeq)) {
                chaseOutShown.put(T.id, T.outSeq);
                msg(T.out == 1 ? "Policie zadržela hráče " + T.name : "Hráč " + T.name + " policii unikl");
            }
        }
    }
    /** Hostitel: zapojení hráči (příznak F_CHASE) jako další cíle policie; jejich auta jako fyzická tělesa pro srážky. */
    void hostTargets(ChaseAi a) {
        a.others.clear();
        HashSet<Long> live = new HashSet<Long>();
        for (SimMulti.Player q : peers) {
            if ((q.flags & SimMulti.F_CHASE) == 0 || q.type == FREE) continue;
            double[] w = en(q.lat, q.lon);
            ChaseAi.Tgt T = chaseTg.get(q.id);
            if (T == null) { T = new ChaseAi.Tgt(); T.id = q.id; T.e = w[0]; T.n = w[1]; T.know(); chaseTg.put(q.id, T); msg("Do honičky se zapojil " + q.name); }
            T.name = q.name; T.e = w[0]; T.n = w[1]; T.u = q.alt; T.ve = q.ve; T.vn = q.vn; T.vu = q.vu;
            T.size = q.size > 0 ? q.size : typeSize(q.type);
            if (q.type == CAR) { if (T.car == null) T.car = new VehicleDyn(); setGhost(T.car, w[0], w[1], q.yaw, q.ve, q.vn); } else T.car = null;
            a.others.add(T); live.add(q.id);
        }
        chaseTg.keySet().retainAll(live);
    }
    /** Host (připojený hráč): policie a vrtulník podle hostitele, srážky mého auta s policií, stav honičky pro mě. */
    void stepChaseGuest(double dt) {
        SimMulti m = multi;
        if (m == null || !m.on) { leaveChase("Multiplayer odpojen – honička ukončena"); return; }
        SimMulti.Game g = null; for (SimMulti.Game x : m.games(now)) if (x.kind == SimMulti.G_CHASE && x.host == chaseHost) g = x;
        if (g == null) { if (now - chaseSeen > GAME_LOST_MS) leaveChase("Honička hostitele skončila"); ChaseAi a = ai; if (a != null && a.caughtT > 0) a.caughtT -= dt; return; }
        chaseSeen = now;
        int nc = 0; boolean heli = false;
        for (SimMulti.Ent x : g.ents) { if (x.type == SimMulti.E_POLICE) nc++; else if (x.type == SimMulti.E_PHELI) heli = true; }
        ChaseAi a = ai;
        if (a == null || a.cars.length != nc) { ChaseAi na = new ChaseAi(nc, heli, 1); if (a != null) { na.t = a.t; na.best = a.best; na.caught = a.caught; na.escaped = a.escaped; } ai = a = na; }
        a.heliOn = heli;
        double[] w0 = en(g.lat0, g.lon0);
        double age = Math.max(0, Math.min(0.5, (now - g.seen) / 1000.0));
        int i = 0;
        for (SimMulti.Ent x : g.ents) {
            double xe = w0[0] + x.e + x.ve * age, xn = w0[1] + x.n + x.vn * age;
            if (x.type == SimMulti.E_POLICE && i < a.cars.length) {
                ChaseAi.Car c = a.cars[i++];
                c.d.x = xe; c.d.y = xn; c.d.psi = (90 - x.yaw) * D2R; c.d.setWorldVel(x.ve, x.vn); c.d.r = 0; c.d.steer = x.a;
                c.e = xe; c.n = xn; c.yaw = c.d.psi; c.v = c.d.vx; c.roll = x.roll; c.pitch = x.pitch;
                c.wheel += c.v * dt / 0.33; c.flash += dt;
            } else if (x.type == SimMulti.E_PHELI) {
                a.he = xe; a.hn = xn; a.hu = x.u + x.vu * age; a.hyaw = x.yaw * D2R; a.hve = x.ve; a.hvn = x.vn; a.hvu = x.vu;
                double l = Math.sqrt(x.a * x.a + x.b * x.b + x.c * x.c); if (l > 0.5) { a.le = x.a / l; a.ln = x.b / l; a.lu = x.c / l; }
                a.rotor += dt * 2 * Math.PI * 6.5;
            }
        }
        if (a.caughtT > 0) a.caughtT -= dt;
        SimMulti.Note me = g.note(m.id);
        if (me != null) {
            a.seen = (me.flags & 1) != 0; a.heliSees = (me.flags & 2) != 0; a.unseen = me.unseen; a.stopT = me.stopT;
            if (a.caughtT <= 0) a.t = me.t;
            if (chaseOutSeq < 0) chaseOutSeq = me.outSeq;                              // výsledek z doby před připojením nehlásit
            else if (me.outSeq != chaseOutSeq) {
                chaseOutSeq = me.outSeq;
                a.caughtT = 3; a.escapedNow = me.out == 2;
                if (a.t > a.best) a.best = a.t;
                if (me.out == 1) { a.caught++; a.caughtBy = "zablokován policií"; msg(String.format(Locale.US, "ZADRŽEN – policie hráče %s · vydržel jsi %d:%02d", g.hostName, (int) a.t / 60, (int) a.t % 60)); }
                else { a.escaped++; a.caughtBy = "UNIKL JSI – policie tě ztratila"; msg(String.format(Locale.US, "UNIKL JSI! Policie tě ztratila po %d:%02d", (int) a.t / 60, (int) a.t % 60)); }
                if (audio != null) audio.bang++;
            }
        }
        if (mode == CAR && pcar != null) {                                             // moje auto × policie (u hostitele totéž pro policii)
            double imp = 0;
            for (ChaseAi.Car c : a.cars) if (Math.hypot(c.e - pcar.x, c.n - pcar.y) < 8) imp = Math.max(imp, VehicleDyn.collide(pcar, c.d));
            if (imp > 0) { syncCar(); if (imp > 1.5 && bumpOk(-1)) { msg(String.format(Locale.US, "Policie do tebe narazila %.0f km/h – poškození %.0f %%", imp * 3.6, pcar.damage)); if (audio != null) audio.bang++; } }
        }
        if (audio != null) {
            double nd = 1e9; ChaseAi.Car ncar = null;
            for (ChaseAi.Car c : a.cars) { double dd = Math.hypot(c.e - cx, c.n - cy); if (dd < nd) { nd = dd; ncar = c; } }
            audio.police = (float) Math.max(0, 1 - nd / 250); audio.policePan = ncar == null ? 0 : pan(ncar.e, ncar.n);
            double hd = Math.sqrt((a.he - cx) * (a.he - cx) + (a.hn - cy) * (a.hn - cy) + (a.hu - cz) * (a.hu - cz));
            audio.rotor = a.heliOn ? (float) Math.max(0, 1 - hd / 400) : 0; audio.rotorPan = pan(a.he, a.hn);
        }
    }

    // ================================================================ nálet
    boolean raidGuest; long raidHost; private long raidSeen;
    private final HashSet<Integer> boomSeen = new HashSet<Integer>();
    private int nextTid = 1, nextBid = 1;
    private final Map<Long, SimMulti.Player> raidPeers = new HashMap<Long, SimMulti.Player>();

    @Override public void setRaid(boolean on) {
        if (raidGuest) { leaveRaid("Odpojeno od náletu"); return; }
        SimMulti m = multi;
        if (on && !raid && m != null && m.on) {
            SimMulti.Game g = m.game(SimMulti.G_RAID, System.currentTimeMillis());
            if (g != null) {
                if (train) setTrain(false);
                raidGuest = true; raidHost = g.host; raidSeen = System.currentTimeMillis(); boomSeen.clear(); threats.clear(); figHp = vehHp = 100;
                for (SimMulti.GBoom b : g.booms) boomSeen.add(b.id);
                msg("Připojeno k náletu hráče " + g.hostName + ": cíle letí na všechny zapojené, sestřelit je může kdokoli.");
                if (audio != null) audio.siren = true;
                return;
            }
        }
        super.setRaid(on);
    }
    @Override public void setTrain(boolean on) { if (raidGuest) leaveRaid("Odpojeno od náletu"); super.setTrain(on); }
    void leaveRaid(String why) {
        raidGuest = false;
        for (int i = threats.size() - 1; i >= 0; i--) if (threats.get(i).remote) threats.remove(i);
        if (audio != null) audio.siren = false;
        msg(why);
    }

    /** Hostitel: kdo z ostatních je v náletu (cíl pro nové hrozby) a jejich sestřely. */
    void raidHostIn(SimMulti m) {
        raidPeers.clear();
        if (!raid) { m.pollKills(); return; }
        for (SimMulti.Player q : peers) if ((q.flags & SimMulti.F_RAID) != 0 && q.type != FREE) raidPeers.put(q.id, q);
        for (SimMulti.Kill k : m.pollKills()) {
            Threat t = null; for (Threat x : threats) if (x.id == k.id) t = x;
            if (t == null) continue;
            if (k.reason == 0) killThreat(t, "– sestřelil " + k.name);
            else {
                threats.remove(t); raidHit++;
                Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u; b.size = 8; booms.add(b);
                msg("Hráč " + k.name + " zasažen – " + t.name());
            }
        }
    }
    /** Cíl nové hrozby: náhodně já nebo někdo ze zapojených hráčů. */
    long pickTarget() {
        int n = raidPeers.size(); if (n == 0) return 0;
        int k = rnd.nextInt(n + 1); if (k == n) return 0;
        int i = 0; for (Long id : raidPeers.keySet()) if (i++ == k) return id;
        return 0;
    }
    SimMulti.Player raidPeer(Threat t) {
        if (!t.tgtSet) { t.tgtSet = true; t.tgt = pickTarget(); }
        if (t.tgt == 0) return null;
        SimMulti.Player q = raidPeers.get(t.tgt);
        if (q == null) t.tgt = 0;                                                        // hráč odešel: letí na mě
        return q;
    }
    @Override double[] raidCenterFor(Threat t) { SimMulti.Player q = raidPeer(t); if (q == null) return super.raidCenterFor(t); double[] w = en(q.lat, q.lon); return new double[] { w[0], w[1] }; }
    @Override double[] preyFor(Threat t) { SimMulti.Player q = raidPeer(t); if (q == null) return super.preyFor(t); double[] w = en(q.lat, q.lon); return new double[] { w[0], w[1], q.alt, q.size > 0 ? q.size : typeSize(q.type) }; }
    @Override double[] preyVelFor(Threat t) { SimMulti.Player q = raidPeer(t); if (q == null) return super.preyVelFor(t); return new double[] { q.ve, q.vn, q.vu }; }
    @Override boolean preyOnFor(Threat t) { SimMulti.Player q = raidPeer(t); return q != null || super.preyOnFor(t); }

    /** Host náletu: cíle podle hostitele (mezi pakety letí dál), výbuchy blízko mě zasáhnou, srážka s cílem. */
    void raidGuestIn(double dt, SimMulti m) {
        SimMulti.Game g = null; for (SimMulti.Game x : m.games(now)) if (x.kind == SimMulti.G_RAID && x.host == raidHost) g = x;
        if (g == null) {
            if (now - raidSeen > GAME_LOST_MS) { leaveRaid("Nálet hostitele skončil"); return; }
            for (Threat t : threats) if (t.remote) { t.e += t.rve * dt; t.n += t.rvn * dt; t.u += t.rvu * dt; }
        } else {
            raidSeen = now;
            double[] w0 = en(g.lat0, g.lon0);
            double age = Math.max(0, Math.min(0.5, (now - g.seen) / 1000.0));
            Map<Integer, Threat> have = new HashMap<Integer, Threat>();
            for (Threat t : threats) if (t.remote) have.put(t.id, t);
            HashSet<Integer> live = new HashSet<Integer>();
            for (SimMulti.Ent x : g.ents) {
                if (x.type < SimMulti.E_THREAT) continue;
                Threat t = have.get(x.id);
                if (t == null) { t = new Threat(); t.remote = true; t.id = x.id; t.kind = x.type - SimMulti.E_THREAT; t.cruise = t.kind == K_CRUISE; t.rAt = -1; threats.add(t); }
                if (t.rAt != g.seen) {                                                     // nový stav od hostitele
                    t.rAt = g.seen;
                    t.e = w0[0] + x.e + x.ve * age; t.n = w0[1] + x.n + x.vn * age; t.u = x.u + x.vu * age;
                    t.hdg = x.yaw; t.pitch = x.pitch; t.bank = x.roll; t.rve = x.ve; t.rvn = x.vn; t.rvu = x.vu;
                    t.v = Math.sqrt(x.ve * x.ve + x.vn * x.vn + x.vu * x.vu);
                } else { t.e += t.rve * dt; t.n += t.rvn * dt; t.u += t.rvu * dt; }
                live.add(x.id);
            }
            for (int i = threats.size() - 1; i >= 0; i--) { Threat t = threats.get(i); if (t.remote && !live.contains(t.id)) threats.remove(i); }
            for (SimMulti.GBoom b : g.booms) {
                if (!boomSeen.add(b.id)) continue;
                if (boomSeen.size() > 400) { boomSeen.clear(); boomSeen.add(b.id); }
                Boom bb = new Boom(); bb.e = w0[0] + b.e; bb.n = w0[1] + b.n; bb.u = b.u; bb.size = b.size; booms.add(bb);
                if (audio != null && Math.hypot(bb.e - cx, bb.n - cy) < 3000) audio.bang++;
                if (b.hitR > 0 && preyOn()) {
                    double[] q = prey();
                    if (Math.hypot(bb.e - q[0], bb.n - q[1]) < b.hitR + q[3] * 0.5 && Math.abs(bb.u - q[2]) < Math.max(20, b.hitR)) { raidHit++; preyHit("Zasažen výbuchem (nálet hráče " + g.hostName + ")"); }
                }
            }
        }
        if (!preyOn()) return;
        double[] q = prey(); double qs = q[3];
        for (int i = threats.size() - 1; i >= 0; i--) {                                 // přímý náraz cíle do mě
            Threat t = threats.get(i); if (!t.remote) continue;
            double lim = Math.max(t.kind == K_FPV ? 2 : 3, qs * 0.5) + (t.kind == K_FPV ? 1 : 2);
            double dz = t.u - q[2] - (t.kind == K_FPV ? qs * 0.3 : 0);
            if (Math.sqrt((t.e - q[0]) * (t.e - q[0]) + (t.n - q[1]) * (t.n - q[1]) + dz * dz) >= lim) continue;
            threats.remove(i);
            Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u; b.size = t.kind == K_FPV ? 6 : 14; booms.add(b);
            m.sendKill(raidHost, t.id, 1);
            raidHit++;
            preyHit(t.kind == K_FPV ? "Zasažen FPV dronem" : "Srážka s " + t.name7());
        }
    }
    @Override void killThreat(Threat t, String how) {
        super.killThreat(t, how);
        SimMulti m = multi;
        if (t.remote && m != null && m.on) m.sendKill(raidHost, t.id, 0);             // sestřel hlásím hostiteli
    }

    // ================================================================ hostitel: rozeslat stav hry
    private long gameAt;
    void hostOut(SimMulti m) {
        if (now - gameAt < 66) return;                                                   // ~15× za s (paket jde s paketem hráče)
        gameAt = now;
        ChaseAi a = ai;
        if (chase && !chaseGuest && a != null) {
            SimMulti.Game g = new SimMulti.Game(); g.lat0 = lat0; g.lon0 = lon0;
            int id = 1;
            for (ChaseAi.Car c : a.cars) {
                SimMulti.Ent x = new SimMulti.Ent(); x.id = id++; x.type = SimMulti.E_POLICE;
                x.e = (float) c.e; x.n = (float) c.n; x.u = (float) ground(c.e, c.n); x.yaw = (float) c.hdg(); x.pitch = (float) c.pitch; x.roll = (float) c.roll;
                x.ve = (float) c.d.ve(); x.vn = (float) c.d.vn(); x.a = (float) c.d.steer;
                g.ents.add(x);
            }
            if (a.heliOn) {
                SimMulti.Ent x = new SimMulti.Ent(); x.id = 100; x.type = SimMulti.E_PHELI;
                x.e = (float) a.he; x.n = (float) a.hn; x.u = (float) a.hu; x.yaw = (float) (a.hyaw / D2R); x.ve = (float) a.hve; x.vn = (float) a.hvn; x.vu = (float) a.hvu;
                x.a = (float) a.le; x.b = (float) a.ln; x.c = (float) a.lu;
                g.ents.add(x);
            }
            for (ChaseAi.Tgt T : chaseTg.values()) {
                SimMulti.Note x = new SimMulti.Note(); x.player = T.id;
                boolean act = T.pause <= 0;
                x.flags = (act && T.seen ? 1 : 0) | (act && T.heliSees ? 2 : 0); x.unseen = (float) (act ? T.unseen : 0); x.stopT = (float) (act ? T.stopT : 0); x.t = (float) T.t;
                x.out = T.out; x.outSeq = T.outSeq & 0xFF;
                g.notes.add(x);
            }
            m.setGame(SimMulti.G_CHASE, g);
        }
        if (raid && !raidGuest) {
            SimMulti.Game g = new SimMulti.Game(); g.lat0 = lat0; g.lon0 = lon0;
            for (Threat t : threats) {
                if (t.id == 0) { t.id = nextTid++; if (nextTid > 65000) nextTid = 1; }
                if (g.ents.size() >= SimMulti.MAX_ENTS) continue;
                SimMulti.Ent x = new SimMulti.Ent(); x.id = t.id; x.type = SimMulti.E_THREAT + t.kind;
                double hv = t.v * Math.cos(t.pitch * D2R);
                x.e = (float) t.e; x.n = (float) t.n; x.u = (float) t.u; x.yaw = (float) t.hdg; x.pitch = (float) t.pitch; x.roll = (float) t.bank;
                x.ve = (float) (hv * Math.sin(t.hdg * D2R)); x.vn = (float) (hv * Math.cos(t.hdg * D2R)); x.vu = (float) (t.v * Math.sin(t.pitch * D2R));
                g.ents.add(x);
            }
            for (int i = booms.size() - 1; i >= 0 && g.booms.size() < SimMulti.MAX_BOOMS; i--) {
                Boom b = booms.get(i); if (b.t > 1.0) continue;
                if (b.id == 0) { b.id = nextBid++; if (nextBid > 65000) nextBid = 1; }
                SimMulti.GBoom x = new SimMulti.GBoom(); x.id = b.id; x.e = (float) b.e; x.n = (float) b.n; x.u = (float) b.u; x.size = (float) b.size; x.hitR = (float) b.hitR;
                g.booms.add(x);
            }
            m.setGame(SimMulti.G_RAID, g);
        }
    }

    @Override String raidLine() {
        String r = super.raidLine();
        if (!raidGuest) return r;
        int n = 0; for (Threat t : threats) if (t.remote) n++;
        String s = String.format(Locale.US, "NÁLET (s hráči) · cílů %d · sestřelil jsi %d · zásahů %d", n, raidDown, raidHit);
        return r == null ? s : s + " · " + r;
    }
}
