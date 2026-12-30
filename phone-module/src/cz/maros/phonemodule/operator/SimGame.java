package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Režim Hra: barevný herní svět nad enginem simulace (fyzika aut, letadel, dronů, honička, nálet, multiplayer).
 * Herní ostrov nebo skutečné okolí, ničitelné prostředí (kácení stromů, bedny, ploty, bourání domů), oheň a voda,
 * raketomet (krátery), plamenomet, bagr (kopání a sypání terénu), kuličky, provoz a chodci, 13 scénářů s hvězdami.
 * Spouští se z {@link GameActivity}; v běžné simulaci je {@code game = false} a nic z toho se neděje.
 */
abstract class SimGame extends SimCoop {
    SimGame(Context c, double lat, double lon) { super(c, lat, lon); }

    public boolean game; GameWorld gw;

    // ================================================================ scénáře
    public static final int S_FREE = 0, S_ESCAPE = 1, S_COP = 2, S_DERBY = 3, S_DEFENSE = 4, S_RACE = 5, S_COURIER = 6, S_STUNT = 7, S_SOCCER = 8, S_TAG = 9, S_FIRE = 10, S_RESCUE = 11, S_MARBLE = 12;
    public static final String[] S_NAME = { "Pískoviště", "Útěk před policií", "Policajt", "Demolice", "Obrana základny", "Závody", "Kurýr", "Kaskadér", "Autofotbal", "Na honěnou", "Hasič", "Záchranář", "Kuličky z kopce" };
    public static final String[] S_ICON = { "🏗", "🚨", "🚓", "💥", "🛡", "🏁", "📦", "🤸", "⚽", "🏃", "🚒", "🚁", "🔮" };
    public static final String[] S_DESC = {
            "Volná hra bez limitu: raketomet, plamenomet, voda, kuličky, bagr, stavění ramp a beden. Sbírej mince.",
            "Policie tě honí. Vydrž 3 minuty nebo jim zmiz z očí. Mince na silnicích přidávají body.",
            "Jsi policie. Dohoň zloděje a zastav ho – zablokuj ho nebo ho rozbij nárazy.",
            "Aréna na stadionu: naraž do soupeřů, vyhraje poslední pojízdné auto.",
            "Ubraň kupoli na náměstí před vlnami dronů a střel. Raketomet je na tlačítku Akce.",
            "Proleť nebo projeď všechny kruhy na čas, 2 kola. Auto po okruhu, letadla a drony vzduchem.",
            "Vyzvedni balík a doruč ho na místo včas. 5 zásilek.",
            "Park skoků: body za let vzduchem, otočky a combo. 2 minuty.",
            "Dostaň velký míč do červené branky soupeře. 3 minuty.",
            "Kdo je na babě, předá to nárazem. Za čas, kdy nejsi na babě, jsou body.",
            "V městečku začalo hořet. Hasičským autem uhas požáry, než shoří domy.",
            "Vrtulníkem vyzvedni lidi z kopce, střech a pláže a dovez je na střechu nemocnice.",
            "Pusť 8 kuliček z Kopce – která první doběhne k cíli? Tvoje barva se ukáže na startu. Akce = pustit." };
    /** Výchozí stroj scénáře (režim simulace nebo V_*). */
    public static final int V_BAGR = 100, V_FIRE = 101, V_POLICE = 102;
    public static final int[] S_VEH = { CAR, CAR, V_POLICE, CAR, HELI, CAR, DRONE, CAR, CAR, CAR, V_FIRE, HELI, WALK };
    public static final int[] GAME_VEH = { CAR, V_POLICE, V_FIRE, V_BAGR, MOTO, BIKE, WALK, DRONE, FPV, HELI, JET, PLANE, RC, ROBOT };
    public static String vehName(int v) { return v == V_BAGR ? "Bagr" : v == V_FIRE ? "Hasičské auto" : v == V_POLICE ? "Policejní auto" : MODE_NAME[v]; }
    static boolean party(int s) { return s == S_DERBY || s == S_SOCCER || s == S_TAG || s == S_RACE; }

    public int scen = S_FREE, gVeh = CAR;
    public double gTime, gLimit; public int gScore, coins, gStars; public boolean gOver, gWin, gRunning; public String gResult = "", gGoal = "";
    String banner = ""; double bannerT;
    public int tool;
    public static final int T_NONE = 0, T_ROCKET = 1, T_FLAME = 2, T_WATER = 3, T_MARBLE = 4, T_DIG = 5, T_BUILD = 6;
    public static final String[] T_NAME = { "—", "Raketomet", "Plamenomet", "Voda", "Kuličky", "Lžíce bagru", "Stavění" };
    public static final String[] T_ICON = { "·", "🚀", "🔥", "💧", "🔮", "⛏", "🧱" };
    public int buildKind;
    public static final int[] BUILD = { 100, 101, GameWorld.O_CRATE, GameWorld.O_BARREL, GameWorld.O_CONE, GameWorld.O_WALL, GameWorld.O_TREE, GameWorld.O_HOUSE, 102 };
    public static final String[] BUILD_NAME = { "Skokánek", "Velký skok", "Bedna", "Sud", "Kužel", "Bariéra", "Strom", "Dům", "Kruh" };
    public double nitroTank = 1; public boolean nitroOn, actionDown;
    final android.content.SharedPreferences gp;
    { gp = getContext().getSharedPreferences("maros_game", Context.MODE_PRIVATE); }

    // ================================================================ objekty
    static final int O_DOME = 14;
    static final class GObj {
        int kind, col, var; double e, n, hdg, sc = 1, hp = 100, fall, fallDir, fallV, fire, burnT, vx, vy, spin; boolean down, burnt, ruin, gone, built;
        double hx, hy, h, r, offX;                                   // rozměry pro srážky (kvádr hx × hy, nebo kruh r), výška
        boolean burnable() { return !burnt && !gone && (kind == GameWorld.O_TREE || kind == GameWorld.O_PINE || kind == GameWorld.O_HOUSE || kind == GameWorld.O_BIGHOUSE || kind == GameWorld.O_CRATE || kind == GameWorld.O_FENCE || kind == GameWorld.O_BENCH); }
        boolean tree() { return kind == GameWorld.O_TREE || kind == GameWorld.O_PINE; }
        boolean building() { return kind == GameWorld.O_HOUSE || kind == GameWorld.O_BIGHOUSE || kind == GameWorld.O_HOSPITAL || kind == GameWorld.O_TOWER; }
    }
    final List<GObj> objs = new ArrayList<GObj>();
    final HashMap<Long, ArrayList<GObj>> ogrid = new HashMap<Long, ArrayList<GObj>>();
    static final double OCELL = 20;
    static long okey(double e, double n) { return GameWorld.ck((int) Math.floor(e / OCELL), (int) Math.floor(n / OCELL)); }
    void oadd(GObj o) {
        dims(o); objs.add(o); over++;
        long k = okey(o.e, o.n); ArrayList<GObj> l = ogrid.get(k); if (l == null) { l = new ArrayList<GObj>(); ogrid.put(k, l); } l.add(o);
    }
    void omove(GObj o, double ne, double nn) {
        long k0 = okey(o.e, o.n), k1 = okey(ne, nn);
        o.e = ne; o.n = nn; over++;
        if (k0 != k1) { ArrayList<GObj> l = ogrid.get(k0); if (l != null) l.remove(o); l = ogrid.get(k1); if (l == null) { l = new ArrayList<GObj>(); ogrid.put(k1, l); } l.add(o); }
    }
    final ArrayList<GObj> qtmp = new ArrayList<GObj>();
    /** Objekty v okolí (čtverec 2r); vrací sdílený seznam. */
    ArrayList<GObj> near(double e, double n, double r) {
        qtmp.clear();
        int i0 = (int) Math.floor((e - r) / OCELL), i1 = (int) Math.floor((e + r) / OCELL), j0 = (int) Math.floor((n - r) / OCELL), j1 = (int) Math.floor((n + r) / OCELL);
        for (int i = i0; i <= i1; i++) for (int j = j0; j <= j1; j++) { ArrayList<GObj> l = ogrid.get(GameWorld.ck(i, j)); if (l != null) for (GObj o : l) if (!o.gone) qtmp.add(o); }
        return qtmp;
    }
    /** Kandidáti srážek kolem místa (6 m): auta provozu se ptají desítkami bodů za krok téměř na totéž místo. Platí do změny objektů (over). */
    private int over; private Near nearC = new Near();
    private static final class Near { int ver = -1; double e, n, rr; GObj[] l = new GObj[0]; }
    private GObj[] solids(double e, double n, double rr) {
        Near c = nearC; double de = e - c.e, dn = n - c.n; if (c.ver == over && rr <= c.rr && de * de + dn * dn < 36) return c.l;
        c = new Near(); c.ver = over; c.e = e; c.n = n; c.rr = Math.max(rr, 1); ArrayList<GObj> a = new ArrayList<GObj>();
        for (GObj o : near(e, n, c.rr + 18)) if (Math.hypot(o.e - e, o.n - n) < 6.5 + c.rr * 1.5 + Math.abs(o.offX) + Math.hypot(o.hx, o.hy) + o.r + (o.kind == GameWorld.O_GOAL ? 7 : 0)) a.add(o);
        c.l = a.toArray(new GObj[a.size()]); nearC = c; return c.l;
    }
    static void dims(GObj o) {
        double s = o.sc;
        switch (o.kind) {
            case GameWorld.O_TREE: o.r = 0.34 * s; o.h = 7.5 * s; break;
            case GameWorld.O_PINE: o.r = 0.3 * s; o.h = 9 * s; break;
            case GameWorld.O_HOUSE: o.hx = 4 * s; o.hy = 3.5 * s; o.h = 7.8 * s; break;
            case GameWorld.O_BIGHOUSE: o.hx = 6 * s; o.hy = 5 * s; o.h = 11.3 * s; break;
            case GameWorld.O_HOSPITAL: o.hx = 9; o.hy = 7; o.h = 8.3; break;
            case GameWorld.O_TOWER: o.hx = 8.75; o.hy = 5.3; o.h = 8.4; o.offX = -1.75; break;
            case GameWorld.O_CRATE: o.hx = o.hy = 0.6; o.h = 1.2; break;
            case GameWorld.O_BARREL: o.r = 0.42; o.h = 1.25; break;
            case GameWorld.O_CONE: o.r = 0.22; o.h = 0.75; break;
            case GameWorld.O_FENCE: o.hx = 2.05; o.hy = 0.1; o.h = 1.1; break;
            case GameWorld.O_WALL: o.hx = 1.5; o.hy = 0.3; o.h = 1.1; break;
            case GameWorld.O_LAMP: o.r = 0.12; o.h = 5.3; break;
            case GameWorld.O_BENCH: o.hx = 0.28; o.hy = 0.9; o.h = 0.9; break;
            case GameWorld.O_GOAL: o.r = 0.2; o.h = 6; break;
            case O_DOME: o.r = 9; o.h = 8.2; break;
            default: o.r = 0.5; o.h = 1;
        }
    }
    /** Je bod (s poloměrem rr) uvnitř objektu? Výška mimo [z0, z1] se kontroluje zvlášť. */
    static boolean inObj(GObj o, double e, double n, double rr) {
        double dx = e - o.e, dy = n - o.n;
        if (o.kind == GameWorld.O_GOAL) {                                         // jen tyče
            double s = Math.sin(o.hdg * D2R), c = Math.cos(o.hdg * D2R);
            for (int k = -1; k <= 1; k += 2) { double pe = o.e - c * 7 * k, pn = o.n + s * 7 * k; if (Math.hypot(e - pe, n - pn) < o.r + rr) return true; }
            return false;
        }
        if (o.r > 0) return dx * dx + dy * dy < (o.r + rr) * (o.r + rr);
        double s = Math.sin(o.hdg * D2R), c = Math.cos(o.hdg * D2R);
        double lx = dx * s + dy * c - o.offX, ly = dx * c - dy * s;
        return Math.abs(lx) < o.hx + rr && Math.abs(ly) < o.hy + rr;
    }
    /** Stojí jako pevná překážka? (bedny, kužely, sudy a lavičky se srazí / rozbijí, nezastaví) */
    static boolean solid(GObj o) {
        if (o.gone || o.down) return false;
        switch (o.kind) {
            case GameWorld.O_CRATE: case GameWorld.O_BARREL: case GameWorld.O_CONE: case GameWorld.O_BENCH: return false;
            case GameWorld.O_FENCE: return !o.ruin;
            default: return true;
        }
    }
    double objBase(GObj o) { return groundRaw(o.e, o.n); }

    // ================================================================ sběr, kruhy, cíle
    static final int P_COIN = 0, P_NITRO = 1, P_RING = 2, P_PACK = 3, P_DROP = 4, P_PERSON = 5, P_FINISH = 6;
    static final class Pick { int kind, idx; double e, n, u, hdg; boolean got, air; double t; }
    final List<Pick> picks = new ArrayList<Pick>();

    // ================================================================ auta řízená počítačem
    static final int R_TRAFFIC = 0, R_DERBY = 1, R_THIEF = 2, R_SOCCER = 3, R_TAG = 4;
    static final class Bot {
        final VehicleDyn d = new VehicleDyn(); Model3D.Mesh mesh; int role, col; String name = "";
        double stuckT, revT, wheel, u, pitch, roll, immune, stun, it, outT; boolean out; int path, seg; double lane, vT = 11;
        double tE, tN;
    }
    final List<Bot> bots = new ArrayList<Bot>();

    // ================================================================ chodci
    static final class Ped { double e, n, u, hdg, ph, spd = 1.3, hop, hopDir, fallT; int path; double pos, side; }
    final List<Ped> peds = new ArrayList<Ped>();

    // ================================================================ částice, střely, míče
    static final int K_SPARK = 0, K_FIRE = 1, K_SMOKE = 2, K_WATER = 3, K_DIRT = 4, K_CONF = 5, K_LEAF = 6, K_CHUNK = 7, K_NITRO = 8, K_FLAME = 9;
    static final class Part { int kind, col; double e, n, u, ve, vn, vu, t, life, size, rot; }
    final List<Part> parts = new ArrayList<Part>();
    static final int MAX_PARTS = 1400;
    static final class Rocket { double e, n, u, ve, vn, vu, t; boolean mine; }
    final List<Rocket> rockets = new ArrayList<Rocket>();
    static final class Ball { double e, n, u, ve, vn, vu, R, spinA, spinAx, spinAy; int col; boolean fin; double finT; int place; boolean mine; }
    final List<Ball> marbles = new ArrayList<Ball>();
    Ball ball;
    static final class Pop { String s; double e, n, u, t; int col; }
    final List<Pop> pops = new ArrayList<Pop>();

    final java.util.Random gr = new java.util.Random();

    void pop(String s, double pe, double pn, double pu, int col) { if (pops.size() > 24) pops.remove(0); Pop q = new Pop(); q.s = s; q.e = pe; q.n = pn; q.u = pu; q.col = col; pops.add(q); }
    void points(int k, String why) { gScore += k; if (why != null) pop((k > 0 ? "+" : "") + k + " " + why, e, n, u + 3, k > 0 ? 0xFFFFEB3B : 0xFFFF5252); }
    void say(String s) { banner = s; bannerT = 3.2; }
    void ding(int pitch) { if (audio != null) { audio.dingPitch = pitch; audio.ding++; } }
    Part part(int kind, double pe, double pn, double pu, double ve, double vn, double vu, double life, double size, int col) {
        if (parts.size() >= MAX_PARTS) { if (kind == K_SMOKE || kind == K_LEAF) return null; parts.remove(0); }
        Part q = new Part(); q.kind = kind; q.e = pe; q.n = pn; q.u = pu; q.ve = ve; q.vn = vn; q.vu = vu; q.life = life; q.size = size; q.col = col; q.rot = gr.nextDouble() * 6.28; parts.add(q); return q;
    }
    void burst(int kind, double pe, double pn, double pu, int cnt, double spd, double life, double size, int col) {
        for (int i = 0; i < cnt; i++) { double a = gr.nextDouble() * 6.283, z = gr.nextDouble(), s = spd * (0.4 + gr.nextDouble() * 0.6); part(kind, pe, pn, pu, Math.cos(a) * s * (1 - z * 0.5), Math.sin(a) * s * (1 - z * 0.5), s * (0.3 + z), life * (0.6 + gr.nextDouble() * 0.6), size, col); }
    }
    void confetti(double pe, double pn, double pu) {
        int[] cs = { 0xFFFF5252, 0xFFFFEB3B, 0xFF69F0AE, 0xFF40C4FF, 0xFFE040FB, 0xFFFFAB40 };
        for (int i = 0; i < 60; i++) { double a = gr.nextDouble() * 6.283, s = 3 + gr.nextDouble() * 6; part(K_CONF, pe, pn, pu, Math.cos(a) * s, Math.sin(a) * s, 4 + gr.nextDouble() * 6, 3 + gr.nextDouble() * 2, 0.25, cs[i % cs.length]); }
    }

    // ================================================================ start hry
    /** Připravit herní svět: arena = ostrov (jinak skutečné okolí startu). Volá se jednou po vytvoření pohledu. */
    /** Cvicna mapa planovace misi (DemoWorld): ostrov, FPV park nebo hala bez skore, minci a ukolu; na ostrove jezdi provoz jen pro letajici stroje. */
    public boolean demo; private int demoW; private boolean demoCar;
    public void demoInit(int world, boolean car) {
        demo = true; demoW = world; demoCar = car; gameInit(true); rShahed = rFpv = false; gRunning = false; view = 0;
        if (world == DemoWorld.ISLAND) return;
        CloudPlace c = new CloudPlace(); c.path = world == DemoWorld.HALL ? "builtin:park-hall" : "builtin:park"; c.name = DemoWorld.NAME[world]; c.park = world == DemoWorld.HALL ? FpvPark.hall() : FpvPark.build(); c.lat = DemoWorld.LAT; c.lon = DemoWorld.LON; c.yaw = 0; c.alt = 0.03; cloudPlaces.add(c);
    }
    @Override boolean noSave() { return game; }
    public void gameInit(boolean arena) {
        game = true; gw = new GameWorld(arena); gw.flat = demo && demoW != DemoWorld.ISLAND;
        rShahed = true; rFpv = true; rCruise = false; rInf = false; rArmor = false; immortal = false;
        if (arena) {
            terrainOn = false; roadsOn = false; bldOn = false; airOn = false; treesOn = false; parkedOn = false; pedsOn = false; transitOn = false; placeNamesOn = false; prefetchOn = false; brnoOn = false;
            cloudPlaces.clear();
            h0 = 0;
            new Thread(new Runnable() { public void run() { gw.buildCache(); texReset = true; } }, "game-world").start();
            try { prefetchStop(); } catch (Throwable ignored) { }
            if (!demo) gw.parkRamps();
        } else gw.localRamps(0, 0, yaw);
        buildWorld();
    }
    void buildWorld() {
        objs.clear(); ogrid.clear(); over++; picks.clear(); bots.clear(); peds.clear(); parts.clear(); rockets.clear(); marbles.clear(); ball = null;
        if (gw.flat) return;
        if (gw.arena) {
            for (double[] q : GameWorld.layout(42)) {
                GObj o = new GObj(); o.kind = (int) q[0]; o.e = q[1]; o.n = q[2]; o.hdg = q[3]; o.sc = q[4]; o.col = (int) (long) q[5]; o.var = (int) Math.abs((q[1] * 7 + q[2] * 13)) % 5; oadd(o);
            }
            // mantinel stadionu (bariéry) se dvěma vjezdy
            double se = GameWorld.STAD_E, sn = GameWorld.STAD_N, hl = GameWorld.STAD_HL, hw = GameWorld.STAD_HW;
            for (double x = -hl; x <= hl; x += 3) { if (Math.abs(x) < 9) continue; wall(se + x, sn + hw, 90); wall(se + x, sn - hw, 90); }
            for (double y = -hw + 1.5; y <= hw - 1.5; y += 3) { if (Math.abs(y) < 8.5) continue; wall(se - hl, sn + y, 0); wall(se + hl, sn + y, 0); }
            if (!demo || !demoCar) { spawnTraffic(); spawnPeds(); }
        } else {
            // skutečné okolí: pár beden, stromů a sudů kolem startu na hraní
            for (int i = 0; i < 26; i++) {
                double a = gr.nextDouble() * 6.283, r = 18 + gr.nextDouble() * 90; GObj o = new GObj();
                o.kind = i % 3 == 0 ? GameWorld.O_TREE : i % 3 == 1 ? GameWorld.O_CRATE : GameWorld.O_BARREL; o.e = Math.sin(a) * r; o.n = Math.cos(a) * r; o.hdg = gr.nextDouble() * 360; o.sc = 0.8 + gr.nextDouble() * 0.4;
                if (hitsBuildingBase(o.e, o.n)) continue;
                oadd(o);
            }
        }
        if (!demo) loadBuilt();
    }
    void wall(double pe, double pn, double hd) { GObj o = new GObj(); o.kind = GameWorld.O_WALL; o.e = pe; o.n = pn; o.hdg = hd; oadd(o); }
    boolean hitsBuildingBase(double pe, double pn) { double g = groundRaw(pe, pn); return super.hitsBuilding(pe, pn, g + 0.3, g + 2, 1); }

    /** Spustit scénář s daným strojem (V_* nebo režim simulace). */
    public void startScenario(int s, int veh) {
        if (chase) setChase(false);
        if (raid || raidGuest) setRaid(false);
        scen = s; gTime = 0; gScore = 0; coins = 0; gStars = 0; gOver = false; gWin = false; gRunning = true; gResult = ""; nitroTank = 1; nitroOn = false; actionDown = false;
        baseHp = 100; rescued = 0; aboard = 0; delivered = 0; carrying = false; fireLost = 0; fireSaved = 0; stuntCombo = 1; goalsA = goalsB = 0; tagIt = 0; notItT = 0; ringNext = 0; lap = 0;
        partyHost = false; partyGuest = false; partyHostId = 0;
        for (int i = bots.size() - 1; i >= 0; i--) if (bots.get(i).role != R_TRAFFIC) bots.remove(i);
        picks.clear(); marbles.clear(); ball = null; rockets.clear();
        for (GObj o : objs) if (o.kind == O_DOME) o.gone = true;
        // vozidlo a místo startu
        double[] st = startPoint(s);
        e = st[0]; n = st[1]; yaw = st[2];
        setVeh(veh);
        if (s == S_RESCUE || s == S_DEFENSE) { if (mode == HELI || mode == DRONE) { u = ground(e, n); } }
        gLimit = s == S_FREE ? 0 : s == S_ESCAPE || s == S_COP || s == S_SOCCER || s == S_FIRE ? 180 : s == S_DEFENSE ? 150 : s == S_STUNT || s == S_TAG ? 120 : s == S_RESCUE ? 300 : 0;
        tool = defaultTool();
        switch (s) {
            case S_FREE: scatterCoins(60); gGoal = "Volná hra – zkoušej nástroje (tlačítko 🔧) a sbírej mince"; break;
            case S_ESCAPE: scatterCoins(50); chaseCars = 3; chaseHeli = true; setChase(true); gGoal = "Vydrž 3:00 nebo policii zmiz"; break;
            case S_COP: spawnThief(); gGoal = "Dohoň zloděje (červené auto) a zastav ho"; break;
            case S_DERBY: if (!mpOn() || mpPeers() == 0) for (int i = 0; i < 5; i++) spawnDerby(i); gGoal = "Zůstaň poslední pojízdný"; break;
            case S_DEFENSE: { GObj o = new GObj(); o.kind = O_DOME; o.e = 0; o.n = 0; oadd(o); dome = o; setRaid(true); gGoal = "Ubraň kupoli 2:30 – Akce = raketa"; break; }
            case S_RACE: setupRace(); gGoal = "2 kola, všechny kruhy"; break;
            case S_COURIER: delivered = 0; newPackage(); gGoal = "Doruč 5 balíků"; break;
            case S_STUNT: gGoal = "Skoky, otočky, combo – 2:00"; break;
            case S_SOCCER: setupSoccer(); gGoal = "Dej víc gólů do červené branky"; break;
            case S_TAG: setupTag(); gGoal = "Nebuď na babě – předej ji nárazem"; break;
            case S_FIRE: fireNext = 4; gGoal = "Uhas požáry, ať neshoří 4 domy"; break;
            case S_RESCUE: setupRescue(); gGoal = "Zachraň 5 lidí – nemocnice na náměstí"; break;
            case S_MARBLE: setupMarbles(); gGoal = "Akce = pustit kuličky"; break;
        }
        if (party(s) && mpOn()) partyStart();
        say(S_ICON[s] + " " + S_NAME[s]);
        msg(S_DESC[s]);
    }
    GObj dome; public double baseHp;
    double[] startPoint(int s) {
        if (!gw.arena) return new double[] { 0, 0, yaw };
        switch (s) {
            case S_DERBY: case S_SOCCER: return new double[] { GameWorld.STAD_E - 40, GameWorld.STAD_N, 90 };
            case S_STUNT: return new double[] { GameWorld.PARK_E - 85, GameWorld.PARK_N - 20, 90 };
            case S_TAG: case S_FIRE: return new double[] { GameWorld.TOWN_E, GameWorld.TOWN_N + GameWorld.TOWN_HW + 12, 180 };
            case S_RACE: return new double[] { GameWorld.LOOP_R - 2, -12, 0 };
            case S_MARBLE: { double[] m = GameWorld.marbleStart(); return new double[] { m[0] - 6, m[1] + 4, 135 }; }
            case S_ESCAPE: return new double[] { 0, -GameWorld.LOOP_R + 2, 90 };
            default: return new double[] { 12, -12, 135 };
        }
    }
    public void setVeh(int v) {
        gVeh = v;
        int m = v >= 100 ? CAR : v;
        fig = false; figCtl = false;
        setMode(m);
        pcar = null; onGround = true; crashed = false;
        air = false;
        if (mode == CAR || mode == MOTO || mode == BIKE || mode == WALK || mode == ROBOT || mode == RC) u = ground(e, n);
        tool = defaultTool();
    }
    int defaultTool() {
        if (gVeh == V_BAGR) return T_DIG;
        if (gVeh == V_FIRE) return T_WATER;
        if (scen == S_DEFENSE || scen == S_FREE && (mode == HELI || mode == JET)) return T_ROCKET;
        if (scen == S_MARBLE) return T_MARBLE;
        if (scen == S_FREE) return mode == WALK ? T_ROCKET : T_NONE;
        return T_NONE;
    }
    /** Nástroje dostupné v tomto scénáři / stroji (pro tlačítko 🔧). */
    public int[] tools() {
        if (scen == S_FREE) {
            if (gVeh == V_BAGR) return new int[] { T_DIG, T_BUILD, T_ROCKET };
            if (gVeh == V_FIRE) return new int[] { T_WATER, T_FLAME, T_ROCKET, T_BUILD };
            if (mode == HELI || mode == JET || mode == DRONE || mode == PLANE) return new int[] { T_ROCKET, T_WATER, T_MARBLE };
            return new int[] { T_ROCKET, T_FLAME, T_WATER, T_MARBLE, T_BUILD };
        }
        if (scen == S_FIRE) return new int[] { T_WATER };
        if (scen == S_DEFENSE) return new int[] { T_ROCKET };
        if (scen == S_MARBLE) return new int[] { T_MARBLE };
        if (gVeh == V_BAGR) return new int[] { T_DIG };
        return new int[0];
    }
    public void nextTool() {
        int[] t = tools(); if (t.length == 0) { tool = T_NONE; return; }
        int k = 0; for (int i = 0; i < t.length; i++) if (t[i] == tool) k = i + 1;
        tool = t[k % t.length];
        say(T_ICON[tool] + " " + T_NAME[tool] + (tool == T_BUILD ? ": " + BUILD_NAME[buildKind] : ""));
    }
    public void nextBuild() { buildKind = (buildKind + 1) % BUILD.length; say("🧱 " + BUILD_NAME[buildKind]); }
    public boolean mpOn() { return multi != null && multi.on; }
    int mpPeers() { return multi == null ? 0 : multi.players(System.currentTimeMillis()).size(); }

    // ================================================================ háčky simulace
    @Override double gameAdj(double ee, double nn, double h) { return game && gw != null ? gw.height(ee, nn, h) : h; }
    @Override int gameMeshRes(int m, double e0, double n0, double L, double dist) {
        if (!game || gw == null) return 0;
        boolean det = gw.detail(e0, n0, L);
        if (gw.arena) { if (dist < 160 && L <= 80) return 32; if (dist < 450 || det) return 16; return Math.max(m, 8); }
        return det && dist < 500 ? 32 : 0;
    }
    @Override public void savePrefs() { if (!game) super.savePrefs(); }
    @Override List<String> hudText() { if (game && !demo) return new ArrayList<String>(); return super.hudText(); }
    @Override public double waterDepth(double ee, double nn) { if (game && gw != null && gw.arena) return Math.max(0, -ground(ee, nn)); return super.waterDepth(ee, nn); }
    @Override double[] surfaceGrip(double ee, double nn) { if (game && gw != null && gw.arena) return gw.grip(ee, nn); return super.surfaceGrip(ee, nn); }
    @Override boolean hitsBuilding(double ee, double nn, double z0, double z1, double rr) {
        if (game) {
            for (GObj o : solids(ee, nn, rr)) {
                if (o.gone || !solid(o)) continue;
                double b = objBase(o);
                double top = o.ruin ? b + Math.min(o.h, 2.2) : b + o.h;
                if (z1 < b || z0 > top) continue;
                if (inObj(o, ee, nn, rr)) return true;
            }
            if (gw.arena) { double g = gw.arenaH(ee, nn); return g < -0.45 && z0 < 0.4; }   // moře: dál nevjedeš (ani policie)
        }
        return super.hitsBuilding(ee, nn, z0, z1, rr);
    }
    @Override Model3D.Mesh model() {
        if (game) {
            boolean ph = (SystemClock_now() % 700) < 350;
            if (gVeh == V_BAGR && mode == CAR) return GameMeshes.bagr();
            if (gVeh == V_FIRE && mode == CAR) return GameMeshes.fireTruck(ph);
            if (gVeh == V_POLICE && mode == CAR) return ph ? Model3D.M_POLICE_A : Model3D.M_POLICE_B;
        }
        return super.model();
    }
    // obrana: cíle letí na kupoli
    boolean defense() { return game && scen == S_DEFENSE && dome != null && !dome.gone && gRunning; }
    @Override double[] raidCenterFor(Threat t) { return defense() ? new double[] { dome.e, dome.n } : super.raidCenterFor(t); }
    @Override double[] preyFor(Threat t) { return defense() ? new double[] { dome.e, dome.n, objBase(dome) + 5, 16 } : super.preyFor(t); }
    @Override double[] preyVelFor(Threat t) { return defense() ? new double[] { 0, 0, 0 } : super.preyVelFor(t); }
    @Override boolean preyOnFor(Threat t) { return defense() || super.preyOnFor(t); }
    @Override void preyHit(String why) {
        if (defense()) { baseHp -= 12; burst(K_SPARK, dome.e, dome.n, objBase(dome) + 8, 30, 12, 1.2, 0.3, 0xFFFFD54F); say("Kupole zasažena! " + Math.max(0, Math.round(baseHp)) + " %"); if (audio != null) audio.bang++; return; }
        super.preyHit(why);
    }
    @Override int mpFlags() { return super.mpFlags() | (game && gameOut ? SimMulti.F_OUT : 0) | (game && (partyHost || partyGuest) ? SimMulti.F_PARTY : 0); }

    // ================================================================ textura ostrova
    final LinkedHashMap<Long, Bitmap> texCache = new LinkedHashMap<Long, Bitmap>(256, 0.75f, true) {
        protected boolean removeEldestEntry(Map.Entry<Long, Bitmap> en) { if (size() > 420) { texB.remove(en.getKey()); return true; } return false; }
    };
    final HashMap<Long, double[]> texB = new HashMap<Long, double[]>();
    int texBudget; long texFrame; volatile boolean texReset;
    @Override Bitmap gameTile(int lvl, int tx, int ty, double e0, double n0, double L) {
        if (!game || gw == null || !gw.arena) return null;
        if (texReset) { texReset = false; texCache.clear(); texB.clear(); }
        if (lastT != texFrame) { texFrame = lastT; texBudget = 5; }
        long key = ((long) lvl << 50) ^ ((long) tx << 25) ^ ty;
        Bitmap b = texCache.get(key);
        int want = Math.max(16, Math.min(128, Integer.highestOneBit((int) Math.max(1, L / 0.32))));
        if (!gw.cacheReady()) want = Math.min(want, 32);
        if (b != null && (b.getWidth() >= want || texBudget <= 0)) return b;
        int px = texBudget > 0 ? want : 16;
        if (texBudget > 0) texBudget--;
        int[] cl = new int[px * px];
        for (int j = 0; j < px; j++) for (int i = 0; i < px; i++) cl[j * px + i] = gw.color(e0 + L * (i + 0.5) / px, n0 - L * (j + 0.5) / px);
        Bitmap nb = Bitmap.createBitmap(cl, px, px, Bitmap.Config.ARGB_8888);
        texCache.put(key, nb); texB.put(key, new double[] { e0, n0, L });
        return nb;
    }
    /** Po úpravě terénu: dlaždice textury v okolí se vykreslí znovu (vykopaná hlína, kráter). */
    void dirtyTex(double pe, double pn, double r) {
        java.util.Iterator<Map.Entry<Long, double[]>> it = texB.entrySet().iterator();
        while (it.hasNext()) { Map.Entry<Long, double[]> en = it.next(); double[] q = en.getValue();
            if (q[0] < pe + r && q[0] + q[2] > pe - r && q[1] > pn - r && q[1] - q[2] < pn + r) { texCache.remove(en.getKey()); it.remove(); } }
    }

    // ================================================================ stav scénářů (logika v SimGamePlay)
    boolean air, gameOut; double airU, airVu, airT, airSpin, lastYawAir;
    int rescued, aboard, delivered, fireLost, fireSaved, goalsA, goalsB, ringNext, lap; boolean carrying; double stuntCombo = 1, comboT, fireNext;
    long tagIt; double notItT, tagImmune;
    boolean partyHost, partyGuest; long partyHostId;
    abstract void spawnTraffic(); abstract void spawnPeds(); abstract void loadBuilt(); abstract void scatterCoins(int n);
    abstract void spawnThief(); abstract void spawnDerby(int i); abstract void setupRace(); abstract void newPackage(); abstract void setupSoccer();
    abstract void setupTag(); abstract void setupRescue(); abstract void setupMarbles(); abstract void partyStart();
}
