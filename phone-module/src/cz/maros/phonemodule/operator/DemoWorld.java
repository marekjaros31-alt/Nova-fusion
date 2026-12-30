package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.List;

/**
 * Cvicne mapy planovace misi: herni ostrov (GameWorld) a FPV park. Vysky, pevne prekazky a pudorys pro mapu a kontrolu trasy.
 * Souradnice jsou v mori (55,2 N 4,1 E), plan z cvicne mapy proto nejde nahrat do stroje, dokud se neumisti do reality. Cista Java (test DemoTest).
 */
public final class DemoWorld {
    public static final int REAL = 0, ISLAND = 1, PARK = 2, HALL = 3;
    public static final double LAT = 55.2, LON = 4.1, FLAT_H = GameWorld.FLAT_H;
    public static final String[] NAME = { "Skutečná mapa", "Cvičný ostrov", "FPV park", "Závodní hala" };
    static double lat(double n) { return LAT + n / FlightPlan.K; }
    static double lon(double e) { return LON + e / FlightPlan.kLon(LAT); }
    static double e(double lon) { return (lon - LON) * FlightPlan.kLon(LAT); }
    static double n(double lat) { return (lat - LAT) * FlightPlan.K; }

    /** Pevna prekazka: kruh (r > 0) nebo obdelnik otoceny o a [rad, od vychodu proti smeru hodin], vysky z0..z1 absolutne. */
    static final class Solid { double x, y, r, hx, hy, a, z0, z1, off; int kind, col;
        boolean in(double px, double py, double rr) {
            double dx = px - x, dy = py - y; if (r > 0) return dx * dx + dy * dy < (r + rr) * (r + rr);
            double c = Math.cos(a), s = Math.sin(a); return Math.abs(dx * c + dy * s - off) < hx + rr && Math.abs(-dx * s + dy * c) < hy + rr;
        }
    }
    public final int kind; final GameWorld gw; final FpvPark park; final List<Solid> solids = new ArrayList<Solid>();
    private final java.util.HashMap<Long, List<Solid>> grid = new java.util.HashMap<Long, List<Solid>>();
    private static DemoWorld[] made = new DemoWorld[4];
    /** Vytvori se jednou (ostrov asi sekundu, volat na pozadi). */
    static DemoWorld get(int k) { synchronized (DemoWorld.class) { if (made[k] == null) made[k] = new DemoWorld(k); return made[k]; } }
    static DemoWorld ready(int k) { return made[k]; }

    private DemoWorld(int k) {
        kind = k; gw = k == ISLAND ? new GameWorld(true) : null; park = k == PARK ? FpvPark.build() : k == HALL ? FpvPark.hall() : null;
        if (k == ISLAND) {
            gw.buildCache();
            for (double[] q : GameWorld.layout(42)) {
                Solid o = new Solid(); o.kind = (int) q[0]; o.x = q[1]; o.y = q[2]; o.a = Math.PI / 2 - Math.toRadians(q[3]); o.col = (int) (long) q[5]; double s = q[4], h;       // osa x telesa = smer hdg
                switch (o.kind) {                                                        // rozmery jako SimGame.oadd
                    case GameWorld.O_TREE: o.r = 1.8 * s; h = 7.5 * s; break;                  // i s korunou
                    case GameWorld.O_PINE: o.r = 1.5 * s; h = 9 * s; break;
                    case GameWorld.O_HOUSE: o.hx = 4 * s; o.hy = 3.5 * s; h = 7.8 * s; break;
                    case GameWorld.O_BIGHOUSE: o.hx = 6 * s; o.hy = 5 * s; h = 11.3 * s; break;
                    case GameWorld.O_HOSPITAL: o.hx = 9; o.hy = 7; h = 8.3; break;
                    case GameWorld.O_TOWER: o.hx = 8.75; o.hy = 5.3; h = 8.4; o.off = -1.75; break;
                    case GameWorld.O_FENCE: o.hx = 2.05; o.hy = 0.1; h = 1.1; break;
                    case GameWorld.O_LAMP: o.r = 0.15; h = 5.3; break;
                    case GameWorld.O_BENCH: o.hx = 0.28; o.hy = 0.9; h = 0.9; break;
                    case GameWorld.O_CRATE: o.hx = o.hy = 0.6; h = 1.2; break;
                    case GameWorld.O_BARREL: o.r = 0.42; h = 1.25; break;
                    case GameWorld.O_CONE: o.r = 0.22; h = 0.75; break;
                    default: continue;                                                 // branky: jen tyce
                }
                o.z0 = ground(o.x, o.y); o.z1 = o.z0 + h; add(o);
            }
            double se = GameWorld.STAD_E, sn = GameWorld.STAD_N, hl = GameWorld.STAD_HL, hw = GameWorld.STAD_HW;               // mantinel stadionu jako SimGame
            for (double x = -hl; x <= hl; x += 3) if (Math.abs(x) >= 9) { wall(se + x, sn + hw, false); wall(se + x, sn - hw, false); }
            for (double y = -hw + 1.5; y <= hw - 1.5; y += 3) if (Math.abs(y) >= 8.5) { wall(se - hl, sn + y, true); wall(se + hl, sn + y, true); }
        } else for (int b = 0; b < park.nb; b++) {
            Solid o = new Solid(); int i = b * 7; float[] q = park.box; o.x = q[i]; o.y = q[i + 1]; o.hx = q[i + 2]; o.hy = q[i + 3]; o.z0 = FLAT_H + q[i + 4]; o.z1 = FLAT_H + q[i + 5]; o.a = q[i + 6]; add(o);
        }
    }
    private void wall(double x, double y, boolean ns) { Solid o = new Solid(); o.kind = GameWorld.O_WALL; o.x = x; o.y = y; o.hx = 1.5; o.hy = 0.3; o.a = ns ? Math.PI / 2 : 0; o.z0 = ground(x, y); o.z1 = o.z0 + 1.1; add(o); }
    private void add(Solid o) {
        solids.add(o); double m = o.r > 0 ? o.r : Math.hypot(o.hx + Math.abs(o.off), o.hy); m += 3;
        for (int i = (int) Math.floor((o.x - m) / 16); i <= (int) Math.floor((o.x + m) / 16); i++) for (int j = (int) Math.floor((o.y - m) / 16); j <= (int) Math.floor((o.y + m) / 16); j++) { long k = GameWorld.ck(i, j); List<Solid> l = grid.get(k); if (l == null) grid.put(k, l = new ArrayList<Solid>()); l.add(o); }
    }
    double ground(double e, double n) { return gw != null ? gw.arenaH(e, n) : FLAT_H; }
    private List<Solid> at(double e, double n) { List<Solid> l = grid.get(GameWorld.ck((int) Math.floor(e / 16), (int) Math.floor(n / 16))); return l == null ? new ArrayList<Solid>() : l; }
    /** Naraz telesa o polomeru rr (nejvys 3 m) ve vysce u. */
    boolean hit(double e, double n, double u, double rr) { for (Solid o : at(e, n)) if (u + rr > o.z0 && u - rr < o.z1 && o.in(e, n, rr)) return true; return false; }
    /** Vrsek prekazky pod bodem nebo v jeho vysce; tramy nad nim (horni hrana brany) se nepocitaji. NaN = nic. */
    double top(double e, double n, double u) { double t = Double.NaN; for (Solid o : at(e, n)) if (o.z0 < u && o.in(e, n, 0) && !(o.z1 <= t)) t = o.z1; return t; }

    /** Prostredi pro Traj.resolve a kontrolu. */
    Traj.Env env() {
        return new Traj.Env3() {
            public double ground(double la, double lo) { return DemoWorld.this.ground(DemoWorld.e(lo), DemoWorld.n(la)); }
            public double top(double la, double lo) { return Double.NaN; }
            public double topAt(double la, double lo, double u) { return DemoWorld.this.top(DemoWorld.e(lo), DemoWorld.n(la), u); }
        };
    }
}
