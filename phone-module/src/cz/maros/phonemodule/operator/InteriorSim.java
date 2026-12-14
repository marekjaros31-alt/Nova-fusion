package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Simulace pohybu uvnitr domu: virtualni robot (jen po patre) nebo dron (i mezi patry schodistem). Planovani cesty
 * A* po mrizce prekazek patra (Props.path), u dronu pres schodiste (mistnost "Schodiště…" na obou patrech): dolet
 * ke schodum, stoupani / klesani, dolet k cili. Pohyb: sledovani cesty (pure pursuit) s omezenim rychlosti, zrychleni
 * a otaceni, zpomaleni v zatackach a pred cilem; simulovany lidar (paprsky po mrizce). Ciste Java (testy na PC).
 */
public final class InteriorSim {
    public static final int ROBOT = 0, DRONE = 1;

    /** Usek planu: na patre (cesta) nebo svisly presun (schodiste). */
    public static final class Leg {
        public int storey;
        public double[] pts;            // x, y, … (na patre) nebo {x, y} (svisle)
        public boolean vertical;
        public int toStorey;
        public double len;
    }

    public final Props.Prop p;
    public int vehicle = ROBOT;
    public double speedMax = 0.5, turnMax = 90, accel = 0.5, radius = 0.25;     // robot: 0,5 m/s, 90 st/s
    // stav
    public double x = Double.NaN, y, z, hdg = 90;                                // hdg = matematicky uhel v modelu [st]
    public int storey;
    public double v, odo, t;
    public boolean running, done;
    public String msg = "";
    public final List<Leg> legs = new ArrayList<Leg>();
    public int leg, seg;
    public double gx = Double.NaN, gy;
    public int gStorey;
    public final List<String> roomsVisited = new ArrayList<String>();
    public float[] lidar = new float[0];                                         // vzdalenosti paprsku [m]
    public int lidarRays = 90;
    public double lidarMax = 8;

    public InteriorSim(Props.Prop p) { this.p = p; }

    public void setVehicle(int k) {
        vehicle = k;
        if (k == DRONE) { speedMax = 1.0; turnMax = 120; accel = 0.8; radius = 0.22; }     // maly dron do interieru
        else { speedMax = 0.5; turnMax = 90; accel = 0.5; radius = 0.25; }
    }

    private double floorZ(int st) { return p.model.storeys.isEmpty() ? p.model.minZ : p.model.storeys.get(Math.max(0, Math.min(p.model.storeys.size() - 1, st))).z; }

    public void place(int st, double px, double py) {
        for (double r = 0; r < 1.5 && p.blocked(st, px, py, vehicle == DRONE); r += 0.05)          // ne do steny
            for (int k = 0; k < 16; k++) { double a = k * Math.PI / 8, qx = px + Math.cos(a) * r, qy = py + Math.sin(a) * r; if (!p.blocked(st, qx, qy, vehicle == DRONE)) { px = qx; py = qy; break; } }
        storey = st; x = px; y = py; z = floorZ(st) + (vehicle == DRONE ? 1.2 : 0);
        v = 0; odo = 0; t = 0; legs.clear(); done = false; running = false; roomsVisited.clear(); msg = "";
        note();
    }

    /** Naplanovat cestu k cili; false = nejde (zprava v msg). */
    public boolean plan(int st, double tx, double ty) {
        gx = tx; gy = ty; gStorey = st;
        legs.clear(); leg = 0; seg = 0; done = false;
        if (Double.isNaN(x)) { msg = "Nejdřív zvol start"; return false; }
        if (st == storey) {
            double[] pp = Props.path(p, st, x, y, tx, ty, radius, vehicle == DRONE);
            if (pp == null) { msg = "Cesta nenalezena (zavřeno, překážka)"; return false; }
            legs.add(leg(st, pp));
        } else {
            if (vehicle == ROBOT) { msg = "Robot neumí schody – cíl je v jiném patře"; return false; }
            PropModel.Room a = stair(storey), b = stair(st);
            if (a == null || b == null) { msg = "Schodiště mezi patry nenalezeno"; return false; }
            double sx = (a.cx + b.cx) / 2, sy = (a.cy + b.cy) / 2;             // stred schodiste (pudorysy se kryji)
            double[] p1 = Props.path(p, storey, x, y, sx, sy, radius, true), p2 = Props.path(p, st, sx, sy, tx, ty, radius, true);
            if (p1 == null || p2 == null) { msg = "Cesta ke schodišti nebo od něj nenalezena"; return false; }
            legs.add(leg(storey, p1));
            Leg vl = new Leg(); vl.vertical = true; vl.storey = storey; vl.toStorey = st; vl.pts = new double[] { sx, sy }; vl.len = Math.abs(floorZ(st) - floorZ(storey));
            legs.add(vl);
            legs.add(leg(st, p2));
        }
        double L = 0; for (Leg l : legs) L += l.len;
        msg = String.format(Locale.US, "Plán: %.1f m, asi %s", L, eta(L));
        return true;
    }

    private Leg leg(int st, double[] pp) {
        Leg l = new Leg(); l.storey = st; l.pts = pp;
        for (int i = 2; i + 1 < pp.length; i += 2) l.len += Math.hypot(pp[i] - pp[i - 2], pp[i + 1] - pp[i - 1]);
        return l;
    }

    PropModel.Room stair(int st) {
        for (PropModel.Room r : p.model.rooms) if (r.storey == st && r.name.toLowerCase(Locale.ROOT).startsWith("schodi")) return r;
        return null;
    }

    public String eta(double m) { double s = m / speedMax * 1.15 + legs.size() * 2; return s < 90 ? String.format(Locale.US, "%.0f s", s) : String.format(Locale.US, "%.1f min", s / 60); }

    public double remaining() {
        if (leg >= legs.size()) return 0;
        Leg l = legs.get(leg);
        double r = 0;
        if (l.vertical) r += Math.abs(floorZ(l.toStorey) + 1.2 - z);
        else {
            int i = Math.min(seg + 1, l.pts.length / 2 - 1);
            r += Math.hypot(l.pts[i * 2] - x, l.pts[i * 2 + 1] - y);
            for (int k = i + 1; k < l.pts.length / 2; k++) r += Math.hypot(l.pts[k * 2] - l.pts[k * 2 - 2], l.pts[k * 2 + 1] - l.pts[k * 2 - 1]);
        }
        for (int k = leg + 1; k < legs.size(); k++) r += legs.get(k).len;
        return r;
    }

    /** Krok simulace o dt [s]. */
    public void step(double dt) {
        if (!running || done || leg >= legs.size()) { scan(); return; }
        t += dt;
        Leg l = legs.get(leg);
        if (l.vertical) {
            double tz = floorZ(l.toStorey) + 1.2, dz = tz - z;
            double vz = Math.signum(dz) * Math.min(Math.abs(dz) / dt, 0.6);
            z += vz * dt; odo += Math.abs(vz * dt);
            if (Math.abs(dz) < 0.02) { z = tz; storey = l.toStorey; leg++; seg = 0; note(); }
            msg = String.format(Locale.US, "%s patro %s", dz > 0 ? "Stoupám do" : "Klesám do", p.model.storeys.get(l.toStorey).name);
            scan();
            return;
        }
        int n = l.pts.length / 2;
        // pure pursuit: bod na ceste o look m dal
        double look = vehicle == DRONE ? 0.8 : 0.5;
        while (seg < n - 1 && Math.hypot(l.pts[seg * 2 + 2] - x, l.pts[seg * 2 + 3] - y) < look * 0.6) seg++;
        int tgt = Math.min(n - 1, seg + 1);
        double tx = l.pts[tgt * 2], ty = l.pts[tgt * 2 + 1];
        double dist = remainingLeg(l);
        double want = Math.toDegrees(Math.atan2(ty - y, tx - x));
        double err = wrap(want - hdg);
        double turn = Math.max(-turnMax * dt, Math.min(turnMax * dt, err));
        hdg = wrap(hdg + turn);
        // rychlost: robot zpomali pri velke chybe smeru (otaceni na miste), oba pred cilem
        double vt = speedMax * Math.max(0, Math.cos(Math.toRadians(Math.min(90, Math.abs(err)))));
        if (vehicle == ROBOT && Math.abs(err) > 50) vt = 0;
        vt = Math.min(vt, Math.sqrt(2 * accel * Math.max(0, dist - 0.05)));
        v += Math.max(-accel * 2 * dt, Math.min(accel * dt, vt - v));
        double nx = x + Math.cos(Math.toRadians(hdg)) * v * dt, ny = y + Math.sin(Math.toRadians(hdg)) * v * dt;
        if (p.blocked(storey, nx, ny, vehicle == DRONE)) { v = 0; msg = "Překážka – zastavuji"; running = false; scan(); return; }
        odo += Math.hypot(nx - x, ny - y);
        x = nx; y = ny;
        if (dist < 0.1 && v < 0.08) {
            seg = 0; leg++;
            if (leg >= legs.size()) { done = true; running = false; v = 0; msg = String.format(Locale.US, "V cíli – ujeto %.1f m za %.0f s", odo, t); }
        } else msg = String.format(Locale.US, "Jedu %.2f m/s · zbývá %.1f m · %s", v, remaining(), eta(remaining()));
        note();
        scan();
    }

    private double remainingLeg(Leg l) {
        int n = l.pts.length / 2, i = Math.min(seg + 1, n - 1);
        double r = Math.hypot(l.pts[i * 2] - x, l.pts[i * 2 + 1] - y);
        for (int k = i + 1; k < n; k++) r += Math.hypot(l.pts[k * 2] - l.pts[k * 2 - 2], l.pts[k * 2 + 1] - l.pts[k * 2 - 1]);
        return r;
    }

    private void note() {
        PropModel.Room r = p.roomAt(x, y, storey);
        String nm = r != null ? r.name : null;
        if (nm != null && (roomsVisited.isEmpty() || !roomsVisited.get(roomsVisited.size() - 1).equals(nm))) roomsVisited.add(nm);
    }

    /** Simulovany lidar: paprsky po 4 st (od smeru jizdy) po mrizce prekazek patra. */
    public void scan() {
        if (Double.isNaN(x)) return;
        if (lidar.length != lidarRays) lidar = new float[lidarRays];
        for (int i = 0; i < lidarRays; i++) {
            double a = Math.toRadians(hdg + i * 360.0 / lidarRays), c = Math.cos(a), s = Math.sin(a);
            double r = 0.15;
            while (r < lidarMax && !p.blocked(storey, x + c * r, y + s * r, vehicle == DRONE)) r += 0.05;
            lidar[i] = (float) Math.min(r, lidarMax);
        }
    }

    static double wrap(double a) { a %= 360; if (a > 180) a -= 360; if (a < -180) a += 360; return a; }
}
