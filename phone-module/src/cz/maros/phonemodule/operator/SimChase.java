package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import java.util.Locale;

/**
 * Honička v simulaci (spouští se tlačítkem Honička, stejně jako Nálet): policejní auta a vrtulník s reflektorem
 * pronásledují to, co právě řídíš. Auta jezdí po terénu kolem budov (OSM i modely nemovitostí), vrtulník svítí
 * reflektorem; schovat se dá pod střechu nebo za budovu. Logika v {@link ChaseAi}.
 */
abstract class SimChase extends SimCombat {
    SimChase(Context c, double lat, double lon) { super(c, lat, lon); }

    public boolean chase;
    public int chaseCars = 3; public boolean chaseHeli = true;
    ChaseAi ai;
    private double cpE = Double.NaN, cpN, cpU, cvE, cvN, cvU;

    final ChaseAi.World world = new ChaseAi.World() {
        public boolean blocked(double ee, double nn, double r) { double g = ground(ee, nn); return hitsBuilding(ee, nn, g + 0.4, g + 2.0, r); }
        public double ground(double ee, double nn) { return SimChase.this.ground(ee, nn); }
        public boolean los(double ae, double an, double au, double be, double bn, double bu) {
            double d = Math.sqrt((be - ae) * (be - ae) + (bn - an) * (bn - an) + (bu - au) * (bu - au)); int k = Math.max(4, Math.min(80, (int) (d / 2)));
            for (int i = 1; i < k; i++) { double f = i / (double) k, e1 = ae + (be - ae) * f, n1 = an + (bn - an) * f, u1 = au + (bu - au) * f;
                if (hitsBuilding(e1, n1, u1 - 0.3, u1 + 0.3, 0.2) || u1 < SimChase.this.ground(e1, n1) - 0.5) return false; }
            return true;
        }
    };

    /** Zapnout / vypnout honičku (počet aut 1–6, vrtulník ano/ne). */
    public void setChase(boolean on) {
        if (on && (mode == FREE || camMode(mode))) { msg("Honička: nejdřív si vyber, co řídíš (dron, auto, robot, letadlo…)"); on = false; }
        chase = on;
        if (on) {
            ai = new ChaseAi(Math.max(1, Math.min(6, chaseCars)), chaseHeli, System.nanoTime());
            double[] q = prey(); ai.roads = buildRoads(q[0], q[1], 700); roadE = q[0]; roadN = q[1]; roadT = 5; ai.reset(q[0], q[1], world); cpE = Double.NaN;
            msg("HONIČKA: policie tě zadrží, jen když tvé vozidlo zastaví a zablokuje. Vrtulník tě hledá reflektorem a hlásí polohu – schovej se a 30 s tě nikdo nesmí vidět = útěk.");
        } else { ai = null; msg("Honička ukončena"); }
        if (audio != null) { audio.police = 0; audio.rotor = 0; }
    }

    @Override void stepShots(double dt) {
        super.stepShots(dt);
        stepChase(dt);
        stepRace();
    }
    void stepChase(double dt) {
        ChaseAi a = ai;
        if (!chase || a == null) { if (audio != null) { audio.police = 0; audio.rotor = 0; } return; }
        if (mode == FREE || camMode(mode)) return;
        double[] q = prey();
        if (!Double.isNaN(cpE) && dt > 1e-4) {                                 // rychlost cíle, vyhlazená
            double k = Math.min(1, dt * 3);
            cvE += ((q[0] - cpE) / dt - cvE) * k; cvN += ((q[1] - cpN) / dt - cvN) * k; cvU += ((q[2] - cpU) / dt - cvU) * k;
            if (Math.abs(cvE) > 400 || Math.abs(cvN) > 400 || Math.abs(cvU) > 200) cvE = cvN = cvU = 0;
        }
        cpE = q[0]; cpN = q[1]; cpU = q[2];
        roadT -= dt;
        if (roadT <= 0 || Math.hypot(q[0] - roadE, q[1] - roadN) > 250) { roadT = 5; roadE = q[0]; roadN = q[1]; a.roads = buildRoads(q[0], q[1], 700); }
        boolean was = a.caughtT > 0;
        a.player = mode == CAR ? pcar : null;
        double ve = cvE, vn = cvN;
        if (mode == CAR && pcar != null) { ve = pcar.ve(); vn = pcar.vn(); }
        int r = a.step(dt, q[0], q[1], q[2], ve, vn, cvU, q[3], world);
        if (mode == CAR && pcar != null) syncCar();                             // náraz policie posunul / roztočil auto hráče
        if (r == 1) msg(String.format(Locale.US, "ZADRŽEN – %s · vydržel jsi %d:%02d (rekord %d:%02d) · nové kolo za 3 s", a.caughtBy, (int) a.t / 60, (int) a.t % 60, (int) a.best / 60, (int) a.best % 60));
        if (r == 2) msg(String.format(Locale.US, "UNIKL JSI! Policie tě ztratila po %d:%02d · útěků %d · nové kolo za 3 s", (int) a.t / 60, (int) a.t % 60, a.escaped));
        if (r != 0 && audio != null) audio.bang++;
        if (was && a.caughtT <= 0) { a.reset(q[0], q[1], world); }
        if (audio != null) {                                                    // siréna a rotor podle vzdálenosti a směru vůči kameře
            double nd = 1e9; ChaseAi.Car nc = null;
            for (ChaseAi.Car c : a.cars) { double dd = Math.hypot(c.e - cx, c.n - cy); if (dd < nd) { nd = dd; nc = c; } }
            audio.police = (float) Math.max(0, 1 - nd / 250); audio.policePan = nc == null ? 0 : pan(nc.e, nc.n);
            double hd = Math.sqrt((a.he - cx) * (a.he - cx) + (a.hn - cy) * (a.hn - cy) + (a.hu - cz) * (a.hu - cz));
            audio.rotor = a.heliOn ? (float) Math.max(0, 1 - hd / 400) : 0; audio.rotorPan = pan(a.he, a.hn);
        }
    }
    private double roadT, roadE, roadN;
    /** Silniční síť z OSM dlaždic kolem (e, n) do poloměru rad [m] – jen silnice pro auta (dálnice … obslužné / polní). */
    RoadGraph buildRoads(double ce, double cn, double rad) {
        if (osm == null) return null;
        RoadGraph g = new RoadGraph(); double x0 = wx(ce), y0 = wy(cn), rr = rad * k20;
        for (OsmLayer.Tile t : osm.around(x0, y0, rr)) for (OsmLayer.Road r : t.r) {
            if (r.kind > 5 || r.x == null || r.x.length < 2) continue;
            if (r.x1 < x0 - rr || r.x0 > x0 + rr || r.y1 < y0 - rr || r.y0 > y0 + rr) continue;
            double[] es = new double[r.x.length], ns = new double[r.x.length];
            for (int i = 0; i < es.length; i++) { es[i] = (r.x[i] - ox) / k20; ns[i] = -(r.y[i] - oy) / k20; }
            g.addRoad(es, ns);
        }
        return g.nn > 1 ? g : null;
    }
    float pan(double ee, double nn) { double rel = (Math.atan2(ee - cx, nn - cy) / D2R - cyaw) * D2R; return (float) Math.sin(rel); }

    @Override void drawRaid(Canvas c) {
        super.drawRaid(c);
        drawChase(c);
        drawRace(c);
    }
    private final float[] cp = new float[3];
    void drawChase(Canvas c) {
        ChaseAi a = ai; if (!chase || a == null) return;
        double[] l = sunVec();
        boolean ph = (SystemClock_now() % 700) < 350;
        txt.setTextSize(11 * d);
        for (ChaseAi.Car car : a.cars) {
            double g = ground(car.e, car.n), dd = Math.sqrt((car.e - cx) * (car.e - cx) + (car.n - cy) * (car.n - cy) + (g - cz) * (g - cz));
            double ahead = ground(car.e + Math.cos(car.yaw) * 1.5, car.n + Math.sin(car.yaw) * 1.5), behind = ground(car.e - Math.cos(car.yaw) * 1.5, car.n - Math.sin(car.yaw) * 1.5);
            double pitch = Math.atan2(ahead - behind, 3) / D2R;
            if (dd < 1500) {
                Model3D.anim(car.wheel * 0.33, -car.d.steer, 0, 0, 0);
                try { Model3D.draw(c, p, pth, projector, cx, cy, cz, ph ? Model3D.M_POLICE_A : Model3D.M_POLICE_B, car.e, car.n, g, car.hdg(), pitch + car.pitch, car.roll, 1, l[0], l[1], l[2]); } finally { Model3D.animOff(); }
            }
            if (dd > 25 && proj(car.e, car.n, g + 2.2, cp)) marker(c, cp[0], cp[1], String.format(Locale.US, dd < 1000 ? "POLICIE %.0f m" : "POLICIE %.1f km", dd < 1000 ? dd : dd / 1000), ph ? 0xFF448AFF : 0xFFFF5252);
        }
        if (a.heliOn) {
            double hdg = 90 - a.hyaw / D2R, fy = Math.sin(a.hyaw), fx = Math.cos(a.hyaw);
            double fwdV = a.hve * fx + a.hvn * fy, latV = -a.hve * fy + a.hvn * fx;     // náklon podle rychlosti
            double pitch = -clamp(fwdV * 0.5, -15, 15), roll = clamp(latV * 0.5, -15, 15);
            double hd = Math.sqrt((a.he - cx) * (a.he - cx) + (a.hn - cy) * (a.hn - cy) + (a.hu - cz) * (a.hu - cz));
            boolean st = (SystemClock_now() % 1000) < 90;
            drawBeam(c, a, hdg, pitch, roll);
            if (hd < 2500) {
                Model3D.draw(c, p, pth, projector, cx, cy, cz, st ? Model3D.M_PHELI_A : Model3D.M_PHELI_B, a.he, a.hn, a.hu, hdg, pitch, roll, 1, l[0], l[1], l[2]);
                Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.heliRotor(a.rotor), a.he, a.hn, a.hu, hdg, pitch, roll, 0.75, l[0], l[1], l[2]);
            }
            if (hd > 40 && proj(a.he, a.hn, a.hu + 3, cp)) marker(c, cp[0], cp[1], String.format(Locale.US, "VRTULNÍK %.0f m", hd), 0xFF80D8FF);
        }
        if (a.caughtT <= 0) {                                                   // stav: vidí tě / hledají / útěk
            float w = getWidth(), y = getHeight() * 0.22f;
            String s; int col; float f;
            if (a.seen) { s = a.heliSees ? "VRTULNÍK TĚ VIDÍ – hlásí polohu autům" : "POLICIE TĚ VIDÍ"; col = 0xFFFFEB3B; f = 1; }
            else { s = String.format(Locale.US, "Hledají tě… útěk za %.0f s", Math.max(0, ChaseAi.ESCAPE_T - a.unseen)); col = 0xFF80CBC4; f = (float) (a.unseen / ChaseAi.ESCAPE_T); }
            p.setStyle(Paint.Style.FILL); p.setColor(0x66000000); c.drawRect(w / 2 - 130 * d, y - 8 * d, w / 2 + 130 * d, y + 22 * d, p);
            p.setColor((col & 0x00FFFFFF) | 0xEE000000); c.drawRect(w / 2 - 120 * d, y - 2 * d, w / 2 - 120 * d + 240 * d * f, y + 4 * d, p);
            txt.setColor(col); txt.setTextSize(14 * d); c.drawText(s, w / 2 - txt.measureText(s) / 2, y + 18 * d, txt);
            if (a.stopT > 0.2) { txt.setColor(0xFFFF5252); txt.setTextSize(15 * d); String s2 = String.format(Locale.US, "ZABLOKOVÁN – UJEĎ! (%.1f s)", ChaseAi.ARREST_T - a.stopT); c.drawText(s2, w / 2 - txt.measureText(s2) / 2, y + 40 * d, txt); }
        }
        if (a.caughtT > 0) {
            float w = getWidth(), y = getHeight() * 0.4f;
            txt.setColor(a.escapedNow ? 0xFF69F0AE : 0xFF448AFF); txt.setTextSize(34 * d); String s = a.escapedNow ? "UNIKL JSI" : "ZADRŽEN"; c.drawText(s, w / 2 - txt.measureText(s) / 2, y, txt);
            txt.setTextSize(15 * d); s = String.format(Locale.US, "%s · vydržel jsi %d:%02d", a.caughtBy, (int) a.t / 60, (int) a.t % 60); c.drawText(s, w / 2 - txt.measureText(s) / 2, y + 24 * d, txt);
        }
        txt.setColor(Color.WHITE); txt.setTextSize(12 * d);
    }
    static long SystemClock_now() { return android.os.SystemClock.uptimeMillis(); }
    void marker(Canvas c, float x, float y, String s, int col) {
        float r = 6 * d; p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(col);
        c.drawCircle(x, y, r, p); p.setStyle(Paint.Style.FILL);
        txt.setColor(col); c.drawText(s, x + r + 3 * d, y + 4 * d, txt);
    }
    /** Kužel reflektoru (průsvitný) a světelná skvrna na terénu. */
    void drawBeam(Canvas c, ChaseAi a, double hdg, double pitch, double roll) {
        double[] sp = a.spot(world); if (sp == null) return;
        double sy = Math.sin(hdg * D2R), cyh = Math.cos(hdg * D2R);
        double ae = a.he + sy * 1.8, an = a.hn + cyh * 1.8, au = a.hu + 0.45;                 // reflektor pod přídí
        double r = Math.max(1.5, sp[3] * Math.tan(ChaseAi.BEAM));
        float[] ap = new float[3]; if (!proj(ae, an, au, ap)) return;
        int nseg = 20; float[] xs = new float[nseg], ys = new float[nseg]; int ok = 0;
        for (int i = 0; i < nseg; i++) {
            double t = 2 * Math.PI * i / nseg, e1 = sp[0] + r * Math.cos(t), n1 = sp[1] + r * Math.sin(t);
            if (proj(e1, n1, ground(e1, n1) + 0.1, cp)) { xs[ok] = cp[0]; ys[ok] = cp[1]; ok++; }
        }
        if (ok < 3) return;
        p.setStyle(Paint.Style.FILL);
        // kužel: vějíř od reflektoru k okraji skvrny
        int lit = a.heliSees ? 0x46 : 0x2C;
        p.setColor((lit << 24) | 0xFFF3C8);
        pth.reset(); pth.moveTo(ap[0], ap[1]);
        int lo = 0, hi = 0; for (int i = 1; i < ok; i++) { if (xs[i] < xs[lo]) lo = i; if (xs[i] > xs[hi]) hi = i; }
        pth.lineTo(xs[lo], ys[lo]);
        for (int i = 0; i < ok; i++) { int k = (lo + i) % ok; pth.lineTo(xs[k], ys[k]); if (k == hi) break; }
        pth.close(); c.drawPath(pth, p);
        // skvrna na zemi
        p.setColor(0x66FFF2B0);
        pth.reset(); pth.moveTo(xs[0], ys[0]); for (int i = 1; i < ok; i++) pth.lineTo(xs[i], ys[i]); pth.close(); c.drawPath(pth, p);
    }

    @Override String raidLine() {
        String r = super.raidLine();
        ChaseAi a = ai;
        if (!chase || a == null) return r;
        double[] q = prey();
        String dmg = mode == CAR && pcar != null && pcar.damage > 1 ? String.format(Locale.US, " · poškození %.0f %%", pcar.damage) : "";
        String cl = String.format(Locale.US, "HONIČKA %d:%02d · rekord %d:%02d · auto %.0f m · %s · zadržen %d× · útěk %d×%s", (int) a.t / 60, (int) a.t % 60, (int) a.best / 60, (int) a.best % 60, a.nearestCar(q[0], q[1]),
                a.seen ? (a.heliSees ? "vrtulník tě vidí" : "vidí tě") : String.format(Locale.US, "hledají (%.0f s)", a.unseen), a.caught, a.escaped, dmg);
        return r == null ? cl : r + " · " + cl;
    }
}
