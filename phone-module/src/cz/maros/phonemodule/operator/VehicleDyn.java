package cz.maros.phonemodule.operator;

/**
 * Dynamika auta jako tuhého tělesa v rovině: dvoustopý model zjednodušený na nápravy („bicykl“) s přenosem zatížení,
 * pneumatiky podle zjednodušené Pacejkovy „magic formula“ s třecí elipsou (kombinovaný skluz: plyn / brzda × zatáčení),
 * výkonem omezený motor, brzdy s rozdělením 65 / 35, ruční brzda na zadní nápravu, odpor vzduchu a valení, sklon terénu.
 * Srážky: auto × auto (oriented boxy, SAT, impuls s rotací a třením) a auto × budova (body obrysu, normála z okolí).
 * Souřadnice: x = východ, y = sever [m], psi = úhel od východu proti směru hodinek [rad]; rychlost vx (dopředu), vy (doleva)
 * v souřadnicích vozu, r = úhlová rychlost [rad/s].
 */
final class VehicleDyn {
    // --- parametry (výchozí: kombi střední třídy, 1 450 kg, 140 kW)
    double m = 1450, iz = 2400, a = 1.25, b = 1.45, h = 0.55;       // hmotnost, moment setrvačnosti, těžiště od náprav, výška těžiště
    double halfL = 2.35, halfW = 0.9;                                 // obrys pro srážky
    double mu = 1.05, cf = 95000, cr = 105000;                       // přilnavost, směrová tuhost pneumatik [N/rad]
    double power = 140000, fMax = 7600, brakeMax = 13000, cd = 0.42, crr = 0.012;
    double maxSteer = Math.toRadians(34), steerRate = Math.toRadians(220);
    double restitution = 0.22, frictionC = 0.45;
    boolean awd;                                                       // pohon všech kol (40 / 60)
    // --- stav
    double x, y, psi, vx, vy, r, steer;
    double ax, ay;                                                    // zrychlení v souřadnicích vozu (pro náklon a zvuk)
    double slipF, slipR;                                              // využití přilnavosti 0..>1 (smyk)
    double damage, lastImpact;                                        // poškození 0..100 %, síla posledního nárazu [m/s]
    // --- vstupy
    double throttle, brake, steerCmd; boolean handbrake, reverse;
    static final double G = 9.81;

    interface Ground { double slopeX(double x, double y); double slopeY(double x, double y); }   // dh/dx, dh/dy

    /** Rychlost [m/s] (se znaménkem). */
    double speed() { return vx; }
    double ve() { double c = Math.cos(psi), s = Math.sin(psi); return vx * c - vy * s; }
    double vn() { double c = Math.cos(psi), s = Math.sin(psi); return vx * s + vy * c; }
    void setWorldVel(double ve, double vn) { double c = Math.cos(psi), s = Math.sin(psi); vx = ve * c + vn * s; vy = -ve * s + vn * c; }

    /** Jeden krok (dt ≤ ~10 ms, volající rozdělí). */
    void step(double dt, Ground gr) {
        steer += clamp(steerCmd * maxSteer / (1 + vx * vx / 900) - steer, -steerRate * dt, steerRate * dt);   // ve vyšší rychlosti menší rejd
        double L = a + b;
        double gx = 0, gy = 0;
        if (gr != null) {                                              // tíha po svahu do souřadnic vozu
            double sx = gr.slopeX(x, y), sy = gr.slopeY(x, y), c = Math.cos(psi), s = Math.sin(psi);
            gx = -G * (sx * c + sy * s) / Math.sqrt(1 + sx * sx + sy * sy); gy = -G * (-sx * s + sy * c) / Math.sqrt(1 + sx * sx + sy * sy);
        }
        // svislé zatížení náprav s přenosem při zrychlení
        double fzF = m * G * b / L - m * ax * h / L, fzR = m * G * a / L + m * ax * h / L;
        fzF = Math.max(fzF, 0.15 * m * G); fzR = Math.max(fzR, 0.15 * m * G);
        // podélné síly: motor (zadní náhon omezený výkonem), brzdy
        double sv = Math.abs(vx), dir = reverse ? -1 : 1;
        double drive = throttle * Math.min(fMax, power / Math.max(3, sv)) * dir * (reverse ? 0.45 : 1);
        if (reverse && vx < -9) drive = 0;
        double bk = brake * brakeMax, sgn = vx > 0.05 ? 1 : vx < -0.05 ? -1 : 0;
        double fxF = -bk * 0.65 * sgn + (awd ? drive * 0.4 : 0), fxR = (awd ? drive * 0.6 : drive) - bk * 0.35 * sgn;
        if (handbrake) fxR -= 0.9 * mu * fzR * sgn;
        if (sgn == 0 && throttle < 0.02) { fxF = 0; fxR = 0; }
        // úhly skluzu a boční síly (magic formula, C = 1,35)
        double vxs = Math.max(sv, 1.5);
        double alphaF = Math.atan2(vy + a * r, vxs) - steer * (vx >= 0 ? 1 : -1), alphaR = Math.atan2(vy - b * r, vxs);
        double fyF = tire(alphaF, cf, mu * fzF), fyR = handbrake ? tire(alphaR, cr * 0.35, mu * fzR * 0.45) : tire(alphaR, cr, mu * fzR);
        // třecí elipsa: podélná síla ubírá boční
        double capF = mu * fzF, capR = mu * fzR;
        fxF = clamp(fxF, -capF, capF); fxR = clamp(fxR, -capR, capR);
        fyF *= Math.sqrt(Math.max(0, 1 - (fxF / capF) * (fxF / capF))); fyR *= Math.sqrt(Math.max(0, 1 - (fxR / capR) * (fxR / capR)));
        slipF = Math.abs(cf * alphaF) / capF; slipR = Math.max(Math.abs(cr * alphaR) / capR, Math.abs(fxR) / capR * (handbrake ? 1.5 : 1));   // >1 = smyk
        // pomalá jízda: tlumení boční rychlosti a rotace místo singulárních úhlů
        double cs = Math.cos(steer), sn = Math.sin(steer);
        double fx = fxF * cs - fyF * sn + fxR, fy = fxF * sn + fyF * cs + fyR;
        double mz = a * (fxF * sn + fyF * cs) - b * fyR;
        fx -= cd * vx * Math.abs(vx) + crr * m * G * sgn;
        if (sv < 0.4 && throttle < 0.02) { fx -= vx * m * 4; }           // dojezd do klidu bez cukání
        double axx = fx / m + gx, ayy = fy / m + gy;
        if (sv < 2) { double k = 1 - sv / 2; ayy -= vy * 6 * k; mz -= r * iz * 6 * k * (sv < 0.3 && Math.abs(steer) < 0.01 ? 1 : 0.4); }
        ax = axx; ay = ayy;
        vx += (axx + vy * r) * dt; vy += (ayy - vx * r) * dt; r += mz / iz * dt;
        double c = Math.cos(psi), s = Math.sin(psi);
        x += (vx * c - vy * s) * dt; y += (vx * s + vy * c) * dt; psi = wrap(psi + r * dt);
    }
    static double tire(double alpha, double cAlpha, double fzMu) {
        double C = 1.35, D = fzMu, B = cAlpha / (C * D);
        return -D * Math.sin(C * Math.atan(B * alpha));
    }

    // ------------------------------------------------------------ srážky
    /** Rohy obrysu (x, y × 4). */
    void corners(double[] o) {
        double c = Math.cos(psi), s = Math.sin(psi);
        double[] lx = { halfL, halfL, -halfL, -halfL }, ly = { halfW, -halfW, -halfW, halfW };
        for (int i = 0; i < 4; i++) { o[2 * i] = x + lx[i] * c - ly[i] * s; o[2 * i + 1] = y + lx[i] * s + ly[i] * c; }
    }
    /** Rychlost bodu (px, py) tělesa ve světě. */
    double[] pointVel(double px, double py) { double ve = ve(), vn = vn(); return new double[] { ve - r * (py - y), vn + r * (px - x) }; }
    void applyImpulse(double jx, double jy, double px, double py) {
        double ve = ve() + jx / m, vn = vn() + jy / m;
        r += ((px - x) * jy - (py - y) * jx) / iz;
        setWorldVel(ve, vn);
    }

    /** Srážka dvou aut (SAT na obdélnících); vrací rychlost nárazu [m/s] nebo 0. */
    static double collide(VehicleDyn A, VehicleDyn B) {
        double dx = B.x - A.x, dy = B.y - A.y, rr = Math.hypot(A.halfL, A.halfW) + Math.hypot(B.halfL, B.halfW);
        if (dx * dx + dy * dy > rr * rr) return 0;
        double[] ca = new double[8], cb = new double[8]; A.corners(ca); B.corners(cb);
        double[][] axes = { { Math.cos(A.psi), Math.sin(A.psi) }, { -Math.sin(A.psi), Math.cos(A.psi) }, { Math.cos(B.psi), Math.sin(B.psi) }, { -Math.sin(B.psi), Math.cos(B.psi) } };
        double best = Double.MAX_VALUE, nx = 0, ny = 0;
        for (double[] ax : axes) {
            double a0 = 1e18, a1 = -1e18, b0 = 1e18, b1 = -1e18;
            for (int i = 0; i < 4; i++) { double p = ca[2 * i] * ax[0] + ca[2 * i + 1] * ax[1]; a0 = Math.min(a0, p); a1 = Math.max(a1, p); p = cb[2 * i] * ax[0] + cb[2 * i + 1] * ax[1]; b0 = Math.min(b0, p); b1 = Math.max(b1, p); }
            double o = Math.min(a1, b1) - Math.max(a0, b0);
            if (o <= 0) return 0;                                         // oddělující osa: nedotýkají se
            if (o < best) { best = o; nx = ax[0]; ny = ax[1]; }
        }
        if (nx * dx + ny * dy < 0) { nx = -nx; ny = -ny; }                // normála od A k B
        // kontaktní bod: nejhlubší roh jednoho v druhém
        double px = 0, py = 0, dmax = -1e18;
        for (int i = 0; i < 4; i++) { double d = -((cb[2 * i] - A.x) * nx + (cb[2 * i + 1] - A.y) * ny); if (d > dmax) { dmax = d; px = cb[2 * i]; py = cb[2 * i + 1]; } }
        double dmaxA = -1e18, qx = 0, qy = 0;
        for (int i = 0; i < 4; i++) { double d = (ca[2 * i] - B.x) * nx + (ca[2 * i + 1] - B.y) * ny; if (d > dmaxA) { dmaxA = d; qx = ca[2 * i]; qy = ca[2 * i + 1]; } }
        if (dmaxA > dmax) { px = qx; py = qy; }
        // rozpojení podle hmotností
        double ia = 1 / A.m, ib = 1 / B.m, k = best / (ia + ib) * 1.0;
        A.x -= nx * k * ia; A.y -= ny * k * ia; B.x += nx * k * ib; B.y += ny * k * ib;
        double[] va = A.pointVel(px, py), vb = B.pointVel(px, py);
        double rvx = vb[0] - va[0], rvy = vb[1] - va[1], vn = rvx * nx + rvy * ny;
        if (vn >= 0) return 0;                                            // už se vzdalují
        double raN = (px - A.x) * ny - (py - A.y) * nx, rbN = (px - B.x) * ny - (py - B.y) * nx;
        double e = Math.min(A.restitution, B.restitution);
        double j = -(1 + e) * vn / (ia + ib + raN * raN / A.iz + rbN * rbN / B.iz);
        A.applyImpulse(-j * nx, -j * ny, px, py); B.applyImpulse(j * nx, j * ny, px, py);
        // tření v kontaktu
        va = A.pointVel(px, py); vb = B.pointVel(px, py);
        double tx = -ny, ty = nx, vt = (vb[0] - va[0]) * tx + (vb[1] - va[1]) * ty;
        double raT = (px - A.x) * ty - (py - A.y) * tx, rbT = (px - B.x) * ty - (py - B.y) * tx;
        double jt = clamp(-vt / (ia + ib + raT * raT / A.iz + rbT * rbT / B.iz), -j * 0.45, j * 0.45);
        A.applyImpulse(-jt * tx, -jt * ty, px, py); B.applyImpulse(jt * tx, jt * ty, px, py);
        double imp = -vn; A.hurt(imp); B.hurt(imp);
        return imp;
    }

    interface Solid { boolean inside(double x, double y); }
    private static final double[] OLX = { 1, 1, 1, 0, -1, -1, -1, 0 }, OLY = { 1, 0, -1, -1, -1, 0, 1, 1 };   // obrys: rohy a středy hran (× půl délky / šířky)
    /** Srážka s budovami: body obrysu uvnitř překážky se vytlačí ven, impuls s odrazem a třením. Vrací rychlost nárazu. */
    double collideStatic(Solid s) {
        double c = Math.cos(psi), sn = Math.sin(psi), maxImp = 0;
        double[] lx = OLX, ly = OLY;
        for (int it = 0; it < 2; it++) for (int i = 0; i < 8; i++) {
            double px = x + lx[i] * halfL * c - ly[i] * halfW * sn, py = y + lx[i] * halfL * sn + ly[i] * halfW * c;
            if (!s.inside(px, py)) continue;
            double nx = 0, ny = 0;                                        // normála: průměr volných směrů okolí
            for (int k = 0; k < 12; k++) { double an = Math.PI * 2 * k / 12, ex = Math.cos(an), ey = Math.sin(an);
                if (!s.inside(px + ex * 0.6, py + ey * 0.6)) { nx += ex; ny += ey; } }
            double nl = Math.hypot(nx, ny);
            if (nl < 1e-6) { nx = x - px; ny = y - py; nl = Math.hypot(nx, ny); if (nl < 1e-6) continue; }
            nx /= nl; ny /= nl;
            double depth = 0.05; for (double dd = 0.1; dd <= 1.2; dd += 0.1) { if (!s.inside(px + nx * dd, py + ny * dd)) { depth = dd; break; } depth = dd; }
            x += nx * depth; y += ny * depth; px += nx * depth; py += ny * depth;
            double[] v = pointVel(px, py); double vn = v[0] * nx + v[1] * ny;
            if (vn >= 0) continue;
            double rn = (px - x) * ny - (py - y) * nx, j = -(1 + restitution) * vn / (1 / m + rn * rn / iz);
            applyImpulse(j * nx, j * ny, px, py);
            v = pointVel(px, py); double tx = -ny, ty = nx, vt = v[0] * tx + v[1] * ty, rt = (px - x) * ty - (py - y) * tx;
            double jt = clamp(-vt / (1 / m + rt * rt / iz), -j * frictionC, j * frictionC);
            applyImpulse(jt * tx, jt * ty, px, py);
            maxImp = Math.max(maxImp, -vn);
        }
        if (maxImp > 0) hurt(maxImp);
        return maxImp;
    }
    void hurt(double imp) { lastImpact = Math.max(lastImpact, imp); if (imp > 3) damage = Math.min(100, damage + (imp - 3) * (imp - 3) * 0.35); }

    static double wrap(double a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }
    static double clamp(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }
}
