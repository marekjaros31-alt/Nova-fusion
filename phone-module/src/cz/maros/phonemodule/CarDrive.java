package cz.maros.phonemodule;

/**
 * RC auto (Ackermann) pod navigací NavCore: povel NavCore (x = otáčení, y = plyn; jednotky diferenciálního robota 0,5 m/s a 120 °/s)
 * -> rejd a rychlost auta. Otočku na místě auto neumí: popojede s plným rejdem, a když je vpředu překážka, couvne s opačným rejdem
 * (jako robot007 car_follow). Kinematika: rychlost otáčení = v / rozvor · tan(rejd), servo a ESC se zpožděním. Bez Androidu (host test VrCarTest).
 */
public final class CarDrive {
    public double wheelbase = 0.26, maxSteerDeg = 28, vmax = 1.0, autoShare = 0.6, creep = 0.28;
    public double v, steer, w;                 // [m/s], [rad], [°/s]
    public double k = 1;                       // rychlost autonomie (overdrive 0,1-3)
    public int dir = 1, manoeuvres; long manAt;
    /** auto = NavCore řídí; frontMm = vzdálenost vpředu z lidaru (mm[0], mm[10], mm[350]; 0 = bez návratu). */
    public void step(float cx, float cy, boolean auto, int f0, int fL, int fR, long now, double dt, boolean on) {
        final double smax = Math.toRadians(maxSteerDeg), L = wheelbase; double vC, dC;
        if (!auto) { vC = cy * vmax; dC = cx * smax; }
        else {
            double vd = cy * vmax * autoShare * k, wd = Math.toRadians(cx * 120);
            if (Math.abs(vd) < 0.08 && Math.abs(wd) > 0.15) {
                int fr = (f0 > 0 && f0 < 550) || (fL > 0 && fL < 450) || (fR > 0 && fR < 450) ? -1 : 1;
                if (now - manAt > 2500 || (fr == -1 && dir == 1)) { if (dir != fr) manoeuvres++; dir = fr; manAt = now; }
                vC = creep * dir * Math.min(Math.max(k, 1), 2); dC = Math.signum(wd) * smax * dir;
            } else { vC = vd; dC = Math.max(-smax, Math.min(smax, Math.atan(wd * L / Math.max(0.2, Math.abs(vd))) * (vd < 0 ? -1 : 1))); }
        }
        if (!on) vC = 0;
        steer += (dC - steer) * (1 - Math.exp(-dt / 0.08));
        v += (vC - v) * (1 - Math.exp(-dt / 0.25));
        if (Math.abs(v) < 1e-3) v = 0;
        w = Math.toDegrees(v / L * Math.tan(steer));
    }
}
