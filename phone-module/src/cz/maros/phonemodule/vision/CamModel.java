package cz.maros.phonemodule.vision;

/**
 * Model kamery na robotu / dronu: dirkova komora (vodorovny zorny uhel) a montaz (vyska nad zemi, sklon dolu, natoceni vuci predku, naklon).
 * Souradnice robota: F vpred, R vpravo, D dolu; svet: E vychod, N sever, U nahoru, kurz = azimut po smeru hodin od severu
 * (stejne jako SLAM v MAROS Phone: x = vychod, y = sever).
 * Kamera dolu (dron, opticky tok): pitch = 90.
 */
public final class CamModel {
    public double hfovDeg = 62, heightM = 0.30, pitchDeg = 20, yawDeg = 0, rollDeg = 0;
    public int w = 320, h = 240;
    double fx, fy, cx, cy, sp, cp, sy, cyw, sr, cr;

    public CamModel() { update(); }

    public CamModel set(int w, int h) { this.w = w; this.h = h; return update(); }

    public CamModel update() {
        fx = (w / 2.0) / Math.tan(Math.toRadians(hfovDeg) / 2); fy = fx; cx = w / 2.0; cy = h / 2.0;
        sp = Math.sin(Math.toRadians(pitchDeg)); cp = Math.cos(Math.toRadians(pitchDeg));
        sy = Math.sin(Math.toRadians(yawDeg)); cyw = Math.cos(Math.toRadians(yawDeg));
        sr = Math.sin(Math.toRadians(rollDeg)); cr = Math.cos(Math.toRadians(rollDeg));
        return this;
    }

    public double fx() { return fx; }

    /** Paprsek pixelu v souradnicich robota {F, R, D} (nenormovany). */
    public double[] ray(double u, double v) {
        double x = (u - cx) / fx, y = (v - cy) / fy, z = 1;
        double xr = cr * x - sr * y, yr = sr * x + cr * y;                       // naklon kolem osy kamery
        double F = -yr * sp + z * cp, R = xr, D = yr * cp + z * sp;
        return new double[] { F * cyw - R * sy, F * sy + R * cyw, D };            // natoceni kamery vuci predku robota
    }

    /** Bod na zemi pro pixel: {vpred, vlevo} [m] v souradnicich robota, nebo null (nad horizontem / dal nez maxM). */
    public double[] ground(double u, double v, double maxM) {
        double[] r = ray(u, v);
        if (r[2] <= 1e-6) return null;
        double t = heightM / r[2];
        double f = r[0] * t, l = -r[1] * t;
        if (f * f + l * l > maxM * maxM) return null;
        return new double[] { f, l };
    }

    /** Bod v souradnicich robota {F, R, D} -> pixel {u, v}, nebo null (za kamerou). */
    public double[] projectBody(double F, double R, double D) {
        double F1 = F * cyw + R * sy, R1 = -F * sy + R * cyw;                    // zpet do os kamery
        double x = R1, y = -F1 * sp + D * cp, z = F1 * cp + D * sp;
        if (z < 0.05) return null;
        double xn = x / z, yn = y / z;
        double xu = cr * xn + sr * yn, yu = -sr * xn + cr * yn;
        return new double[] { cx + fx * xu, cy + fy * yu };
    }

    /** Svetovy bod (E, N, vyska U) -> pixel pro polohu robota (e, n, kurz azimut). */
    public double[] projectWorld(double E, double N, double U, double e, double n, double hdgDeg) {
        double h = Math.toRadians(hdgDeg), s = Math.sin(h), c = Math.cos(h), dE = E - e, dN = N - n;
        double F = dE * s + dN * c, R = dE * c - dN * s;
        return projectBody(F, R, heightM - U);
    }

    /** Svetovy smer paprsku pixelu {dE, dN, dU} a pocatek {e, n, heightM}. */
    public double[] worldRay(double u, double v, double e, double n, double hdgDeg) {
        double[] r = ray(u, v);
        double h = Math.toRadians(hdgDeg), s = Math.sin(h), c = Math.cos(h);
        return new double[] { e, n, heightM, r[0] * s + r[1] * c, r[0] * c - r[1] * s, -r[2] };
    }

    /** Rotace kamery (osy OpenCV: x vpravo, y dolů, z vpřed) -> svět {východ, sever, nahoru} po sloupcích, 9 čísel po řádcích (MASt3R-SLAM). */
    public double[] camToWorld(double hdgDeg) {
        double[] r0 = ray(cx, cy), rx = ray(cx + fx, cy), ry = ray(cx, cy + fy);
        double h = Math.toRadians(hdgDeg), s = Math.sin(h), c = Math.cos(h);
        double[][] col = { { rx[0] - r0[0], rx[1] - r0[1], rx[2] - r0[2] }, { ry[0] - r0[0], ry[1] - r0[1], ry[2] - r0[2] }, r0 };
        double[] m = new double[9];
        for (int k = 0; k < 3; k++) { double F = col[k][0], R = col[k][1], D = col[k][2]; m[k] = F * s + R * c; m[3 + k] = F * c - R * s; m[6 + k] = -D; }
        return m;
    }

    /** Radek horizontu (y pixelu) pro stred obrazu; body pod nim mohou lezet na zemi. */
    public double horizonV() { return cy - fy * Math.tan(Math.toRadians(pitchDeg)); }
}
