package cz.maros.phonemodule.operator;

/** Orientace osy kamery telefonu z matice rotace (čistá Java: Vize, panel IMU, testy na PC). */
public final class ImuMath {
    private ImuMath() { }
    /** Osy obrazu (vpravo, dolů) v souřadnicích telefonu (X vpravo, Y nahoru, Z z displeje) pro zadní kameru. */
    public static double[][] axes(int so, int rot) {
        double t = Math.toRadians(((rot - so) % 360 + 360) % 360), c = Math.round(Math.cos(t)), s = Math.round(Math.sin(t));
        return new double[][] { { c, s, 0 }, { s, -c, 0 } };
    }

    /** {kurz osy kamery [° od severu], sklon dolů [°], náklon [°] jako CamModel.rollDeg}; R = telefon -> svět (východ, sever, nahoru). */
    public static double[] orient(float[] R, double[] right, double[] down, boolean front) {
        double fz = front ? 1 : -1;
        double fE = R[2] * fz, fN = R[5] * fz, fU = R[8] * fz;
        double h;
        if (Math.abs(fU) < 0.85) h = Math.toDegrees(Math.atan2(fE, fN));
        else {                                                                              // kamera skoro svisle: kurz podle horní hrany obrazu
            double uE = -(R[0] * down[0] + R[1] * down[1] + R[2] * down[2]), uN = -(R[3] * down[0] + R[4] * down[1] + R[5] * down[2]);
            if (fU < 0) h = Math.toDegrees(Math.atan2(uE, uN)); else h = Math.toDegrees(Math.atan2(-uE, -uN));
        }
        double pd = -Math.toDegrees(Math.asin(Math.max(-1, Math.min(1, fU))));
        double ur = R[6] * right[0] + R[7] * right[1] + R[8] * right[2], ud = R[6] * down[0] + R[7] * down[1] + R[8] * down[2];
        double rl = front ? 0 : Math.toDegrees(Math.atan2(-ur, -ud));
        return new double[] { (h + 360) % 360, pd, rl };
    }
}
