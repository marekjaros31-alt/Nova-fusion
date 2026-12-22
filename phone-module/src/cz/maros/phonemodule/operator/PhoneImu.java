package cz.maros.phonemodule.operator;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.SystemClock;

/**
 * IMU tohoto telefonu pro panel Vize, když je zdrojem obrazu jeho vlastní kamera: z vektoru rotace (akcelerometr, gyroskop,
 * kompas) kurz osy kamery, sklon dolů a náklon obrazu. Počítá s otočením obrazu (držení na šířku / na výšku) i orientací čipu.
 */
final class PhoneImu implements SensorEventListener {
    private final SensorManager sm; private final Sensor rv;
    private final float[] R = new float[9];
    volatile double hdg, pitchDown, roll; volatile long at; volatile boolean front;
    private double[] right = { 1, 0, 0 }, down = { 0, -1, 0 };

    PhoneImu(Context c) { sm = (SensorManager) c.getSystemService(Context.SENSOR_SERVICE); rv = sm != null ? sm.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR) : null; }

    boolean available() { return rv != null; }

    /** sensorOrientation = SENSOR_ORIENTATION čipu (0/90/180/270), rotDeg = otočení obrazu v LocalCam. */
    void setCamera(int sensorOrientation, int rotDeg, boolean frontCam) {
        double[][] a = axes(sensorOrientation, rotDeg); right = a[0]; down = a[1]; front = frontCam;
    }

    /** Osy obrazu (vpravo, dolů) v souřadnicích telefonu (X vpravo, Y nahoru, Z z displeje) pro zadní kameru. */
    static double[][] axes(int so, int rot) {
        double t = Math.toRadians(((rot - so) % 360 + 360) % 360), c = Math.round(Math.cos(t)), s = Math.round(Math.sin(t));
        return new double[][] { { c, s, 0 }, { s, -c, 0 } };
    }

    void start() { if (rv != null) sm.registerListener(this, rv, SensorManager.SENSOR_DELAY_GAME); }
    void stop() { if (sm != null) sm.unregisterListener(this); at = 0; }
    boolean fresh() { return at != 0 && SystemClock.uptimeMillis() - at < 500; }

    public void onAccuracyChanged(Sensor s, int a) { }

    public void onSensorChanged(SensorEvent e) {
        float[] v = e.values;
        if (v.length > 4) { float[] q = { v[0], v[1], v[2], v[3] }; v = q; }               // některé telefony posílají 5 hodnot
        SensorManager.getRotationMatrixFromVector(R, v);
        double[] o = orient(R, right, down, front);
        hdg = o[0]; pitchDown = o[1]; roll = o[2]; at = SystemClock.uptimeMillis();
    }

    /** {kurz osy kamery [° od severu], sklon dolů [°], náklon [°] jako CamModel.rollDeg}; R = telefon -> svět (východ, sever, nahoru). */
    static double[] orient(float[] R, double[] right, double[] down, boolean front) {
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
