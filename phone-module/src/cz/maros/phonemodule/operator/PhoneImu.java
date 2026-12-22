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

    private final Context ctx; private float zr, zp, decl; private double hOff;
    PhoneImu(Context c) { ctx = c.getApplicationContext(); sm = (SensorManager) c.getSystemService(Context.SENSOR_SERVICE); rv = sm != null ? sm.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR) : null; }

    boolean available() { return rv != null; }

    /** sensorOrientation = SENSOR_ORIENTATION čipu (0/90/180/270), rotDeg = otočení obrazu v LocalCam. */
    void setCamera(int sensorOrientation, int rotDeg, boolean frontCam) {
        double[][] a = axes(sensorOrientation, rotDeg); right = a[0]; down = a[1]; front = frontCam;
    }

    static double[][] axes(int so, int rot) { return ImuMath.axes(so, rot); }

    void start() {
        zr = OpImuCal.zeroRoll(ctx); zp = OpImuCal.zeroPitch(ctx); decl = OpImuCal.declination(ctx);   // nulování a sever z panelu IMU
        HeadingCal.init(ctx); hOff = HeadingCal.offset(OpImuCal.KEY);
        if (rv != null) sm.registerListener(this, rv, SensorManager.SENSOR_DELAY_GAME);
    }
    void stop() { if (sm != null) sm.unregisterListener(this); at = 0; }
    boolean fresh() { return at != 0 && SystemClock.uptimeMillis() - at < 500; }

    public void onAccuracyChanged(Sensor s, int a) { }

    public void onSensorChanged(SensorEvent e) {
        float[] v = e.values;
        if (v.length > 4) { float[] q = { v[0], v[1], v[2], v[3] }; v = q; }               // některé telefony posílají 5 hodnot
        SensorManager.getRotationMatrixFromVector(R, v);
        double[] o = orient(R, right, down, front);
        hdg = ((o[0] + decl + hOff) % 360 + 360) % 360; pitchDown = o[1] + zp; roll = o[2] - zr; at = SystemClock.uptimeMillis();
    }

    static double[] orient(float[] R, double[] right, double[] down, boolean front) { return ImuMath.orient(R, right, down, front); }
}
