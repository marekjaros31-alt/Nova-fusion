package cz.maros.phonemodule.operator;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.view.Surface;
import android.view.WindowManager;

/**
 * IMU telefonu operatora (POCO): kurz kam miri horni hrana displeje (podle aktualni rotace obrazovky), naklon a klopeni.
 * Jen pro mapu operatora; bezi, dokud je mapa otevrena.
 */
public class OperatorSensors implements SensorEventListener {

    private final SensorManager sm;
    private final WindowManager wm;
    private final float[] grav = new float[3], mag = new float[3], r = new float[9], rr = new float[9], ori = new float[3];
    private boolean haveG, haveM;
    public volatile float heading = Float.NaN, roll, pitch;
    public volatile boolean ok;
    /** Osa zadní kamery (telefon držený tak, jak je otočený displej): kurz [° magnetický], klopení nahoru + a náklon (pravý bok dolů +) [°], surové (bez nulování). */
    public volatile float camHdg = Float.NaN, camPitchRaw, camRollRaw;

    public OperatorSensors(Context c) {
        sm = (SensorManager) c.getSystemService(Context.SENSOR_SERVICE);
        wm = (WindowManager) c.getSystemService(Context.WINDOW_SERVICE);
    }

    public void start() {
        Sensor a = sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER), m = sm.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD);
        if (a != null) sm.registerListener(this, a, SensorManager.SENSOR_DELAY_UI);
        if (m != null) sm.registerListener(this, m, SensorManager.SENSOR_DELAY_UI);
    }

    public void stop() { sm.unregisterListener(this); }

    /** Klid telefonu operatora (pro filtr polohy). */
    public final cz.maros.phonemodule.GeoKalman.StillDetector still = new cz.maros.phonemodule.GeoKalman.StillDetector();

    public void onSensorChanged(SensorEvent e) {
        if (e.sensor.getType() == Sensor.TYPE_ACCELEROMETER) {
            still.acc(e.values[0], e.values[1], e.values[2], android.os.SystemClock.uptimeMillis());
            for (int i = 0; i < 3; i++) grav[i] = haveG ? grav[i] * 0.85f + e.values[i] * 0.15f : e.values[i];
            haveG = true;
        } else if (e.sensor.getType() == Sensor.TYPE_MAGNETIC_FIELD) {
            for (int i = 0; i < 3; i++) mag[i] = haveM ? mag[i] * 0.8f + e.values[i] * 0.2f : e.values[i];
            haveM = true;
        }
        if (!haveG || !haveM || !SensorManager.getRotationMatrix(r, null, grav, mag)) return;
        // osy podle otoceni obrazovky, aby kurz odpovidal "nahoru na displeji"
        int rot = wm.getDefaultDisplay().getRotation();
        int ax = SensorManager.AXIS_X, ay = SensorManager.AXIS_Y;
        if (rot == Surface.ROTATION_90) { ax = SensorManager.AXIS_Y; ay = SensorManager.AXIS_MINUS_X; }
        else if (rot == Surface.ROTATION_180) { ax = SensorManager.AXIS_MINUS_X; ay = SensorManager.AXIS_MINUS_Y; }
        else if (rot == Surface.ROTATION_270) { ax = SensorManager.AXIS_MINUS_Y; ay = SensorManager.AXIS_X; }
        double[][] sa = OpImuCal.screenAxes(rot);
        double[] o = ImuMath.orient(r, sa[0], sa[1], false);
        camHdg = (float) o[0]; camPitchRaw = (float) -o[1]; camRollRaw = (float) o[2];
        SensorManager.remapCoordinateSystem(r, ax, ay, rr);
        SensorManager.getOrientation(rr, ori);
        float h = (float) Math.toDegrees(ori[0]);
        if (h < 0) h += 360;
        heading = h;
        pitch = (float) Math.toDegrees(ori[1]);
        roll = (float) Math.toDegrees(ori[2]);
        ok = true;
    }

    public void onAccuracyChanged(Sensor s, int a) { }
}
