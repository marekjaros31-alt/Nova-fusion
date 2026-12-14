package cz.maros.phonemodule.compat;

import android.location.GnssStatus;
import android.os.Build;

/** Android 7+ satellite status. Loaded only when SDK_INT >= 24. */
public class GnssCb extends GnssStatus.Callback {
    private final SatSink sink;

    public GnssCb(SatSink sink) { this.sink = sink; }

    @Override
    public void onSatelliteStatusChanged(GnssStatus s) {
        int used = 0, seen = s.getSatelliteCount();
        for (int i = 0; i < seen; i++) if (s.usedInFix(i)) used++;
        sink.setSats(used, seen);
        if (!(sink instanceof SkySink)) return;
        int[] cons = new int[seen], id = new int[seen];
        float[] cn0 = new float[seen], el = new float[seen], az = new float[seen];
        boolean[] u = new boolean[seen];
        float[] fq = Build.VERSION.SDK_INT >= 26 ? new float[seen] : null;
        for (int i = 0; i < seen; i++) {
            cons[i] = s.getConstellationType(i); id[i] = s.getSvid(i); cn0[i] = s.getCn0DbHz(i);
            el[i] = s.getElevationDegrees(i); az[i] = s.getAzimuthDegrees(i); u[i] = s.usedInFix(i);
            if (fq != null) fq[i] = s.hasCarrierFrequencyHz(i) ? s.getCarrierFrequencyHz(i) : 0;
        }
        ((SkySink) sink).sky(seen, cons, id, cn0, el, az, u, fq);
    }
}
