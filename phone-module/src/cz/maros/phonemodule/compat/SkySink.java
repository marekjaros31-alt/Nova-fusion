package cz.maros.phonemodule.compat;

/** Seznam satelitu z GnssStatus (Android 7+); freqHz je null pred Androidem 8. */
public interface SkySink {
    void sky(int n, int[] cons, int[] svid, float[] cn0, float[] el, float[] az, boolean[] used, float[] freqHz);
}
