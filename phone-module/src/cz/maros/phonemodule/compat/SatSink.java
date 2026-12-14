package cz.maros.phonemodule.compat;

/** Receives satellite counts from the GNSS callback (Android 7+). */
public interface SatSink {
    void setSats(int used, int seen);
}
