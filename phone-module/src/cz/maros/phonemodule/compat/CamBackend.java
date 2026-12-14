package cz.maros.phonemodule.compat;

import org.json.JSONObject;

import java.io.File;

/**
 * Kamera nezavisla na API (pouziva jen typy dostupne i v Androidu 2.3, aby ji jadro mohlo drzet v promenne).
 * Implementace: Cam2 (Camera2, Android 5+). Vsechna volani z jednoho "kamerového" vlakna.
 */
public interface CamBackend {

    interface Sink {
        /** Snimek NV21 (pole lze po navratu znovu pouzit). */
        void onFrame(byte[] nv21, int w, int h);
        /** running = nahled bezi; error = duvod selhani (prazdny = bez chyby). */
        void onState(boolean running, String error);
    }

    interface PhotoCb { void done(File f, String error); }

    /** key = id kamery, "id/fyzicke_id" nebo "id@pomer_zoomu" (z Cam2.list). */
    void open(String key, int w, int h, int maxFps);

    void close();

    /** Svetlo, zoom (0..100), korekce expozice, rezim ostreni ("auto", "continuous-video", ...). */
    void controls(boolean torch, int zoom, int exposure, String focus, int maxFps);

    void focusNow();

    void takePhoto(File f, PhotoCb cb);

    /** Moznosti otevrene kamery: sizes, focusModes, maxZoom, zoom, zoomRatio, minExp, maxExp, hasFlash, w, h. */
    JSONObject caps();

    /** Index zoomu (0..100) pro pomer. */
    int indexFor(float ratio);

    /** Svetlo jinou kamerou (zadni LED), kdyz otevrena kamera blesk nema; false = nejde. */
    boolean torchAux(boolean on);
}
