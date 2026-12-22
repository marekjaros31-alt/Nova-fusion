package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.YuvImage;
import android.os.Handler;
import android.os.HandlerThread;

import java.io.ByteArrayOutputStream;

import cz.maros.phonemodule.CompatAccess;
import cz.maros.phonemodule.compat.CamBackend;

/**
 * Kamera telefonu operátora jako zdroj panelu Vize: vybraný čip (Camera2: zadní, ultraširoká, tele, makro, přední, fyzické čipy)
 * -> NV21 -> JPEG, stejně jako snímky z MJPEG proudu modulu (odometrie, SLAM, 3D model, MASt3R-SLAM je berou beze změny).
 * Volitelně otočení o 90° (telefon na výšku).
 */
final class LocalCam implements CamBackend.Sink {
    interface Out { void jpeg(byte[] j); void state(String err); }

    private final Context ctx; private final Out out; private final String key; private final int rot;
    private HandlerThread th; private Handler h; private CamBackend cam;
    private final ByteArrayOutputStream bo = new ByteArrayOutputStream(64 * 1024);
    private byte[] rb = new byte[0];
    private long last; private final int minMs;
    volatile int w, hgt; volatile float fps; private long fpsT; private int fpsN;

    private final int reqW, reqH;
    LocalCam(Context c, String key, int rotDeg, int maxFps, int w, int h, Out o) { reqW = w; reqH = h; ctx = c.getApplicationContext(); this.key = key; rot = ((rotDeg % 360) + 360) % 360; out = o; minMs = 1000 / Math.max(1, maxFps); }

    void start() {
        th = new HandlerThread("vize-kamera"); th.start(); h = new Handler(th.getLooper());
        h.post(new Runnable() { public void run() {
            try { cam = CompatAccess.newCam(ctx, h, LocalCam.this); cam.open(key, reqW, reqH, 30); }
            catch (Throwable e) { out.state("Kamera telefonu: " + e.getMessage()); }
        } });
    }

    void stop() {
        final HandlerThread t = th; final Handler hh = h; th = null;
        if (hh != null) hh.post(new Runnable() { public void run() { try { if (cam != null) cam.close(); } catch (Throwable ignored) { } cam = null; t.quit(); } });
    }

    public void onState(boolean running, String error) { out.state(running ? "" : error == null || error.length() == 0 ? "Kamera telefonu zavřena" : "Kamera telefonu: " + error); }

    public void onFrame(byte[] nv21, int fw, int fh) {
        long now = android.os.SystemClock.uptimeMillis();
        if (now - last < minMs) return;
        last = now;
        byte[] src = nv21; int ow = fw, oh = fh;
        if (rot != 0) { int n = fw * fh * 3 / 2; if (rb.length < n) rb = new byte[n]; rotate(nv21, rb, fw, fh, rot); src = rb; if (rot != 180) { ow = fh; oh = fw; } }
        bo.reset();
        new YuvImage(src, ImageFormat.NV21, ow, oh, null).compressToJpeg(new Rect(0, 0, ow, oh), 80, bo);
        w = ow; hgt = oh;
        fpsN++; if (now - fpsT >= 2000) { fps = fpsN * 1000f / Math.max(1, now - fpsT); fpsN = 0; fpsT = now; }
        out.jpeg(bo.toByteArray());
    }

    /** NV21 otočený o 90 / 180 / 270° po směru hodin. */
    static void rotate(byte[] s, byte[] d, int w, int h, int rot) {
        int ys = w * h, k = 0;
        if (rot == 90) {
            for (int x = 0; x < w; x++) for (int y = h - 1; y >= 0; y--) d[k++] = s[y * w + x];
            for (int x = 0; x < w; x += 2) for (int y = h / 2 - 1; y >= 0; y--) { d[k++] = s[ys + y * w + x]; d[k++] = s[ys + y * w + x + 1]; }
        } else if (rot == 270) {
            for (int x = w - 1; x >= 0; x--) for (int y = 0; y < h; y++) d[k++] = s[y * w + x];
            for (int x = w - 2; x >= 0; x -= 2) for (int y = 0; y < h / 2; y++) { d[k++] = s[ys + y * w + x]; d[k++] = s[ys + y * w + x + 1]; }
        } else {
            for (int i = ys - 1; i >= 0; i--) d[k++] = s[i];
            for (int i = ys + ys / 2 - 2; i >= ys; i -= 2) { d[k++] = s[i]; d[k++] = s[i + 1]; }
        }
    }
}
