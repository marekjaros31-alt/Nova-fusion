package cz.maros.phonemodule;

import android.content.Context;
import android.graphics.ImageFormat;
import android.graphics.PixelFormat;
import android.graphics.Rect;
import android.graphics.YuvImage;
import android.hardware.Camera;
import android.os.Environment;
import android.os.Handler;
import android.os.SystemClock;
import android.util.Log;
import android.view.Gravity;
import android.view.SurfaceHolder;
import android.view.SurfaceView;
import android.view.WindowManager;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

/**
 * Camera owner. Android 5+: Camera2 (Cam2) - all cameras the phone exposes (ultra-wide, tele, macro, front,
 * physical chips of a logical multi-camera). Android 2.3-4.4 (and fallback): legacy Camera, selectable by id.
 * All camera work runs on its own thread (not the main thread). The camera starts when a client wants frames,
 * retries automatically when opening fails (busy, slow HAL) and stops ~15 s after the last client leaves.
 * Android 2.3 needs a real Surface for the preview: a 1x1 overlay SurfaceView (added on the main thread).
 */
public class CameraCtl implements SurfaceHolder.Callback, Camera.PreviewCallback, cz.maros.phonemodule.compat.CamBackend.Sink {

    private static final String TAG = "MarosCam";
    private static final long IDLE_STOP_MS = 15000;

    public static class Jpeg {
        public final byte[] data;
        public final long seq;
        Jpeg(byte[] d, long s) { data = d; seq = s; }
    }

    private final Context ctx;
    private final Handler main;
    private final Handler ch;           // kamerove vlakno: vsechna volani kamery
    private final WindowManager wm;
    private final android.content.SharedPreferences prefs;

    // vyber kamery a stav startu
    private volatile String camKey;                 // "c1:<id>" = Camera1, jinak klic Cam2
    private volatile String camLabel = "";
    private volatile JSONArray camList; private long camListAt;
    private cz.maros.phonemodule.compat.CamBackend cam2;
    private volatile boolean usingCam2, cam2Broken;
    private int attempts, cam2Fails;
    private volatile long startT0;
    private volatile int startMs = -1;

    private Camera cam;
    private SurfaceView surface;
    private volatile boolean starting;
    private volatile boolean running;
    private volatile String lastError = "";

    // settings (changed from HTTP threads, applied on main thread)
    private volatile int reqW = Compat.SDK >= 21 ? 1280 : 640, reqH = Compat.SDK >= 21 ? 720 : 480;
    private volatile int quality = Compat.SDK >= 21 ? 70 : 60;
    private volatile int maxFps = 15;
    private volatile boolean torch;
    private volatile int zoom = -1;     // -1 = vychozi (Camera2: 1x, i u kamery s ultrasirokou)
    private volatile int exposure;
    private volatile String focusMode = "auto";

    // current state
    private volatile int prevW, prevH;
    private volatile boolean hasFlash, hasZoom, hasAutoFocus;
    private volatile int maxZoom, minExp, maxExp;
    private volatile int[] zoomRatios;            // Camera1: pomery zoomu x100
    private volatile int picW, picH;              // Camera1: nejvetsi fotka ~ rozliseni senzoru
    private volatile boolean torchAux;            // svetlo jinou kamerou (zadni LED pri predni kamere)
    private volatile String sizesJson = "[]";
    private volatile String focusModesJson = "[]";

    // frames
    private final Object frameLock = new Object();
    private byte[] frame;
    private int frameW, frameH;
    private long frameSeq;

    private final Object encodeLock = new Object();
    private byte[] encBuf;
    private Jpeg lastJpeg;
    private long lastJpegSrc;

    // usage
    private int clients;
    private long lastUse;
    private volatile float fps;
    private long fpsT0;
    private int fpsN;
    private volatile int lastJpegBytes;

    public CameraCtl(Context ctx, Handler main) {
        this.ctx = ctx;
        this.main = main;
        this.wm = (WindowManager) ctx.getSystemService(Context.WINDOW_SERVICE);
        android.os.HandlerThread t = new android.os.HandlerThread("maros-cam");
        t.start();
        ch = new Handler(t.getLooper());
        prefs = ctx.getSharedPreferences("maros", Context.MODE_PRIVATE);
        camKey = prefs.getString("cam.key", null);
        main.postDelayed(idleCheck, 2000);
        ch.post(new Runnable() { public void run() { cameras(); } });   // seznam kamer predem (dotazy na HAL trvaji)
    }

    // ------------------------------------------------------------ vyber kamery

    /** Kamery telefonu: [{key, label, facing, mm, api}] + "selected". */
    public synchronized JSONArray cameras() {
        long now = SystemClock.uptimeMillis();
        // seznam se drzi 60 s; kdyz je v nem jen jedna kamera, zkousi se znovu po 5 s (po startu telefonu HAL nemusi hlasit vsechny)
        if (camList != null && now - camListAt < (camList.length() < 2 ? 5000 : 60000)) return camList;
        JSONArray a = new JSONArray();
        if (Compat.SDK >= 21) a = cz.maros.phonemodule.compat.Cam2.list(ctx);
        // Camera1: kamery, ktere Camera2 nehlasi (nektere telefony – vivo, OPPO, MediaTek – skryvaji pres Camera2 prední nebo dalsi cipy)
        try {
            int n = Camera.getNumberOfCameras();
            boolean[] frontIn2 = { false }, backIn2 = { false };
            for (int j = 0; j < a.length(); j++) { String fc = a.optJSONObject(j).optString("facing"); if ("front".equals(fc)) frontIn2[0] = true; if ("back".equals(fc)) backIn2[0] = true; }
            int n2 = a.length();
            for (int i = 0; i < n; i++) {
                Camera.CameraInfo ci = new Camera.CameraInfo();
                Camera.getCameraInfo(i, ci);
                boolean front = ci.facing == Camera.CameraInfo.CAMERA_FACING_FRONT;
                boolean dup = false;
                for (int j = 0; j < n2; j++) if (String.valueOf(i).equals(a.optJSONObject(j).optString("key"))) dup = true;
                if (n2 > 0 && (dup || (front ? frontIn2[0] : backIn2[0]) && i < 2)) continue;
                JSONObject o = new JSONObject();
                o.put("key", "c1:" + i);
                o.put("label", (front ? "Přední" : "Zadní") + " (kamera " + i + (n2 > 0 ? ", starší rozhraní" : "") + ")");
                o.put("facing", front ? "front" : "back");
                o.put("api", 1);
                a.put(o);
            }
        } catch (Throwable ignored) { }
        camList = a; camListAt = now;
        return a;
    }

    /** Klic vybrane kamery (nebo vychozi: prvni zadni). */
    private String key() {
        JSONArray a = cameras();
        String k = camKey;
        for (int i = 0; k != null && i < a.length(); i++) if (k.equals(a.optJSONObject(i).optString("key"))) { camLabel = a.optJSONObject(i).optString("label"); return k; }
        for (int i = 0; i < a.length(); i++) if ("back".equals(a.optJSONObject(i).optString("facing"))) { camLabel = a.optJSONObject(i).optString("label"); return a.optJSONObject(i).optString("key"); }
        if (a.length() > 0) { camLabel = a.optJSONObject(0).optString("label"); return a.optJSONObject(0).optString("key"); }
        camLabel = "";
        return "c1:0";
    }

    /** Prepnout kameru (klic z cameras()); pamatuje se. */
    public void select(String key) {
        if (key == null || key.length() == 0) return;
        camKey = key;
        prefs.edit().putString("cam.key", key).commit();
        zoom = -1;
        ch.post(new Runnable() {
            public void run() {
                boolean wasRunning = running || starting;
                stopNow();
                cam2Broken = false; cam2Fails = 0; attempts = 0;
                if (wasRunning || getClients() > 0 || torch) startIfNeeded();
            }
        });
    }

    // ------------------------------------------------------------ clients

    /** A client starts using frames (stream / snapshot). */
    public void acquire() {
        synchronized (this) {
            clients++;
            lastUse = SystemClock.uptimeMillis();
        }
        ch.post(new Runnable() { public void run() { startIfNeeded(); } });
    }

    public void release() {
        synchronized (this) {
            if (clients > 0) clients--;
            lastUse = SystemClock.uptimeMillis();
        }
    }

    public synchronized int getClients() { return clients; }

    public boolean isRunning() { return running; }

    private volatile long lastFrameAt;

    private final Runnable idleCheck = new Runnable() {
        public void run() {
            boolean stop;
            synchronized (CameraCtl.this) {
                stop = running && clients == 0 && !torch
                        && SystemClock.uptimeMillis() - lastUse > IDLE_STOP_MS;
            }
            if (stop) ch.post(new Runnable() { public void run() { stopNow(); } });
            // hlidac: kamera "bezi", ale 5 s nedava snimky (zhasnuty displej na Androidu 2.3, zaseknuty ovladac) -> restart
            boolean stall;
            synchronized (CameraCtl.this) { stall = running && clients > 0 && SystemClock.uptimeMillis() - lastFrameAt > 5000; }
            if (stall) ch.post(new Runnable() {
                public void run() {
                    if (!running) return;
                    stopNow();
                    failed("kamera 5 s nedává obraz (zhasnutý displej?) – restartuji");
                }
            });
            main.postDelayed(this, 2000);
        }
    };

    // ------------------------------------------------------------ start/stop (main thread)

    /** Kamerove vlakno. */
    private void startIfNeeded() {
        if (running || starting) return;
        starting = true;
        startT0 = SystemClock.uptimeMillis();
        startMs = -1;
        if (!Compat.granted(ctx, "android.permission.CAMERA")) { failed("chybí oprávnění Kamera"); return; }
        String k = key();
        if (Compat.SDK >= 21 && !k.startsWith("c1:") && !cam2Broken) {
            usingCam2 = true;
            if (cam2 == null) cam2 = Compat.newCam2(ctx, ch, this);
            cam2.open(k, reqW, reqH, maxFps);
            return;
        }
        usingCam2 = false;
        if (Compat.SDK >= 11) {
            // Android 3.0+: preview goes into an off-screen SurfaceTexture
            openCamera(null);
            return;
        }
        // Android 2.3: nahled potrebuje skutecny Surface (okno 1x1, pridava se z hlavniho vlakna)
        main.post(new Runnable() {
            public void run() {
                try {
                    surface = new SurfaceView(ctx);
                    SurfaceHolder h = surface.getHolder();
                    h.addCallback(CameraCtl.this);
                    //noinspection deprecation
                    h.setType(SurfaceHolder.SURFACE_TYPE_PUSH_BUFFERS);
                    WindowManager.LayoutParams lp = new WindowManager.LayoutParams(
                            1, 1,
                            WindowManager.LayoutParams.TYPE_SYSTEM_OVERLAY,
                            WindowManager.LayoutParams.FLAG_NOT_FOCUSABLE
                                    | WindowManager.LayoutParams.FLAG_NOT_TOUCHABLE
                                    | WindowManager.LayoutParams.FLAG_LAYOUT_NO_LIMITS,
                            PixelFormat.TRANSLUCENT);
                    lp.gravity = Gravity.LEFT | Gravity.TOP;
                    wm.addView(surface, lp);
                } catch (Throwable e) {
                    Log.e(TAG, "overlay", e);
                    surface = null;
                    ch.post(new Runnable() { public void run() { failed("overlay selhal"); } });
                }
            }
        });
    }

    /** Start se nepovedl: zkusit znovu (0,5 / 1 / 2 / 4 s, pak kazdych 5 s), dokud kameru nekdo chce. */
    private void failed(String why) {
        lastError = why + (attempts > 0 ? " (pokus " + (attempts + 1) + ")" : "");
        Log.w(TAG, "start failed: " + why);
        starting = false;
        running = false;
        if (usingCam2 && ++cam2Fails >= 3 && hasCamera1()) {
            cam2Broken = true;            // Camera2 opakovane nejde: zalozne stare rozhrani
            lastError += " – přepínám na starší rozhraní kamery";
        }
        long[] delays = { 500, 1000, 2000, 4000 };
        long dly = attempts < delays.length ? delays[attempts] : 5000;
        attempts++;
        ch.postDelayed(new Runnable() {
            public void run() {
                boolean want;
                synchronized (CameraCtl.this) { want = clients > 0 || torch; }
                if (want && !running && !starting) startIfNeeded();
            }
        }, dly);
    }

    private static boolean hasCamera1() {
        try { return Camera.getNumberOfCameras() > 0; } catch (Throwable t) { return false; }
    }

    private void started() {
        lastFrameAt = SystemClock.uptimeMillis();
        running = true;
        starting = false;
        attempts = 0;
        cam2Fails = 0;
        lastError = "";
        startMs = (int) (SystemClock.uptimeMillis() - startT0);
        fpsT0 = SystemClock.uptimeMillis();
        fpsN = 0;
    }

    // ---- CamBackend.Sink (Camera2, kamerove vlakno)

    public void onFrame(byte[] nv21, int w, int h) { deliver(nv21, w, h); }

    public void onState(boolean ok, String error) {
        if (ok) {
            started();
            cam2.controls(torch, zoom, exposure, focusMode, maxFps);
        } else {
            if (cam2 != null) cam2.close();
            failed(error == null || error.length() == 0 ? "kamera se zastavila" : error);
        }
    }

    public void surfaceCreated(final SurfaceHolder holder) {
        ch.post(new Runnable() { public void run() { openCamera(holder); } });
    }

    /** holder == null: use the SurfaceTexture path (Android 3.0+). */
    private void openCamera(SurfaceHolder holder) {
        try {
            String k = key();
            int cid = 0;
            if (k.startsWith("c1:")) { try { cid = Integer.parseInt(k.substring(3)); } catch (NumberFormatException ignored) { } }
            else if (cam2Broken) { try { cid = Integer.parseInt(k.replaceAll("[^0-9].*$", "")); } catch (NumberFormatException ignored) { } }
            if (cid >= Camera.getNumberOfCameras()) cid = 0;
            cam = Camera.open(cid);
            if (cam == null) throw new RuntimeException("kamera nejde otevřít");
            readCapabilities();
            applyParams(true);
            if (holder != null) cam.setPreviewDisplay(holder);
            else Compat.previewToTexture(cam);
            addBuffers();
            cam.setPreviewCallbackWithBuffer(this);
            cam.startPreview();
            started();
            if (hasAutoFocus && "auto".equals(focusMode)) safeAutoFocus(null);
        } catch (Throwable e) {
            Log.e(TAG, "open", e);
            releaseCamera();
            removeSurface();
            String m = String.valueOf(e.getMessage());
            failed(m.contains("connect") ? "kamera je obsazená nebo se ještě uvolňuje" : "kamera: " + m);
        }
    }

    public void surfaceChanged(SurfaceHolder holder, int format, int width, int height) { }

    public void surfaceDestroyed(SurfaceHolder holder) {
        ch.post(new Runnable() { public void run() { releaseCamera(); } });
    }

    private void stopNow() {
        starting = false;
        if (cam2 != null) cam2.close();
        releaseCamera();
        removeSurface();
        running = false;
        fps = 0;
    }

    private void releaseCamera() {
        running = false;
        if (cam != null) {
            try { cam.setPreviewCallbackWithBuffer(null); } catch (Throwable ignored) { }
            try { cam.stopPreview(); } catch (Throwable ignored) { }
            try { cam.release(); } catch (Throwable ignored) { }
            cam = null;
        }
        fps = 0;
    }

    private void removeSurface() {
        final SurfaceView sv = surface;
        surface = null;
        if (sv != null) main.post(new Runnable() { public void run() { try { wm.removeView(sv); } catch (Throwable ignored) { } } });
    }

    public void shutdown() {
        main.removeCallbacks(idleCheck);
        ch.post(new Runnable() { public void run() { stopNow(); ch.getLooper().quit(); } });
    }

    // ------------------------------------------------------------ parameters (main thread)

    private void readCapabilities() {
        Camera.Parameters p = cam.getParameters();
        List<String> fl = p.getSupportedFlashModes();
        hasFlash = fl != null && fl.contains(Camera.Parameters.FLASH_MODE_TORCH);
        hasZoom = p.isZoomSupported();
        maxZoom = hasZoom ? p.getMaxZoom() : 0;
        try {
            List<Integer> zr = hasZoom ? p.getZoomRatios() : null;
            if (zr != null) { int[] a = new int[zr.size()]; for (int i = 0; i < a.length; i++) a[i] = zr.get(i); zoomRatios = a; } else zoomRatios = null;
            int bw = 0, bh = 0;
            List<Camera.Size> pz = p.getSupportedPictureSizes();
            if (pz != null) for (Camera.Size s : pz) if ((long) s.width * s.height > (long) bw * bh) { bw = s.width; bh = s.height; }
            picW = bw; picH = bh;
        } catch (Throwable ignored) { zoomRatios = null; }
        minExp = p.getMinExposureCompensation();
        maxExp = p.getMaxExposureCompensation();
        List<String> fm = p.getSupportedFocusModes();
        hasAutoFocus = fm != null && fm.contains(Camera.Parameters.FOCUS_MODE_AUTO);
        JSONArray fa = new JSONArray();
        if (fm != null) for (String m : fm) fa.put(m);
        focusModesJson = fa.toString();
        JSONArray sa = new JSONArray();
        List<Camera.Size> ss = p.getSupportedPreviewSizes();
        if (ss != null) for (Camera.Size s : ss) sa.put(s.width + "x" + s.height);
        sizesJson = sa.toString();
    }

    private void applyParams(boolean size) {
        if (cam == null) return;
        try {
            Camera.Parameters p = cam.getParameters();
            if (size) {
                Camera.Size best = null;
                long bestD = Long.MAX_VALUE;
                List<Camera.Size> ss = p.getSupportedPreviewSizes();
                if (ss != null) {
                    for (Camera.Size s : ss) {
                        long d = Math.abs((long) s.width * s.height - (long) reqW * reqH)
                                + Math.abs(s.width - reqW);
                        if (d < bestD) { bestD = d; best = s; }
                    }
                }
                if (best != null) p.setPreviewSize(best.width, best.height);
                p.setPreviewFormat(ImageFormat.NV21);
            }
            List<String> fl = p.getSupportedFlashModes();
            if (fl != null) {
                String want = torch ? Camera.Parameters.FLASH_MODE_TORCH : Camera.Parameters.FLASH_MODE_OFF;
                if (fl.contains(want)) p.setFlashMode(want);
            }
            if (p.isZoomSupported()) p.setZoom(clamp(zoom, 0, p.getMaxZoom()));
            if (p.getMaxExposureCompensation() != 0 || p.getMinExposureCompensation() != 0) {
                p.setExposureCompensation(clamp(exposure, p.getMinExposureCompensation(), p.getMaxExposureCompensation()));
            }
            List<String> fm = p.getSupportedFocusModes();
            if (fm != null && fm.contains(focusMode)) p.setFocusMode(focusMode);
            cam.setParameters(p);
            Camera.Size ps = cam.getParameters().getPreviewSize();
            prevW = ps.width;
            prevH = ps.height;
        } catch (Throwable e) {
            lastError = "params: " + e;
            Log.e(TAG, "params", e);
        }
    }

    private void addBuffers() {
        Camera.Size ps = cam.getParameters().getPreviewSize();
        int size = ps.width * ps.height * ImageFormat.getBitsPerPixel(ImageFormat.NV21) / 8;
        for (int i = 0; i < 3; i++) cam.addCallbackBuffer(new byte[size]);
    }

    private void restartPreview() {
        if (cam == null) return;
        try {
            cam.setPreviewCallbackWithBuffer(null);
            cam.stopPreview();
            applyParams(true);
            addBuffers();
            cam.setPreviewCallbackWithBuffer(this);
            cam.startPreview();
        } catch (Throwable e) {
            lastError = "restart: " + e;
            Log.e(TAG, "restart", e);
        }
    }

    private void safeAutoFocus(final Runnable after) {
        try {
            cam.autoFocus(new Camera.AutoFocusCallback() {
                public void onAutoFocus(boolean success, Camera camera) {
                    if (after != null) after.run();
                }
            });
        } catch (Throwable e) {
            if (after != null) after.run();
        }
    }

    static int clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

    // ------------------------------------------------------------ settings API (any thread)

    public void setSize(int w, int h) {
        if (w < 64 || h < 48) return;
        reqW = w; reqH = h;
        ch.post(new Runnable() {
            public void run() {
                if (usingCam2) { if (running || starting) { cam2.close(); running = false; starting = false; startIfNeeded(); } }
                else restartPreview();
            }
        });
    }

    /** Ovladani na kamerovem vlakne: Camera2 nebo Camera1. */
    private void applyControls() {
        ch.post(new Runnable() {
            public void run() {
                if (usingCam2) { if (running) cam2.controls(torch, zoom, exposure, focusMode, maxFps); }
                else applyParams(false);
            }
        });
    }

    public void setQuality(int q) { quality = clamp(q, 10, 95); }

    public void setMaxFps(int f) { maxFps = clamp(f, 1, 30); applyControls(); }

    public void setTorch(boolean on) {
        torch = on;
        if (usingCam2 && cam2 != null) {
            boolean own = false;
            try { own = cam2.caps().optBoolean("hasFlash"); } catch (Throwable ignored) { }
            if (!own || torchAux) { torchAux = on && !own && cam2.torchAux(on); if (!on) cam2.torchAux(false); }
        }
        if (on) {
            synchronized (this) { lastUse = SystemClock.uptimeMillis(); }
            ch.post(new Runnable() { public void run() { startIfNeeded(); } });
        }
        applyControls();
    }

    public void setZoom(int z) {
        zoom = z;
        applyControls();
    }

    /** Zoom jako pomer (1.0 = bez zoomu); "native" = nejvetsi bezeztratovy podle rozliseni senzoru. */
    public void setZoomRatio(double r) {
        if (usingCam2 && cam2 != null) zoom = cam2.indexFor((float) r);
        else {
            int[] zr = zoomRatios;
            if (zr == null) return;
            int best = 0;
            for (int i = 0; i < zr.length; i++) if (Math.abs(zr[i] - r * 100) < Math.abs(zr[best] - r * 100)) best = i;
            zoom = best;
        }
        applyControls();
    }

    /** Nativni (bezeztratovy) zoom aktualni kamery, nebo 1. */
    public double nativeZoom() {
        try { return status().optDouble("nativeZoom", 1); } catch (JSONException e) { return 1; }
    }

    public void setExposure(int e) {
        exposure = e;
        applyControls();
    }

    public void setFocusMode(String m) {
        if (m == null) return;
        focusMode = m;
        applyControls();
    }

    public void focusNow() {
        ch.post(new Runnable() {
            public void run() {
                if (usingCam2) { if (running) cam2.focusNow(); }
                else if (cam != null && running) safeAutoFocus(null);
            }
        });
    }

    public int getMaxFps() { return maxFps; }

    // ------------------------------------------------------------ frames

    public void onPreviewFrame(byte[] data, Camera camera) {
        if (data == null) return;
        deliver(data, prevW, prevH);
        camera.addCallbackBuffer(data);
    }

    private void deliver(byte[] data, int w, int h) {
        lastFrameAt = SystemClock.uptimeMillis();
        if (usingCam2) { prevW = w; prevH = h; }
        synchronized (frameLock) {
            if (frame == null || frame.length != data.length) frame = new byte[data.length];
            System.arraycopy(data, 0, frame, 0, data.length);
            frameW = w;
            frameH = h;
            frameSeq++;
            frameLock.notifyAll();
        }
        fpsN++;
        long now = SystemClock.uptimeMillis();
        if (now - fpsT0 >= 1000) {
            fps = fpsN * 1000f / (now - fpsT0);
            fpsN = 0;
            fpsT0 = now;
        }
    }

    /**
     * Returns a JPEG newer than afterSeq, waiting up to timeoutMs for a new
     * camera frame. Shared between clients: only one encode per frame.
     */
    public Jpeg nextJpeg(long afterSeq, long timeoutMs) throws InterruptedException {
        long deadline = SystemClock.uptimeMillis() + timeoutMs;
        synchronized (encodeLock) {
            if (lastJpeg != null && lastJpeg.seq > afterSeq && lastJpegSrc == currentSeq()) return lastJpeg;
            int w, h;
            long seq;
            synchronized (frameLock) {
                while (frameSeq <= lastJpegSrc || frame == null) {
                    long left = deadline - SystemClock.uptimeMillis();
                    if (left <= 0) return lastJpeg != null && lastJpeg.seq > afterSeq ? lastJpeg : null;
                    frameLock.wait(left);
                }
                if (encBuf == null || encBuf.length != frame.length) encBuf = new byte[frame.length];
                System.arraycopy(frame, 0, encBuf, 0, frame.length);
                w = frameW;
                h = frameH;
                seq = frameSeq;
            }
            if (w <= 0 || h <= 0 || w * h * 3 / 2 > encBuf.length) {
                lastJpegSrc = seq;
                return lastJpeg;
            }
            ByteArrayOutputStream bo = new ByteArrayOutputStream(w * h / 4);
            YuvImage yuv = new YuvImage(encBuf, ImageFormat.NV21, w, h, null);
            yuv.compressToJpeg(new Rect(0, 0, w, h), quality, bo);
            byte[] jpg = bo.toByteArray();
            lastJpegBytes = jpg.length;
            lastJpegSrc = seq;
            lastJpeg = new Jpeg(jpg, seq);
            return lastJpeg;
        }
    }

    private long currentSeq() {
        synchronized (frameLock) { return frameSeq; }
    }

    // ------------------------------------------------------------ full resolution photo

    /** Takes a full resolution photo; returns the saved file or throws. */
    public File takePhoto(final File dir, long timeoutMs) throws IOException {
        acquire();
        try {
            // wait for the camera to run
            long until = SystemClock.uptimeMillis() + 10000;
            while (!running && SystemClock.uptimeMillis() < until) HttpSleep.sleep(100);
            if (!running) throw new IOException("camera not running: " + lastError);
            final File[] result = new File[1];
            final String[] err = new String[1];
            final CountDownLatch done = new CountDownLatch(1);
            if (usingCam2) {   // Camera2: JPEG v plnem rozliseni (do 12,6 MP); kdyz ho kamera neumi, ulozi se snimek nahledu
                final File target = new File(dir, "IMG_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".jpg");
                ch.post(new Runnable() {
                    public void run() {
                        cam2.takePhoto(target, new cz.maros.phonemodule.compat.CamBackend.PhotoCb() {
                            public void done(File f, String error) {
                                if (f != null) { result[0] = f; Compat.mediaScan(ctx, f); }
                                else err[0] = error;
                                done.countDown();
                            }
                        });
                    }
                });
                try { if (!done.await(timeoutMs, TimeUnit.MILLISECONDS)) err[0] = "photo timeout"; } catch (InterruptedException e) { throw new IOException("interrupted"); }
                if (result[0] != null) return result[0];
                // zaloha: posledni snimek nahledu
                Jpeg j;
                int q = quality;
                try { quality = 95; j = nextJpeg(0, 3000); } catch (InterruptedException e) { throw new IOException("interrupted"); } finally { quality = q; }
                if (j == null) throw new IOException(err[0] != null ? err[0] : "photo failed");
                if (!dir.exists()) dir.mkdirs();
                FileOutputStream fo = new FileOutputStream(target);
                try { fo.write(j.data); } finally { fo.close(); }
                Compat.mediaScan(ctx, target);
                return target;
            }
            ch.post(new Runnable() {
                public void run() {
                    if (cam == null) { err[0] = "camera closed"; done.countDown(); return; }
                    try {
                        Camera.Parameters p = cam.getParameters();
                        Camera.Size big = null;
                        List<Camera.Size> ps = p.getSupportedPictureSizes();
                        if (ps != null) for (Camera.Size s : ps) {
                            if (big == null || (long) s.width * s.height > (long) big.width * big.height) big = s;
                        }
                        if (big != null) p.setPictureSize(big.width, big.height);
                        p.setPictureFormat(ImageFormat.JPEG);
                        p.setJpegQuality(92);
                        cam.setParameters(p);
                    } catch (Throwable e) {
                        Log.w(TAG, "picture params", e);
                    }
                    Runnable shoot = new Runnable() {
                        public void run() {
                            try {
                                cam.takePicture(null, null, new Camera.PictureCallback() {
                                    public void onPictureTaken(byte[] data, Camera camera) {
                                        try {
                                            if (!dir.exists()) dir.mkdirs();
                                            String name = "IMG_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US)
                                                    .format(new Date()) + ".jpg";
                                            File f = new File(dir, name);
                                            FileOutputStream fo = new FileOutputStream(f);
                                            try { fo.write(data); } finally { fo.close(); }
                                            result[0] = f;
                                            Compat.mediaScan(ctx, f);
                                        } catch (Throwable e) {
                                            err[0] = "save: " + e;
                                        }
                                        // preview stops after takePicture: restart it
                                        restartPreview();
                                        done.countDown();
                                    }
                                });
                            } catch (Throwable e) {
                                err[0] = "takePicture: " + e;
                                restartPreview();
                                done.countDown();
                            }
                        }
                    };
                    if (hasAutoFocus && !"infinity".equals(focusMode) && !"fixed".equals(focusMode)) safeAutoFocus(shoot);
                    else shoot.run();
                }
            });
            try {
                if (!done.await(timeoutMs, TimeUnit.MILLISECONDS)) throw new IOException("photo timeout");
            } catch (InterruptedException e) {
                throw new IOException("interrupted");
            }
            if (result[0] == null) throw new IOException(err[0] != null ? err[0] : "photo failed");
            return result[0];
        } finally {
            release();
        }
    }

    public static File photoDir() {
        return new File(Environment.getExternalStorageDirectory(), "DCIM/MAROS");
    }

    // ------------------------------------------------------------ status

    public JSONObject status() throws JSONException {
        JSONObject o = new JSONObject();
        o.put("running", running);
        o.put("clients", getClients());
        o.put("w", prevW);
        o.put("h", prevH);
        o.put("fps", Math.round(fps * 10) / 10.0);
        o.put("maxFps", maxFps);
        o.put("quality", quality);
        o.put("jpegBytes", lastJpegBytes);
        o.put("torch", torch);
        o.put("hasFlash", hasFlash);
        o.put("zoom", Math.max(0, zoom));
        o.put("maxZoom", maxZoom);
        o.put("exposure", exposure);
        o.put("minExp", minExp);
        o.put("maxExp", maxExp);
        o.put("focusMode", focusMode);
        o.put("focusModes", new JSONArray(focusModesJson));
        o.put("sizes", new JSONArray(sizesJson));
        o.put("error", lastError);
        o.put("starting", starting);
        o.put("camera", camKey != null ? camKey : key());
        o.put("cameraLabel", camLabel);
        o.put("api", usingCam2 ? 2 : 1);
        if (startMs >= 0) o.put("startMs", startMs);
        if (usingCam2 && cam2 != null) {      // moznosti otevrene kamery Camera2 maji prednost
            JSONObject c = cam2.caps();
            String[] keys = { "w", "h", "sizes", "focusModes", "maxZoom", "zoom", "zoomRatio", "minExp", "maxExp", "hasFlash", "physical",
                    "zoomMin", "zoomMax", "sensorW", "sensorH", "nativeZoom", "cropW", "cropH" };
            for (String k : keys) if (c.has(k)) o.put(k, c.get(k));
            if (!c.optBoolean("hasFlash") && c.optBoolean("auxFlash")) { o.put("hasFlash", true); o.put("torchVia", "zadní LED"); }
            if (torchAux) o.put("torchVia", "zadní LED");
        } else {                              // Camera1: pomer zoomu a nativni zoom z nejvetsi fotky
            int[] zr = zoomRatios;
            double r = zr != null && zr.length > 0 ? zr[clamp(Math.max(0, zoom), 0, zr.length - 1)] / 100.0 : 1;
            o.put("zoomRatio", Math.round(r * 100) / 100.0);
            o.put("zoomMin", 1);
            o.put("zoomMax", zr != null && zr.length > 0 ? zr[zr.length - 1] / 100.0 : 1);
            if (picW > 0 && prevW > 0 && prevH > 0) {
                double uw = Math.min(picW, picH * (double) prevW / prevH), uh = uw * prevH / prevW;
                o.put("sensorW", picW); o.put("sensorH", picH);
                o.put("nativeZoom", Math.round(Math.max(1, uw / prevW) * 100) / 100.0);
                o.put("cropW", Math.round(uw / Math.max(1, r))); o.put("cropH", Math.round(uh / Math.max(1, r)));
            }
        }
        return o;
    }

    /** tiny helper so we don't depend on the http package here */
    static class HttpSleep {
        static void sleep(long ms) {
            try { Thread.sleep(ms); } catch (InterruptedException ignored) { }
        }
    }
}
