package cz.maros.phonemodule.compat;

import android.annotation.TargetApi;
import android.content.Context;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.SessionConfiguration;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Build;
import android.os.Handler;
import android.os.SystemClock;
import android.util.Range;
import android.util.Size;
import android.util.SizeF;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.Executor;

/**
 * Kamera pres Camera2 (Android 5+): vidi vsechny kamery telefonu, ktere vyrobce aplikacim zpristupni
 * (zadni hlavni, ultrasiroka, tele, makro, predni), u logicke vicekamery i fyzicke cipy (Android 9+)
 * a ultrasirokou pres zoom pod 1x (Android 11+). Nahled jde do ImageReaderu (YUV -> NV21), fotka do JPEG ImageReaderu.
 */
@TargetApi(21)
public class Cam2 implements CamBackend {

    private final Context ctx;
    private final Handler h;
    private final Sink sink;
    private final CameraManager cm;

    private CameraDevice dev;
    private CameraCaptureSession ses;
    private ImageReader yuv, jpg;
    private CaptureRequest.Builder rb;
    private CameraCharacteristics ch;          // charakteristiky streamovane kamery (fyzicke, pokud je)
    private CameraCharacteristics chLogical;   // otevrene (logicke) kamery
    private int seq;                            // pocitadlo otevreni: stare callbacky se ignoruji

    private String id, phys;
    private float zoomInit = 1f;
    private int reqW, reqH, maxFps = 15;
    private boolean torch;
    private int zoom = -1, exposure;
    private String focus = "continuous-video";
    private float zMin = 1f, zMax = 1f;
    private volatile int pw, ph;
    private long lastFrame;
    private byte[] nv21, rowU, rowV;
    private boolean withJpeg = true, triedPlain;
    private PhotoCb photoCb;
    private File photoFile;

    public Cam2(Context c, Handler cameraThread, Sink s) {
        ctx = c;
        h = cameraThread;
        sink = s;
        cm = (CameraManager) c.getSystemService(Context.CAMERA_SERVICE);
    }

    // ------------------------------------------------------------ seznam kamer

    private static String kind(CameraCharacteristics c, float f35) {
        Integer facing = c.get(CameraCharacteristics.LENS_FACING);
        if (facing != null && facing == CameraCharacteristics.LENS_FACING_FRONT) return "Přední";
        if (facing != null && facing == CameraCharacteristics.LENS_FACING_EXTERNAL) return "Externí";
        Float minFocus = c.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE);
        Size px = c.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE);
        long mp = px != null ? (long) px.getWidth() * px.getHeight() : 0;
        int[] caps = c.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES);
        if (caps != null && Build.VERSION.SDK_INT >= 28)
            for (int k : caps) if (k == CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_MONOCHROME) return "Zadní černobílá";
        if (minFocus != null && minFocus >= 15 && mp > 0 && mp <= 5_200_000L) return "Zadní makro";
        if (f35 > 0 && f35 < 20) return "Zadní ultraširoká";
        if (f35 >= 50) return "Zadní tele";
        return "Zadní";
    }

    /** Ekvivalent ohniskove vzdalenosti pro kinofilm [mm] nebo 0. */
    private static float f35(CameraCharacteristics c) {
        float[] fl = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
        SizeF ss = c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
        if (fl == null || fl.length == 0 || ss == null || ss.getWidth() <= 0) return 0;
        return (float) (fl[0] * 43.27 / Math.hypot(ss.getWidth(), ss.getHeight()));
    }

    private static boolean hasYuv(CameraCharacteristics c) {
        StreamConfigurationMap m = c.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        Size[] s = m != null ? m.getOutputSizes(ImageFormat.YUV_420_888) : null;
        return s != null && s.length > 0;
    }

    private static JSONObject entry(String key, String label, CameraCharacteristics c, float f35) throws Exception {
        JSONObject o = new JSONObject();
        Size px = c.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE);
        long mp = px != null ? Math.round((double) px.getWidth() * px.getHeight() / 1e6) : 0;
        String l = label + (f35 > 0 ? String.format(Locale.US, " %.0f mm", f35) : "") + (mp > 0 ? " (" + mp + " MP)" : "");
        o.put("key", key);
        o.put("label", l);
        Integer facing = c.get(CameraCharacteristics.LENS_FACING);
        o.put("facing", facing == null ? "?" : facing == CameraCharacteristics.LENS_FACING_FRONT ? "front" : facing == CameraCharacteristics.LENS_FACING_BACK ? "back" : "external");
        if (f35 > 0) o.put("mm", Math.round(f35));
        o.put("api", 2);
        Integer so = c.get(CameraCharacteristics.SENSOR_ORIENTATION);
        o.put("so", so != null ? so : 90);
        return o;
    }

    /** Vsechny kamery, ktere jde otevrit: [{key, label, facing, mm, api}]. */
    public static JSONArray list(Context ctx) {
        JSONArray a = new JSONArray();
        try {
            CameraManager cm = (CameraManager) ctx.getSystemService(Context.CAMERA_SERVICE);
            List<String> ids = Arrays.asList(cm.getCameraIdList());
            for (String id : ids) try {                        // chyba jedne kamery nesmi schovat ostatni
                CameraCharacteristics c = cm.getCameraCharacteristics(id);
                if (!hasYuv(c)) continue;                      // napr. jen hloubkova kamera
                float f = f35(c);
                a.put(entry(id, kind(c, f), c, f));
                boolean physAdded = false;
                if (Build.VERSION.SDK_INT >= 28) {
                    for (String p : c.getPhysicalCameraIds()) {
                        if (ids.contains(p)) continue;
                        try {
                            CameraCharacteristics pc = cm.getCameraCharacteristics(p);
                            float pf = f35(pc);
                            if (Math.abs(pf - f) < 2) continue;      // stejna jako logicka
                            a.put(entry(id + "/" + p, kind(pc, pf) + " (čip " + p + ")", pc, pf));
                            physAdded = true;
                        } catch (Throwable ignored) { }
                    }
                }
                if (!physAdded && Build.VERSION.SDK_INT >= 30) {
                    Range<Float> zr = c.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE);
                    if (zr != null && zr.getLower() < 0.95f) {
                        JSONObject o = entry(id + "@" + zr.getLower(), "Zadní ultraširoká (zoom " + String.format(Locale.US, "%.1f", zr.getLower()) + "×)", c, 0);
                        a.put(o);
                    }
                }
            } catch (Throwable ignored) { }
        } catch (Throwable ignored) { }
        return a;
    }

    // ------------------------------------------------------------ otevreni

    public void open(String key, int w, int hh, int fps) {
        close();
        final int my = ++seq;
        reqW = w; reqH = hh; maxFps = fps;
        id = key; phys = null; zoomInit = 1f; zoom = -1;
        int at = key.indexOf('@'), sl = key.indexOf('/');
        if (at > 0) { id = key.substring(0, at); try { zoomInit = Float.parseFloat(key.substring(at + 1)); } catch (Exception ignored) { } }
        else if (sl > 0) { id = key.substring(0, sl); phys = key.substring(sl + 1); }
        withJpeg = true; triedPlain = false;
        try {
            chLogical = cm.getCameraCharacteristics(id);
            ch = phys != null && Build.VERSION.SDK_INT >= 28 ? cm.getCameraCharacteristics(phys) : chLogical;
            readZoomRange();
            cm.openCamera(id, new CameraDevice.StateCallback() {
                public void onOpened(CameraDevice d) {
                    if (my != seq) { d.close(); return; }
                    dev = d;
                    startSession(my);
                }
                public void onDisconnected(CameraDevice d) {
                    d.close();
                    if (my == seq) { dev = null; sink.onState(false, "kamera odpojena (používá ji jiná aplikace?)"); }
                }
                public void onError(CameraDevice d, int error) {
                    d.close();
                    if (my == seq) { dev = null; sink.onState(false, "chyba kamery " + error + (error == ERROR_CAMERA_IN_USE || error == ERROR_MAX_CAMERAS_IN_USE ? " (obsazená)" : "")); }
                }
            }, h);
        } catch (SecurityException e) {
            sink.onState(false, "chybí oprávnění Kamera");
        } catch (Throwable e) {
            sink.onState(false, "otevření: " + e.getMessage());
        }
    }

    private void readZoomRange() {
        zMin = 1f; zMax = 1f;
        if (Build.VERSION.SDK_INT >= 30) {
            Range<Float> zr = chLogical.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE);
            if (zr != null) { zMin = zr.getLower(); zMax = zr.getUpper(); }
        }
        if (zMax <= 1.01f) {
            Float mz = chLogical.get(CameraCharacteristics.SCALER_AVAILABLE_MAX_DIGITAL_ZOOM);
            zMax = mz != null ? Math.max(1f, mz) : 1f;
        }
        if (phys != null) { zMin = 1f; }            // fyzicky cip: zoom jen digitalni
    }

    private static Size pick(Size[] ss, int w, int h) {
        Size best = null;
        long bd = Long.MAX_VALUE;
        if (ss != null) for (Size s : ss) {
            long d = Math.abs((long) s.getWidth() * s.getHeight() - (long) w * h) + Math.abs(s.getWidth() - w);
            if (d < bd) { bd = d; best = s; }
        }
        return best;
    }

    private void startSession(final int my) {
        try {
            StreamConfigurationMap m = ch.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
            Size ys = pick(m.getOutputSizes(ImageFormat.YUV_420_888), reqW, reqH);
            pw = ys.getWidth(); ph = ys.getHeight();
            yuv = ImageReader.newInstance(pw, ph, ImageFormat.YUV_420_888, 3);
            yuv.setOnImageAvailableListener(new ImageReader.OnImageAvailableListener() {
                public void onImageAvailable(ImageReader r) { frame(r); }
            }, h);
            List<android.view.Surface> outs = new ArrayList<android.view.Surface>();
            outs.add(yuv.getSurface());
            if (withJpeg) {
                Size[] js = m.getOutputSizes(ImageFormat.JPEG);
                Size best = null;
                if (js != null) for (Size s : js) {   // nejvetsi do 12,6 MP (50MP snimac ma binned 12,5MP)
                    long px = (long) s.getWidth() * s.getHeight();
                    if (px <= 12_600_000L && (best == null || px > (long) best.getWidth() * best.getHeight())) best = s;
                }
                if (best != null) {
                    jpg = ImageReader.newInstance(best.getWidth(), best.getHeight(), ImageFormat.JPEG, 2);
                    jpg.setOnImageAvailableListener(new ImageReader.OnImageAvailableListener() {
                        public void onImageAvailable(ImageReader r) { photoReady(r); }
                    }, h);
                    outs.add(jpg.getSurface());
                }
            }
            CameraCaptureSession.StateCallback cb = new CameraCaptureSession.StateCallback() {
                public void onConfigured(CameraCaptureSession s) {
                    if (my != seq) { s.close(); return; }
                    ses = s;
                    repeat();
                    sink.onState(true, "");
                }
                public void onConfigureFailed(CameraCaptureSession s) {
                    if (my != seq) return;
                    retrySimpler(my, "nastavení relace selhalo");
                }
            };
            if (phys != null && Build.VERSION.SDK_INT >= 28) {
                List<OutputConfiguration> oc = new ArrayList<OutputConfiguration>();
                for (android.view.Surface s : outs) { OutputConfiguration c = new OutputConfiguration(s); c.setPhysicalCameraId(phys); oc.add(c); }
                Executor ex = new Executor() { public void execute(Runnable r) { h.post(r); } };
                dev.createCaptureSession(new SessionConfiguration(SessionConfiguration.SESSION_REGULAR, oc, ex, cb));
            } else {
                dev.createCaptureSession(outs, cb, h);
            }
        } catch (Throwable e) {
            retrySimpler(my, "relace: " + e.getMessage());
        }
    }

    /** Relace nesla: nejdriv bez JPEG vystupu, pak bez fyzickeho cipu (ultrasiroka pres zoom), jinak chyba. */
    private void retrySimpler(int my, String why) {
        closeSession();
        if (dev == null) { sink.onState(false, why); return; }
        if (withJpeg) { withJpeg = false; startSession(my); return; }
        if (phys != null) {
            float pf = f35(ch), lf = f35(chLogical);
            phys = null;
            ch = chLogical;
            readZoomRange();
            if (pf > 0 && lf > 0) zoomInit = Math.max(zMin, pf / lf);
            withJpeg = true;
            startSession(my);
            return;
        }
        sink.onState(false, why);
    }

    // ------------------------------------------------------------ ovladani

    /** Index posuvniku (0..100) pro pozadovany pomer zoomu. */
    public int indexFor(float ratio) { return zoomIndex(Math.max(zMin, Math.min(zMax, ratio))); }

    /**
     * Nativni (bezeztratovy) zoom: do jakeho pomeru ma vyrez senzoru (aktivni pole, v pomeru stran streamu) jeste aspon tolik
     * pixelu jako vystup – dal uz se jen zvetsuje. {senzorW, senzorH, nativni pomer, vyrezW, vyrezH}
     */
    public float[] nativeZoom() {
        Rect a = ch != null ? ch.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE) : null;
        if (a == null || pw <= 0 || ph <= 0) return null;
        float uw = Math.min(a.width(), a.height() * (float) pw / ph), uh = uw * ph / pw;   // vyuzita cast senzoru pri 1x
        float nat = Math.max(1f, uw / pw), zr = Math.max(1f, zoomRatio());
        return new float[] { a.width(), a.height(), nat, uw / zr, uh / zr };
    }

    /** Svetlo pres CameraManager (Android 6+) – kdyz otevrena kamera blesk nema (predni, fyzicky cip): rozsviti zadni LED. */
    public static boolean torchElsewhere(Context ctx, String exceptId, boolean on) {
        if (Build.VERSION.SDK_INT < 23) return false;
        try {
            CameraManager m = (CameraManager) ctx.getSystemService(Context.CAMERA_SERVICE);
            for (String cid : m.getCameraIdList()) {
                if (cid.equals(exceptId)) continue;
                Boolean fl = m.getCameraCharacteristics(cid).get(CameraCharacteristics.FLASH_INFO_AVAILABLE);
                if (fl != null && fl) { m.setTorchMode(cid, on); return true; }
            }
        } catch (Throwable ignored) { }
        return false;
    }

    public String cameraId() { return id; }

    private static String auxCacheFor; private static boolean auxCache;
    private static synchronized boolean otherFlash(Context ctx, String exceptId) {
        if (exceptId != null && exceptId.equals(auxCacheFor)) return auxCache;
        boolean r = false;
        try {
            CameraManager m = (CameraManager) ctx.getSystemService(Context.CAMERA_SERVICE);
            for (String cid : m.getCameraIdList()) {
                if (cid.equals(exceptId)) continue;
                Boolean fl = m.getCameraCharacteristics(cid).get(CameraCharacteristics.FLASH_INFO_AVAILABLE);
                if (fl != null && fl) { r = true; break; }
            }
        } catch (Throwable ignored) { }
        auxCacheFor = exceptId; auxCache = r;
        return r;
    }

    private boolean auxOn;
    public boolean torchAux(boolean on) {
        if (!on && !auxOn) return false;
        boolean ok = torchElsewhere(ctx, id, on);
        auxOn = on && ok;
        return ok;
    }

    private int zoomIndex(float ratio) {
        if (zMax <= zMin + 0.01f) return 0;
        return (int) Math.round(100 * Math.log(ratio / zMin) / Math.log(zMax / zMin));
    }

    private float zoomRatio() {
        if (zMax <= zMin + 0.01f) return 1f;
        int z = zoom < 0 ? zoomIndex(zoomInit) : zoom;
        return (float) (zMin * Math.pow(zMax / zMin, Math.max(0, Math.min(100, z)) / 100.0));
    }

    private static int afMode(String f) {
        if ("auto".equals(f)) return CaptureRequest.CONTROL_AF_MODE_AUTO;
        if ("macro".equals(f)) return CaptureRequest.CONTROL_AF_MODE_MACRO;
        if ("continuous-picture".equals(f)) return CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE;
        if ("infinity".equals(f) || "fixed".equals(f)) return CaptureRequest.CONTROL_AF_MODE_OFF;
        return CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO;
    }

    private boolean afAvailable(int mode) {
        int[] a = ch.get(CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES);
        if (a != null) for (int x : a) if (x == mode) return true;
        return false;
    }

    private void apply(CaptureRequest.Builder b) {
        b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
        b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
        b.set(CaptureRequest.FLASH_MODE, torch ? CaptureRequest.FLASH_MODE_TORCH : CaptureRequest.FLASH_MODE_OFF);
        int af = afMode(focus);
        if (!afAvailable(af)) af = afAvailable(CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO) ? CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO : CaptureRequest.CONTROL_AF_MODE_OFF;
        b.set(CaptureRequest.CONTROL_AF_MODE, af);
        if (af == CaptureRequest.CONTROL_AF_MODE_OFF && "infinity".equals(focus)) b.set(CaptureRequest.LENS_FOCUS_DISTANCE, 0f);
        Range<Integer> er = ch.get(CameraCharacteristics.CONTROL_AE_COMPENSATION_RANGE);
        if (er != null) b.set(CaptureRequest.CONTROL_AE_EXPOSURE_COMPENSATION, Math.max(er.getLower(), Math.min(er.getUpper(), exposure)));
        // FPS: nejmensi horni mez >= pozadovane, s co nejnizsi spodni (vic svetla v sere)
        Range<Integer>[] fr = ch.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES);
        Range<Integer> best = null;
        if (fr != null) for (Range<Integer> r : fr) {
            if (r.getUpper() < Math.min(maxFps, 15)) continue;
            if (best == null || r.getUpper() < best.getUpper() || (r.getUpper().equals(best.getUpper()) && r.getLower() < best.getLower())) best = r;
        }
        if (best != null) b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, best);
        float zr = zoomRatio();
        if (Build.VERSION.SDK_INT >= 30 && phys == null && (zMin < 1f || chLogical.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE) != null)) {
            b.set(CaptureRequest.CONTROL_ZOOM_RATIO, zr);
        } else if (zr > 1.01f) {
            Rect a = ch.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
            if (a != null) {
                int cw = (int) (a.width() / zr), chh = (int) (a.height() / zr);
                b.set(CaptureRequest.SCALER_CROP_REGION, new Rect(a.centerX() - cw / 2, a.centerY() - chh / 2, a.centerX() + cw / 2, a.centerY() + chh / 2));
            }
        }
    }

    private void repeat() {
        if (dev == null || ses == null) return;
        try {
            rb = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            rb.addTarget(yuv.getSurface());
            apply(rb);
            ses.setRepeatingRequest(rb.build(), null, h);
        } catch (Throwable e) {
            sink.onState(false, "náhled: " + e.getMessage());
        }
    }

    public void controls(boolean t, int z, int e, String f, int fps) {
        torch = t; zoom = z; exposure = e; if (f != null) focus = f; maxFps = fps;
        repeat();
    }

    public void focusNow() {
        if (ses == null || rb == null) return;
        try {
            rb.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_START);
            ses.capture(rb.build(), null, h);
            rb.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_IDLE);
        } catch (Throwable ignored) { }
    }

    // ------------------------------------------------------------ snimky

    private void frame(ImageReader r) {
        Image img = null;
        try {
            img = r.acquireLatestImage();
            if (img == null) return;
            long now = SystemClock.uptimeMillis();
            if (now - lastFrame < 1000 / Math.max(1, maxFps) - 4) return;     // vic snimku nez je treba: neprevadet
            lastFrame = now;
            int w = img.getWidth(), hh = img.getHeight();
            int need = w * hh * 3 / 2;
            if (nv21 == null || nv21.length != need) nv21 = new byte[need];
            Image.Plane[] p = img.getPlanes();
            // Y
            ByteBuffer yb = p[0].getBuffer();
            int yRow = p[0].getRowStride();
            if (yRow == w) { yb.get(nv21, 0, w * hh); }
            else for (int row = 0; row < hh; row++) { yb.position(row * yRow); yb.get(nv21, row * w, w); }
            // UV -> VU prokladane (NV21)
            ByteBuffer ub = p[1].getBuffer(), vb = p[2].getBuffer();
            int uRow = p[1].getRowStride(), vRow = p[2].getRowStride(), uPix = p[1].getPixelStride(), vPix = p[2].getPixelStride();
            int cw = w / 2, chh = hh / 2, pos = w * hh;
            int ulen = (cw - 1) * uPix + 1, vlen = (cw - 1) * vPix + 1;
            if (rowU == null || rowU.length < ulen) rowU = new byte[ulen];
            if (rowV == null || rowV.length < vlen) rowV = new byte[vlen];
            for (int row = 0; row < chh; row++) {
                ub.position(row * uRow); ub.get(rowU, 0, Math.min(ulen, ub.remaining()));
                vb.position(row * vRow); vb.get(rowV, 0, Math.min(vlen, vb.remaining()));
                for (int col = 0; col < cw; col++) { nv21[pos++] = rowV[col * vPix]; nv21[pos++] = rowU[col * uPix]; }
            }
            sink.onFrame(nv21, w, hh);
        } catch (Throwable ignored) {
        } finally {
            if (img != null) img.close();
        }
    }

    public void takePhoto(File f, PhotoCb cb) {
        if (ses == null || dev == null || jpg == null) { cb.done(null, "nojpeg"); return; }
        try {
            photoFile = f; photoCb = cb;
            CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            b.addTarget(jpg.getSurface());
            apply(b);
            if (afAvailable(CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE)) b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            b.set(CaptureRequest.JPEG_QUALITY, (byte) 92);
            ses.capture(b.build(), null, h);
        } catch (Throwable e) {
            photoCb = null;
            cb.done(null, "foto: " + e.getMessage());
        }
    }

    private void photoReady(ImageReader r) {
        Image img = null;
        PhotoCb cb = photoCb;
        photoCb = null;
        try {
            img = r.acquireLatestImage();
            if (img == null || cb == null) return;
            ByteBuffer b = img.getPlanes()[0].getBuffer();
            byte[] d = new byte[b.remaining()];
            b.get(d);
            File f = photoFile;
            f.getParentFile().mkdirs();
            FileOutputStream o = new FileOutputStream(f);
            try { o.write(d); } finally { o.close(); }
            cb.done(f, null);
        } catch (Throwable e) {
            if (cb != null) cb.done(null, "uložení: " + e.getMessage());
        } finally {
            if (img != null) img.close();
        }
    }

    // ------------------------------------------------------------ stav

    public JSONObject caps() {
        JSONObject o = new JSONObject();
        try {
            o.put("w", pw); o.put("h", ph);
            if (ch == null) return o;
            JSONArray sizes = new JSONArray();
            StreamConfigurationMap m = ch.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
            Size[] ss = m != null ? m.getOutputSizes(ImageFormat.YUV_420_888) : null;
            if (ss != null) for (Size s : ss) if ((long) s.getWidth() * s.getHeight() <= 2_100_000L) sizes.put(s.getWidth() + "x" + s.getHeight());
            o.put("sizes", sizes);
            JSONArray fm = new JSONArray();
            String[] names = { "continuous-video", "continuous-picture", "auto", "macro", "infinity" };
            for (String n : names) if (afAvailable(afMode(n)) || ("infinity".equals(n) && afAvailable(CaptureRequest.CONTROL_AF_MODE_OFF))) fm.put(n);
            o.put("focusModes", fm);
            o.put("focusMode", focus);
            o.put("maxZoom", zMax > zMin + 0.01f ? 100 : 0);
            o.put("zoom", zoom < 0 ? zoomIndex(zoomInit) : zoom);
            o.put("zoomRatio", Math.round(zoomRatio() * 100) / 100.0);
            o.put("zoomMin", zMin); o.put("zoomMax", zMax);
            float[] nz = nativeZoom();
            if (nz != null) {
                o.put("sensorW", (int) nz[0]); o.put("sensorH", (int) nz[1]);
                o.put("nativeZoom", Math.round(nz[2] * 100) / 100.0); o.put("cropW", Math.round(nz[3])); o.put("cropH", Math.round(nz[4]));
            }
            Range<Integer> er = ch.get(CameraCharacteristics.CONTROL_AE_COMPENSATION_RANGE);
            o.put("minExp", er != null ? er.getLower() : 0);
            o.put("maxExp", er != null ? er.getUpper() : 0);
            Boolean fl = ch.get(CameraCharacteristics.FLASH_INFO_AVAILABLE);
            if ((fl == null || !fl) && chLogical != null) fl = chLogical.get(CameraCharacteristics.FLASH_INFO_AVAILABLE);
            o.put("hasFlash", fl != null && fl);
            if ((fl == null || !fl) && Build.VERSION.SDK_INT >= 23) o.put("auxFlash", otherFlash(ctx, id));
            o.put("photo", jpg != null);
            o.put("physical", phys != null ? phys : "");
        } catch (Throwable ignored) { }
        return o;
    }

    private void closeSession() {
        try { if (ses != null) ses.close(); } catch (Throwable ignored) { }
        ses = null;
        try { if (yuv != null) yuv.close(); } catch (Throwable ignored) { }
        try { if (jpg != null) jpg.close(); } catch (Throwable ignored) { }
        yuv = null; jpg = null; rb = null;
    }

    public void close() {
        seq++;
        closeSession();
        try { if (dev != null) dev.close(); } catch (Throwable ignored) { }
        dev = null;
        pw = ph = 0;
    }
}
