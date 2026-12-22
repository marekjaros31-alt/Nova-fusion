package cz.maros.phonemodule.ar;

import android.Manifest;
import android.app.Activity;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.media.Image;
import android.net.Uri;
import android.opengl.GLES11Ext;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.view.Gravity;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;

import com.google.ar.core.ArCoreApk;
import com.google.ar.core.Camera;
import com.google.ar.core.CameraIntrinsics;
import com.google.ar.core.Config;
import com.google.ar.core.Coordinates2d;
import com.google.ar.core.Frame;
import com.google.ar.core.Pose;
import com.google.ar.core.Session;
import com.google.ar.core.TrackingState;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.ShortBuffer;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

import cz.maros.phonemodule.vision.Tsdf;

/**
 * 3D sken jako ve VoxelMap: ARCore v tomto telefonu dává polohu kamery v šesti osách a hloubku (Raw Depth API),
 * hloubka se slévá do TSDF (kostky 3 cm, vyřezávání volného prostoru) a síť (Surface Nets) se kreslí přímo přes obraz kamery.
 * Uložit = model.glb + model.ply do MAROS/vision/&lt;čas&gt;_arcore. Souřadnice: svět ARCore (Y nahoru) = v TSDF (E = x, N = −z, U = y).
 */
public class ArScanActivity extends Activity implements GLSurfaceView.Renderer {
    private GLSurfaceView gl;
    private Session session;
    private final Handler h = new Handler();
    private TextView status;
    private Button runBtn, viewBtn;
    private volatile boolean scanning = true, showMesh = true, depthOk;
    private volatile String state = "spouštím ARCore…";
    private float d;

    // TSDF a síť
    private volatile Tsdf tsdf = new Tsdf(0.03f, 20000);
    private volatile Tsdf.Mesh mesh;
    private volatile boolean meshDirty;
    private long frames, depthFrames, points; private long lastDepthTs, lastMeshAt;
    private final Object tsdfLock = new Object();
    private Thread worker; private volatile boolean alive = true;
    private volatile DepthJob job;
    private boolean installAsked;

    static final class DepthJob {
        short[] depth; byte[] conf; int dw, dh; float fx, fy, cx, cy; float[] pose16 = new float[16]; float ox, oy, oz;
        byte[] yPlane, uPlane, vPlane; int cw, ch, yStride, uvStride, uvPix;
    }

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON | WindowManager.LayoutParams.FLAG_FULLSCREEN);
        d = getResources().getDisplayMetrics().density;
        FrameLayout root = new FrameLayout(this);
        gl = new GLSurfaceView(this);
        gl.setPreserveEGLContextOnPause(true);
        gl.setEGLContextClientVersion(2);
        gl.setEGLConfigChooser(8, 8, 8, 8, 16, 0);
        gl.setRenderer(this);
        gl.setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
        root.addView(gl);
        LinearLayout bar = new LinearLayout(this); bar.setOrientation(LinearLayout.HORIZONTAL); bar.setBackgroundColor(0x99000000);
        btn(bar, "Zpět", 0xFF263340, new Runnable() { public void run() { finish(); } });
        runBtn = btn(bar, "⏸ Pauza", 0xFF2E7D32, new Runnable() { public void run() { scanning = !scanning; runBtn.setText(scanning ? "⏸ Pauza" : "▶ Skenovat"); runBtn.setBackgroundColor(scanning ? 0xFF2E7D32 : 0xFF37474F); } });
        viewBtn = btn(bar, "Síť ✓", 0xFF1565C0, new Runnable() { public void run() { showMesh = !showMesh; viewBtn.setText(showMesh ? "Síť ✓" : "Síť ✗"); } });
        btn(bar, "Reset", 0xFF6D4C41, new Runnable() { public void run() { synchronized (tsdfLock) { tsdf.clear(); mesh = null; meshDirty = true; points = 0; } toast("Model vymazán"); } });
        btn(bar, "Uložit", 0xFF00897B, new Runnable() { public void run() { save(); } });
        root.addView(bar, new FrameLayout.LayoutParams(-1, (int) (48 * d), Gravity.TOP));
        status = new TextView(this); status.setTextColor(Color.WHITE); status.setTextSize(12); status.setBackgroundColor(0x88000000); status.setPadding((int) (8 * d), (int) (4 * d), (int) (8 * d), (int) (4 * d));
        root.addView(status, new FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM));
        setContentView(root);
        worker = new Thread(new Runnable() { public void run() { workLoop(); } }, "ar-tsdf"); worker.start();
        h.post(tick);
    }

    /** Podpora ARCore pro nabídku ve Vizi: 0 = připraveno, 1 = podporováno, chybí / staré „Google Play Services for AR“, 2 = telefon nepodporuje, 3 = zatím neznámo. */
    public static int support(android.content.Context c) {
        try {
            ArCoreApk.Availability a = ArCoreApk.getInstance().checkAvailability(c);
            if (a.isTransient()) return 3;
            if (a.isUnsupported()) return 2;
            return a == ArCoreApk.Availability.SUPPORTED_INSTALLED ? 0 : 1;
        } catch (Throwable e) { return 2; }
    }

    private Button btn(LinearLayout bar, String t, int col, final Runnable r) {
        Button b = new Button(this); b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, -1, 1); lp.leftMargin = (int) (2 * d); bar.addView(b, lp); return b;
    }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }

    private final Runnable tick = new Runnable() { public void run() {
        if (!alive) return;
        Tsdf.Mesh m = mesh;
        status.setText(state + String.format(Locale.US, " · hloubka %s · snímků s hloubkou %d · měření %d · bloků %d · síť %d trojúhelníků%s",
                depthOk ? "ARCore" : "není", depthFrames, points, tsdf.blockCount(), m != null ? m.triangles() : 0, tsdf.full() ? " · PAMĚŤ PLNÁ" : ""));
        h.postDelayed(this, 500);
    } };

    // ------------------------------------------------------------ ARCore
    @Override protected void onResume() {
        super.onResume();
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) { requestPermissions(new String[] { Manifest.permission.CAMERA }, 5); return; }
        if (session == null) {
            try {
                // instalace / aktualizace „Google Play Services for AR“ přímo odsud; po návratu se onResume zavolá znovu
                ArCoreApk.Availability av = ArCoreApk.getInstance().checkAvailability(this);
                if (av.isUnsupported()) { toast("Tento telefon ARCore nepodporuje (není na seznamu Google) – použij 3D model z obrazu (B) nebo MASt3R-SLAM"); finish(); return; }
                ArCoreApk.InstallStatus is = ArCoreApk.getInstance().requestInstall(this, !installAsked);
                if (is == ArCoreApk.InstallStatus.INSTALL_REQUESTED) { installAsked = true; return; }
                session = new Session(this);
                Config c = new Config(session);
                if (session.isDepthModeSupported(Config.DepthMode.RAW_DEPTH_ONLY)) { c.setDepthMode(Config.DepthMode.RAW_DEPTH_ONLY); depthOk = true; }
                else if (session.isDepthModeSupported(Config.DepthMode.AUTOMATIC)) { c.setDepthMode(Config.DepthMode.AUTOMATIC); depthOk = true; }
                else { c.setDepthMode(Config.DepthMode.DISABLED); depthOk = false; toast("Telefon nemá hloubku ARCore (Depth API) – model se nevytvoří"); }
                c.setFocusMode(Config.FocusMode.AUTO);
                c.setUpdateMode(Config.UpdateMode.LATEST_CAMERA_IMAGE);
                session.configure(c);
            } catch (Throwable e) { toast("ARCore nejde spustit: " + e.getClass().getSimpleName() + " " + (e.getMessage() != null ? e.getMessage() : "")); finish(); return; }
        }
        try { session.resume(); } catch (Throwable e) { toast("Kamera pro ARCore není dostupná: " + e.getMessage()); session = null; finish(); return; }
        gl.onResume();
    }

    @Override public void onRequestPermissionsResult(int code, String[] p, int[] r) {
        if (r.length == 0 || r[0] != PackageManager.PERMISSION_GRANTED) { toast("Bez kamery nejde skenovat"); finish(); }
    }

    @Override protected void onPause() {
        super.onPause();
        if (session != null) { gl.onPause(); session.pause(); }
    }

    @Override protected void onDestroy() {
        alive = false; if (worker != null) worker.interrupt();
        if (session != null) { session.close(); session = null; }
        super.onDestroy();
    }

    // ------------------------------------------------------------ GL
    private int camTex, bgProg, meshProg;
    private FloatBuffer quad, quadUv; private int vw, vh;
    private final float[] proj = new float[16], view = new float[16], vp = new float[16];
    private FloatBuffer mPos, mNrm, mCol; private ShortBuffer mIdx; private int mCount; private Tsdf.Mesh uploaded;

    static int shader(int type, String src) { int s = GLES20.glCreateShader(type); GLES20.glShaderSource(s, src); GLES20.glCompileShader(s); return s; }
    static int program(String vs, String fs) { int p = GLES20.glCreateProgram(); GLES20.glAttachShader(p, shader(GLES20.GL_VERTEX_SHADER, vs)); GLES20.glAttachShader(p, shader(GLES20.GL_FRAGMENT_SHADER, fs)); GLES20.glLinkProgram(p); return p; }

    @Override public void onSurfaceCreated(GL10 g, EGLConfig cfg) {
        int[] t = new int[1]; GLES20.glGenTextures(1, t, 0); camTex = t[0];
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, camTex);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
        bgProg = program("attribute vec4 p; attribute vec2 uv; varying vec2 v; void main(){ gl_Position = p; v = uv; }",
                "#extension GL_OES_EGL_image_external : require\nprecision mediump float; varying vec2 v; uniform samplerExternalOES t; void main(){ gl_FragColor = texture2D(t, v); }");
        meshProg = program("uniform mat4 m; attribute vec3 p; attribute vec3 n; attribute vec3 c; varying vec3 vc; varying float sh;"
                        + " void main(){ gl_Position = m * vec4(p, 1.0); vc = c; sh = 0.45 + 0.55 * abs(dot(normalize(n), normalize(vec3(0.3, 1.0, 0.4)))); }",
                "precision mediump float; varying vec3 vc; varying float sh; uniform float a; void main(){ gl_FragColor = vec4(vc * sh, a); }");
        quad = fb(new float[] { -1, -1, 1, -1, -1, 1, 1, 1 }); quadUv = fb(new float[8]);
    }
    static FloatBuffer fb(float[] a) { FloatBuffer b = ByteBuffer.allocateDirect(a.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer(); b.put(a).position(0); return b; }

    @Override public void onSurfaceChanged(GL10 g, int w, int hh) {
        vw = w; vh = hh; GLES20.glViewport(0, 0, w, hh);
        if (session != null) session.setDisplayGeometry(getWindowManager().getDefaultDisplay().getRotation(), w, hh);
    }

    @Override public void onDrawFrame(GL10 g) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        Session s = session; if (s == null) return;
        try {
            s.setCameraTextureName(camTex);
            Frame f = s.update();
            if (f.hasDisplayGeometryChanged()) { quad.position(0); quadUv.position(0); f.transformCoordinates2d(Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES, quad, Coordinates2d.TEXTURE_NORMALIZED, quadUv); }
            drawBackground();
            Camera cam = f.getCamera();
            if (cam.getTrackingState() != TrackingState.TRACKING) {
                state = "ARCore hledá polohu: " + cam.getTrackingFailureReason() + " – pohni telefonem pomalu, víc světla a textury";
                return;
            }
            state = scanning ? "SKENUJE – pomalu obcházej předměty" : "pozastaveno";
            frames++;
            cam.getProjectionMatrix(proj, 0, 0.05f, 30f); cam.getViewMatrix(view, 0); Matrix.multiplyMM(vp, 0, proj, 0, view, 0);
            if (scanning && depthOk) takeDepth(f, cam);
            if (showMesh) drawMesh();
        } catch (Throwable e) { state = "ARCore: " + e.getClass().getSimpleName(); }
    }

    private void drawBackground() {
        GLES20.glDisable(GLES20.GL_DEPTH_TEST); GLES20.glDepthMask(false);
        GLES20.glUseProgram(bgProg);
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0); GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, camTex);
        int ap = GLES20.glGetAttribLocation(bgProg, "p"), au = GLES20.glGetAttribLocation(bgProg, "uv");
        quad.position(0); quadUv.position(0);
        GLES20.glVertexAttribPointer(ap, 2, GLES20.GL_FLOAT, false, 0, quad); GLES20.glVertexAttribPointer(au, 2, GLES20.GL_FLOAT, false, 0, quadUv);
        GLES20.glEnableVertexAttribArray(ap); GLES20.glEnableVertexAttribArray(au);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
        GLES20.glDisableVertexAttribArray(ap); GLES20.glDisableVertexAttribArray(au);
        GLES20.glDepthMask(true);
    }

    /** Síť z TSDF: (E, N, U) -> svět ARCore (x = E, y = U, z = −N); po částech do 32 000 vrcholů (indexy short). */
    private void drawMesh() {
        Tsdf.Mesh m = mesh; if (m == null || m.ni == 0) return;
        if (m != uploaded) {
            uploaded = m;
            float[] p = new float[m.nv * 3], n = new float[m.nv * 3], c = new float[m.nv * 3];
            for (int i = 0; i < m.nv; i++) {
                p[3 * i] = m.pos[3 * i]; p[3 * i + 1] = m.pos[3 * i + 2]; p[3 * i + 2] = -m.pos[3 * i + 1];
                n[3 * i] = m.nrm[3 * i]; n[3 * i + 1] = m.nrm[3 * i + 2]; n[3 * i + 2] = -m.nrm[3 * i + 1];
                c[3 * i] = (m.col[3 * i] & 255) / 255f; c[3 * i + 1] = (m.col[3 * i + 1] & 255) / 255f; c[3 * i + 2] = (m.col[3 * i + 2] & 255) / 255f;
            }
            mPos = fb(p); mNrm = fb(n); mCol = fb(c);
            // indexy po trojúhelnících; vrcholy nad 32 767 se kreslí glDrawArrays-free cestou: rozdělit na části přeindexováním
            short[] idx = new short[m.ni]; int k = 0; boolean small = m.nv < 32767;
            if (small) for (int i = 0; i < m.ni; i++) idx[k++] = (short) m.idx[i];
            mIdx = ShortBuffer.wrap(idx, 0, k); mCount = small ? k : 0;
            if (!small) {                                                    // velká síť: rozbalit trojúhelníky (bez indexů)
                float[] p2 = new float[m.ni * 3], n2 = new float[m.ni * 3], c2 = new float[m.ni * 3];
                for (int i = 0; i < m.ni; i++) { int v = m.idx[i]; System.arraycopy(p, 3 * v, p2, 3 * i, 3); System.arraycopy(n, 3 * v, n2, 3 * i, 3); System.arraycopy(c, 3 * v, c2, 3 * i, 3); }
                mPos = fb(p2); mNrm = fb(n2); mCol = fb(c2); mCount = -m.ni;
            }
        }
        GLES20.glEnable(GLES20.GL_DEPTH_TEST); GLES20.glEnable(GLES20.GL_BLEND); GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
        GLES20.glUseProgram(meshProg);
        GLES20.glUniformMatrix4fv(GLES20.glGetUniformLocation(meshProg, "m"), 1, false, vp, 0);
        GLES20.glUniform1f(GLES20.glGetUniformLocation(meshProg, "a"), 0.72f);
        int ap = GLES20.glGetAttribLocation(meshProg, "p"), an = GLES20.glGetAttribLocation(meshProg, "n"), ac = GLES20.glGetAttribLocation(meshProg, "c");
        mPos.position(0); mNrm.position(0); mCol.position(0);
        GLES20.glVertexAttribPointer(ap, 3, GLES20.GL_FLOAT, false, 0, mPos); GLES20.glVertexAttribPointer(an, 3, GLES20.GL_FLOAT, false, 0, mNrm); GLES20.glVertexAttribPointer(ac, 3, GLES20.GL_FLOAT, false, 0, mCol);
        GLES20.glEnableVertexAttribArray(ap); GLES20.glEnableVertexAttribArray(an); GLES20.glEnableVertexAttribArray(ac);
        if (mCount > 0) { mIdx.position(0); GLES20.glDrawElements(GLES20.GL_TRIANGLES, mCount, GLES20.GL_UNSIGNED_SHORT, mIdx); }
        else if (mCount < 0) GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, -mCount);
        GLES20.glDisableVertexAttribArray(ap); GLES20.glDisableVertexAttribArray(an); GLES20.glDisableVertexAttribArray(ac);
        GLES20.glDisable(GLES20.GL_BLEND);
    }

    // ------------------------------------------------------------ hloubka -> TSDF
    private void takeDepth(Frame f, Camera cam) {
        if (job != null) return;                                         // pracovní vlákno ještě nedokončilo předchozí
        Image di = null, ci = null, ii = null;
        try {
            try { di = f.acquireRawDepthImage16Bits(); } catch (Throwable e) { di = f.acquireDepthImage16Bits(); }
            long ts = di.getTimestamp(); if (ts == lastDepthTs) return; lastDepthTs = ts;
            try { ci = f.acquireRawDepthConfidenceImage(); } catch (Throwable e) { ci = null; }
            try { ii = f.acquireCameraImage(); } catch (Throwable e) { ii = null; }
            DepthJob j = new DepthJob();
            j.dw = di.getWidth(); j.dh = di.getHeight();
            Image.Plane dp = di.getPlanes()[0]; ByteBuffer db = dp.getBuffer().order(ByteOrder.nativeOrder()); int rs = dp.getRowStride();
            j.depth = new short[j.dw * j.dh];
            for (int y = 0; y < j.dh; y++) for (int x = 0; x < j.dw; x++) j.depth[y * j.dw + x] = db.getShort(y * rs + x * 2);
            if (ci != null) { Image.Plane cp = ci.getPlanes()[0]; ByteBuffer cb = cp.getBuffer(); int crs = cp.getRowStride(); j.conf = new byte[j.dw * j.dh];
                for (int y = 0; y < j.dh; y++) for (int x = 0; x < j.dw; x++) j.conf[y * j.dw + x] = cb.get(y * crs + x); }
            CameraIntrinsics in = cam.getImageIntrinsics(); float[] fl = in.getFocalLength(), pp = in.getPrincipalPoint(); int[] dim = in.getImageDimensions();
            float sx = j.dw / (float) dim[0], sy = j.dh / (float) dim[1];
            j.fx = fl[0] * sx; j.fy = fl[1] * sy; j.cx = pp[0] * sx; j.cy = pp[1] * sy;
            Pose p = cam.getPose(); float[] o = p.transformPoint(new float[] { 0, 0, 0 }); j.ox = o[0]; j.oy = o[1]; j.oz = o[2];
            float[] ax = p.transformPoint(new float[] { 1, 0, 0 }), ay = p.transformPoint(new float[] { 0, 1, 0 }), az = p.transformPoint(new float[] { 0, 0, 1 });
            j.pose16[0] = ax[0] - o[0]; j.pose16[1] = ax[1] - o[1]; j.pose16[2] = ax[2] - o[2];
            j.pose16[3] = ay[0] - o[0]; j.pose16[4] = ay[1] - o[1]; j.pose16[5] = ay[2] - o[2];
            j.pose16[6] = az[0] - o[0]; j.pose16[7] = az[1] - o[1]; j.pose16[8] = az[2] - o[2];
            if (ii != null) {                                                // barva: YUV_420_888 obrazu kamery (stejný záběr jako hloubka)
                Image.Plane[] pl = ii.getPlanes(); j.cw = ii.getWidth(); j.ch = ii.getHeight();
                j.yStride = pl[0].getRowStride(); j.uvStride = pl[1].getRowStride(); j.uvPix = pl[1].getPixelStride();
                j.yPlane = new byte[pl[0].getBuffer().remaining()]; pl[0].getBuffer().get(j.yPlane);
                j.uPlane = new byte[pl[1].getBuffer().remaining()]; pl[1].getBuffer().get(j.uPlane);
                j.vPlane = new byte[pl[2].getBuffer().remaining()]; pl[2].getBuffer().get(j.vPlane);
            }
            depthFrames++;
            job = j;
        } catch (Throwable ignored) {
        } finally { if (di != null) di.close(); if (ci != null) ci.close(); if (ii != null) ii.close(); }
    }

    private void workLoop() {
        while (alive) {
            DepthJob j = job;
            if (j == null) { try { Thread.sleep(10); } catch (InterruptedException e) { return; } continue; }
            try { integrate(j); } catch (Throwable ignored) { }
            job = null;
            long now = System.currentTimeMillis();
            if (now - lastMeshAt > 1000) {
                lastMeshAt = now;
                synchronized (tsdfLock) { Tsdf.Mesh m = tsdf.extract(2); mesh = Tsdf.dropSmall(m, 20); }
            }
        }
    }

    private void integrate(DepthJob j) {
        int step = 2, n = 0;
        synchronized (tsdfLock) {
            for (int v = 0; v < j.dh; v += step) for (int u = 0; u < j.dw; u += step) {
                int dmm = j.depth[v * j.dw + u] & 0xFFFF; if (dmm < 150 || dmm > 5000) continue;
                int cf = j.conf != null ? j.conf[v * j.dw + u] & 0xFF : 255; if (cf < 64) continue;
                float z = dmm / 1000f, xc = (u + 0.5f - j.cx) / j.fx * z, yc = -(v + 0.5f - j.cy) / j.fy * z, zc = -z;   // kamera ARCore: x vpravo, y nahoru, −z dopředu
                float wx = j.ox + j.pose16[0] * xc + j.pose16[3] * yc + j.pose16[6] * zc;
                float wy = j.oy + j.pose16[1] * xc + j.pose16[4] * yc + j.pose16[7] * zc;
                float wz = j.oz + j.pose16[2] * xc + j.pose16[5] * yc + j.pose16[8] * zc;
                int rgb = -1;
                if (j.yPlane != null) {
                    int cx = Math.min(j.cw - 1, (int) ((u + 0.5f) * j.cw / j.dw)), cy = Math.min(j.ch - 1, (int) ((v + 0.5f) * j.ch / j.dh));
                    int Y = j.yPlane[cy * j.yStride + cx] & 255, ui = (cy / 2) * j.uvStride + (cx / 2) * j.uvPix;
                    if (ui < j.uPlane.length && ui < j.vPlane.length) {
                        int U = (j.uPlane[ui] & 255) - 128, V = (j.vPlane[ui] & 255) - 128;
                        int r = clamp(Y + (int) (1.402f * V)), g = clamp(Y - (int) (0.344f * U + 0.714f * V)), bb = clamp(Y + (int) (1.772f * U));
                        rgb = (r << 16) | (g << 8) | bb;
                    }
                }
                // TSDF v (E, N, U) = (x, −z, y)
                tsdf.carve(j.ox, -j.oz, j.oy, wx, -wz, wy);
                tsdf.integrate(j.ox, -j.oz, j.oy, wx, -wz, wy, rgb, cf >= 160 ? 2 : 1);
                n++;
            }
        }
        points += n;
    }
    static int clamp(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }

    private void save() {
        new Thread(new Runnable() { public void run() {
            String msg;
            try {
                Tsdf.Mesh m;
                synchronized (tsdfLock) { m = tsdf.extract(2); }
                m = Tsdf.dropSmall(m, 40); m = Tsdf.smooth(m, 2);
                if (m.triangles() == 0) msg = "Model je zatím prázdný";
                else {
                    File dir = new File(Environment.getExternalStorageDirectory(), "MAROS/vision/" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + "_arcore");
                    dir.mkdirs();
                    FileOutputStream fo = new FileOutputStream(new File(dir, "model.glb")); fo.write(Tsdf.glb(m)); fo.close();
                    fo = new FileOutputStream(new File(dir, "model.ply")); fo.write(Tsdf.ply(m)); fo.close();
                    msg = "Uloženo " + m.triangles() + " trojúhelníků: " + dir.getAbsolutePath() + " (model.glb, model.ply)";
                }
            } catch (Throwable e) { msg = "Uložení selhalo: " + e.getMessage(); }
            final String m2 = msg;
            h.post(new Runnable() { public void run() { toast(m2); } });
        } }).start();
    }
}
