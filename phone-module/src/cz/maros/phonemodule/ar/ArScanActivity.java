package cz.maros.phonemodule.ar;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.media.Image;
import android.opengl.GLES11Ext;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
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
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.ShortBuffer;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;
import cz.maros.phonemodule.vision.Tsdf;

/**
 * 3D sken stejně jako VoxelMap: ARCore v tomto telefonu dává polohu kamery v šesti osách a Raw Depth se spolehlivostí,
 * hloubka se slévá do TSDF (kostky 3 cm) a síť (Surface Nets) se kreslí přes obraz kamery.
 * Zpracování hloubky odpovídá VoxelMap (Mapper.integrateModel): spolehlivost ≥ 128, 0,2–3 m, každý 2. pixel na 160 px šířky,
 * váha 1–3, rozmazané snímky (rychlý pohyb) se přeskočí, žádné vyřezávání; síť ze všech změřených kostek, vyhlazená.
 * Pohled „3D“ = prohlížení modelu prstem (otáčení, přiblížení, posun), lze otevřít i dřív uložené skeny z MAROS/vision.
 * Souřadnice: svět ARCore (Y nahoru) = v TSDF (E = x, N = −z, U = y).
 */
public class ArScanActivity extends Activity implements GLSurfaceView.Renderer {
    static final float MIN_RANGE = 0.20f, MAX_RANGE = 3.0f;           // m, jako VoxelMap MODEL_MAX_RANGE
    static final int CONF_MIN = 128;                                    // 0..255, jako VoxelMap
    static final long PERIOD_MS = 200;                                  // integrace nejvýš 5× za s (nebo 2× doba zpracování)
    static final float MAX_ANG = 1.0f, MAX_LIN = 0.8f;                  // rad/s, m/s – rychleji = rozmazaný snímek

    static final int VIEW_AR_MESH = 0, VIEW_AR_ONLY = 1, VIEW_3D = 2;

    private GLSurfaceView gl;
    private Session session;
    private final Handler h = new Handler();
    private TextView status;
    private Button runBtn, viewBtn;
    private volatile boolean scanning = true, depthOk, sharp = true;
    private volatile int viewMode = VIEW_AR_MESH;
    private volatile String state = "spouštím ARCore…";
    private float d;

    private volatile Tsdf tsdf = new Tsdf(0.03f, 20000);
    private volatile Tsdf.Mesh mesh;
    private volatile Tsdf.Mesh loaded; private volatile String loadedName;   // otevřený uložený sken (sken z kamery se pak nekreslí)
    private long depthFrames, points, skipped; private long lastDepthTs, lastMeshAt, lastJobAt; private volatile long jobMs;
    private final Object tsdfLock = new Object();
    private Thread worker; private volatile boolean alive = true;
    private volatile DepthJob job;
    private boolean installAsked;
    private final float[] lastQ = new float[4], lastP = new float[3]; private long lastPoseNs; private float angSpeed, linSpeed;

    static final class DepthJob {
        short[] depth; byte[] conf; int dw, dh; float fx, fy, cx, cy; final float[] m = new float[16];
        byte[] yPlane, uPlane, vPlane; int cw, ch, yStride, yPix, uStride, uPix, vStride, vPix; float cfx, cfy, ccx, ccy;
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
        runBtn = btn(bar, "⏸ Pauza", 0xFF2E7D32, new Runnable() { public void run() { setScanning(!scanning); } });
        viewBtn = btn(bar, "Pohled ▾", 0xFF1565C0, new Runnable() { public void run() { viewMenu(); } });
        btn(bar, "Upravit ▾", 0xFF6D4C41, new Runnable() { public void run() { editMenu(); } });
        btn(bar, "Soubor ▾", 0xFF00897B, new Runnable() { public void run() { fileMenu(); } });
        root.addView(bar, new FrameLayout.LayoutParams(-1, (int) (48 * d), Gravity.TOP));
        status = new TextView(this); status.setTextColor(Color.WHITE); status.setTextSize(12); status.setBackgroundColor(0x88000000); status.setPadding((int) (8 * d), (int) (4 * d), (int) (8 * d), (int) (4 * d));
        root.addView(status, new FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM));
        setContentView(root);
        initTouch();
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
        Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, -1, 1); lp.leftMargin = (int) (2 * d); bar.addView(b, lp); return b;
    }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); }

    private void setScanning(boolean on) {
        if (on && loaded != null) { loaded = null; loadedName = null; uploaded = null; undo.clear(); }   // skenovat dál = zpět ke skenu z kamery
        scanning = on;
        runBtn.setText(on ? "⏸ Pauza" : "▶ Skenovat"); runBtn.setBackgroundColor(on ? 0xFF2E7D32 : 0xFF37474F);
    }

    private void viewMenu() {
        String[] it = { (viewMode == VIEW_AR_MESH ? "✓ " : "") + "Síť přes obraz kamery",
                (viewMode == VIEW_AR_ONLY ? "✓ " : "") + "Jen obraz kamery",
                (viewMode == VIEW_3D ? "✓ " : "") + "3D prohlížení – 1 prst otáčí, 2 prsty přiblíží a posunou, dvojklik = celý model" };
        new AlertDialog.Builder(this).setTitle("Pohled").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { setView(w); } }).show();
    }
    private void setView(int w) {
        if (w == VIEW_3D && viewMode != VIEW_3D) fitPending = true;
        viewMode = w;
        viewBtn.setText(w == VIEW_3D ? "3D ▾" : w == VIEW_AR_ONLY ? "Obraz ▾" : "Pohled ▾");
    }

    private void fileMenu() {
        String[] it = { "Uložit sken (model.glb + model.ply)", "Otevřít uložený sken…", "Projít jako v simulaci (Nemovitosti: chůze, mapa, robot)…", "Nový sken (smazat model)" };
        new AlertDialog.Builder(this).setTitle("Soubor").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) save(false);
            else if (w == 1) openDialog();
            else if (w == 2) save(true);
            else { synchronized (tsdfLock) { tsdf.clear(); mesh = null; points = 0; } loaded = null; loadedName = null; uploaded = null; undo.clear(); toast("Model vymazán"); }
        } }).show();
    }

    private final Runnable tick = new Runnable() { public void run() {
        if (!alive) return;
        Tsdf.Mesh m = loaded != null ? loaded : mesh;
        String s = loaded != null ? "OTEVŘENO: " + loadedName + " · síť " + m.triangles() + " trojúhelníků"
                : state + String.format(Locale.US, " · hloubka %s · snímků %d (rozmazaných %d) · měření %d · bloků %d · síť %d trojúhelníků%s",
                    depthOk ? "ARCore" : "není", depthFrames, skipped, points, tsdf.blockCount(), m != null ? m.triangles() : 0, tsdf.full() ? " · PAMĚŤ PLNÁ" : "");
        status.setText(s);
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
                if (av != ArCoreApk.Availability.SUPPORTED_INSTALLED) {         // nainstalované ARCore instalaci nevolá
                    try {
                        ArCoreApk.InstallStatus is = ArCoreApk.getInstance().requestInstall(this, !installAsked);
                        if (is == ArCoreApk.InstallStatus.INSTALL_REQUESTED) { installAsked = true; return; }
                    } catch (Throwable ie) {                                     // instalační okno nejde otevřít → obchod Play
                        if (ie.getClass().getSimpleName().contains("UserDeclined")) { toast("Bez „Google Play Services for AR“ nejde skenovat"); finish(); return; }
                        try { startActivity(new android.content.Intent(android.content.Intent.ACTION_VIEW, android.net.Uri.parse("market://details?id=com.google.ar.core"))); } catch (Throwable ignored) { }
                        toast("Nainstaluj nebo aktualizuj „Google Play Services for AR“ a otevři sken znovu"); finish(); return;
                    }
                }
                session = new Session(this);
                Config c = new Config(session);
                if (session.isDepthModeSupported(Config.DepthMode.RAW_DEPTH_ONLY)) { c.setDepthMode(Config.DepthMode.RAW_DEPTH_ONLY); depthOk = true; }
                else { c.setDepthMode(Config.DepthMode.DISABLED); depthOk = false; toast("Telefon nemá Raw Depth ARCore – model se nevytvoří"); }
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
        alive = false; h.removeCallbacks(tick); if (worker != null) worker.interrupt();
        if (session != null) { session.close(); session = null; }
        super.onDestroy();
    }

    // ------------------------------------------------------------ GL
    private int camTex, bgProg, meshProg;
    private FloatBuffer quad, quadUv; private int vw, vh;
    private final float[] proj = new float[16], view = new float[16], vp = new float[16];
    private FloatBuffer mPos, mNrm, mCol; private ShortBuffer mIdx; private int mCount; private volatile Tsdf.Mesh uploaded;
    private final float[] bbox = new float[6];                          // min/max v GL (x, y, z) nahrané sítě
    private FloatBuffer grid; private int gridN;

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
        uploaded = null;                                                   // nový GL kontext: síť nahrát znovu
    }
    static FloatBuffer fb(float[] a) { FloatBuffer b = ByteBuffer.allocateDirect(a.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer(); b.put(a).position(0); return b; }

    @Override public void onSurfaceChanged(GL10 g, int w, int hh) {
        vw = w; vh = hh; GLES20.glViewport(0, 0, w, hh);
        if (session != null) session.setDisplayGeometry(getWindowManager().getDefaultDisplay().getRotation(), w, hh);
    }

    @Override public void onDrawFrame(GL10 g) {
        boolean v3 = viewMode == VIEW_3D;
        if (v3) GLES20.glClearColor(0.07f, 0.09f, 0.12f, 1f); else GLES20.glClearColor(0, 0, 0, 1);
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        Session s = session;
        if (s != null) {
            try {
                s.setCameraTextureName(camTex);
                Frame f = s.update();
                if (f.hasDisplayGeometryChanged()) { quad.position(0); quadUv.position(0); f.transformCoordinates2d(Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES, quad, Coordinates2d.TEXTURE_NORMALIZED, quadUv); }
                if (!v3) drawBackground();
                Camera cam = f.getCamera();
                if (cam.getTrackingState() != TrackingState.TRACKING) {
                    state = "ARCore hledá polohu: " + cam.getTrackingFailureReason() + " – pohni telefonem pomalu, víc světla a textury";
                } else {
                    trackSpeed(cam.getPose(), f.getTimestamp());
                    state = !scanning ? "pozastaveno" : sharp ? "SKENUJE – pomalu obcházej předměty" : "MOC RYCHLE – zpomal (rozmazané snímky se přeskakují)";
                    cam.getProjectionMatrix(proj, 0, 0.05f, 30f); cam.getViewMatrix(view, 0); Matrix.multiplyMM(vp, 0, proj, 0, view, 0);
                    if (scanning && depthOk && loaded == null) takeDepth(f, cam);
                    if (viewMode == VIEW_AR_MESH && loaded == null) drawMesh(vp, 0.72f);
                }
            } catch (Throwable e) { state = "ARCore: " + e.getClass().getSimpleName(); }
        }
        if (v3) draw3d();
    }

    private void trackSpeed(Pose p, long ns) {
        float[] q = new float[4]; p.getRotationQuaternion(q, 0);
        if (lastPoseNs != 0 && ns > lastPoseNs) {
            float dt = (ns - lastPoseNs) / 1e9f;
            float dot = Math.abs(q[0] * lastQ[0] + q[1] * lastQ[1] + q[2] * lastQ[2] + q[3] * lastQ[3]);
            float ang = 2f * (float) Math.acos(Math.min(1f, dot));
            float dx = p.tx() - lastP[0], dy = p.ty() - lastP[1], dz = p.tz() - lastP[2];
            angSpeed = angSpeed * 0.6f + ang / dt * 0.4f; linSpeed = linSpeed * 0.6f + (float) Math.sqrt(dx * dx + dy * dy + dz * dz) / dt * 0.4f;
            sharp = angSpeed < MAX_ANG && linSpeed < MAX_LIN;
        }
        System.arraycopy(q, 0, lastQ, 0, 4); lastP[0] = p.tx(); lastP[1] = p.ty(); lastP[2] = p.tz(); lastPoseNs = ns;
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

    /** Nahraje síť (E, N, U) do GL jako svět ARCore (x = E, y = U, z = −N); nad 32 767 vrcholů bez indexů. */
    private boolean upload() {
        Tsdf.Mesh m = loaded != null ? loaded : mesh; if (m == null || m.ni == 0) return false;
        if (m == uploaded) return true;
        uploaded = m;
        float[] p = new float[m.nv * 3], n = new float[m.nv * 3], c = new float[m.nv * 3];
        float x0 = 1e9f, y0 = 1e9f, z0 = 1e9f, x1 = -1e9f, y1 = -1e9f, z1 = -1e9f;
        for (int i = 0; i < m.nv; i++) {
            float x = m.pos[3 * i], y = m.pos[3 * i + 2], z = -m.pos[3 * i + 1];
            p[3 * i] = x; p[3 * i + 1] = y; p[3 * i + 2] = z;
            n[3 * i] = m.nrm[3 * i]; n[3 * i + 1] = m.nrm[3 * i + 2]; n[3 * i + 2] = -m.nrm[3 * i + 1];
            int r = m.col[4 * i] & 255, g = m.col[4 * i + 1] & 255, b = m.col[4 * i + 2] & 255;   // barva RGBA (4 bajty na vrchol)
            if (r == 0 && g == 0 && b == 0) { r = g = b = 170; }                                    // bez barvy = šedá
            c[3 * i] = r / 255f; c[3 * i + 1] = g / 255f; c[3 * i + 2] = b / 255f;
            if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; if (z < z0) z0 = z; if (z > z1) z1 = z;
        }
        bbox[0] = x0; bbox[1] = y0; bbox[2] = z0; bbox[3] = x1; bbox[4] = y1; bbox[5] = z1;
        boolean small = m.nv < 32767;
        if (small) {
            short[] idx = new short[m.ni]; for (int i = 0; i < m.ni; i++) idx[i] = (short) m.idx[i];
            mPos = fb(p); mNrm = fb(n); mCol = fb(c); mIdx = ShortBuffer.wrap(idx); mCount = m.ni;
        } else {
            float[] p2 = new float[m.ni * 3], n2 = new float[m.ni * 3], c2 = new float[m.ni * 3];
            for (int i = 0; i < m.ni; i++) { int v = m.idx[i]; System.arraycopy(p, 3 * v, p2, 3 * i, 3); System.arraycopy(n, 3 * v, n2, 3 * i, 3); System.arraycopy(c, 3 * v, c2, 3 * i, 3); }
            mPos = fb(p2); mNrm = fb(n2); mCol = fb(c2); mCount = -m.ni;
        }
        buildGrid();
        return true;
    }

    private void drawMesh(float[] mvp, float alpha) {
        if (!upload()) return;
        GLES20.glEnable(GLES20.GL_DEPTH_TEST);
        if (alpha < 1f) { GLES20.glEnable(GLES20.GL_BLEND); GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA); }
        GLES20.glUseProgram(meshProg);
        GLES20.glUniformMatrix4fv(GLES20.glGetUniformLocation(meshProg, "m"), 1, false, mvp, 0);
        GLES20.glUniform1f(GLES20.glGetUniformLocation(meshProg, "a"), alpha);
        int ap = GLES20.glGetAttribLocation(meshProg, "p"), an = GLES20.glGetAttribLocation(meshProg, "n"), ac = GLES20.glGetAttribLocation(meshProg, "c");
        mPos.position(0); mNrm.position(0); mCol.position(0);
        GLES20.glVertexAttribPointer(ap, 3, GLES20.GL_FLOAT, false, 0, mPos); GLES20.glVertexAttribPointer(an, 3, GLES20.GL_FLOAT, false, 0, mNrm); GLES20.glVertexAttribPointer(ac, 3, GLES20.GL_FLOAT, false, 0, mCol);
        GLES20.glEnableVertexAttribArray(ap); GLES20.glEnableVertexAttribArray(an); GLES20.glEnableVertexAttribArray(ac);
        if (mCount > 0) { mIdx.position(0); GLES20.glDrawElements(GLES20.GL_TRIANGLES, mCount, GLES20.GL_UNSIGNED_SHORT, mIdx); }
        else if (mCount < 0) GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, -mCount);
        GLES20.glDisableVertexAttribArray(ap); GLES20.glDisableVertexAttribArray(an); GLES20.glDisableVertexAttribArray(ac);
        GLES20.glDisable(GLES20.GL_BLEND);
    }

    // ------------------------------------------------------------ 3D prohlížení
    private volatile float yaw = 35, pitch = 30, dist = 3, tx, ty, tz; private volatile boolean fitPending = true;
    private final float[] pr3 = new float[16], vw3 = new float[16], vp3 = new float[16];

    private void fit() {
        tx = (bbox[0] + bbox[3]) / 2; ty = (bbox[1] + bbox[4]) / 2; tz = (bbox[2] + bbox[5]) / 2;
        float dx = bbox[3] - bbox[0], dy = bbox[4] - bbox[1], dz = bbox[5] - bbox[2];
        dist = Math.max(0.5f, (float) Math.sqrt(dx * dx + dy * dy + dz * dz) * 1.1f);
        yaw = 35; pitch = 30;
    }

    /** Podlahová mřížka 0,5 m pod modelem (na nejnižším bodě), přes celý model + 1 m. */
    private void buildGrid() {
        float st = 0.5f, y = bbox[1];
        float x0 = (float) Math.floor((bbox[0] - 1) / st) * st, x1 = (float) Math.ceil((bbox[3] + 1) / st) * st;
        float z0 = (float) Math.floor((bbox[2] - 1) / st) * st, z1 = (float) Math.ceil((bbox[5] + 1) / st) * st;
        int nx = Math.min(200, Math.round((x1 - x0) / st) + 1), nz = Math.min(200, Math.round((z1 - z0) / st) + 1);
        float[] a = new float[(nx + nz) * 6]; int k = 0;
        for (int i = 0; i < nx; i++) { float x = x0 + i * st; a[k++] = x; a[k++] = y; a[k++] = z0; a[k++] = x; a[k++] = y; a[k++] = z1; }
        for (int i = 0; i < nz; i++) { float z = z0 + i * st; a[k++] = x0; a[k++] = y; a[k++] = z; a[k++] = x1; a[k++] = y; a[k++] = z; }
        grid = fb(a); gridN = k / 3;
    }

    private void draw3d() {
        if (!upload()) return;
        if (fitPending) { fit(); fitPending = false; }
        float asp = vh > 0 ? vw / (float) vh : 1f;
        Matrix.perspectiveM(pr3, 0, 60f, asp, Math.max(0.01f, dist * 0.01f), dist * 20 + 50);
        double yr = Math.toRadians(yaw), pr = Math.toRadians(pitch);
        float ex = tx + dist * (float) (Math.cos(pr) * Math.sin(yr)), ey = ty + dist * (float) Math.sin(pr), ez = tz + dist * (float) (Math.cos(pr) * Math.cos(yr));
        Matrix.setLookAtM(vw3, 0, ex, ey, ez, tx, ty, tz, 0, 1, 0);
        Matrix.multiplyMM(vp3, 0, pr3, 0, vw3, 0);
        // mřížka
        if (grid != null) {
            GLES20.glEnable(GLES20.GL_DEPTH_TEST);
            GLES20.glUseProgram(meshProg);
            GLES20.glUniformMatrix4fv(GLES20.glGetUniformLocation(meshProg, "m"), 1, false, vp3, 0);
            GLES20.glUniform1f(GLES20.glGetUniformLocation(meshProg, "a"), 1f);
            int ap = GLES20.glGetAttribLocation(meshProg, "p"), an = GLES20.glGetAttribLocation(meshProg, "n"), ac = GLES20.glGetAttribLocation(meshProg, "c");
            GLES20.glDisableVertexAttribArray(an); GLES20.glDisableVertexAttribArray(ac);
            GLES20.glVertexAttrib3f(an, 0, 1, 0); GLES20.glVertexAttrib3f(ac, 0.30f, 0.36f, 0.42f);
            grid.position(0); GLES20.glVertexAttribPointer(ap, 3, GLES20.GL_FLOAT, false, 0, grid); GLES20.glEnableVertexAttribArray(ap);
            GLES20.glLineWidth(1.5f * d); GLES20.glDrawArrays(GLES20.GL_LINES, 0, gridN);
            GLES20.glDisableVertexAttribArray(ap);
        }
        drawMesh(vp3, 1f);
    }

    private ScaleGestureDetector scaleDet; private float lx, ly, lmx, lmy; private int lastCount; private long lastTap;
    private void initTouch() {
        scaleDet = new ScaleGestureDetector(this, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override public boolean onScale(ScaleGestureDetector g) { dist = Math.max(0.1f, Math.min(200f, dist / g.getScaleFactor())); return true; }
        });
        gl.setOnTouchListener(new View.OnTouchListener() { @Override public boolean onTouch(View v, MotionEvent e) {
            if (viewMode != VIEW_3D) return false;
            scaleDet.onTouchEvent(e);
            int n = e.getPointerCount(); float mx = 0, my = 0;
            for (int i = 0; i < n; i++) { mx += e.getX(i); my += e.getY(i); } mx /= n; my /= n;
            int a = e.getActionMasked();
            if (a == MotionEvent.ACTION_DOWN) {
                long now = System.currentTimeMillis(); if (now - lastTap < 300) fitPending = true; lastTap = now;
            }
            if (a == MotionEvent.ACTION_MOVE && n == lastCount) {
                if (n == 1) {
                    yaw -= (mx - lx) * 0.35f; pitch = Math.max(-89f, Math.min(89f, pitch + (my - ly) * 0.35f));
                } else {                                                     // posun cíle v rovině obrazovky
                    float k = dist / Math.max(1, vh) * 1.2f, dx = (mx - lmx) * k, dy = (my - lmy) * k;
                    double yr = Math.toRadians(yaw), pr = Math.toRadians(pitch);
                    float rx = (float) Math.cos(yr), rz = (float) -Math.sin(yr);                         // vpravo
                    float ux = (float) (-Math.sin(pr) * Math.sin(yr)), uy = (float) Math.cos(pr), uz = (float) (-Math.sin(pr) * Math.cos(yr));   // nahoru
                    tx += -dx * rx + dy * ux; ty += dy * uy; tz += -dx * rz + dy * uz;
                }
            }
            lx = mx; ly = my; lmx = mx; lmy = my; lastCount = (a == MotionEvent.ACTION_POINTER_UP || a == MotionEvent.ACTION_UP) ? -1 : n;
            return true;
        } });
    }

    // ------------------------------------------------------------ hloubka -> TSDF (jako VoxelMap)
    /** Intrinsika pro obraz w×h: vybere texturu nebo CPU obraz podle poměru stran (jako VoxelMap.intrinsicsFor). */
    static float[] intrinsicsFor(Camera cam, int w, int hh) {
        CameraIntrinsics tex = cam.getTextureIntrinsics(), img = cam.getImageIntrinsics();
        float asp = w / (float) hh;
        int[] td = tex.getImageDimensions(), id = img.getImageDimensions();
        CameraIntrinsics in = Math.abs(td[0] / (float) td[1] - asp) <= Math.abs(id[0] / (float) id[1] - asp) ? tex : img;
        float[] f = in.getFocalLength(), c = in.getPrincipalPoint(); int[] dm = in.getImageDimensions();
        float sx = w / (float) dm[0], sy = hh / (float) dm[1];
        return new float[] { f[0] * sx, f[1] * sy, c[0] * sx, c[1] * sy };
    }

    private void takeDepth(Frame f, Camera cam) {
        long now = System.currentTimeMillis();
        if (job != null || now - lastJobAt < Math.max(PERIOD_MS, jobMs * 2)) return;   // pracovní vlákno nestíhá → méně často
        Image di = null, ci = null, ii = null;
        try {
            di = f.acquireRawDepthImage16Bits();
            long ts = di.getTimestamp(); if (ts == lastDepthTs) return; lastDepthTs = ts;
            if (!sharp) { skipped++; return; }
            try { ci = f.acquireRawDepthConfidenceImage(); } catch (Throwable e) { ci = null; }
            try { ii = f.acquireCameraImage(); } catch (Throwable e) { ii = null; }
            DepthJob j = new DepthJob();
            j.dw = di.getWidth(); j.dh = di.getHeight();
            Image.Plane dp = di.getPlanes()[0]; ByteBuffer db = dp.getBuffer().order(ByteOrder.LITTLE_ENDIAN); int rs = dp.getRowStride(), ps = dp.getPixelStride();
            j.depth = new short[j.dw * j.dh];
            for (int y = 0; y < j.dh; y++) for (int x = 0; x < j.dw; x++) j.depth[y * j.dw + x] = db.getShort(y * rs + x * ps);
            if (ci != null) { Image.Plane cp = ci.getPlanes()[0]; ByteBuffer cb = cp.getBuffer(); int crs = cp.getRowStride(), cps = cp.getPixelStride(); j.conf = new byte[j.dw * j.dh];
                for (int y = 0; y < j.dh; y++) for (int x = 0; x < j.dw; x++) j.conf[y * j.dw + x] = cb.get(y * crs + x * cps); }
            float[] k = intrinsicsFor(cam, j.dw, j.dh); j.fx = k[0]; j.fy = k[1]; j.cx = k[2]; j.cy = k[3];
            cam.getPose().toMatrix(j.m, 0);
            if (ii != null) {                                                // barva: YUV_420_888, bod se promítá intrinsikou CPU obrazu
                Image.Plane[] pl = ii.getPlanes(); j.cw = ii.getWidth(); j.ch = ii.getHeight();
                j.yStride = pl[0].getRowStride(); j.yPix = pl[0].getPixelStride();
                j.uStride = pl[1].getRowStride(); j.uPix = pl[1].getPixelStride(); j.vStride = pl[2].getRowStride(); j.vPix = pl[2].getPixelStride();
                j.yPlane = bytes(pl[0].getBuffer()); j.uPlane = bytes(pl[1].getBuffer()); j.vPlane = bytes(pl[2].getBuffer());
                CameraIntrinsics in = cam.getImageIntrinsics(); float[] fl = in.getFocalLength(), pp = in.getPrincipalPoint(); int[] dim = in.getImageDimensions();
                float sx = j.cw / (float) dim[0], sy = j.ch / (float) dim[1];
                j.cfx = fl[0] * sx; j.cfy = fl[1] * sy; j.ccx = pp[0] * sx; j.ccy = pp[1] * sy;
            }
            depthFrames++; lastJobAt = now;
            job = j;
        } catch (Throwable ignored) {                                        // NotYetAvailable – hloubka ještě není
        } finally { if (di != null) di.close(); if (ci != null) ci.close(); if (ii != null) ii.close(); }
    }
    static byte[] bytes(ByteBuffer b) { byte[] a = new byte[b.remaining()]; b.get(a); return a; }

    private void workLoop() {
        android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_BACKGROUND);   // nebrat výkon ARCore a kreslení
        while (alive) {
            DepthJob j = job;
            if (j == null) { try { Thread.sleep(10); } catch (InterruptedException e) { return; } continue; }
            long t0 = System.currentTimeMillis();
            try { integrate(j); } catch (Throwable ignored) { }
            jobMs = System.currentTimeMillis() - t0;
            job = null;
            long now = System.currentTimeMillis();
            if (now - lastMeshAt > 1500) {
                Tsdf.Mesh m;
                synchronized (tsdfLock) { m = tsdf.extract(1); }
                mesh = Tsdf.smooth(m, 2);
                lastMeshAt = System.currentTimeMillis();
            }
        }
    }

    private void integrate(DepthJob j) {
        int step = 2 * Math.max(1, j.dw / 160), n = 0; float[] m = j.m;
        float ox = m[12], oy = m[13], oz = m[14];
        synchronized (tsdfLock) {
            for (int v = 0; v < j.dh; v += step) for (int u = 0; u < j.dw; u += step) {
                int i = v * j.dw + u;
                int mm = j.depth[i] & 0xFFFF; if (mm == 0) continue;
                int cf = j.conf != null ? j.conf[i] & 0xFF : 255; if (cf < CONF_MIN) continue;
                float dist = mm / 1000f; if (dist < MIN_RANGE || dist > MAX_RANGE) continue;
                float xc = dist * (u - j.cx) / j.fx, yc = dist * (j.cy - v) / j.fy, zc = -dist;          // kamera ARCore: x vpravo, y nahoru, −z dopředu
                float wx = m[0] * xc + m[4] * yc + m[8] * zc + m[12];
                float wy = m[1] * xc + m[5] * yc + m[9] * zc + m[13];
                float wz = m[2] * xc + m[6] * yc + m[10] * zc + m[14];
                int rgb = -1;
                if (j.yPlane != null) {
                    int pu = (int) (j.ccx + j.cfx * xc / dist + 0.5f), pv = (int) (j.ccy - j.cfy * yc / dist + 0.5f);
                    if (pu >= 0 && pv >= 0 && pu < j.cw && pv < j.ch) {
                        int yi = pv * j.yStride + pu * j.yPix, ui = (pv / 2) * j.uStride + (pu / 2) * j.uPix, vi = (pv / 2) * j.vStride + (pu / 2) * j.vPix;
                        if (yi < j.yPlane.length && ui < j.uPlane.length && vi < j.vPlane.length) {
                            int Y = j.yPlane[yi] & 255, U = (j.uPlane[ui] & 255) - 128, V = (j.vPlane[vi] & 255) - 128;
                            rgb = (clamp(Y + (int) (1.402f * V)) << 16) | (clamp(Y - (int) (0.344f * U + 0.714f * V)) << 8) | clamp(Y + (int) (1.772f * U));
                        }
                    }
                }
                int w = 1 + (dist < 1.0f ? 1 : 0) + (cf >= 220 ? 1 : 0);
                tsdf.integrate(ox, -oz, oy, wx, -wz, wy, rgb, w);              // TSDF v (E, N, U) = (x, −z, y)
                n++;
            }
        }
        points += n;
    }
    static int clamp(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }

    // ------------------------------------------------------------ soubory
    static File visionDir() { return new File(Environment.getExternalStorageDirectory(), "MAROS/vision"); }

    /** Aktuální síť k úpravám / uložení: otevřená (upravená) nebo z živého skenu (vyhlazená, bez drobných kousků). */
    private Tsdf.Mesh current() {
        Tsdf.Mesh l = loaded; if (l != null) return l;
        Tsdf.Mesh m; synchronized (tsdfLock) { m = tsdf.extract(1); }
        return Tsdf.smooth(Tsdf.dropSmall(m, 40), 2);
    }

    /** Uloží model.glb + model.ply; walk = potom otevřít v Nemovitostech (chůze po modelu jako v simulaci). */
    private void save(final boolean walk) {
        final boolean edited = loaded != null;
        new Thread(new Runnable() { public void run() {
            String msg; File glb = null;
            try {
                Tsdf.Mesh m = current();
                if (m.triangles() == 0) msg = "Model je zatím prázdný";
                else {
                    File dir = new File(visionDir(), new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + (edited ? "_arcore_upraveno" : "_arcore"));
                    dir.mkdirs();
                    glb = new File(dir, "model.glb");
                    FileOutputStream fo = new FileOutputStream(glb); fo.write(Tsdf.glb(m)); fo.close();
                    fo = new FileOutputStream(new File(dir, "model.ply")); fo.write(Tsdf.ply(m)); fo.close();
                    msg = "Uloženo " + m.triangles() + " trojúhelníků: " + dir.getAbsolutePath() + " (model.glb, model.ply)";
                }
            } catch (Throwable e) { msg = "Uložení selhalo: " + e.getMessage(); glb = null; }
            final String m2 = msg; final File g2 = glb;
            h.post(new Runnable() { public void run() {
                toast(m2);
                if (walk && g2 != null) {
                    setScanning(false);
                    android.content.Intent i = new android.content.Intent(ArScanActivity.this, cz.maros.phonemodule.operator.PropertyActivity.class);
                    i.putExtra("importFile", g2.getAbsolutePath()); i.putExtra("importName", "Sken " + g2.getParentFile().getName() + ".glb");
                    i.putExtra("importUnit", 1.0); i.putExtra("walk", true);
                    startActivity(i);
                }
            } });
        } }).start();
    }

    // ------------------------------------------------------------ úpravy
    private final ArrayList<Tsdf.Mesh> undo = new ArrayList<Tsdf.Mesh>();

    private void editMenu() {
        String[] it = { "Uzavřít díry – malé (do ~30 cm)", "Uzavřít díry – i velké (do ~1 m)", "Odstranit malé kousky (odletlé body)",
                "Oříznout výšku (podlaha / strop)…", "Vyhladit", "Zpět o krok" + (undo.isEmpty() ? " (není co)" : " (" + undo.size() + ")") };
        new AlertDialog.Builder(this).setTitle("Upravit model").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            if (w == 0) edit(0, 40, 0, 0); else if (w == 1) edit(0, 130, 0, 0); else if (w == 2) edit(1, 0, 0, 0);
            else if (w == 3) cropDialog(); else if (w == 4) edit(3, 0, 0, 0);
            else if (!undo.isEmpty()) { loaded = undo.remove(undo.size() - 1); uploaded = null; toast("Vráceno"); }
        } }).show();
    }

    private void cropDialog() {
        final Tsdf.Mesh m0 = current(); if (m0.triangles() == 0) { toast("Model je zatím prázdný"); return; }
        final float[] zr = Tsdf.zRange(m0);
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        TextView t = new TextView(this); t.setText(String.format(Locale.US, "Výška modelu %.2f m (od nejnižšího bodu). Ponechat od – do [m]:", zr[1] - zr[0])); l.addView(t);
        final android.widget.EditText a = new android.widget.EditText(this), b = new android.widget.EditText(this);
        a.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL | android.text.InputType.TYPE_NUMBER_FLAG_SIGNED);
        b.setInputType(a.getInputType()); a.setText("0"); b.setText(String.format(Locale.US, "%.2f", zr[1] - zr[0])); a.setHint("od (0 = podlaha)"); b.setHint("do (např. 2.4 = bez stropu)");
        l.addView(a); l.addView(b);
        new AlertDialog.Builder(this).setTitle("Oříznout výšku").setView(l).setPositiveButton("Oříznout", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) {
            try { edit(2, 0, zr[0] + Float.parseFloat(a.getText().toString().replace(',', '.')), zr[0] + Float.parseFloat(b.getText().toString().replace(',', '.'))); }
            catch (Throwable e) { toast("Neplatné číslo"); }
        } }).setNegativeButton("Zrušit", null).show();
    }

    /** op: 0 = uzavřít díry (n hran), 1 = malé kousky, 2 = ořez výšky z0..z1, 3 = vyhladit. Výsledek se zobrazí jako otevřený (upravený) model. */
    private void edit(final int op, final int n, final float z0, final float z1) {
        final boolean wasLive = loaded == null;
        setScanning(false);
        new Thread(new Runnable() { public void run() {
            Tsdf.Mesh before = current(), r; String msg;
            if (op == 0) { r = Tsdf.fillHoles(before, n); msg = "Uzavřeno děr: " + Tsdf.holesFilled; }
            else if (op == 1) { r = Tsdf.dropSmall(before, 300); msg = "Odstraněno " + (before.triangles() - r.triangles()) + " trojúhelníků v malých kouscích"; }
            else if (op == 2) { r = Tsdf.cropZ(before, z0, z1); msg = "Oříznuto " + (before.triangles() - r.triangles()) + " trojúhelníků"; }
            else { r = Tsdf.smooth(before, 2); msg = "Vyhlazeno"; }
            final Tsdf.Mesh b2 = before, r2 = r; final String m2 = msg;
            h.post(new Runnable() { public void run() {
                if (undo.size() >= 10) undo.remove(0);
                undo.add(b2);
                loaded = r2; if (wasLive || loadedName == null) loadedName = "upravený sken"; uploaded = null;
                toast(m2 + " · Soubor ▾ → Uložit / Projít jako v simulaci");
            } });
        } }).start();
    }

    /** Seznam uložených modelů (MAROS/vision/<složka>/model.ply), nejnovější první – ARCore i 3D model z obrazu (B). */
    private void openDialog() {
        File[] ds = visionDir().listFiles();
        final ArrayList<File> fs = new ArrayList<File>();
        if (ds != null) { Arrays.sort(ds); for (int i = ds.length - 1; i >= 0; i--) { File p = new File(ds[i], "model.ply"); if (ds[i].isDirectory() && p.isFile()) fs.add(p); } }
        if (fs.isEmpty()) { toast("V MAROS/vision zatím není žádný uložený model"); return; }
        String[] it = new String[fs.size()];
        for (int i = 0; i < it.length; i++) { File p = fs.get(i); it[i] = p.getParentFile().getName() + "  (" + p.length() / 1024 + " kB)"; }
        new AlertDialog.Builder(this).setTitle("Otevřít uložený sken").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { load(fs.get(w)); } }).show();
    }

    private void load(final File f) {
        toast("Načítám " + f.getParentFile().getName() + "…");
        new Thread(new Runnable() { public void run() {
            Tsdf.Mesh m = null;
            try {
                byte[] b = new byte[(int) f.length()]; FileInputStream in = new FileInputStream(f);
                int o = 0; while (o < b.length) { int r = in.read(b, o, b.length - o); if (r < 0) break; o += r; } in.close();
                m = Tsdf.readPly(b);
            } catch (Throwable ignored) { }
            final Tsdf.Mesh mm = m;
            h.post(new Runnable() { public void run() {
                if (mm == null || mm.ni == 0) { toast("Soubor nejde přečíst (jiný formát PLY?)"); return; }
                setScanning(false); undo.clear();
                loaded = mm; loadedName = f.getParentFile().getName(); uploaded = null;
                setView(VIEW_3D); fitPending = true;
            } });
        } }).start();
    }
}
