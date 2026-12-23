package cz.maros.phonemodule.operator;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.view.MotionEvent;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * Zobrazení mračen bodů v OpenGL ES 2.0 (GL_POINTS, každé mračno vlastní VBO jen se živými body).
 * Ovládání: tah jedním prstem = otáčení kolem středu, dva prsty = přiblížení a posun, dvojité klepnutí = celé mračno.
 * Barvy: skutečné / podle výšky / intenzita / podle mračna (při spojování). Aktivní mračno lze zvýraznit.
 */
public class CloudView extends GLSurfaceView implements GLSurfaceView.Renderer {
    public final List<PointCloud> clouds = new ArrayList<PointCloud>();
    public double sx, sy, sz;                                      // počátek scény (první mračno)
    public volatile int colorMode = 0, active = 0;                 // 0 RGB, 1 výška, 2 intenzita, 3 podle mračna
    public volatile float pointSize = 2.5f;
    public volatile boolean highlightActive = false;
    // kamera
    public float tx, ty, tz, dist = 10, yaw = 30, pitch = 25;
    float zMin, zMax;
    private final Object lock = new Object();
    private int[] vbo = new int[0], cnt = new int[0]; private boolean[] dirty = new boolean[0];
    private int prog, aP, aC, uM, uS;
    private int W = 1, H = 1;
    public Runnable onChange;                                     // po dotyku (překreslení popisků)

    static final int[] PAL = { 0xFFFF7043, 0xFF42A5F5, 0xFF66BB6A, 0xFFFFCA28, 0xFFAB47BC, 0xFF26C6DA, 0xFFEC407A, 0xFF8D6E63 };

    public CloudView(Context c) {
        super(c);
        setEGLContextClientVersion(2);
        setRenderer(this);
        setRenderMode(RENDERMODE_WHEN_DIRTY);
    }

    // ---------------------------------------------------------------- scéna
    public void setClouds(List<PointCloud> l) {
        synchronized (lock) {
            clouds.clear(); clouds.addAll(l);
            if (!clouds.isEmpty()) { PointCloud a = clouds.get(0); sx = a.ox; sy = a.oy; sz = a.oz; }
            markAll();
        }
        fit(); requestRender();
    }
    public void addCloud(PointCloud pc) { synchronized (lock) { if (clouds.isEmpty()) { sx = pc.ox; sy = pc.oy; sz = pc.oz; } clouds.add(pc); markAll(); } requestRender(); }
    public void markAll() { synchronized (lock) { int n = clouds.size(); if (dirty.length != n) { boolean[] d2 = new boolean[n]; dirty = d2; } for (int i = 0; i < n; i++) dirty[i] = true; } requestRender(); }
    public void markDirty(int i) { synchronized (lock) { if (i < dirty.length) dirty[i] = true; } requestRender(); }

    /** Střed a vzdálenost kamery tak, aby bylo vidět všechno. */
    public void fit() {
        double[] b = sceneBounds(); if (b == null) return;
        tx = (float) ((b[0] + b[3]) / 2); ty = (float) ((b[1] + b[4]) / 2); tz = (float) ((b[2] + b[5]) / 2);
        double r = Math.sqrt(sq(b[3] - b[0]) + sq(b[4] - b[1]) + sq(b[5] - b[2])) / 2;
        dist = (float) Math.max(0.2, r / Math.tan(Math.toRadians(25)) * 1.05);
        zMin = (float) b[2]; zMax = (float) b[5];
        requestRender();
    }
    static double sq(double v) { return v * v; }
    /** Rozsah scény (živé body, vzorek) v souřadnicích scény. */
    public double[] sceneBounds() {
        double[] b = { 1e300, 1e300, 1e300, -1e300, -1e300, -1e300 }; double[] w = new double[3]; boolean any = false;
        synchronized (lock) {
            for (PointCloud pc : clouds) {
                int st = Math.max(1, pc.n / 20000);
                for (int i = 0; i < pc.n; i += st) { if (pc.del[i] != 0) continue; pc.world(i, sx, sy, sz, w); any = true; for (int k = 0; k < 3; k++) { b[k] = Math.min(b[k], w[k]); b[k + 3] = Math.max(b[k + 3], w[k]); } }
            }
        }
        return any ? b : null;
    }

    // ---------------------------------------------------------------- matice
    public float[] proj() {
        float[] p = new float[16]; float asp = (float) W / Math.max(1, H), nr = Math.max(0.005f, dist * 0.005f), fr = dist * 60 + 100;
        float t = nr * (float) Math.tan(Math.toRadians(25));
        Matrix.frustumM(p, 0, -t * asp, t * asp, -t, t, nr, fr);
        return p;
    }
    public float[] view() {
        float[] v = new float[16];
        double cy = Math.cos(Math.toRadians(yaw)), syw = Math.sin(Math.toRadians(yaw)), cp = Math.cos(Math.toRadians(pitch)), sp = Math.sin(Math.toRadians(pitch));
        float ex = (float) (tx - dist * cp * syw), ey = (float) (ty - dist * cp * cy), ez = (float) (tz + dist * sp);
        Matrix.setLookAtM(v, 0, ex, ey, ez, tx, ty, tz, 0, 0, 1);
        return v;
    }
    /** Projekce × pohled (scéna → ořezové souřadnice) pro laso. */
    public float[] viewProj() { float[] r = new float[16]; Matrix.multiplyMM(r, 0, proj(), 0, view(), 0); return r; }
    public int w() { return W; } public int h() { return H; }

    // ---------------------------------------------------------------- vykreslení
    static final String VS = "uniform mat4 uM; uniform float uS; attribute vec3 aP; attribute vec4 aC; varying vec4 vC;"
            + "void main(){ gl_Position = uM * vec4(aP,1.0); gl_PointSize = uS; vC = aC; }";
    static final String FS = "precision mediump float; varying vec4 vC; void main(){ gl_FragColor = vC; }";

    @Override public void onSurfaceCreated(GL10 g, EGLConfig cfg) {
        prog = link(VS, FS); aP = GLES20.glGetAttribLocation(prog, "aP"); aC = GLES20.glGetAttribLocation(prog, "aC");
        uM = GLES20.glGetUniformLocation(prog, "uM"); uS = GLES20.glGetUniformLocation(prog, "uS");
        synchronized (lock) { vbo = new int[0]; cnt = new int[0]; }
        markAll();
    }
    @Override public void onSurfaceChanged(GL10 g, int w, int h) { W = w; H = h; GLES20.glViewport(0, 0, w, h); }
    @Override public void onDrawFrame(GL10 g) {
        GLES20.glClearColor(0.06f, 0.08f, 0.10f, 1); GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        GLES20.glEnable(GLES20.GL_DEPTH_TEST);
        GLES20.glUseProgram(prog);
        float[] vp = viewProj();
        synchronized (lock) {
            int n = clouds.size();
            if (vbo.length != n) {
                if (vbo.length > 0) GLES20.glDeleteBuffers(vbo.length, vbo, 0);
                vbo = new int[n]; cnt = new int[n]; if (n > 0) GLES20.glGenBuffers(n, vbo, 0);
                dirty = new boolean[n]; for (int i = 0; i < n; i++) dirty[i] = true;
            }
            for (int i = 0; i < n; i++) if (dirty[i]) { upload(i); dirty[i] = false; }
            GLES20.glUniform1f(uS, pointSize);
            for (int i = 0; i < n; i++) {
                if (cnt[i] == 0) continue;
                float[] m = new float[16]; Matrix.multiplyMM(m, 0, vp, 0, clouds.get(i).modelMatrix(sx, sy, sz), 0);
                GLES20.glUniformMatrix4fv(uM, 1, false, m, 0);
                GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vbo[i]);
                GLES20.glEnableVertexAttribArray(aP); GLES20.glVertexAttribPointer(aP, 3, GLES20.GL_FLOAT, false, 16, 0);
                GLES20.glEnableVertexAttribArray(aC); GLES20.glVertexAttribPointer(aC, 4, GLES20.GL_UNSIGNED_BYTE, true, 16, 12);
                GLES20.glDrawArrays(GLES20.GL_POINTS, 0, cnt[i]);
            }
            GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0);
        }
    }
    /** Živé body mračna i do VBO (x,y,z float + RGBA bajty). */
    private void upload(int ci) {
        PointCloud pc = clouds.get(ci);
        int a = pc.alive(); cnt[ci] = a;
        if (a == 0) return;
        // rozsah výšky pro barvení (ve scéně)
        double[] w = new double[3]; float lo = Float.MAX_VALUE, hi = -Float.MAX_VALUE;
        if (colorMode == 1 || colorMode == 0 && pc.c == null || colorMode == 2 && pc.in == null) {
            float[] smp = new float[Math.min(a, 20000)]; int k = 0, st = Math.max(1, pc.n / smp.length);
            for (int i = 0; i < pc.n && k < smp.length; i += st) if (pc.del[i] == 0) { pc.world(i, sx, sy, sz, w); smp[k++] = (float) w[2]; }
            java.util.Arrays.sort(smp, 0, k); if (k > 0) { lo = smp[(int) (k * 0.01)]; hi = smp[Math.min(k - 1, (int) (k * 0.99))]; }
            if (hi <= lo) hi = lo + 1;
        }
        int chunk = 262144; ByteBuffer bb = ByteBuffer.allocateDirect(Math.min(a, chunk) * 16).order(ByteOrder.nativeOrder());
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vbo[ci]);
        GLES20.glBufferData(GLES20.GL_ARRAY_BUFFER, a * 16, null, GLES20.GL_STATIC_DRAW);
        int tint = PAL[ci % PAL.length]; boolean dim = highlightActive && clouds.size() > 1 && ci != active;
        int put = 0, off = 0;
        for (int i = 0; i < pc.n; i++) {
            if (pc.del[i] != 0) continue;
            bb.putFloat(pc.p[3 * i]).putFloat(pc.p[3 * i + 1]).putFloat(pc.p[3 * i + 2]);
            int c;
            if (colorMode == 3) c = blend(tint, pc.c != null ? pc.c[i] : 0xFFB0B0B0, 0.55f);
            else if (colorMode == 2 && pc.in != null) { int v = (int) (Math.pow(Math.max(0, Math.min(1, pc.in[i])), 0.6) * 255); c = 0xFF000000 | v << 16 | v << 8 | v; }
            else if (colorMode == 0 && pc.c != null) c = pc.c[i];
            else { float z = pc.p[3 * i + 2] + (float) (pc.oz + pc.tz - sz); c = ramp((z - lo) / (hi - lo)); }
            if (dim) c = blend(c, 0xFF303840, 0.6f);
            bb.put((byte) (c >> 16)).put((byte) (c >> 8)).put((byte) c).put((byte) 255);
            if (++put == chunk) { bb.flip(); GLES20.glBufferSubData(GLES20.GL_ARRAY_BUFFER, off * 16, put * 16, bb); off += put; put = 0; bb.clear(); }
        }
        if (put > 0) { bb.flip(); GLES20.glBufferSubData(GLES20.GL_ARRAY_BUFFER, off * 16, put * 16, bb); }
    }
    static int blend(int a, int b, float t) {
        int r = (int) (((a >> 16) & 255) * t + ((b >> 16) & 255) * (1 - t)), g = (int) (((a >> 8) & 255) * t + ((b >> 8) & 255) * (1 - t)), bl = (int) ((a & 255) * t + (b & 255) * (1 - t));
        return 0xFF000000 | r << 16 | g << 8 | bl;
    }
    /** Výšková stupnice modrá → azurová → zelená → žlutá → červená. */
    public static int ramp(float t) {
        t = Math.max(0, Math.min(1, t)); float r, g, b;
        if (t < 0.25f) { r = 0; g = t * 4; b = 1; } else if (t < 0.5f) { r = 0; g = 1; b = 1 - (t - 0.25f) * 4; }
        else if (t < 0.75f) { r = (t - 0.5f) * 4; g = 1; b = 0; } else { r = 1; g = 1 - (t - 0.75f) * 4; b = 0; }
        return 0xFF000000 | (int) (r * 255) << 16 | (int) (g * 255) << 8 | (int) (b * 255);
    }
    static int link(String vs, String fs) {
        int v = sh(GLES20.GL_VERTEX_SHADER, vs), f = sh(GLES20.GL_FRAGMENT_SHADER, fs), p = GLES20.glCreateProgram();
        GLES20.glAttachShader(p, v); GLES20.glAttachShader(p, f); GLES20.glLinkProgram(p); return p;
    }
    static int sh(int t, String s) { int h = GLES20.glCreateShader(t); GLES20.glShaderSource(h, s); GLES20.glCompileShader(h); return h; }

    // ---------------------------------------------------------------- dotyk
    private float lx, ly, ld = -1, lmx, lmy; private long lastTap; private boolean moved;
    @Override public boolean onTouchEvent(MotionEvent e) {
        int a = e.getAction() & MotionEvent.ACTION_MASK;
        if (e.getPointerCount() >= 2) {
            float x0 = e.getX(0), y0 = e.getY(0), x1 = e.getX(1), y1 = e.getY(1);
            float dd = (float) Math.hypot(x1 - x0, y1 - y0), mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
            if (ld > 0 && a == MotionEvent.ACTION_MOVE) {
                dist = Math.max(0.05f, dist * ld / Math.max(1, dd));
                float k = dist * 0.93f / Math.max(1, H);                          // posun v rovině obrazovky (prsty táhnou scénu)
                double cy = Math.cos(Math.toRadians(yaw)), syw = Math.sin(Math.toRadians(yaw)), sp = Math.sin(Math.toRadians(pitch)), cp = Math.cos(Math.toRadians(pitch));
                float dx = mx - lmx, dy = my - lmy;
                tx += (float) (-cy * dx * k + sp * syw * dy * k);
                ty += (float) (syw * dx * k + sp * cy * dy * k);
                tz += (float) (cp * dy * k);
            }
            ld = dd; lmx = mx; lmy = my; moved = true;
            if (a == MotionEvent.ACTION_POINTER_UP) ld = -1;
            requestRender(); if (onChange != null) onChange.run();
            return true;
        }
        if (a == MotionEvent.ACTION_DOWN) { lx = e.getX(); ly = e.getY(); ld = -1; moved = false; }
        else if (a == MotionEvent.ACTION_MOVE && ld < 0) {
            float dx = e.getX() - lx, dy = e.getY() - ly;
            if (Math.abs(dx) + Math.abs(dy) > 3) moved = true;
            yaw = (yaw + dx * 0.3f) % 360; pitch = Math.max(-89, Math.min(89, pitch + dy * 0.25f));
            lx = e.getX(); ly = e.getY(); requestRender(); if (onChange != null) onChange.run();
        } else if (a == MotionEvent.ACTION_UP) {
            ld = -1;
            if (!moved) { long t = System.currentTimeMillis(); if (t - lastTap < 320) { fit(); lastTap = 0; } else lastTap = t; }
        }
        return true;
    }
    /** Jednotkové vektory obrazovky ve vodorovné rovině (pro posun aktivního mračna): {vpravo x,y, dopředu x,y}. */
    public double[] screenAxes() {
        double cy = Math.cos(Math.toRadians(yaw)), syw = Math.sin(Math.toRadians(yaw));
        return new double[] { cy, -syw, syw, cy };
    }
}
