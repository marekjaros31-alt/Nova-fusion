package cz.maros.phonemodule.operator;

import android.content.Context;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.DashPathEffect;
import android.graphics.LinearGradient;
import android.graphics.Matrix;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Shader;
import android.graphics.Typeface;
import android.location.Location;
import android.os.SystemClock;
import android.view.MotionEvent;
import android.view.View;

import cz.maros.phonemodule.RouteFollower;
import cz.maros.phonemodule.RoutePlan;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Mapa v rezimu Operator - nezavisla na mape ve webovem GUI modulu.
 * Vlastni data operatora: GPS a IMU telefonu (kurz, naklon, klopeni). Z modulu (udalosti /api/events): poloha a kurz robota (GPS + IMU modulu),
 * stopa, sken LiDARu, ToF podvozku, smer a ToF Pan-Tilt hlavy, cile radaru.
 * Podklad: OSM nebo letecka mapa (ortofoto CUZK, mimo Cesko Esri) z TileCache.
 * 2D i 3D kresli stejna perspektivni projekce: 2D = pohled kolmo shora (sever nahoru), 3D = skloneny pohled natoceny podle kurzu.
 */
public class OperatorMapView extends View implements TileCache.Listener {

    private static final double D2R = Math.PI / 180, R2D = 180 / Math.PI;
    private static final int FOLLOW_ROBOT = 0, FOLLOW_OPERATOR = 1, FREE = 2, FOLLOW_ALL = 3, FOLLOW_PLANE = 4;
    private static final String[] FOLLOW_NAME = { "sleduje robota", "sleduje operátora", "volně (posunuto)", "vše: robot, operátor a trasy", "sleduje letadlo" };
    private static final float TILT_3D = 55, TILT_MAX = 100, TILT_ORBIT = 78;   // nad TILT_ORBIT se kamera uz jen diva nahoru
    /** Nejvetsi priblizeni: z25 = 64x zvetsena dlazdice z19 (~3 mm na pixel); bez GPS 3000 px/m. */
    private static final double MAX_ZOOM = 25;
    private static final float MAX_SCALE = 3000;

    private final float d;
    private final TileCache tiles;
    private final OperatorSensors imuOp;
    private final SharedPreferences prefs;
    private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), txt = new Paint(Paint.ANTI_ALIAS_FLAG), bg = new Paint();
    private final Paint tilePaint = new Paint(Paint.FILTER_BITMAP_FLAG);   // bez vyhlazeni okraju (delalo spary mezi dlazdicemi)
    private final Matrix mx = new Matrix();

    // pohled
    private double z = 20;                          // zoom (desetinny)
    private double cLat = Double.NaN, cLon;         // stred pohledu (s GPS)
    private double offE, offN;                      // stred pohledu vuci robotu (bez GPS), m
    private float localScale = 40;                  // px/m bez GPS
    private int follow = FOLLOW_ROBOT;
    private boolean aerial, yawManual;
    private float yaw, tilt;                        // smer pohledu (azimut) a sklon (0 = shora)
    private float tiltTarget;

    // gesta
    private float lastX, lastY;
    private boolean dragging, twoFinger, rotLatched, panLatched;
    private float lastMx, lastMy;
    private double lastDist, lastAng, rotAcc, panAcc;

    // data
    private Location op;
    private JSONObject gps, imu, chassis, head, lidar;
    private long lidarAt;
    private final List<double[]> track = new ArrayList<double[]>();     // trasa robota (GPS modulu)
    private final List<double[]> opTrack = new ArrayList<double[]>();   // trasa operatora (GPS tohoto telefonu)
    private long trackMovedAt;

    /** Rozlozeni nad mapou: sloupec tlacitek vlevo, nahled videa vpravo nahore (tlacitka mapy pod nim). */
    public float leftInset, btnTop = -1, btnRight;
    /** Nahled na hlavni obrazovce: jen mapa (bez tlacitek a textu), klepnuti = onMiniTap. */
    public boolean mini;
    public Runnable onMiniTap;
    private float tapX, tapY;
    private final RectF bPlus = new RectF(), bMinus = new RectF(), bFollow = new RectF(), b3d = new RectF(), bLayer = new RectF(), bNorth = new RectF(), bInfo = new RectF();
    private boolean infoOn = true;
    private float downX, downY;
    private boolean moved;
    // ovladani 3D (druha rada, jen ve 3D)
    private final RectF bRotL = new RectF(), bRotR = new RectF(), bTiltUp = new RectF(), bTiltDn = new RectF(), bTerr = new RectF(), bHome = new RectF();
    private boolean terrainEnabled = true;

    public OperatorMapView(Context c, OperatorSensors imuOp) {
        super(c);
        d = c.getResources().getDisplayMetrics().density;
        btnRight = 8 * d;
        this.imuOp = imuOp;
        prefs = c.getSharedPreferences("operator_map", Context.MODE_PRIVATE);
        aerial = prefs.getBoolean("aerial", false);
        terrainEnabled = prefs.getBoolean("terrain", true);
        tilt = tiltTarget = prefs.getBoolean("3d", false) ? TILT_3D : 0;
        SharedMaps.acquire(c, this);
        tiles = SharedMaps.tiles();
        dem = SharedMaps.dem();
        osm = SharedMaps.osm();
        air = SharedMaps.air();
        transit = SharedMaps.transit();
        DataActivity.applyPins(prefs, tiles);
        roadsOn = prefs.getBoolean("roads", false);
        bldOn = prefs.getBoolean("bld", true);
        bld3dOnly = prefs.getBoolean("bld3dOnly", true);
        airOn = prefs.getBoolean("air", true);
        skyOn = prefs.getBoolean("sky", true);
        air.setEnabled(airOn);
        placesOn = prefs.getBoolean("places", true);
        reloadTransit();
        places = new Places(c.getFilesDir(), this);
        loadRoute();
        // posledni zobrazene misto: mapa se ukaze hned, jeste nez prijde GPS
        if (prefs.contains("lat")) {
            cLat = prefs.getFloat("lat", 0); cLon = prefs.getFloat("lon", 0);
            z = prefs.getFloat("z", 20); follow = prefs.getInt("follow", FOLLOW_ROBOT);
            if (follow == FOLLOW_PLANE) follow = FOLLOW_ROBOT;
        }
        infoOn = prefs.getBoolean("info", true);
        txt.setColor(Color.WHITE);
        txt.setTextSize(12 * d);
        txt.setTypeface(cz.maros.phonemodule.compat.Look.medium());
        txt.setShadowLayer(2 * d, 0, 0, Color.BLACK);
        bg.setColor(0xAA000000);
        halo.setStyle(Paint.Style.STROKE); halo.setStrokeJoin(Paint.Join.ROUND); halo.setColor(0xD0000000);
    }

    // ---- 3D na grafickém čipu: plocha GL leží těsně pod touto mapou, na plátno jde jen ovládání a texty panelu
    private GlTerrain gl;
    private GlCanvas gcv;
    private GlTerrain.Frame gf;                      // právě skládaný snímek (null = kreslí se na plátno)
    private final GlTerrain.Frame hf = new GlTerrain.Frame();   // při kreslení na plátno jen výšky viditelné sítě
    private GlTerrain.Frame mf;                      // snímek, ze kterého se berou výšky sítě (null = dlaždice ještě nejsou)
    private boolean glVis;
    private double reach;                            // dosah terenu od stredu pohledu [m]; dal se silnice, mrizka ani domy nekresli
    private static final float[] SKY_TOP = { 0x0B / 255f, 0x1A / 255f, 0x2C / 255f }, SKY_HOR = { 0x35 / 255f, 0x50 / 255f, 0x6B / 255f }, SKY_GND = { 0x10 / 255f, 0x14 / 255f, 0x18 / 255f };

    /** Plocha pro 3D; null = kreslit procesorem (starý telefon, vypnuto v nastavení simulace). */
    public void setGl(GlTerrain g) { gl = g; if (g != null) g.setVisibility(GONE); invalidate(); }
    public void onResume() { if (gl != null) gl.onResume(); invalidate(); }
    public void onPause() { if (gl != null) gl.onPause(); }
    /** Plocha GL musí být hned pod mapou. */
    public void front() { if (gl != null) gl.bringToFront(); bringToFront(); }

    private boolean glOn() {
        if (gl == null) return false;
        final GlTerrain g = gl;
        if (g.error != null) { android.util.Log.w("MAROS", "mapa 3D bez GL: " + g.error); gl = null; ui.post(new Runnable() { public void run() { g.setVisibility(GONE); } }); return false; }
        final boolean want = !mini && geo && tilt > 1;
        if (want != glVis) { glVis = want; if (want) g.shown = 0; ui.post(new Runnable() { public void run() { g.setVisibility(glVis ? VISIBLE : GONE); invalidate(); } }); }
        return want;
    }

    /** Výška viditelné sítě terénu nad referencí; mimo nakreslené dlaždice def. */
    private double meshU(double e, double n, double def) { double m = mf == null ? Double.NaN : mf.meshH(e, n); return Double.isNaN(m) ? def : m; }

    private double[] le = new double[256], ln = new double[256], lu = new double[256];
    private int lk;
    private void lnAdd(double e, double n, double u) {
        if (le.length <= lk) { le = java.util.Arrays.copyOf(le, lk * 2); ln = java.util.Arrays.copyOf(ln, lk * 2); lu = java.util.Arrays.copyOf(lu, lk * 2); }
        le[lk] = e; ln[lk] = n; lu[lk++] = u;
    }

    // ---- budovy a domy ve grafické paměti
    private static final class BldMesh { GlTerrain.Static st; double x0, y0; int nb, propVer, nan, tries; boolean ter; long at; }
    private final java.util.HashMap<OsmLayer.Tile, BldMesh> bldMeshes = new java.util.HashMap<OsmLayer.Tile, BldMesh>();
    private static final class PropMesh { GlTerrain.Static st; double yaw; boolean raw; }
    private final java.util.HashMap<PropModel, PropMesh> propMeshes = new java.util.HashMap<PropModel, PropMesh>();
    private float[] sxyz = new float[3 * 4096], suv = new float[2 * 4096]; private int[] scol = new int[4096]; private int sn;
    private void sv(double x, double y, double h, int c, double a, double b) {
        if (sn == scol.length) { sxyz = java.util.Arrays.copyOf(sxyz, sn * 6); suv = java.util.Arrays.copyOf(suv, sn * 4); scol = java.util.Arrays.copyOf(scol, sn * 2); }
        sxyz[sn * 3] = (float) x; sxyz[sn * 3 + 1] = (float) y; sxyz[sn * 3 + 2] = (float) h; suv[sn * 2] = (float) a; suv[sn * 2 + 1] = (float) b; scol[sn++] = c;
    }

    /** Budovy viditelných dlaždic: síť se postaví jen při změně (nejvýš jedna za snímek), jinak se jen posune. */
    private void glBuildings() {
        long now = SystemClock.uptimeMillis(); boolean built = false; int pv = (props == null ? 0 : props.version) * 64 + propVis.size();
        for (OsmLayer.Tile t : osmTiles) {
            if (t.b.isEmpty()) continue;
            BldMesh m = bldMeshes.get(t);
            boolean stale = m == null || m.nb != t.b.size() || m.propVer != pv || m.ter != terrOn || m.nan > 0 && now - m.at > (m.tries < 12 ? 3000 : 15000);
            if (stale && !built) {
                BldMesh q = buildBld(t, pv, now); q.tries = m != null && m.nb == q.nb ? m.tries + 1 : 0;
                if (m != null && m.st != null) m.st.release();
                bldMeshes.put(t, q); m = q; built = true;
            } else if (stale) postInvalidate();
            if (m != null && m.st != null) gf.addStatic(m.st, oe(m.x0), on(m.y0), terrOn && !Double.isNaN(href) ? -href : 0);
        }
        java.util.HashSet<OsmLayer.Tile> live = new java.util.HashSet<OsmLayer.Tile>(osmTiles);
        java.util.Iterator<java.util.Map.Entry<OsmLayer.Tile, BldMesh>> it = bldMeshes.entrySet().iterator();
        while (it.hasNext()) { java.util.Map.Entry<OsmLayer.Tile, BldMesh> q = it.next(); if (!live.contains(q.getKey())) { if (q.getValue().st != null) q.getValue().st.release(); it.remove(); } }
    }

    private BldMesh buildBld(OsmLayer.Tile t, int pv, long now) {
        BldMesh m = new BldMesh(); m.nb = t.b.size(); m.propVer = pv; m.ter = terrOn; m.at = now;
        m.x0 = t.b.get(0).cx; m.y0 = t.b.get(0).cy; sn = 0;
        double mp = f20 / k, lx = -0.55, ly = 0.83; double[] e = new double[16], n = new double[16];
        for (OsmLayer.Bld b : t.b) {
            if (underProp(b)) continue;
            int c = b.x.length; if (e.length < c) { e = new double[c]; n = new double[c]; }
            double base = terrOn ? OsmLayer.base(b, dem) : 0, lo;
            if (Double.isNaN(base)) { m.nan++; continue; }                      // výška zatím není: dům až s ní (jinak by visel ve vzduchu)
            lo = base; double area = 0;
            for (int i = 0; i < c; i++) {
                e[i] = (b.x[i] - m.x0) * mp; n[i] = -(b.y[i] - m.y0) * mp;
                if (terrOn) { double g = dem.heightWorld(b.x[i] / 32, b.y[i] / 32); if (Double.isNaN(g)) m.nan++; else lo = Math.min(lo, g); }
            }
            for (int i = 0; i < c; i++) { int j = (i + 1) % c; area += e[i] * n[j] - e[j] * n[i]; }
            area = Math.abs(area) / 2; lo = Math.max(lo, base - 12);
            double top = base + b.h, bot = b.minH > 0.5 ? base + b.minH : lo - 2;   // spodek pod terén (hrubší síť v dálce může být níž)
            // obdélníkové domky: sedlová nebo valbová střecha
            double rh = 0; int r0 = 0;
            if (c == 4 && b.minH < 0.5 && b.h >= 4 && b.h <= 16 && area < 350 && b.ridge != 3) {
                boolean rect = true; double[] el = new double[4];
                for (int i = 0; i < 4; i++) {
                    int j = (i + 1) % 4, q = (i + 2) % 4; double ax = e[j] - e[i], ay = n[j] - n[i], bx2 = e[q] - e[j], by2 = n[q] - n[j]; el[i] = Math.hypot(ax, ay);
                    if (Math.abs(ax * bx2 + ay * by2) > 0.2 * el[i] * Math.hypot(bx2, by2) || el[i] < 1) rect = false;
                }
                if (rect) { r0 = b.ridge == 1 ? 0 : b.ridge == 2 ? 1 : el[0] >= el[1] ? 0 : 1; rh = Math.min(b.h * 0.45, Math.max(1.5, Math.min(5, (r0 == 0 ? el[1] : el[0]) * 0.42))); }
            }
            double wt = top - rh, fh = (wt - base) / Math.max(1, Math.round((wt - base) / 3)); boolean fac = b.h >= 4;
            for (int i = 0; i < c; i++) {
                int j = (i + 1) % c; double de = e[j] - e[i], dn = n[j] - n[i], len = Math.hypot(de, dn); if (len < 1e-6) continue;
                double ne = b.ccw ? dn / len : -dn / len, nn = b.ccw ? -de / len : de / len;
                int cc = shade(b.color, 0.6 + 0.5 * Math.max(-0.25, ne * lx + nn * ly)) & 0x00FFFFFF | (fac ? 0xFE000000 : 0xFF000000);   // alfa 254 = okna po patrech
                int nw = (int) (len / 2.7); double u0 = fac && nw > 0 ? 0 : -1, u1 = fac && nw > 0 ? nw : -1, v0 = fac ? (bot - base) / fh : -1, v1 = fac ? (wt - base) / fh : -1;
                sv(e[i], n[i], bot, cc, u0, v0); sv(e[j], n[j], bot, cc, u1, v0); sv(e[j], n[j], wt, cc, u1, v1);
                sv(e[i], n[i], bot, cc, u0, v0); sv(e[j], n[j], wt, cc, u1, v1); sv(e[i], n[i], wt, cc, u0, v1);
            }
            int rc = b.roofCol != 0 ? b.roofCol | 0xFF000000 : rh > 0 || b.h < 10 ? 0xFFA9746A : 0xFFA8ADB3;
            if (rh > 0) {
                int a0 = r0, a1 = (r0 + 1) % 4, a2 = (r0 + 2) % 4, a3 = (r0 + 3) % 4;
                double cx = (e[0] + e[1] + e[2] + e[3]) / 4, cy = (n[0] + n[1] + n[2] + n[3]) / 4, ux = e[a1] - e[a0], uy = n[a1] - n[a0], L = Math.hypot(ux, uy), Wd = Math.hypot(e[a2] - e[a1], n[a2] - n[a1]);
                double hl = b.ridge == 1 || b.ridge == 2 ? L / 2 : Math.max(0, (L - Wd) / 2); ux *= hl / L; uy *= hl / L;
                roof(e, n, a0, a1, wt, cx + ux, cy + uy, cx - ux, cy - uy, top, cx, cy, rc, lx, ly); roof(e, n, a2, a3, wt, cx - ux, cy - uy, cx + ux, cy + uy, top, cx, cy, rc, lx, ly);
                roof(e, n, a1, a2, wt, cx + ux, cy + uy, cx + ux, cy + uy, top, cx, cy, rc, lx, ly); roof(e, n, a3, a0, wt, cx - ux, cy - uy, cx - ux, cy - uy, top, cx, cy, rc, lx, ly);
            } else {
                if (b.roof == null) b.roof = GlTerrain.Frame.triangulate(e, n, c);
                for (int i : b.roof) sv(e[i], n[i], top, rc, -1, -1);
            }
        }
        if (sn > 0) m.st = new GlTerrain.Static(sxyz, scol, suv, sn);
        return m;
    }

    private void roof(double[] e, double[] n, int a, int b, double wt, double x2, double y2, double x3, double y3, double top, double cx, double cy, int col, double lx, double ly) {
        double mx = (e[a] + e[b]) / 2 - cx, my = (n[a] + n[b]) / 2 - cy, l = Math.max(1e-6, Math.hypot(mx, my)); int c = shade(col, 0.85 + 0.3 * (mx * lx + my * ly) / l);
        sv(e[a], n[a], wt, c, -1, -1); sv(e[b], n[b], wt, c, -1, -1); sv(x2, y2, top, c, -1, -1);
        if (x2 != x3 || y2 != y3) { sv(e[a], n[a], wt, c, -1, -1); sv(x2, y2, top, c, -1, -1); sv(x3, y3, top, c, -1, -1); }
    }

    /** Model nemovitosti: jednou do grafické paměti, světlo počítá čip (starší grafika dostane barvy už se stínem). */
    private void glProp(Props.Prop q, double e, double n, double base, double ca, double sa) {
        PropModel pm = q.lod; PropMesh m = propMeshes.get(pm); boolean raw = GlTerrain.deriv;
        if (m == null || m.yaw != q.yaw || m.raw != raw) {
            if (m != null) m.st.release();
            sn = 0; int nt = pm.tris();
            for (int t = 0; t < nt; t++) {
                int o = t * 9; double[] v = new double[9];
                for (int i = 0; i < 9; i++) v[i] = pm.v[o + i];
                double ax = v[3] - v[0], ay = v[4] - v[1], az = v[5] - v[2], bx2 = v[6] - v[0], by2 = v[7] - v[1], bz = v[8] - v[2], nx = ay * bz - az * by2, ny = az * bx2 - ax * bz, nz = ax * by2 - ay * bx2, l = Math.sqrt(nx * nx + ny * ny + nz * nz);
                double s = l < 1e-12 ? 0.8 : 0.62 + 0.38 * Math.abs(((nx * ca + ny * sa) * -0.45 + (ny * ca - nx * sa) * 0.55 + nz * 0.7) / l);
                int c = (raw ? pm.col[t] : shade(pm.col[t], s)) | 0xFF000000;
                for (int i = 0; i < 9; i += 3) sv(v[i] * ca + v[i + 1] * sa, -v[i] * sa + v[i + 1] * ca, v[i + 2], c, -1, -1);
            }
            m = new PropMesh(); m.yaw = q.yaw; m.raw = raw; m.st = new GlTerrain.Static(sxyz, scol, sn); m.st.raw = raw; propMeshes.put(pm, m);
        }
        gf.addStatic(m.st, e, n, base);
    }

    public void onTile() { postInvalidate(); }

    public void shutdown() {
        SharedMaps.release(this);
        if (places != null) places.shutdown();
        if (tts != null) { try { tts.shutdown(); } catch (Throwable ignored) { } tts = null; }
        ui.removeCallbacks(longPress);
    }

    /** Stred pohledu (pro simulaci): {lat, lon} nebo null. */
    public double[] center() { return Double.isNaN(cLat) ? null : new double[] { cLat, cLon }; }

    // ---- vrstvy: silnice a 3D budovy (OSM), letecky provoz (ADS-B), Slunce a Mesic
    private final OsmLayer osm;
    private final AirTraffic air;
    private boolean roadsOn, bldOn, bld3dOnly, airOn, skyOn;

    // ---- nemovitosti uzivatele (3D modely; budova z OSM pod modelem se nekresli)
    private Props props;
    private final List<Props.Prop> propVis = new ArrayList<Props.Prop>();
    private final PropRender propRend = new PropRender();
    private final List<Object[]> propHit = new ArrayList<Object[]>();      // {Prop, float[] obrys na obrazovce}

    private boolean underProp(OsmLayer.Bld b) {
        for (Props.Prop q : propVis) {
            double[] m = q.fromLL(wLat(b.cy), wLon(b.cx));
            if (q.inside(m[0], m[1])) return true;
        }
        return false;
    }

    private void drawProps(Canvas c, int W, int H) {
        propHit.clear();
        props = PropertyActivity.store(getContext());                        // po smazani v panelu Data je novy
        propVis.clear();
        for (Props.Prop q : props.all()) if (q.placed() && q.lod != null && RoutePlan.distM(cLat, cLon, q.lat, q.lon) < 3000) propVis.add(q);
        double[] en = new double[2];
        final double[] lv = { -0.45, 0.55, 0.7 };
        for (final Props.Prop q : propVis) {
            ll2en(q.lat, q.lon, en);
            final double oe0 = en[0], on0 = en[1];
            final double base = demBase(oe0, on0) + q.alt - q.zGround();
            final double a = Math.toRadians(q.yaw), ca = Math.cos(a), sa = Math.sin(a);
            PropRender.ModelProj mp = new PropRender.ModelProj() {
                public boolean proj(double x, double y, double z, float[] o) { return OperatorMapView.this.proj(oe0 + x * ca + y * sa, on0 - x * sa + y * ca, base + z, o); }
            };
            double ly = lv[1] * ca + lv[0] * sa, lx = lv[0] * ca - lv[1] * sa;               // svetlo do souradnic modelu
            if (gf != null) glProp(q, oe0, on0, base, ca, sa); else propRend.draw(c, p, pth, q.lod, mp, lx, ly, lv[2], Double.NaN, 1f, false);
            // obrys pro klepnuti a popisek
            float[] fs = new float[q.foot.length];
            boolean okf = true;
            for (int i = 0; i < q.foot.length; i += 2) { if (!mp.proj(q.foot[i], q.foot[i + 1], q.zGround(), pt)) { okf = false; break; } fs[i] = pt[0]; fs[i + 1] = pt[1]; }
            if (okf) propHit.add(new Object[] { q, fs });
            if (mp.proj(0, 0, q.lod.maxZ + 1, pt) && !mini) {                       // stitek je take vstup
                float tw = txt.measureText(q.name + "  ▸ dovnitř") / 2 + 8 * d;
                propHit.add(new Object[] { q, new float[] { pt[0] - tw, pt[1] - 18 * d, pt[0] + tw, pt[1] - 18 * d, pt[0] + tw, pt[1] + 8 * d, pt[0] - tw, pt[1] + 8 * d } });
            }
            if (mp.proj(0, 0, q.lod.maxZ + 1, pt) && !mini) {
                txt.setTextSize(11 * d);
                String lab = q.name + "  ▸ dovnitř";
                c.drawRect(pt[0] - txt.measureText(lab) / 2 - 4 * d, pt[1] - 13 * d, pt[0] + txt.measureText(lab) / 2 + 4 * d, pt[1] + 4 * d, bg);
                c.drawText(lab, pt[0] - txt.measureText(lab) / 2, pt[1], txt);
                txt.setTextSize(12 * d);
            }
        }
    }

    /** Klepnuti na nemovitost: interier. */
    private boolean tapProp(float x, float y) {
        for (Object[] o : propHit) {
            float[] f = (float[]) o[1];
            boolean in = false;
            for (int i = 0, n = f.length / 2, j = n - 1; i < n; j = i++)
                if ((f[i * 2 + 1] > y) != (f[j * 2 + 1] > y) && x < (f[j * 2] - f[i * 2]) * (y - f[i * 2 + 1]) / (f[j * 2 + 1] - f[i * 2 + 1]) + f[i * 2]) in = !in;
            if (in) {
                Props.Prop q = (Props.Prop) o[0];
                android.content.Intent i = new android.content.Intent(getContext(), PropertyActivity.class);
                i.putExtra("open", q.id);
                if (propUrls != null) { i.putExtra("urls", propUrls); i.putExtra("names", propNames); }
                getContext().startActivity(i);
                return true;
            }
        }
        return false;
    }

    private String[] propUrls, propNames;

    /** Moduly a drony pro polohu v interieru. */
    public void setDevices(String[] urls, String[] names) { propUrls = urls; propNames = names; }

    // ---- verejna doprava IDS JMK (zive polohy + simulovane vozy), koleje z OSM
    private final Transit transit;
    private boolean transitOn, transitWarn, transitSynth, railsOn;
    private int synthN;
    private double synthLat = Double.NaN, synthLon;
    private int synthRouteVer = -1;
    private long transitTick;
    private Transit.Veh crossVeh, selVeh;
    private String crossSaid = "";
    private final List<float[]> vehHits = new ArrayList<float[]>();
    private final List<Transit.Veh> vehHit = new ArrayList<Transit.Veh>();

    /** Nastaveni dopravy z predvoleb (panel Nastaveni / vrstvy). */
    /** Vrstvy a doprava z predvoleb (po navratu z Nastaveni). */
    public void reloadPrefs() {
        aerial = prefs.getBoolean("aerial", false); roadsOn = prefs.getBoolean("roads", false); bldOn = prefs.getBoolean("bld", true);
        bld3dOnly = prefs.getBoolean("bld3dOnly", true); airOn = prefs.getBoolean("air", true); skyOn = prefs.getBoolean("sky", true);
        placesOn = prefs.getBoolean("places", true); terrainEnabled = prefs.getBoolean("terrain", true);
        air.setEnabled(airOn);
        reloadTransit();
    }

    public void reloadTransit() {
        transitOn = prefs.getBoolean("transit", true);
        transitWarn = prefs.getBoolean("transit.warn", true);
        transitSynth = prefs.getBoolean("transit.synth", false);
        railsOn = prefs.getBoolean("rails", true);
        synthN = prefs.getInt("transit.synthN", 8);
        for (int i = 0; i < transit.show.length; i++) transit.show[i] = prefs.getBoolean("transit.t" + i, i != 3);
        transit.radiusM = prefs.getInt("transit.radius", 8) * 1000;
        transit.url = prefs.getString("transit.url", Transit.STREAMS[0]);
        transit.setEnabled(transitOn);
        if (!transitSynth) { transit.clearSynth(); synthLat = Double.NaN; }
        invalidate();
    }

    private static double wLon(double wx) { return wx / (256.0 * (1 << OsmLayer.ZW)) * 360 - 180; }
    private static double wLat(double wy) { double n = Math.PI - 2 * Math.PI * wy / (256.0 * (1 << OsmLayer.ZW)); return Math.toDegrees(Math.atan(Math.sinh(n))); }

    /** Simulovane vozy po kolejich a silnicich v okoli (znovu pri posunu o 1,5 km nebo zmene trasy). */
    private void synthUpdate(double la, double lo) {
        if (!transitSynth) return;
        boolean moved = Double.isNaN(synthLat) || RoutePlan.distM(synthLat, synthLon, la, lo) > 1500;
        if (!moved && synthRouteVer == route.version && transit.synthCount() > 0) return;
        double[] w = world(la, lo, OsmLayer.ZW);
        double rad = 2000 / (156543.03392 * Math.cos(la * D2R) / Math.pow(2, OsmLayer.ZW));
        List<OsmLayer.Tile> ts = osm.around(w[0], w[1], rad);
        if (ts.isEmpty()) return;
        double cos = Math.cos(la * D2R);
        List<Object[]> ways = new ArrayList<Object[]>();
        for (OsmLayer.Tile t : ts) {
            for (OsmLayer.Road r : t.rail) ways.add(way(r, r.kind == OsmLayer.TRAM ? Transit.TRAM : Transit.TRAIN, la, lo, cos));
            for (OsmLayer.Road r : t.r) if (r.kind >= 1 && r.kind <= 3) ways.add(way(r, r.kind == 1 ? Transit.REGBUS : r.kind == 2 ? Transit.TROLLEY : Transit.BUS, la, lo, cos));
        }
        double[] re = null, rn = null;
        if (route.ready()) {
            re = new double[route.gLat.length]; rn = new double[re.length];
            for (int i = 0; i < re.length; i++) { re[i] = (route.gLon[i] - lo) * 111320 * cos; rn[i] = (route.gLat[i] - la) * 111320; }
        }
        transit.synth(Transit.chain(ways, 4, 4000), la, lo, re, rn, synthN, 7);
        synthLat = la; synthLon = lo; synthRouteVer = route.version;
    }

    private static Object[] way(OsmLayer.Road r, int type, double la, double lo, double cos) {
        double[] e = new double[r.x.length], n = new double[r.x.length];
        for (int i = 0; i < e.length; i++) { e[i] = (wLon(r.x[i]) - lo) * 111320 * cos; n[i] = (wLat(r.y[i]) - la) * 111320; }
        return new Object[] { type, e, n };
    }

    /** Koleje (OSM railway): zeleznice sedive s prazci, tramvajove tenci. */
    private void drawRails(Canvas c) {
        if (!railsOn || osmTiles.isEmpty()) return;
        p.setStyle(Paint.Style.STROKE); p.setStrokeCap(Paint.Cap.BUTT);
        boolean t3 = tilt > 1;
        if (gf != null) {
            for (int kind = OsmLayer.RAIL; kind <= OsmLayer.TRAM; kind++) for (OsmLayer.Tile t : osmTiles) for (OsmLayer.Road r : t.rail) {
                if (r.kind != kind || !osmNear(r.x0, r.y0, r.x1, r.y1) || !roadPts(r, 0.25)) continue;
                boolean rail = kind == OsmLayer.RAIL;
                gf.line(le, ln, lu, lk, (rail ? 3.2f : 2.2f) * d, rail ? 0xFF5D6670 : 0xFF8D6E63, 0.982);
                gf.line(le, ln, lu, lk, (rail ? 1.2f : 0.8f) * d, rail ? 0xFFE0E0E0 : 0xFFD7CCC8, 0.980);
            }
            return;
        }
        for (int pass = 0; pass < 2; pass++) for (int kind = OsmLayer.RAIL; kind <= OsmLayer.TRAM; kind++) {
            pth.reset();
            for (OsmLayer.Tile t : osmTiles) for (OsmLayer.Road r : t.rail) {
                if (r.kind != kind || !osmNear(r.x0, r.y0, r.x1, r.y1)) continue;
                double[] xs = r.x, ys = r.y; float[] hs = null;
                if (t3 && terrOn) { OsmLayer.prep(r, dem); xs = r.sx; ys = r.sy; hs = r.sh; }
                boolean pen = false;
                for (int i = 0; i < xs.length; i++) {
                    double u = 0.25;
                    if (hs != null && !Float.isNaN(hs[i]) && !Double.isNaN(href)) u = hs[i] - href + 0.25;
                    if (!proj(oe(xs[i]), on(ys[i]), u, pt) || hidden(pt[0], pt[1], pt[2])) { pen = false; continue; }
                    if (pen) pth.lineTo(pt[0], pt[1]); else pth.moveTo(pt[0], pt[1]);
                    pen = true;
                }
            }
            boolean rail = kind == OsmLayer.RAIL;
            if (pass == 0) { p.setPathEffect(null); p.setColor(rail ? 0xFF5D6670 : 0xFF8D6E63); p.setStrokeWidth((rail ? 3.2f : 2.2f) * d); }
            else { p.setPathEffect(new android.graphics.DashPathEffect(new float[] { 2 * d, 4 * d }, 0)); p.setColor(rail ? 0xFFE0E0E0 : 0xFFD7CCC8); p.setStrokeWidth((rail ? 1.6f : 1.0f) * d); }
            c.drawPath(pth, p);
        }
        p.setPathEffect(null);
    }

    /** Vozy IDS JMK: 2D znacka s cislem linky a smerem, 3D model; vuz krizici trasu cervene. */
    private void drawTransit(Canvas c, int W, int H) {
        vehHits.clear(); vehHit.clear(); crossVeh = null;
        if (!transitOn && !transitSynth || !airRef()) return;
        long now = System.currentTimeMillis();
        transit.cLat = refLat; transit.cLon = refLon;
        double dt = transitTick == 0 ? 0 : Math.min(0.5, (now - transitTick) / 1000.0);
        transitTick = now;
        synthUpdate(refLat, refLon);
        if (dt > 0) transit.step(dt, now);
        List<Transit.Veh> vs = transit.vehicles(now);
        if (transitWarn && route.ready()) {
            if (now - crossAt > 500 || crossVer != route.version) {          // 2x za s staci (vozy se hybou pomalu)
                crossAt = now; crossVer = route.version;
                crossLast = Transit.crossings(near(vs, route), route.gLat, route.gLon, refLat, refLon, now);
            }
            crossVeh = crossLast;
        } else for (Transit.Veh v : vs) v.crossing = false;
        double[] en = new double[2];
        double[] lv = { -0.45, 0.55, 0.7 };
        txt.setTextSize(10 * d);
        Paint.FontMetrics fm = txt.getFontMetrics();
        for (Transit.Veh v : vs) {
            double[] q = v.pos(now);
            ll2en(q[0], q[1], en);
            double base = objBase(en[0], en[1], Double.NaN);
            if (!proj(en[0], en[1], base, pt) || hidden(pt[0], pt[1], pt[2])) continue;
            float sx = pt[0], sy = pt[1], zc = pt[2];
            if (sx < -60 || sy < -60 || sx > W + 60 || sy > H + 60) continue;
            int col = Transit.typeColor(v.type);
            double brg = Double.isNaN(q[2]) ? 0 : q[2];
            if (tilt > 1) {
                double L = Transit.length(v.type), sc = Math.max(1, 26 * d * zc / (F * L));
                Model3D.draw(c, p, pth, projector, camE, camN, camU, Model3D.transit(v.type), en[0], en[1], base, brg, 0, 0, sc, lv[0], lv[1], lv[2]);
                if (proj(en[0], en[1], base + 4 * sc, pt)) { sx = pt[0]; sy = pt[1]; }
            } else if (!Double.isNaN(q[2])) {                                // smer jizdy: sipka za znackou
                c.save(); c.translate(sx, sy); c.rotate((float) (q[2] - yaw));
                pth.reset(); pth.moveTo(0, -17 * d); pth.lineTo(-5 * d, -9 * d); pth.lineTo(5 * d, -9 * d); pth.close();
                p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawPath(pth, p);
                c.restore();
            }
            String lab = v.label();
            t2.set(txt); t2.setTypeface(Typeface.DEFAULT_BOLD); t2.setTextSize(11 * d); t2.setShadowLayer(0, 0, 0, 0);
            float tw = t2.measureText(lab), bw2 = Math.max(18 * d, tw + 8 * d), bh2 = 16 * d;
            RectF rr = new RectF(sx - bw2 / 2, sy - bh2 / 2, sx + bw2 / 2, sy + bh2 / 2);
            p.setStyle(Paint.Style.FILL); p.setColor(v.synth ? (col & 0x00FFFFFF) | 0xAA000000 : col);
            c.drawRoundRect(rr, (v.type == Transit.TRAIN ? 2 : 6) * d, (v.type == Transit.TRAIN ? 2 : 6) * d, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth((v.crossing ? 2.5f : 1.2f) * d); p.setColor(v.crossing ? 0xFFFFEB3B : v.synth ? 0xFFFFFFFF : 0xDD000000);
            if (v.synth) p.setPathEffect(new android.graphics.DashPathEffect(new float[] { 3 * d, 2 * d }, 0));
            c.drawRoundRect(rr, 6 * d, 6 * d, p);
            p.setPathEffect(null);
            t2.setColor(Color.WHITE);
            c.drawText(lab, sx - tw / 2, sy + 4 * d, t2);
            if (v.crossing) {
                float pulse = (float) (0.5 + 0.5 * Math.sin(now / 160.0));
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(((int) (120 + 135 * pulse) << 24) | 0xFF5252);
                c.drawCircle(sx, sy, bw2 / 2 + 8 * d + 4 * d * pulse, p);
            }
            if (z >= 15.5 || v == selVeh) {
                String info = (v.synth ? "sim" : !Double.isNaN(v.delayMin) && Math.abs(v.delayMin) >= 1 ? String.format(Locale.US, "%+.0f min", v.delayMin) : "");
                if (v == selVeh) info = Transit.typeName(v.type) + " " + v.label() + (info.length() > 0 ? " · " + info : "") + (v.lowFloor ? " · nízkopodlažní" : "");
                if (info.length() > 0) c.drawText(info, rr.right + 4 * d, sy + 4 * d, txt);
            }
            vehHits.add(new float[] { sx, sy }); vehHit.add(v);
        }
        txt.setTextSize(12 * d);
        if (crossVeh != null && navOn && crossVeh.crossInS <= 30) {
            String key = crossVeh.id + "/" + (int) (now / 60000);
            if (!key.equals(crossSaid)) { crossSaid = key; say("Pozor, " + Transit.typeName(crossVeh.type) + " " + crossVeh.label() + " křižuje trasu"); }
        }
        if (vs.size() > 0 || transit.enabled()) postInvalidateDelayed(200);
    }

    private final Paint t2 = new Paint(Paint.ANTI_ALIAS_FLAG);
    private long crossAt; private int crossVer = -1; private Transit.Veh crossLast;

    /** Jen vozy do 1,2 km od obdelniku trasy (zbytek nemuze za minutu trasu krizit). */
    private static List<Transit.Veh> near(List<Transit.Veh> vs, RoutePlan r) {
        double la0 = 90, la1 = -90, lo0 = 180, lo1 = -180;
        for (int i = 0; i < r.gLat.length; i++) { la0 = Math.min(la0, r.gLat[i]); la1 = Math.max(la1, r.gLat[i]); lo0 = Math.min(lo0, r.gLon[i]); lo1 = Math.max(lo1, r.gLon[i]); }
        double m = 1200 / 111320.0, ml = m / Math.max(0.2, Math.cos(Math.toRadians((la0 + la1) / 2)));
        List<Transit.Veh> out = new ArrayList<Transit.Veh>();
        for (Transit.Veh v : vs) { v.crossing = false; if (v.lat > la0 - m && v.lat < la1 + m && v.lon > lo0 - ml && v.lon < lo1 + ml) out.add(v); }
        return out;
    }

    private String transitLine() {
        if (!transitOn && !transitSynth) return null;
        String s = "Doprava IDS JMK: " + (transitOn ? transit.status : "živá data vypnutá") + (transitSynth ? " · simulace " + transit.synthCount() + " vozů" : "");
        if (crossVeh != null) s += String.format(Locale.US, " · POZOR %s %s kříží trasu za %.0f s (%.0f m)", Transit.typeName(crossVeh.type), crossVeh.label(), crossVeh.crossInS, crossVeh.crossDistM);
        return s;
    }

    /** Klepnuti na vuz: vybrat / zrusit (popis u znacky). */
    private boolean tapVehicle(float x, float y) {
        int best = -1; double bd = 24 * d;
        for (int i = 0; i < vehHits.size(); i++) { float[] h = vehHits.get(i); double dd = Math.hypot(h[0] - x, h[1] - y); if (dd < bd) { bd = dd; best = i; } }
        if (best < 0) return false;
        Transit.Veh v = vehHit.get(best);
        selVeh = selVeh == v ? null : v;
        invalidate();
        return true;
    }

    private void layersDialog() {
        final String[] names = { "Letecká mapa (místo OSM)", "Silnice", "3D modely budov", "Budovy jen ve 3D zobrazení", "Letecký provoz (ADS-B)", "Slunce a Měsíc", "Názvy měst a obcí",
                "Veřejná doprava IDS JMK (živě)", "Simulované vozy MHD a vlaky", "Koleje (vlak, tramvaj)" };
        final boolean[] on = { aerial, roadsOn, bldOn, bld3dOnly, airOn, skyOn, placesOn, transitOn, transitSynth, railsOn };
        new android.app.AlertDialog.Builder(getContext()).setTitle("Vrstvy mapy")
                .setMultiChoiceItems(names, on, new android.content.DialogInterface.OnMultiChoiceClickListener() {
                    public void onClick(android.content.DialogInterface dlg, int w, boolean v) { on[w] = v; }
                })
                .setPositiveButton("OK", new android.content.DialogInterface.OnClickListener() {
                    public void onClick(android.content.DialogInterface dlg, int w) {
                        aerial = on[0]; roadsOn = on[1]; bldOn = on[2]; bld3dOnly = on[3]; airOn = on[4]; skyOn = on[5]; placesOn = on[6];
                        prefs.edit().putBoolean("transit", on[7]).putBoolean("transit.synth", on[8]).putBoolean("rails", on[9]).commit();
                        reloadTransit();
                        air.setEnabled(airOn);
                        osm.retryFailed();
                        prefs.edit().putBoolean("aerial", aerial).putBoolean("roads", roadsOn).putBoolean("bld", bldOn).putBoolean("bld3dOnly", bld3dOnly)
                                .putBoolean("air", airOn).putBoolean("sky", skyOn).putBoolean("places", placesOn).commit();
                        invalidate();
                    }
                }).setNegativeButton("Zrušit", null).show();
    }

    /** Adresa pripojeneho modulu: dlazdice se sdileji s jeho mezipameti (SD karta). */
    public void setModule(String url) { tiles.setModule(url); dem.setModule(url); }

    /** Ulozit pohled (misto, zoom, sledovani) pro pristi zobrazeni. */
    public void saveView() {
        if (Double.isNaN(cLat)) return;
        prefs.edit().putFloat("lat", (float) cLat).putFloat("lon", (float) cLon).putFloat("z", (float) z).putInt("follow", follow).commit();
    }

    /** Robot posila prostorova data (LiDAR, ToF, hlava) - bez GPS je pak lepsi mistni mrizka nez stara mapa. */
    private boolean robotLive() {
        return (lidar != null && SystemClock.uptimeMillis() - lidarAt < 2000)
                || (chassis != null && chassis.optLong("ageMs", 9999) < 1500)
                || (head != null && head.optLong("ageMs", -1) >= 0 && head.optLong("ageMs") < 1500);
    }

    // ------------------------------------------------------------ vstupy

    private cz.maros.phonemodule.GeoKalman opKf;

    /** Filtr polohy operatora: mapa z nej kresli predpovezenou polohu kazdy snimek (plynuly pohyb). */
    public void setOperatorFilter(cz.maros.phonemodule.GeoKalman k) { opKf = k; }

    // ---- plynula poloha robota: posledni filtrovany fix z modulu + jeho rychlost, dorovnani bez skoku
    private double mLat = Double.NaN, mLon, mVe, mVn, dLat = Double.NaN, dLon;
    private long mAt, dAt;

    /** Prepsat polohu robota (gps.lat/lon) i operatora na plynuly odhad pro tento snimek; true = pohybuji se (prekreslovat). */
    private boolean smoothPositions() {
        long now = SystemClock.uptimeMillis();
        boolean moving = false;
        if (opKf != null && op != null) {
            double[] f = opKf.get(now);
            if (f != null) { op.setLatitude(f[0]); op.setLongitude(f[1]); moving |= f[5] > 0.25; }
        }
        JSONObject g = gps;
        if (g != null && g.optBoolean("fix") && !Double.isNaN(mLat)) {
            double dt = Math.min(2.0, (now - mAt) / 1000.0);               // predikce z rychlosti (max 2 s)
            double tLat = mLat + mVn * dt / 111320.0, tLon = mLon + mVe * dt / (111320.0 * Math.cos(mLat * D2R));
            if (Double.isNaN(dLat) || dist(dLat, dLon, tLat, tLon) > 30) { dLat = tLat; dLon = tLon; }
            else {
                double a = 1 - Math.exp(-Math.max(0, Math.min(0.5, (now - dAt) / 1000.0)) / 0.25);   // dorovnani ~0,25 s
                dLat += (tLat - dLat) * a; dLon += (tLon - dLon) * a;
            }
            dAt = now;
            try { g.put("lat", dLat); g.put("lon", dLon); } catch (Exception ignored) { }
            moving |= Math.hypot(mVe, mVn) > 0.25 && now - mAt < 3000 || dist(dLat, dLon, tLat, tLon) > 0.05;
        }
        return moving;
    }

    private static String kfName(String k) {
        return "still".equals(k) ? "stojí" : "coast".equals(k) ? "bez signálu, odhad" : "lost".equals(k) ? "bez signálu" : "gps".equals(k) ? "GPS" : k;
    }

    public void setOperator(Location l) {
        op = l;
        if (!l.hasAccuracy() || l.getAccuracy() < 30) {
            double[] last = opTrack.isEmpty() ? null : opTrack.get(opTrack.size() - 1);
            if (last == null || dist(last[0], last[1], l.getLatitude(), l.getLongitude()) > 2)
                synchronized (opTrack) { opTrack.add(new double[] { l.getLatitude(), l.getLongitude() }); if (opTrack.size() > 5000) opTrack.remove(0); }
        }
        tiles.clearFailed();
        postInvalidate();
    }

    /** Trasy zaznamenane v modulu (GET /api/track): robot i operator, i z doby, kdy mapa nebyla otevrena. */
    public void seedTracks(JSONObject o) {
        seed(track, o.optJSONArray("robot"));
        seed(opTrack, o.optJSONArray("operator"));
        postInvalidate();
    }

    private static void seed(List<double[]> list, JSONArray a) {
        if (a == null) return;
        synchronized (list) {
            if (a.length() <= list.size()) return;      // mistni je delsi (modul se restartoval)
            list.clear();
            for (int i = 0; i < a.length(); i++) {
                JSONArray p = a.optJSONArray(i);
                if (p != null && p.length() >= 2) list.add(new double[] { p.optDouble(0), p.optDouble(1) });
            }
        }
    }

    private volatile int opSats = -1, opSatsSeen;

    /** Satelity GPS tohoto telefonu (pouzite / viditelne). */
    public void setOperatorSats(int used, int seen) { opSats = used; opSatsSeen = seen; postInvalidate(); }

    // ---- ostatni roboti (dalsi moduly v siti)
    public static class Other {
        public String name, url;
        public double lat = Double.NaN, lon, hdg = Double.NaN, msl = Double.NaN;
        public long at;                                   // uptime posledni aktualizace
        public final List<double[]> track = new ArrayList<double[]>();
    }
    private final java.util.Map<String, Other> others = new java.util.LinkedHashMap<String, Other>();
    private static final int[] OTHER_COL = { 0xFFCE93D8, 0xFF80CBC4, 0xFFF48FB1, 0xFFA5D6A7, 0xFF90CAF9 };

    /** Aktualizace dalsiho robota ze /api/status jeho modulu (vola aktivita). */
    public void updateOther(String url, String name, JSONObject st) {
        synchronized (others) {
            Other o = others.get(url);
            if (o == null) { o = new Other(); o.url = url; others.put(url, o); }
            o.name = name;
            JSONObject g = st.optJSONObject("gps"), imu2 = st.optJSONObject("imu"), ch2 = st.optJSONObject("chassis");
            if (g != null && g.optBoolean("fix")) {
                o.lat = g.optDouble("lat"); o.lon = g.optDouble("lon"); o.msl = g.optDouble("altMsl", Double.NaN);
                double[] last = o.track.isEmpty() ? null : o.track.get(o.track.size() - 1);
                if (last == null || dist(last[0], last[1], o.lat, o.lon) > 1) { o.track.add(new double[] { o.lat, o.lon }); if (o.track.size() > 5000) o.track.remove(0); }
            }
            if (imu2 != null && imu2.has("heading")) o.hdg = imu2.optDouble("heading");
            else if (ch2 != null && ch2.optBoolean("imu") && ch2.optLong("ageMs", 9999) < 1500) o.hdg = HeadingCal.chassisHdg(ch2);   // + kalibrace severu (panel IMU)
            o.at = SystemClock.uptimeMillis();
        }
        postInvalidate();
    }

    /** Trasa dalsiho robota z jeho modulu (GET /api/track). */
    public void seedOther(String url, JSONObject tr) {
        synchronized (others) {
            Other o = others.get(url);
            if (o != null) seed(o.track, tr.optJSONArray("robot"));
        }
        postInvalidate();
    }

    /** Modul uz neni v siti (nebo je to ted aktualni modul): neukazovat. */
    public void removeOther(String url) { synchronized (others) { others.remove(url); } postInvalidate(); }

    private List<Other> othersNow() {
        List<Other> l = new ArrayList<Other>();
        long now = SystemClock.uptimeMillis();
        synchronized (others) { for (Other o : others.values()) if (!Double.isNaN(o.lat) && now - o.at < 60000) l.add(o); }
        return l;
    }

    /** Prepnuto na jiny modul: zahodit jeho polohu, senzory a trasu robota (nova se nacte z modulu). */
    public void resetModule() {
        gps = imu = chassis = head = lidar = null;
        mLat = dLat = Double.NaN;
        synchronized (track) { track.clear(); }
        synchronized (opTrack) { opTrack.clear(); }
        postInvalidate();
    }

    public void clearTracks() {
        synchronized (track) { track.clear(); }
        synchronized (opTrack) { opTrack.clear(); }
        postInvalidate();
    }

    public void update(JSONObject ev) {
        JSONObject x;
        if ((x = ev.optJSONObject("imu")) != null) imu = x;
        if ((x = ev.optJSONObject("chassis")) != null) chassis = x;
        if ((x = ev.optJSONObject("head")) != null) head = x;
        if ((x = ev.optJSONObject("lidar")) != null && x.optJSONArray("r") != null) { lidar = x; lidarAt = SystemClock.uptimeMillis(); }
        if ((x = ev.optJSONObject("gps")) != null) {
            gps = x;
            if (x.optBoolean("fix")) {
                double la = x.optDouble("lat"), lo = x.optDouble("lon");
                mLat = la; mLon = lo; mVe = x.optDouble("ve", 0); mVn = x.optDouble("vn", 0); mAt = SystemClock.uptimeMillis();
                if (Double.isNaN(mVe) || Double.isNaN(mVn)) mVe = mVn = 0;
                double[] last = track.isEmpty() ? null : track.get(track.size() - 1);
                if (last == null || dist(last[0], last[1], la, lo) > 1) { synchronized (track) { track.add(new double[] { la, lo }); if (track.size() > 5000) track.remove(0); } trackMovedAt = SystemClock.uptimeMillis(); }
            }
        }
        if (getVisibility() == VISIBLE) postInvalidate();
    }

    // ------------------------------------------------------------ geometrie

    static double[] world(double lat, double lon, double zoom) {
        double n = 256 * Math.pow(2, zoom), s = Math.sin(lat * D2R);
        return new double[] { (lon + 180) / 360 * n, (0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)) * n };
    }

    static double dist(double a, double b, double c, double e) {
        double p1 = a * D2R, p2 = c * D2R, dp = (c - a) * D2R, dl = (e - b) * D2R;
        double h = Math.sin(dp / 2) * Math.sin(dp / 2) + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) * Math.sin(dl / 2);
        return 2 * 6371000 * Math.asin(Math.sqrt(h));
    }

    static double bearing(double a, double b, double c, double e) {
        double p1 = a * D2R, p2 = c * D2R, dl = (e - b) * D2R;
        double t = Math.atan2(Math.sin(dl) * Math.cos(p2), Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl)) * R2D;
        return (t + 360) % 360;
    }

    private boolean robotFix() { return gps != null && gps.optBoolean("fix"); }

    private double robotHeading() {
        if (imu != null && imu.has("heading")) return imu.optDouble("heading");
        if (chassis != null && chassis.optBoolean("imu") && chassis.optLong("ageMs", 9999) < 1500) return HeadingCal.chassisHdg(chassis);   // + kalibrace severu
        return 0;
    }

    // ---- projekce (pocita se na zacatku kazdeho snimku)
    private boolean geo;
    private double wcx, wcy;          // stred ve svetovych px (pri zoomu z)
    private double k;                 // px na metr ve stredu
    private double F, D, cosT, sinT, cosY, sinY, camF, camU;
    private float sxc, syc;
    private double rE, rN;            // robot v m od stredu
    private double hr;                // kurz robota (rad)
    private final float[] pt = new float[3];

    private void setupProjection(int W, int H) {
        F = (H / 2.0) / Math.tan(25 * D2R);
        D = F / k;
        cosT = Math.cos(tilt * D2R); sinT = Math.sin(tilt * D2R);
        cosY = Math.cos(yaw * D2R); sinY = Math.sin(yaw * D2R);
        double po = Math.min(tilt, TILT_ORBIT) * D2R;                    // poloha kamery na obezne draze
        camF = -D * Math.sin(po); camU = D * Math.cos(po);
        camE = camF * sinY; camN = camF * cosY;
        sxc = W / 2f;
        syc = (float) (H / 2.0 + H * 0.16 * (Math.min(tilt, 70) / TILT_3D));
    }

    /** Bod (vychod, sever, vyska v m od stredu) na obrazovku; false = za kamerou. */
    private boolean proj(double e, double n, double u, float[] out) {
        double r = e * cosY - n * sinY, f = e * sinY + n * cosY;
        double qf = f - camF, qu = u - camU;
        double yc = qf * cosT + qu * sinT, zc = qf * sinT - qu * cosT;
        if (zc < D * 0.02 + 0.05) return false;
        out[0] = (float) (sxc + F * r / zc);
        out[1] = (float) (syc - F * yc / zc);
        out[2] = (float) zc;
        return true;
    }

    /** Bod obrazovky na zemi (vychod, sever v m od stredu), nebo null nad horizontem. */
    private double[] unproj(float sx, float sy) {
        double x = (sx - sxc) / F, y = -(sy - syc) / F;
        double dr = x, df = y * cosT + sinT, du = y * sinT - cosT;
        if (du > -1e-3) return null;
        double t = -camU / du, r = t * dr, f = camF + t * df;
        return new double[] { r * cosY + f * sinY, -r * sinY + f * cosY };
    }

    /** Rezim VSE: stred a zoom tak, aby byl videt robot, operator i obe trasy (plynule, prubezne). */
    private boolean fitAll(int W, int H, boolean rFix) {
        double la0 = 90, la1 = -90, lo0 = 180, lo1 = -180;
        int n = 0;
        List<double[]> pts = new ArrayList<double[]>();
        if (rFix) pts.add(new double[] { gps.optDouble("lat"), gps.optDouble("lon") });
        if (op != null) pts.add(new double[] { op.getLatitude(), op.getLongitude() });
        synchronized (track) { pts.addAll(track); }
        synchronized (opTrack) { pts.addAll(opTrack); }
        for (Other o : othersNow()) pts.add(new double[] { o.lat, o.lon });
        for (double[] q : pts) {
            if (Double.isNaN(q[0]) || Double.isNaN(q[1])) continue;
            la0 = Math.min(la0, q[0]); la1 = Math.max(la1, q[0]); lo0 = Math.min(lo0, q[1]); lo1 = Math.max(lo1, q[1]);
            n++;
        }
        if (n == 0) return false;
        double lat = (la0 + la1) / 2, lon = (lo0 + lo1) / 2, cs = Math.cos(lat * D2R);
        double ew = (lo1 - lo0) * 111320 * cs, eh = (la1 - la0) * 111320;
        if (Math.abs(yaw) > 1) { double dg = Math.hypot(ew, eh); ew = eh = dg; }   // natocena mapa: vejit uhlopricku
        double aw = Math.max(100 * d, W - leftInset - 60 * d), ah = Math.max(100 * d, H - 150 * d);
        double base = 156543.03392 * cs;
        double zw = ew < 1 ? 21 : Math.log(aw * base / ew) / Math.log(2), zh = eh < 1 ? 21 : Math.log(ah * base / eh) / Math.log(2);
        double zt = Math.min(zw, zh) - (tilt > 1 ? 0.6 : 0.15);
        zt = Math.max(minZoom(), Math.min(20.5, zt));
        z += (zt - z) * (Math.abs(zt - z) > 3 ? 1 : 0.3);
        followTo(lat, lon);
        return true;
    }

    /** Plynule sledovani: drobny sum GPS mapou necuka, velky skok (> 50 m) se prevezme hned. */
    private void followTo(double lat, double lon) {
        if (Double.isNaN(cLat) || dist(cLat, cLon, lat, lon) > 50) { cLat = lat; cLon = lon; return; }
        cLat += (lat - cLat) * 0.3; cLon += (lon - cLon) * 0.3;
    }

    private void ll2en(double lat, double lon, double[] out) {
        double[] w = world(lat, lon, z);
        out[0] = (w[0] - wcx) / k; out[1] = -(w[1] - wcy) / k;
    }

    // ---- vyska: 3D teren z vyskovych dat (DemCache) a nadmorska vyska z GPS
    private DemCache dem;
    private boolean terrOn;           // 3D s terenem (ve 2D je vse v rovine)
    private double fz;                // svetove px pri z -> pri DemCache.Z
    private double href = Double.NaN; // referencni vyska [m n. m.] = teren ve stredu pohledu (nebo GPS)
    private double rB, opB;           // vyska robota a operatora nad referenci [m]

    /** Teren [m n. m.] v bode (vychod, sever od stredu), NaN = data nejsou. */
    private double demAt(double e, double n) {
        if (dem == null) return Double.NaN;
        return dem.heightWorld((wcx + e * k) * fz, (wcy - n * k) * fz);
    }

    /** Vyska terenu nad referenci (0 bez dat nebo ve 2D). */
    private double terr(double e, double n) {
        if (!terrOn || Double.isNaN(href)) return 0;
        double m = meshU(e, n, Double.NaN);
        if (!Double.isNaN(m)) return m;             // presne na siti, ktera je videt (nazvy, trasa a znacky se proti terenu neposouvaji)
        double h = demAt(e, n);
        return Double.isNaN(h) ? 0 : h - href;      // skutecne meritko (x1)
    }

    /** Bod na terenu (u = vyska nad terenem). */
    private boolean projT(double e, double n, double u, float[] out) { return proj(e, n, u + terr(e, n), out); }

    /** Vyska objektu nad referenci: na terenu, kdyz jsou vyskova data, jinak podle nadmorske vysky z GPS. */
    private double objBase(double e, double n, double gpsMsl) {
        if (!terrOn || Double.isNaN(href)) return 0;
        double h = demAt(e, n);
        if (!Double.isNaN(h)) return meshU(e, n, h - href);
        return Double.isNaN(gpsMsl) ? 0 : gpsMsl - href;
    }

    /** Vyska skutecneho terenu nad referenci (domy: nemeni se s podrobnosti site). */
    private double demBase(double e, double n) { if (!terrOn || Double.isNaN(href)) return 0; double h = demAt(e, n); return Double.isNaN(h) ? 0 : h - href; }

    /** Nadmorska vyska robota z GPS modulu (NMEA GGA), jinak NaN. */
    private double robotMsl() { return gps != null && gps.has("altMsl") ? gps.optDouble("altMsl") : Double.NaN; }

    private volatile double opMsl = Double.NaN;

    /** Nadmorska vyska tohoto telefonu z NMEA GGA. */
    public void setOperatorAlt(double msl) { opMsl = msl; }

    /** Bod v souradnicich robota (vpred, vpravo, nahoru) v m. */
    private boolean projLocal(double fwd, double right, double up, float[] out) {
        return proj(rE + fwd * Math.sin(hr) + right * Math.cos(hr), rN + fwd * Math.cos(hr) - right * Math.sin(hr), up + rB, out);
    }

    private boolean projRay(double angDeg, double m, double up, float[] out) {
        return projLocal(m * Math.cos(angDeg * D2R), m * Math.sin(angDeg * D2R), up, out);
    }

    /** Nejmensi zoom: o 2 urovne pod nejvyssim rozlisenim zdroje (oddaleni = zmenseni dlazdic, nic hrubsiho se nestahuje). */
    private double minZoom() {
        TileCache.Source sc = aerial ? TileCache.aerialFor(Double.isNaN(cLat) ? 0 : cLat, cLon) : TileCache.OSM;
        return TileCache.FAR_MIN;            // pod minLevel primo stazene hrube dlazdice
    }

    private void zoomBy(double dz) {
        if (geo) z = Math.max(minZoom(), Math.min(MAX_ZOOM, z + dz));
        else localScale = (float) Math.max(2, Math.min(MAX_SCALE, localScale * Math.pow(2, dz)));
        invalidate();
    }

    private void panGround(double de, double dn) {
        if (!geo) { offE += de; offN += dn; return; }
        if (Double.isNaN(cLat)) return;
        cLat += dn / 111320.0;
        cLon += de / (111320.0 * Math.cos(cLat * D2R));
    }

    // ------------------------------------------------------------ dotyk

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        int a = e.getAction() & MotionEvent.ACTION_MASK;
        if (mini) {   // nahled: klepnuti otevre celou mapu
            if (a == MotionEvent.ACTION_DOWN) { tapX = e.getX(); tapY = e.getY(); }
            else if (a == MotionEvent.ACTION_UP && Math.hypot(e.getX() - tapX, e.getY() - tapY) < 12 * d && onMiniTap != null) onMiniTap.run();
            return true;
        }
        if (dragWp >= 0) {                                         // tazeni bodu trasy
            if (a == MotionEvent.ACTION_MOVE) {
                if (Math.hypot(e.getX() - downX, e.getY() - downY) > 8 * d) dragMoved = true;
                if (dragMoved) {
                    double[] g = unproj(e.getX(), e.getY());
                    if (g != null && dragWp < route.wps.size()) { double[] ll = en2ll(g[0], g[1]); route.wps.get(dragWp).lat = ll[0]; route.wps.get(dragWp).lon = ll[1]; }
                    invalidate();
                }
                return true;
            }
            if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_CANCEL) {
                int wi = dragWp; dragWp = -1;
                if (dragMoved) routeChanged(); else if (a == MotionEvent.ACTION_UP) wpDialog(wi);
                invalidate();
                return true;
            }
            if (a == MotionEvent.ACTION_POINTER_DOWN) { dragWp = -1; routeChanged(); }
        }
        if (a == MotionEvent.ACTION_DOWN) {
            float x = e.getX(), y = e.getY();
            longFired = false;
            if (routeButtons(x, y)) return true;
            if (routeEdit && geo) {
                int wi = nearWp(x, y);
                if (wi >= 0) { dragWp = wi; dragMoved = false; downX = x; downY = y; invalidate(); return true; }
            }
            if (bPlus.contains(x, y)) { zoomBy(1); return true; }
            if (bMinus.contains(x, y)) { zoomBy(-1); return true; }
            if (bFollow.contains(x, y)) {   // robot -> ja -> vse -> robot (posunutim prstem = volne)
                follow = follow == FOLLOW_ROBOT ? FOLLOW_OPERATOR : follow == FOLLOW_OPERATOR ? FOLLOW_ALL : FOLLOW_ROBOT;
                air.selected = null;
                offE = offN = 0; invalidate(); return true;
            }
            if (b3d.contains(x, y)) {
                tiltTarget = tilt > 1 ? 0 : TILT_3D;
                yawManual = false;
                prefs.edit().putBoolean("3d", tiltTarget > 0).commit();
                invalidate(); return true;
            }
            if (bLayer.contains(x, y)) { layersDialog(); return true; }
            if (bInfo.contains(x, y)) { infoOn = !infoOn; prefs.edit().putBoolean("info", infoOn).commit(); invalidate(); return true; }
            if (bNorth.contains(x, y)) { yaw = 0; yawManual = tilt > 1; invalidate(); return true; }
            if (tilt > 1) {   // ovladani 3D
                if (bRotL.contains(x, y)) { yaw = (yaw + 345) % 360; yawManual = true; invalidate(); return true; }
                if (bRotR.contains(x, y)) { yaw = (yaw + 15) % 360; yawManual = true; invalidate(); return true; }
                if (bTiltUp.contains(x, y)) { tiltTarget = Math.min(TILT_MAX, tiltTarget + 10); invalidate(); return true; }
                if (bTiltDn.contains(x, y)) { tiltTarget = Math.max(15, tiltTarget - 10); invalidate(); return true; }
                if (bTerr.contains(x, y)) { terrainEnabled = !terrainEnabled; prefs.edit().putBoolean("terrain", terrainEnabled).commit(); invalidate(); return true; }
                if (bHome.contains(x, y)) { tiltTarget = TILT_3D; yawManual = false; invalidate(); return true; }
            }
            lastX = x; lastY = y; dragging = true; twoFinger = false;
            downX = x; downY = y; moved = false;
            longX = x; longY = y;
            ui.removeCallbacks(longPress);
            if (geo && !routeEdit) ui.postDelayed(longPress, 650);
        } else if (a == MotionEvent.ACTION_POINTER_DOWN && e.getPointerCount() == 2) {
            ui.removeCallbacks(longPress);
            moved = true;
            dragging = false; twoFinger = true; rotLatched = panLatched = false; rotAcc = 0; panAcc = 0;
            lastMx = (e.getX(0) + e.getX(1)) / 2; lastMy = (e.getY(0) + e.getY(1)) / 2;
            lastDist = Math.max(1, Math.hypot(e.getX(1) - e.getX(0), e.getY(1) - e.getY(0)));
            lastAng = Math.atan2(e.getY(1) - e.getY(0), e.getX(1) - e.getX(0)) * R2D;
        } else if (a == MotionEvent.ACTION_MOVE) {
            if (twoFinger && e.getPointerCount() >= 2) {
                // dva prsty: posun po mape (stred mezi prsty), roztazeni = zoom, otoceni prstu = natoceni
                float mxp = (e.getX(0) + e.getX(1)) / 2, myp = (e.getY(0) + e.getY(1)) / 2;
                double dist = Math.max(1, Math.hypot(e.getX(1) - e.getX(0), e.getY(1) - e.getY(0)));
                double ang = Math.atan2(e.getY(1) - e.getY(0), e.getX(1) - e.getX(0)) * R2D;
                panAcc += Math.hypot(mxp - lastMx, myp - lastMy);
                if (!panLatched && panAcc > 12 * d) panLatched = true;
                if (panLatched) {
                    double[] g1 = unproj(lastMx, lastMy), g2 = unproj(mxp, myp);
                    if (g1 != null && g2 != null) { follow = FREE; panGround(g1[0] - g2[0], g1[1] - g2[1]); }
                }
                double dz = Math.log(dist / lastDist) / Math.log(2);
                if (geo) z = Math.max(minZoom(), Math.min(MAX_ZOOM, z + dz)); else localScale = (float) Math.max(2, Math.min(MAX_SCALE, localScale * Math.pow(2, dz)));
                double dAng = ((ang - lastAng + 540) % 360) - 180;
                rotAcc += dAng;
                if (!rotLatched && Math.abs(rotAcc) > 10) rotLatched = true;
                if (rotLatched) { yaw = (float) (((yaw - dAng) % 360 + 360) % 360); yawManual = true; }
                lastMx = mxp; lastMy = myp; lastDist = dist; lastAng = ang;
                invalidate();
            } else if (dragging && e.getPointerCount() == 1) {
                float x = e.getX(), y = e.getY(), dx = x - lastX, dy = y - lastY;
                if (Math.hypot(x - downX, y - downY) > 10 * d) { moved = true; ui.removeCallbacks(longPress); }
                if (!moved) return true;
                if (Math.abs(dx) + Math.abs(dy) > 0.5f) {
                    if (tilt > 1) {
                        // 3D, jeden prst: otaceni kolem stredu (do stran) a sklon (nahoru/dolu); sledovani zustava
                        yaw = (float) (((yaw - dx * 0.25 / d) % 360 + 360) % 360);
                        tilt = tiltTarget = (float) Math.max(15, Math.min(TILT_MAX, tilt - dy * 0.2 / d));
                        yawManual = true;
                    } else {
                        double[] g1 = unproj(lastX, lastY), g2 = unproj(x, y);   // 2D, jeden prst: posun
                        if (g1 != null && g2 != null) { follow = FREE; panGround(g1[0] - g2[0], g1[1] - g2[1]); }
                    }
                    lastX = x; lastY = y;
                    invalidate();
                }
            }
        } else if (a == MotionEvent.ACTION_POINTER_UP) {
            if (e.getPointerCount() == 2) {   // zbyl jeden prst: pokracovat od nej, at mapa neskoci
                int keep = 1 - e.getActionIndex();
                lastX = e.getX(keep); lastY = e.getY(keep);
                twoFinger = false; dragging = true;
            }
        } else if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_CANCEL) {
            ui.removeCallbacks(longPress);
            if (a == MotionEvent.ACTION_UP && dragging && !moved && !longFired && Math.hypot(e.getX() - downX, e.getY() - downY) < 10 * d) {
                if (routeEdit && geo) {                              // editace trasy: klepnuti = novy bod
                    double[] g = unproj(e.getX(), e.getY());
                    if (g != null) { double[] ll = en2ll(g[0], g[1]); addWp(ll[0], ll[1], null); }
                } else if (!tapVehicle(e.getX(), e.getY()) && !tapProp(e.getX(), e.getY())) tapPlane(e.getX(), e.getY());
            }
            dragging = false; twoFinger = false;
            if (tilt > 1 != prefs.getBoolean("3d", false)) prefs.edit().putBoolean("3d", tilt > 1).commit();
        }
        return true;
    }

    // ------------------------------------------------------------ dlazdice

    private TileCache.Source src;
    private final float[] srcPts = new float[8];

    /** Ctyrhran na zemi (rohy v m: SZ, SV, JV, JZ) s vyrezem bitmapy; cast za kamerou se deli. */
    private void drawQuad(Canvas c, Bitmap b, float sl, float st, float sr, float sb, double[] en, int depth) {
        float[] q = new float[8];
        boolean ok = true;
        for (int i = 0; i < 4 && ok; i++) { ok = projT(en[i * 2], en[i * 2 + 1], 0, pt); q[i * 2] = pt[0]; q[i * 2 + 1] = pt[1]; }
        if (!ok) {
            if (depth >= 3) return;
            float sm = (sl + sr) / 2, smy = (st + sb) / 2;
            double[] m = mid(en);
            drawQuad(c, b, sl, st, sm, smy, new double[] { en[0], en[1], m[0], m[1], m[8], m[9], m[6], m[7] }, depth + 1);
            drawQuad(c, b, sm, st, sr, smy, new double[] { m[0], m[1], en[2], en[3], m[2], m[3], m[8], m[9] }, depth + 1);
            drawQuad(c, b, sm, smy, sr, sb, new double[] { m[8], m[9], m[2], m[3], en[4], en[5], m[4], m[5] }, depth + 1);
            drawQuad(c, b, sl, smy, sm, sb, new double[] { m[6], m[7], m[8], m[9], m[4], m[5], en[6], en[7] }, depth + 1);
            return;
        }
        float minx = Math.min(Math.min(q[0], q[2]), Math.min(q[4], q[6])), maxx = Math.max(Math.max(q[0], q[2]), Math.max(q[4], q[6]));
        float miny = Math.min(Math.min(q[1], q[3]), Math.min(q[5], q[7])), maxy = Math.max(Math.max(q[1], q[3]), Math.max(q[5], q[7]));
        if (maxx < 0 || maxy < 0 || minx > getWidth() || miny > getHeight()) return;
        float qcx = (q[0] + q[2] + q[4] + q[6]) / 4, qcy = (q[1] + q[3] + q[5] + q[7]) / 4;
        for (int i = 0; i < 4; i++) {   // presah 0,8 px, at mezi dlazdicemi nejsou spary
            float dx = q[i * 2] - qcx, dy = q[i * 2 + 1] - qcy, l = (float) Math.hypot(dx, dy);
            if (l > 1) { q[i * 2] += dx / l * 0.8f; q[i * 2 + 1] += dy / l * 0.8f; }
        }
        srcPts[0] = sl; srcPts[1] = st; srcPts[2] = sr; srcPts[3] = st; srcPts[4] = sr; srcPts[5] = sb; srcPts[6] = sl; srcPts[7] = sb;
        if (!mx.setPolyToPoly(srcPts, 0, q, 0, 4)) return;
        boolean full = sl == 0 && st == 0 && sr == b.getWidth() && sb == b.getHeight();
        if (!full) {
            c.save();
            Path clip = new Path();
            clip.moveTo(q[0], q[1]); clip.lineTo(q[2], q[3]); clip.lineTo(q[4], q[5]); clip.lineTo(q[6], q[7]); clip.close();
            c.clipPath(clip);
        }
        c.drawBitmap(b, mx, tilePaint);
        if (!full) c.restore();
    }

    /** Dlazdice na zemi: ve 3D s terenem jako sit trojuhelniku (kopiruje vysky, stinovani svahu), jinak ctyrhran. */
    private int gLvl, gTx, gTy;     // dlazdice, jejiz geometrie se kresli (mrizka vysek)

    private void drawTex(Canvas c, Bitmap b, float sl, float st, float sr, float sb, double[] en, double L) {
        if (gf != null || terrOn && meshOk(c)) drawMesh(c, b, sl, st, sr, sb, en[0], en[1], L);
        else drawQuad(c, b, sl, st, sr, sb, en, 0);
    }

    private Boolean hwCanvas;

    /** drawVertices umi hardwarove kresleni az od Androidu 10; starsi s HW akceleraci -> ctyrhrany. */
    private boolean meshOk(Canvas c) {
        if (cz.maros.phonemodule.CompatAccess.sdk() >= 29) return true;
        if (hwCanvas == null) {
            try { hwCanvas = (Boolean) Canvas.class.getMethod("isHardwareAccelerated").invoke(c); } catch (Throwable t) { hwCanvas = Boolean.FALSE; }
        }
        return !hwCanvas;
    }

    private final Paint meshPaint = new Paint(Paint.FILTER_BITMAP_FLAG);
    private float[] mv = new float[0], mt = new float[0];
    private int[] mc = new int[0];
    private short[] mi = new short[0];
    private boolean[] mok = new boolean[0];

    // ---- hruby hloubkovy buffer terenu (3D): co je za kopcem, se nekresli
    private static final int ZS = 8;
    private float[] zb = new float[0], mz = new float[0];
    private int zw, zh, zW, zH;

    private void zbReset(int W, int H) {
        zW = W; zH = H; zw = W / ZS + 1; zh = H / ZS + 1;
        if (zb.length < zw * zh) zb = new float[zw * zh];
        java.util.Arrays.fill(zb, 0, zw * zh, Float.MAX_VALUE);
    }

    private void zbTri(int a, int b, int c2) {
        if (tilt <= 1) return;
        float x0 = mv[a * 2], y0 = mv[a * 2 + 1], x1 = mv[b * 2], y1 = mv[b * 2 + 1], x2 = mv[c2 * 2], y2 = mv[c2 * 2 + 1];
        double area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
        if (Math.abs(area) < 1e-3) return;
        int c0 = Math.max(0, (int) (Math.min(x0, Math.min(x1, x2)) / ZS)), c1 = Math.min(zw - 1, (int) (Math.max(x0, Math.max(x1, x2)) / ZS));
        int r0 = Math.max(0, (int) (Math.min(y0, Math.min(y1, y2)) / ZS)), r1 = Math.min(zh - 1, (int) (Math.max(y0, Math.max(y1, y2)) / ZS));
        if (c1 < c0 || r1 < r0 || (c1 - c0) * (r1 - r0) > 20000) return;
        double i0 = 1.0 / mz[a], i1 = 1.0 / mz[b], i2 = 1.0 / mz[c2];
        for (int r = r0; r <= r1; r++) {
            float py = r * ZS + ZS / 2f;
            for (int cc = c0; cc <= c1; cc++) {
                float px = cc * ZS + ZS / 2f;
                double w0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) / area, w1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) / area, w2 = 1 - w0 - w1;
                if (w0 < -0.02 || w1 < -0.02 || w2 < -0.02) continue;
                float z = (float) (1 / (w0 * i0 + w1 * i1 + w2 * i2));
                int k = r * zw + cc;
                if (z < zb[k]) zb[k] = z;
            }
        }
    }

    /** Je bod (obrazovka, hloubka) za terenem? (jen 3D) */
    private boolean hidden(float sx, float sy, float z) {
        if (tilt <= 1 || sx < 0 || sy < 0 || sx >= zW || sy >= zH || zb.length == 0) return false;
        float t = zb[(int) (sy / ZS) * zw + (int) (sx / ZS)];
        return t != Float.MAX_VALUE && z > t * 1.05 + 6;
    }

    private void drawMesh(Canvas c, Bitmap b, float sl, float st, float sr, float sb, double e0, double n0, double L) {
        int m = (int) Math.max(2, Math.min(8, L / 8));
        if (gf != null) m = !terrOn ? 1 : L > 90 ? 16 : L > 45 ? 8 : 4;                       // graficky cip zvladne jemnejsi sit
        final int zs = m > 8 ? 2 : 1;                                                       // hloubka pro popisky staci hrubsi
        GlTerrain.Frame hh = gf != null ? gf : hf; int go = hh.reserve(m);
        int nv = (m + 1) * (m + 1);
        if (mv.length < nv * 2) { mv = new float[nv * 2]; mt = new float[nv * 2]; mc = new int[nv]; mok = new boolean[nv]; mi = new short[m * m * 6]; }
        if (mi.length < m * m * 6) mi = new short[m * m * 6];
        if (mz.length < nv) mz = new float[nv];
        float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
        double lx = -0.45, ly = 0.55, lz = 0.70;      // svetlo od severozapadu shora
        float[] gh = terrOn ? SharedMaps.grid().get(gLvl, gTx, gTy, m) : null;
        float bw = b.getWidth(), bh = b.getHeight(); boolean front = true;
        for (int j = 0; j <= m; j++) for (int i = 0; i <= m; i++) {
            int v = j * (m + 1) + i;
            double e = e0 + L * i / m, n = n0 - L * j / m, h = gh == null || Float.isNaN(gh[v]) || Double.isNaN(href) ? 0 : gh[v] - href;
            int o = go + v * 5; hh.v[o] = (float) (e - hh.oe); hh.v[o + 1] = (float) (n - hh.on); hh.v[o + 2] = (float) (h - hh.ou);
            if (gf != null) { hh.v[o + 3] = (sl + (sr - sl) * i / m) / bw; hh.v[o + 4] = (st + (sb - st) * j / m) / bh; if (i % zs != 0 || j % zs != 0) continue; }
            mok[v] = proj(e, n, h, pt); front &= mok[v];
            mv[v * 2] = pt[0]; mv[v * 2 + 1] = pt[1]; mz[v] = pt[2];
            mt[v * 2] = sl + (sr - sl) * i / m; mt[v * 2 + 1] = st + (sb - st) * j / m;
            if (mok[v]) { minx = Math.min(minx, pt[0]); maxx = Math.max(maxx, pt[0]); miny = Math.min(miny, pt[1]); maxy = Math.max(maxy, pt[1]); }
            if (Model3D.SHADING && gh != null) {
                double dot = TerrainGrid.light(gh, m, i, j, L, 0, lx, ly, lz);
                int g = (int) Math.max(90, Math.min(255, 255 * (0.30 + 0.85 * dot)));
                mc[v] = 0xFF000000 | (g << 16) | (g << 8) | g;
            } else mc[v] = 0xFFFFFFFF;                                          // bez stinovani svahu
        }
        if (front && (maxx < 0 || maxy < 0 || minx > getWidth() || miny > getHeight()) || maxx < minx) return;
        hh.commit(gf != null ? b : null, m); hh.at(e0, n0, L);
        if (gf != null) {
            for (int j = 0; j < m; j += zs) for (int i = 0; i < m; i += zs) {
                int a = j * (m + 1) + i, bb = a + zs, cc = a + zs * (m + 1), dd = cc + zs;
                if (mok[a] && mok[bb] && mok[cc]) zbTri(a, bb, cc);
                if (mok[bb] && mok[dd] && mok[cc]) zbTri(bb, dd, cc);
            }
            return;
        }
        int ni = 0;
        boolean camNorth = camN > n0 - L / 2, camEast = camE > e0 + L / 2;   // od vzdalenejsi strany ke kamere
        for (int jj = 0; jj < m; jj++) for (int ii = 0; ii < m; ii++) {
            int j = camNorth ? m - 1 - jj : jj, i = camEast ? ii : m - 1 - ii;
            int a = j * (m + 1) + i, bb = a + 1, cc = a + m + 1, dd = cc + 1;
            if (mok[a] && mok[bb] && mok[cc]) { mi[ni++] = (short) a; mi[ni++] = (short) bb; mi[ni++] = (short) cc; zbTri(a, bb, cc); }
            if (mok[bb] && mok[dd] && mok[cc]) { mi[ni++] = (short) bb; mi[ni++] = (short) dd; mi[ni++] = (short) cc; zbTri(bb, dd, cc); }
        }
        if (ni == 0) return;
        meshPaint.setShader(new android.graphics.BitmapShader(b, Shader.TileMode.CLAMP, Shader.TileMode.CLAMP));
        c.drawVertices(Canvas.VertexMode.TRIANGLES, nv * 2, mv, 0, mt, 0, mc, 0, mi, 0, ni, meshPaint);
    }

    /** Stredy hran (S, V, J, Z) a stred ctyrhranu. */
    private static double[] mid(double[] en) {
        double[] m = new double[10];
        for (int i = 0; i < 4; i++) { int j = (i + 1) % 4; m[i * 2] = (en[i * 2] + en[j * 2]) / 2; m[i * 2 + 1] = (en[i * 2 + 1] + en[j * 2 + 1]) / 2; }
        m[8] = (en[0] + en[4]) / 2; m[9] = (en[1] + en[5]) / 2;
        return m;
    }

    private int drawn;
    private boolean capHit;
    private float tileBias = 1;

    /** Dlazdice (lvl, tx, ty): podle velikosti na obrazovce ji nakresli, nebo rozdeli na 4 jemnejsi (blizko kamery podrobneji). */
    private void drawTile(Canvas c, int lvl, int tx, int ty, int maxLvl, double rmax) {
        if (drawn > TileCache.MEM - 30) { capHit = true; return; }
        double ts = 256 * Math.pow(2, z - lvl);    // velikost dlazdice ve svetovych px pri zoomu z
        double e0 = (tx * ts - wcx) / k, n0 = -(ty * ts - wcy) / k, L = ts / k;
        double ne = Math.max(e0, Math.min(0, e0 + L)), nn = Math.max(n0 - L, Math.min(0, n0));
        if (Math.hypot(ne, nn) > rmax) return;
        if (tilt > 1 && behind(e0, n0, L)) return;          // cela za kamerou (pohled nahoru): nekreslit ani nestahovat
        double sz = projT(ne, nn, 0, pt) ? F * L / pt[2] : 1e9;
        if (sz > (tilt > 1 ? 340 : 380) * tileBias && lvl < maxLvl) {   // jemnejsi uroven, jen kdyz by dlazdice byla vetsi nez ~1,4x jeji rozliseni
            for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) drawTile(c, lvl + 1, tx * 2 + i, ty * 2 + j, maxLvl, rmax);
            return;
        }
        double[] en = { e0, n0, e0 + L, n0, e0 + L, n0 - L, e0, n0 - L };
        if (!onScreen(en)) return;                      // mimo obrazovku: ani nestahovat
        Bitmap b = tiles.get(src, lvl, tx, ty, prio(e0 + L / 2, n0 - L / 2));
        gLvl = lvl; gTx = tx; gTy = ty;
        drawn++;
        boolean part = b != null && lvl < maxLvl && tiles.isPartial(src, lvl, tx, ty);
        if (b != null && !part) { drawTex(c, b, 0, 0, b.getWidth(), b.getHeight(), en, L); return; }
        // zatim neni: jemnejsi dlazdice z pameti (typicky po oddaleni)
        if (lvl < maxLvl) {
            Bitmap[] ch = new Bitmap[4]; int have = 0;
            for (int q = 0; q < 4; q++) if ((ch[q] = tiles.peek(src, lvl + 1, tx * 2 + (q & 1), ty * 2 + (q >> 1))) != null) have++;
            if (have == 4) {
                double h2 = L / 2;
                for (int q = 0; q < 4; q++) {
                    double ee = e0 + (q & 1) * h2, nn2 = n0 - (q >> 1) * h2;
                    double[] eq = { ee, nn2, ee + h2, nn2, ee + h2, nn2 - h2, ee, nn2 - h2 };
                    gLvl = lvl + 1; gTx = tx * 2 + (q & 1); gTy = ty * 2 + (q >> 1);
                    drawTex(c, ch[q], 0, 0, ch[q].getWidth(), ch[q].getHeight(), eq, h2);
                }
                return;
            }
        }
        // jinak vyrez z uz nacteneho rodice (hrubsi uroven, ale ne rozpracovaneho)
        for (int up = 1; up <= 6 && lvl - up >= TileCache.FAR_MIN; up++) {
            Bitmap pb = tiles.peek(src, lvl - up, tx >> up, ty >> up);
            if (pb == null || tiles.isPartial(src, lvl - up, tx >> up, ty >> up)) continue;
            float s = pb.getWidth() / (float) (1 << up);
            float sl = (tx & ((1 << up) - 1)) * s, st = (ty & ((1 << up) - 1)) * s;
            drawTex(c, pb, sl, st, sl + s, st + s, en, L);
            return;
        }
        if (b != null) drawTex(c, b, 0, 0, b.getWidth(), b.getHeight(), en, L);   // rozpracovana bez lepsi nahrady
    }

    /** Lezi cela dlazdice (vcetne terenu) za rovinou kamery? */
    private boolean behind(double e0, double n0, double L) {
        double lim = D * 0.02 + 0.05;
        for (int i = 0; i < 4; i++) {
            double e = e0 + ((i & 1) == 0 ? 0 : L), n = n0 - (i < 2 ? 0 : L);
            if (depth(e, n, terr(e, n)) >= lim) return false;
        }
        return true;
    }

    /** Je ctyrhran na zemi aspon castecne na obrazovce? (cast za kamerou = bereme jako viditelny) */
    private boolean onScreen(double[] en) {
        float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
        for (int i = 0; i < 4; i++) {
            if (!projT(en[i * 2], en[i * 2 + 1], 0, pt)) return true;
            minx = Math.min(minx, pt[0]); maxx = Math.max(maxx, pt[0]); miny = Math.min(miny, pt[1]); maxy = Math.max(maxy, pt[1]);
        }
        return maxx >= 0 && maxy >= 0 && minx <= getWidth() && miny <= getHeight();
    }

    // ---- poradi nacitani: nejdriv kolem robota/operatora a ve smeru jizdy
    private double focE, focN, travE, travN;      // ohnisko (m od stredu) a jednotkovy smer jizdy (0,0 = neznamy)

    /** Priorita dlazdice se stredem (e, n): vzdalenost od ohniska, ve smeru jizdy polovicni, za zady 1,5x. */
    private double prio(double e, double n) {
        double dx = e - focE, dy = n - focN, dd = Math.hypot(dx, dy);
        if (dd < 1e-6 || (travE == 0 && travN == 0)) return dd;
        return dd * (1 - 0.5 * (dx * travE + dy * travN) / dd);
    }

    private void setFocus(boolean rFix) {
        double h = Double.NaN, fLat = Double.NaN, fLon = Double.NaN;
        double half = Math.max(getWidth(), getHeight()) / Math.max(1e-9, k) * 0.5;   // pul obrazovky v m
        double[] opEn = null;
        if (op != null) { opEn = new double[2]; ll2en(op.getLatitude(), op.getLongitude(), opEn); }
        if (rFix && follow != FOLLOW_OPERATOR && (follow != FREE || Math.hypot(rE, rN) < half)) {
            focE = rE; focN = rN;
            fLat = gps.optDouble("lat", Double.NaN); fLon = gps.optDouble("lon", Double.NaN);
            // smer jizdy: z posledniho pohybu po stope (do 10 s), jinak kurz IMU
            if (track.size() >= 2 && SystemClock.uptimeMillis() - trackMovedAt < 10000) {
                double[] a = track.get(track.size() - 2), b = track.get(track.size() - 1);
                h = bearing(a[0], a[1], b[0], b[1]);
            } else h = robotHeading();
        } else if (opEn != null && (follow != FREE || Math.hypot(opEn[0], opEn[1]) < half)) {
            // aktualni poloha operatora (i pri volnem posunu, pokud je na obrazovce)
            focE = opEn[0]; focN = opEn[1];
            fLat = op.getLatitude(); fLon = op.getLongitude();
            if (op.hasBearing() && op.hasSpeed() && op.getSpeed() > 0.5f) h = op.getBearing();
            else if (imuOp != null && imuOp.ok) h = imuOp.heading;
        } else {
            focE = 0; focN = 0;                               // zadna poloha v zaberu: od stredu obrazovky
            fLat = cLat; fLon = cLon;
        }
        if (Double.isNaN(h)) { travE = travN = 0; } else { travE = Math.sin(h * D2R); travN = Math.cos(h * D2R); }
        if (tiles != null) tiles.setFocus(fLat, fLon, h);      // fronta dlazdic se radi od teto polohy a smeru
    }

    private long lastPrefetch;

    /** Prednacist dlazdice nejvyssiho rozliseni dopredu ve smeru jizdy (pas 3 dlazdice siroky, ~2 obrazovky daleko). */
    private void prefetchAhead(int W, int H) {
        long now = SystemClock.uptimeMillis();
        if (z >= src.maxZoom - 3) tiles.prefetchAround(src, 2);   // okoli polohy 5x5 dlazdic (jen kdyz se poloha posune o dlazdici)
        if (travE == 0 && travN == 0 || now - lastPrefetch < 1000 || z < src.maxZoom - 3) return;   // jen pri priblizeni
        lastPrefetch = now;
        double f = Math.pow(2, src.maxZoom - z);               // svetove px pri z -> pri maxZoom
        double tileM = 256 / f / k;                           // velikost dlazdice nejvyssiho rozliseni v m
        double reach = Math.max(W, H) / k * 2;
        for (double dd = 0; dd <= reach; dd += tileM * 0.8) {
            for (int side = -1; side <= 1; side++) {
                double e = focE + travE * dd + travN * side * tileM, n = focN + travN * dd - travE * side * tileM;
                double wx = (wcx + e * k) * f / 256, wy = (wcy - n * k) * f / 256;
                tiles.prefetch(src, (int) Math.floor(wx), (int) Math.floor(wy), 1e6 + dd + Math.abs(side) * tileM);
            }
        }
    }

    private void drawTiles(int W, int H, Canvas c) {
        src = aerial ? TileCache.aerialFor(cLat, cLon) : TileCache.OSM;
        // jen nejvyssi rozliseni zdroje; blizko kamery primo, dal (a pri oddaleni) slozene zmensenim, nejvys o 2 urovne
        int maxLvl = src.maxZoom, root = Math.max(TileCache.FAR_MIN, Math.min(TileCache.minLevel(src), (int) Math.floor(z) - 2));
        if (z < TileCache.FAR_MIN) z = TileCache.FAR_MIN;
        // dosah: ve 3D do dalky (omezene, at se nestahuji tisice dlazdic), v 2D jen obrazovka
        double rmax = tilt > 1 ? Math.max(W, H) / k * 1.5 : Math.hypot(W, H) / k * 0.6 + 1;
        double ts = 256 * Math.pow(2, z - root);
        int x0 = (int) Math.floor((wcx - rmax * k) / ts), x1 = (int) Math.floor((wcx + rmax * k) / ts);
        int y0 = (int) Math.floor((wcy - rmax * k) / ts), y1 = (int) Math.floor((wcy + rmax * k) / ts);
        drawn = 0; capHit = false;
        for (int tx = x0; tx <= x1; tx++) for (int ty = y0; ty <= y1; ty++) drawTile(c, root, tx, ty, maxLvl, rmax);
        // vic dlazdic nez se vejde do pameti: priste hrubsi (jinak by cast mapy zmizela), pri rezerve zpet jemnejsi
        if (gf != null && drawn > 300) capHit = true;                       // strop pameti grafickeho cipu
        if (capHit && tileBias < 6) { tileBias *= 1.5f; postInvalidate(); }
        else if (!capHit && drawn < TileCache.MEM / 3 && tileBias > 1) tileBias = Math.max(1, tileBias / 1.25f);
        prefetchAhead(W, H);
    }

    // ------------------------------------------------------------ kresleni

    @Override
    protected void onDraw(Canvas c) {
        final int W = getWidth(), H = getHeight();
        if (smoothPositions() && getVisibility() == VISIBLE) postInvalidateDelayed(40);   // plynuly pohyb mezi fixy
        navTick();
        if (navOn && getVisibility() == VISIBLE) postInvalidateDelayed(100);
        final boolean rFix = robotFix();
        final boolean saved = !rFix && op == null && !Double.isNaN(cLat) && !robotLive();   // posledni misto, nez prijde GPS
        geo = rFix || op != null || saved;
        hr = robotHeading() * D2R;
        // plynuly prechod 2D <-> 3D
        if (Math.abs(tilt - tiltTarget) > 0.5f) tilt += (tiltTarget - tilt) * 0.35f; else tilt = tiltTarget;
        if (geo) {
            double[] pst = follow == FOLLOW_PLANE ? planeState() : null;
            if (follow == FOLLOW_PLANE && pst == null) follow = FREE;
            if (pst != null) { cLat = pst[0]; cLon = pst[1]; }
            else if (follow == FOLLOW_ALL && fitAll(W, H, rFix)) { /* stred a zoom nastavil fitAll */ }
            else if (follow == FOLLOW_ROBOT && rFix) followTo(gps.optDouble("lat"), gps.optDouble("lon"));
            else if ((follow == FOLLOW_OPERATOR || (follow == FOLLOW_ROBOT && !rFix)) && op != null) followTo(op.getLatitude(), op.getLongitude());
            else if (Double.isNaN(cLat)) { cLat = rFix ? gps.optDouble("lat") : op.getLatitude(); cLon = rFix ? gps.optDouble("lon") : op.getLongitude(); }
            double[] w = world(cLat, cLon, z); wcx = w[0]; wcy = w[1];
            k = 1 / (156543.03392 * Math.cos(cLat * D2R) / Math.pow(2, z));
        } else {
            k = localScale;
        }
        // 3D: natoceni podle kurzu sledovaneho (dokud ho operator neotoci rucne); 2D: sever nahoru
        if (tilt > 1 && !yawManual) {
            double[] ps2 = follow == FOLLOW_PLANE ? planeState() : null;
            double want = ps2 != null ? ps2[3] : follow == FOLLOW_OPERATOR && imuOp != null && imuOp.ok ? imuOp.heading : follow == FOLLOW_ROBOT ? robotHeading() : yaw;
            double dy = ((want - yaw + 540) % 360) - 180;
            if (Math.abs(dy) > 2) yaw = (float) (((yaw + dy * 0.15) % 360 + 360) % 360);   // pasmo 2 stupne: sum kompasu mapou netoci
        } else if (tiltTarget == 0 && tilt <= 1 && !yawManual) {
            yaw = 0;
        }
        setupProjection(W, H);
        double[] en = new double[2];
        if (geo) { if (rFix) { ll2en(gps.optDouble("lat"), gps.optDouble("lon"), en); rE = en[0]; rN = en[1]; } else { rE = rN = 1e9; } }
        else { rE = -offE; rN = -offN; }
        // 3D teren: reference = teren ve stredu pohledu (dokud nejsou data, nadmorska vyska z GPS)
        terrOn = geo && tilt > 1 && terrainEnabled && z >= 14;     // pri velkem oddaleni plochy (vyskova data jen pro okoli)
        fz = Math.pow(2, DemCache.Z - z);
        if (terrOn) {
            double hc = demAt(0, 0);
            if (!Double.isNaN(hc)) href = hc;
            else if (Double.isNaN(href)) href = rFix && !Double.isNaN(robotMsl()) ? robotMsl() : opMsl;
            double[] ps3 = follow == FOLLOW_PLANE ? planeState() : null;
            if (ps3 != null && !Double.isNaN(ps3[2])) href = ps3[2];               // sledovane letadlo: kamera obiha kolem nej ve vysce
            dem.clearFailed(false);
        }
        String mode = !geo ? (tilt > 1 ? "3D" : "2D") + " · bez GPS: místní mřížka · robot uprostřed"
                : String.format(Locale.US, "%s · %s · zoom %.1f · %s", aerial ? "Letecká" : "Mapa",
                    tilt > 1 ? String.format(Locale.US, "3D %.0f°", tilt) : "2D", z, saved ? "poslední místo, čekám na GPS" : FOLLOW_NAME[follow]);
        boolean hole = false;
        if (glOn()) {
            gf = gl.begin();
            try {
                double near = D * 0.02 + 0.05, rm = Math.max(W, H) / k * 1.5;
                reach = rm; gf.oe = camE; gf.on = camN; gf.ou = camU; gf.shiftY = (float) (syc - H / 2.0); gf.top = SKY_TOP; gf.hor = SKY_HOR; gf.gnd = SKY_GND; gf.endR = rm;
                gf.cam(yaw, tilt - 90, F, near);
                if (gcv == null) { gcv = new GlCanvas(d); gcv.outline = halo; }
                Model3D.gl = gf;
                world(gcv.begin(gl, gf, W, H), W, H, rFix, en);
                gl.submit(gf, W, H, F, yaw, tilt - 90, 0, near, (D + rm) * 3, 0, 0);
            } finally { gf = null; Model3D.gl = null; }
            hole = gl.shown > 1;                                  // dokud plocha nic neukazuje, kresli se jeste i na platno (bez bliknuti)
            if (!hole) postInvalidateDelayed(30);
        }
        if (!hole) {
            hf.clear(); hf.oe = camE; hf.on = camN; hf.ou = camU;
            c.drawColor(0xFF050607);
            world(c, W, H, rFix, en);
        }
        if (mini) {   // nahled: jen ramecek, popisek a satelity robota
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xFF33434F); c.drawRect(1, 1, W - 1, H - 1, p);
            int su = gps != null && gps.has("satsUsed") ? gps.optInt("satsUsed") : -1;
            String lab = "Mapa" + (su >= 0 ? "  " + su + " sat" : "");
            c.drawRect(0, 0, txt.measureText(lab) + 12 * d, 18 * d, bg);
            c.drawText(lab, 6 * d, 13 * d, txt);
        } else drawOverlay(c, W, H, rFix, mode);
        postInvalidateDelayed(Math.abs(tilt - tiltTarget) > 0.5f ? 40 : tilt > 1 || follow != FREE ? 120 : 500);
    }

    /** Vse, co je pripoutane ke svetu: na platno, nebo (gf != null) do snimku grafickeho cipu. */
    private void world(Canvas c, int W, int H, boolean rFix, double[] en) {
        mf = null;                                                // nez jsou dlazdice, plati vyskova data
        rB = rFix && geo ? objBase(rE, rN, robotMsl()) : 0;
        if (tilt > 1 && gf == null) {   // obloha a zeme
            float hy = (float) (syc - F * cosT / sinT);
            p.setStyle(Paint.Style.FILL);
            p.setShader(new LinearGradient(0, Math.max(0, hy - H * 0.4f), 0, hy, 0xFF0B1A2C, 0xFF35506B, Shader.TileMode.CLAMP));
            c.drawRect(0, 0, W, Math.max(0, hy), p);
            p.setShader(null);
            p.setColor(0xFF101418);
            c.drawRect(0, Math.max(0, hy), W, H, p);
            if (geo && skyOn) drawSkyBodies(c);
        }
        if (geo) {
            setFocus(rFix);
            zbReset(W, H);
            drawTiles(W, H, c);
            if (terrOn) { mf = gf != null ? gf : hf; rB = rFix ? objBase(rE, rN, robotMsl()) : 0; }
            if (gf != null && skyOn) drawSkyBodies(c);
            p.setStyle(Paint.Style.FILL); p.setColor(aerial ? 0x22000000 : 0x55000000); c.drawRect(0, 0, W, H, p);
            osmVisible(W, H);
            if (roadsOn) drawRoads(c);
            drawRails(c);
        }
        if (follow == FOLLOW_PLANE && tilt > 1) { /* mrizka by visela ve vysce letadla */ }
        else if (terrOn || gf != null) drawGridTerrain(c, W, H); else drawGrid(c, W, H);
        if (geo) {   // trasy: operator modre, robot oranzove (s tmavym lemem, at je videt i na letecke mape)
            drawTrack(c, opTrack, 0xFF4FC3F7, 2.5f * d, true);
            drawTrack(c, track, 0xFFFFB300, 3.5f * d, false);
        }
        if (geo) { propVis.clear(); props = PropertyActivity.store(getContext()); for (Props.Prop q : props.all()) if (q.placed() && q.lod != null && RoutePlan.distM(cLat, cLon, q.lat, q.lon) < 3000) propVis.add(q); }
        if (geo && bldOn && (tilt > 1 || !bld3dOnly)) drawBuildings(c);
        if (geo) drawProps(c, W, H);
        if (geo) drawRoute(c);
        if (geo) drawPlaces(c, W, H);
        if (geo) drawTransit(c, W, H);
        if (geo && airOn) drawPlanes(c, W, H);
        if (geo) drawOthers(c);
        if (geo && op != null) drawOperator(c, en, rFix);
        if (geo) drawBase(c, en);
        if (geo) drawRovers(c, en);
        if (rFix || !geo) drawRobot(c);      // data robota jen kdyz vime, kde robot je
    }

    private static final double[] STEPS = { 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000 };

    /** Nejmensi "kulaty" krok mrizky aspon min metru (od 10 cm pri velkem priblizeni). */
    private static double gridStep(double min) {
        for (double st : STEPS) if (st >= min) return st;
        return 10000;
    }

    /** Hloubka bodu pred kamerou (m); mensi nez NEAR = za kamerou. */
    private double depth(double e, double n, double u) {
        double f = e * sinY + n * cosY;
        return (f - camF) * sinT - (u - camU) * cosT;
    }

    private float[] gridPts = new float[0];

    /** Mrizka: primka na zemi je i v perspektive primka, staci orezat o rovinu blizko kamery a kreslit jednim tahem. */
    private void drawGrid(Canvas c, int W, int H) {
        double reach = (tilt > 1 ? 2.0 : 0.75) * Math.hypot(W, H) / k;
        double step = gridStep(reach / 25);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(geo ? 0x228A949E : 0x448A949E);
        double oe = geo ? 0 : rE % step, on = geo ? 0 : rN % step;   // bez GPS zarovnano k robotu
        int n = (int) Math.ceil(reach / step), cnt = 0;
        if (gridPts.length < (2 * n + 1) * 8) gridPts = new float[(2 * n + 1) * 8];
        double near = D * 0.02 + 0.05;
        float[] a = new float[3], b = new float[3];
        for (int i = -n; i <= n; i++) {
            double v = i * step, L = n * step;
            for (int axis = 0; axis < 2; axis++) {
                double e1 = axis == 0 ? oe + v : oe - L, n1 = axis == 0 ? on - L : on + v;
                double e2 = axis == 0 ? oe + v : oe + L, n2 = axis == 0 ? on + L : on + v;
                double d1 = depth(e1, n1, 0), d2 = depth(e2, n2, 0);
                if (d1 < near && d2 < near) continue;
                if (d1 < near) { double t = (near - d1) / (d2 - d1) + 1e-6; e1 += (e2 - e1) * t; n1 += (n2 - n1) * t; }
                else if (d2 < near) { double t = (near - d2) / (d1 - d2) + 1e-6; e2 += (e1 - e2) * t; n2 += (n1 - n2) * t; }
                if (!proj(e1, n1, 0, a) || !proj(e2, n2, 0, b)) continue;
                gridPts[cnt++] = a[0]; gridPts[cnt++] = a[1]; gridPts[cnt++] = b[0]; gridPts[cnt++] = b[1];
            }
        }
        if (cnt > 0) c.drawLines(gridPts, 0, cnt, p);
    }

    /** Mrizka na terenu: kazda cara po kouscich (teren neni rovina). */
    private void drawGridTerrain(Canvas c, int W, int H) {
        double reach = 2.0 * Math.hypot(W, H) / k;
        double step = gridStep(reach / 20);
        if (gf != null) {
            int n = (int) Math.ceil(Math.max(W, H) / k * 1.5 / step), sg = 4;
            for (int i = -n; i <= n; i++) for (int axis = 0; axis < 2; axis++) {
                lk = 0;
                for (int j = -n * sg; j <= n * sg; j++) { double v = i * step, s = j * step / sg, e = axis == 0 ? v : s, nn = axis == 0 ? s : v; lnAdd(e, nn, e * e + nn * nn > reach * reach ? Double.NaN : terr(e, nn)); }
                gf.line(le, ln, lu, lk, 1, 0x338A949E, 0.985);
            }
            return;
        }
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0x338A949E);
        int n = (int) Math.ceil(reach / step), seg = 3, cnt = 0, need = (2 * n + 1) * 2 * (2 * n * seg) * 4;
        if (gridPts.length < need) gridPts = new float[need];
        float[] a = new float[3];
        for (int i = -n; i <= n; i++) {
            for (int axis = 0; axis < 2; axis++) {
                boolean pen = false;
                for (int j = -n * seg; j <= n * seg; j++) {
                    double v = i * step, sct = j * step / seg;
                    double e = axis == 0 ? v : sct, nn = axis == 0 ? sct : v;
                    if (!projT(e, nn, 0.05, pt)) { pen = false; continue; }
                    if (pen && cnt + 4 <= gridPts.length) { gridPts[cnt++] = a[0]; gridPts[cnt++] = a[1]; gridPts[cnt++] = pt[0]; gridPts[cnt++] = pt[1]; }
                    a[0] = pt[0]; a[1] = pt[1]; pen = true;
                }
            }
        }
        if (cnt > 0) c.drawLines(gridPts, 0, cnt, p);
    }

    /** Ostatni roboti: trasa, sipka podle kurzu a jmeno (sedive, kdyz se 10 s neozvali). */
    private void drawOthers(Canvas c) {
        int i = 0;
        double[] en = new double[2];
        for (Other o : othersNow()) {
            int col = OTHER_COL[i++ % OTHER_COL.length];
            boolean stale = SystemClock.uptimeMillis() - o.at > 10000;
            if (stale) col = 0xFF8A949E;
            drawTrack(c, o.track, (col & 0x00FFFFFF) | 0xB0000000, 2.5f * d, false);
            ll2en(o.lat, o.lon, en);
            double base = objBase(en[0], en[1], o.msl);
            if (!proj(en[0], en[1], base, pt)) continue;
            float x = pt[0], y = pt[1];
            if (tilt > 1 && proj(en[0], en[1], base + Math.max(1.0, 20 * d / k), pt)) {   // ve 3D na stojanku
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(col); c.drawLine(x, y, pt[0], pt[1], p);
                x = pt[0]; y = pt[1];
            }
            c.save(); c.translate(x, y);
            if (!Double.isNaN(o.hdg)) c.rotate((float) (o.hdg - yaw));
            Path ar = new GPath();
            ar.moveTo(0, -13 * d); ar.lineTo(-8 * d, 9 * d); ar.lineTo(0, 4 * d); ar.lineTo(8 * d, 9 * d); ar.close();
            p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawPath(ar, p);
            p.setStyle(Paint.Style.STROKE); p.setColor(Color.BLACK); p.setStrokeWidth(1.2f * d); c.drawPath(ar, p);
            c.restore();
            if (!mini) {
                txt.setColor(col);
                c.drawText(o.name + (stale ? " (neozývá se)" : ""), x + 12 * d, y + 4 * d, txt);
                txt.setColor(Color.WHITE);
            }
        }
    }

    private void drawTrack(Canvas c, List<double[]> list, int color, float w, boolean dashed) {
        if (list.size() < 2) return;
        Path path = new GPath();
        double[] en = new double[2];
        boolean pen = false;
        int n = 0;
        if (gf != null) {                                                  // po terenu, domy a kopce ji zakryji
            lk = 0;
            synchronized (list) { for (double[] q : list) { ll2en(q[0], q[1], en); lnAdd(en[0], en[1], terr(en[0], en[1]) + 0.3); } }
            gf.line(le, ln, lu, lk, w + 2.5f * d, 0x99000000, 0.980); gf.line(le, ln, lu, lk, w, color, 0.970);
            if (projT(le[0], ln[0], 0.3, pt) && !hidden(pt[0], pt[1], pt[2])) { p.setStyle(Paint.Style.FILL); p.setColor(color); c.drawCircle(pt[0], pt[1], 4 * d, p); }
            return;
        }
        synchronized (list) {
            for (int i = 0; i < list.size(); i++) {
                ll2en(list.get(i)[0], list.get(i)[1], en);
                if (!projT(en[0], en[1], 0.3, pt)) { pen = false; continue; }
                if (!pen) path.moveTo(pt[0], pt[1]); else path.lineTo(pt[0], pt[1]);
                pen = true; n++;
            }
        }
        if (n < 2) return;
        p.setStyle(Paint.Style.STROKE); p.setStrokeJoin(Paint.Join.ROUND); p.setStrokeCap(Paint.Cap.ROUND);
        p.setColor(0x99000000); p.setStrokeWidth(w + 2.5f * d); c.drawPath(path, p);
        p.setColor(color); p.setStrokeWidth(w);
        if (dashed) p.setPathEffect(new DashPathEffect(new float[] { 8 * d, 5 * d }, 0));
        c.drawPath(path, p);
        p.setPathEffect(null); p.setStrokeCap(Paint.Cap.BUTT);
        // zacatek trasy
        ll2en(list.get(0)[0], list.get(0)[1], en);
        if (projT(en[0], en[1], 0.3, pt)) { p.setStyle(Paint.Style.FILL); p.setColor(color); c.drawCircle(pt[0], pt[1], 4 * d, p); }
    }

    private void groundCircle(Canvas c, double e, double n, double r, Paint pp) {
        Path path = new GPath();
        boolean any = false;
        for (int i = 0; i <= 32; i++) {
            double a = i * Math.PI / 16;
            if (!projT(e + r * Math.sin(a), n + r * Math.cos(a), 0.1, pt)) continue;
            if (!any) path.moveTo(pt[0], pt[1]); else path.lineTo(pt[0], pt[1]);
            any = true;
        }
        if (any) { path.close(); c.drawPath(path, pp); }
    }

    // ---- RTK zakladna (z uzlu GNSS pres modul): survey-in nebo pevna poloha
    private volatile double[] basePos;
    private volatile String baseLbl = "";

    /** Poloha zakladny {lat, lon, vyska, presnost, stav} nebo null; popisek. */
    public void setBase(double[] b, String label) { basePos = b; baseLbl = label == null ? "" : label; postInvalidate(); }

    /** RTK rovery a dalsi pohyblive prijimace GNSS (Sensor Hub, dron) z uzlu modulu. */
    private volatile java.util.List<Rovers.R> rovers = new java.util.ArrayList<Rovers.R>();

    public void setRovers(java.util.List<Rovers.R> r) { rovers = r == null ? new java.util.ArrayList<Rovers.R>() : r; postInvalidate(); }

    private void drawRovers(Canvas c, double[] en) {
        java.util.List<Rovers.R> rs = rovers;
        if (rs.isEmpty()) return;
        double px = 1 / k;
        for (Rovers.R r : rs) {
            ll2en(r.lat, r.lon, en);
            double e = en[0], n = en[1];
            int col = Rovers.color(r.q);
            if (!Double.isNaN(r.hdop) && r.q != 4 && r.q != 5) {               // nejistota jen u obycejneho GPS (RTK je centimetrove)
                p.setStyle(Paint.Style.FILL); p.setColor((col & 0x00FFFFFF) | 0x22000000); groundCircle(c, e, n, Math.max(4 * d * px, r.hdop * 2.5), p);
            }
            float[] g = new float[3];
            if (!projT(e, n, 0.1, g)) continue;
            if (!Double.isNaN(r.hdg)) {                                         // sipka ve smeru (IMU / kurz), lezi na zemi -> sedi i s otocenou mapou
                double h = r.hdg * D2R, L = 16 * d * px, w = 8 * d * px;
                double se = Math.sin(h), cn = Math.cos(h);
                float[] a = new float[3], b = new float[3], t = new float[3], m = new float[3];
                boolean ok = projT(e + se * L, n + cn * L, 0.1, t) && projT(e - se * L * 0.6 + cn * w, n - cn * L * 0.6 - se * w, 0.1, a)
                        && projT(e - se * L * 0.3, n - cn * L * 0.3, 0.1, m) && projT(e - se * L * 0.6 - cn * w, n - cn * L * 0.6 + se * w, 0.1, b);
                if (ok) {
                    Path ar = new GPath(); ar.moveTo(t[0], t[1]); ar.lineTo(a[0], a[1]); ar.lineTo(m[0], m[1]); ar.lineTo(b[0], b[1]); ar.close();
                    p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawPath(ar, p);
                    p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xFF101820); c.drawPath(ar, p);
                }
            }
            p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawCircle(g[0], g[1], 5 * d, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(Color.WHITE); c.drawCircle(g[0], g[1], 5 * d, p);
            c.drawText(r.label(), g[0] + 12 * d, g[1] + 16 * d, txt);
        }
    }

    private void drawBase(Canvas c, double[] en) {
        double[] b = basePos;
        if (b == null) return;
        ll2en(b[0], b[1], en);
        double be = en[0], bnn = en[1], px = 1 / k, bb = objBase(be, bnn, Double.NaN);
        if (!Double.isNaN(b[3]) && b[3] < 500) { p.setStyle(Paint.Style.FILL); p.setColor(0x33BA68C8); groundCircle(c, be, bnn, Math.max(4 * d * px, b[3]), p); }
        float[] g = new float[3];
        if (!proj(be, bnn, bb, g)) return;
        float tx = g[0], ty = g[1];
        if (tilt > 1 && proj(be, bnn, bb + Math.max(2.0, 30 * d * px), pt)) {
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(Color.WHITE);
            c.drawLine(g[0], g[1], pt[0], pt[1], p);
            tx = pt[0]; ty = pt[1];
        }
        Path tri = new GPath();                                         // trojuhelnik = zakladna (geodeticka znacka)
        tri.moveTo(tx, ty - 10 * d); tri.lineTo(tx + 9 * d, ty + 6 * d); tri.lineTo(tx - 9 * d, ty + 6 * d); tri.close();
        p.setStyle(Paint.Style.FILL); p.setColor(b[4] == 2 ? 0xFFBA68C8 : 0xFFFFB74D); c.drawPath(tri, p);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(Color.WHITE); c.drawPath(tri, p);
        c.drawText(baseLbl.length() > 0 ? baseLbl : "RTK základna", tx + 12 * d, ty - 6 * d, txt);
    }

    private void drawOperator(Canvas c, double[] en, boolean rFix) {
        ll2en(op.getLatitude(), op.getLongitude(), en);
        double oe = en[0], on = en[1];
        opB = objBase(oe, on, opMsl);
        double px = 1 / k;                                 // metru na pixel ve stredu (velikost znacek)
        if (op.hasAccuracy()) { p.setStyle(Paint.Style.FILL); p.setColor(0x224FC3F7); groundCircle(c, oe, on, Math.max(6 * d * px, op.getAccuracy()), p); }
        if (imuOp != null && imuOp.ok && proj(oe, on, opB, pt)) {   // vysec smeru telefonu
            double oh = imuOp.heading * D2R, r = 60 * d * px;
            Path cone = new GPath();
            cone.moveTo(pt[0], pt[1]);
            boolean ok = true;
            for (int s = -1; s <= 1 && ok; s += 2) {
                double a = oh + s * 25 * D2R;
                ok = projT(oe + r * Math.sin(a), on + r * Math.cos(a), 0.1, pt);
                cone.lineTo(pt[0], pt[1]);
            }
            cone.close();
            if (ok) { p.setStyle(Paint.Style.FILL); p.setColor(0x444FC3F7); c.drawPath(cone, p); }
        }
        float[] g = new float[3];
        if (!proj(oe, on, opB, g)) return;
        if (rFix && proj(rE, rN, rB, pt)) {   // spojnice operator - robot
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xAA4FC3F7);
            p.setPathEffect(new DashPathEffect(new float[] { 6 * d, 6 * d }, 0));
            c.drawLine(g[0], g[1], pt[0], pt[1], p);
            p.setPathEffect(null);
        }
        float tx = g[0], ty = g[1];
        if (tilt > 1 && proj(oe, on, opB + Math.max(1.8, 30 * d * px), pt)) {   // ve 3D spendlik
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(Color.WHITE);
            c.drawLine(g[0], g[1], pt[0], pt[1], p);
            tx = pt[0]; ty = pt[1];
        }
        p.setStyle(Paint.Style.FILL); p.setColor(0xFF4FC3F7); c.drawCircle(tx, ty, 8 * d, p);
        p.setStyle(Paint.Style.STROKE); p.setColor(Color.WHITE); p.setStrokeWidth(2 * d); c.drawCircle(tx, ty, 8 * d, p);
        c.drawText("JÁ", tx + 11 * d, ty - 8 * d, txt);
    }

    private void drawRobot(Canvas c) {
        boolean is3d = tilt > 1;
        float[] a = new float[3], b = new float[3];
        // LiDAR: v 2D body, ve 3D svisle "steny" 0,4 m
        if (lidar != null && SystemClock.uptimeMillis() - lidarAt < 2000) {
            JSONArray r = lidar.optJSONArray("r");
            float ps = Math.max(1.5f, 1.2f * d);
            p.setStrokeWidth(Math.max(1.5f, 1.5f * d));
            for (int i = 0; r != null && i < r.length(); i++) {
                int mm = r.optInt(i);
                if (mm <= 0) continue;
                double m = mm / 1000.0;
                p.setColor(m < 0.35 ? 0xCCEF5350 : m < 0.9 ? 0xCCFFB300 : 0xCC66BB6A);
                if (!projRay(i, m, 0, a)) continue;
                if (is3d && projRay(i, m, 0.4, b)) { p.setStyle(Paint.Style.STROKE); c.drawLine(a[0], a[1], b[0], b[1], p); }
                else { p.setStyle(Paint.Style.FILL); c.drawRect(a[0] - ps, a[1] - ps, a[0] + ps, a[1] + ps, p); }
            }
        }
        // zaber kamery na zemi
        if (projLocal(0, 0, 0, a)) {
            Path cone = new GPath(); cone.moveTo(a[0], a[1]);
            boolean ok = projRay(-30, 4, 0, b); cone.lineTo(b[0], b[1]);
            ok &= projRay(30, 4, 0, b); cone.lineTo(b[0], b[1]); cone.close();
            if (ok) { p.setStyle(Paint.Style.FILL); p.setColor(0x224FC3F7); c.drawPath(cone, p); }
        }
        // ToF podvozku (paprsek ve vysce 0,15 m)
        if (chassis != null && chassis.optLong("ageMs", 9999) < 1500 && chassis.optInt("tofMm", -1) >= 0) {
            double m = chassis.optInt("tofMm") / 1000.0;
            if (projLocal(0, 0, 0.15, a) && projRay(chassis.optDouble("tofAz", 0), m, 0.15, b)) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFFB300); c.drawLine(a[0], a[1], b[0], b[1], p);
                p.setStyle(Paint.Style.FILL); c.drawCircle(b[0], b[1], 4 * d, p);
                txt.setColor(0xFFFFB300); c.drawText(String.format(Locale.US, "ToF podv. %.2f m", m), b[0] + 6 * d, b[1] + 14 * d, txt); txt.setColor(Color.WHITE);
            }
        }
        // Pan-Tilt hlava (ve vysce 0,35 m) a jeji radary
        if (head != null && head.optLong("ageMs", -1) >= 0 && head.optLong("ageMs") < 1500) {
            double pan = head.optDouble("pan", 0);
            boolean tof = head.has("tofMm");
            if (projLocal(0, 0, 0.35, a) && projRay(pan, tof ? head.optInt("tofMm") / 1000.0 : 3, 0.35, b)) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xCC4FC3F7); c.drawLine(a[0], a[1], b[0], b[1], p);
                if (tof) {
                    p.setStyle(Paint.Style.FILL); p.setColor(Color.WHITE); c.drawCircle(b[0], b[1], 4 * d, p);
                    c.drawText(String.format(Locale.US, "ToF hlavy %.2f m", head.optInt("tofMm") / 1000f), b[0] + 6 * d, b[1] - 6 * d, txt);
                }
            }
            JSONArray r2 = head.optJSONArray("radar2");
            for (int i = 0; r2 != null && i < r2.length(); i++) {
                JSONObject t = r2.optJSONObject(i);
                target(c, pan + Math.atan2(t.optDouble("x"), t.optDouble("y")) * R2D, Math.hypot(t.optDouble("x"), t.optDouble("y")), 0xFF66BB6A, a, b);
            }
            JSONArray r1 = head.optJSONArray("radar1");
            for (int i = 0; r1 != null && i < r1.length(); i++) {
                JSONObject t = r1.optJSONObject(i);
                target(c, pan + t.optDouble("ang"), t.optDouble("m"), head.optBoolean("alarm") ? 0xFFEF5350 : 0xFFFFB300, a, b);
            }
        }
        // robot: sipka podle kurzu IMU (aspon ~26 px), ve 3D hranol
        double s = Math.max(0.3, 13 * d / k);
        double[][] ar = { { 1.5 * s, 0 }, { -1.05 * s, -s }, { -0.5 * s, 0 }, { -1.05 * s, s } };
        float[][] lo = new float[4][3], hi = new float[4][3];
        double hgt = is3d ? Math.max(0.3, 8 * d / k) : 0;
        for (int i = 0; i < 4; i++) if (!projLocal(ar[i][0], ar[i][1], 0, lo[i]) || !projLocal(ar[i][0], ar[i][1], hgt, hi[i])) return;
        if (is3d) {
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF7D8790);
            for (int i = 0; i < 4; i++) {
                int j = (i + 1) % 4;
                Path side = new GPath();
                side.moveTo(lo[i][0], lo[i][1]); side.lineTo(lo[j][0], lo[j][1]); side.lineTo(hi[j][0], hi[j][1]); side.lineTo(hi[i][0], hi[i][1]); side.close();
                c.drawPath(side, p);
            }
        }
        Path arrow = new GPath();
        arrow.moveTo(hi[0][0], hi[0][1]); for (int i = 1; i < 4; i++) arrow.lineTo(hi[i][0], hi[i][1]); arrow.close();
        p.setStyle(Paint.Style.FILL); p.setColor(0xFFE6E9EC); c.drawPath(arrow, p);
        p.setStyle(Paint.Style.STROKE); p.setColor(Color.BLACK); p.setStrokeWidth(1.5f * d); c.drawPath(arrow, p);
    }

    /** Cil radaru: v 2D tecka, ve 3D sloupek 1 m s teckou. */
    private void target(Canvas c, double ang, double m, int color, float[] a, float[] b) {
        if (!projRay(ang, m, 0, a)) return;
        p.setColor(color);
        if (tilt > 1 && projRay(ang, m, 1.0, b)) {
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); c.drawLine(a[0], a[1], b[0], b[1], p);
            p.setStyle(Paint.Style.FILL); c.drawCircle(b[0], b[1], 5 * d, p);
        } else {
            p.setStyle(Paint.Style.FILL); c.drawCircle(a[0], a[1], 5 * d, p);
        }
    }

    private void drawOverlay(Canvas c, int W, int H, boolean rFix, String mode) {
        // tlacitka: rada vpravo pod nahledem videa (zprava: sledovani, vrstva, 3D, sever, -, +)
        float bw = 44 * d, gap = 6 * d, top = btnTop >= 0 ? btnTop : 70 * d, right = W - btnRight;
        RectF[] rs = { bFollow, bLayer, bInfo, b3d, bNorth, bMinus, bPlus };
        for (int i = 0; i < rs.length; i++) rs[i].set(right - (i + 1) * bw - i * gap, top, right - i * bw - i * gap, top + bw);
        drawBtn(c, bPlus, "+"); drawBtn(c, bMinus, "−");
        drawBtn(c, bFollow, follow == FOLLOW_ROBOT ? "R" : follow == FOLLOW_OPERATOR ? "JÁ" : follow == FOLLOW_ALL ? "VŠE" : follow == FOLLOW_PLANE ? "LET" : "◎");
        drawBtn(c, bInfo, infoOn ? "INF" : "inf");
        drawBtn(c, b3d, tilt > 1 ? "2D" : "3D");
        drawBtn(c, bLayer, "VRS");
        drawBtn(c, bNorth, "");
        if (tilt > 1) {   // druha rada: ovladani 3D (zprava: vychozi, teren, prevyseni, sklon -, sklon +, otocit vpravo, vlevo)
            float t2 = top + bw + gap;
            RectF[] r2 = { bHome, bTerr, bTiltDn, bTiltUp, bRotR, bRotL };
            for (int i = 0; i < r2.length; i++) r2[i].set(right - (i + 1) * bw - i * gap, t2, right - i * bw - i * gap, t2 + bw);
            drawBtn(c, bRotL, "◀"); drawBtn(c, bRotR, "▶");   // znaky, ktere maji vsechna pisma Androidu
            drawBtn(c, bTiltUp, "SK+"); drawBtn(c, bTiltDn, "SK−");
            drawBtn(c, bTerr, terrainEnabled ? "TER" : "ROV");
            drawBtn(c, bHome, "AUTO");
        } else {
            RectF[] r2 = { bHome, bTerr, bTiltDn, bTiltUp, bRotR, bRotL };
            for (RectF r : r2) r.setEmpty();
        }
        if (!mini && geo) drawRouteUi(c, W, H, top, bw, gap, right);
        else { bRoute.setEmpty(); bSearch.setEmpty(); for (RectF r : rbar) r.setEmpty(); bNavStop.setEmpty(); bNavVoice.setEmpty(); routeUiH = 0; }
        c.save(); c.translate(bNorth.centerX(), bNorth.centerY()); c.rotate(-yaw);   // kompas: sipka na sever
        Path nd = new Path(); nd.moveTo(0, -15 * d); nd.lineTo(-6 * d, 3 * d); nd.lineTo(6 * d, 3 * d); nd.close();
        p.setStyle(Paint.Style.FILL); p.setColor(0xFFEF5350); c.drawPath(nd, p);
        Path sd = new Path(); sd.moveTo(0, 15 * d); sd.lineTo(-6 * d, 3 * d); sd.lineTo(6 * d, 3 * d); sd.close();
        p.setColor(0xFFE6E9EC); c.drawPath(sd, p);
        c.restore();
        // informace vlevo nahore pod radky HUD, pod nimi meritko
        List<String> lines = new ArrayList<String>();
        lines.add(mode);
        double rMsl = robotMsl(), oMsl = opMsl;
        if (rFix) lines.add(String.format(Locale.US, "Robot %.6f %.6f · kurz %.0f° · %s", gps.optDouble("lat"), gps.optDouble("lon"), robotHeading(),
                altText(rMsl, gps.has("alt") ? gps.optDouble("alt") : Double.NaN, dem.height(gps.optDouble("lat"), gps.optDouble("lon")))));
        else lines.add("Robot: bez GPS fixu" + (geo ? " (data robota nelze umístit)" : ""));
        if (op != null) {
            lines.add(String.format(Locale.US, "Já %.6f %.6f ±%.0f m · %s", op.getLatitude(), op.getLongitude(), op.hasAccuracy() ? op.getAccuracy() : 0f,
                    altText(oMsl, op.hasAltitude() ? op.getAltitude() : Double.NaN, dem.height(op.getLatitude(), op.getLongitude()))));
            if (rFix) {
                double hd = dist(op.getLatitude(), op.getLongitude(), gps.optDouble("lat"), gps.optDouble("lon"));
                double dh = !Double.isNaN(rMsl) && !Double.isNaN(oMsl) ? rMsl - oMsl : Double.NaN;
                lines.add(String.format(Locale.US, "Robot je %.1f m, azimut %.0f°", hd, bearing(op.getLatitude(), op.getLongitude(), gps.optDouble("lat"), gps.optDouble("lon")))
                        + (Double.isNaN(dh) ? "" : String.format(Locale.US, " · výškově %+.0f m · 3D %.1f m", dh, Math.hypot(hd, dh))));
            }
        } else {
            lines.add("Já: čekám na GPS telefonu");
        }
        if ((rFix && gps.has("kf")) || opKf != null && opKf.ready())
            lines.add("Filtr polohy: robot " + (rFix && gps.has("kf") ? kfName(gps.optString("kf")) + String.format(Locale.US, " ±%.0f m", gps.optDouble("acc", 0)) : "–")
                    + " · já " + (opKf != null && opKf.ready() ? kfName(opKf.state) : "–"));
        List<Other> oth = othersNow();
        if (!oth.isEmpty()) {
            StringBuilder sb = new StringBuilder("Další roboti: ");
            for (int i = 0; i < oth.size(); i++) {
                Other o = oth.get(i);
                if (i > 0) sb.append(" · ");
                sb.append(o.name);
                if (op != null) sb.append(String.format(Locale.US, " %.0f m", dist(op.getLatitude(), op.getLongitude(), o.lat, o.lon)));
                else if (rFix) sb.append(String.format(Locale.US, " %.0f m od robota", dist(gps.optDouble("lat"), gps.optDouble("lon"), o.lat, o.lon)));
            }
            lines.add(sb.toString());
        }
        if (geo && route.ready() && !routeEdit) lines.add("Trasa: " + route.summary());
        if (geo && airOn) { String pl = planeLine(); if (pl != null) lines.add(pl); }
        if (geo) { String tl = transitLine(); if (tl != null) lines.add(tl); }
        if (geo && skyOn) { skyUpdate(); if (skyText.length() > 0) lines.add(skyText); }
        if (geo && (roadsOn || bldOn)) lines.add(z < 14.5 ? "Budovy a silnice: přibliž mapu" : "OSM budovy/silnice: " + osmTiles.size() + " dlaždic" + (osm.pendingCount() > 0 ? " · stahuji " + osm.pendingCount() : "") + (osm.fails > 0 ? " · chyby " + osm.fails : ""));
        if (imuOp != null && imuOp.ok) lines.add(String.format(Locale.US, "Můj kurz %.0f° náklon %+.0f° klopení %+.0f°", imuOp.heading, imuOp.roll, imuOp.pitch));
        if (geo && src != null) {
            int[] pr = tiles.progress();
            lines.add(String.format(Locale.US, "Dlaždice z%d (nejvyšší rozlišení)%s", src.maxZoom,
                    pr[1] > 0 ? String.format(Locale.US, " · stahuji %d/%d", pr[0], pr[1]) : "") + (pr[2] > 0 ? " · " + pr[2] + " nedostupných" : ""));
            long db = tiles.diskBytes(), fr = tiles.freeBytes();
            lines.add(String.format(Locale.US, "Paměť: telefon %s · RAM %d/%d · volno %s",
                    db < 0 ? "počítám…" : String.format(Locale.US, "%.1f/%d MB (%d)", db / 1048576.0, tiles.maxDiskBytes() >> 20, tiles.diskCount()),
                    tiles.memCount(), tiles.memMax(), fr < 0 ? "?" : fr > 1L << 30 ? String.format(Locale.US, "%.1f GB", fr / 1073741824.0) : (fr >> 20) + " MB"));
            lines.add(String.format(Locale.US, "Načteno: internet %d · z modulu %d · do modulu uloženo %d", tiles.fromNet(), tiles.fromModule(), tiles.toModule()));
            if (tilt > 1) lines.add(String.format(Locale.US, "3D: sklon %.0f° · směr %03.0f° %s · %s", tilt, yaw,
                    yawManual || follow == FOLLOW_ALL || follow == FREE ? "(ručně)" : "(podle kurzu)", terrainEnabled ? "terén" : "rovina"));
            if (terrOn) lines.add("3D terén: výšková data Terrarium" + (dem.pendingCount() > 0 ? " · načítám " + dem.pendingCount() : "")
                    + (Double.isNaN(href) ? "" : String.format(Locale.US, " · střed %.0f m n. m.", href)));
        }
        float lh = 15 * d, lx = leftInset + 8 * d, y0 = (tilt > 1 ? 146 : 96) * d;
        if (!infoOn) {                                   // jen to podstatne: rezim a sledovane letadlo
            String pl = airOn ? planeLine() : null;
            lines.clear(); lines.add(mode); if (pl != null) lines.add(pl);
            if (crossVeh != null) lines.add(transitLine());
        }
        float maxw = 0; for (String s : lines) maxw = Math.max(maxw, txt.measureText(s));
        c.drawRect(lx - 4 * d, y0 - lh, lx + 4 * d + maxw, y0 + (lines.size() - 1) * lh + 6 * d, bg);
        for (int i = 0; i < lines.size(); i++) c.drawText(lines.get(i), lx, y0 + i * lh, txt);
        if (tilt <= 1) {   // meritko jen v 2D (ve 3D se meni se vzdalenosti)
            double sm = 5000; for (double st : STEPS) if (st * k > 60 * d) { sm = st; break; }
            float sy = y0 + lines.size() * lh + 10 * d, sw = (float) (sm * k);
            p.setStyle(Paint.Style.FILL); p.setColor(Color.WHITE);
            c.drawRect(lx, sy, lx + sw, sy + 3 * d, p);
            c.drawText(sm < 1 ? Math.round(sm * 100) + " cm" : (int) sm + " m", lx + sw + 6 * d, sy + 5 * d, txt);
        }
        // satelity: robot (GPS modulu) a ja (GPS tohoto telefonu); barva podle poctu pouzitych
        float by = y0 + lines.size() * lh + 22 * d;
        if (infoOn) {
        satBadge(c, lx - 4 * d, by, "Robot", gps != null && gps.has("satsUsed") ? gps.optInt("satsUsed") : -1, gps != null ? gps.optInt("satsSeen") : 0);
        satBadge(c, lx - 4 * d, by + 26 * d, "Já", opSats, opSatsSeen);
        if (geo && skyOn) skyWidget(c, lx + 34 * d, by + 26 * d + 62 * d, 34 * d);
        }
        int[] pr = tiles.progress();
        if (geo && pr[1] > 0) {   // prubeh stahovani
            float pw = Math.min(W * 0.4f, 320 * d), px0 = (W - pw) / 2, py0 = H - 26 * d - routeUiH;
            c.drawRect(px0 - 6 * d, py0 - 18 * d, px0 + pw + 6 * d, py0 + 12 * d, bg);
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF263038); c.drawRect(px0, py0, px0 + pw, py0 + 6 * d, p);
            p.setColor(0xFF4FC3F7); c.drawRect(px0, py0, px0 + pw * pr[0] / Math.max(1, pr[1]), py0 + 6 * d, p);
            c.drawText(String.format(Locale.US, "Stahuji mapu %d/%d", pr[0], pr[1]), px0, py0 - 5 * d, txt);
        }
        if (geo && src != null) {
            txt.setTextSize(10 * d);
            c.drawText(src.attribution, W - txt.measureText(src.attribution) - 8 * d, H - 6 * d, txt);
            txt.setTextSize(12 * d);
        }
    }

    /** Stitek "◉ Robot 7/12 sat" (pouzite/viditelne); zelena >= 6, oranzova 4-5, cervena < 4 pouzitych satelitu. */
    private void satBadge(Canvas c, float x0, float y, String who, int used, int seen) {
        String s = who + "  " + (used < 0 ? "– sat" : used + "/" + seen + " sat");
        float tw = txt.measureText(s), h = 22 * d;
        RectF r = new RectF(x0, y, x0 + tw + 30 * d, y + h);
        p.setStyle(Paint.Style.FILL); p.setColor(0xCC101820); c.drawRoundRect(r, h / 2, h / 2, p);
        int col = used < 0 ? 0xFF8A949E : used >= 6 ? 0xFF66BB6A : used >= 4 ? 0xFFFFB300 : 0xFFEF5350;
        p.setColor(col); c.drawCircle(x0 + 12 * d, y + h / 2, 5 * d, p);
        c.drawText(s, x0 + 22 * d, y + h / 2 + 4 * d, txt);
    }

    /** "312 m n. m. (terén 309)" - nadmorska vyska z GPS (NMEA), jinak GPS nad elipsoidem, a teren z vyskovych dat. */
    private static String altText(double msl, double ellipsoid, double terrain) {
        String s = !Double.isNaN(msl) ? String.format(Locale.US, "%.0f m n. m.", msl)
                : !Double.isNaN(ellipsoid) ? String.format(Locale.US, "GPS %.0f m (elipsoid)", ellipsoid) : "výška ?";
        if (!Double.isNaN(terrain)) s += String.format(Locale.US, " (terén %.0f)", terrain);
        return s;
    }

    private void drawBtn(Canvas c, RectF r, String s) {
        p.setStyle(Paint.Style.FILL); p.setColor(0xCC101820); c.drawRoundRect(r, 10 * d, 10 * d, p);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.2f * d); p.setColor(0x66B3E5FC); c.drawRoundRect(r, 10 * d, 10 * d, p);
        if (s.length() == 0) return;
        float tw = txt.measureText(s);
        c.drawText(s, r.centerX() - tw / 2, r.centerY() + 5 * d, txt);
    }

    // ------------------------------------------------------------ vrstvy OSM: silnice a budovy

    private final List<OsmLayer.Tile> osmTiles = new ArrayList<OsmLayer.Tile>();
    private double f20, camE, camN, osmR;
    private final Path pth = new GPath();
    private static final int[] ROAD_COL = { 0xF0F2A65A, 0xF0F7D06B, 0xF0F9E79F, 0xF0FFFFFF, 0xF0EDEDED, 0xE0D8D0C0, 0xC0C9A27E };

    /** Ktere dlazdice OSM jsou videt (a nacist dalsi kolem, nejblizsi prvni). */
    private void osmVisible(int W, int H) {
        osmTiles.clear();
        camE = camF * sinY; camN = camF * cosY;
        if (!(roadsOn || bldOn || railsOn || transitSynth) || z < 14.5) return;
        f20 = Math.pow(2, z - OsmLayer.ZW);
        osmR = Math.min(tilt > 1 ? 1500 : 2500, tilt > 1 ? Math.max(W, H) / k * 1.5 : Math.hypot(W, H) / k * 0.6 + 1);
        osmTiles.addAll(osm.around(wcx / f20, wcy / f20, osmR * k / f20));
    }

    private double oe(double x) { return (x * f20 - wcx) / k; }
    private double on(double y) { return -(y * f20 - wcy) / k; }

    private boolean osmNear(double x0, double y0, double x1, double y1) {
        double e0 = oe(x0), e1 = oe(x1), n0 = on(y1), n1 = on(y0);
        double ce = Math.max(e0, Math.min(0, e1)), cn = Math.max(n0, Math.min(0, n1));
        return Math.hypot(ce, cn) < osmR;
    }

    private static final float[] ROAD_DP = { 3.2f, 2.8f, 2.4f, 2.0f, 1.6f, 1.2f, 1.0f };

    /** Silnice jako tenka osa (jako v navigaci); ve 3D polozena na teren (zhustene body s vyskami z mezipameti). */
    private void drawRoads(Canvas c) {
        if (osmTiles.isEmpty()) return;
        p.setStyle(Paint.Style.STROKE); p.setStrokeCap(Paint.Cap.ROUND); p.setStrokeJoin(Paint.Join.ROUND);
        boolean t3 = tilt > 1;
        labR.clear(); labX.clear(); labY.clear(); labN.clear();
        int minKind = z < 16 ? 4 : z < 17 ? 5 : 6;                 // oddaleno: jen hlavni silnice
        for (int kind = 6; kind >= 0; kind--) {
            if (kind > minKind) continue;
            p.setColor(ROAD_COL[kind] | 0xFF000000);
            p.setStrokeWidth(ROAD_DP[kind] * d);
            pth.reset();
            for (OsmLayer.Tile t : osmTiles) for (OsmLayer.Road r : t.r) {
                if (r.kind != kind || !osmNear(r.x0, r.y0, r.x1, r.y1)) continue;
                if (gf != null) {
                    if (!roadPts(r, 0.3)) continue;
                    gf.line(le, ln, lu, lk, ROAD_DP[kind] * d, ROAD_COL[kind] | 0xFF000000, 0.982);
                    if (kind <= 4 && r.name.length() > 0) {
                        float[] ax = new float[lk], ay = new float[lk]; int q = 0;                 // usek pro nazev: body slouceny po ~55 dp (sit bodu je husta)
                        for (int i = 0; i < lk; i++) {
                            boolean ok = lu[i] == lu[i] && proj(le[i], ln[i], lu[i], pt) && !hidden(pt[0], pt[1], pt[2]);
                            if (ok && q > 0 && !Float.isNaN(ax[q - 1]) && Math.hypot(pt[0] - ax[q - 1], pt[1] - ay[q - 1]) < 55 * d) continue;
                            if (!ok && q > 0 && Float.isNaN(ax[q - 1])) continue;
                            ax[q] = ok ? pt[0] : Float.NaN; ay[q++] = pt[1];
                        }
                        labR.add(r); labX.add(ax); labY.add(ay); labN.add(q);
                    }
                    continue;
                }
                double[] xs = r.x, ys = r.y;
                float[] hs = null;
                if (t3 && terrOn) { OsmLayer.prep(r, dem); xs = r.sx; ys = r.sy; hs = r.sh; }
                boolean pen = false;
                boolean lab = kind <= 4 && r.name.length() > 0;
                if (lab && lsx.length < xs.length) { lsx = new float[xs.length]; lsy = new float[xs.length]; }
                for (int i = 0; i < xs.length; i++) {
                    double u = 0.3;
                    if (hs != null && !Float.isNaN(hs[i]) && !Double.isNaN(href)) u = hs[i] - href + 0.3;
                    if (!proj(oe(xs[i]), on(ys[i]), u, pt) || hidden(pt[0], pt[1], pt[2])) { pen = false; if (lab) lsx[i] = Float.NaN; continue; }
                    if (lab) { lsx[i] = pt[0]; lsy[i] = pt[1]; }
                    if (pen) pth.lineTo(pt[0], pt[1]); else pth.moveTo(pt[0], pt[1]);
                    pen = true;
                }
                if (lab) { labR.add(r); labX.add(lsx.clone()); labY.add(lsy.clone()); labN.add(xs.length); }
            }
            if (gf == null) c.drawPath(pth, p);
        }
        p.setStrokeCap(Paint.Cap.BUTT);
        // nazvy ulic a silnic (hlavni drive)
        labels.clear();
        txt.setTextSize(10 * d);
        for (int i = labR.size() - 1; i >= 0; i--) labels.label(c, txt, labR.get(i).name, labX.get(i), labY.get(i), labN.get(i), getWidth(), getHeight(), 180 * d);
        txt.setTextSize(12 * d);
    }

    /** Osa silnice nebo koleje do le, ln, lu; vysky z viditelne site terenu. false = cela mimo obraz. */
    private boolean roadPts(OsmLayer.Road r, double up) {
        double[] xs = r.x, ys = r.y; float[] hs = null; lk = 0;
        if (terrOn) { OsmLayer.prep(r, dem); xs = r.sx; ys = r.sy; hs = r.sh; }
        int L = 0, R = 0, T = 0, B = 0, W = getWidth(), H = getHeight();
        for (int i = 0; i < xs.length; i++) {
            double e = oe(xs[i]), n = on(ys[i]), u = hs == null || Float.isNaN(hs[i]) || Double.isNaN(href) ? 0 : hs[i] - href;
            if (e * e + n * n > reach * reach) u = Double.NaN;            // za okrajem terenu: prerusit caru
            lnAdd(e, n, u);
            if (u != u || !proj(e, n, u, pt)) { B++; continue; }
            if (pt[0] < -50) L++; if (pt[0] > W + 50) R++; if (pt[1] < -50) T++; if (pt[1] > H + 50) B++;
        }
        if (L == lk || R == lk || T == lk || B == lk) return false;
        for (int i = 0; i < lk; i++) if (lu[i] == lu[i]) lu[i] = meshU(le[i], ln[i], lu[i]) + up;
        return true;
    }

    private final OsmLayer.Labels labels = new OsmLayer.Labels();
    private float[] lsx = new float[0], lsy = new float[0];
    private final List<OsmLayer.Road> labR = new ArrayList<OsmLayer.Road>();
    private final List<float[]> labX = new ArrayList<float[]>(), labY = new ArrayList<float[]>();
    private final List<Integer> labN = new ArrayList<Integer>();

    private static int shade(int col, double s) {
        if (!Model3D.BLD_SHADING) return col;
        s = Math.max(0.25, Math.min(1.15, s));
        int r = (int) Math.min(255, ((col >> 16) & 255) * s), g = (int) Math.min(255, ((col >> 8) & 255) * s), b = (int) Math.min(255, (col & 255) * s);
        return (col & 0xFF000000) | (r << 16) | (g << 8) | b;
    }

    private final List<OsmLayer.Bld> bldList = new ArrayList<OsmLayer.Bld>();
    private float[] bx = new float[0], by = new float[0], tx2 = new float[0], ty2 = new float[0];

    /** Budovy: ve 2D obrysy, ve 3D vytazene modely (od nejvzdalenejsi, steny odvracene od kamery se nekresli). */
    private void drawBuildings(Canvas c) {
        if (osmTiles.isEmpty()) return;
        bldList.clear();
        for (OsmLayer.Tile t : osmTiles) for (OsmLayer.Bld b : t.b) if (osmNear(b.x0, b.y0, b.x1, b.y1) && !underProp(b)) bldList.add(b);
        if (tilt <= 1) {
            p.setStrokeWidth(1);
            for (OsmLayer.Bld b : bldList) {
                pth.reset();
                for (int i = 0; i < b.x.length; i++) { proj(oe(b.x[i]), on(b.y[i]), 0, pt); if (i == 0) pth.moveTo(pt[0], pt[1]); else pth.lineTo(pt[0], pt[1]); }
                pth.close();
                p.setStyle(Paint.Style.FILL); p.setColor((b.color & 0x00FFFFFF) | 0x99000000); c.drawPath(pth, p);
                p.setStyle(Paint.Style.STROKE); p.setColor(0xAA5D5346); c.drawPath(pth, p);
            }
            return;
        }
        if (gf != null) { glBuildings(); return; }
        final double ce = camE, cn = camN;
        java.util.Collections.sort(bldList, new java.util.Comparator<OsmLayer.Bld>() {
            public int compare(OsmLayer.Bld a, OsmLayer.Bld b) {
                double da = Math.hypot(oe(a.cx) - ce, on(a.cy) - cn), db = Math.hypot(oe(b.cx) - ce, on(b.cy) - cn);
                return Double.compare(db, da);
            }
        });
        int start = Math.max(0, bldList.size() - 900);
        double lx = -0.55, ly = 0.83;                    // svetlo od severozapadu
        for (int q = start; q < bldList.size(); q++) {
            OsmLayer.Bld b = bldList.get(q);
            int n = b.x.length;
            if (bx.length < n) { bx = new float[n]; by = new float[n]; tx2 = new float[n]; ty2 = new float[n]; }
            double bh = terrOn ? OsmLayer.base(b, dem) : Double.NaN;
            double base = Double.isNaN(bh) || Double.isNaN(href) ? 0 : bh - href;
            boolean ok = true;
            for (int i = 0; i < n && ok; i++) {
                double e = oe(b.x[i]), nn = on(b.y[i]);
                ok = proj(e, nn, base + b.minH, pt); bx[i] = pt[0]; by[i] = pt[1];
                ok = ok && proj(e, nn, base + b.h, pt); tx2[i] = pt[0]; ty2[i] = pt[1];
            }
            if (!ok) continue;
            boolean vis = false;                                              // cela za kopcem?
            for (int i = 0; i < n && !vis; i++) {
                if (proj(oe(b.x[i]), on(b.y[i]), base + b.h, pt) && !hidden(pt[0], pt[1], pt[2])) vis = true;
                else if (proj(oe(b.x[i]), on(b.y[i]), base + b.minH, pt) && !hidden(pt[0], pt[1], pt[2])) vis = true;
            }
            if (!vis) continue;
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                double e1 = oe(b.x[i]), n1 = on(b.y[i]), e2 = oe(b.x[j]), n2 = on(b.y[j]);
                double de = e2 - e1, dn = n2 - n1, len = Math.hypot(de, dn);
                if (len < 1e-6) continue;
                double ne = b.ccw ? dn / len : -dn / len, nN = b.ccw ? -de / len : de / len;      // vnejsi normala
                if (ne * (ce - (e1 + e2) / 2) + nN * (cn - (n1 + n2) / 2) <= 0) continue;
                pth.reset(); pth.moveTo(bx[i], by[i]); pth.lineTo(bx[j], by[j]); pth.lineTo(tx2[j], ty2[j]); pth.lineTo(tx2[i], ty2[i]); pth.close();
                p.setStyle(Paint.Style.FILL); p.setColor(shade(b.color, 0.6 + 0.5 * Math.max(-0.25, ne * lx + nN * ly)));
                c.drawPath(pth, p);
            }
            pth.reset();
            for (int i = 0; i < n; i++) { if (i == 0) pth.moveTo(tx2[i], ty2[i]); else pth.lineTo(tx2[i], ty2[i]); }
            pth.close();
            p.setStyle(Paint.Style.FILL); p.setColor(b.h < 10 ? 0xFFA9746A : 0xFFA8ADB3); c.drawPath(pth, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0x55000000); c.drawPath(pth, p);
        }
    }

    // ------------------------------------------------------------ letecky provoz

    private AirTraffic.Track nearTrk;
    private double nearDist, nearBrg, nearRate, refLat, refLon;
    private final List<float[]> planeHits = new ArrayList<float[]>();
    private final List<String> planeHex = new ArrayList<String>();
    private final Model3D.Proj projector = new Model3D.Proj() { public boolean proj(double a, double b, double h, float[] o) { return OperatorMapView.this.proj(a, b, h, o); } };

    /** Reference: robot, jinak ja, jinak stred mapy. */
    private boolean airRef() {
        if (robotFix()) { refLat = gps.optDouble("lat"); refLon = gps.optDouble("lon"); return true; }
        if (op != null) { refLat = op.getLatitude(); refLon = op.getLongitude(); return true; }
        if (!Double.isNaN(cLat)) { refLat = cLat; refLon = cLon; return true; }
        return false;
    }

    /** Stav sledovaneho letadla {lat, lon, vyska, kurz, rychlost, stoupani, zataceni} nebo null. */
    private double[] planeState() {
        AirTraffic.Track t = air.track(air.selected);
        if (t == null || System.currentTimeMillis() - t.t > 120000) return null;
        return t.state(System.currentTimeMillis());
    }

    /** Klepnuti na letadlo: vybrat a sledovat. */
    private void tapPlane(float x, float y) {
        if (!airOn) return;
        int best = -1; double bd = 36 * d;
        for (int i = 0; i < planeHits.size(); i++) { float[] h = planeHits.get(i); double dd = Math.hypot(h[0] - x, h[1] - y); if (dd < bd) { bd = dd; best = i; } }
        if (best < 0) return;
        String hx = planeHex.get(best);
        if (hx.equals(air.selected) && follow == FOLLOW_PLANE) { air.selected = null; follow = FREE; }
        else { air.selected = hx; follow = FOLLOW_PLANE; yawManual = false; }
        invalidate();
    }

    private double planeU(double am) { return Double.isNaN(am) ? 0 : tilt > 1 ? (Double.isNaN(href) ? am : am - href) : 0; }

    /** Letadla: filtrovane trajektorie (stopa), ve 2D silueta, ve 3D model ve skutecne vysce; vybrane se zvyrazni. */
    private void drawPlanes(Canvas c, int W, int H) {
        nearTrk = null; nearDist = 0; nearRate = 0;
        planeHits.clear(); planeHex.clear();
        if (!airRef()) return;
        double[] ps = follow == FOLLOW_PLANE ? planeState() : null;
        air.setCenter(ps != null ? ps[0] : refLat, ps != null ? ps[1] : refLon);
        long now = System.currentTimeMillis();
        nearTrk = air.track(air.selected);
        if (nearTrk == null) nearTrk = air.nearestTrack(refLat, refLon, now);
        double[] en = new double[2], ref = new double[2];
        ll2en(refLat, refLon, ref);
        double[] lv = { -0.45, 0.55, 0.7 };
        txt.setTextSize(10 * d);
        for (AirTraffic.Track t : air.tracks()) {
            if (now - t.t > 90000 || t.last == null) continue;
            double[] st = t.state(now);
            boolean sel = t.hex.equals(air.selected), near = t == nearTrk;
            boolean alert = t.last.low() && AirTraffic.distM(refLat, refLon, st[0], st[1]) < AirTraffic.ALERT_KM * 1000;
            int col = alert ? 0xFFEF5350 : sel ? 0xFFFFB300 : near ? 0xFFFFD54F : t.last.ground ? 0xFF8A949E : 0xFF80DEEA;
            // stopa (filtrovane body + aktualni predpoved)
            List<double[]> tr = t.trailCopy();
            pth.reset();
            boolean pen = false;
            for (int i = 0; i <= tr.size(); i++) {
                double[] q = i < tr.size() ? tr.get(i) : new double[] { now, st[0], st[1], st[2] };
                ll2en(q[1], q[2], en);
                if (!proj(en[0], en[1], planeU(q[3]), pt)) { pen = false; continue; }
                if (pen) pth.lineTo(pt[0], pt[1]); else pth.moveTo(pt[0], pt[1]);
                pen = true;
            }
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth((sel ? 2.5f : 1.2f) * d); p.setColor((col & 0x00FFFFFF) | (sel ? 0xDD000000 : 0x77000000));
            c.drawPath(pth, p);
            ll2en(st[0], st[1], en);
            double u = planeU(st[2]);
            if (!proj(en[0], en[1], u, pt) || hidden(pt[0], pt[1], pt[2])) continue;
            float sx = pt[0], sy = pt[1];
            float zc = pt[2];
            if (sx < -60 || sy < -60 || sx > W + 60 || sy > H + 60) continue;
            planeHits.add(new float[] { sx, sy }); planeHex.add(t.hex);
            if (tilt > 1 && u > 1 && projT(en[0], en[1], 0, pt)) {      // svislice k zemi
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor((col & 0x00FFFFFF) | 0x55000000);
                c.drawLine(sx, sy, pt[0], pt[1], p);
            }
            float sz = (sel || near ? 13 : 10) * d;
            if (tilt > 1) {                                                 // 3D model, aspon ~30 px velky
                double sc = Math.max(1, (sel ? 46 : 34) * d * zc / (F * 38));
                double pitchD = Math.toDegrees(Math.atan2(st[5], Math.max(20, st[4]))), rollD = Math.toDegrees(Math.atan(st[4] * Math.toRadians(st[6]) / 9.81));
                double px = F * 38 * sc / Math.max(1, zc);
                Model3D.draw(c, p, pth, projector, camE, camN, camU, px < 40 * d ? Model3D.M_AIRLINER_LOW : Model3D.M_AIRLINER, en[0], en[1], u, st[3], pitchD, rollD, sc, lv[0], lv[1], lv[2]);
            } else {
                c.save(); c.translate(sx, sy); c.rotate((float) (st[3] - yaw));
                pth.reset();
                pth.moveTo(0, -sz); pth.lineTo(sz * 0.15f, -sz * 0.3f); pth.lineTo(sz, sz * 0.1f); pth.lineTo(sz * 0.15f, sz * 0.05f);
                pth.lineTo(sz * 0.12f, sz * 0.65f); pth.lineTo(sz * 0.4f, sz * 0.85f); pth.lineTo(0, sz * 0.75f);
                pth.lineTo(-sz * 0.4f, sz * 0.85f); pth.lineTo(-sz * 0.12f, sz * 0.65f); pth.lineTo(-sz * 0.15f, sz * 0.05f); pth.lineTo(-sz, sz * 0.1f); pth.lineTo(-sz * 0.15f, -sz * 0.3f); pth.close();
                p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawPath(pth, p);
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0xCC000000); c.drawPath(pth, p);
                c.restore();
            }
            String lab = t.label() + (t.last.ground ? " zem" : Double.isNaN(st[2]) ? "" : String.format(Locale.US, " %.0f m", st[2]));
            c.drawText(lab, sx + sz + 3 * d, sy + 4 * d, txt);
            if (sel || near) { p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(col); c.drawCircle(sx, sy, sz + 6 * d, p); }
            if (near) {
                nearDist = AirTraffic.distM(refLat, refLon, st[0], st[1]); nearBrg = bearing(refLat, refLon, st[0], st[1]);
                double ve = st[4] * Math.sin(Math.toRadians(st[3])), vn = st[4] * Math.cos(Math.toRadians(st[3])), de = en[0] - ref[0], dn = en[1] - ref[1], dd = Math.hypot(de, dn);
                nearRate = dd > 1 ? (de * ve + dn * vn) / dd : 0;
            }
        }
        txt.setTextSize(12 * d);
    }

    private String planeLine() {
        AirTraffic.Track t = nearTrk;
        if (!airOn) return null;
        if (t == null || t.last == null) return "Letecký provoz: " + air.status + " · klepni na letadlo = sledovat";
        double[] st = t.state(System.currentTimeMillis());
        AirTraffic.Plane a = t.last;
        String alt = a.ground ? "na zemi" : Double.isNaN(st[2]) ? "výška ?" : String.format(Locale.US, "%.0f m (FL%03d)", st[2], (int) Math.round(st[2] / 0.3048 / 100));
        String vr = st[5] > 1.5 ? String.format(Locale.US, " ↑%.0f m/s", st[5]) : st[5] < -1.5 ? String.format(Locale.US, " ↓%.0f m/s", -st[5]) : "";
        String rr = nearRate < -5 ? " · přibližuje se" : nearRate > 5 ? " · vzdaluje se" : "";
        boolean alert = a.low() && nearDist < AirTraffic.ALERT_KM * 1000;
        boolean sel = t.hex.equals(air.selected);
        return String.format(Locale.US, "%s%s %s%s · %.1f km az %03.0f° · %s · %.0f km/h kurz %03.0f°%s%s", alert ? "NÍZKO! " : "", sel ? "Sleduji" : "Nejbližší", t.label(),
                a.type.length() > 0 ? " " + a.type : "", nearDist / 1000, nearBrg, alt, st[4] * 3.6, st[3], vr, rr) + " · " + air.tracks().size() + " v okolí";
    }

    // ------------------------------------------------------------ Slunce a Mesic

    private long skyAt;
    private double[] sunAE, moonAE;
    private String skyText = "";

    private void skyUpdate() {
        long now = System.currentTimeMillis();
        if (now - skyAt < 30000 && sunAE != null) return;
        if (!airRef()) return;
        skyAt = now;
        sunAE = Sky.sun(now, refLat, refLon); moonAE = Sky.moon(now, refLat, refLon);
        String[] rs = Sky.riseSet(now, refLat, refLon, false), rm = Sky.riseSet(now, refLat, refLon, true);
        skyText = String.format(Locale.US, "Slunce az %03.0f° výška %+.0f° · východ %s západ %s   Měsíc az %03.0f° výška %+.0f° · %s · východ %s západ %s",
                sunAE[0], sunAE[1], rs[0], rs[1], moonAE[0], moonAE[1], Sky.phaseName(moonAE[2], moonAE[3] > 0), rm[0], rm[1]);
    }

    /** 3D: Slunce a Mesic na obloze ve skutecnem smeru (bod velmi daleko). */
    private void drawSkyBodies(Canvas c) {
        skyUpdate();
        if (sunAE == null) return;
        drawBody(c, sunAE, true);
        drawBody(c, moonAE, false);
    }

    private void drawBody(Canvas c, double[] ae, boolean sun) {
        if (ae[1] < -2) return;
        double far = 1e6, a = ae[0] * D2R, el = ae[1] * D2R;
        if (!proj(camE + far * Math.cos(el) * Math.sin(a), camN + far * Math.cos(el) * Math.cos(a), camU + far * Math.sin(el), pt)) return;
        float r = 11 * d;
        if (gf != null && hidden(pt[0], pt[1], pt[2])) return;                 // za kopcem
        if (sun && gf != null) {
            p.setStyle(Paint.Style.FILL); p.setColor(0x10FFE082); for (int i = 6; i > 0; i--) c.drawCircle(pt[0], pt[1], r * (1 + i / 3f), p);
            p.setColor(0xFFFFF3C4); c.drawCircle(pt[0], pt[1], r, p);
        } else if (sun) {
            p.setStyle(Paint.Style.FILL);
            p.setShader(new android.graphics.RadialGradient(pt[0], pt[1], r * 3, 0x88FFE082, 0x00FFE082, Shader.TileMode.CLAMP));
            c.drawCircle(pt[0], pt[1], r * 3, p); p.setShader(null);
            p.setColor(0xFFFFF3C4); c.drawCircle(pt[0], pt[1], r, p);
        } else moonIcon(c, pt[0], pt[1], r * 0.9f, ae[2], ae[3] > 0);
    }

    /** Mesic s fazi: osvetlena cast (dorusta = vpravo). */
    private void moonIcon(Canvas c, float x, float y, float r, double illum, boolean waxing) {
        p.setStyle(Paint.Style.FILL); p.setColor(0xFF37474F); c.drawCircle(x, y, r, p);
        if (illum < 0.02) return;
        float s = waxing ? 1 : -1, w = (float) (1 - 2 * illum);                      // osvetleny okraj a rozhrani (cast elipsy)
        pth.reset();
        for (int i = 0; i <= 32; i++) {
            double t = Math.PI * (i <= 16 ? i / 16.0 : 2 - i / 16.0) - Math.PI / 2; float px = x + s * r * (float) Math.cos(t) * (i <= 16 ? 1 : w), py = y + r * (float) Math.sin(t);
            if (i == 0) pth.moveTo(px, py); else pth.lineTo(px, py);
        }
        pth.close(); p.setColor(0xFFECEFF1); c.drawPath(pth, p);
    }

    /** Ukazatel oblohy: kruh = obzor (sever podle natoceni mapy), stred = zenit; Slunce a Mesic na sve poloze. */
    private void skyWidget(Canvas c, float cx, float cy, float R) {
        skyUpdate();
        if (sunAE == null) return;
        p.setStyle(Paint.Style.FILL); p.setColor(sunAE[1] > 0 ? 0xAA1E3A5A : 0xAA0A1220); c.drawCircle(cx, cy, R, p);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0x884FC3F7); c.drawCircle(cx, cy, R, p); c.drawCircle(cx, cy, R / 3 * 2, p); c.drawCircle(cx, cy, R / 3, p);
        txt.setTextSize(9 * d);
        float sa = (float) (-yaw * D2R);
        c.drawText("S", cx + (float) Math.sin(sa) * (R - 6 * d) - 3 * d, cy - (float) Math.cos(sa) * (R - 6 * d) + 3 * d, txt);
        for (int b = 0; b < 2; b++) {
            double[] ae = b == 0 ? sunAE : moonAE;
            double rr = R * (90 - Math.max(-5, ae[1])) / 90, a = (ae[0] - yaw) * D2R;
            float x = cx + (float) (rr * Math.sin(a)), y = cy - (float) (rr * Math.cos(a));
            if (b == 0) { p.setStyle(Paint.Style.FILL); p.setColor(ae[1] > 0 ? 0xFFFFD54F : 0x66FFD54F); c.drawCircle(x, y, 5 * d, p); }
            else moonIcon(c, x, y, 4.5f * d, ae[2], ae[3] > 0);
        }
        txt.setTextSize(12 * d);
    }

    // ============================================================ nazvy mist, planovani trasy, navigace, adresy

    private Places places;
    private boolean placesOn;
    private final Paint halo = new Paint(Paint.ANTI_ALIAS_FLAG), lab = new Paint(Paint.ANTI_ALIAS_FLAG);

    /** Bod (vychod, sever v m od stredu) -> {lat, lon}. */
    private double[] en2ll(double e, double n) {
        double N = 256 * Math.pow(2, z), wx = wcx + e * k, wy = wcy - n * k;
        double m = Math.PI - 2 * Math.PI * wy / N;
        return new double[] { Math.toDegrees(Math.atan(Math.sinh(m))), wx / N * 360 - 180 };
    }

    /** Nazvy mest, obci a casti: podle zoomu, bez prekryvani, vetsi mista maji prednost; ve 3D jen to, co neni za kopcem. */
    private void drawPlaces(Canvas c, int W, int H) {
        if (places == null || !placesOn) return;
        double f = Math.pow(2, 20 - z);
        double R = tilt > 1 ? Math.max(W, H) / k * 1.5 : Math.hypot(W, H) / k * 0.6;
        R = Math.min(R, 600000);
        double cwx = wcx * f, cwy = wcy * f, rr = R * k * f;
        List<Places.Place> all = places.in(cwx - rr, cwy - rr, cwx + rr, cwy + rr, z, cwx, cwy);
        if (all.isEmpty()) return;
        List<Places.Place> vis = new ArrayList<Places.Place>();
        List<float[]> sp = new ArrayList<float[]>();
        java.util.HashSet<String> seen = new java.util.HashSet<String>();
        for (Places.Place pl : all) {
            if (!Places.visible(pl, z)) continue;
            double e = (pl.wx / f - wcx) / k, n = -(pl.wy / f - wcy) / k;
            if (!projT(e, n, 0, pt)) continue;
            if (pt[0] < -60 * d || pt[1] < -20 * d || pt[0] > W + 60 * d || pt[1] > H + 30 * d) continue;
            if (tilt > 1 && hidden(pt[0], pt[1], pt[2])) continue;
            vis.add(pl); sp.add(new float[] { pt[0], pt[1], pt[2] });
        }
        Integer[] ord = new Integer[vis.size()];
        for (int i = 0; i < ord.length; i++) ord[i] = i;
        final List<Places.Place> fv = vis;
        java.util.Arrays.sort(ord, new java.util.Comparator<Integer>() {
            public int compare(Integer a, Integer b) {
                Places.Place x = fv.get(a), y = fv.get(b);
                return x.rank != y.rank ? x.rank - y.rank : y.pop - x.pop;
            }
        });
        List<RectF> used = new ArrayList<RectF>();
        float[] sizes = { 17, 15, 13, 12, 11, 10.5f };
        int[] cols = { 0xFFFFFFFF, 0xFFFFFFFF, 0xFFF1F3F4, 0xFFE0E0E0, 0xFFD6D6D6, 0xFFCFCFCF };
        int drawn2 = 0;
        for (Integer oi : ord) {
            Places.Place pl = vis.get(oi);
            if (!seen.add(pl.name + pl.rank)) continue;
            float[] q = sp.get(oi);
            float ts = sizes[pl.rank] * d;
            if (tilt > 1 && pl.rank >= 2) ts *= (float) Math.max(0.75, Math.min(1, 1500 / Math.max(1, q[2]) ));
            lab.setTextSize(ts);
            lab.setTypeface(pl.rank <= 1 ? Typeface.DEFAULT_BOLD : pl.rank == 3 || pl.rank == 5 ? Typeface.create(Typeface.DEFAULT, Typeface.ITALIC) : Typeface.DEFAULT);
            String s = pl.rank == 3 || pl.rank == 5 ? pl.name.toUpperCase(Locale.getDefault()) : pl.name;
            if (pl.rank == 3 || pl.rank == 5) lab.setTextSize(ts * 0.85f);
            float tw = lab.measureText(s), x = q[0] - tw / 2, y = q[1] - 6 * d;
            RectF r = new RectF(x - 3 * d, y - ts, x + tw + 3 * d, y + 4 * d);
            boolean hit = false;
            for (RectF u : used) if (RectF.intersects(u, r)) { hit = true; break; }
            if (hit) continue;
            used.add(r);
            if (pl.rank <= 2) { p.setStyle(Paint.Style.FILL); p.setColor(0xE0000000); c.drawCircle(q[0], q[1], 3.6f * d, p); p.setColor(pl.rank == 0 ? 0xFFFFD54F : Color.WHITE); c.drawCircle(q[0], q[1], 2.4f * d, p); }
            halo.setTextSize(lab.getTextSize()); halo.setTypeface(lab.getTypeface()); halo.setStrokeWidth(3 * d);
            c.drawText(s, x, y, halo);
            lab.setColor(cols[pl.rank]);
            c.drawText(s, x, y, lab);
            if (++drawn2 >= 70) break;
        }
    }

    // ---- trasa
    private RoutePlan route = new RoutePlan();
    private RouteFollower follower;
    private RouteFollower.State navState;
    private boolean routeEdit, navOn, routeBusy, voiceOn = true, doneSaid;
    private int navWho, routeToken, dragWp = -1;
    private boolean dragMoved, longFired;
    private float longX, longY, routeUiH;
    private String routeMsg = "";
    private long lastReroute;
    private double pinLat = Double.NaN, pinLon;
    private String pinText = "";
    private final RectF bRoute = new RectF(), bSearch = new RectF(), bNavStop = new RectF(), bNavVoice = new RectF();
    private final RectF[] rbar = { new RectF(), new RectF(), new RectF(), new RectF(), new RectF(), new RectF(), new RectF(), new RectF() };
    /** Spusteni simulace s trasou a odeslani trasy do modulu (nastavi OperatorActivity). */
    public Runnable onSimulate, onSendRoute;
    private android.speech.tts.TextToSpeech tts;
    private boolean ttsOk;
    private final android.os.Handler ui = new android.os.Handler();

    /** Trasa jako JSON (pro simulaci a modul), null = neni. */
    public String routeJson() { return route.ready() ? route.toJson().toString() : null; }

    /** Start trasy {lat, lon} nebo null. */
    public double[] routeStart() { return route.wps.isEmpty() ? null : new double[] { route.wps.get(0).lat, route.wps.get(0).lon }; }

    private java.io.File routeFile() { return new java.io.File(getContext().getFilesDir(), "route.json"); }

    private void loadRoute() {
        try {
            java.io.File f = routeFile();
            if (!f.exists()) return;
            byte[] b = new byte[(int) f.length()];
            java.io.DataInputStream in = new java.io.DataInputStream(new java.io.FileInputStream(f));
            try { in.readFully(b); } finally { in.close(); }
            route = RoutePlan.fromJson(new JSONObject(new String(b, "UTF-8")));
            routeMsg = route.ready() ? route.summary() : "";
        } catch (Throwable ignored) { route = new RoutePlan(); }
    }

    private void saveRoute() {
        final String js = route.toJson().toString();
        new Thread() { public void run() {
            try {
                java.io.FileOutputStream o = new java.io.FileOutputStream(routeFile());
                try { o.write(js.getBytes("UTF-8")); } finally { o.close(); }
            } catch (Throwable ignored) { }
        } }.start();
    }

    private void toast(String s) { android.widget.Toast.makeText(getContext(), s, android.widget.Toast.LENGTH_LONG).show(); }

    private void clearGeo() { route.steps.clear(); route.setGeometry(new double[0], new double[0], null); route.dur = 0; }

    /** Body trasy se zmenily: vzduchem hned, po silnici za chvili (kdyz uzivatel klepe dalsi body). */
    private void routeChanged() {
        routeToken++;
        if (route.mode == RoutePlan.AIR) {
            if (route.wps.size() >= 2) { route.buildAir(); routeMsg = route.summary(); } else { clearGeo(); routeMsg = hint(); }
            afterRoute(); saveRoute(); invalidate();
            return;
        }
        clearGeo();
        routeMsg = route.wps.size() < 2 ? hint() : "Počítám trasu…";
        ui.removeCallbacks(recompute);
        ui.postDelayed(recompute, 600);
        saveRoute();
        invalidate();
    }

    private String hint() { return route.wps.isEmpty() ? "Klepni na mapu: start trasy" : "Klepni na mapu: další bod (cíl)"; }

    private final Runnable recompute = new Runnable() { public void run() {
        if (route.wps.size() < 2) { routeMsg = hint(); invalidate(); return; }
        final int tok = ++routeToken;
        routeBusy = true; routeMsg = "Počítám trasu…"; invalidate();
        Router.compute(route, osm, new Router.Done() { public void done(final RoutePlan pl, final String err) {
            ui.post(new Runnable() { public void run() {
                if (tok != routeToken) return;
                routeBusy = false;
                if (pl == null) { routeMsg = "Trasu nelze spočítat: " + err; invalidate(); return; }
                route = pl;
                routeMsg = route.summary() + (err != null ? " · " + err : "");
                afterRoute(); saveRoute(); invalidate();
            } });
        } });
    } };

    private void afterRoute() {
        doneSaid = false;
        if (navOn) { follower = new RouteFollower(route); navState = null; }
    }

    /** Odkud trasa zacina: sledovany robot, jinak ja, jinak robot, jinak stred mapy. */
    private double[] startPos() {
        if (follow == FOLLOW_ROBOT && robotFix()) return new double[] { gps.optDouble("lat"), gps.optDouble("lon") };
        if (op != null) return new double[] { op.getLatitude(), op.getLongitude() };
        if (robotFix()) return new double[] { gps.optDouble("lat"), gps.optDouble("lon") };
        return Double.isNaN(cLat) ? null : new double[] { cLat, cLon };
    }

    private double defAlt() { return prefs.getFloat("route.alt", 50); }

    /** Nova trasa z aktualni polohy do bodu. */
    private void routeTo(double lat, double lon, int mode, String name) {
        double[] s = startPos();
        RoutePlan r = new RoutePlan();
        r.mode = mode;
        r.profile = prefs.getString("route.profile", "car");
        r.cruise = mode == RoutePlan.AIR ? prefs.getFloat("route.cruise", 8) : 8;
        if (s != null) r.wps.add(new RoutePlan.Wp(s[0], s[1], defAlt()));
        RoutePlan.Wp w = new RoutePlan.Wp(lat, lon, defAlt());
        if (name != null) w.name = name;
        r.wps.add(w);
        route = r;
        stopNav();
        routeEdit = true;
        routeChanged();
    }

    private void addWp(double lat, double lon, String name) {
        if (route.wps.isEmpty()) {
            route.profile = prefs.getString("route.profile", route.profile);
            route.cruise = route.mode == RoutePlan.AIR ? prefs.getFloat("route.cruise", 8) : route.cruise;
        }
        RoutePlan.Wp w = new RoutePlan.Wp(lat, lon, route.wps.isEmpty() ? defAlt() : route.wps.get(route.wps.size() - 1).alt);
        if (name != null) w.name = name;
        route.wps.add(w);
        routeChanged();
    }

    /** Bod trasy na obrazovce (vzduchem ve vysce). */
    private boolean wpScreen(RoutePlan.Wp w, double[] en, float[] out) {
        ll2en(w.lat, w.lon, en);
        return projT(en[0], en[1], route.mode == RoutePlan.AIR && tilt > 1 ? w.alt : 0.4, out);
    }

    private int nearWp(float x, float y) {
        double[] en = new double[2];
        float[] q = new float[3];
        int best = -1; double bd = 24 * d;
        for (int i = 0; i < route.wps.size(); i++) {
            if (!wpScreen(route.wps.get(i), en, q)) continue;
            double dd = Math.hypot(q[0] - x, q[1] - y);
            if (dd < bd) { bd = dd; best = i; }
        }
        return best;
    }

    // ---- kresleni trasy
    private void drawRoute(Canvas c) {
        if (route.wps.isEmpty() && Double.isNaN(pinLat)) return;
        boolean air = route.mode == RoutePlan.AIR, in3d = tilt > 1;
        double[] en = new double[2];
        float w = 5 * d;
        p.setStrokeJoin(Paint.Join.ROUND); p.setStrokeCap(Paint.Cap.ROUND);
        if (route.ready()) {
            double split = navOn && navState != null ? navState.along : -1;
            Path done = new GPath(), todo = new GPath(), shadow = new GPath();
            boolean penD = false, penT = false, penS = false;
            float lx = 0, ly = 0; boolean have = false;
            int n = route.gLat.length;
            for (int i = 0; i < n; i++) {
                int sub = 1;
                if (i > 0 && terrOn) sub = (int) Math.max(1, Math.min(20, Math.ceil((route.gCum[i] - route.gCum[i - 1]) / 40)));
                for (int j = (i == 0 ? sub : 1); j <= sub; j++) {
                    double t = j / (double) sub;
                    double la = i == 0 ? route.gLat[0] : route.gLat[i - 1] + t * (route.gLat[i] - route.gLat[i - 1]);
                    double lo = i == 0 ? route.gLon[0] : route.gLon[i - 1] + t * (route.gLon[i] - route.gLon[i - 1]);
                    double al = i == 0 ? route.gAlt[0] : route.gAlt[i - 1] + t * (route.gAlt[i] - route.gAlt[i - 1]);
                    double s = i == 0 ? 0 : route.gCum[i - 1] + t * (route.gCum[i] - route.gCum[i - 1]);
                    ll2en(la, lo, en);
                    if (air && in3d) {
                        if (projT(en[0], en[1], 0.3, pt)) { if (!penS) shadow.moveTo(pt[0], pt[1]); else shadow.lineTo(pt[0], pt[1]); penS = true; } else penS = false;
                    }
                    if (!projT(en[0], en[1], air && in3d && !Double.isNaN(al) ? al : 0.5, pt)) { penD = penT = false; have = false; continue; }
                    boolean isDone = split >= 0 && s < split;
                    if (isDone) { if (!penD) done.moveTo(pt[0], pt[1]); else done.lineTo(pt[0], pt[1]); penD = true; penT = false; }
                    else {
                        if (!penT) { if (have && penD) todo.moveTo(lx, ly); else todo.moveTo(pt[0], pt[1]); if (have && penD) todo.lineTo(pt[0], pt[1]); }
                        else todo.lineTo(pt[0], pt[1]);
                        penT = true; penD = false;
                    }
                    lx = pt[0]; ly = pt[1]; have = true;
                }
            }
            p.setStyle(Paint.Style.STROKE);
            if (air && in3d) {
                p.setColor(0x88FFFFFF); p.setStrokeWidth(1.5f * d); p.setPathEffect(new DashPathEffect(new float[] { 6 * d, 6 * d }, 0));
                c.drawPath(shadow, p); p.setPathEffect(null);
            }
            p.setColor(0xA0000000); p.setStrokeWidth(w + 3 * d); c.drawPath(todo, p); c.drawPath(done, p);
            p.setColor(0xFF9E9E9E); p.setStrokeWidth(w); c.drawPath(done, p);
            p.setColor(air ? 0xFF00E5FF : 0xFF7C4DFF); c.drawPath(todo, p);
            if (navOn) for (RoutePlan.Step st : route.steps) {          // mista pokynu
                if (st.icon == RoutePlan.I_DEPART || split >= 0 && st.at < split) continue;
                ll2en(st.lat, st.lon, en);
                if (!projT(en[0], en[1], 0.5, pt)) continue;
                p.setStyle(Paint.Style.FILL); p.setColor(Color.WHITE); c.drawCircle(pt[0], pt[1], 3.5f * d, p);
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xFF4A148C); c.drawCircle(pt[0], pt[1], 3.5f * d, p);
            }
        } else if (route.wps.size() >= 2) {                                // nahled pred vypoctem
            Path pv = new GPath(); boolean pen = false;
            for (RoutePlan.Wp q : route.wps) {
                ll2en(q.lat, q.lon, en);
                if (!projT(en[0], en[1], 0.5, pt)) { pen = false; continue; }
                if (!pen) pv.moveTo(pt[0], pt[1]); else pv.lineTo(pt[0], pt[1]);
                pen = true;
            }
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(3 * d); p.setColor(0xCCB0BEC5);
            p.setPathEffect(new DashPathEffect(new float[] { 10 * d, 7 * d }, 0)); c.drawPath(pv, p); p.setPathEffect(null);
        }
        p.setStrokeCap(Paint.Cap.BUTT);
        // body trasy
        txt.setTextSize(11 * d);
        float[] g0 = new float[3];
        for (int i = 0; i < route.wps.size(); i++) {
            RoutePlan.Wp q = route.wps.get(i);
            if (!wpScreen(q, en, pt)) continue;
            if (air && in3d && projT(en[0], en[1], 0, g0)) {               // sloupek k zemi
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xCC00E5FF); c.drawLine(g0[0], g0[1], pt[0], pt[1], p);
                p.setStyle(Paint.Style.FILL); c.drawCircle(g0[0], g0[1], 2.5f * d, p);
            }
            int col = i == 0 ? 0xFF43A047 : i == route.wps.size() - 1 ? 0xFFE53935 : air ? 0xFF00ACC1 : 0xFF7C4DFF;
            float r = (i == dragWp ? 14 : 10.5f) * d;
            p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawCircle(pt[0], pt[1], r, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(Color.WHITE); c.drawCircle(pt[0], pt[1], r, p);
            String s = String.valueOf(i + 1);
            c.drawText(s, pt[0] - txt.measureText(s) / 2, pt[1] + 4 * d, txt);
            String info = (air ? String.format(Locale.US, "%.0f m", q.alt) : "") + (q.name.length() > 0 ? (air ? " · " : "") + q.name : "");
            if (info.length() > 0 && (routeEdit || i == route.wps.size() - 1)) {
                float tw = txt.measureText(info);
                c.drawRect(pt[0] + r + 2 * d, pt[1] - 9 * d, pt[0] + r + 6 * d + tw, pt[1] + 6 * d, bg);
                c.drawText(info, pt[0] + r + 4 * d, pt[1] + 3 * d, txt);
            }
        }
        // spendlik nalezene adresy
        if (!Double.isNaN(pinLat)) {
            ll2en(pinLat, pinLon, en);
            if (projT(en[0], en[1], 0, pt)) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2.5f * d); p.setColor(0xFFFF6D00); c.drawLine(pt[0], pt[1], pt[0], pt[1] - 22 * d, p);
                p.setStyle(Paint.Style.FILL); c.drawCircle(pt[0], pt[1] - 26 * d, 7 * d, p);
                p.setColor(Color.WHITE); c.drawCircle(pt[0], pt[1] - 26 * d, 2.5f * d, p);
                if (pinText.length() > 0) {
                    float tw = txt.measureText(pinText);
                    c.drawRect(pt[0] + 10 * d, pt[1] - 36 * d, pt[0] + 14 * d + tw, pt[1] - 20 * d, bg);
                    c.drawText(pinText, pt[0] + 12 * d, pt[1] - 24 * d, txt);
                }
            }
        }
        txt.setTextSize(12 * d);
    }

    // ---- navigace
    private void initTts() {
        if (tts != null) return;
        try {
            tts = new android.speech.tts.TextToSpeech(getContext(), new android.speech.tts.TextToSpeech.OnInitListener() {
                public void onInit(int st) {
                    if (st != android.speech.tts.TextToSpeech.SUCCESS || tts == null) return;
                    int r = tts.setLanguage(new Locale("cs", "CZ"));
                    ttsOk = r >= 0;
                    if (!ttsOk) ui.post(new Runnable() { public void run() { toast("Hlasová navigace: čeština v telefonu chybí (Nastavení › Převod textu na řeč)"); } });
                }
            });
        } catch (Throwable t) { tts = null; }
    }

    private void say(String s) {
        if (tts == null || !ttsOk || !voiceOn) return;
        try { tts.speak(s, android.speech.tts.TextToSpeech.QUEUE_FLUSH, null); } catch (Throwable ignored) { }
    }

    private void startNav(int who) {
        if (!route.ready()) { toast("Nejdřív zadej trasu (aspoň 2 body)"); return; }
        navWho = who; navOn = true; routeEdit = false; doneSaid = false;
        for (RoutePlan.Step s : route.steps) s.saidFar = s.saidNear = false;
        follower = new RouteFollower(route); navState = null;
        follow = who == 0 ? FOLLOW_OPERATOR : FOLLOW_ROBOT; offE = offN = 0; yawManual = false;
        initTts();
        ui.postDelayed(new Runnable() { public void run() { say("Navigace. " + route.summary().split(" · ")[0].replace(".", ",") + " do cíle."); } }, 800);
        invalidate();
    }

    private void stopNav() { navOn = false; follower = null; navState = null; }

    /** Poloha navigovaneho: {lat, lon, rychlost m/s} nebo null. */
    private double[] navPos() {
        if (navWho == 0) {
            if (op == null) return null;
            double[] f = opKf != null ? opKf.get(SystemClock.uptimeMillis()) : null;
            return new double[] { op.getLatitude(), op.getLongitude(), f != null ? f[5] : op.hasSpeed() ? op.getSpeed() : 0 };
        }
        if (!robotFix()) return null;
        return new double[] { gps.optDouble("lat"), gps.optDouble("lon"), gps.optDouble("kmh", 0) / 3.6 };
    }

    private void navTick() {
        if (!navOn || follower == null) return;
        double[] ps = navPos();
        if (ps == null) { navState = null; return; }
        long now = SystemClock.uptimeMillis();
        double la = route.mode == RoutePlan.AIR ? 30 : Math.max(10, ps[2] * 3);
        RouteFollower.State s = follower.update(ps[0], ps[1], ps[2], la, now);
        navState = s;
        if (s.off && route.mode == RoutePlan.ROAD && !routeBusy && now - lastReroute > 15000) { lastReroute = now; reroute(ps); }
        voice(s);
    }

    /** Mimo trasu: nova trasa z aktualni polohy pres zbyvajici body. */
    private void reroute(double[] ps) {
        RoutePlan r = route.copyInput();
        r.wps.clear();
        r.wps.add(new RoutePlan.Wp(ps[0], ps[1], defAlt()));
        double along = navState != null ? navState.along : 0;
        for (int i = 1; i < route.wps.size(); i++) if (i >= route.wpAt.length || route.wpAt[i] > along + 10) r.wps.add(route.wps.get(i));
        if (r.wps.size() < 2) return;
        say("Přepočítávám trasu");
        route.wps.clear(); route.wps.addAll(r.wps);
        routeToken++;
        recompute.run();
    }

    private static String lower1(String s) { return s.length() == 0 ? s : Character.toLowerCase(s.charAt(0)) + s.substring(1); }

    private void voice(RouteFollower.State s) {
        if (s.done) { if (!doneSaid) { doneSaid = true; say("Jste v cíli"); } return; }
        if (s.step < 0 || s.step >= route.steps.size()) return;
        RoutePlan.Step st = route.steps.get(s.step);
        boolean car = route.mode == RoutePlan.ROAD && "car".equals(route.profile);
        double far = route.mode == RoutePlan.AIR ? 120 : car ? 300 : 60, near = route.mode == RoutePlan.AIR ? 25 : car ? 50 : 15;
        if (s.toStep < near && !st.saidNear) { st.saidNear = st.saidFar = true; say(st.text); }
        else if (s.toStep < far && s.toStep > near * 2 && !st.saidFar) { st.saidFar = true; say("Za " + RouteFollower.distText(s.toStep) + " " + lower1(st.text)); }
    }

    /** Ikona manevru (sipka) v kruhu. */
    private void maneuver(Canvas c, float cx, float cy, float r, int icon) {
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(r * 0.17f); p.setColor(Color.WHITE);
        p.setStrokeCap(Paint.Cap.ROUND); p.setStrokeJoin(Paint.Join.ROUND);
        float L = r * 0.62f;
        if (icon == RoutePlan.I_ARRIVE) {
            c.drawLine(cx - L * 0.5f, cy + L, cx - L * 0.5f, cy - L, p);
            Path fl = new Path(); fl.moveTo(cx - L * 0.5f, cy - L); fl.lineTo(cx + L * 0.8f, cy - L * 0.55f); fl.lineTo(cx - L * 0.5f, cy - L * 0.1f);
            p.setStyle(Paint.Style.FILL); c.drawPath(fl, p);
        } else if (icon == RoutePlan.I_WAYPOINT) {
            c.drawCircle(cx, cy, L * 0.7f, p); p.setStyle(Paint.Style.FILL); c.drawCircle(cx, cy, L * 0.25f, p);
        } else if (icon == RoutePlan.I_ROUND) {
            c.drawCircle(cx, cy + L * 0.15f, L * 0.45f, p);
            c.drawLine(cx, cy + L, cx, cy + L * 0.6f, p);
            arrow(c, cx + L * 0.32f, cy - L * 0.17f, 45, L * 0.75f);
        } else if (icon == RoutePlan.I_UTURN) {
            c.drawLine(cx + L * 0.45f, cy + L, cx + L * 0.45f, cy - L * 0.2f, p);
            c.drawArc(new RectF(cx - L * 0.45f, cy - L * 0.65f, cx + L * 0.45f, cy + L * 0.25f), 180, 180, false, p);
            arrow(c, cx - L * 0.45f, cy - L * 0.2f, 180, L * 0.8f);
        } else {
            int a = Math.abs(icon);
            double ang = (icon < 0 ? -1 : 1) * (a == RoutePlan.I_SLIGHT ? 40 : a == RoutePlan.I_TURN ? 90 : a == RoutePlan.I_SHARP ? 135 : 0);
            if (icon == RoutePlan.I_DEPART) ang = 0;
            c.drawLine(cx, cy + L, cx, cy, p);
            arrow(c, cx, cy, ang, L);
        }
        p.setStrokeCap(Paint.Cap.BUTT);
    }

    /** Usecka z (x,y) ve smeru ang (0 = nahoru, + vpravo) delky len se sipkou na konci. */
    private void arrow(Canvas c, float x, float y, double ang, float len) {
        double a = Math.toRadians(ang);
        float tx = (float) (x + Math.sin(a) * len), ty = (float) (y - Math.cos(a) * len);
        p.setStyle(Paint.Style.STROKE);
        c.drawLine(x, y, tx, ty, p);
        float hl = len * 0.45f;
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            double b = a + Math.PI + sgn * 0.6;
            c.drawLine(tx, ty, (float) (tx + Math.sin(b) * hl), (float) (ty - Math.cos(b) * hl), p);
        }
    }

    private String fit(String s, Paint pp, float w) {
        if (pp.measureText(s) <= w) return s;
        while (s.length() > 3 && pp.measureText(s + "…") > w) s = s.substring(0, s.length() - 1);
        return s + "…";
    }

    /** Tlacitka trasy/adresy (sloupec vpravo), lista editace trasy dole, navigacni panel. */
    private void drawRouteUi(Canvas c, int W, int H, float top, float bw, float gap, float right) {
        int rows = tilt > 1 ? 2 : 1;
        float y1 = top + rows * (bw + gap);
        bRoute.set(right - bw, y1, right, y1 + bw);
        bSearch.set(right - bw, y1 + bw + gap, right, y1 + 2 * bw + gap);
        txt.setTextSize(12 * d);
        if (routeEdit) { p.setStyle(Paint.Style.FILL); p.setColor(0xCC4527A0); c.drawRoundRect(bRoute, 8 * d, 8 * d, p); }
        drawBtn(c, bRoute, "TRS");
        drawBtn(c, bSearch, "ADR");
        routeUiH = 0;
        for (RectF r : rbar) r.setEmpty();
        bNavStop.setEmpty(); bNavVoice.setEmpty();
        if (navOn) { drawNavBanner(c, W, H); return; }
        if (!routeEdit) return;
        float bh = 40 * d, g2 = 5 * d, x0 = leftInset + 8 * d, avail = W - x0 - 8 * d;
        float bww = Math.min(92 * d, (avail - g2 * 7) / 8), yb = H - bh - 8 * d;
        boolean air = route.mode == RoutePlan.AIR;
        String[] labels = { air ? "VZDUCH" : "SILNICE", air ? "VÝŠKA" : "car".equals(route.profile) ? "AUTO" : "bike".equals(route.profile) ? "KOLO" : "PĚŠKY",
                "ZPĚT", "SMAZAT", "NAVIG", "SIM", "MODUL", "HOTOVO" };
        txt.setTextSize(Math.min(12 * d, bww / 6.2f));
        for (int i = 0; i < 8; i++) {
            rbar[i].set(x0 + i * (bww + g2), yb, x0 + i * (bww + g2) + bww, yb + bh);
            if (i == 0) { p.setStyle(Paint.Style.FILL); p.setColor(air ? 0xCC00838F : 0xCC4527A0); c.drawRoundRect(rbar[i], 8 * d, 8 * d, p); }
            drawBtn(c, rbar[i], labels[i]);
        }
        txt.setTextSize(12 * d);
        String msg = routeMsg.length() > 0 ? routeMsg : hint();
        if (route.wps.size() > 0 && !routeBusy && route.ready()) msg += "  ·  bod přetáhni, klepnutím uprav";
        msg = fit(msg, txt, avail - 12 * d);
        float tw = txt.measureText(msg), my = yb - 8 * d;
        c.drawRect(x0, my - 16 * d, x0 + tw + 12 * d, my + 5 * d, bg);
        c.drawText(msg, x0 + 6 * d, my, txt);
        routeUiH = bh + 8 * d + 26 * d;
    }

    private void drawNavBanner(Canvas c, int W, int H) {
        float bw2 = Math.min(W - leftInset - 16 * d, 600 * d), bh2 = 78 * d;
        float x0 = leftInset + 8 * d + (W - leftInset - 16 * d - bw2) / 2, y0 = H - bh2 - 10 * d;
        RectF r = new RectF(x0, y0, x0 + bw2, y0 + bh2);
        p.setStyle(Paint.Style.FILL); p.setColor(0xE6101820); c.drawRoundRect(r, 12 * d, 12 * d, p);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(route.mode == RoutePlan.AIR ? 0xFF00E5FF : 0xFF7C4DFF); c.drawRoundRect(r, 12 * d, 12 * d, p);
        RouteFollower.State s = navState;
        float icx = x0 + 40 * d, icy = y0 + bh2 / 2;
        int icon = s == null ? RoutePlan.I_WAYPOINT : s.done ? RoutePlan.I_ARRIVE : s.step >= 0 && s.step < route.steps.size() ? route.steps.get(s.step).icon : RoutePlan.I_STRAIGHT;
        p.setStyle(Paint.Style.FILL); p.setColor(s != null && s.off ? 0xFFE65100 : s != null && s.done ? 0xFF2E7D32 : 0xFF1565C0);
        c.drawCircle(icx, icy, 30 * d, p);
        maneuver(c, icx, icy, 30 * d, icon);
        // tlacitka vpravo
        bNavStop.set(x0 + bw2 - 66 * d, y0 + bh2 - 34 * d, x0 + bw2 - 8 * d, y0 + bh2 - 6 * d);
        bNavVoice.set(x0 + bw2 - 130 * d, y0 + bh2 - 34 * d, x0 + bw2 - 72 * d, y0 + bh2 - 6 * d);
        txt.setTextSize(11 * d);
        drawBtn(c, bNavStop, "STOP"); drawBtn(c, bNavVoice, voiceOn ? "HLAS" : "TICHO");
        float tx = x0 + 80 * d, tw = bw2 - 80 * d - 140 * d;
        String big, small, right1;
        if (s == null) { big = "Čekám na polohu"; small = navWho == 0 ? "GPS tohoto telefonu" : "GPS robota"; right1 = route.summary().split(" · ")[0]; }
        else if (s.done) { big = "V cíli"; small = route.wps.get(route.wps.size() - 1).name; right1 = ""; }
        else {
            RoutePlan.Step st = s.step >= 0 && s.step < route.steps.size() ? route.steps.get(s.step) : null;
            big = RouteFollower.distText(s.toStep);
            small = s.off ? (route.mode == RoutePlan.ROAD ? (routeBusy ? "Mimo trasu – přepočítávám…" : "Mimo trasu – vraťte se na trasu") : String.format(Locale.US, "Mimo trasu %.0f m – vraťte se", Math.abs(s.xtrack)))
                    : st != null ? st.text : "";
            if (route.mode == RoutePlan.AIR && !Double.isNaN(s.aimAlt)) small += String.format(Locale.US, " · výška %.0f m", s.aimAlt);
            long eta = Math.round(s.eta);
            java.util.Calendar cal = java.util.Calendar.getInstance(); cal.add(java.util.Calendar.SECOND, (int) eta);
            right1 = RouteFollower.distText(s.remain) + " · " + (eta >= 3600 ? eta / 3600 + " h " + (eta % 3600) / 60 + " min" : Math.max(1, Math.round(eta / 60.0)) + " min")
                    + String.format(Locale.US, " · %02d:%02d", cal.get(java.util.Calendar.HOUR_OF_DAY), cal.get(java.util.Calendar.MINUTE));
        }
        txt.setTextSize(22 * d); txt.setTypeface(Typeface.DEFAULT_BOLD);
        c.drawText(fit(big, txt, tw + 60 * d), tx, y0 + 32 * d, txt);
        txt.setTypeface(cz.maros.phonemodule.compat.Look.medium()); txt.setTextSize(13 * d);
        c.drawText(fit(small, txt, bw2 - 90 * d), tx, y0 + 54 * d, txt);
        txt.setTextSize(11 * d);
        if (right1.length() > 0) c.drawText(fit(right1, txt, bw2 - 160 * d), tx, y0 + 70 * d, txt);
        String who = navWho == 0 ? "JÁ" : "ROBOT";
        c.drawText(who, x0 + bw2 - 8 * d - txt.measureText(who), y0 + 18 * d, txt);
        txt.setTextSize(12 * d);
        routeUiH = bh2 + 14 * d;
    }

    /** Dotyk na tlacitka trasy; true = zpracovano. */
    private boolean routeButtons(float x, float y) {
        if (bRoute.contains(x, y)) {
            if (navOn) { toast("Navigace běží – STOP ji ukončí"); return true; }
            routeEdit = !routeEdit;
            if (routeEdit && route.wps.isEmpty()) routeMsg = hint();
            invalidate(); return true;
        }
        if (bSearch.contains(x, y)) { searchDialog(); return true; }
        if (bNavStop.contains(x, y)) { stopNav(); say("Navigace ukončena"); invalidate(); return true; }
        if (bNavVoice.contains(x, y)) { voiceOn = !voiceOn; if (voiceOn) initTts(); invalidate(); return true; }
        for (int i = 0; i < rbar.length; i++) if (rbar[i].contains(x, y)) { routeBar(i); return true; }
        return false;
    }

    private void routeBar(int i) {
        switch (i) {
            case 0:   // vzduch / silnice
                route.mode = route.mode == RoutePlan.AIR ? RoutePlan.ROAD : RoutePlan.AIR;
                if (route.mode == RoutePlan.AIR) route.cruise = prefs.getFloat("route.cruise", 8);
                routeChanged(); break;
            case 1:
                if (route.mode == RoutePlan.AIR) airDialog();
                else {
                    route.profile = "car".equals(route.profile) ? "bike" : "bike".equals(route.profile) ? "foot" : "car";
                    prefs.edit().putString("route.profile", route.profile).commit();
                    routeChanged();
                }
                break;
            case 2: if (!route.wps.isEmpty()) { route.wps.remove(route.wps.size() - 1); routeChanged(); } break;
            case 3:
                if (route.wps.isEmpty()) break;
                new android.app.AlertDialog.Builder(getContext()).setTitle("Smazat celou trasu?")
                        .setPositiveButton("Smazat", new android.content.DialogInterface.OnClickListener() {
                            public void onClick(android.content.DialogInterface dd, int w) { int m = route.mode; String pf = route.profile; route = new RoutePlan(); route.mode = m; route.profile = pf; routeChanged(); }
                        }).setNegativeButton("Zrušit", null).show();
                break;
            case 4: navDialog(); break;
            case 5:
                if (!route.ready()) { toast("Nejdřív zadej trasu"); break; }
                if (onSimulate != null) onSimulate.run();
                break;
            case 6:
                if (!route.ready()) { toast("Nejdřív zadej trasu"); break; }
                if (onSendRoute != null) onSendRoute.run(); else toast("Modul není připojen");
                break;
            case 7: routeEdit = false; break;
        }
        invalidate();
    }

    private void navDialog() {
        if (!route.ready()) { toast(routeBusy ? "Trasa se ještě počítá" : "Nejdřív zadej trasu (aspoň 2 body)"); return; }
        final boolean rf = robotFix(), me = op != null;
        new android.app.AlertDialog.Builder(getContext()).setTitle("Navigovat – kdo jede / letí?")
                .setItems(new String[] { "Já (tento telefon)" + (me ? "" : " – čekám na GPS"), "Robot / dron (GPS modulu)" + (rf ? "" : " – bez GPS fixu") },
                        new android.content.DialogInterface.OnClickListener() {
                            public void onClick(android.content.DialogInterface dd, int w) { startNav(w); }
                        }).show();
    }

    private android.widget.EditText numField(android.widget.LinearLayout l, String label, double v) {
        android.widget.TextView t = new android.widget.TextView(getContext());
        t.setText(label);
        l.addView(t);
        android.widget.EditText e = new android.widget.EditText(getContext());
        e.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL);
        e.setText(String.format(Locale.US, "%.0f", v));
        l.addView(e);
        return e;
    }

    private static double num(android.widget.EditText e, double def) {
        try { return Double.parseDouble(e.getText().toString().trim().replace(',', '.')); } catch (Exception x) { return def; }
    }

    /** Vyska a rychlost letu (trasa vzduchem). */
    private void airDialog() {
        android.widget.LinearLayout l = new android.widget.LinearLayout(getContext());
        l.setOrientation(android.widget.LinearLayout.VERTICAL);
        int pd = (int) (16 * d); l.setPadding(pd, pd / 2, pd, 0);
        final android.widget.EditText ea = numField(l, "Výška nad terénem [m] (nové body)", defAlt());
        final android.widget.CheckBox all = new android.widget.CheckBox(getContext());
        all.setText("Použít i na všechny body trasy");
        l.addView(all);
        final android.widget.EditText ev = numField(l, "Cestovní rychlost [km/h]", route.cruise * 3.6);
        new android.app.AlertDialog.Builder(getContext()).setTitle("Let po trase").setView(l)
                .setPositiveButton("OK", new android.content.DialogInterface.OnClickListener() {
                    public void onClick(android.content.DialogInterface dd, int w) {
                        double a = Math.max(2, Math.min(5000, num(ea, defAlt()))), v = Math.max(1, Math.min(900, num(ev, route.cruise * 3.6))) / 3.6;
                        route.cruise = v;
                        prefs.edit().putFloat("route.alt", (float) a).putFloat("route.cruise", (float) v).commit();
                        if (all.isChecked()) for (RoutePlan.Wp q : route.wps) q.alt = a;
                        routeChanged();
                    }
                }).setNegativeButton("Zrušit", null).show();
    }

    /** Klepnuti na bod trasy. */
    private void wpDialog(final int i) {
        if (i < 0 || i >= route.wps.size()) return;
        final RoutePlan.Wp q = route.wps.get(i);
        final boolean air = route.mode == RoutePlan.AIR;
        String[] items = air ? new String[] { String.format(Locale.US, "Výška nad terénem (%.0f m)…", q.alt), "Smazat bod", "Adresa bodu", "Vložit bod před" }
                : new String[] { "Smazat bod", "Adresa bodu", "Vložit bod před" };
        new android.app.AlertDialog.Builder(getContext()).setTitle("Bod " + (i + 1) + (q.name.length() > 0 ? " – " + q.name : ""))
                .setItems(cz.maros.phonemodule.compat.Look.items(items), new android.content.DialogInterface.OnClickListener() {
                    public void onClick(android.content.DialogInterface dd, int w) {
                        int k2 = air ? w : w + 1;
                        if (k2 == 0) {
                            android.widget.LinearLayout l = new android.widget.LinearLayout(getContext());
                            l.setOrientation(android.widget.LinearLayout.VERTICAL);
                            int pd = (int) (16 * d); l.setPadding(pd, pd / 2, pd, 0);
                            final android.widget.EditText ea = numField(l, "Výška nad terénem [m]", q.alt);
                            new android.app.AlertDialog.Builder(getContext()).setTitle("Bod " + (i + 1)).setView(l)
                                    .setPositiveButton("OK", new android.content.DialogInterface.OnClickListener() {
                                        public void onClick(android.content.DialogInterface d2, int w2) { q.alt = Math.max(2, Math.min(5000, num(ea, q.alt))); routeChanged(); }
                                    }).setNegativeButton("Zrušit", null).show();
                        } else if (k2 == 1) { route.wps.remove(i); routeChanged(); }
                        else if (k2 == 2) addressOf(q.lat, q.lon, false);
                        else if (k2 == 3 && i > 0) {
                            RoutePlan.Wp a = route.wps.get(i - 1);
                            route.wps.add(i, new RoutePlan.Wp((a.lat + q.lat) / 2, (a.lon + q.lon) / 2, (a.alt + q.alt) / 2));
                            routeChanged();
                        }
                    }
                }).show();
    }

    /** Pevna poloha RTK zakladny vybrana na mape (msl = teren [m n. m.] nebo NaN). */
    public interface BaseFix { void fix(double lat, double lon, double msl); }
    public volatile BaseFix baseFix;
    public double[] basePos() { return basePos; }

    /** Dlouhe podrzeni na mape. */
    private final Runnable longPress = new Runnable() { public void run() {
        if (moved || !dragging || twoFinger || !geo) return;
        longFired = true; moved = true;
        double[] g = unproj(longX, longY);
        if (g == null) return;
        final double[] ll = en2ll(g[0], g[1]);
        final double longE = g[0], longN = g[1];
        pinLat = ll[0]; pinLon = ll[1]; pinText = "";
        invalidate();
        new android.app.AlertDialog.Builder(getContext()).setTitle(String.format(Locale.US, "%.5f, %.5f", ll[0], ll[1]))
                .setItems(new String[] { "Adresa tohoto místa", "Trasa sem po silnici", "Let sem vzduchem (dron)", "Přidat jako bod trasy", "Zrušit značku", "Tady stojí anténa RTK základny" },
                        new android.content.DialogInterface.OnClickListener() {
                            public void onClick(android.content.DialogInterface dd, int w) {
                                if (w == 0) addressOf(ll[0], ll[1], true);
                                else if (w == 1) routeTo(ll[0], ll[1], RoutePlan.ROAD, null);
                                else if (w == 2) routeTo(ll[0], ll[1], RoutePlan.AIR, null);
                                else if (w == 3) { routeEdit = true; addWp(ll[0], ll[1], null); }
                                else if (w == 5) { double hm = demAt(longE, longN); if (baseFix != null) baseFix.fix(ll[0], ll[1], hm); }
                                else pinLat = Double.NaN;
                                invalidate();
                            }
                        }).show();
    } };

    /** Adresa mista (Nominatim) a co s nim. */
    private void addressOf(final double lat, final double lon, final boolean actions) {
        toast("Hledám adresu…");
        Router.reverse(lat, lon, new Router.Found() { public void found(final List<Router.Place> l, final String err) {
            ui.post(new Runnable() { public void run() {
                if (l.isEmpty()) { toast(err != null ? err : "Adresa nenalezena"); return; }
                Router.Place pl = l.get(0);
                pinLat = lat; pinLon = lon; pinText = pl.name;
                invalidate();
                if (actions) placeActions(pl);
                else new android.app.AlertDialog.Builder(getContext()).setTitle(pl.name).setMessage(pl.detail + String.format(Locale.US, "\n%.6f, %.6f", lat, lon))
                        .setPositiveButton("OK", null).show();
            } });
        } });
    }

    private void placeActions(final Router.Place pl) {
        new android.app.AlertDialog.Builder(getContext()).setTitle(pl.name + (pl.detail.length() > 0 ? "\n" + pl.detail : ""))
                .setItems(new String[] { "Trasa sem po silnici", "Let sem vzduchem (dron)", "Přidat do trasy", "Jen ukázat" },
                        new android.content.DialogInterface.OnClickListener() {
                            public void onClick(android.content.DialogInterface dd, int w) {
                                if (w == 0) routeTo(pl.lat, pl.lon, RoutePlan.ROAD, pl.name);
                                else if (w == 1) routeTo(pl.lat, pl.lon, RoutePlan.AIR, pl.name);
                                else if (w == 2) { routeEdit = true; addWp(pl.lat, pl.lon, pl.name); }
                                invalidate();
                            }
                        }).show();
    }

    /** Hledani adresy nebo mista. */
    private void searchDialog() {
        final android.widget.EditText e = new android.widget.EditText(getContext());
        e.setHint("Ulice č.p., obec / místo");
        e.setSingleLine(true);
        e.setText(prefs.getString("route.lastSearch", ""));
        e.selectAll();
        new android.app.AlertDialog.Builder(getContext()).setTitle("Najít adresu").setView(cz.maros.phonemodule.compat.Look.pad(e))
                .setPositiveButton("Hledat", new android.content.DialogInterface.OnClickListener() {
                    public void onClick(android.content.DialogInterface dd, int w) {
                        final String q = e.getText().toString().trim();
                        if (q.length() < 2) return;
                        prefs.edit().putString("route.lastSearch", q).commit();
                        toast("Hledám „" + q + "“…");
                        Router.search(q, cLat, cLon, new Router.Found() { public void found(final List<Router.Place> l, final String err) {
                            ui.post(new Runnable() { public void run() { results(l, err); } });
                        } });
                    }
                }).setNeutralButton("Smazat značku", new android.content.DialogInterface.OnClickListener() {
                    public void onClick(android.content.DialogInterface dd, int w) { pinLat = Double.NaN; invalidate(); }
                }).setNegativeButton("Zrušit", null).show();
    }

    private void results(final List<Router.Place> l, String err) {
        if (l.isEmpty()) { toast(err != null ? err : "Nic nenalezeno"); return; }
        String[] it = new String[l.size()];
        for (int i = 0; i < it.length; i++) {
            Router.Place pl = l.get(i);
            double dm = Double.isNaN(cLat) ? -1 : dist(cLat, cLon, pl.lat, pl.lon);
            it[i] = pl.name + (pl.detail.length() > 0 ? "\n" + pl.detail : "") + (dm >= 0 ? (dm >= 1000 ? String.format(Locale.US, " · %.0f km", dm / 1000) : String.format(Locale.US, " · %.0f m", dm)) : "");
        }
        new android.app.AlertDialog.Builder(getContext()).setTitle("Nalezeno").setItems(cz.maros.phonemodule.compat.Look.items(it), new android.content.DialogInterface.OnClickListener() {
            public void onClick(android.content.DialogInterface dd, int w) {
                Router.Place pl = l.get(w);
                pinLat = pl.lat; pinLon = pl.lon; pinText = pl.name;
                follow = FREE; cLat = pl.lat; cLon = pl.lon; offE = offN = 0;
                if (z < 16) z = 16;
                invalidate();
                placeActions(pl);
            }
        }).show();
    }
}
