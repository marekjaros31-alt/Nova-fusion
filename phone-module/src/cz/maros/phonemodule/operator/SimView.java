package cz.maros.phonemodule.operator;

import cz.maros.phonemodule.NavCore;
import cz.maros.phonemodule.RouteFollower;
import cz.maros.phonemodule.RoutePlan;

import android.content.Context;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.BitmapShader;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Matrix;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RadialGradient;
import android.graphics.Shader;
import android.graphics.Typeface;
import android.os.SystemClock;
import android.view.MotionEvent;
import android.view.View;

import cz.maros.phonemodule.CompatAccess;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Simulace ve 3D mape: letecka/OSM mapa na vyskovem terenu, OSM budovy a silnice, Slunce, Mesic a skutecny letecky provoz.
 * Rezimy: volna kamera, dron, robot na podvozku, RC auto 1:10, auto, letadlo. Pohled 3. osoby, z kokpitu nebo obeh kolem.
 * Souradnice: metry vychod/sever od startu, vyska = metry nad morem.
 */
public class SimView extends View implements TileCache.Listener {
    public static final int FREE = 0, DRONE = 1, ROBOT = 2, RC = 3, CAR = 4, PLANE = 5;
    /** Dalsi vozidla (za kamerovymi rezimy kvuli ulozenym cislum rezimu). */
    public static final int WALK = 11, BIKE = 12, MOTO = 13, JET = 14, HELI = 15;
    /** Poradi v nabidce: vozidla, pak kamery. */
    public static final int[] MENU = { 0, 11, 1, 2, 3, 16, 17, 12, 13, 4, 5, 14, 15, 6, 7, 8, 9, 10 };
    /** Položky nabídky RC modelů (uvnitř běží jako PLANE / HELI s rcType). */
    public static final int RCPLANE = 16, RCHELI = 17;
    /** Kamerove simulace (bez vozidla): pozorovatel, za letadlem, z letadla na modul/operatora, telefon operatora, kamera modulu. */
    public static final int SPOT = 6, CHASE = 7, AIRVIEW = 8, OPCAM = 9, MODCAM = 10;
    public static final String[] MODE_NAME = { "Volná kamera", "Dron", "Robot (podvozek)", "RC auto 1:10", "Auto", "Letadlo",
            "Pozorovatel 10 m → skutečné letadlo", "Za skutečným letadlem (3. osoba)", "Z letadla na modul / operátora",
            "Telefon operátora (GPS + IMU)", "Kamera vzdáleného modulu", "Chodec (pěšky)", "Jízdní kolo", "Motorka", "Stíhačka (typ F-22)", "Bitevní vrtulník", "RC letadlo", "RC vrtulník" };
    public static final String[] VIEW_NAME = { "3. osoba", "kokpit / FPV", "obíhání" };
    public static boolean camMode(int m) { return m >= SPOT && m <= MODCAM; }
    /** Letadlo (Cessna nebo stihacka). */
    private boolean airplane() { return mode == PLANE || mode == JET; }
    private boolean twoWheel() { return mode == BIKE || mode == MOTO; }
    /** Cil pohledu z letadla: 0 = modul, 1 = operator. */
    public int target;


    // kamera operatora (GPS + orientace tohoto telefonu) a kamera modulu (GPS, IMU, hlava z /api/status modulu)
    public volatile boolean opValid, modValid, opPos;
    public volatile double opLat, opLon, opYaw, opPitch, opRoll, modLat, modLon, modYaw, modPitch, modRoll, modCamH = 0.35;
    public volatile long modAt;
    public volatile String modInfo = "";
    private static final double D2R = Math.PI / 180, G = 9.81;

    private final float d;
    private final SharedPreferences prefs;
    private final TileCache tiles;
    private final DemCache dem;
    private final OsmLayer osm;
    private final TerrainGrid grid;
    private final AirTraffic air;
    private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), txt = new Paint(Paint.ANTI_ALIAS_FLAG), bg = new Paint();
    private final Paint tilePaint = new Paint(Paint.FILTER_BITMAP_FLAG), meshPaint = new Paint(Paint.FILTER_BITMAP_FLAG);
    private final Matrix mx = new Matrix();
    private final Path pth = new Path();

    // start a prevody
    private final double lat0, lon0, ox, oy, k20;
    private double h0 = Double.NaN;               // teren ve startu

    // ovladani (z aktivity)
    public JoystickView joyL, joyR;
    public volatile boolean upHeld, downHeld;
    public boolean aerial = true, roadsOn = true, bldOn = true, terrainOn = true, airOn = true;
    public int mode = DRONE, view = 0;

    // kamera
    private double cx, cy, cz, cyaw, cpitch, croll;
    private double sY, cY, sP, cP, sR, cR, F;
    private int W, H;
    private double orbYaw = 200, orbPitch = 20, orbDist = -1;

    // vozidlo
    private double ve_, vn_, vu_, e, n, u, yaw, pitch, roll, spd, thr, wrate;
    private boolean onGround, crashed;
    // autopilot (kurz + vyska) a automaticky plyn (rychlost); paka vykonu 0..1
    public volatile float lever = 0.6f;
    public boolean apOn, atOn;
    private double apHdg, apAlt, apSpd;
    private boolean roadPending, aimPending;
    private long roadPendingSince;
    private double spotE, spotN;                   // misto pozorovatele (pohled na skutecne letadlo)
    private long crashAt, lastT, msgUntil;
    private String msg = "";
    private float fps;

    public SimView(Context c, double lat, double lon) {
        super(c);
        d = c.getResources().getDisplayMetrics().density;
        prefs = c.getSharedPreferences("operator_map", Context.MODE_PRIVATE);
        SharedMaps.acquire(c, this);
        tiles = SharedMaps.tiles(); dem = SharedMaps.dem(); osm = SharedMaps.osm(); air = SharedMaps.air(); transit = SharedMaps.transit();
        lat0 = lat; lon0 = lon;
        double[] w = OsmLayer.w20(lat, lon);
        ox = w[0]; oy = w[1];
        k20 = 1 / (156543.03392 * Math.cos(lat * D2R) / (1 << 20));
        grid = SharedMaps.grid();
        aerial = prefs.getBoolean("sim.aerial", true); roadsOn = prefs.getBoolean("sim.roads", true); bldOn = prefs.getBoolean("sim.bld", true);
        terrainOn = prefs.getBoolean("sim.terrain", true); airOn = prefs.getBoolean("sim.air", true);
        mode = prefs.getInt("sim.mode", DRONE); view = prefs.getInt("sim.view", 0); target = prefs.getInt("sim.target", 0);
        if (mode < 0 || mode >= MODE_NAME.length) mode = DRONE;
        heli3D = prefs.getBoolean("sim.heli3d", false);
        if (mode == RCPLANE) { setRcType(prefs.getInt("sim.rcPlane", RC_BIXLER)); mode = PLANE; }
        else if (mode == RCHELI) { setRcType(prefs.getInt("sim.rcHeli", RC_TREX450)); mode = HELI; }
        if (view < 0 || view > 2) view = 0;
        if (airOn) air.setEnabled(true);
        transitOn = prefs.getBoolean("transit", true); transitSynth = prefs.getBoolean("sim.transitSynth", true);
        synthN = prefs.getInt("transit.synthN", 8);
        for (int i = 0; i < transit.show.length; i++) transit.show[i] = prefs.getBoolean("transit.t" + i, i != 3);
        transit.url = prefs.getString("transit.url", Transit.STREAMS[0]);
        if (transitOn) transit.setEnabled(true);
        txt.setColor(Color.WHITE); txt.setTextSize(12 * d); txt.setTypeface(Typeface.MONOSPACE); txt.setShadowLayer(2 * d, 0, 0, Color.BLACK);
        bg.setColor(0xAA000000);
        reset(false);
    }

    public void onTile() { postInvalidate(); }
    public void shutdown() { SharedMaps.release(this); }

    public void savePrefs() {
        prefs.edit().putBoolean("sim.aerial", aerial).putBoolean("sim.roads", roadsOn).putBoolean("sim.bld", bldOn).putBoolean("sim.terrain", terrainOn)
                .putBoolean("sim.air", airOn).putInt("sim.mode", rcModel() ? (mode == PLANE ? RCPLANE : RCHELI) : mode).putInt("sim.view", view).putBoolean("sim.heli3d", heli3D).putInt("sim.target", target).commit();
        air.setEnabled(airOn);
    }

    // ------------------------------------------------------------ teren a prevody

    private double wx(double ee) { return ox + ee * k20; }
    private double wy(double nn) { return oy - nn * k20; }

    /** Teren [m n. m.]; dokud data nejsou, vyska startu (nebo 0). */
    public double ground(double ee, double nn) {
        boolean far = Math.abs(ee - cx) + Math.abs(nn - cy) > 8000 && Math.abs(ee - e) + Math.abs(nn - n) > 8000;
        double h;
        dem.peekOnly = far;                                                 // vzdaleny teren: jen co uz je v pameti
        try { h = terrainOn ? dem.heightWorld(wx(ee) / 32, wy(nn) / 32) : Double.NaN; }
        finally { dem.peekOnly = false; }
        if (!Double.isNaN(h)) return h;
        return Double.isNaN(h0) ? 0 : h0;
    }

    // ---- nemovitosti (3D modely uzivatele): kresleni, podlahy pater, steny jako prekazky
    private Props props;
    private final PropRender propRend = new PropRender();

    private List<Props.Prop> propCache = new ArrayList<Props.Prop>();
    private int propVer = -1;

    private List<Props.Prop> propList() {
        Props st = PropertyActivity.store(getContext());
        if (st != props) { props = st; propVer = -1; }                       // po smazani v panelu Data je novy
        if (props.version != propVer) {
            propVer = props.version;
            List<Props.Prop> out = new ArrayList<Props.Prop>();
            for (Props.Prop q : props.all()) if (q.placed() && q.model != null) out.add(q);
            propCache = out;
        }
        return propCache;
    }

    /** Nemovitost a souradnice modelu {x, y, z} bodu (ee, nn, abs. vyska hh), kdyz je v pudorysu; jinak null. */
    private Object[] inProp(double ee, double nn, double hh) {
        for (Props.Prop q : propList()) {
            double[] o = en(q.lat, q.lon);
            double[] m = q.fromEN(ee - o[0], nn - o[1]);
            if (!q.inside(m[0], m[1])) continue;
            double base = ground(o[0], o[1]) + q.alt - q.zGround();
            return new Object[] { q, new double[] { m[0], m[1], hh - base, base } };
        }
        return null;
    }

    /** Podlaha pod bodem: v dome patro pod vyskou hh (tolerance 0,6 m), jinak teren. */
    private double floorAt(double ee, double nn, double hh) {
        double g = ground(ee, nn);
        Object[] ip = inProp(ee, nn, hh);
        if (ip == null) return g;
        Props.Prop q = (Props.Prop) ip[0];
        double[] m = (double[]) ip[1];
        if (q.model.storeys.isEmpty()) return g;
        double best = Double.NaN;
        for (PropModel.Storey st : q.model.storeys) if (st.z <= m[2] + 0.6 && (Double.isNaN(best) || st.z > best)) best = st.z;
        return Double.isNaN(best) ? g : Math.max(g - 5, m[3] + best);
    }

    /** Stena modelu v ceste (prekazkova mrizka patra) nebo strop (mimo schodiste). */
    private boolean hitsProp(double ee, double nn, double z0, double z1, double rr) {
        Object[] ip = inProp(ee, nn, z0);
        if (ip == null) return false;
        Props.Prop q = (Props.Prop) ip[0];
        double[] m = (double[]) ip[1];
        double r1 = m[2] + (z1 - z0);
        if (m[2] > q.model.maxZ + 0.1 || r1 < q.model.minZ) return false;        // nad strechou / pod domem (let nad domem)
        int st = q.storeyAt(m[2]);
        for (int k = 0; k < 5; k++) {
            double dx = k == 1 ? rr : k == 2 ? -rr : 0, dy = k == 3 ? rr : k == 4 ? -rr : 0;
            double[] mm = q.fromEN(dx, dy);
            if (q.blocked(st, m[0] + mm[0], m[1] + mm[1])) return true;
        }
        if (st + 1 < q.model.storeys.size() && m[2] + (z1 - z0) > q.model.storeys.get(st + 1).z - 0.35) {        // strop
            PropModel.Room r = q.roomAt(m[0], m[1], st);
            if (r == null || !r.name.toLowerCase(java.util.Locale.ROOT).startsWith("schodi")) return true;
        }
        return false;
    }

    /** Dum; vraci true, kdyz se do nej (z-buffer) nakreslil i chodec. */
    private final double[] ge3 = new double[3], gn3 = new double[3], gu3 = new double[3];

    private boolean drawProp(Canvas c, final Props.Prop q) {
        q.doors(getContext()); q.doorsChanged();
        double[] l = sunVec();
        double[] vref = mode == FREE || camMode(mode) ? null : new double[] { e, n, u };
        {
            final double[] o = en(q.lat, q.lon);
            final double base = ground(o[0], o[1]) + q.alt - q.zGround();
            final double a = Math.toRadians(q.yaw), ca = Math.cos(a), sa = Math.sin(a);
            PropRender.ModelProj mp = new PropRender.ModelProj() {
                public boolean proj(double x, double y, double z, float[] out) { return SimView.this.proj(o[0] + x * ca + y * sa, o[1] - x * sa + y * ca, base + z, out); }
            };
            double cut = Double.NaN;
            boolean near = Math.hypot(o[0] - cx, o[1] - cy) < 60;
            if (vref != null) {                                          // vozidlo v dome: rez nad jeho patrem
                Object[] ip = inProp(vref[0], vref[1], vref[2]);
                if (ip != null && ip[0] == q && !q.model.storeys.isEmpty()) {
                    int st = q.storeyAt(((double[]) ip[1])[2]);
                    cut = st + 1 < q.model.storeys.size() ? q.model.storeys.get(st + 1).z - 0.45 : Double.NaN;
                }
            }
            if (Double.isNaN(cut)) {                                     // kamera v dome (volny pohled): rez nad jejim patrem
                Object[] ic = inProp(cx, cy, cz);
                if (ic != null && ic[0] == q && !q.model.storeys.isEmpty()) {
                    int st = q.storeyAt(((double[]) ic[1])[2]);
                    cut = st + 1 < q.model.storeys.size() ? q.model.storeys.get(st + 1).z - 0.45 : Double.NaN;
                }
            }
            double lx = l[0] * ca - l[1] * sa, ly = l[0] * sa + l[1] * ca;
            if (gs != null && q.model != null) {                              // GPU: vsechny trojuhelniky, hloubka z grafickeho cipu
                PropModel pm = near || q.lod == null ? q.rModel() : q.rLod();        // GPU ořízne a seřadí sama: plný model (ne rozdělený pro plátno – 7× méně trojúhelníků)
                double[] fvG = q.fromEN(sY * cP, cY * cP);
                Object[] cin2 = inProp(cx, cy, cz);
                boolean camIn2 = cin2 != null && cin2[0] == q;
                Object[] vin2 = vref != null ? inProp(vref[0], vref[1], vref[2]) : null;
                boolean interior = camIn2 || vin2 != null && vin2[0] == q;              // kamera nebo postava uvnitr: vlastni hloubkovy pruchod
                gs.near = interior;
                double cutG = camIn2 ? Double.NaN : cut;
                int nt = pm.tris();
                for (int pass = 0; pass < 2; pass++)                              // 0 = pevné plochy, 1 = sklo (průhledně, nakonec – je vidět ven)
                for (int t = 0; t < nt; t++) {
                    boolean glass = pm.kind.length > t && pm.kind[t] == PropModel.K_GLASS;
                    if (glass != (pass == 1)) continue;
                    int o3 = t * 9;
                    if (!Double.isNaN(cutG) && Math.min(pm.v[o3 + 2], Math.min(pm.v[o3 + 5], pm.v[o3 + 8])) > cutG) continue;
                    for (int k = 0; k < 3; k++) {
                        double x = pm.v[o3 + k * 3], y = pm.v[o3 + k * 3 + 1];
                        ge3[k] = o[0] + x * ca + y * sa; gn3[k] = o[1] - x * sa + y * ca; gu3[k] = base + Math.min(pm.v[o3 + k * 3 + 2], Double.isNaN(cutG) ? 1e9 : cutG);
                    }
                    // stínování jako v interiéru: Slunce + "čelovka" (stěny proti pohledu světlejší, kouty čitelné)
                    double ux = pm.v[o3 + 3] - pm.v[o3], uy = pm.v[o3 + 4] - pm.v[o3 + 1], uz = pm.v[o3 + 5] - pm.v[o3 + 2], wx = pm.v[o3 + 6] - pm.v[o3], wy = pm.v[o3 + 7] - pm.v[o3 + 1], wz = pm.v[o3 + 8] - pm.v[o3 + 2];
                    double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nzz = ux * wy - uy * wx, nl = Math.sqrt(nx * nx + ny * ny + nzz * nzz);
                    double sh = nl < 1e-12 ? 0.8 : 0.5 + 0.3 * Math.abs((nx * lx + ny * ly + nzz * l[2]) / nl) + 0.28 * Math.abs((nx * fvG[0] + ny * fvG[1] + nzz * sP) / nl);
                    int cc = Model3D.shade(pm.col[t], sh);
                    gs.poly(ge3, gn3, gu3, 3, glass ? (pm.col[t] & 0x00FFFFFF) | 0x1E000000 : (cc & 0x00FFFFFF) | 0xFF000000);
                }
                Walk wk = walks.get(q);                                           // svah (rampa) k venkovním dveřím nad terénem: kudy chodec jde
                if (wk != null) for (double[] ex : wk.exits) {
                    if (ex.length < 6) continue;
                    double hw = ex[5], rx = -ex[4], ry = ex[3];
                    double[] e4 = new double[4], n4 = new double[4], u4 = new double[4];
                    double[][] pt = { { ex[0] - rx * hw, ex[1] - ry * hw, 0 }, { ex[0] + rx * hw, ex[1] + ry * hw, 0 },
                        { ex[0] + rx * hw + ex[3] * Walk.RAMP, ex[1] + ry * hw + ex[4] * Walk.RAMP, 1 }, { ex[0] - rx * hw + ex[3] * Walk.RAMP, ex[1] - ry * hw + ex[4] * Walk.RAMP, 1 } };
                    double gE0 = ground(o[0] + ex[0] * ca + ex[1] * sa, o[1] - ex[0] * sa + ex[1] * ca) - base;
                    if (ex[2] - gE0 < 0.25) continue;                                // práh u terénu: rampa netřeba
                    for (int k = 0; k < 4; k++) {
                        double x = pt[k][0], y = pt[k][1];
                        e4[k] = o[0] + x * ca + y * sa; n4[k] = o[1] - x * sa + y * ca;
                        double dem = ground(e4[k], n4[k]);
                        u4[k] = pt[k][2] == 0 ? base + ex[2] : dem + 0.02;
                    }
                    gs.poly(e4, n4, u4, 4, 0xFF8A8F6A);
                }
                gs.near = false;
                return false;                                                    // postavu/vozidlo kresli drawVehicle (v interieru taky do vlastniho pruchodu)
            }
            // chodec v dome nebo kamera v dome: hloubkova pamet (spravne steny, postava za zdi schovana)
            Object[] wn = mode == WALK ? propNear(e, n, 1.0) : null;
            Object[] cin = inProp(cx, cy, cz);
            boolean camIn = cin != null && cin[0] == q && ((double[]) cin[1])[2] > q.model.minZ - 0.5 && ((double[]) cin[1])[2] < q.model.maxZ;
            if (near && q.model != null && (wn != null && wn[0] == q || camIn)) {
                PropRender.ClipProj cp = new PropRender.ClipProj() {
                    public boolean proj(double x, double y, double z, float[] out) { return SimView.this.proj(o[0] + x * ca + y * sa, o[1] - x * sa + y * ca, base + z, out); }
                    public void cam(double x, double y, double z, double[] out) { toCam(o[0] + x * ca + y * sa, o[1] - x * sa + y * ca, base + z, out, 0); }
                    public void screen(double r, double uu, double f, float[] out) { scr(r, uu, f, out, 0); out[2] = (float) f; }
                    public double near() { return NEAR; }
                };
                double[] fv = q.fromEN(sY * cP, cY * cP);
                float sc = (float) Math.min(1, Math.sqrt(zPx / ((double) W * H)));
                zr.begin(W, H, sc, true);
                zr.model(q.rModel(), cp, lx, ly, l[2], fv[0], fv[1], sP, camIn ? Double.NaN : cut, 0);
                boolean withWalker = wn != null && wn[0] == q && view != 1;
                if (withWalker) zr.model(meshToModel(model(), q, o, base), cp, lx, ly, l[2], fv[0], fv[1], sP, Double.NaN, 1 << 24);
                zr.end(c, W, H, 0x66263238);
                if (zr.ms > 60) zPx = Math.max(100000, zPx * 0.85); else if (zr.ms < 25) zPx = Math.min(900000, zPx * 1.1);
                return withWalker || wn != null && wn[0] == q;
            }
            propRend.draw(c, p, pth, near && q.inner != null ? q.rInner() : q.rLod(), mp, lx, ly, l[2], cut, Double.NaN, 1f, false);
        }
        return false;
    }

    private final ZRender zr = new ZRender();
    private double zPx = 400000;

    /** Model vozidla (telo) do souradnic modelu domu – pro spolecnou hloubkovou pamet. */
    private PropModel meshToModel(Model3D.Mesh m, Props.Prop q, double[] o, double base) {
        int nt = 0;
        for (int f = 0; f < m.st.length; f++) nt += Math.max(0, m.cnt[f] - 2);
        PropModel r = new PropModel();
        r.v = new float[nt * 9]; r.col = new int[nt]; r.kind = new byte[nt]; r.group = new int[nt];
        double[] w = new double[3];
        int t = 0;
        float[] pv = new float[64 * 3];
        for (int f = 0; f < m.st.length; f++) {
            int s0 = m.st[f], cnt = m.cnt[f];
            if (pv.length < cnt * 3) pv = new float[cnt * 3];
            for (int i = 0; i < cnt; i++) {
                Model3D.toWorld(m.v[(s0 + i) * 3], m.v[(s0 + i) * 3 + 1], m.v[(s0 + i) * 3 + 2], yaw, pitch, roll, e, n, u, w);
                double[] mm = q.fromEN(w[0] - o[0], w[1] - o[1]);
                pv[i * 3] = (float) mm[0]; pv[i * 3 + 1] = (float) mm[1]; pv[i * 3 + 2] = (float) (w[2] - base);
            }
            for (int i = 1; i + 1 < cnt; i++) {
                System.arraycopy(pv, 0, r.v, t * 9, 3); System.arraycopy(pv, i * 3, r.v, t * 9 + 3, 3); System.arraycopy(pv, (i + 1) * 3, r.v, t * 9 + 6, 3);
                r.col[t] = m.col[f]; r.group[t] = f + 1; t++;
            }
        }
        return r;
    }

    private double[] en(double la, double lo) {
        double[] w = OsmLayer.w20(la, lo);
        return new double[] { (w[0] - ox) / k20, -(w[1] - oy) / k20 };
    }

    // ------------------------------------------------------------ vozidla: rozmery a parametry

    private static final double[] SIZE = { 1, 0.35, 0.5, 0.45, 5.0, 8, 1, 1, 1, 1, 1, 0.6, 1.8, 2.1, 18.9, 16 };   // delka [m] (kamera, srazky)
    private double size() { return (mode >= 0 && mode < SIZE.length ? SIZE[mode] : 1) * modelScale(); }

    /** Detail (vykon): 0 = usporny, 1 = stredni, 2 = vysoky. Dosah mapy, pocet budov a snimky za sekundu. */
    public int detail = 1;
    public SimAudio audio;
    private String lastError;

    /** Zmena rezimu: vozidlo se objevi pod volnou kamerou (pred ni), jinak na miste predchoziho vozidla. */
    public void setMode(int m) {
        if (m == RCPLANE || m == RCHELI) { setRcType(m == RCPLANE ? prefs.getInt("sim.rcPlane", RC_BIXLER) : prefs.getInt("sim.rcHeli", RC_TREX450)); m = m == RCPLANE ? PLANE : HELI; }
        int old = mode;
        mode = m;
        sYaw = Double.NaN; rpE = Double.NaN;
        if (camMode(m)) {                                   // kamerova simulace: vozidlo zustane, kde bylo
            if (!camMode(old)) { spotE = old == FREE ? cx : e; spotN = old == FREE ? cy : n; }
            if ((m == SPOT || m == CHASE || m == AIRVIEW) && !airOn) { airOn = true; savePrefs(); }
            msg(MODE_NAME[m]); fig = false; figCtl = false;
            return;
        }
        if (m == FREE) { cyaw = cyaw % 360; return; }
        if (camMode(old)) { e = spotE; n = spotN; }
        if (old == FREE) { e = cx + 8 * Math.sin(cyaw * D2R); n = cy + 8 * Math.cos(cyaw * D2R); yaw = cyaw; }
        place((m == PLANE || m == JET) && !rcModel());
        if (remoteVeh()) figPlace(); else { fig = false; figCtl = false; }
        if (rcModel() && m == PLANE && !RC_GEAR[rcType]) handLaunch(yaw);      // samokřídlo / Bixler: z ruky operátora
        msg(modeName());
    }

    /** Postavi vozidlo v (e, n): letadlo ve vzduchu za letu smerem k nejblizsimu skutecnemu letadlu, auto na silnici. */
    private void place(boolean airborne) {
        ve_ = vn_ = vu_ = 0; spd = 0; pitch = roll = 0; wrate = 0; thr = 0; crashed = false; orbDist = -1;
        double g = ground(e, n);
        u = g; onGround = true;
        apOn = atOn = false;
        rearm();
        shots.clear();
        if (airplane() && airborne && rcModel()) { u = g + 40; spd = RC_VR[rcType] * 1.6; thr = lever = 0.6f; onGround = false; }   // RC model za letu 40 m nad operátorem
        else if (airplane() && airborne) {
            u = g + (mode == JET ? 600 : 300); spd = mode == JET ? 220 : 50; thr = lever = mode == JET ? 0.7f : 0.62f; onGround = false;
            AirTraffic.Track t = mode == PLANE ? air.nearestTrack(lat(n), lon(e), System.currentTimeMillis()) : null;   // stihacka drzi svuj kurz
            if (t != null) {
                double[] st = t.state(System.currentTimeMillis()), w = en(st[0], st[1]);
                yaw = (Math.atan2(w[0] - e, w[1] - n) / D2R + 360) % 360;
                msg("Let k " + t.label() + String.format(Locale.US, " (%.1f km)", Math.hypot(w[0] - e, w[1] - n) / 1000));
            } else aimPending = mode == PLANE;
            apHdg = yaw; apAlt = u; apSpd = spd;
        } else if (mode == DRONE && airborne) { u = g + 30; onGround = false; }
        if (mode == WALK || mode == ROBOT || mode == HELI) freeSpot();
        if (remoteVeh() && !(fig && figCtl)) figPlace();
        if (mode == CAR || mode == RC || twoWheel() || mode == JET && !airborne) { roadPending = true; roadPendingSince = SystemClock.uptimeMillis(); onRoad(); }
    }

    /** Auto (RC auto) na nejblizsi silnici do 600 m, natocene po smeru silnice, v pravem pruhu. */
    private boolean onRoad() {
        double x = wx(e), y = wy(n), best = 600 * k20, bx = 0, by = 0, bdx = 0, bdy = 0, bw = 0;
        boolean found = false;
        for (OsmLayer.Tile t : osm.around(x, y, 600 * k20)) for (OsmLayer.Road r : t.r) {
            if ((mode == CAR || mode == MOTO || mode == JET) && r.kind > 5) continue;
            if (x < r.x0 - best || x > r.x1 + best || y < r.y0 - best || y > r.y1 + best) continue;
            for (int i = 1; i < r.x.length; i++) {
                double ax = r.x[i - 1], ay = r.y[i - 1], dx = r.x[i] - ax, dy = r.y[i] - ay, l2 = dx * dx + dy * dy;
                if (l2 < 1e-9) continue;
                double tt = clamp(((x - ax) * dx + (y - ay) * dy) / l2, 0, 1), px = ax + dx * tt, py = ay + dy * tt, dd = Math.hypot(px - x, py - y);
                if (dd < best) { best = dd; bx = px; by = py; bdx = dx; bdy = dy; bw = r.w; found = true; }
            }
        }
        if (!found) return false;
        double de = bdx / k20, dn = -bdy / k20, l = Math.hypot(de, dn);
        double hd = (Math.atan2(de, dn) / D2R + 360) % 360;
        if (Math.abs(((hd - yaw + 540) % 360) - 180) > 90) { hd = (hd + 180) % 360; de = -de; dn = -dn; }
        double lane = mode == CAR || mode == MOTO ? Math.max(1, bw / 4) : mode == BIKE ? Math.max(0.8, bw / 2 - 0.6) : 0.4;
        e = (bx - ox) / k20 + dn / l * lane; n = -(by - oy) / k20 - de / l * lane;
        yaw = hd; u = ground(e, n);
        roadPending = false;
        msg(MODE_NAME[mode] + " na silnici");
        return true;
    }

    private double lat(double nn) { return lat0 + nn / 111320.0; }
    private double lon(double ee) { return lon0 + ee / (111320.0 * Math.cos(lat0 * D2R)); }

    public void reset(boolean airborne) {
        e = n = 0;
        if (mode == FREE) { cz = ground(0, 0) + 60; cx = cy = 0; cpitch = -20; }
        place(airborne || airplane() && !rcModel() && !groundStart);
        groundStart = false;
        msg(airplane() && !onGround ? (mode == JET ? "Stíhačka za letu" : rcModel() ? modeName() + " za letu" : "Letadlo za letu") : airborne ? "Start ve vzduchu" : "Start");
    }

    /** Letadlo jednou na zemi (volba v Resetu). */
    public boolean groundStart;

    /** Autopilot: drzi kurz a vysku z okamziku zapnuti (pravou packou se meni). */
    public void toggleAp() {
        if (!airplane()) { msg("Autopilot je pro letadlo"); return; }
        if (onGround) { msg("Autopilot až ve vzduchu"); return; }
        apOn = !apOn; apHdg = yaw; apAlt = u;
        msg(apOn ? String.format(Locale.US, "AP: kurz %03.0f°, výška %.0f m", apHdg, apAlt) : "AP vypnut");
    }

    /** Automaticky plyn: drzi rychlost z okamziku zapnuti (pohyb pakou ho vypne). */
    public void toggleAt() {
        if (!airplane()) { msg("Automatický plyn je pro letadlo"); return; }
        atOn = !atOn; apSpd = Math.max(mode == JET ? 90 : 32, spd);
        msg(atOn ? String.format(Locale.US, "A/T: %.0f km/h", apSpd * 3.6) : "A/T vypnut");
    }

    /** Ruční posun páky výkonu vypne automatický plyn. */
    public void leverMoved(float v) { lever = v; atOn = false; }

    public void speedTarget(double dv) { apSpd = mode == JET ? clamp(apSpd + dv * 4, 90, 330) : clamp(apSpd + dv, 30, 70); }

    private void msg(String s) { msg = s; msgUntil = SystemClock.uptimeMillis() + 3000; }

    // ------------------------------------------------------------ fyzika

    private double clamp(double v, double a, double b) { return v < a ? a : v > b ? b : v; }

    /** Narazi telo v (ee, nn) v rozsahu vysek [z0, z1] do budovy? (polomer rr) */
    private List<OsmLayer.Tile> nearTiles;
    private long nearAt = -1;

    private boolean hitsBuilding(double ee, double nn, double z0, double z1, double rr) {
        if (!bldOn) return false;
        double x = wx(ee), y = wy(nn), r = rr * k20;
        if (nearAt != lastT || nearTiles == null) { nearAt = lastT; nearTiles = osm.around(x, y, 200 * k20); }   // jednou za snimek
        if (hitsProp(ee, nn, z0, z1, rr)) return true;
        for (OsmLayer.Tile t : nearTiles) for (OsmLayer.Bld b : t.b) {
            if (x < b.x0 - r || x > b.x1 + r || y < b.y0 - r || y > b.y1 + r) continue;
            if (inProp((b.cx - ox) / k20, -(b.cy - oy) / k20, 0) != null) continue;          // misto ni model nemovitosti
            double base = OsmLayer.base(b, dem);
            if (Double.isNaN(base)) base = ground((b.cx - ox) / k20, -(b.cy - oy) / k20);
            if (z1 < base + b.minH || z0 > base + b.h) continue;
            if (OsmLayer.inside(b, x, y) || OsmLayer.inside(b, x + r, y) || OsmLayer.inside(b, x - r, y) || OsmLayer.inside(b, x, y + r) || OsmLayer.inside(b, x, y - r)) return true;
        }
        return false;
    }

    /** Po havarii: v miste nehody (letadlo znovu za letu 300 m nad terenem; v budove -> na start). */
    private void recover() {
        double g = ground(e, n);
        if (hitsBuilding(e, n, g, g + 1, size() * 0.5)) { e = n = 0; }
        place(airplane());
        msg("Obnoveno");
    }

    private void crash(String why) {
        if (crashed) return;
        crashed = true; crashAt = SystemClock.uptimeMillis();
        if (audio != null) audio.bang++;
        ve_ = vn_ = vu_ = 0; spd = 0;
        msg(why + " – reset za 2 s");
    }

    private float lx, ly, rx, ry;
    private float slip;

    private void step(double dt) {
        lx = joyL != null ? joyL.getX1() : 0; ly = joyL != null ? joyL.getY1() : 0;
        rx = joyR != null ? joyR.getX1() : 0; ry = joyR != null ? joyR.getY1() : 0;
        if (mode == WALK) { fig = true; figCtl = false; figE = e; figN = n; figU = u; figYaw = yaw; }   // chodec = figurka se zbraněmi
        else if (fig && !camMode(mode) && mode != FREE) {                    // operátor: řízený páčkami, prostředek mezitím drží povely nula
            if (figCtl) { stepFig(dt, lx, ly, rx); lx = ly = rx = ry = 0; } else stepFig(dt, 0, 0, 0);
        }
        if (crashed) { if (SystemClock.uptimeMillis() - crashAt > 2000) recover(); return; }
        if (roadPending && (onRoad() || SystemClock.uptimeMillis() - roadPendingSince > 20000)) roadPending = false;
        if (aimPending && mode == PLANE && !onGround) {                    // data ADS-B prisla pozdeji: autopilot nasmeruje k nejblizsimu letadlu
            AirTraffic.Track t = air.nearestTrack(lat(n), lon(e), System.currentTimeMillis());
            if (t != null) {
                double[] st = t.state(System.currentTimeMillis()), w = en(st[0], st[1]);
                apHdg = (Math.atan2(w[0] - e, w[1] - n) / D2R + 360) % 360; apAlt = u; apOn = true; aimPending = false;
                msg("AP: kurz k " + t.label() + String.format(Locale.US, " (%.1f km)", Math.hypot(w[0] - e, w[1] - n) / 1000));
            }
        }
        if (camMode(mode)) return;
        if (mode != FREE && followStep(dt)) { stepShots(dt); return; }      // synchronizace s reálným prostředkem: poloha z robota / dronu
        if (vrStep(dt)) { stepShots(dt); return; }                                             // virtuální robot: skutečný SLAM + navigace modulu
        if (route != null && routeAp && rf != null && mode != FREE) routeAutopilot();
        switch (mode) {
            case FREE: stepFree(dt); return;
            case DRONE: stepDrone(dt); break;
            case ROBOT: stepGround(dt, 1.0, 1.2, 0, 0.45, 0.25, true); break;
            case RC: stepGround(dt, 18, 0.27, 30, 1.0, 0.12, false); break;
            case CAR: stepGround(dt, 84, 2.93, 34, 1.1, 0.95, false); break;    // sportovni liftback: ~600 k, 0-100 za ~3,6 s, max ~305 km/h
            case PLANE: stepPlane(dt); break;
            case WALK: stepWalk(dt); break;
            case BIKE: stepGround(dt, 9, 1.05, 35, 0.8, 0.35, false); break;
            case MOTO: stepGround(dt, 55, 1.45, 30, 1.0, 0.45, false); break;
            case JET: stepPlane(dt); break;
            case HELI: stepHeli(dt); break;
        }
        if (mode == WALK) { pitch = 0; roll = 0; }                          // chodec stoji rovne
        if (twoWheel()) roll = clamp(Math.atan(spd * wrate * D2R / G) / D2R, -45, 45);     // naklon v zatacce
        animPhase = (animPhase + Math.abs(spd) * dt / (mode == BIKE ? 5.0 : 0.7) * Math.PI * (mode == BIKE ? 2 : 1)) % (Math.PI * 2);
        double at = mode == WALK ? Math.min(1, Math.abs(spd) / 1.1) : 0;
        animAmp += (at - animAmp) * Math.min(1, dt * 6);
        stepShots(dt);
    }

    private void stepFree(double dt) {
        double agl = Math.max(1, cz - ground(cx, cy)), v = Math.min(300, 4 + agl * 0.8);
        double fwd = ly * v * dt, side = lx * v * dt;
        cx += fwd * Math.sin(cyaw * D2R) + side * Math.cos(cyaw * D2R);
        cy += fwd * Math.cos(cyaw * D2R) - side * Math.sin(cyaw * D2R);
        cyaw = (cyaw + rx * 90 * dt + 360) % 360;
        cpitch = clamp(cpitch + ry * 60 * dt, -89, 89);
        if (upHeld) cz += v * dt;
        if (downHeld) cz -= v * dt;
        cz = Math.max(cz, ground(cx, cy) + 0.5);
        croll = 0;
    }

    // ============================================================ prostorové natočení (letadlo – akrobacie, dron – ACRO)
    // osy těla: F vpřed, Rt vpravo, Up nahoru (jako Model3D.tr); natočení se drží v nich, kurz/sklon/náklon se z nich dopočítají
    private final double[] aF = new double[3], aR = new double[3], aU = new double[3];
    private void eulerToAxes() {
        double sr = Math.sin(roll * D2R), cr = Math.cos(roll * D2R), sp = Math.sin(pitch * D2R), cp = Math.cos(pitch * D2R), sy = Math.sin(yaw * D2R), cy = Math.cos(yaw * D2R);
        aF[0] = cp * sy; aF[1] = cp * cy; aF[2] = sp;
        aR[0] = sr * sp * sy + cr * cy; aR[1] = sr * sp * cy - cr * sy; aR[2] = -sr * cp;
        aU[0] = -cr * sp * sy + sr * cy; aU[1] = -cr * sp * cy - sr * sy; aU[2] = cr * cp;
    }
    private void axesToEuler() {
        double l = Math.sqrt(aF[0] * aF[0] + aF[1] * aF[1] + aF[2] * aF[2]); for (int i = 0; i < 3; i++) aF[i] /= l;
        double d0 = aR[0] * aF[0] + aR[1] * aF[1] + aR[2] * aF[2]; for (int i = 0; i < 3; i++) aR[i] -= d0 * aF[i];
        l = Math.sqrt(aR[0] * aR[0] + aR[1] * aR[1] + aR[2] * aR[2]); for (int i = 0; i < 3; i++) aR[i] /= l;
        aU[0] = aR[1] * aF[2] - aR[2] * aF[1]; aU[1] = aR[2] * aF[0] - aR[0] * aF[2]; aU[2] = aR[0] * aF[1] - aR[1] * aF[0];   // Up = Rt × F
        pitch = Math.asin(clamp(aF[2], -1, 1)) / D2R;
        double cp = Math.cos(pitch * D2R);
        if (cp > 1e-4) yaw = (Math.atan2(aF[0], aF[1]) / D2R + 360) % 360;
        else yaw = (Math.atan2(-aU[0] * Math.signum(aF[2]), -aU[1] * Math.signum(aF[2])) / D2R + 360) % 360;   // svisle: kurz podle "nahoru"
        roll = Math.atan2(-aR[2], aU[2]) / D2R;
    }
    /** Otočení o rychlosti těla p (náklon, + vpravo), q (sklon, + nos nahoru), r (bočení, + nos vpravo) [°/s]. */
    private void bodyRates(double p, double q, double r, double dt) {
        double P = p * D2R * dt, Q = q * D2R * dt, R = r * D2R * dt;
        for (int i = 0; i < 3; i++) {
            double f = aF[i], rt = aR[i], up = aU[i];
            aF[i] = f + Q * up + R * rt; aR[i] = rt - P * up - R * f; aU[i] = up + P * rt - Q * f;
        }
    }
    /** Letadlo: vztlak podél "nahoru" (podle rychlosti), tíha, tah; dráha letu sleduje nos, přebytek síly kolmo na nos ho stáčí. */
    private void aeroStep(double dt, double p, double q, double r, double VS, double TH, double DK, double VMAX, double vCap) {
        eulerToAxes();
        bodyRates(p, q, r, dt);
        double k = Math.min(1, Math.pow(spd / (VS * 1.2), 2));                  // pod pádovou rychlostí slábne vztlak
        double lift = G * k * aU[2];                                            // na zádech: záporný vztlak (potlačeno) drží výšku
        double ax = lift * aU[0], ay = lift * aU[1], az = lift * aU[2] - G;
        double along = ax * aF[0] + ay * aF[1] + az * aF[2];
        double px = ax - along * aF[0], py = ay - along * aF[1], pz = az - along * aF[2];
        double v = Math.max(3, spd);
        bodyRates(0, (px * aU[0] + py * aU[1] + pz * aU[2]) / v / D2R, (px * aR[0] + py * aR[1] + pz * aR[2]) / v / D2R, dt);
        axesToEuler();
        double a = thr * TH - DK * Math.pow(spd / VMAX, 2) - G * aF[2];
        spd = clamp(spd + a * dt, 0, vCap);
    }

    // ============================================================ dron: letové režimy ACRO / LEVEL / BARO / GPS HOLD / RTH
    public static final int D_ACRO = 0, D_LEVEL = 1, D_BARO = 2, D_GPS = 3, D_RTH = 4;
    public static final String[] DRONE_MODE = { "ACRO", "LEVEL", "BARO", "GPS HOLD", "RTH" };
    public int droneMode = D_BARO;
    private double homeE = Double.NaN, homeN, homeU, holdE = Double.NaN, holdN, holdU = Double.NaN;
    public void setDroneMode(int m) {
        droneMode = m; holdE = Double.NaN; holdU = Double.NaN;
        if (m == D_RTH && Double.isNaN(homeE)) { droneMode = D_GPS; msg("RTH: domov není (místo vzletu) – GPS HOLD"); return; }
        if (m != D_ACRO && mode == DRONE) { roll = clamp(((roll + 540) % 360) - 180, -35, 35); pitch = clamp(pitch, -35, 35); }
        msg("Dron: " + DRONE_MODE[droneMode]);
    }
    private void stepDrone(double dt) {
        if (onGround) { homeE = e; homeN = n; homeU = u; }                     // domov = místo vzletu
        boolean sticks = Math.abs(rx) + Math.abs(ry) + Math.abs(lx) > 0.25;
        if (droneMode == D_RTH && sticks && !onGround) { droneMode = D_GPS; holdE = Double.NaN; msg("RTH zrušen páčkou – GPS HOLD"); }
        int m = droneMode;
        if (m == D_ACRO) {                                                      // rychlosti otáčení, plyn přímo, bez vyrovnání (přemety)
            eulerToAxes();
            bodyRates(rx * 400, -ry * 400, lx * 250, dt);
            axesToEuler();
            double T = onGround && ly < 0.05 ? 0 : G * (1 + ly * 0.95);          // páčka uprostřed = vznášení
            ve_ += (T * aU[0] - 0.3 * ve_) * dt; vn_ += (T * aU[1] - 0.3 * vn_) * dt; vu_ += (T * aU[2] - G - 0.3 * vu_) * dt;
            moveAir(dt, 0.2);
            if (onGround) { ve_ *= 0.8; vn_ *= 0.8; vu_ = Math.max(0, vu_); pitch *= 0.8; roll *= 0.8; }
            spd = Math.hypot(ve_, vn_);
            return;
        }
        double pT, rT, vuT = Double.NaN, s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
        if (m == D_LEVEL || m == D_BARO) { double mx = m == D_LEVEL ? 35 : 25; pT = -ry * mx; rT = rx * mx; if (m == D_BARO) vuT = ly * 5; }
        else {                                                                  // GPS HOLD / RTH: chtěná rychlost -> náklon
            double vE, vN;
            if (m == D_RTH) {
                double dx = homeE - e, dy = homeN - n, dist = Math.hypot(dx, dy), safe = Math.max(homeU + 20, ground(e, n) + 5);
                if (dist > 2 && u < safe - 0.8) { vE = 0; vN = 0; vuT = 3; msg(String.format(Locale.US, "RTH: stoupám na %.0f m", safe - homeU)); }
                else if (dist > 1.2) { double v = Math.min(8, dist * 0.6); vE = dx / dist * v; vN = dy / dist * v; vuT = clamp((safe - u) * 0.8, -2, 2); yaw = (yaw + clamp((((Math.atan2(dx, dy) / D2R) - yaw + 540) % 360) - 180, -90 * dt, 90 * dt) + 360) % 360; msg(String.format(Locale.US, "RTH: domů %.0f m", dist)); }
                else { vE = dx; vN = dy; vuT = u - ground(e, n) > 3 ? -2 : -0.8; if (onGround) { droneMode = D_GPS; msg("RTH: přistáno"); } }
            } else {
                double vf = -ry * 8, vr = rx * 8;
                if (Math.abs(rx) + Math.abs(ry) > 0.08) { holdE = Double.NaN; vE = vf * s + vr * c; vN = vf * c - vr * s; }
                else { if (Double.isNaN(holdE)) { holdE = e + ve_ * 0.6; holdN = n + vn_ * 0.6; } vE = clamp((holdE - e) * 0.9, -4, 4); vN = clamp((holdN - n) * 0.9, -4, 4); }   // páčka puštěná: zabrzdit a držet místo
                vuT = ly * 4;
            }
            double aE = clamp((vE - ve_) * 1.6, -6, 6), aN = clamp((vN - vn_) * 1.6, -6, 6);
            double aFw = aE * s + aN * c, aRt = aE * c - aN * s;
            pT = clamp(-Math.atan(aFw / G) / D2R, -30, 30); rT = clamp(Math.atan(aRt / G) / D2R, -30, 30);
        }
        double a = 1 - Math.exp(-dt / 0.15);
        pitch += (pT - pitch) * a; roll += (rT - roll) * a;
        if (m != D_RTH) yaw = (yaw + lx * 120 * dt + 360) % 360;
        double af = G * Math.tan(-pitch * D2R), ar = G * Math.tan(roll * D2R);
        s = Math.sin(yaw * D2R); c = Math.cos(yaw * D2R);
        ve_ += (af * s + ar * c - 0.3 * ve_) * dt;
        vn_ += (af * c - ar * s - 0.3 * vn_) * dt;
        if (m == D_LEVEL) {                                                     // plyn přímo: náklonem dron klesá (výška se nedrží)
            double T = onGround && ly < 0.05 ? 0 : G * (1 + ly * 0.9);
            vu_ += (T * Math.cos(pitch * D2R) * Math.cos(roll * D2R) - G - 0.4 * vu_) * dt;
        } else {                                                                // BARO / GPS / RTH: drží výšku, páčka = stoupání
            if (Math.abs(vuT) < 0.15 && !onGround) { if (Double.isNaN(holdU)) holdU = u; vuT = clamp((holdU - u) * 1.2, -2, 2); } else holdU = Double.NaN;
            vu_ += (vuT - vu_) * (1 - Math.exp(-dt / 0.3));
        }
        moveAir(dt, 0.2);
        if (onGround) { ve_ *= 0.8; vn_ *= 0.8; if (ly <= 0.05) { pitch *= 0.8; roll *= 0.8; } }
        spd = Math.hypot(ve_, vn_);
    }

    /** Vrtulnik: leva paka = kolektiv (stoupani) a pedaly (otaceni), prava = cyklika (klopeni, naklon); v zatacce se stoci sam. */
    private double rotorPh, rotorRps;

    private void stepHeli(double dt) {
        if (rcModel()) { stepRcHeli(dt); return; }
        double pT = -ry * 22, rT = rx * 32, a = 1 - Math.exp(-dt / 0.5);
        pitch += (pT - pitch) * a; roll += (rT - roll) * a;
        double hv = Math.hypot(ve_, vn_);
        double turn = onGround ? 0 : G * Math.tan(roll * D2R) / Math.max(12, hv) / D2R * Math.min(1, hv / 15);   // koordinovana zatacka
        yaw = (yaw + (lx * 70 + turn) * dt + 360) % 360;
        double af = G * Math.tan(-pitch * D2R), ar = G * Math.tan(roll * D2R), s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
        double kd = rcModel() ? 0.15 + 0.01 * hv : 0.02 + 0.0004 * hv;        // odpor: max ~280 km/h pri plnem predklonu (RC vrtulník ~15 m/s)
        if (!onGround) {
            ve_ += (af * s + ar * c - kd * ve_) * dt;
            vn_ += (af * c - ar * s - kd * vn_) * dt;
        }
        double vt = ly * (rcModel() ? 4 : 10) + (onGround && ly < 0.05 ? -1 : 0);
        vu_ += (vt - vu_) * (1 - Math.exp(-dt / 0.8));
        if (onGround && vu_ <= 0) { ve_ *= 0.85; vn_ *= 0.85; pitch *= 0.85; roll *= 0.85; }
        moveAir(dt, rcModel() ? 0.5 : 1.5);
        spd = Math.hypot(ve_, vn_);
        double rt = onGround && ly <= 0.05 ? 3.0 : 4.6;                       // otacky rotoru (ot/s)
        rotorRps += (rt - rotorRps) * Math.min(1, dt * 0.8);
        rotorPh = (rotorPh + rotorRps * 2 * Math.PI * dt) % (Math.PI * 2);
    }

    /** RC vrtulník T-Rex 450 / 250 (flybarless): 3D = páčky jsou rychlosti otáčení a kolektiv ± (dole záporný tah → let na zádech);
     *  stabilizace = úhel páčkou se samovyrovnáním, kolektiv = stoupání. Na zemi s kolektivem dole stojí. */
    private void stepRcHeli(double dt) {
        boolean t250 = rcType == RC_TREX250;
        double RR = t250 ? 480 : 400, YR = t250 ? 700 : 600, climb = t250 ? 7 : 9, hv = Math.hypot(ve_, vn_);
        if (heli3D) {
            eulerToAxes();
            bodyRates(onGround ? 0 : rx * RR, onGround ? 0 : -ry * RR, lx * YR * (onGround ? 0.2 : 1), dt);
            axesToEuler();
            double T = ly >= 0 ? G * (1 + ly * 1.8) : G * (1 + ly * 2.6);       // kolektiv: střed = vznášení, dole -1,6 g
            if (onGround && ly <= 0.05) T = 0;
            double kd = 0.25 + 0.02 * Math.sqrt(hv * hv + vu_ * vu_);
            ve_ += (T * aU[0] - kd * ve_) * dt; vn_ += (T * aU[1] - kd * vn_) * dt; vu_ += (T * aU[2] - G - kd * vu_) * dt;
            moveAir(dt, 0.4);
            if (onGround) { ve_ *= 0.8; vn_ *= 0.8; vu_ = Math.max(0, vu_); pitch *= 0.8; roll *= 0.8; }
        } else {
            double pT = -ry * 35, rT = rx * 40, a = 1 - Math.exp(-dt / 0.2);
            pitch += (pT - pitch) * a; roll += (rT - roll) * a;
            double turn = onGround ? 0 : G * Math.tan(roll * D2R) / Math.max(5, hv) / D2R * Math.min(1, hv / 6);
            yaw = (yaw + (lx * YR * 0.4 + turn) * dt + 360) % 360;
            double af = G * Math.tan(-pitch * D2R), ar = G * Math.tan(roll * D2R), sn = Math.sin(yaw * D2R), cs = Math.cos(yaw * D2R), kd = 0.25 + 0.012 * hv;
            if (!onGround) { ve_ += (af * sn + ar * cs - kd * ve_) * dt; vn_ += (af * cs - ar * sn - kd * vn_) * dt; }
            double vt = ly * climb + (onGround && ly < 0.05 ? -1 : 0);
            vu_ += (vt - vu_) * (1 - Math.exp(-dt / 0.35));
            if (onGround && vu_ <= 0) { ve_ *= 0.85; vn_ *= 0.85; pitch *= 0.85; roll *= 0.85; }
            moveAir(dt, 0.4);
        }
        spd = Math.hypot(ve_, vn_);
        double rt = onGround && ly <= 0.05 ? 6 : 11;                           // otáčky pro animaci (ot/s, obraz)
        rotorRps += (rt - rotorRps) * Math.min(1, dt * 1.5);
        rotorPh = (rotorPh + rotorRps * 2 * Math.PI * dt) % (Math.PI * 2);
    }

    /** Pohyb ve vzduchu se srazkou s terenem a budovami. */
    private void moveAir(double dt, double rad) {
        double ne = e + ve_ * dt, nn = n + vn_ * dt, nu = u + vu_ * dt;
        if (hitsBuilding(ne, nn, nu, nu + rad, rad)) {
            if (airplane() || Math.hypot(ve_, vn_) > 6) { crash("Náraz do budovy"); return; }
            ve_ = -ve_ * 0.3; vn_ = -vn_ * 0.3; msg("Budova!"); return;
        }
        e = ne; n = nn; u = nu;
        double g = floorAt(e, n, u);
        onGround = u <= g + 0.02;
        if (onGround) { if (vu_ < -6 && mode == DRONE || vu_ < -5 && mode == HELI) { crash("Tvrdý dopad"); return; } u = g; vu_ = Math.max(0, vu_); }
    }

    /**
     * Pozemni vozidla (kinematicky "bicycle" model s prilnavosti): robot = diferencialni podvozek (otaceni na miste),
     * RC auto a auto = Ackermann, prilnavost mu*g omezuje boční zrychleni (pri prekroceni auto klouze).
     */
    private void stepGround(double dt, double vmax, double wheelbase, double maxSteer, double mu, double rad, boolean diff) {
        double s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
        double vl = ve_ * s + vn_ * c, vt = ve_ * c - vn_ * s;            // podelna a pricna rychlost
        double steerIn = Math.abs(rx) > 0.05 ? rx : lx;
        if (diff) {
            double vt0 = ly * vmax;
            vl += clamp(vt0 - vl, -2 * dt, 2 * dt);
            double wt = steerIn * 90;
            wrate += clamp(wt - wrate, -360 * dt, 360 * dt);
            vt = 0;
        } else {
            double acc = mode == BIKE ? 1.6 : mode == MOTO ? 6.5 : mode == CAR ? 8.0 : vmax > 20 ? 4.5 : 9, brk = mode == BIKE ? 4 : mode == CAR ? 11 : vmax > 20 ? 9 : 12, a;
            if (ly > 0.02) a = vl < -0.3 ? brk * ly : acc * ly * (1 - vl / vmax);
            else if (ly < -0.02) a = vl > 0.3 ? brk * ly : acc * 0.5 * ly * (1 + vl / (vmax * 0.3));
            else a = -Math.signum(vl) * Math.min(Math.abs(vl) / dt, 0.4);
            a -= G * Math.sin(pitch * D2R) + 0.002 * vl * Math.abs(vl) * (vmax > 20 ? 0.2 : 1);
            vl += a * dt;
            double st = steerIn * maxSteer / (1 + (vmax > 20 ? vl * vl / 300 : vl * vl / 400));
            double wKin = vl / wheelbase * Math.tan(st * D2R) / D2R;          // st/s
            double latDemand = Math.abs(vl * wKin * D2R), grip = mu * G;
            wrate = latDemand > grip * 1.5 ? wKin * grip * 1.5 / latDemand : wKin;
            slip = (float) clamp((latDemand - grip) / grip, 0, 1) + (float) (Math.abs(a) > (vmax > 20 ? 7.5 : 10) && Math.abs(vl) > 3 ? 0.4 : 0);
            vt *= Math.exp(-dt * (latDemand > grip ? 2 : 10));                // smyk: pricna rychlost dobiha pomaleji
        }
        yaw = (yaw + wrate * dt + 360) % 360;
        s = Math.sin(yaw * D2R); c = Math.cos(yaw * D2R);
        double nve = vl * s + vt * c, nvn = vl * c - vt * s;
        double ne = e + nve * dt, nn = n + nvn * dt;
        double g = floorAt(ne, nn, u);
        if (hitsBuilding(ne, nn, g + 0.05, g + 1, rad)) {
            if (Math.abs(vl) > 8) msg("Náraz do budovy!"); else msg("Překážka");
            if (audio != null && Math.abs(vl) > 1) audio.bang++;
            ve_ = -nve * 0.3; vn_ = -nvn * 0.3; return;
        }
        e = ne; n = nn; ve_ = nve; vn_ = nvn;
        u = g; onGround = true;
        double L = Math.max(0.3, size() * 0.5);                             // sklon podle terenu pod vozidlem
        pitch = Math.atan2(ground(e + L * s, n + L * c) - ground(e - L * s, n - L * c), 2 * L) / D2R;
        roll = Math.atan2(ground(e - L * c * 0.5, n + L * s * 0.5) - ground(e + L * c * 0.5, n - L * s * 0.5), L) / D2R;
        spd = vl;
    }

    /** Letadlo: tah, odpor, prepadnuti pod 26 m/s, koordinovana zatacka podle naklonu, vzlet od 30 m/s. */
    private void stepPlane(double dt) {
        final boolean jet = mode == JET, rcp = rcModel();
        final int rt = rcp ? rcType : 0;
        final double VS = jet ? 65 : rcp ? RC_VS[rt] : 26, VR = jet ? 75 : rcp ? RC_VR[rt] : 30, VMAX = jet ? 320 : rcp ? RC_VMAX[rt] : 70, TH = jet ? 16 : rcp ? RC_TH[rt] : 4.2, DK = jet ? 15.5 : rcp ? RC_TH[rt] : 4;
        final double ROLLR = jet ? 200 : rcp ? RC_ROLL[rt] : 70, PITCHR = jet ? 45 : rcp ? RC_PITCH[rt] : 25, ROLLMAX = jet ? 85 : 75, PITCHMAX = jet ? 85 : rcp ? 70 : 60;
        if (Math.abs(ly) > 0.05) { lever = (float) clamp(lever + ly * (rcp ? 1.2 : 0.4) * dt, 0, 1); atOn = false; }
        if (atOn && !onGround) {                                            // A/T: potrebny tah + korekce rychlosti, paka se pohybuje sama
            double need = (DK * Math.pow(spd / VMAX, 2) + G * Math.sin(pitch * D2R)) / TH + (jet ? 0.015 : 0.06) * (apSpd - spd);
            lever = (float) clamp(lever + clamp(need - lever, -0.3 * dt, 0.3 * dt), 0.05, 1);
        }
        thr += clamp(lever - thr, -0.6 * dt, 0.6 * dt);                   // motor se roztaci/ubira s mirnym zpozdenim
        double g = ground(e, n);
        if (onGround && rcp && !RC_GEAR[rt]) {                               // bez podvozku: leží na břiše, startuje z ruky operátora
            spd = Math.max(0, spd - 5 * dt); roll *= 0.8; pitch *= 0.8; u = g;
            if (thr > 0.3 && spd < 0.5) msg(RC_NAME[rt] + " nemá podvozek – start z ruky operátora (tlačítko Z ruky)");
        } else if (onGround) {
            double a = thr * TH - DK * Math.pow(spd / VMAX, 2) - (thr < 0.05 ? 1.5 : 0.15) * Math.signum(spd);
            spd = Math.max(0, spd + a * dt);
            yaw = (yaw + (lx + rx) * (spd < (rcp ? 6 : 20) ? (rcp ? 60 : 25) : (rcp ? 20 : 6)) * dt + 360) % 360;
            roll *= 0.9;
            double pr = -ry * 12;
            pitch = spd > VR ? clamp(pitch + pr * dt, 0, 15) : Math.max(0, pitch - 5 * dt);
            if (spd > VR && pitch > 5) onGround = false;
            u = g;
        } else {
            if (apOn) {                                                     // autopilot: packy meni cilovy kurz a vysku
                apHdg = (apHdg + rx * 25 * dt + 360) % 360;
                apAlt = Math.max(ground(e, n) + (jet ? 150 : rcp ? 15 : 60), apAlt - ry * (jet ? 40 : rcp ? 5 : 12) * dt);
                double he = ((apHdg - yaw + 540) % 360) - 180;
                double rollT = clamp(he * 1.2, jet ? -45 : -25, jet ? 45 : 25);
                roll += clamp(rollT - roll, (jet ? -40 : -15) * dt, (jet ? 40 : 15) * dt);
                double vsT = clamp((apAlt - u) * 0.12, jet ? -40 : -6, jet ? 40 : 6);
                if (spd < VS + 6) vsT = Math.min(vsT, -1);                  // ochrana proti preetazeni
                double pT = clamp(Math.asin(clamp(vsT / Math.max(20, spd), -0.5, 0.5)) / D2R + 1.5, -12, 15);
                pitch += clamp(pT - pitch, -4 * dt, 4 * dt);
            } else {
                // AKROBACIE: natočení v prostoru (bez omezení náklonu a sklonu) – výkrut, přemet, let na zádech
                double rollR = ROLLR * (jet ? 1.6 : rcp ? 1 : 1.4);
                aeroStep(dt, rx * rollR, -ry * PITCHR * (rcp ? 1 : 1.6), lx * (rcp ? RC_YAW[rt] : 20), VS, TH, DK, VMAX, jet ? 420 : rcp ? VMAX * 1.5 : 120);
                if (spd < VS) msg("PŘETAŽENÍ – potlač, přidej plyn");
            }
            if (apOn) {
            if (spd < VS) { pitch -= (VS - spd) * 3 * dt; msg("PŘETAŽENÍ – potlač, přidej plyn"); }
            double a = thr * TH - DK * Math.pow(spd / VMAX, 2) - G * Math.sin(pitch * D2R);
            spd = clamp(spd + a * dt, 0, jet ? 420 : rcp ? 45 : 120);
            yaw = (yaw + (G * Math.tan(roll * D2R) / Math.max(10, spd) / D2R + lx * 10) * dt + 360) % 360;
            }
        }
        double cp = Math.cos(pitch * D2R);
        ve_ = spd * cp * Math.sin(yaw * D2R); vn_ = spd * cp * Math.cos(yaw * D2R);
        vu_ = onGround ? 0 : spd * Math.sin(pitch * D2R) - (spd < VS ? (VS - spd) * 0.6 : 0);
        double ne = e + ve_ * dt, nn = n + vn_ * dt, nu = u + vu_ * dt;
        if (hitsBuilding(ne, nn, nu + (onGround ? (rcp ? 0.1 : 0.5) : 0), nu + (jet ? 4 : rcp ? 0.3 : 2), onGround ? (rcp ? 0.4 : 1.5) : jet ? 6 : rcp ? 0.7 : 4)) { crash("Náraz do budovy"); return; }
        e = ne; n = nn; u = nu;
        g = ground(e, n);
        if (!onGround && u <= g) {
            if (vu_ < (jet ? -6 : rcp ? -3 : -4) || Math.abs(roll) > (rcp ? 30 : 20) || pitch < -8) { u = g; crash("Havárie při dosednutí"); return; }
            u = g; onGround = true; msg("Přistání");
        }
        if (onGround) u = g;
    }

    // ------------------------------------------------------------ kamera

    /** Vybrane (jinak nejblizsi) skutecne letadlo. */
    public AirTraffic.Track realPlane() {
        AirTraffic.Track t = air.track(air.selected);
        if (t == null || System.currentTimeMillis() - t.t > 120000) {
            double[] ref = mode == AIRVIEW ? targetPos(target) : null;
            if (ref == null) ref = camMode(mode) ? new double[] { spotE, spotN } : mode == FREE ? new double[] { cx, cy } : new double[] { e, n };
            t = air.nearestTrack(lat(ref[1]), lon(ref[0]), System.currentTimeMillis());
        }
        return t;
    }

    private double rpE = Double.NaN, rpN, rpU;

    private double sYaw = Double.NaN, sPitch, sRoll;

    /** Kamera zadana zemepisne a natocenim (vyhlazene, at sum senzoru obrazem necuka). */
    private void geoCam(double la, double lo, double hAbove, double yw, double pt2, double rl, double dt) {
        double[] w = en(la, lo);
        cx = w[0]; cy = w[1]; cz = ground(cx, cy) + hAbove;
        double a = Double.isNaN(sYaw) ? 1 : 1 - Math.exp(-dt / 0.12);
        if (Double.isNaN(sYaw)) { sYaw = yw; sPitch = pt2; sRoll = rl; }
        sYaw = (sYaw + (((yw - sYaw + 540) % 360) - 180) * a + 360) % 360;
        sPitch += (pt2 - sPitch) * a; sRoll += (((rl - sRoll + 540) % 360) - 180) * a;
        cyaw = sYaw; cpitch = clamp(sPitch, -89, 89); croll = sRoll;
    }

    /** Poloha cile (modul / operator) v m, nebo null. */
    public double[] targetPos(int t) {
        if (t == 0 && modValid) return en(modLat, modLon);
        if (t == 1 && opPos) return en(opLat, opLon);
        return null;
    }

    private void lookAt(double pe, double pn, double pu) {
        double hd = Math.hypot(pe - cx, pn - cy);
        cyaw = Math.atan2(pe - cx, pn - cy) / D2R;
        cpitch = Math.atan2(pu - cz, Math.max(0.01, hd)) / D2R;
        croll = 0;
    }

    private void wait(String s) { if (now() - msgUntil > -2500) msg(s); }

    private void camera(double dt) {
        if (mode == OPCAM) {
            if (opValid) geoCam(opLat, opLon, 1.5, opYaw, opPitch, opRoll, dt); else wait("Čekám na GPS a orientaci telefonu");
            return;
        }
        if (mode == MODCAM) {
            if (modValid) geoCam(modLat, modLon, modCamH, modYaw, modPitch, modRoll, dt); else wait("Čekám na polohu (GPS) modulu: " + modInfo);
            return;
        }
        if (mode == SPOT || mode == CHASE || mode == AIRVIEW) {
            AirTraffic.Track t = realPlane();
            double[] st = t != null ? t.state(System.currentTimeMillis()) : null;
            if (st == null || Double.isNaN(st[2])) { wait("Žádné letadlo v okolí – čekám na data ADS-B"); return; }
            double[] w = en(st[0], st[1]);
            double pe = w[0], pn = w[1], pu = st[2];
            double a = 1 - Math.exp(-dt / 0.6);
            if (mode == SPOT) {                                   // pozorovatel 10 m nad terenem, diva se na letadlo
                cx = spotE; cy = spotN; cz = ground(spotE, spotN) + 10;
                lookAt(pe, pn, pu);
            } else if (mode == CHASE) {                           // za letadlem, plynule
                double tx = pe - 160 * Math.sin(st[3] * D2R), ty = pn - 160 * Math.cos(st[3] * D2R), tz = pu + 35;
                if (Double.isNaN(rpE) || Math.abs(tx - cx) + Math.abs(ty - cy) > 3000) a = 1;
                cx += (tx - cx) * a; cy += (ty - cy) * a; cz += (tz - cz) * a;
                cz = Math.max(cz, ground(cx, cy) + 5);
                lookAt(pe, pn, pu);
            } else {                                              // nad letadlem a za nim, pohled pres letadlo na modul / operatora
                double[] tg = targetPos(target);
                if (tg == null) tg = targetPos(1 - target);
                if (tg == null) { wait("Cíl nemá polohu (modul bez GPS / telefon bez GPS)"); tg = new double[] { spotE, spotN }; }
                double tu = ground(tg[0], tg[1]);
                double dx = pe - tg[0], dy = pn - tg[1], dz = pu - tu, L = Math.sqrt(dx * dx + dy * dy + dz * dz);
                if (L < 1) L = 1;
                double back = 140, tx = pe + dx / L * back, ty = pn + dy / L * back, tz = pu + dz / L * back + 45;
                if (Double.isNaN(rpE) || Math.abs(tx - cx) + Math.abs(ty - cy) > 3000) a = 1;
                cx += (tx - cx) * a; cy += (ty - cy) * a; cz += (tz - cz) * a;
                cz = Math.max(cz, ground(cx, cy) + 5);
                lookAt(tg[0], tg[1], tu);
            }
            rpE = pe; rpN = pn; rpU = pu;
            return;
        }
        if (mode == FREE) return;
        if (reconCamera()) return;
        if (fig && figCtl) {                                                  // kamera za operátorem (dívá se přes něj, prostředek na očích)
            if (Double.isNaN(figCamYaw)) figCamYaw = figYaw;
            figCamYaw = (figCamYaw + (((figYaw - figCamYaw + 540) % 360) - 180) * (1 - Math.exp(-dt / 0.2)) + 360) % 360;
            double tx = figE - 3.6 * Math.sin(figCamYaw * D2R), ty = figN - 3.6 * Math.cos(figCamYaw * D2R), tz = figU + 2.4;
            double a = 1 - Math.exp(-dt / 0.1); if (Math.abs(tx - cx) + Math.abs(ty - cy) > 50) a = 1;
            cx += (tx - cx) * a; cy += (ty - cy) * a; cz += (tz - cz) * a; cz = Math.max(cz, ground(cx, cy) + 0.3);
            lookAt(figE + Math.sin(figCamYaw * D2R) * 2, figN + Math.cos(figCamYaw * D2R) * 2, figU + 1.4);
            return;
        }
        figCamYaw = Double.NaN;
        double sz = size(), eye = mode == HELI ? 2.4 : mode == PLANE ? 2.2 : mode == CAR ? 1.2 : mode == DRONE ? 0.05 : mode == WALK ? 1.6 : twoWheel() ? 1.5 : mode == JET ? 2.6 : sz * 0.35;
        final double mk = modelScale(); eye *= mk;
        if (view == 1) {                                     // kokpit / FPV: ridic a pilot sedi vlevo
            double fwd = (mode == HELI ? 3.55 : mode == CAR ? 0.05 : mode == PLANE ? 1.35 : mode == DRONE ? 0.16 : mode == WALK ? 0.12 : mode == BIKE ? 0.15 : mode == MOTO ? 0.25 : mode == JET ? 5.0 : sz * 0.45) * mk;
            double lat = (mode == CAR ? -0.37 : mode == PLANE ? -0.25 : 0) * mk;
            double up = (mode == HELI ? 2.35 : mode == CAR ? 1.15 : mode == PLANE ? 1.98 : mode == DRONE ? 0.055 : mode == RC ? 0.1 : mode == WALK ? 1.66 : mode == BIKE ? 1.62 : mode == MOTO ? 1.6 : mode == JET ? 2.95 : 0.3) * mk;
            double sr = Math.sin(roll * D2R), cr = Math.cos(roll * D2R), sp = Math.sin(pitch * D2R), cp = Math.cos(pitch * D2R);
            double y1 = lat * cr + up * sr, z1 = up * cr - lat * sr, x2 = fwd * cp - z1 * sp, z2 = fwd * sp + z1 * cp;
            double s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R);
            cx = e + x2 * s + y1 * c; cy = n + x2 * c - y1 * s; cz = u + z2;
            cyaw = yaw; cpitch = mode == WALK ? -lookPitch : pitch + (mode == DRONE ? 0 : mode == CAR ? -4 : -3); croll = roll;
            return;
        }
        double dist, hgt, yw;
        if (view == 2) {
            if (orbDist < 0) orbDist = Math.max(2, sz * 3);
            dist = orbDist * Math.cos(orbPitch * D2R); hgt = orbDist * Math.sin(orbPitch * D2R); yw = orbYaw;
        } else {
            dist = mode == HELI ? 20 : mode == PLANE ? 22 : mode == CAR ? 9.5 : mode == DRONE ? 2.2 : mode == WALK ? 3.4 : mode == BIKE ? 4.2 : mode == MOTO ? 5 : mode == JET ? 36 : Math.max(1.4, sz * 3.2);
            if (mk < 1) dist = Math.max(2.2, dist * mk * 1.4);                  // RC model: kamera blíž
            hgt = dist * (airplane() ? 0.22 : 0.38);
            if (mode == WALK) { double el = clamp(lookPitch + 6, -35, 75) * D2R; hgt = dist * Math.sin(el); dist *= Math.cos(el); }   // tah nahoru/dolu = vyska pohledu
            if (Double.isNaN(chaseYaw) || Math.abs(e - cx) + Math.abs(n - cy) > 500) chaseYaw = yaw;
            chaseYaw = (chaseYaw + (((yaw - chaseYaw + 540) % 360) - 180) * (1 - Math.exp(-dt / 0.18)) + 360) % 360;   // drzi smer vozidla
            yw = chaseYaw;
            if (mode == WALK) dist = walkCamDist(dist, yw);
        }
        double tx = e - dist * Math.sin(yw * D2R), ty = n - dist * Math.cos(yw * D2R), tz = u + eye + hgt;
        double a = view == 2 || mode == WALK ? 1 : 1 - Math.exp(-dt / 0.12);
        if (Math.abs(tx - cx) + Math.abs(ty - cy) > 500) a = 1;
        cx += (tx - cx) * a; cy += (ty - cy) * a; cz += (tz - cz) * a;
        cz = Math.max(cz, ground(cx, cy) + 0.3);
        double lz = u + eye * 0.7, hd = Math.hypot(e - cx, n - cy);
        cyaw = Math.atan2(e - cx, n - cy) / D2R;
        cpitch = Math.atan2(lz - cz, Math.max(0.01, hd)) / D2R;
        croll = 0;
    }

    // ------------------------------------------------------------ projekce

    private void setupCam() {
        sY = Math.sin(cyaw * D2R); cY = Math.cos(cyaw * D2R); sP = Math.sin(cpitch * D2R); cP = Math.cos(cpitch * D2R);
        sR = Math.sin(croll * D2R); cR = Math.cos(croll * D2R);
        F = (H / 2.0) / Math.tan((mode == OPCAM || mode == MODCAM ? 24 : 30) * D2R);      // telefonni kamery maji uzsi zaber
    }

    private final float[] pt = new float[3];

    /** Bod (vychod, sever od startu, vyska n. m.) na obrazovku; false = za kamerou. */
    private boolean proj(double ee, double nn, double hh, float[] out) {
        double dx = ee - cx, dy = nn - cy, dz = hh - cz;
        double zc = dx * sY * cP + dy * cY * cP + dz * sP;
        if (zc < 0.08) return false;
        double x = dx * cY - dy * sY, y = -dx * sY * sP - dy * cY * sP + dz * cP;
        double X = F * x / zc, Y = F * y / zc;
        double Xr = X * cR - Y * sR, Yr = X * sR + Y * cR;
        out[0] = (float) (W / 2.0 + Xr); out[1] = (float) (H / 2.0 - Yr); out[2] = (float) zc;
        return true;
    }

    private static final double NEAR = 0.08;

    /** Do souradnic kamery: {vpravo, nahoru, hloubka}. */
    private void toCam(double ee, double nn, double hh, double[] o, int k) {
        double dx = ee - cx, dy = nn - cy, dz = hh - cz;
        o[k + 2] = dx * sY * cP + dy * cY * cP + dz * sP;
        o[k] = dx * cY - dy * sY; o[k + 1] = -dx * sY * sP - dy * cY * sP + dz * cP;
    }

    /** Z kamery na obrazovku (hloubka musi byt >= NEAR). */
    private void scr(double x, double y, double z, float[] out, int k) {
        double X = F * x / z, Y = F * y / z;
        out[k] = (float) (W / 2.0 + X * cR - Y * sR); out[k + 1] = (float) (H / 2.0 - (X * sR + Y * cR));
    }

    // ---- hrubý hloubkovy buffer terenu (1 bunka = ZS px): co je za kopcem, se nekresli
    private static final int ZS = 8;
    private float[] zb = new float[0];
    private int zw, zh;

    private void zbReset() {
        zw = W / ZS + 1; zh = H / ZS + 1;
        if (zb.length < zw * zh) zb = new float[zw * zh];
        java.util.Arrays.fill(zb, 0, zw * zh, Float.MAX_VALUE);
    }

    /** Trojuhelnik terenu do hloubkoveho bufferu (interpolace 1/z). */
    private void zbTri(float x0, float y0, double z0, float x1, float y1, double z1, float x2, float y2, double z2) {
        double area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
        if (Math.abs(area) < 1e-3) return;
        int c0 = Math.max(0, (int) (Math.min(x0, Math.min(x1, x2)) / ZS)), c1 = Math.min(zw - 1, (int) (Math.max(x0, Math.max(x1, x2)) / ZS));
        int r0 = Math.max(0, (int) (Math.min(y0, Math.min(y1, y2)) / ZS)), r1 = Math.min(zh - 1, (int) (Math.max(y0, Math.max(y1, y2)) / ZS));
        if (c1 < c0 || r1 < r0) return;
        double i0 = 1 / z0, i1 = 1 / z1, i2 = 1 / z2;
        for (int r = r0; r <= r1; r++) {
            float py = r * ZS + ZS / 2f;
            for (int cc = c0; cc <= c1; cc++) {
                float px = cc * ZS + ZS / 2f;
                double w0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) / area;
                double w1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) / area;
                double w2 = 1 - w0 - w1;
                if (w0 < -0.02 || w1 < -0.02 || w2 < -0.02) continue;
                float z = (float) (1 / (w0 * i0 + w1 * i1 + w2 * i2));
                int k = r * zw + cc;
                if (z < zb[k]) zb[k] = z;
            }
        }
    }

    /** Je bod (obrazovka, hloubka) schovany za terenem? */
    private boolean hidden(float sx, float sy, double z) {
        if (sx < 0 || sy < 0 || sx >= W || sy >= H || zb.length == 0) return false;
        int c0 = (int) (sx / ZS), r0 = (int) (sy / ZS);
        float t = zb[r0 * zw + c0];
        if (t == Float.MAX_VALUE) return false;
        return z > t * 1.05 + 6;
    }

    /** Projekce s kontrolou zakryti terenem. */
    private boolean projVis(double ee, double nn, double hh, float[] out) {
        return proj(ee, nn, hh, out) && !hidden(out[0], out[1], out[2]);
    }

    // ---- mnohouhelnik orezany predni rovinou kamery -> Path (budovy blizko kamery nezmizi)
    private double[] pc = new double[96], qc = new double[96];
    private final float[] sp2 = new float[2];

    /** Body (e, n, h) -> orezany mnohouhelnik v pth; false = cely za kamerou. maxZ = nejvzdalenejsi hloubka. */
    private boolean polyPath(double[] es, double[] ns, double[] hs, int k) {
        if (pc.length < k * 6 + 6) { pc = new double[k * 6 + 6]; qc = new double[k * 6 + 6]; }
        for (int i = 0; i < k; i++) toCam(es[i], ns[i], hs[i], pc, i * 3);
        int m = 0;
        for (int i = 0; i < k; i++) {
            int j = (i + 1) % k;
            double za = pc[i * 3 + 2], zb2 = pc[j * 3 + 2];
            boolean ina = za >= NEAR, inb = zb2 >= NEAR;
            if (ina) { qc[m * 3] = pc[i * 3]; qc[m * 3 + 1] = pc[i * 3 + 1]; qc[m * 3 + 2] = za; m++; }
            if (ina != inb) {
                double t = (NEAR - za) / (zb2 - za);
                qc[m * 3] = pc[i * 3] + (pc[j * 3] - pc[i * 3]) * t; qc[m * 3 + 1] = pc[i * 3 + 1] + (pc[j * 3 + 1] - pc[i * 3 + 1]) * t; qc[m * 3 + 2] = NEAR; m++;
            }
        }
        if (m < 3) return false;
        pth.reset();
        for (int i = 0; i < m; i++) {
            scr(qc[i * 3], qc[i * 3 + 1], qc[i * 3 + 2], sp2, 0);
            if (i == 0) pth.moveTo(sp2[0], sp2[1]); else pth.lineTo(sp2[0], sp2[1]);
        }
        pth.close();
        return true;
    }

    private boolean projDir(double az, double el, float[] out) {
        double far = 1e6;
        return proj(cx + far * Math.cos(el * D2R) * Math.sin(az * D2R), cy + far * Math.cos(el * D2R) * Math.cos(az * D2R), cz + far * Math.sin(el * D2R), out);
    }

    // ------------------------------------------------------------ dotyk: tazeni = rozhled / obihani, dva prsty = vzdalenost

    private float tx0, ty0; private double pd0 = -1;

    @Override
    public boolean onTouchEvent(MotionEvent ev) {
        int a = ev.getAction() & MotionEvent.ACTION_MASK;
        if (camMode(mode)) return true;                              // kamerove rezimy rizeni dat (letadlo, telefon, modul)
        doorTouch(ev, a);
        if (ev.getPointerCount() >= 2) {
            double dd = Math.hypot(ev.getX(0) - ev.getX(1), ev.getY(0) - ev.getY(1));
            if (pd0 > 0 && dd > 10) {
                double f = pd0 / dd;
                if (mode != FREE) { if (orbDist < 0) orbDist = size() * 3; orbDist = clamp(orbDist * f, 0.5, 2000); view = 2; }
            }
            pd0 = dd;
            return true;
        }
        if (a == MotionEvent.ACTION_DOWN) { tx0 = ev.getX(); ty0 = ev.getY(); pd0 = -1; }
        else if (a == MotionEvent.ACTION_MOVE) {
            float dx = ev.getX() - tx0, dy = ev.getY() - ty0;
            tx0 = ev.getX(); ty0 = ev.getY();
            if (mode == FREE) { cyaw = (cyaw - dx * 0.25 + 360) % 360; cpitch = clamp(cpitch + dy * 0.25, -89, 89); }
            else if (mode == WALK && view != 2) { yaw = (yaw + dx * 0.25 + 360) % 360; lookPitch = clamp(lookPitch + dy * 0.15, -60, 70); }   // jako v dome: tah = rozhlednout
            else { view = 2; orbYaw = (orbYaw + dx * 0.4 + 360) % 360; orbPitch = clamp(orbPitch + dy * 0.3, -5, 85); }
        } else if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_POINTER_UP) pd0 = -1;
        return true;
    }

    /** Pri prepnuti na obihani: zacni za vozidlem. */
    public void viewChanged() {
        sYaw = Double.NaN;
        if (view == 2) { orbYaw = yaw; orbPitch = 20; orbDist = -1; }

    }

    private long now() { return SystemClock.uptimeMillis(); }

    // ------------------------------------------------------------ kresleni

    @Override
    protected void onDraw(Canvas c) {
        try { frame(c); lastError = null; }
        catch (Throwable t) {                                      // chyba v jednom snimku nesmi shodit aplikaci
            lastError = t.getClass().getSimpleName() + ": " + t.getMessage();
            c.drawColor(0xFF101418);
            txt.setTextSize(13 * d);
            c.drawText("Chyba simulace: " + lastError, 10 * d, H / 2f, txt);
            txt.setTextSize(12 * d);
            postInvalidateDelayed(500);
        }
    }

    private void frame(Canvas c) {
        W = getWidth(); H = getHeight();
        long now = SystemClock.uptimeMillis();
        double dt = lastT == 0 ? 0.016 : Math.min(0.1, (now - lastT) / 1000.0);
        lastT = now;
        fps = fps * 0.9f + (float) (1 / Math.max(0.005, dt)) * 0.1f;
        if (Double.isNaN(h0)) {                                   // vyska startu: az prijdou vyskova data (prvnich 10 s se vozidlo posadi znovu)
            double h = dem.heightWorld(ox / 32, oy / 32);
            if (!Double.isNaN(h)) { h0 = h; if (now - startedAt() < 10000 && Math.hypot(e, n) < 5) { u = Math.max(u, ground(e, n)); if (mode == FREE) cz = Math.max(cz, h + 60); } }
        }
        int sub = (int) Math.ceil(dt / 0.02);
        for (int i = 0; i < sub; i++) step(dt / sub);
        camera(dt);
        setupCam();
        if (gl != null && gl.error != null) {                     // OpenGL selhalo: zpet na kresleni platnem
            glFail = gl.error; gl.setVisibility(View.GONE); gl = null;
        }
        sky(c);
        zbReset();
        drawGround(c);
        if (gl != null) skyDots(c);
        osmVisible();
        gs = glF; Model3D.gl = glF;                                     // OpenGL: 3D do GPU, na platno jen popisky a HUD
        try {
            if (roadsOn) drawRoads(c);
            drawRoute(c);
            shadow(c);
            drawScene(c);
            if (airOn) drawPlanes(c);
            drawTransit(c, dt);
        } finally { gs = null; Model3D.gl = null; }
        if (glF != null) {
            gl.submit(glF, W, H, F, cyaw, cpitch, croll, glNear, Math.max(glFar, 4000), glFog0, glFog1);
            glF = null;
        }
        hud(c, now);
        drawPlacement(c);
        sound(dt);
        long spent = SystemClock.uptimeMillis() - now, frameMs = detail == 0 ? 50 : detail == 2 ? 16 : 33;   // 20 / 30 / 60 snimku/s
        postInvalidateDelayed(Math.max(1, frameMs - spent));
    }

    // ------------------------------------------------------------ zvuk: zdroj vozidla a nejblizsi skutecne letadlo
    private int gear = 1;
    private double prevVehDist = Double.NaN, prevJetDist = Double.NaN, carRpm = 800;

    private void sound(double dt) {
        SimAudio a = audio;
        if (a == null) return;
        // vozidlo
        SimAudio.Src v = a.veh;
        if (mode == FREE || camMode(mode)) v.type = SimAudio.NONE;
        else {
            double sz = size(), sx = e, sy = n, sz2 = u + sz * 0.25;
            double dist = Math.sqrt((sx - cx) * (sx - cx) + (sy - cy) * (sy - cy) + (sz2 - cz) * (sz2 - cz));
            boolean inside = view == 1;
            double ref = mode == CAR ? 4 : mode == PLANE ? 15 : mode == JET ? 60 : mode == MOTO ? 6 : mode == DRONE ? 1.5 : mode == RC ? 1.0 : 0.8;
            double gain = inside ? (mode == CAR ? 0.55 : mode == PLANE ? 0.9 : mode == JET ? 0.6 : 0.8) : Math.min(1, ref / Math.max(0.3, dist));
            double rr = Double.isNaN(prevVehDist) || dt <= 0 ? 0 : (dist - prevVehDist) / dt;
            prevVehDist = dist;
            v.doppler = inside ? 1 : (float) clamp(343 / (343 + clamp(rr, -150, 150)), 0.6, 1.6);
            v.pan = inside ? 0 : (float) Math.sin((Math.atan2(sx - cx, sy - cy) / D2R - cyaw) * D2R);
            v.muffle = (float) (inside ? (mode == CAR ? 0.65 : 0.35) : clamp(dist / 400, 0, 0.85));
            v.speed = (float) Math.abs(spd);
            v.slip = mode == CAR || mode == RC ? slip : 0;
            v.stall = airplane() && !onGround && spd < (mode == JET ? 66 : rcModel() ? RC_VS[rcType] : 27) ? 1 : 0;
            switch (mode) {
                case CAR: {                                          // automat: 6 rychlosti, radi podle plynu
                    double[] ratio = { 0, 3.6, 2.1, 1.45, 1.1, 0.87, 0.7 };
                    double thrIn = Math.max(0, ly), wheel = Math.abs(spd) / 0.32 * 60 / (2 * Math.PI) * 4.0;
                    double up = 2400 + 3000 * thrIn, down = 1300 + 800 * thrIn;
                    double r0 = wheel * ratio[gear];
                    if (r0 > up && gear < 6) gear++; else if (r0 < down && gear > 1) gear--;
                    double target = Math.max(800 + 2600 * thrIn * (Math.abs(spd) < 2 ? 1 : 0), wheel * ratio[gear]);
                    carRpm += (Math.min(6800, target) - carRpm) * Math.min(1, dt * 8);
                    v.rpm = (float) carRpm; v.load = (float) (0.15 + 0.85 * thrIn); v.small = 0;
                    v.type = SimAudio.CAR;
                    break;
                }
                case RC: case ROBOT:
                    v.type = SimAudio.ELECTRIC; v.small = mode == RC ? 1 : 0; v.load = (float) Math.abs(ly); v.rpm = 0;
                    break;
                case DRONE: {
                    boolean off = onGround && ly <= 0.05 && Math.hypot(ve_, vn_) < 0.1;
                    double tilt = Math.max(Math.abs(pitch), Math.abs(roll));
                    double thrust = clamp(1 + ly * 0.5 + tilt / 60, 0.4, 1.8);
                    v.type = off ? SimAudio.NONE : SimAudio.DRONE;
                    v.rpm = (float) (175 * Math.sqrt(thrust)); v.load = (float) clamp(thrust - 0.4, 0, 1);
                    break;
                }
                case MOTO: {                                         // jednovalec: otacky podle rychlosti a plynu (5 stupnu)
                    double vv = Math.abs(spd), gearV = vv < 8 ? 8 : vv < 16 ? 16 : vv < 25 ? 25 : vv < 35 ? 35 : 55;
                    double target = 1300 + 7500 * Math.min(1, vv / gearV) * (0.6 + 0.4 * Math.max(0, ly));
                    carRpm += (target - carRpm) * Math.min(1, dt * 8);
                    v.rpm = (float) carRpm; v.load = (float) (0.2 + 0.8 * Math.max(0, ly)); v.small = 0; v.type = SimAudio.CAR;
                    break;
                }
                case HELI:
                    v.type = SimAudio.PROP; v.rpm = (float) (rotorRps * 130); v.load = (float) (0.4 + 0.6 * Math.abs(ly)); v.small = 0;
                    break;
                case JET:
                    v.type = SimAudio.JET; v.rpm = (float) (0.3 + 0.7 * thr); v.load = (float) thr;
                    break;
                case PLANE:
                    v.type = SimAudio.PROP; v.rpm = (float) (600 + 1900 * thr + 200 * Math.min(1, spd / 60));     // Lycoming: volnobeh ~600, max ~2700 v.load = (float) thr;
                    break;
                default: v.type = SimAudio.NONE;
            }
            v.gain = (float) gain;
        }
        // nejblizsi skutecne letadlo do 15 km (proudove)
        SimAudio.Src j = a.jet;
        AirTraffic.Track best = null; double bd = 15000;
        if (airOn) for (AirTraffic.Track t : air.tracks()) {
            if (t.last == null || t.last.ground || System.currentTimeMillis() - t.t > 90000) continue;
            double[] st = t.state(System.currentTimeMillis());
            if (Double.isNaN(st[2])) continue;
            double[] w = en(st[0], st[1]);
            double dd = Math.sqrt((w[0] - cx) * (w[0] - cx) + (w[1] - cy) * (w[1] - cy) + (st[2] - cz) * (st[2] - cz));
            if (dd < bd) { bd = dd; best = t; }
        }
        if (best == null) { j.type = SimAudio.NONE; prevJetDist = Double.NaN; }
        else {
            double[] st = best.state(System.currentTimeMillis()), w = en(st[0], st[1]);
            double rr = Double.isNaN(prevJetDist) || dt <= 0 ? 0 : (bd - prevJetDist) / dt;
            prevJetDist = bd;
            j.type = SimAudio.JET;
            j.gain = (float) Math.min(0.9, 300 / Math.max(50, bd));
            j.doppler = (float) clamp(343 / (343 + clamp(rr, -250, 250)), 0.5, 2);
            j.pan = (float) Math.sin((Math.atan2(w[0] - cx, w[1] - cy) / D2R - cyaw) * D2R);
            j.muffle = (float) clamp(bd / 4000, 0.3, 0.92);
        }
    }

    private long started;
    private long startedAt() { if (started == 0) started = SystemClock.uptimeMillis(); return started; }

    private double[] sunAE = { 180, 35 }, moonAE;
    private long skyAt;

    private void sky(Canvas c) {
        long t = System.currentTimeMillis();
        if (t - skyAt > 20000) { skyAt = t; sunAE = Sky.sun(t, lat0, lon0); moonAE = Sky.moon(t, lat0, lon0); }
        int skyTop = 0xFF2C6CB0, skyHor = 0xFF9CC4E4, groundCol = 0xFF7A8A74;   // vzdy denni barvy (bez zatmavovani), za dosahem dlazdic opar
        if (gl != null) { c.drawColor(0, android.graphics.PorterDuff.Mode.CLEAR); return; }   // obloha a teren v OpenGL pod timto platnem
        c.drawColor(groundCol);
        float[] a = new float[3], b = new float[3], s = new float[3];
        boolean ok1 = projDir(cyaw - 40, 0, a), ok2 = projDir(cyaw + 40, 0, b), okS = projDir(cyaw, 45, s);
        if (ok1 && ok2) {
            double dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy);
            if (L < 1e-3) return;
            dx /= L; dy /= L;
            double nx = dy, ny = -dx;                                 // normala
            if (okS ? (s[0] - a[0]) * nx + (s[1] - a[1]) * ny < 0 : ny > 0) { nx = -nx; ny = -ny; }
            double big = 4 * Math.max(W, H);
            pth.reset();
            pth.moveTo((float) (a[0] - dx * big), (float) (a[1] - dy * big));
            pth.lineTo((float) (a[0] + dx * big), (float) (a[1] + dy * big));
            pth.lineTo((float) (a[0] + dx * big + nx * big), (float) (a[1] + dy * big + ny * big));
            pth.lineTo((float) (a[0] - dx * big + nx * big), (float) (a[1] - dy * big + ny * big));
            pth.close();
            p.setStyle(Paint.Style.FILL);
            p.setShader(new android.graphics.LinearGradient(a[0], a[1], (float) (a[0] + nx * H * 0.6), (float) (a[1] + ny * H * 0.6), skyHor, skyTop, Shader.TileMode.CLAMP));
            c.drawPath(pth, p);
            p.setShader(null);
        } else if (cpitch > 0) c.drawColor(skyTop);
        // slunce a mesic: jen jednoduche body na skutecne poloze na obloze
        if (sunAE[1] > -2 && projDir(sunAE[0], sunAE[1], s)) {
            p.setStyle(Paint.Style.FILL); p.setColor(0xFFFFE082); c.drawCircle(s[0], s[1], 9 * d, p);
        }
        if (moonAE != null && moonAE[1] > -2 && projDir(moonAE[0], moonAE[1], s)) {
            p.setStyle(Paint.Style.FILL); p.setColor(0xFFECEFF1); c.drawCircle(s[0], s[1], 7 * d, p);
        }
    }

    /** Slunce a mesic nad terenem z OpenGL (schovane za kopcem podle hloubkoveho bufferu). */
    private void skyDots(Canvas c) {
        float[] s = new float[3];
        if (sunAE[1] > -2 && projDir(sunAE[0], sunAE[1], s) && !hidden(s[0], s[1], 1e7)) { p.setStyle(Paint.Style.FILL); p.setColor(0xFFFFE082); c.drawCircle(s[0], s[1], 9 * d, p); }
        if (moonAE != null && moonAE[1] > -2 && projDir(moonAE[0], moonAE[1], s) && !hidden(s[0], s[1], 1e7)) { p.setStyle(Paint.Style.FILL); p.setColor(0xFFECEFF1); c.drawCircle(s[0], s[1], 7 * d, p); }
    }

    /** OpenGL teren (beta) – null = klasicke kresleni na platno. */
    public GlTerrain gl;
    private String glFail;
    /** Snimek GL pro scenu (budovy, silnice, modely) – jen behem kresleni sceny. */
    private GlTerrain.Frame gs;
    private double glNear, glFar, glFog0, glFog1;
    private GlTerrain.Frame glF;

    // ---- teren s dlazdicemi
    private TileCache.Source src;
    private final List<double[]> tileList = new ArrayList<double[]>();

    private double th(double ee, double nn) { return ground(ee, nn); }

    private void drawGround(Canvas c) {
        src = aerial ? TileCache.aerialFor(lat0, lon0) : TileCache.OSM;
        tiles.setFocus(lat(cy), lon(cx), cyaw);                          // nacitat od kamery, pred ni drive nez do stran
        int maxL = src.maxZoom, root = Math.max(TileCache.FAR_MIN, Math.min(TileCache.minLevel(src), 10));   // hrube dlazdice daleko (ne jen z17)
        double agl = Math.max(0, cz - ground(cx, cy));
        double rmax = clamp(1500 + agl * 15, 1500, 30000) * (detail == 0 ? 0.6 : detail == 2 ? 1.3 : 1);
        int cap = Math.min(220, TileCache.MEM / 2);
        collectAll(root, maxL, rmax, lodHold);
        if (tileList.size() > cap) {                                        // prilis mnoho: hrubsi hned (ne diry)
            for (int pass = 0; pass < 3 && tileList.size() > cap; pass++) { lodHold *= 1.35; collectAll(root, maxL, rmax, lodHold); }
        } else if (tileList.size() < cap * 0.55 && lodHold > 320) {
            lodHold = Math.max(320, lodHold / 1.05);                         // zjemnovat pomalu (bez blikani mezi urovnemi)
        }
        Collections.sort(tileList, new Comparator<double[]>() { public int compare(double[] a, double[] b) { return Double.compare(a[3], b[3]); } });
        int lim = Math.min(tileList.size(), cap);
        glF = gl != null ? gl.begin() : null;
        if (glF != null) { glF.oe = cx; glF.on = cy; glF.ou = cz; }
        for (int i = lim - 1; i >= 0; i--) {                              // od nejvzdalenejsi
            double[] t = tileList.get(i);
            drawTileAt(c, (int) t[0], (int) t[1], (int) t[2], t[3]);
        }
        if (glF != null) { glNear = agl < 5 ? 0.08 : clamp(agl * 0.02, 0.25, 20); glFar = Math.max(rmax * 1.6, agl * 3) + 2000; glFog0 = rmax * 0.55; glFog1 = rmax * 1.05; }
    }

    private void collectAll(int root, int maxL, double rmax, double lod) {
        lodPx = lod;
        tileList.clear();
        double ts0 = 256.0 * (1 << (20 - root));                         // dlazdice root v px z20
        double camX = wx(cx), camY = wy(cy), rpx = rmax * k20;
        int x0 = (int) Math.floor((camX - rpx) / ts0), x1 = (int) Math.floor((camX + rpx) / ts0);
        int y0 = (int) Math.floor((camY - rpx) / ts0), y1 = (int) Math.floor((camY + rpx) / ts0);
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) collect(root, x, y, maxL, rmax);
    }

    private void collect(int lvl, int tx, int ty, int maxL, double rmax) {
        double ts = 256.0 * (1 << (20 - lvl)), L = ts / k20;
        double e0 = (tx * ts - ox) / k20, n0 = -(ty * ts - oy) / k20;     // severozapadni roh
        double ne = clamp(cx, e0, e0 + L), nn = clamp(cy, n0 - L, n0);
        double hd = Math.hypot(ne - cx, nn - cy);
        if (hd > rmax) return;
        double dist = Math.hypot(hd, cz - ground(ne, nn));
        // za kamerou (vsechny rohy): preskocit
        boolean any = false;
        double[][] cs = { { e0, n0 }, { e0 + L, n0 }, { e0 + L, n0 - L }, { e0, n0 - L } };
        for (double[] q : cs) if ((q[0] - cx) * sY * cP + (q[1] - cy) * cY * cP + (ground(q[0], q[1]) - cz) * sP > -L) { any = true; break; }
        if (!any) return;
        if (F * L / Math.max(1, dist) > lodPx && lvl < maxL) {
            for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) collect(lvl + 1, tx * 2 + i, ty * 2 + j, maxL, rmax);
            return;
        }
        tileList.add(new double[] { lvl, tx, ty, dist });
    }

    private int gLvl, gTx, gTy;
    private double lodPx = 320, lodHold = 320;

    private void drawTileAt(Canvas c, int lvl, int tx, int ty, double dist) {
        gLvl = lvl; gTx = tx; gTy = ty;
        double ts = 256.0 * (1 << (20 - lvl)), L = ts / k20;
        double e0 = (tx * ts - ox) / k20, n0 = -(ty * ts - oy) / k20;
        Bitmap b = tiles.get(src, lvl, tx, ty, dist);
        float sl = 0, st = 0, sr = 256, sb = 256;
        if (b == null) {
            for (int up = 1; up <= 7 && lvl - up >= TileCache.FAR_MIN; up++) {
                Bitmap pb = tiles.peek(src, lvl - up, tx >> up, ty >> up);
                if (pb == null) continue;
                float s = pb.getWidth() / (float) (1 << up);
                sl = (tx & ((1 << up) - 1)) * s; st = (ty & ((1 << up) - 1)) * s; sr = sl + s; sb = st + s;
                b = pb;
                break;
            }
            if (b == null) return;
        } else { sr = b.getWidth(); sb = b.getHeight(); }
        mesh(c, b, sl, st, sr, sb, e0, n0, L, dist);
    }

    private final java.util.LinkedHashMap<Bitmap, BitmapShader> shaders = new java.util.LinkedHashMap<Bitmap, BitmapShader>(256, 0.75f, true) {
        protected boolean removeEldestEntry(java.util.Map.Entry<Bitmap, BitmapShader> e) { return size() > 300; }
    };
    private float[] mv = new float[0], mt = new float[0];
    private int[] mc = new int[0];
    private short[] mi = new short[0];
    private double[] mcam = new double[0];
    private Boolean hw;
    private int nvOut;

    private boolean meshOk(Canvas c) {
        if (CompatAccess.sdk() >= 29) return true;
        if (hw == null) { try { hw = (Boolean) Canvas.class.getMethod("isHardwareAccelerated").invoke(c); } catch (Throwable t) { hw = Boolean.FALSE; } }
        return !hw;
    }

    /** Novy vrchol sitě (orez predni rovinou): interpolace mezi a a b v pomeru t. */
    private int addVert(int a, int b, double t) {
        int k = nvOut++;
        if (mv.length < (k + 1) * 2) { mv = java.util.Arrays.copyOf(mv, (k + 16) * 2); mt = java.util.Arrays.copyOf(mt, (k + 16) * 2); mc = java.util.Arrays.copyOf(mc, k + 16); mcam = java.util.Arrays.copyOf(mcam, (k + 16) * 3); }
        for (int q = 0; q < 3; q++) mcam[k * 3 + q] = mcam[a * 3 + q] + (mcam[b * 3 + q] - mcam[a * 3 + q]) * t;
        mcam[k * 3 + 2] = NEAR;
        mt[k * 2] = (float) (mt[a * 2] + (mt[b * 2] - mt[a * 2]) * t); mt[k * 2 + 1] = (float) (mt[a * 2 + 1] + (mt[b * 2 + 1] - mt[a * 2 + 1]) * t);
        int ga = mc[a] & 255, gb = mc[b] & 255, g = (int) (ga + (gb - ga) * t);
        mc[k] = 0xFF000000 | (g << 16) | (g << 8) | g;
        scr(mcam[k * 3], mcam[k * 3 + 1], NEAR, mv, k * 2);
        return k;
    }

    private int ni;
    private void tri(int a, int b, int cc) {
        if (mi.length < ni + 12) mi = java.util.Arrays.copyOf(mi, mi.length * 2 + 24);
        int[] v = { a, b, cc };
        int inCnt = 0;
        for (int x : v) if (mcam[x * 3 + 2] >= NEAR) inCnt++;
        if (inCnt == 0) return;
        if (inCnt == 3) { emit(a, b, cc); return; }
        // orez: Sutherland–Hodgman na z >= NEAR
        int[] out = new int[4]; int m = 0;
        for (int i = 0; i < 3; i++) {
            int p0 = v[i], p1 = v[(i + 1) % 3];
            double z0 = mcam[p0 * 3 + 2], z1 = mcam[p1 * 3 + 2];
            if (z0 >= NEAR) out[m++] = p0;
            if ((z0 >= NEAR) != (z1 >= NEAR)) out[m++] = addVert(p0, p1, (NEAR - z0) / (z1 - z0));
        }
        for (int i = 1; i + 1 < m; i++) emit(out[0], out[i], out[i + 1]);
    }

    private void emit(int a, int b, int cc) {
        mi[ni++] = (short) a; mi[ni++] = (short) b; mi[ni++] = (short) cc;
        zbTri(mv[a * 2], mv[a * 2 + 1], mcam[a * 3 + 2], mv[b * 2], mv[b * 2 + 1], mcam[b * 3 + 2], mv[cc * 2], mv[cc * 2 + 1], mcam[cc * 3 + 2]);
    }

    /**
     * Dlazdice jako sit trojuhelniku na terenu: trojuhelniky od vzdalenejsich k blizsim (kopec nezakryje to, co je pred nim),
     * orez predni rovinou kamery (zadne diry pod kamerou), zapis do hloubkoveho bufferu.
     */
    private void mesh(Canvas c, Bitmap b, float sl, float st, float sr, float sb, double e0, double n0, double L, double dist) {
        int m = dist < L * 2 ? 8 : dist < L * 6 ? 4 : 2;
        float[] gh = terrainOn ? grid.get(gLvl, gTx, gTy, m) : null;
        double hDef = Double.isNaN(h0) ? 0 : h0;
        final GlTerrain.Frame gf = glF;
        int go = gf != null ? gf.reserve(m) : 0;
        float bw = b.getWidth(), bh = b.getHeight();
        if (gf == null && !meshOk(c)) {
            float[] q = new float[8], sp = { sl, st, sr, st, sr, sb, sl, sb };
            double[][] cs = { { e0, n0 }, { e0 + L, n0 }, { e0 + L, n0 - L }, { e0, n0 - L } };
            int[] gi = { 0, m, (m + 1) * (m + 1) - 1, m * (m + 1) };
            double[] zz = new double[4];
            for (int i = 0; i < 4; i++) {
                double h = gh == null || Float.isNaN(gh[gi[i]]) ? hDef : gh[gi[i]];
                if (!proj(cs[i][0], cs[i][1], h, pt)) return;
                q[i * 2] = pt[0]; q[i * 2 + 1] = pt[1]; zz[i] = pt[2];
            }
            if (!mx.setPolyToPoly(sp, 0, q, 0, 4)) return;
            zbTri(q[0], q[1], zz[0], q[2], q[3], zz[1], q[4], q[5], zz[2]); zbTri(q[0], q[1], zz[0], q[4], q[5], zz[2], q[6], q[7], zz[3]);
            c.save();
            pth.reset(); pth.moveTo(q[0], q[1]); pth.lineTo(q[2], q[3]); pth.lineTo(q[4], q[5]); pth.lineTo(q[6], q[7]); pth.close();
            c.clipPath(pth);
            c.drawBitmap(b, mx, tilePaint);
            c.restore();
            return;
        }
        int nv = (m + 1) * (m + 1);
        if (mv.length < nv * 2) { mv = new float[nv * 2 + 64]; mt = new float[nv * 2 + 64]; mc = new int[nv + 32]; mcam = new double[nv * 3 + 96]; }
        double sa = sunAE[0] * D2R, se = Math.max(5, sunAE[1]) * D2R;
        double lx = Math.cos(se) * Math.sin(sa), ly = Math.cos(se) * Math.cos(sa), lz = Math.sin(se);
        float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
        double fog = clamp((dist - 1200) / 1500, 0, 0.6);
        boolean any = false, allFront = true;
        for (int j = 0; j <= m; j++) for (int i = 0; i <= m; i++) {
            int v = j * (m + 1) + i;
            double ee = e0 + L * i / m, nn = n0 - L * j / m, h = gh == null || Float.isNaN(gh[v]) ? hDef : gh[v];
            toCam(ee, nn, h, mcam, v * 3);
            if (gf != null) {
                int o = go + v * 5;
                gf.v[o] = (float) (ee - cx); gf.v[o + 1] = (float) (nn - cy); gf.v[o + 2] = (float) (h - cz);
                gf.v[o + 3] = (sl + (sr - sl) * i / m) / bw; gf.v[o + 4] = (st + (sb - st) * j / m) / bh;
            }
            double z = mcam[v * 3 + 2];
            if (z >= NEAR) {
                scr(mcam[v * 3], mcam[v * 3 + 1], z, mv, v * 2);
                any = true;
                minx = Math.min(minx, mv[v * 2]); maxx = Math.max(maxx, mv[v * 2]); miny = Math.min(miny, mv[v * 2 + 1]); maxy = Math.max(maxy, mv[v * 2 + 1]);
            } else { mv[v * 2] = W / 2f; mv[v * 2 + 1] = H / 2f; allFront = false; }
            mt[v * 2] = sl + (sr - sl) * i / m; mt[v * 2 + 1] = st + (sb - st) * j / m;
            mc[v] = 0xFFFFFFFF;                                                 // bez stinovani podle slunce
        }
        if (!any || allFront && (maxx < 0 || minx > W || maxy < 0 || miny > H)) return;     // mimo obrazovku
        nvOut = nv; ni = 0;
        // poradi: od vzdalenejsi strany dlazdice ke kamere
        boolean camNorth = cy > n0 - L / 2, camEast = cx > e0 + L / 2;
        for (int jj = 0; jj < m; jj++) {
            int j = camNorth ? m - 1 - jj : jj;
            for (int ii = 0; ii < m; ii++) {
                int i = camEast ? ii : m - 1 - ii;
                int a = j * (m + 1) + i, bb = a + 1, cc = a + m + 1, dd = cc + 1;
                tri(a, bb, cc); tri(bb, dd, cc);
            }
        }
        if (ni == 0) return;
        if (gf != null) { gf.commit(b, m); return; }                       // kresli GPU (hloubka uz v zb pro popisky)
        BitmapShader bs = shaders.get(b);                                   // bez nove alokace kazdy snimek
        if (bs == null) { bs = new BitmapShader(b, Shader.TileMode.CLAMP, Shader.TileMode.CLAMP); shaders.put(b, bs); }
        meshPaint.setShader(bs);
        c.drawVertices(Canvas.VertexMode.TRIANGLES, nvOut * 2, mv, 0, mt, 0, null, 0, mi, 0, ni, meshPaint);
    }

    // ---- OSM
    private final List<OsmLayer.Tile> osmTiles = new ArrayList<OsmLayer.Tile>();
    private double osmR;
    private static final int[] ROAD_COL = { 0xF0F2A65A, 0xF0F7D06B, 0xF0F9E79F, 0xF0FFFFFF, 0xF0EDEDED, 0xE0D8D0C0, 0xC0C9A27E };

    private void osmVisible() {
        osmTiles.clear();
        if (!roadsOn && !bldOn) return;
        double agl = Math.max(0, cz - ground(cx, cy));
        osmR = clamp(400 + agl * 4, 400, 1500) * (detail == 0 ? 0.6 : detail == 2 ? 1.3 : 1);
        osmTiles.addAll(osm.around(wx(cx), wy(cy), osmR * k20));
    }

    private double be(double x) { return (x - ox) / k20; }
    private double bn(double y) { return -(y - oy) / k20; }

    private static final float[] ROAD_DP = { 3.2f, 2.8f, 2.4f, 2.0f, 1.6f, 1.2f, 1.0f };
    /** Sirka silnice v OpenGL [m] podle druhu (dalnice … cesta). */
    private static final double[] ROAD_W = { 14, 9, 8, 7, 5.5, 3.5, 2 };
    /** Barvy v OpenGL: asfalt (hlavni tmavsi), obsluzne svetlejsi, polni a pesi hneda (ne bile cary navigace). */
    private static final int[] ROAD_GL = { 0xFF4A4E54, 0xFF50555B, 0xFF575C62, 0xFF5E636A, 0xFF686D74, 0xFF8A8173, 0xFFA48F6E };
    private double[] rgE = new double[256], rgN = new double[256], rgU = new double[256];

    /**
     * Silnice do GPU: body zhustene po ~8 m a vyska z terenu v kazdem bodu (sleduje kopce, neutika pod teren),
     * zdvih nad terenem roste se vzdalenosti (hruba sit terenu v dalce), spoje bez mezer; u hlavnich bila stredova cara.
     */
    private void glRoad(OsmLayer.Road r, int kind, double hDef) {
        int n0 = r.sx.length, k = 0;
        for (int i = 0; i < n0; i++) {
            double ee = be(r.sx[i]), nn = bn(r.sy[i]);
            int steps = 1;
            if (i + 1 < n0) steps = Math.max(1, Math.min(40, (int) (Math.hypot(be(r.sx[i + 1]) - ee, bn(r.sy[i + 1]) - nn) / 8)));
            for (int s2 = 0; s2 < steps && (i + 1 < n0 || s2 == 0); s2++) {
                double t = (double) s2 / steps, pe = ee, pn = nn;
                if (i + 1 < n0) { pe = ee + (be(r.sx[i + 1]) - ee) * t; pn = nn + (bn(r.sy[i + 1]) - nn) * t; }
                if (k >= rgE.length) { rgE = java.util.Arrays.copyOf(rgE, k * 2); rgN = java.util.Arrays.copyOf(rgN, k * 2); rgU = java.util.Arrays.copyOf(rgU, k * 2); }
                double g = terrainOn ? ground(pe, pn) : hDef;
                if (Double.isNaN(g)) g = hDef;
                if (r.bridge && !Float.isNaN(r.sh[i])) g = Math.max(g, r.sh[i]);          // most: drzi vysku z OSM
                double dist = Math.hypot(pe - cx, pn - cy);
                rgE[k] = pe; rgN[k] = pn; rgU[k] = g + 0.25 + dist * 0.004;
                k++;
            }
        }
        gs.roadStrip(rgE, rgN, rgU, k, ROAD_W[kind], ROAD_GL[kind]);
        if (kind <= 2) {                                                         // stredova cara
            for (int i = 0; i < k; i++) rgU[i] += 0.02;
            gs.roadStrip(rgE, rgN, rgU, k, 0.15, 0xFFE8E8E8);
        }
    }

    /** Silnice jako tenka osa polozena na teren (jako v navigaci); vzdalene vedlejsi se vynechaji. */
    private final double[] rc = new double[3];
    private final float[] rs2 = new float[2];

    private void drawRoads(Canvas c) {
        p.setStyle(Paint.Style.STROKE); p.setStrokeCap(Paint.Cap.ROUND); p.setStrokeJoin(Paint.Join.ROUND);
        double hDef = Double.isNaN(h0) ? 0 : h0;
        labR.clear(); labX.clear(); labY.clear();
        for (int kind = 6; kind >= 0; kind--) {
            p.setColor(ROAD_COL[kind] | 0xFF000000); p.setStrokeWidth(ROAD_DP[kind] * d);
            double reach = kind >= 5 ? Math.min(osmR, 350) : osmR;
            pth.reset();
            for (OsmLayer.Tile t : osmTiles) for (OsmLayer.Road r : t.r) {
                if (r.kind != kind) continue;
                double ce = clamp(cx, be(r.x0), be(r.x1)), cn = clamp(cy, bn(r.y1), bn(r.y0));
                if (Math.hypot(ce - cx, cn - cy) > reach) continue;
                OsmLayer.prep(r, dem);
                boolean pen = false;
                boolean lab = kind <= 4 && r.name.length() > 0;
                int nn2 = r.sx.length;
                if (lab && lsx.length < nn2) { lsx = new float[nn2]; lsy = new float[nn2]; }
                double pxc = 0, pyc = 0, pzc = -1;                  // predchozi bod v souradnicich kamery
                if (gs != null) glRoad(r, kind, hDef);                          // GPU: souvisly pas na terenu
                for (int i = 0; i < nn2; i++) {
                    double ee = be(r.sx[i]), nn = bn(r.sy[i]), h = terrainOn && !Float.isNaN(r.sh[i]) ? r.sh[i] : hDef;
                    toCam(ee, nn, h + 0.3, rc, 0);
                    double z = rc[2];
                    if (z < NEAR) {                                                  // za kamerou: dokoncit usek k predni rovine
                        if (pen && pzc >= NEAR) { double tt = (NEAR - pzc) / (z - pzc); scr(pxc + (rc[0] - pxc) * tt, pyc + (rc[1] - pyc) * tt, NEAR, sp2, 0); pth.lineTo(sp2[0], sp2[1]); }
                        pen = false; if (lab) lsx[i] = Float.NaN;
                        pxc = rc[0]; pyc = rc[1]; pzc = z; continue;
                    }
                    scr(rc[0], rc[1], z, sp2, 0);
                    if (hidden(sp2[0], sp2[1], z)) { pen = false; if (lab) lsx[i] = Float.NaN; pxc = rc[0]; pyc = rc[1]; pzc = z; continue; }   // za kopcem
                    if (!pen && pzc >= 0 && pzc < NEAR) {                           // vynoreni zpoza kamery
                        double tt = (NEAR - pzc) / (z - pzc); scr(pxc + (rc[0] - pxc) * tt, pyc + (rc[1] - pyc) * tt, NEAR, rs2, 0);
                        pth.moveTo(rs2[0], rs2[1]); pen = true;
                    }
                    if (lab) { lsx[i] = sp2[0]; lsy[i] = sp2[1]; }
                    if (pen) pth.lineTo(sp2[0], sp2[1]); else pth.moveTo(sp2[0], sp2[1]);
                    pen = true;
                    pxc = rc[0]; pyc = rc[1]; pzc = z;
                }
                if (lab) { labR.add(r); labX.add(java.util.Arrays.copyOf(lsx, nn2)); labY.add(java.util.Arrays.copyOf(lsy, nn2)); }
            }
            if (gs == null) c.drawPath(pth, p);                          // GPU kreslí pasy, platno jen popisky
        }
        p.setStrokeCap(Paint.Cap.BUTT);
        labels.clear();
        txt.setTextSize(10 * d);
        for (int i = labR.size() - 1; i >= 0; i--) labels.label(c, txt, labR.get(i).name, labX.get(i), labY.get(i), labX.get(i).length, W, H, 180 * d);
        txt.setTextSize(12 * d);
    }

    private final OsmLayer.Labels labels = new OsmLayer.Labels();
    private float[] lsx = new float[0], lsy = new float[0];
    private final List<OsmLayer.Road> labR = new ArrayList<OsmLayer.Road>();
    private final List<float[]> labX = new ArrayList<float[]>(), labY = new ArrayList<float[]>();

    // ---- sceny: budovy + vozidlo serazene podle vzdalenosti
    private static int shade(int col, double s) {
        if (!Model3D.BLD_SHADING) return col;
        s = Math.max(0.25, Math.min(1.2, s));
        int r = (int) Math.min(255, ((col >> 16) & 255) * s), g = (int) Math.min(255, ((col >> 8) & 255) * s), b = (int) Math.min(255, (col & 255) * s);
        return (col & 0xFF000000) | (r << 16) | (g << 8) | b;
    }

    private final List<OsmLayer.Bld> blds = new ArrayList<OsmLayer.Bld>();
    private float[] bx = new float[0], by = new float[0], tx2 = new float[0], ty2 = new float[0];

    private void drawScene(Canvas c) {
        blds.clear();
        boolean anyProp = !propList().isEmpty();
        if (bldOn) for (OsmLayer.Tile t : osmTiles) for (OsmLayer.Bld b : t.b) if (Math.hypot(be(b.cx) - cx, bn(b.cy) - cy) < osmR && (!anyProp || inProp(be(b.cx), bn(b.cy), 0) == null)) blds.add(b);
        Collections.sort(blds, new Comparator<OsmLayer.Bld>() {
            public int compare(OsmLayer.Bld a, OsmLayer.Bld b) {
                return Double.compare(Math.hypot(be(b.cx) - cx, bn(b.cy) - cy), Math.hypot(be(a.cx) - cx, bn(a.cy) - cy));
            }
        });
        double vd = mode == FREE ? -1 : Math.hypot(e - cx, n - cy);
        boolean vDone = mode == FREE || camMode(mode) || view == 1 && mode != PLANE && mode != CAR && mode != JET && mode != HELI;
        // nemovitosti razene od nejvzdalenejsi; vozidlo v dome se kresli az po nem
        List<Props.Prop> ps = new ArrayList<Props.Prop>();
        final java.util.HashMap<Props.Prop, Double> pd = new java.util.HashMap<Props.Prop, Double>();
        Object[] inside = mode == FREE || camMode(mode) ? null : inProp(e, n, u);
        for (Props.Prop q : propList()) { double[] o = en(q.lat, q.lon); double dd = Math.hypot(o[0] - cx, o[1] - cy); if (dd < 3000) { ps.add(q); pd.put(q, dd); } }
        Collections.sort(ps, new Comparator<Props.Prop>() { public int compare(Props.Prop a, Props.Prop b) { return Double.compare(pd.get(b), pd.get(a)); } });
        if (inside != null) vd = Math.min(vd, pd.containsKey(inside[0]) ? pd.get(inside[0]) - 0.01 : vd);
        int pi = 0;
        int start = Math.max(0, blds.size() - (detail == 0 ? 300 : detail == 2 ? 1200 : 700));
        for (int q = start; q < blds.size(); q++) {
            OsmLayer.Bld b = blds.get(q);
            double bd = Math.hypot(be(b.cx) - cx, bn(b.cy) - cy);
            while (pi < ps.size() && pd.get(ps.get(pi)) > bd) {
                if (!vDone && pd.get(ps.get(pi)) < vd) { drawVehicle(c); vDone = true; }
                if (drawProp(c, ps.get(pi++))) vDone = true;
            }
            if (!vDone && bd < vd) { drawVehicle(c); vDone = true; }
            drawBld(c, b);
        }
        while (pi < ps.size()) {
            if (!vDone && pd.get(ps.get(pi)) < vd) { drawVehicle(c); vDone = true; }
            if (drawProp(c, ps.get(pi++))) vDone = true;
        }
        if (!vDone) drawVehicle(c);
        drawShots(c);
        drawMarkers(c);
        if (modValid && mode != MODCAM) {                              // skutecny robot (modul) podle jeho GPS a kurzu
            double[] w = en(modLat, modLon), l = sunVec();
            Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.M_ROBOT, w[0], w[1], ground(w[0], w[1]), modYaw, 0, 0, 1.5, l[0], l[1], l[2]);
            if (proj(w[0], w[1], ground(w[0], w[1]) + 1.2, pt)) { txt.setTextSize(10 * d); c.drawText("Modul", pt[0] - 14 * d, pt[1], txt); txt.setTextSize(12 * d); }
        }
    }

    /** Majak nad modulem a operatorem (videt i z dalky) s popisem a vzdalenosti; z letadla i spojnice k cili. */
    private void drawMarkers(Canvas c) {
        txt.setTextSize(11 * d);
        for (int t = 0; t < 2; t++) {
            if (mode == MODCAM && t == 0 || mode == OPCAM && t == 1) continue;
            double[] tg = targetPos(t);
            if (tg == null) continue;
            double g = ground(tg[0], tg[1]), dist = Math.hypot(Math.hypot(tg[0] - cx, tg[1] - cy), g - cz);
            double hgt = Math.max(3, dist * 0.04);
            int col = t == 0 ? 0xFFFF8F00 : 0xFF4FC3F7;
            float[] a = new float[3], b = new float[3];
            if (!proj(tg[0], tg[1], g, a) || !proj(tg[0], tg[1], g + hgt, b)) continue;
            if (hidden(a[0], a[1], a[2]) && hidden(b[0], b[1], b[2])) continue;
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2.5f * d); p.setColor(col); c.drawLine(a[0], a[1], b[0], b[1], p);
            p.setStyle(Paint.Style.FILL); c.drawCircle(b[0], b[1], 5 * d, p);
            c.drawText((t == 0 ? "Modul" : "Operátor") + String.format(Locale.US, " %.1f km", dist / 1000), b[0] + 8 * d, b[1] + 4 * d, txt);
            if (mode == AIRVIEW && t == target && !Double.isNaN(rpE) && proj(rpE, rpN, rpU, b)) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor((col & 0x00FFFFFF) | 0x99000000);
                c.drawLine(b[0], b[1], a[0], a[1], p);
            }
        }
        txt.setTextSize(12 * d);
    }

    /** Dalsi letadlo (podle vzdalenosti k cili / pozorovateli). */
    public String nextPlane() {
        List<String[]> l = planeList();
        if (l.isEmpty()) return null;
        int i = 0;
        for (int k = 0; k < l.size(); k++) if (l.get(k)[0].equals(air.selected)) { i = (k + 1) % l.size(); break; }
        selectPlane(l.get(i)[0]);
        return l.get(i)[1];
    }

    private double[] qe = new double[4], qn = new double[4], qh = new double[4], re = new double[16], rn = new double[16], rh = new double[16];

    /** Budova: steny k kamere a strecha, orez predni rovinou; vynecha se, kdyz je cela schovana za terenem. */
    private void drawBld(Canvas c, OsmLayer.Bld b) {
        int n2 = b.x.length;
        double base = terrainOn ? OsmLayer.base(b, dem) : Double.NaN;
        if (Double.isNaN(base)) base = Double.isNaN(h0) ? 0 : h0;
        double top = base + b.h, bot = base + b.minH;
        // rychle: mimo obrazovku nebo cela za kopcem?
        double ce = be(b.cx), cn = bn(b.cy), rad = Math.max(be(b.x1) - be(b.x0), bn(b.y0) - bn(b.y1)) * 0.7 + 1;
        toCam(ce, cn, (top + bot) / 2, rc, 0);
        if (rc[2] < -rad) return;
        if (rc[2] > rad) {
            scr(rc[0], rc[1], rc[2], sp2, 0);
            float rp = (float) (F * Math.max(rad, b.h) / rc[2]);
            if (sp2[0] + rp < 0 || sp2[0] - rp > W || sp2[1] + rp < 0 || sp2[1] - rp > H) return;
            boolean vis = false;
            for (int i = 0; i < n2 && !vis; i++) {
                if (proj(be(b.x[i]), bn(b.y[i]), top, pt) && !hidden(pt[0], pt[1], pt[2])) vis = true;
                else if (proj(be(b.x[i]), bn(b.y[i]), bot, pt) && !hidden(pt[0], pt[1], pt[2])) vis = true;
            }
            if (!vis) return;
        }
        double sa = LIGHT_AZ * D2R, lx = Math.sin(sa), ly = Math.cos(sa), lit = 1;   // pevne svetlo (jen tvar budov, ne denni doba)
        p.setStyle(Paint.Style.FILL);
        for (int i = 0; i < n2; i++) {
            int j = (i + 1) % n2;
            double e1 = be(b.x[i]), n1 = bn(b.y[i]), e2 = be(b.x[j]), nn2 = bn(b.y[j]);
            double de = e2 - e1, dn = nn2 - n1, len = Math.hypot(de, dn);
            if (len < 1e-6) continue;
            double ne = b.ccw ? dn / len : -dn / len, nN = b.ccw ? -de / len : de / len;
            if (ne * (cx - (e1 + e2) / 2) + nN * (cy - (n1 + nn2) / 2) <= 0) continue;
            qe[0] = e1; qn[0] = n1; qh[0] = bot; qe[1] = e2; qn[1] = nn2; qh[1] = bot; qe[2] = e2; qn[2] = nn2; qh[2] = top; qe[3] = e1; qn[3] = n1; qh[3] = top;
            if (gs != null) { gs.poly(qe, qn, qh, 4, shade(b.color, (0.6 + 0.5 * Math.max(-0.25, ne * lx + nN * ly)) * lit)); continue; }
            if (!polyPath(qe, qn, qh, 4)) continue;
            p.setColor(shade(b.color, (0.6 + 0.5 * Math.max(-0.25, ne * lx + nN * ly)) * lit));
            c.drawPath(pth, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0x30000000); c.drawPath(pth, p);   // hrany sten
            p.setStyle(Paint.Style.FILL);
        }
        if (cz > top) {
            if (re.length < n2) { re = new double[n2]; rn = new double[n2]; rh = new double[n2]; }
            for (int i = 0; i < n2; i++) { re[i] = be(b.x[i]); rn[i] = bn(b.y[i]); rh[i] = top; }
            if (gs != null) { gs.polyConcave(re, rn, rh, n2, shade(b.h < 10 ? 0xFFA9746A : 0xFFA8ADB3, 1.1 * lit)); return; }
            if (polyPath(re, rn, rh, n2)) {
                p.setStyle(Paint.Style.FILL); p.setColor(shade(b.h < 10 ? 0xFFA9746A : 0xFFA8ADB3, 1.1 * lit)); c.drawPath(pth, p);
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0x44000000); c.drawPath(pth, p);
            }
        }
    }

    private Model3D.Mesh model() {
        switch (mode) {
            case DRONE: return Model3D.M_DRONE;
            case ROBOT: return Model3D.M_ROBOT;
            case RC: return Model3D.M_RC;
            case CAR: return Model3D.M_CAR;
            case PLANE: return rcModel() ? (rcType == RC_BIXLER ? Model3D.M_BIXLER : rcType == RC_TORO ? Model3D.M_TORO : Model3D.M_CORSAIR) : Model3D.M_PLANE;
            case WALK: return figWpnT > 0 ? Model3D.operator(animPhase, animAmp, false, figWpn) : Model3D.walker(animPhase, animAmp);
            case BIKE: return Model3D.bike(animPhase);
            case MOTO: return Model3D.M_MOTO;
            case JET: return Model3D.M_JET;
            case HELI: return rcModel() ? (rcType == RC_TREX250 ? Model3D.M_TREX250 : Model3D.M_TREX450) : Model3D.M_HELI;
            default: return null;
        }
    }

    private final Model3D.Proj projector = new Model3D.Proj() { public boolean proj(double a, double b, double h, float[] o) { return SimView.this.proj(a, b, h, o); } };

    private static final double LIGHT_AZ = 150, LIGHT_EL = 50;

    /** Pevny smer svetla pro modely (nezavisi na slunci ani noci). */
    private double[] sunVec() {
        double sa = LIGHT_AZ * D2R, se = LIGHT_EL * D2R;
        return new double[] { Math.cos(se) * Math.sin(sa), Math.cos(se) * Math.cos(sa), Math.sin(se) };
    }

    private boolean hideVeh;
    private void drawVehicle(Canvas c) {
        drawFig(c);
        if (hideVeh) return;
        Model3D.Mesh m = model();
        if (m == null) return;
        if (gs != null) {                                                       // OpenGL: vozidlo v dome do interieroveho pruchodu
            Object[] vin = mode == FREE || camMode(mode) ? null : inProp(e, n, u), cin = inProp(cx, cy, cz);
            gs.near = vin != null || cin != null;
            try { drawVehicle2(c, m); } finally { gs.near = false; }
            return;
        }
        drawVehicle2(c, m);
    }

    private void drawVehicle2(Canvas c, Model3D.Mesh m) {
        double[] l = sunVec();
        double ms = modelScale();
        Model3D.draw(c, p, pth, projector, cx, cy, cz, m, e, n, u, yaw, pitch, roll, ms, l[0], l[1], l[2], view == 1);
        if (mode == JET) {                                                    // podvozek nizko, vyzbroj na zavesech
            if (onGround || u - ground(e, n) < 40) Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.M_JET_GEAR, e, n, u, yaw, pitch, roll, 1, l[0], l[1], l[2]);
            for (int i = 0; i < 6; i++) {
                boolean msl = i < 4;
                if (!(msl ? mslOn[i] : bombOn[i - 4])) continue;
                double[] q = msl ? Model3D.JET_MSL[i] : Model3D.JET_BOMB[i - 4];
                Model3D.toWorld(q[0], q[1], q[2], yaw, pitch, roll, e, n, u, tw3);
                Model3D.draw(c, p, pth, projector, cx, cy, cz, msl ? Model3D.M_MISSILE : Model3D.M_BOMB, tw3[0], tw3[1], tw3[2], yaw, pitch, roll, 1, l[0], l[1], l[2]);
            }
        }
        if (mode == HELI) {
            Model3D.draw(c, p, pth, projector, cx, cy, cz, rcModel() ? Model3D.rcRotor(rcType, rotorPh) : Model3D.heliRotor(rotorPh), e, n, u, yaw, pitch, roll, ms, l[0], l[1], l[2]);
            if (view != 1 && !rcModel()) for (int sd = 0; sd < 2 && rockets > 0; sd++) {                 // nabite rakety v raketnicich (spicky)
                double[] q = Model3D.HELI_POD[sd];
                Model3D.toWorld(q[0] + 0.75, q[1], q[2], yaw, pitch, roll, e, n, u, tw3);
                if (proj(tw3[0], tw3[1], tw3[2], pt)) { p.setStyle(Paint.Style.FILL); p.setColor(0xFFB0BEC5); c.drawCircle(pt[0], pt[1], Math.max(1, 1.5f * d), p); }
            }
        }
        if (view == 1 && (mode == CAR || mode == PLANE && !rcModel()))                     // pohled z kokpitu: interier
            Model3D.draw(c, p, pth, projector, cx, cy, cz, mode == CAR ? Model3D.M_CAR_INT : Model3D.M_PLANE_INT, e, n, u, yaw, pitch, roll, ms, l[0], l[1], l[2]);
    }

    /** Stin pod vozidlem (na terenu, ve smeru od Slunce). */
    private void shadow(Canvas c) {
        if (mode == FREE || camMode(mode)) return;
        double sz = size(), w = mode == HELI ? 3.5 : mode == PLANE ? 11 : mode == JET ? 13.6 : mode == CAR ? 1.8 : mode == WALK ? 0.5 : twoWheel() ? 0.7 : sz * 0.8, l = mode == WALK ? 0.4 : sz;
        double g = ground(e, n), hgt = Math.max(0, u - g);
        double el = 70 * D2R, off = hgt / Math.tan(el), sa = (LIGHT_AZ + 180) * D2R;      // stin skoro pod vozidlem (ne podle slunce)
        double se = e + off * Math.sin(sa), sn = n + off * Math.cos(sa);
        double s = Math.sin(yaw * D2R), cc = Math.cos(yaw * D2R);
        double[][] q = { { l / 2, w / 2 }, { l / 2, -w / 2 }, { -l / 2, -w / 2 }, { -l / 2, w / 2 } };
        if (gs != null) {
            double[] qe2 = new double[4], qn2 = new double[4], qu2 = new double[4];
            for (int i = 0; i < 4; i++) { qe2[i] = se + q[i][0] * s + q[i][1] * cc; qn2[i] = sn + q[i][0] * cc - q[i][1] * s; qu2[i] = ground(qe2[i], qn2[i]) + 0.08; }
            gs.poly(qe2, qn2, qu2, 4, (int) (0x55 * Math.max(0.2, 1 - hgt / 200)) << 24);
            return;
        }
        pth.reset();
        for (int i = 0; i < 4; i++) {
            double ee = se + q[i][0] * s + q[i][1] * cc, nn = sn + q[i][0] * cc - q[i][1] * s;
            if (!proj(ee, nn, ground(ee, nn) + 0.03, pt)) return;
            if (i == 0) pth.moveTo(pt[0], pt[1]); else pth.lineTo(pt[0], pt[1]);
        }
        pth.close();
        p.setStyle(Paint.Style.FILL); p.setColor((int) (0x55 * Math.max(0.2, 1 - hgt / 200)) << 24); c.drawPath(pth, p);
    }

    // ---- verejna doprava IDS JMK: zive vozy a simulovane po kolejich / silnicich z OSM, prednost pro ne
    private final Transit transit;
    public boolean transitOn, transitSynth;
    private int synthN;
    private double synthE = Double.NaN, synthNn;
    private int synthVer = -1;
    private Transit.Veh nearVeh, yieldVeh;
    private double nearVehD = Double.NaN;
    private long hitAt;

    private double[] refEN() { return mode == FREE || camMode(mode) ? new double[] { cx, cy } : new double[] { e, n }; }

    private void synthUpdate() {
        if (!transitSynth) { if (transit.synthCount() > 0 && !Double.isNaN(synthE)) { transit.clearSynth(); synthE = Double.NaN; } return; }
        double[] r = refEN();
        int ver = route != null ? route.version : -1;
        if (!Double.isNaN(synthE) && Math.hypot(r[0] - synthE, r[1] - synthNn) < 1500 && ver == synthVer && transit.synthCount() > 0) return;
        List<OsmLayer.Tile> ts = osm.around(wx(r[0]), wy(r[1]), 2000 * k20);
        if (ts.isEmpty()) return;
        List<Object[]> ways = new ArrayList<Object[]>();
        for (OsmLayer.Tile t : ts) {
            for (OsmLayer.Road rd : t.rail) ways.add(way(rd, rd.kind == OsmLayer.TRAM ? Transit.TRAM : Transit.TRAIN));
            for (OsmLayer.Road rd : t.r) if (rd.kind >= 1 && rd.kind <= 3) ways.add(way(rd, rd.kind == 1 ? Transit.REGBUS : rd.kind == 2 ? Transit.TROLLEY : Transit.BUS));
        }
        double[] re = null, rn = null;
        if (route != null && route.ready()) {
            re = new double[route.gLat.length]; rn = new double[re.length];
            for (int i = 0; i < re.length; i++) { double[] q = en(route.gLat[i], route.gLon[i]); re[i] = q[0]; rn[i] = q[1]; }
        }
        transit.synth(Transit.chain(ways, 4, 4000), lat0, lon0, re, rn, synthN, 11);
        synthE = r[0]; synthNn = r[1]; synthVer = ver;
    }

    private Object[] way(OsmLayer.Road r, int type) {
        double[] ee = new double[r.x.length], nn = new double[r.x.length];
        for (int i = 0; i < ee.length; i++) { ee[i] = be(r.x[i]); nn[i] = bn(r.y[i]); }
        return new Object[] { type, ee, nn };
    }

    private void drawTransit(Canvas c, double dt) {
        nearVeh = null; nearVehD = Double.NaN;
        if (!transitOn && !transitSynth) return;
        long now = System.currentTimeMillis();
        double[] r = refEN();
        transit.cLat = lat(r[1]); transit.cLon = lon(r[0]);
        synthUpdate();
        if (dt > 0) transit.step(Math.min(0.5, dt), now);
        double[] l = sunVec();
        txt.setTextSize(10 * d);
        for (Transit.Veh v : transit.vehicles(now)) {
            double[] q = v.pos(now), w = en(q[0], q[1]);
            double dd = Math.hypot(w[0] - r[0], w[1] - r[1]);
            if (dd > 3000) continue;
            if (Double.isNaN(nearVehD) || dd < nearVehD) { nearVehD = dd; nearVeh = v; }
            double g = ground(w[0], w[1]);
            if (!projVis(w[0], w[1], g + 1.5, pt)) continue;
            float sx = pt[0], sy = pt[1], zc = pt[2];
            double sc = Math.max(1, 18 * d * zc / (F * Transit.length(v.type)));
            Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.transit(v.type), w[0], w[1], g, Double.isNaN(q[2]) ? 0 : q[2], 0, 0, sc, l[0], l[1], l[2]);
            if (dd < 800 && sx > -50 && sy > -50 && sx < W + 50 && sy < H + 50) {
                txt.setColor(v.crossing || v == yieldVeh ? 0xFFFF8A80 : 0xFFFFFFFF);
                c.drawText((v.synth ? "sim " : "") + Transit.typeName(v.type) + " " + v.label() + String.format(Locale.US, " · %.0f m", dd), sx + 10 * d, sy - 18 * d, txt);
                txt.setColor(Color.WHITE);
            }
        }
        txt.setTextSize(12 * d);
        if (nearVeh != null && nearVehD < Transit.length(nearVeh.type) / 2 + 1.5 && mode != FREE && !camMode(mode) && u - ground(e, n) < 4) {
            long t = SystemClock.uptimeMillis();
            if (t - hitAt > 3000) { hitAt = t; msg("SRÁŽKA s vozem: " + Transit.typeName(nearVeh.type) + " " + nearVeh.label()); }
        }
    }

    /** Vuz, kteremu je treba dat prednost: predpovezene polohy na 6 s se priblizi pod polovinu jeho delky + 5 m. */
    private Transit.Veh mustYield(double vE, double vN) {
        long now = System.currentTimeMillis();
        for (Transit.Veh v : transit.vehicles(now)) {
            double[] q = v.pos(now, true), w = en(q[0], q[1]);
            if (Math.hypot(w[0] - e, w[1] - n) > 120) continue;
            double ve = v.ve, vn = v.vn;
            if (v.synth && v.speed > 0) { double[] dr = v.synthDir(); ve = dr[0] * v.speed; vn = dr[1] * v.speed; }
            double lim = Transit.length(v.type) / 2 + 5;
            for (double t = 0; t <= 6; t += 0.5) {
                double de = w[0] + ve * t - (e + vE * t), dn = w[1] + vn * t - (n + vN * t);
                if (Math.hypot(de, dn) < lim && (Math.hypot(ve, vn) > 0.5 || t == 0 && Math.hypot(de, dn) < lim * 0.7)) return v;
            }
        }
        return null;
    }

    private String transitHud() {
        if (!transitOn && !transitSynth) return null;
        String s = "Doprava: " + (transitOn ? transit.status : "živá vyp.") + (transitSynth ? " · sim " + transit.synthCount() : "");
        if (nearVeh != null) s += String.format(Locale.US, " · nejblíž %s %s %.0f m", Transit.typeName(nearVeh.type), nearVeh.label(), nearVehD);
        if (yieldVeh != null) s += " · DÁVÁM PŘEDNOST";
        return s;
    }

    // ---- skutecny letecky provoz: filtrovane trajektorie a 3D modely
    private void drawPlanes(Canvas c) {
        air.setCenter(lat(cy), lon(cx));
        long now = System.currentTimeMillis();
        AirTraffic.Track sel = realPlane();
        double[] l = sunVec();
        txt.setTextSize(10 * d);
        for (AirTraffic.Track t : air.tracks()) {
            if (now - t.t > 90000 || t.last == null || t.last.ground) continue;
            double[] st = t.state(now);
            if (Double.isNaN(st[2])) continue;
            boolean isSel = t == sel;
            List<double[]> tr = t.trailCopy();
            pth.reset();
            boolean pen = false;
            for (int i = 0; i <= tr.size(); i++) {
                double[] q = i < tr.size() ? tr.get(i) : new double[] { now, st[0], st[1], st[2] };
                if (Double.isNaN(q[3])) continue;
                double[] w = en(q[1], q[2]);
                if (!proj(w[0], w[1], q[3], pt)) { pen = false; continue; }
                if (pen) pth.lineTo(pt[0], pt[1]); else pth.moveTo(pt[0], pt[1]);
                pen = true;
            }
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth((isSel ? 2.5f : 1.2f) * d); p.setColor(isSel ? 0xCCFFB300 : 0x7780DEEA);
            c.drawPath(pth, p);
            double[] w = en(st[0], st[1]);
            if (!projVis(w[0], w[1], st[2], pt)) continue;                  // za kamerou nebo za horou
            float sx = pt[0], sy = pt[1], zc = pt[2];
            double sc = Math.max(1, 36 * d * zc / (F * 38));
            double pitchD = Math.toDegrees(Math.atan2(st[5], Math.max(20, st[4]))), rollD = Math.toDegrees(Math.atan(st[4] * Math.toRadians(st[6]) / 9.81));
            double px = F * 38 * sc / Math.max(1, zc);
            Model3D.draw(c, p, pth, projector, cx, cy, cz, px < 40 * d ? Model3D.M_AIRLINER_LOW : Model3D.M_AIRLINER, w[0], w[1], st[2], st[3], pitchD, rollD, sc, l[0], l[1], l[2]);
            if (sx > -50 && sy > -50 && sx < W + 50 && sy < H + 50)
                c.drawText(t.label() + String.format(Locale.US, " %.0f m · %.0f km/h · %.1f km", st[2], st[4] * 3.6, Math.hypot(w[0] - cx, w[1] - cy) / 1000), sx + 14 * d, sy - 10 * d, txt);
        }
        txt.setTextSize(12 * d);
    }

    /** Seznam letadel pro vyber (nejblizsi prvni): {hex, popis}. */
    public List<String[]> planeList() {
        List<String[]> out = new ArrayList<String[]>();
        long now = System.currentTimeMillis();
        double[] ref = mode == AIRVIEW ? targetPos(target) : null;
        if (ref == null) ref = camMode(mode) ? new double[] { spotE, spotN } : mode == FREE ? new double[] { cx, cy } : new double[] { e, n };
        double la = lat(ref[1]), lo = lon(ref[0]);
        List<AirTraffic.Track> ts = air.tracks();
        final double fla = la, flo = lo; final long fn = now;
        final java.util.HashMap<AirTraffic.Track, Double> dist = new java.util.HashMap<AirTraffic.Track, Double>();   // vzdalenosti zachytit (stav se meni z jineho vlakna)
        for (AirTraffic.Track t : ts) { double[] q = t.state(fn); dist.put(t, AirTraffic.distM(fla, flo, q[0], q[1])); }
        Collections.sort(ts, new Comparator<AirTraffic.Track>() {
            public int compare(AirTraffic.Track a, AirTraffic.Track b) { return Double.compare(dist.get(a), dist.get(b)); }
        });
        for (AirTraffic.Track t : ts) {
            if (t.last == null || t.last.ground || now - t.t > 90000) continue;
            double[] st = t.state(now);
            out.add(new String[] { t.hex, String.format(Locale.US, "%s %s · %.1f km · %.0f m · %.0f km/h", t.label(), t.last.type, AirTraffic.distM(la, lo, st[0], st[1]) / 1000, st[2], st[4] * 3.6) });
        }
        return out;
    }

    public void selectPlane(String hex) { air.selected = hex; rpE = Double.NaN; }

    // ---- HUD
    private List<String> hudLines = new ArrayList<String>();
    private long hudAt;
    private float hudW;

    /** Vsechna data v HUD (jinak jen jeden radek: rezim, rychlost, vyska) – prepina tlacitko Data. */
    public boolean hudFull;
    private List<String> hudShow = new ArrayList<String>();

    private void hud(Canvas c, long now) {
        if (now - hudAt >= 250 || hudLines.isEmpty()) {
            hudAt = now; hudLines = hudText();
            hudShow = hudFull ? hudLines : compactHud();
            hudW = 0; for (String s2 : hudShow) hudW = Math.max(hudW, txt.measureText(s2));
        }
        float lh = 15 * d, x0 = 8 * d, y0 = 20 * d;
        hudPart2(c, now, hudShow, lh, x0, y0, hudW);
        speedo(c);
    }

    /** Kratky HUD: rezim a jen to nejdulezitejsi (dulezita hlaseni naletu a trasy zustanou). */
    private List<String> compactHud() {
        List<String> l = new ArrayList<String>();
        String m = modeName() + (gl != null ? " · OpenGL" : glFail != null ? " · OpenGL chyba" : "");
        if (!(mode == FREE || camMode(mode))) m += String.format(Locale.US, " · %.0f m nad terénem", u - ground(e, n));
        l.add(m);
        String rdl = raidLine(); if (rdl != null) l.add(rdl);
        String rl = routeLine(); if (rl != null) l.add(rl);
        return l;
    }

    /** Max. rychlost budiku podle vozidla [km/h]. */
    private double speedoMax() {
        switch (mode) {
            case CAR: return 320; case MOTO: return 300; case BIKE: return 60; case WALK: return 12; case ROBOT: return 10;
            case RC: return 100; case DRONE: return 100; case PLANE: return 320; case HELI: return 350; case JET: return 2600;
            default: return 0;
        }
    }

    /** Rychlomer: kulaty budik dole uprostred (mezi packami), rucicka + cislo; u letadel a dronu i vyska a stoupani. */
    private void speedo(Canvas c) {
        double mx = speedoMax();
        if (mx <= 0) return;
        double kmh = (mode == DRONE || mode == HELI ? Math.hypot(Math.hypot(ve_, vn_), vu_) : Math.abs(spd)) * 3.6;
        float R = 48 * d, js = 162 * d, cxp = W / 2f, cyp = H - R - 14 * d;
        if (W < 2 * js + 2 * R + 24 * d) cyp = H - js - R - 16 * d;          // uzka obrazovka: nad packy, at je neprekryva
        p.setStyle(Paint.Style.FILL); p.setColor(0xAA0B1015); c.drawCircle(cxp, cyp, R + 4 * d, p);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFF90A4AE); c.drawCircle(cxp, cyp, R, p);
        double a0 = 225, sweep = 270;                                       // od -135° do +135° (0 nahore)
        int ticks = 10;
        txt.setTextSize(8.5f * d);
        for (int i = 0; i <= ticks; i++) {
            double a = Math.toRadians(a0 - sweep * i / ticks);
            float x1 = (float) (cxp + Math.cos(a) * R), y1 = (float) (cyp - Math.sin(a) * R);
            float x2 = (float) (cxp + Math.cos(a) * (R - 7 * d)), y2 = (float) (cyp - Math.sin(a) * (R - 7 * d));
            p.setStrokeWidth(1.5f * d); p.setColor(i * mx / ticks > mx * 0.8 ? 0xFFE57373 : 0xFFCFD8DC); c.drawLine(x1, y1, x2, y2, p);
            if (i % 2 == 0) {
                String tx = String.format(Locale.US, "%.0f", mx * i / ticks);
                float tw = txt.measureText(tx);
                c.drawText(tx, (float) (cxp + Math.cos(a) * (R - 16 * d)) - tw / 2, (float) (cyp - Math.sin(a) * (R - 16 * d)) + 3 * d, txt);
            }
        }
        double fr = Math.max(0, Math.min(1.05, kmh / mx)), an = Math.toRadians(a0 - sweep * fr);
        p.setStrokeWidth(3 * d); p.setColor(0xFFFF7043);
        c.drawLine(cxp, cyp, (float) (cxp + Math.cos(an) * (R - 9 * d)), (float) (cyp - Math.sin(an) * (R - 9 * d)), p);
        p.setStyle(Paint.Style.FILL); p.setColor(0xFFFF7043); c.drawCircle(cxp, cyp, 4 * d, p);
        txt.setTextSize(15 * d); txt.setFakeBoldText(true);
        String v = String.format(Locale.US, "%.0f", kmh);
        c.drawText(v, cxp - txt.measureText(v) / 2, cyp + R * 0.55f, txt);
        txt.setFakeBoldText(false); txt.setTextSize(8.5f * d);
        c.drawText("km/h", cxp - txt.measureText("km/h") / 2, cyp + R * 0.55f + 10 * d, txt);
        if (mode == PLANE || mode == JET || mode == HELI || mode == DRONE) {   // vyska a stoupani vedle budiku
            txt.setTextSize(11 * d);
            String h1 = String.format(Locale.US, "%.0f m", u - ground(e, n)), h2 = String.format(Locale.US, "%+.1f m/s", vu_);
            float bx = cxp + R + 10 * d;
            p.setColor(0xAA0B1015); c.drawRect(bx - 4 * d, cyp - 18 * d, bx + Math.max(txt.measureText(h1), txt.measureText(h2)) + 4 * d, cyp + 14 * d, p);
            c.drawText(h1, bx, cyp - 4 * d, txt); c.drawText(h2, bx, cyp + 10 * d, txt);
        }
        txt.setTextSize(12 * d);
    }

    /** Texty HUD (sestavuji se jen 4x za sekundu – setri pamet a procesor). */
    private List<String> hudText() {
        List<String> l = new ArrayList<String>();
        double g = mode == FREE ? ground(cx, cy) : ground(e, n), alt = mode == FREE ? cz : u;
        l.add(modeName() + (mode == FREE || camMode(mode) ? "" : " · pohled " + VIEW_NAME[view]) + String.format(Locale.US, " · %.0f fps", fps) + (gl != null ? " · OpenGL" : glFail != null ? " · OpenGL chyba: " + glFail : ""));
        if (mode == FREE || camMode(mode)) l.add(String.format(Locale.US, "Kamera %.0f m n. m. · nad terénem %.0f m · směr %03.0f° · sklon %+.0f°", cz, cz - ground(cx, cy), cyaw, cpitch));
        else {
            double v = mode == DRONE ? Math.hypot(Math.hypot(ve_, vn_), vu_) : spd;
            l.add(String.format(Locale.US, "Rychlost %.1f km/h · výška %.0f m n. m. · nad terénem %.1f m · kurz %03.0f°", v * 3.6, alt, alt - g, yaw));
            if (airplane()) l.add(String.format(Locale.US, "Plyn %.0f %% · klopení %+.0f° · náklon %+.0f° · stoupání %+.1f m/s%s", thr * 100, pitch, roll, vu_, onGround ? " · na zemi" : ""));
            if (mode == JET) l.add(String.format(Locale.US, "Mach %.2f · rakety %d/4 · bomby %d/2%s", spd / 340.0, count(mslOn), count(bombOn), onGround && spd < 3 ? " · výzbroj se doplní" : ""));
            if (twoWheel()) l.add(String.format(Locale.US, "Náklon %+.0f°", roll));
            if (airplane()) l.add(String.format(Locale.US, "Páka výkonu %.0f %%%s%s", lever * 100, atOn ? String.format(Locale.US, " · A/T %.0f km/h", apSpd * 3.6) : "",
                    apOn ? String.format(Locale.US, " · AP kurz %03.0f° výška %.0f m", apHdg, apAlt) : " · AP vyp."));
            if (mode == DRONE) l.add(String.format(Locale.US, "Stoupání %+.1f m/s · klopení %+.0f° · náklon %+.0f°%s", vu_, pitch, roll, onGround ? " · na zemi" : ""));
            if (mode == HELI) l.add(String.format(Locale.US, "Stoupání %+.1f m/s · rotor %.0f %% · rakety %d/%d · kanón %d%s", vu_, rotorRps / 4.6 * 100, rockets, ROCKETS, ammo, onGround && spd < 1 && (rockets < ROCKETS || ammo < AMMO) ? " · doplní se po zastavení rotoru" : ""));
            String tl = transitHud();
            if (tl != null) l.add(tl);
            String rl = routeLine();
            if (rl != null) l.add(rl);
        }
        String rdl = raidLine();
        if (rdl != null) l.add(rdl);
        if (mode == OPCAM && opValid) l.add(String.format(Locale.US, "Kamera operátora %.6f %.6f · směr %03.0f° · sklon %+.0f° · náklon %+.0f°", opLat, opLon, sYaw, sPitch, sRoll));
        if (mode == MODCAM) l.add(modValid ? String.format(Locale.US, "Kamera modulu %.6f %.6f · směr %03.0f° · sklon %+.0f° · %s · data před %.1f s", modLat, modLon, sYaw, sPitch, modInfo, (System.currentTimeMillis() - modAt) / 1000.0) : "Kamera modulu: " + modInfo);
        if (mode == AIRVIEW) {
            double[] tg = targetPos(target);
            l.add("Cíl: " + (target == 0 ? "modul" : "operátor") + (tg == null ? " – bez polohy" : String.format(Locale.US, " · %.1f km od kamery", Math.hypot(tg[0] - cx, tg[1] - cy) / 1000)));
        }
        if (mode == SPOT || mode == CHASE || mode == AIRVIEW) {
            AirTraffic.Track t = realPlane();
            if (t != null) { double[] st = t.state(System.currentTimeMillis()); double[] w = en(st[0], st[1]);
                l.add(String.format(Locale.US, "Sleduji %s %s · %.0f m · %.0f km/h · kurz %03.0f° · %.1f km od kamery", t.label(), t.last != null ? t.last.type : "", st[2], st[4] * 3.6, st[3], Math.hypot(Math.hypot(w[0] - cx, w[1] - cy), st[2] - cz) / 1000)); }
        }
        double de = mode == FREE ? cx : e, dn = mode == FREE ? cy : n;
        l.add(String.format(Locale.US, "Od startu %.0f m · %.6f %.6f", Math.hypot(de, dn), lat0 + dn / 111320.0, lon0 + de / (111320.0 * Math.cos(lat0 * D2R))));
        l.add(String.format(Locale.US, "Slunce az %03.0f° výška %+.0f°", sunAE[0], sunAE[1]) + (moonAE != null ? String.format(Locale.US, " · Měsíc az %03.0f° výška %+.0f° · %s", moonAE[0], moonAE[1], Sky.phaseName(moonAE[2], moonAE[3] > 0)) : ""));
        int[] pr = tiles.progress();
        l.add("Mapa " + (aerial ? "letecká" : "OSM") + (pr[1] > 0 ? " · stahuji " + pr[0] + "/" + pr[1] : "") + (terrainOn ? " · terén" + (dem.pendingCount() > 0 ? " načítám" : "") : "")
                + ((roadsOn || bldOn) ? " · OSM " + osmTiles.size() + (osm.pendingCount() > 0 ? " (stahuji " + osm.pendingCount() + ")" : "") : "")
                + (airOn ? " · ADS-B: " + air.status : ""));
        return l;
    }

    private void hudPart2(Canvas c, long now, List<String> l, float lh, float x0, float y0, float mw) {
        c.drawRect(x0 - 4 * d, y0 - lh, x0 + mw + 4 * d, y0 + (l.size() - 1) * lh + 6 * d, bg);
        for (int i = 0; i < l.size(); i++) c.drawText(l.get(i), x0, y0 + i * lh, txt);
        if (now < msgUntil) {
            txt.setTextSize(18 * d);
            float tw = txt.measureText(msg);
            c.drawRect(W / 2f - tw / 2 - 10 * d, H * 0.3f - 24 * d, W / 2f + tw / 2 + 10 * d, H * 0.3f + 10 * d, bg);
            c.drawText(msg, W / 2f - tw / 2, H * 0.3f, txt);
            txt.setTextSize(12 * d);
        }
        if (mode == JET || mode == HELI) {                          // zamerny kruh: kam leti zbran (600 m pred nosem)
            double cp = Math.cos(pitch * D2R), dd = 600;
            if (proj(e + dd * cp * Math.sin(yaw * D2R), n + dd * cp * Math.cos(yaw * D2R), u + 1 + dd * Math.sin(pitch * D2R), pt)) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xCC69F0AE);
                c.drawCircle(pt[0], pt[1], 14 * d, p); c.drawLine(pt[0] - 22 * d, pt[1], pt[0] - 8 * d, pt[1], p); c.drawLine(pt[0] + 8 * d, pt[1], pt[0] + 22 * d, pt[1], p);
                p.setStyle(Paint.Style.FILL);
            }
        }
        if (airplane() || mode == DRONE) {                         // umely horizont v kokpitu
            if (view == 1) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xCCFFEB3B);
                c.drawLine(W / 2f - 40 * d, H / 2f, W / 2f - 12 * d, H / 2f, p); c.drawLine(W / 2f + 12 * d, H / 2f, W / 2f + 40 * d, H / 2f, p);
                c.drawCircle(W / 2f, H / 2f, 3 * d, p);
            }
        }
    }

    // ============================================================ trasa z mapy: zobrazeni a autopilot
    // Stejny RouteFollower jako navigace na mape; vystupem jsou "packy" (rychlost, zataceni, vyska) –
    // stejne rozhrani pujde pozdeji poslat podvozku robota nebo letovemu kontroleru.

    public RoutePlan route;
    public boolean routeAp;
    private RouteFollower rf;
    private RouteFollower.State rs;
    private long manualAt;
    private String apState = "";
    private double[] rtE = new double[0], rtN = new double[0], rtA = new double[0], rtS = new double[0];

    /** Nastavi trasu; s autopilotem postavi vozidlo na start natocene po trase. */
    public void setRoute(RoutePlan r, boolean ap) {
        route = r; routeAp = ap; rf = new RouteFollower(r); rs = null;
        // zhustena geometrie v mistnich souradnicich (po 20 m) pro kresleni
        java.util.List<double[]> pts = new java.util.ArrayList<double[]>();
        for (int i = 0; i < r.gLat.length && pts.size() < 20000; i++) {
            double[] w = en(r.gLat[i], r.gLon[i]);
            if (i > 0) {
                double[] q = pts.get(pts.size() - 1);
                double L = Math.hypot(w[0] - q[0], w[1] - q[1]);
                int k = (int) Math.min(50, Math.floor(L / 20));
                double a0 = q[2], a1 = r.gAlt[i];
                for (int j = 1; j <= k; j++) { double t = j / (k + 1.0); pts.add(new double[] { q[0] + t * (w[0] - q[0]), q[1] + t * (w[1] - q[1]), a0 + t * (a1 - a0), q[3] + t * L }); }
                pts.add(new double[] { w[0], w[1], a1, q[3] + L });
            } else pts.add(new double[] { w[0], w[1], r.gAlt[0], 0 });
        }
        int np = pts.size();
        rtE = new double[np]; rtN = new double[np]; rtA = new double[np]; rtS = new double[np];
        for (int i = 0; i < np; i++) { double[] q = pts.get(i); rtE[i] = q[0]; rtN[i] = q[1]; rtA[i] = q[2]; rtS[i] = q[3]; }
        if (ap && np >= 2 && !camMode(mode) && mode != FREE) {
            e = rtE[0]; n = rtN[0];
            int j = 1; while (j < rtE.length - 1 && Math.hypot(rtE[j] - e, rtN[j] - n) < 3) j++;
            yaw = (Math.atan2(rtE[j] - e, rtN[j] - n) / D2R + 360) % 360;
            place(airplane());
            if (airplane()) {
                aimPending = false;
                yaw = (Math.atan2(rtE[j] - e, rtN[j] - n) / D2R + 360) % 360;
                double alt = Double.isNaN(rtA[0]) ? 150 : Math.max(mode == JET ? 300 : 120, rtA[0]);
                u = ground(e, n) + alt; apHdg = yaw; apAlt = u; apOn = atOn = true; apSpd = mode == JET ? 220 : 50;
            }
        }
        msg("Trasa " + r.summary() + (ap ? " · autopilot" : ""));
    }

    /** Autopilot po trase: prepise packy (pilot ho kdykoli prerusi, po 3 s bez packy pokracuje). */
    /** Posledni limit autopilota auta [km/h] (HUD). */
    private double apLimit = Double.NaN;

    /**
     * Rychlostni limit silnice pod vozidlem podle druhu z OSM (nejblizsi usek do 25 m): dalnice/rychlostni 130, silnice I. tridy 90,
     * II. tridy 80, III. tridy 60, mistni/obytna 50, obsluzna a polni 30, cesta 15. Bez dat 50.
     */
    private double roadLimitKmh(double pe, double pn) {
        double best = 25 * k20, x = wx(pe), y = wy(pn);
        int kind = -1;
        for (OsmLayer.Tile t : osmTiles) for (OsmLayer.Road r : t.r) {
            if (r.kind < 0 || r.kind > 6 || x < r.x0 - best || x > r.x1 + best || y < r.y0 - best || y > r.y1 + best) continue;
            for (int i = 0; i + 1 < r.x.length; i++) {
                double ax = r.x[i], ay = r.y[i], bx = r.x[i + 1], by = r.y[i + 1], dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
                double tt = l2 < 1e-9 ? 0 : clamp(((x - ax) * dx + (y - ay) * dy) / l2, 0, 1);
                double dd = Math.hypot(ax + dx * tt - x, ay + dy * tt - y);
                if (dd < best) { best = dd; kind = r.kind; }
            }
        }
        final double[] LIM = { 130, 90, 80, 60, 50, 30, 15 };
        return kind < 0 ? 50 : LIM[kind];
    }

    private void routeAutopilot() {
        long now = SystemClock.uptimeMillis();
        yieldVeh = null;
        if (Math.abs(lx) + Math.abs(ly) + Math.abs(rx) + Math.abs(ry) > 0.08) manualAt = now;
        if (now - manualAt < 3000) { apState = "ručně (autopilot za 3 s)"; return; }
        double v = Math.abs(spd), hv = Math.hypot(ve_, vn_);
        double look = mode == ROBOT || mode == WALK ? Math.max(1.5, v * 2.5) : mode == RC || mode == BIKE ? Math.max(3, v * 1.0) : mode == CAR || mode == MOTO ? Math.max(7, v * 1.3)
                : mode == DRONE ? Math.max(6, hv * 2) : Math.max(300, v * 8);
        RouteFollower.State s = rf.update(lat(n), lon(e), mode == DRONE ? hv : v, look, now);
        rs = s;
        double[] aim = en(s.aimLat, s.aimLon);
        double brg = (Math.atan2(aim[0] - e, aim[1] - n) / D2R + 360) % 360;
        double he = ((brg - yaw + 540) % 360) - 180;
        lx = ly = rx = ry = 0;
        if (s.done) {
            apState = "v cíli";
            if (mode == ROBOT || mode == RC || mode == CAR || mode == WALK || twoWheel()) ly = (float) clamp(-spd * 0.5, -1, 0);
            else if (mode == DRONE) { double[] br = { -ve_, -vn_ }; double sn = Math.sin(yaw * D2R), cs = Math.cos(yaw * D2R);
                ry = (float) clamp((br[0] * sn + br[1] * cs) * 0.25, -1, 1); rx = (float) clamp((br[0] * cs - br[1] * sn) * 0.25, -1, 1); }
            else if (airplane()) { apHdg = (apHdg + 3 * 0.02 * 50 + 360) % 360; }   // krouzit nad cilem
            return;
        }
        apState = s.off ? "mimo trasu – vracím se" : "autopilot";
        switch (mode) {
            case ROBOT: case WALK: {
                double vT = Math.min(mode == WALK ? 1.4 : 0.9, Math.max(0.15, s.remain * 0.4));
                yieldVeh = mustYield(vT * Math.sin(yaw * D2R), vT * Math.cos(yaw * D2R));
                if (yieldVeh != null) { apState = "čekám – projíždí " + Transit.typeName(yieldVeh.type) + " " + yieldVeh.label(); vT = 0; }
                rx = (float) clamp(he / 45, -1, 1);
                ly = Math.abs(he) > 50 ? 0 : (float) clamp(vT * Math.cos(he * D2R), 0, 1);
                break;
            }
            case RC: case CAR: case BIKE: case MOTO: {
                boolean car = mode == CAR || mode == MOTO;
                double lim = car ? roadLimitKmh(e, n) : 0;                    // rychlost podle druhu silnice z OSM (ne pevnych 50 km/h)
                double cruise = car ? lim / 3.6 : mode == BIKE ? 5 : 6, wb = mode == CAR ? 2.93 : mode == MOTO ? 1.45 : mode == BIKE ? 1.05 : 0.27, maxSteer = car ? 35 : 30;
                if (car) { apLimit = lim; if (!s.off) apState = String.format(Locale.US, "autopilot · limit %.0f km/h", lim); }
                double ahead = car ? 45 : 12;
                double[] p1 = route.at(s.along + 3), p2 = route.at(s.along + ahead);
                double b2 = RoutePlan.bearing(p1[0], p1[1], p2[0], p2[1]);
                double turn = Math.abs(((b2 - s.routeBrg + 540) % 360) - 180);
                double vT = cruise * (turn > 70 ? 0.3 : turn > 35 ? 0.55 : turn > 15 ? 0.8 : 1);
                vT = Math.min(vT, Math.sqrt(2 * 2.5 * Math.max(0, s.remain - 2)));
                yieldVeh = mustYield(Math.max(vT, spd) * Math.sin(yaw * D2R), Math.max(vT, spd) * Math.cos(yaw * D2R));
                if (yieldVeh != null) { apState = "čekám – projíždí " + Transit.typeName(yieldVeh.type) + " " + yieldVeh.label(); vT = 0; }
                double ld = Math.max(1, Math.hypot(aim[0] - e, aim[1] - n));
                double delta = Math.atan2(2 * wb * Math.sin(he * D2R), ld) / D2R;          // pure pursuit
                double eff = maxSteer / (1 + (car ? v * v / 300 : v * v / 400));
                rx = (float) clamp(delta / eff, -1, 1);
                ly = (float) clamp((vT - spd) * (car ? 0.35 : 0.5) + (vT > 0.5 ? 0.12 : 0), -1, 1);
                break;
            }
            case DRONE: {
                double agl = Double.isNaN(s.aimAlt) ? 30 : s.aimAlt;
                double altT = Math.max(ground(e, n), ground(aim[0], aim[1])) + agl;
                ly = (float) clamp((altT - u) * 0.35, -1, 1);
                lx = (float) clamp(he / 40, -1, 1);
                boolean climbing = u - ground(e, n) < agl * 0.5;                         // nejdriv vystoupat
                double vT = climbing ? 0 : Math.min(Math.max(1, route.cruise), Math.sqrt(2 * 1.5 * Math.max(0, s.remain - 1)));
                double dve = vT * Math.sin(brg * D2R) - ve_, dvn = vT * Math.cos(brg * D2R) - vn_;
                double sn = Math.sin(yaw * D2R), cs = Math.cos(yaw * D2R);
                ry = (float) clamp((dve * sn + dvn * cs) * 0.22, -1, 1);
                rx = (float) clamp((dve * cs - dvn * sn) * 0.22, -1, 1);
                break;
            }
            case PLANE: case JET: {
                apOn = true; atOn = true; apSpd = mode == JET ? 220 : 50;
                double agl = Double.isNaN(s.aimAlt) ? 150 : Math.max(mode == JET ? 300 : 120, s.aimAlt);
                apHdg = brg;
                apAlt = Math.max(ground(e, n), ground(aim[0], aim[1])) + agl;
                break;
            }
        }
    }

    /** Trasa ve 3D: po zemi fialove, vzduchem azurove ve vysce se sloupky v bodech; cilovy bod autopilota. */
    private void drawRoute(Canvas c) {
        if (route == null || rtE.length < 2) return;
        boolean air = route.mode == RoutePlan.AIR;
        p.setStyle(Paint.Style.STROKE); p.setStrokeCap(Paint.Cap.ROUND); p.setStrokeJoin(Paint.Join.ROUND);
        double done = rs != null ? rs.along : -1;
        for (int pass = 0; pass < 2; pass++) {
            pth.reset();
            boolean pen = false;
            double pxc = 0, pyc = 0, pzc = -1;
            for (int i = 0; i < rtE.length; i++) {
                boolean isDone = rtS[i] < done;
                if ((pass == 0) != isDone && !(pass == 1 && i + 1 < rtE.length && rtS[i + 1] >= done)) { pen = false; pzc = -1; continue; }
                if (Math.hypot(rtE[i] - cx, rtN[i] - cy) > 2500) { pen = false; pzc = -1; continue; }
                double h = ground(rtE[i], rtN[i]) + (air && !Double.isNaN(rtA[i]) ? rtA[i] : 0.35);
                toCam(rtE[i], rtN[i], h, rc, 0);
                double zc = rc[2];
                if (zc < NEAR) {
                    if (pen && pzc >= NEAR) { double tt = (NEAR - pzc) / (zc - pzc); scr(pxc + (rc[0] - pxc) * tt, pyc + (rc[1] - pyc) * tt, NEAR, sp2, 0); pth.lineTo(sp2[0], sp2[1]); }
                    pen = false; pxc = rc[0]; pyc = rc[1]; pzc = zc; continue;
                }
                scr(rc[0], rc[1], zc, sp2, 0);
                if (!pen && pzc >= 0 && pzc < NEAR) { double tt = (NEAR - pzc) / (zc - pzc); scr(pxc + (rc[0] - pxc) * tt, pyc + (rc[1] - pyc) * tt, NEAR, rs2, 0); pth.moveTo(rs2[0], rs2[1]); pen = true; }
                if (pen) pth.lineTo(sp2[0], sp2[1]); else pth.moveTo(sp2[0], sp2[1]);
                pen = true; pxc = rc[0]; pyc = rc[1]; pzc = zc;
            }
            p.setColor(0x90000000); p.setStrokeWidth(7 * d); c.drawPath(pth, p);
            p.setColor(pass == 0 ? 0xFF9E9E9E : air ? 0xFF00E5FF : 0xFF7C4DFF); p.setStrokeWidth(4 * d); c.drawPath(pth, p);
        }
        // sloupky v bodech trasy (vzduchem) a cislo bodu
        float[] a = new float[3], b = new float[3];
        txt.setTextSize(11 * d);
        for (int k = 0; k < route.wps.size(); k++) {
            RoutePlan.Wp w = route.wps.get(k);
            double[] q = en(w.lat, w.lon);
            if (Math.hypot(q[0] - cx, q[1] - cy) > 3000) continue;
            double g = ground(q[0], q[1]), top = g + (air ? w.alt : 2.5);
            if (!projVis(q[0], q[1], g, a) || !projVis(q[0], q[1], top, b)) continue;
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(air ? 0xCC00E5FF : 0xCC7C4DFF); c.drawLine(a[0], a[1], b[0], b[1], p);
            p.setStyle(Paint.Style.FILL); p.setColor(k == 0 ? 0xFF43A047 : k == route.wps.size() - 1 ? 0xFFE53935 : air ? 0xFF00ACC1 : 0xFF7C4DFF);
            c.drawCircle(b[0], b[1], 9 * d, p);
            String s = String.valueOf(k + 1);
            c.drawText(s, b[0] - txt.measureText(s) / 2, b[1] + 4 * d, txt);
        }
        if (routeAp && rs != null && !rs.done) {                                         // cilovy bod autopilota
            double[] q = en(rs.aimLat, rs.aimLon);
            double h = ground(q[0], q[1]) + (air && !Double.isNaN(rs.aimAlt) ? rs.aimAlt : 0.5);
            if (projVis(q[0], q[1], h, a)) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFFEB3B);
                Path dm = new Path(); dm.moveTo(a[0], a[1] - 7 * d); dm.lineTo(a[0] + 7 * d, a[1]); dm.lineTo(a[0], a[1] + 7 * d); dm.lineTo(a[0] - 7 * d, a[1]); dm.close();
                c.drawPath(dm, p);
            }
        }
        p.setStrokeCap(Paint.Cap.BUTT);
        txt.setTextSize(12 * d);
    }

    /** Radek HUD o trase. */
    private String routeLine() {
        if (route == null) return null;
        if (rs == null) return "Trasa: " + route.summary() + (routeAp ? " · autopilot čeká" : "");
        RoutePlan.Step st = rs.step >= 0 && rs.step < route.steps.size() ? route.steps.get(rs.step) : null;
        return String.format(Locale.US, "Trasa: %s do cíle · %s%s", RouteFollower.distText(rs.remain), routeAp ? apState : "ručně",
                st != null && !rs.done ? " · za " + RouteFollower.distText(rs.toStep) + ": " + st.text : "");
    }

    /** Zapnout / vypnout autopilota po trase (tlacitko). */
    public void toggleRouteAp() {
        if (route == null) return;
        routeAp = !routeAp; manualAt = 0;
        if (!routeAp && airplane()) { apOn = atOn = false; }
        msg(routeAp ? "Autopilot po trase" : "Autopilot trasy vypnut");
    }

    // ------------------------------------------------------------ stihacka: rakety a bomby (efekt, bez skod na mape)
    private double animPhase, animAmp;
    private final double[] tw3 = new double[3];
    private final boolean[] mslOn = new boolean[4], bombOn = new boolean[2];
    private int nextMsl;

    private static final class Shot {
        boolean bomb, gun, guided, enemy, jav, manpad, shell;   // enemy: střela pozemní jednotky; jav: Javelin; manpad: PVO z ramene; shell: tankový granát
        double dmg = 35;                                   // poškození (pěchota 100 HP, BVP 300, tank 500; operátor 100)
        Unit ut;                                           // Javelin: cíl
        double ue, un, uu;                                 // poslední známá poloha cíle Javelinu
        Threat tgt;                                        // navadena raketa (hra): cil z cvicneho naletu
        double e, n, u, ve, vn, vu, t, v0;
        final float[] trail = new float[60];              // posledni polohy (e, n, u) x 20
        int tn;
    }

    private static final class Boom { double e, n, u, t, size; }

    private final List<Shot> shots = new ArrayList<Shot>();
    private final List<Boom> booms = new ArrayList<Boom>();

    private int rockets = 38, ammo = 500, burst, nextPod;
    private double burstT;
    private static final int ROCKETS = 38, AMMO = 500;

    private void rearm() { java.util.Arrays.fill(mslOn, true); java.util.Arrays.fill(bombOn, true); nextMsl = 0; rockets = ROCKETS; ammo = AMMO; guided = GUIDED; }

    // ------------------------------------------------------------ hra: navadene rakety proti cilum cvicneho naletu
    // Zamyka se jen na simulovane cile naletu (threats) - nikdy na letadla, vozidla ani jine objekty mapy.
    private int guided = 8;
    private static final int GUIDED = 8;
    private static final double LOCK_RANGE = 8000, LOCK_COS = 0.70;  // do 8 km, kuzel ~45 st. od nosu

    public int guidedLeft() { return guided; }

    /** Cil v zamerovaci: nejblizsi cil naletu v kuzelu pred nosem. */
    private Threat lockTarget() {
        if (threats.isEmpty() || !(mode == HELI || mode == JET)) return null;
        double cp = Math.cos(pitch * D2R), fx = cp * Math.sin(yaw * D2R), fy = cp * Math.cos(yaw * D2R), fz = Math.sin(pitch * D2R);
        Threat best = null; double bd = LOCK_RANGE;
        for (Threat t : threats) {
            double dx = t.e - e, dy = t.n - n, dz = t.u - u, dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (dd < 1 || dd > bd) continue;
            if ((dx * fx + dy * fy + dz * fz) / dd < LOCK_COS) continue;
            best = t; bd = dd;
        }
        return best;
    }

    /** Odpal navadenou raketu na zamceny cil (jen kdyz neco je v zamerovaci). */
    public void fireGuided() {
        if (!(mode == HELI || mode == JET)) return;
        if (guided <= 0) { msg("Naváděné rakety došly – přistaň a zastav (doplní se)"); return; }
        Threat t = lockTarget();
        if (t == null) { msg(threats.isEmpty() ? "Žádný cíl – zapni cvičný nálet" : "Žádný cíl v zaměřovači – natoč nos k cíli (do 8 km)"); return; }
        double[] q = mode == HELI ? Model3D.HELI_POD[nextPod] : Model3D.JET_MSL[nextPod * 3];
        nextPod ^= 1;
        launch(false, mode == HELI ? new double[] { q[0] + 0.8, q[1], q[2] } : q);
        Shot s = shots.get(shots.size() - 1);
        s.guided = true; s.tgt = t;
        guided--;
        msg(String.format(Locale.US, "Naváděná raketa na %s %.1f km (zbývá %d)", t.name4(),
                Math.sqrt((t.e - e) * (t.e - e) + (t.n - n) * (t.n - n) + (t.u - u) * (t.u - u)) / 1000, guided));
    }

    /** Navedeni: mireni na predpokladane misto setkani, otaceni nejvyse TURN st./s, rychlost ~450 m/s. */
    private static final double G_SPEED = 450, G_TURN = 35, G_LIFE = 16;

    private void steerGuided(Shot s, double dt) {
        double v = Math.sqrt(s.ve * s.ve + s.vn * s.vn + s.vu * s.vu);
        double vt = s.t < 0.3 ? v : Math.min(G_SPEED, Math.max(v, s.v0) + 350 * dt);
        if (v < 1) return;
        double ux = s.ve / v, uy = s.vn / v, uz = s.vu / v;
        Threat t = s.tgt;
        if (t != null && !threats.contains(t)) t = s.tgt = null;          // cil uz zmizel (sestrelen / dopad): leti rovne
        if (t != null && s.t > 0.3) {
            double tv = t.v, th = t.hdg * D2R, tp = t.pitch * D2R;
            double tve = tv * Math.cos(tp) * Math.sin(th), tvn = tv * Math.cos(tp) * Math.cos(th), tvu = tv * Math.sin(tp);
            double dx = t.e - s.e, dy = t.n - s.n, dz = t.u - s.u, dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double tgo = dd / Math.max(50, vt);
            double ax = dx + tve * tgo, ay = dy + tvn * tgo, az = dz + tvu * tgo, al = Math.sqrt(ax * ax + ay * ay + az * az);
            if (al > 1e-6) {
                ax /= al; ay /= al; az /= al;
                double cosA = clamp(ux * ax + uy * ay + uz * az, -1, 1), ang = Math.acos(cosA), mx = G_TURN * D2R * dt;
                if (ang > 1e-6) {
                    double k = Math.min(1, mx / ang);                     // otocit cast uhlu smerem k cili
                    ux += (ax - ux) * k; uy += (ay - uy) * k; uz += (az - uz) * k;
                    double ul = Math.sqrt(ux * ux + uy * uy + uz * uz); ux /= ul; uy /= ul; uz /= ul;
                }
            }
        }
        s.ve = ux * vt; s.vn = uy * vt; s.vu = uz * vt;
    }

    private static int count(boolean[] b) { int k = 0; for (boolean q : b) if (q) k++; return k; }

    public int missiles() { return mode == HELI ? rockets : count(mslOn); }
    public int bombs() { return mode == HELI ? ammo : count(bombOn); }

    /** Odpal rakety (stridave z leve a prave strany), leti rovne ve smeru letadla. */
    public void fireMissile() {
        if (mode == HELI) {                                                  // neridene rakety strídave z raketnic, po dvou
            if (rockets <= 0) { msg("Rakety došly – přistaň a zastav rotor (doplní se)"); return; }
            for (int k = 0; k < 2 && rockets > 0; k++) {
                double[] q = Model3D.HELI_POD[nextPod]; nextPod ^= 1;
                launch(false, new double[] { q[0] + 0.8, q[1], q[2] });
                rockets--;
            }
            msg(String.format(Locale.US, "Rakety (zbývá %d)", rockets));
            return;
        }
        if (mode != JET) return;
        for (int k = 0; k < 4; k++) {
            int i = (nextMsl + k) % 4;
            if (!mslOn[i]) continue;
            mslOn[i] = false; nextMsl = i + 1;
            launch(false, Model3D.JET_MSL[i]);
            msg(String.format(Locale.US, "Raketa odpálena (zbývá %d)", missiles()));
            return;
        }
        msg("Rakety došly – přistaň a zastav (doplní se)");
    }

    /** Shoz bomby: pada s rychlosti letadla. */
    public void dropBomb() {
        if (mode == HELI) {                                                  // kanon: davka 20 ran (15 ran/s), stopovky
            if (ammo <= 0) { msg("Munice došla – přistaň a zastav (doplní se)"); return; }
            burst = Math.min(ammo, burst + 20);
            return;
        }
        if (mode != JET) return;
        for (int i = 0; i < 2; i++) {
            if (!bombOn[i]) continue;
            if (onGround) { msg("Bomby až ve vzduchu"); return; }
            bombOn[i] = false;
            launch(true, Model3D.JET_BOMB[i]);
            msg(String.format(Locale.US, "Bomba shozena (zbývá %d)", bombs()));
            return;
        }
        msg("Bomby došly – přistaň a zastav (doplní se)");
    }

    private void launch(boolean bomb, double[] q) {
        Shot s = new Shot();
        s.bomb = bomb;
        Model3D.toWorld(q[0], q[1], q[2], yaw, pitch, roll, e, n, u, tw3);
        s.e = tw3[0]; s.n = tw3[1]; s.u = tw3[2];
        double cp = Math.cos(pitch * D2R), dx = cp * Math.sin(yaw * D2R), dy = cp * Math.cos(yaw * D2R), dz = Math.sin(pitch * D2R);
        s.v0 = mode == HELI ? Math.max(spd, 40) : spd;
        if (mode == HELI) { s.ve = ve_ + dx * 40; s.vn = vn_ + dy * 40; s.vu = vu_ + dz * 40; }
        else { s.ve = dx * spd; s.vn = dy * spd; s.vu = dz * spd - (bomb ? 1.5 : 0.5); }
        shots.add(s);
        if (audio != null && !bomb) audio.bang++;
    }

    /** Jedna strela kanonu z hlavne pod nosem (1000 m/s + rychlost vrtulniku, maly rozptyl). */
    private void gunRound() {
        double[] q = Model3D.HELI_GUN;
        Model3D.toWorld(q[0] + 1.0, q[1], q[2], yaw, pitch, roll, e, n, u, tw3);
        double cp = Math.cos(pitch * D2R), dx = cp * Math.sin(yaw * D2R), dy = cp * Math.cos(yaw * D2R), dz = Math.sin(pitch * D2R), v = 1000;
        Shot s = new Shot();
        s.gun = true; s.dmg = 60; s.e = tw3[0]; s.n = tw3[1]; s.u = tw3[2];
        s.ve = ve_ + dx * v + rnd.nextGaussian() * 3; s.vn = vn_ + dy * v + rnd.nextGaussian() * 3; s.vu = vu_ + dz * v + rnd.nextGaussian() * 3;
        shots.add(s);
        ammo--;
    }

    private final java.util.Random rnd = new java.util.Random();

    private void stepShots(double dt) {
        if (unlimited && (mode == JET || mode == HELI)) { java.util.Arrays.fill(mslOn, true); java.util.Arrays.fill(bombOn, true); rockets = ROCKETS; ammo = AMMO; guided = GUIDED; }   // neomezená munice
        if (figBurst > 0) { figBurstT += dt; while (figBurstT > 1 / 11.0 && figBurst > 0) { figBurstT -= 1 / 11.0; figBurst--; figRound(); } } else figBurstT = 0;
        stepUnits(dt);
        stepDefense(dt);
        stepUavs(dt);
        if (mode == JET && onGround && Math.abs(spd) < 3 && (count(mslOn) < 4 || count(bombOn) < 2)) { rearm(); msg("Výzbroj doplněna"); }
        if (mode == HELI && onGround && spd < 1 && rotorRps < 3.3 && (rockets < ROCKETS || ammo < AMMO)) { rearm(); msg("Výzbroj doplněna"); }
        if (mode == HELI && burst > 0) {
            burstT += dt;
            while (burstT > 1 / 15.0 && burst > 0 && ammo > 0) { burstT -= 1 / 15.0; burst--; gunRound(); }
            if (ammo <= 0) burst = 0;
            if (audio != null && burst % 5 == 0) audio.bang++;
        } else burstT = 0;
        stepRaid(dt);
        for (int i = booms.size() - 1; i >= 0; i--) { Boom b = booms.get(i); b.t += dt; if (b.t > 4) booms.remove(i); }
        for (int i = shots.size() - 1; i >= 0; i--) {
            Shot s = shots.get(i);
            s.t += dt;
            if (s.jav) {
                steerJav(s, dt);
            } else if (s.guided) {
                steerGuided(s, dt);
            } else if (s.gun) {
                s.vu -= G * dt;
            } else if (s.bomb) {
                s.vu -= G * dt;
                double k = Math.exp(-0.01 * dt); s.ve *= k; s.vn *= k;
            } else if (s.t > 0.4) {                                              // motor rakety: zrychli na ~750 m/s
                double v = Math.sqrt(s.ve * s.ve + s.vn * s.vn + s.vu * s.vu), vt = Math.min(750, Math.max(v, s.v0) + 300 * dt);
                if (v > 1) { s.ve *= vt / v; s.vn *= vt / v; s.vu *= vt / v; }
                s.vu -= 0.5 * G * dt;
            } else s.vu -= G * dt;
            double ne = s.e + s.ve * dt, nn = s.n + s.vn * dt, nu = s.u + s.vu * dt;
            if (s.enemy) {                                                       // střela pozemní jednotky: zásah cíle (operátor / prostředek)
                double[] q = prey();
                if (preyOn() && segPoint(s.e, s.n, s.u, ne, nn, nu, q[0], q[1], q[2] + Math.max(0.3, q[3] * 0.4)) < Math.max(0.45, q[3] * 0.35)) {
                    shots.remove(i);
                    if (s.shell) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = nu; b.size = 7; booms.add(b); if (audio != null) audio.bang++; }
                    preyDamage(s.dmg, s.shell ? "Zásah tankovým granátem" : s.dmg > 35 ? "Zásah kanónem BVP" : "Zásah střelbou pěchoty");
                    continue;
                }
                Object ha = null;
                for (Uav a : uavs) if (segPoint(s.e, s.n, s.u, ne, nn, nu, a.e, a.n, a.u) < 1.6) ha = a;
                if (ha == null) for (Def dd2 : defs) if (segPoint(s.e, s.n, s.u, ne, nn, nu, dd2.e, dd2.n, dd2.u + 1.1) < 1.1) ha = dd2;
                if (ha == null) for (Ic c2 : swarm) if (c2.alive && segPoint(s.e, s.n, s.u, ne, nn, nu, c2.e, c2.n, c2.u) < 0.5) ha = c2;
                if (ha != null) {
                    shots.remove(i);
                    if (s.shell) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = nu; b.size = 7; booms.add(b); if (audio != null) audio.bang++; }
                    assetDamage(ha, s.dmg);
                    continue;
                }
                if (s.t > (s.shell ? 6 : 3) || nu <= ground(ne, nn) || hitsBuilding(ne, nn, nu - 0.3, nu + 0.3, 0.3)) {
                    if (s.shell || nu <= ground(ne, nn) + 1) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = Math.max(nu, ground(ne, nn)); b.size = s.shell ? 7 : 1.2; booms.add(b); }
                    if (s.shell) { if (audio != null) audio.bang++; double dq = Math.sqrt((ne - q[0]) * (ne - q[0]) + (nn - q[1]) * (nn - q[1]) + (nu - q[2]) * (nu - q[2])); if (preyOn() && dq < 7) preyDamage(s.dmg * (1 - dq / 7), "Zasažen střepinami granátu"); }
                    shots.remove(i);
                    continue;
                }
                s.e = ne; s.n = nn; s.u = nu;
                continue;
            }
            Unit hu = s.bomb ? null : hitUnit(s.e, s.n, s.u, ne, nn, nu, s.jav ? 2.5 : 0);
            if (hu != null) {                                                    // zásah pozemní jednotky
                damageUnit(hu, s.jav ? 450 : s.manpad ? 120 : s.gun ? (s.dmg > 35 ? 60 : s.dmg) : 160, s.jav ? "Javelinem" : s.gun ? "střelbou" : "raketou");
                if (!s.gun) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = nu; b.size = s.jav ? 8 : 6; booms.add(b); splash(ne, nn, nu, 6, 120, hu); if (audio != null) audio.bang++; }
                shots.remove(i);
                continue;
            }
            Threat th = s.bomb || s.jav ? null : hitThreat(s.e, s.n, s.u, ne, nn, nu, s.gun ? (s.dmg < 40 ? 1.5 : 3.5) : 12);
            if (th != null) {                                                    // sestrel cile cvicneho naletu
                killThreat(th, s.gun ? "kanónem" : s.guided ? "naváděnou raketou" : "raketou");
                shots.remove(i);
                continue;
            }
            if (s.gun && (s.t > 2.5 || nu <= ground(ne, nn) || hitsBuilding(ne, nn, nu - 0.5, nu + 0.5, 0.5))) {
                if (nu <= ground(ne, nn) + 1 && s.t < 2.5) { Boom b = new Boom(); b.e = ne; b.n = nn; b.u = ground(ne, nn); b.size = 1.5; booms.add(b); }
                shots.remove(i);
                continue;
            }
            boolean hit = nu <= ground(ne, nn) || hitsBuilding(ne, nn, nu - 1, nu + 1, 1) || !s.bomb && s.t > (s.guided || s.jav ? G_LIFE + 6 : 8);
            if (s.tn < 20) s.tn++;
            System.arraycopy(s.trail, 0, s.trail, 3, 57);
            s.trail[0] = (float) s.e; s.trail[1] = (float) s.n; s.trail[2] = (float) s.u;
            s.e = ne; s.n = nn; s.u = hit ? Math.max(nu, ground(ne, nn)) : nu;
            if (hit) {
                Boom b = new Boom(); b.e = s.e; b.n = s.n; b.u = s.u; b.size = s.bomb ? 28 : s.jav || s.manpad ? 6 : mode == HELI ? 7 : 12;
                booms.add(b); shots.remove(i);
                splash(s.e, s.n, s.u, s.bomb ? 30 : s.jav ? 6 : 8, s.bomb ? 600 : s.jav ? 300 : 150, null);       // tlaková vlna na pozemní jednotky
                if (s.jav || s.manpad) continue;
                if (audio != null) audio.bang++;
                double dd = Math.hypot(s.e - e, s.n - n);
                if (mode != HELI) msg((s.bomb ? "Výbuch bomby" : "Výbuch rakety") + String.format(Locale.US, " %.1f km od letadla", dd / 1000));
            }
        }
    }

    // ------------------------------------------------------------ cvicny nalet: simulovane utocne drony a strely s plochymi kridly
    // (jen v simulaci: prilet od vychodu na nahodna mista kolem hrace, sestrel kanonem nebo raketou, dopad = efekt bez skod na mape)
    private static final class Threat {
        boolean cruise;                                     // = kind == K_CRUISE
        int kind;                                           // K_SHAHED, K_CRUISE, K_FPV
        double e, n, u, hdg, v, pitch, tE, tN, alt, oE, oN;                // oE, oN: odchylka zásahu od cíle
        boolean dive;
        boolean hunt; double life, wpE, wpN, wpAlt, lostT; // FPV: lov hrace, vydrz baterie, bod hledani
        boolean jam, spotted;                              // šáhid zmaten rušičkou; spotted = našel pozorovací dron

        String name() { return kind == K_CRUISE ? "střela" : kind == K_FPV ? "FPV" : "šáhid"; }
        String name4() { return kind == K_CRUISE ? "střelu" : kind == K_FPV ? "FPV dron" : "šáhid"; }
        String name7() { return kind == K_CRUISE ? "střelou" : kind == K_FPV ? "FPV dronem" : "šáhidem"; }
        double radius() { return kind == K_CRUISE ? 2.5 : kind == K_FPV ? 0.7 : 1.5; }
    }

    static final int K_SHAHED = 0, K_CRUISE = 1, K_FPV = 2;
    private double pvE, pvN, pvU, ppE = Double.NaN, ppN, ppU;   // odhad rychlosti hrace (pro FPV)

    private final List<Threat> threats = new ArrayList<Threat>();
    public boolean raid;
    private double raidNext, raidT, sirenUntil;
    public int raidDown, raidHit, raidSpawned;

    /** Zapnout / vypnout cvicny nalet (sirena 60 s, prvni cile za ~20 s). */
    /** Volby útoku: vzdušné hrozby, pěchota, technika, cíl (0 = co právě řídíš, 1 = operátor, 2 = prostředek), intenzita 0–2, neomezená munice. */
    public boolean rShahed = true, rCruise = true, rFpv = true, rInf, rArmor, unlimited = true;
    public int raidTarget, raidLevel = 1;
    public void setRaid(boolean on) {
        raid = on;
        if (on) {
            raidNext = 4; raidT = 0; sirenUntil = rShahed || rCruise || rFpv ? 60 : 0; raidDown = raidHit = raidSpawned = 0; threats.clear(); units.clear(); unitNext = 3; figHp = vehHp = 100;
            String w = (rShahed || rCruise || rFpv ? "vzdušné hrozby" : "") + (rInf ? (rShahed || rCruise || rFpv ? ", " : "") + "pěchota" : "") + (rArmor ? ", technika" : "");
            msg("Cvičný útok: " + (w.length() == 0 ? "nic nevybráno – zapni hrozby v nastavení náletu" : w) + " · cíl: " + (raidTarget == 1 ? "operátor" : raidTarget == 2 ? "prostředek" : "co právě řídíš"));
        }
        else { threats.clear(); units.clear(); sirenUntil = 0; msg("Cvičný útok ukončen"); }
        if (audio != null) audio.siren = on;
    }

    private double[] raidCenter() { if (mode == FREE || camMode(mode)) return new double[] { cx, cy }; double[] q = prey(); return new double[] { q[0], q[1] }; }

    private void spawnThreat() {
        double k = rnd.nextDouble();
        if (rFpv && (k < 0.3 || !rShahed && !rCruise)) { spawnFpv(); return; }
        if (rCruise && (k < 0.5 || !rShahed)) { spawnOne(K_CRUISE, 0, 0, 0); return; }
        if (!rShahed) { if (rFpv) spawnFpv(); return; }
        int sw = 2 + rnd.nextInt(3);                                       // roj sahidu: 2-4 za sebou, kazdy na jine misto
        double brg = (50 + rnd.nextDouble() * 80) * D2R;
        for (int i = 0; i < sw; i++) spawnOne(K_SHAHED, brg, i * (250 + rnd.nextDouble() * 150), (rnd.nextDouble() - 0.5) * 400);
    }

    /** Sahid nebo strela: prilet z vychodu na nahodne misto kolem hrace. back / side = rozestup v roji [m]. */
    private void spawnOne(int kind, double brg, double back, double side) {
        Threat t = new Threat();
        t.kind = kind; t.cruise = kind == K_CRUISE;
        double[] c = raidCenter();
        if (brg == 0) brg = (50 + rnd.nextDouble() * 80) * D2R;
        double dist = (t.cruise ? 16000 + rnd.nextDouble() * 6000 : 7000 + rnd.nextDouble() * 4000) + back;
        t.e = c[0] + dist * Math.sin(brg) + side * Math.cos(brg); t.n = c[1] + dist * Math.cos(brg) - side * Math.sin(brg);
        double tr = rnd.nextDouble() * (t.cruise ? 25 : 12), ta = rnd.nextDouble() * 2 * Math.PI;   // cíl = řízený prostředek (rozptyl do 12 / 25 m)
        t.oE = tr * Math.sin(ta); t.oN = tr * Math.cos(ta);
        t.tE = c[0] + t.oE; t.tN = c[1] + t.oN;
        t.alt = t.cruise ? 50 + rnd.nextDouble() * 40 : 120 + rnd.nextDouble() * 180;
        t.u = ground(t.e, t.n) + t.alt;
        t.v = t.cruise ? 220 + rnd.nextDouble() * 30 : 45 + rnd.nextDouble() * 10;
        t.hdg = Math.atan2(t.tE - t.e, t.tN - t.n) / D2R;
        threats.add(t);
        raidSpawned++;
    }

    /** FPV: prileti nizko z 2-3 km, krouzi a hleda koristi (hrace) v okoli; baterie ~5 min. */
    private void spawnFpv() {
        Threat t = new Threat();
        t.kind = K_FPV;
        double[] c = raidCenter();
        double brg = rnd.nextDouble() * 2 * Math.PI, dist = 2000 + rnd.nextDouble() * 1000;
        t.e = c[0] + dist * Math.sin(brg); t.n = c[1] + dist * Math.cos(brg);
        t.alt = 25 + rnd.nextDouble() * 35; t.u = ground(t.e, t.n) + t.alt;
        t.v = 20; t.life = 240 + rnd.nextDouble() * 120;
        fpvWaypoint(t);
        t.hdg = Math.atan2(t.wpE - t.e, t.wpN - t.n) / D2R;
        threats.add(t);
        raidSpawned++;
    }

    private void fpvWaypoint(Threat t) {
        double[] c = raidCenter();
        double r = 200 + rnd.nextDouble() * 1300, a = rnd.nextDouble() * 2 * Math.PI;
        t.wpE = c[0] + r * Math.sin(a); t.wpN = c[1] + r * Math.cos(a); t.wpAlt = 20 + rnd.nextDouble() * 40;
    }

    /** Je hrac kořist (sedi ve vozidle / letadle / jde pesky)? Ve volne kamere ne. */
    private boolean preyOn() { return !(mode == FREE || camMode(mode)) && (preyIsFig() || !crashed); }

    /** FPV: hledani (bloudi po bodech, rozhlizi se 700 m), pak lov (prima honicka s predstihem), konec baterie = pad. */
    private boolean stepFpv(Threat t, double dt) {
        t.life -= dt;
        double g = ground(t.e, t.n);
        if (t.life <= 0) {                                                  // baterie dosla: strmy pad
            t.dive = true; t.hunt = false;
            t.pitch = -60; double hv = t.v * 0.5;
            t.e += Math.sin(t.hdg * D2R) * hv * dt; t.n += Math.cos(t.hdg * D2R) * hv * dt; t.u -= t.v * 0.86 * dt;
            return t.u <= g;
        }
        double[] pq = prey();
        double px = pq[0] - t.e, py = pq[1] - t.n, pz = pq[2] + Math.max(0.5, pq[3] * 0.3) - t.u, pd = Math.sqrt(px * px + py * py + pz * pz);
        if (preyOn()) {
            if (!t.hunt && pd < 700) { t.hunt = true; t.lostT = 0; msg(String.format(Locale.US, "FPV dron tě zahlédl – %.0f m!", pd)); if (audio != null) audio.bang++; }
            if (t.hunt && pd > 1300) { t.lostT += dt; if (t.lostT > 4) { t.hunt = false; fpvWaypoint(t); } } else t.lostT = 0;
        } else t.hunt = false;
        double ax, ay, az, vt;
        if (t.hunt) {
            vt = 42;
            double tgo = pd / vt;
            ax = px + pvE * tgo; ay = py + pvN * tgo; az = pz + pvU * tgo;
        } else {
            vt = 20;
            ax = t.wpE - t.e; ay = t.wpN - t.n; az = g + t.wpAlt - t.u;
            if (Math.hypot(ax, ay) < 40) fpvWaypoint(t);
        }
        t.v += clamp(vt - t.v, -15 * dt, 12 * dt);
        double want = Math.atan2(ax, ay) / D2R, dh = ((want - t.hdg + 540) % 360) - 180;
        t.hdg += clamp(dh, -120 * dt, 120 * dt);
        double hl = Math.max(1, Math.hypot(ax, ay));
        double vz = clamp(az / Math.max(0.5, hl / t.v), -t.v * 0.8, t.v * 0.6);
        if (!t.hunt) vz = clamp(az * 0.8, -6, 6);
        double hv = Math.sqrt(Math.max(0, t.v * t.v - vz * vz));
        t.pitch = Math.atan2(vz, Math.max(1, hv)) / D2R;
        t.e += Math.sin(t.hdg * D2R) * hv * dt; t.n += Math.cos(t.hdg * D2R) * hv * dt; t.u += vz * dt;
        double gg = ground(t.e, t.n);
        if (!t.hunt && t.u < gg + 8) t.u = gg + 8;                          // pri hledani nad zemi
        return t.u <= gg || hitsBuilding(t.e, t.n, t.u - 0.3, t.u + 0.3, 0.3);
    }

    private void stepRaid(double dt) {
        if (!raid) { if (audio != null) audio.siren = false; return; }
        raidT += dt;
        if (audio != null) audio.siren = raidT < sirenUntil;
        if ((rShahed || rCruise || rFpv) && raidT > raidNext && threats.size() < 6 + raidLevel * 5) { spawnThreat(); raidNext = raidT + (10 - raidLevel * 3) + rnd.nextDouble() * 10; }
        double[] pq = prey(); double qe = pq[0], qn = pq[1], qu = pq[2], qs = pq[3];
        if (!Double.isNaN(ppE) && dt > 1e-4) {                              // rychlost cíle (pro předstih FPV), vyhlazená
            double k = Math.min(1, dt * 3);
            pvE += ((qe - ppE) / dt - pvE) * k; pvN += ((qn - ppN) / dt - pvN) * k; pvU += ((qu - ppU) / dt - pvU) * k;
            if (Math.abs(pvE) > 400 || Math.abs(pvN) > 400 || Math.abs(pvU) > 200) pvE = pvN = pvU = 0;   // skok (teleport, zmena rezimu)
        }
        ppE = qe; ppN = qn; ppU = qu;
        for (int i = threats.size() - 1; i >= 0; i--) {
            Threat t = threats.get(i);
            if (t.kind == K_FPV) {
                if (stepFpv(t, dt)) {
                    Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = Math.max(t.u, ground(t.e, t.n)); b.size = 5;
                    booms.add(b); threats.remove(i);
                    double dme = Math.sqrt((t.e - qe) * (t.e - qe) + (t.n - qn) * (t.n - qn) + (t.u - qu) * (t.u - qu));
                    if (t.life > 0 && preyOn() && dme < Math.max(2, qs * 0.5) + 4) { raidHit++; preyHit("Zasažen FPV dronem"); }   // vybuch tesne vedle
                    else if (t.life > 0) { raidHit++; msg(String.format(Locale.US, "FPV dron narazil %.0f m od cíle", Math.hypot(t.e - qe, t.n - qn))); }
                    else msg("FPV dronu došla baterie");
                    if (audio != null) audio.bang++;
                    continue;
                }
                if (preyOn() && Math.sqrt((t.e - qe) * (t.e - qe) + (t.n - qn) * (t.n - qn) + (t.u - qu - qs * 0.3) * (t.u - qu - qs * 0.3)) < Math.max(2, qs * 0.5) + 1) {
                    threats.remove(i);
                    Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u; b.size = 6; booms.add(b);
                    raidHit++;
                    preyHit("Zasažen FPV dronem");
                }
                continue;
            }
            if (!t.dive && preyOn()) { t.tE = qe + t.oE; t.tN = qn + t.oN; }       // navádění na řízený prostředek (do střemhlavého sestupu)
            double de = t.tE - t.e, dn = t.tN - t.n, hd = Math.hypot(de, dn);
            double want = Math.atan2(de, dn) / D2R, dh = ((want - t.hdg + 540) % 360) - 180, rate = t.cruise ? 6 : 12;
            t.hdg += clamp(dh, -rate * dt, rate * dt);
            if (!t.dive && hd < (t.cruise ? 1200 : 500)) t.dive = true;               // zaverecny strmy sestup
            double g = ground(t.e, t.n), hv = t.v * Math.cos(t.pitch * D2R);
            double ahead = ground(t.e + Math.sin(t.hdg * D2R) * t.v * 3, t.n + Math.cos(t.hdg * D2R) * t.v * 3);
            double tu = t.dive ? g - 5 : Math.max(g, ahead) + t.alt, vz = clamp((tu - t.u) * (t.dive ? 2 : 0.5), -t.v * 0.7, t.v * 0.25);
            if (t.dive) vz = -Math.max(-vz, t.v * clamp((t.u - g) / Math.max(30, hd), 0.15, 0.9));
            t.pitch = Math.atan2(vz, Math.max(1, hv)) / D2R;
            t.e += Math.sin(t.hdg * D2R) * hv * dt; t.n += Math.cos(t.hdg * D2R) * hv * dt; t.u += vz * dt;
            boolean hitB = hitsBuilding(t.e, t.n, t.u - 1, t.u + 1, 1);
            if (t.u <= ground(t.e, t.n) || hitB) {
                Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = Math.max(t.u, ground(t.e, t.n)); b.size = t.cruise ? 30 : 16;
                booms.add(b); threats.remove(i); raidHit++;
                if (audio != null) audio.bang++;
                if (preyOn() && Math.hypot(t.e - qe, t.n - qn) < (t.cruise ? 30 : 15) && Math.abs(Math.max(t.u, ground(t.e, t.n)) - qu) < 20) { preyHit("Zasažen výbuchem – " + t.name()); continue; }
                msg(String.format(Locale.US, "Dopad: %s %.1f km od tebe (dopadů %d)", t.name(), Math.hypot(t.e - raidCenter()[0], t.n - raidCenter()[1]) / 1000, raidHit));
                continue;
            }
            if (!(mode == FREE || camMode(mode)) && Math.sqrt((t.e - qe) * (t.e - qe) + (t.n - qn) * (t.n - qn) + (t.u - qu) * (t.u - qu)) < Math.max(3, qs * 0.5) + 2) {
                threats.remove(i);
                Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u; b.size = 14; booms.add(b);
                preyHit("Srážka s " + t.name7());
            }
        }
    }

    /** Prolet strely usekem a -> b kolem nejakeho cile do vzdalenosti r. */
    private Threat hitThreat(double ae, double an, double au, double be, double bn, double bu, double r) {
        double dx = be - ae, dy = bn - an, dz = bu - au, l2 = dx * dx + dy * dy + dz * dz;
        for (Threat t : threats) {
            double k = l2 < 1e-9 ? 0 : clamp(((t.e - ae) * dx + (t.n - an) * dy + (t.u - au) * dz) / l2, 0, 1);
            double qe = ae + dx * k - t.e, qn = an + dy * k - t.n, qu = au + dz * k - t.u;
            if (qe * qe + qn * qn + qu * qu < (r + t.radius()) * (r + t.radius())) return t;
        }
        return null;
    }

    private void killThreat(Threat t, String how) {
        threats.remove(t);
        Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u; b.size = t.cruise ? 18 : t.kind == K_FPV ? 4 : 9; booms.add(b);
        raidDown++;
        if (audio != null) audio.bang++;
        msg(String.format(Locale.US, "Sestřelen%s %s %s (celkem %d)", t.cruise ? "a" : "", t.name(), how, raidDown));
    }

    /** Cile naletu: model, blizko i znacka se vzdalenosti (vzdy viditelna, i za kopcem polopruhledne). */
    private void drawRaid(Canvas c) {
        drawUnits(c);
        drawDefs(c);
        drawUavs(c);
        if (threats.isEmpty()) return;
        double[] l = sunVec();
        txt.setTextSize(11 * d);
        Threat lk = lockTarget();
        for (Threat t : threats) {
            double dd = Math.sqrt((t.e - cx) * (t.e - cx) + (t.n - cy) * (t.n - cy) + (t.u - cz) * (t.u - cz));
            if (dd < (t.kind == K_FPV ? 600 : 2500)) Model3D.draw(c, p, pth, projector, cx, cy, cz, t.cruise ? Model3D.M_CRUISE : t.kind == K_FPV ? Model3D.M_FPV : Model3D.M_ATKDRONE,
                    t.e, t.n, t.u, t.hdg, t.kind == K_FPV ? -Math.min(35, t.v) : t.pitch, 0, 1, l[0], l[1], l[2]);   // FPV: nakloneny dopredu podle rychlosti
            if (!proj(t.e, t.n, t.u, pt)) continue;
            boolean hid = hidden(pt[0], pt[1], pt[2]);
            float x = pt[0], y = pt[1], rr = 9 * d;
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(hid ? 0x88FF5252 : 0xFFFF5252);
            pth.reset(); pth.moveTo(x, y - rr); pth.lineTo(x + rr, y); pth.lineTo(x, y + rr); pth.lineTo(x - rr, y); pth.close();
            c.drawPath(pth, p);
            if (t == lk) {                                                       // zamceno pro navadenou raketu
                float q = rr * 1.9f;
                p.setColor(0xFFFFEB3B); p.setStrokeWidth(2.5f * d);
                c.drawRect(x - q, y - q, x + q, y + q, p);
                txt.setColor(0xFFFFEB3B); c.drawText("ZAMČENO", x - q, y - q - 4 * d, txt);
            }
            p.setStyle(Paint.Style.FILL);
            txt.setColor(hid ? 0x99FFCDD2 : 0xFFFFCDD2);
            if (t.kind == K_FPV && t.hunt) txt.setColor(0xFFFF1744);
            c.drawText(String.format(Locale.US, dd < 1000 ? "%s%s %.0f m" : "%s%s %.1f km", t.name(), t.kind == K_FPV ? (t.hunt ? " LOV" : " hledá") : "", dd < 1000 ? dd : dd / 1000), x + rr + 3 * d, y + 4 * d, txt);
        }
        txt.setColor(Color.WHITE);
        txt.setTextSize(12 * d);
    }

    /** Radek HUD naletu: pocty a nejblizsi cil (smer vuci pohledu). */
    private String raidLine() {
        if (!raid) return null;
        Threat best = null; double bd = 1e18;
        for (Threat t : threats) { double dd = Math.hypot(t.e - cx, t.n - cy); if (dd < bd) { bd = dd; best = t; } }
        String near = "";
        if (best != null) {
            double rel = ((Math.atan2(best.e - cx, best.n - cy) / D2R - cyaw + 540) % 360) - 180;
            near = String.format(Locale.US, " · nejbližší %s %.1f km %s %.0f°", best.name(), bd / 1000, rel < 0 ? "vlevo" : "vpravo", Math.abs(rel));
        }
        int ua = 0; for (Unit t : units) if (!t.dead) ua++;
        String gnd = rInf || rArmor ? String.format(Locale.US, " · na zemi %d · vyřazeno %d", ua, unitsKilled) : "";
        String df = defs.isEmpty() && swarm.isEmpty() && !jammer && uavs.isEmpty() ? "" : String.format(Locale.US, " · obrana: věž %d, laser %d, interceptory %d, úderný roj %d%s%s%s, zničila %d", defCount(0), defCount(1), swarmCount(0), swarmCount(1), jammer ? ", rušička" : "",
                uavCount(0) > 0 ? String.format(Locale.US, ", pozorovací dron %.0f %% (nalezeno %d)", uavHp(0), spotted) : "", uavCount(1) > 0 ? String.format(Locale.US, ", bojový dron %.0f %%", uavHp(1)) : "", defKills);
        String hp = df + String.format(Locale.US, " · %s %.0f %%%s", preyIsFig() ? "operátor" : "prostředek", preyIsFig() ? figHp : vehHp, immortal ? " (nesmrtelný)" : "");
        return String.format(Locale.US, "ÚTOK (cvičení): ve vzduchu %d · sestřeleno %d · dopadů %d%s%s%s", threats.size(), raidDown, raidHit, gnd, hp, near);
    }

    // ------------------------------------------------------------ RTK zakladna (z modulu): stativ s anténou a popisek
    private volatile double[] basePos;
    private volatile String baseLbl = "";

    public void setBase(double[] b, String label) { basePos = b; baseLbl = label == null ? "" : label; }

    /** RTK rovery a dalsi pohyblive prijimace GNSS (Sensor Hub, dron) z uzlu modulu: tyc se znackou, sipka smeru na zemi, popisek. */
    private volatile java.util.List<Rovers.R> rovers = new java.util.ArrayList<Rovers.R>();

    public void setRovers(java.util.List<Rovers.R> r) { rovers = r == null ? new java.util.ArrayList<Rovers.R>() : r; }

    private void drawRovers(Canvas c) {
        java.util.List<Rovers.R> rs = rovers;
        for (Rovers.R r : rs) {
            double[] w = en(r.lat, r.lon);
            double g = ground(w[0], w[1]), dist = Math.hypot(w[0] - cx, w[1] - cy);
            if (dist > 20000) continue;
            int col = Rovers.color(r.q);
            float[] bot = new float[3], top = new float[3];
            if (!proj(w[0], w[1], g + 0.05, bot) || !proj(w[0], w[1], g + 1.2, top)) continue;
            boolean hid = hidden(top[0], top[1], top[2]);
            int a = hid ? 0x88FFFFFF : 0xFFFFFFFF;
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(Math.max(1.5f, 2 * d)); p.setColor(0xFFECEFF1 & a); c.drawLine(bot[0], bot[1], top[0], top[1], p);
            if (!Double.isNaN(r.hdg)) {                                         // sipka 1,6 m na zemi ve smeru IMU / kurzu
                double h = r.hdg * D2R, se = Math.sin(h), cn = Math.cos(h), L = Math.max(1.6, dist * 0.02), wd = L * 0.5;
                float[] t = new float[3], l = new float[3], m = new float[3], q = new float[3];
                if (proj(w[0] + se * L, w[1] + cn * L, g + 0.05, t) && proj(w[0] - se * L * 0.6 + cn * wd, w[1] - cn * L * 0.6 - se * wd, g + 0.05, l)
                        && proj(w[0] - se * L * 0.3, w[1] - cn * L * 0.3, g + 0.05, m) && proj(w[0] - se * L * 0.6 - cn * wd, w[1] - cn * L * 0.6 + se * wd, g + 0.05, q)) {
                    Path ar = new Path(); ar.moveTo(t[0], t[1]); ar.lineTo(l[0], l[1]); ar.lineTo(m[0], m[1]); ar.lineTo(q[0], q[1]); ar.close();
                    p.setStyle(Paint.Style.FILL); p.setColor(col & a); c.drawPath(ar, p);
                }
            }
            p.setStyle(Paint.Style.FILL); p.setColor(col & a); c.drawCircle(top[0], top[1], Math.max(3 * d, 5 * d * (float) Math.min(1, 60 / Math.max(1, dist))), p);
            txt.setTextSize(11 * d); txt.setColor(hid ? 0x99FFFFFF : Color.WHITE);
            c.drawText(r.label() + String.format(Locale.US, " · %.0f m", dist), top[0] + 9 * d, top[1] - 4 * d, txt);
            txt.setColor(Color.WHITE); txt.setTextSize(12 * d);
        }
    }

    private void drawBase(Canvas c) {
        double[] b = basePos;
        if (b == null) return;
        double[] w = en(b[0], b[1]);
        double g = ground(w[0], w[1]);
        if (Math.hypot(w[0] - cx, w[1] - cy) > 20000) return;
        float[] top = new float[3];
        if (!proj(w[0], w[1], g + 1.6, top)) return;
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(Math.max(1.5f, 2 * d)); p.setColor(0xFFECEFF1);
        for (int k = 0; k < 3; k++) {                                     // stativ
            double a = k * 2 * Math.PI / 3;
            if (proj(w[0] + 0.45 * Math.sin(a), w[1] + 0.45 * Math.cos(a), ground(w[0], w[1]), pt)) c.drawLine(top[0], top[1], pt[0], pt[1], p);
        }
        float[] ant = new float[3];
        if (proj(w[0], w[1], g + 1.75, ant)) {
            p.setStyle(Paint.Style.FILL); p.setColor(0xFF37474F);
            float r = Math.max(3 * d, Math.abs(ant[1] - top[1]) * 1.6f);
            c.drawOval(new android.graphics.RectF(ant[0] - r, ant[1] - r * 0.35f, ant[0] + r, ant[1] + r * 0.35f), p);
        }
        boolean hid = hidden(top[0], top[1], top[2]);
        float lx = top[0], ly = top[1] - 14 * d;
        Path tri = new Path();
        tri.moveTo(lx, ly - 9 * d); tri.lineTo(lx + 8 * d, ly + 5 * d); tri.lineTo(lx - 8 * d, ly + 5 * d); tri.close();
        p.setStyle(Paint.Style.FILL); p.setColor((b[4] == 2 ? 0xFFBA68C8 : 0xFFFFB74D) & (hid ? 0x88FFFFFF : 0xFFFFFFFF)); c.drawPath(tri, p);
        txt.setTextSize(11 * d); txt.setColor(hid ? 0x99FFFFFF : Color.WHITE);
        c.drawText((baseLbl.length() > 0 ? baseLbl : "RTK základna") + String.format(Locale.US, " · %.0f m", Math.hypot(w[0] - cx, w[1] - cy)), lx + 11 * d, ly + 4 * d, txt);
        txt.setColor(Color.WHITE); txt.setTextSize(12 * d);
    }

    /** Strely, kour a vybuchy (pres scenu). */
    private void drawShots(Canvas c) {
        drawRaid(c);
        drawBase(c);
        drawRovers(c);
        if (shots.isEmpty() && booms.isEmpty()) return;
        double[] l = sunVec();
        for (Shot s : shots) {
            if (s.gun) {                                                                // stopovka: kratka zluta cara (nepřítel červeně)
                double v = Math.sqrt(s.ve * s.ve + s.vn * s.vn + s.vu * s.vu), k = (s.dmg < 40 && !s.shell ? 10 : 25) / Math.max(1, v);
                if (proj(s.e, s.n, s.u, pt)) {
                    float ax = pt[0], ay = pt[1];
                    if (proj(s.e - s.ve * k, s.n - s.vn * k, s.u - s.vu * k, pt)) { p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFFE082); p.setColor(s.enemy ? 0xFFFF5252 : 0xFFFFE082); c.drawLine(ax, ay, pt[0], pt[1], p); p.setStyle(Paint.Style.FILL); }
                }
                continue;
            }
            if (!s.bomb && s.tn > 1) {                                                 // kourova stopa
                p.setStyle(Paint.Style.STROKE); p.setStrokeCap(Paint.Cap.ROUND);
                for (int k = 0; k + 1 < s.tn; k++) {
                    if (!proj(s.trail[k * 3], s.trail[k * 3 + 1], s.trail[k * 3 + 2], pt)) continue;
                    float ax = pt[0], ay = pt[1];
                    if (!proj(s.trail[k * 3 + 3], s.trail[k * 3 + 4], s.trail[k * 3 + 5], pt)) continue;
                    p.setStrokeWidth(Math.max(1, 3 * d - k * 0.1f * d)); p.setColor(((int) (0xB0 * (1 - k / 20.0)) << 24) | 0xDDDDDD);
                    c.drawLine(ax, ay, pt[0], pt[1], p);
                }
                p.setStyle(Paint.Style.FILL);
            }
            double hv = Math.hypot(s.ve, s.vn);
            double yw = Math.atan2(s.ve, s.vn) / D2R, pc = Math.atan2(s.vu, Math.max(0.1, hv)) / D2R;
            Model3D.draw(c, p, pth, projector, cx, cy, cz, s.bomb ? Model3D.M_BOMB : Model3D.M_MISSILE, s.e, s.n, s.u, yw, pc, 0, s.jav || s.manpad ? 0.35 : 1, l[0], l[1], l[2]);
            if (!s.bomb && proj(s.e - s.ve / Math.max(1, Math.sqrt(s.ve * s.ve + s.vn * s.vn + s.vu * s.vu)) * 1.7, s.n - s.vn / Math.max(1, Math.sqrt(s.ve * s.ve + s.vn * s.vn + s.vu * s.vu)) * 1.7, s.u, pt)) {
                p.setStyle(Paint.Style.FILL); p.setColor(0xFFFFD54F); c.drawCircle(pt[0], pt[1], 3 * d, p);    // plamen motoru
            }
        }
        for (Boom b : booms) {
            double r = b.size * Math.min(1, 0.25 + b.t * 1.5);
            if (!proj(b.e, b.n, b.u + r * 0.5, pt)) continue;
            float x0 = pt[0], y0 = pt[1];
            if (!proj(b.e, b.n, b.u + r * 1.5, pt)) continue;
            float rp = Math.abs(pt[1] - y0);
            float fire = (float) Math.max(0, 1 - b.t / 1.2), smoke = (float) Math.max(0, 1 - b.t / 4);
            p.setStyle(Paint.Style.FILL);
            p.setColor(((int) (0x99 * smoke) << 24) | 0x555555); c.drawCircle(x0, y0 - rp * 0.3f * (float) b.t, rp * (1 + (float) b.t * 0.4f), p);
            if (fire > 0) {
                p.setColor(((int) (0xEE * fire) << 24) | 0xFF8F00); c.drawCircle(x0, y0, rp * 0.8f, p);
                p.setColor(((int) (0xFF * fire) << 24) | 0xFFF176); c.drawCircle(x0, y0, rp * 0.4f, p);
            }
        }
    }

    // ------------------------------------------------------------ chodec: chuze jako v dome (plochy domu, schody, dvere)
    private double chaseYaw = Double.NaN, lookPitch = 8, walkVf, walkVs;
    private final java.util.HashMap<Props.Prop, Walk> walks = new java.util.HashMap<Props.Prop, Walk>();

    private Walk walkOf(Props.Prop q) {
        Walk w = walks.get(q);
        if (w == null && q.model != null) { w = new Walk(q); w.doorExits(q.doors(getContext())); walks.put(q, w); }
        return w;
    }

    /** Dum, v jehoz obdelniku (+ okraj) bod lezi: {prop, {x, y modelu}, base}. */
    private Object[] propNear(double ee, double nn, double margin) {
        for (Props.Prop q : propList()) {
            if (q.model == null) continue;
            double[] o = en(q.lat, q.lon);
            double[] m = q.fromEN(ee - o[0], nn - o[1]);
            PropModel pm = q.model;
            if (m[0] < pm.minX - margin || m[0] > pm.maxX + margin || m[1] < pm.minY - margin || m[1] > pm.maxY + margin) continue;
            return new Object[] { q, m, ground(o[0], o[1]) + q.alt - q.zGround() };
        }
        return null;
    }

    /** Vyska nohou chodce po kroku do (x, y) z vysky uu; NaN = nejde (stena, budova, dira). */
    private double walkerAt(double x, double y, double uu) {
        Object[] pn = propNear(x, y, Walk.RAMP);                              // i svah k dveřím kolem domu
        if (pn != null) {
            Props.Prop q = (Props.Prop) pn[0];
            double[] m = (double[]) pn[1];
            double base = (Double) pn[2];
            Walk w = walkOf(q);
            if (w == null) return ground(x, y);
            double feet = uu - base, g;
            if (q.doors != null && q.doors.blocks(m[0], m[1], feet + 0.5, 0.12)) return Double.NaN;     // křídlo dveří (zavřené / pootevřené)
            double dem = ground(x, y) - base;
            boolean in = q.inside(m[0], m[1]);
            g = Double.NaN;
            if (in) {
                g = w.ground(m[0], m[1], feet);
                if (Double.isNaN(g)) g = w.ground(m[0], m[1], feet + 0.35);       // prah dveri nad terenem
                if (Double.isNaN(g) && w.hole(m[0], m[1], feet)) return Double.NaN;      // díra v podlaze (schodiště); pod přesahem střechy venku se jde po terénu
            }
            if (Double.isNaN(g)) {                                                // venku (i dvůr / pod balkonem uvnitř obrysu): terén se svahem k dveřím
                double r = w.rampAt(m[0], m[1], dem);
                double gm = w.surface(m[0], m[1], Math.max(feet, r));            // terasa, schody, chodník u domu
                g = Double.isNaN(gm) || gm < r ? r : gm;
            }
            if (w.wall(m[0], m[1], g)) return Double.NaN;
            return base + g;
        }
        double g = ground(x, y);
        if (hitsBuilding(x, y, g + 0.3, g + 1.7, 0.25)) return Double.NaN;
        return g;
    }

    /** Chodec: levá packa = vpred / vzad a ukrok, prava packa do stran nebo tah po obrazovce = otaceni. */
    private void stepWalk(double dt) {
        yaw = (yaw + rx * 110 * dt + 360) % 360;
        double fw = Math.abs(ly) < 0.08 ? 0 : ly, st = Math.abs(lx) < 0.12 ? 0 : lx;
        double vfT = fw * (fw > 0 ? 2.0 : 0.9), vsT = st * 1.0;
        walkVf += clamp(vfT - walkVf, -4 * dt, 4 * dt);
        walkVs += clamp(vsT - walkVs, -4 * dt, 4 * dt);
        double sn = Math.sin(yaw * D2R), cs = Math.cos(yaw * D2R);
        double dx = (walkVf * sn + walkVs * cs) * dt, dy = (walkVf * cs - walkVs * sn) * dt;
        int k = Math.max(1, (int) Math.ceil(Math.hypot(dx, dy) / 0.05));
        double sx = dx / k, sy = dy / k;
        boolean stuck = Double.isNaN(walkerAt(e, n, u));
        for (int i = 0; i < k; i++) {
            double g = walkerAt(e + sx, n + sy, u);
            if (!Double.isNaN(g)) { e += sx; n += sy; u = g; continue; }
            if (stuck) { e += sx; n += sy; u = ground(e, n); continue; }        // zaseknuty: ven
            g = walkerAt(e + sx, n, u);
            if (!Double.isNaN(g)) { e += sx; u = g; continue; }
            g = walkerAt(e, n + sy, u);
            if (!Double.isNaN(g)) { n += sy; u = g; continue; }
            walkVf *= 0.5; walkVs *= 0.5;
            break;
        }
        double hv = Math.hypot(walkVf, walkVs);
        spd = walkVf < 0 ? -hv : hv;
        ve_ = (walkVf * sn + walkVs * cs); vn_ = (walkVf * cs - walkVs * sn); vu_ = 0;
        onGround = true; pitch = 0; roll = 0; wrate = rx * 110;
    }

    /** Start chodce / robota mimo budovy a zdi (spirala do 300 m). */
    private void freeSpot() {
        if (free(e, n)) return;
        for (double r = 2; r <= 300; r += 2) {
            int na = Math.max(8, (int) (r * 1.5));
            for (int i = 0; i < na; i++) {
                double a = i * 2 * Math.PI / na, x = e + Math.sin(a) * r, y = n + Math.cos(a) * r;
                if (free(x, y)) { e = x; n = y; u = ground(x, y); msg("Start mimo budovy (" + Math.round(r) + " m)"); return; }
            }
        }
    }

    private boolean free(double x, double y) {
        if (propNear(x, y, 1.0) != null) return false;
        double g = ground(x, y);
        return !hitsBuilding(x, y, g + 0.05, g + 1.8, 0.6);
    }

    /** 3. osoba u chodce: kamera se pred zdi priblizi. */
    private double walkCamDist(double dist, double yw) {
        double bx = -Math.sin(yw * D2R), by = -Math.cos(yw * D2R);
        for (double r = 0.4; r < dist; r += 0.2) {
            double x = e + bx * r, y = n + by * r;
            Object[] pn = propNear(x, y, 0.3);
            boolean hit;
            if (pn != null) {
                Walk w = walkOf((Props.Prop) pn[0]);
                double[] m = (double[]) pn[1];
                hit = w != null && w.wall(m[0], m[1], u - (Double) pn[2]);
            } else hit = hitsBuilding(x, y, u + 0.5, u + 1.9, 0.15);
            if (hit) return Math.max(0.5, r - 0.3);
        }
        return dist;
    }

    // ============================================================ Level 1: ruční křížový / prostorový laser (drží operátor)
    // Laser v ruce figury promítne na podlahu/terén obdélník přesné velikosti (např. 1,6 × 1,6 m) s křížem uprostřed;
    // jeden roh leží na olovnici pod laserem. Nivelační rovina ve výšce laseru dopadá jako vodorovná čára na stěny.
    // Střed kříže = bod (BS, start, sync…), osa obdélníku = směr. ULOŽIT zapíše bod; ve skutečnosti totéž metrem.
    public boolean placeActive = false;
    public double rectW = 1.6, rectL = 1.6;        // šířka (napříč) × délka (vpřed) [m]
    public double laserH = 1.0;                    // výška laseru nad podlahou [m]
    public double laserRot = 0;                    // natočení obdélníku vůči figuře [°]
    public int laserSide = -1;                     // obdélník vlevo (-1), na ose (0), vpravo (+1) od olovnice
    public boolean wallLine = true;                // nivelační čára na stěnách
    public int placeType = 1;                      // typ bodu (MissionPoints.TYPE), výchozí RTK base
    public double tripodH = 0;                     // výška stativu RTK base [m] (0 = na zemi)
    public int placeVehicle = 0;
    public static final String[] VEH_NAME = { "Robot", "RC auto", "RC letadlo", "RC vrtulník", "Dron" };

    private MissionSlots slotStore;
    private MissionPoints pointStore;
    private final Paint plPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final android.graphics.DashPathEffect dash = new android.graphics.DashPathEffect(new float[] { 14, 9 }, 0);
    public MissionSlots slots() { if (slotStore == null) slotStore = new MissionSlots(getContext()); return slotStore; }
    public MissionPoints points() { if (pointStore == null) pointStore = new MissionPoints(getContext()); return pointStore; }

    // ---- geometrie laseru z polohy figury: {laserE, laserN, laserU, olovniceE, olovniceN, podlaha, středE, středN, směr°}
    private final double[] lg = new double[9];
    private double feetU() { return mode == WALK ? u : ground(e, n); }
    /** Výška podlahy v bodě: uvnitř modelu domu podlaha patra figury, jinak terén. */
    private double floorAt(double pe, double pn) { return propNear(pe, pn, 0.2) != null ? feetU() : ground(pe, pn); }
    private void laserGeom() {
        double h = (yaw + laserRot) % 360, hr = h * D2R, fe = Math.sin(hr), fn = Math.cos(hr), re = Math.cos(hr), rn = -Math.sin(hr);
        double de = e + Math.sin(yaw * D2R) * 0.35, dn = n + Math.cos(yaw * D2R) * 0.35, fl = feetU();
        lg[0] = de; lg[1] = dn; lg[2] = fl + laserH; lg[3] = de; lg[4] = dn; lg[5] = fl;
        lg[6] = de + fe * rectL / 2 + re * laserSide * rectW / 2; lg[7] = dn + fn * rectL / 2 + rn * laserSide * rectW / 2; lg[8] = (h + 360) % 360;
    }

    /** ULOŽIT: střed kříže + směr osy obdélníku jako bod mise. */
    public String commitLaserPoint() {
        laserGeom();
        MissionPoints mp = points();
        MissionPoints.P p = mp.add(placeType, lat(lg[7]), lon(lg[6]), floorAt(lg[6], lg[7]), 0, placeVehicle);
        if (placeType == 1) { p.tripod = tripodH; mp.save(); }
        mp.setHeading(p, lg[8], slots());
        postInvalidate();
        return String.format(java.util.Locale.US, "P%d %s uložen · směr %.0f°", p.id, MissionPoints.TYPE[p.type], lg[8]);
    }

    // ---- nivelační čára na stěnách: vodorovné paprsky dokola ve výšce laseru (počítá se jen při pohybu)
    private static final int WR = 120;
    private final double[] wallE = new double[WR], wallN = new double[WR];
    private final boolean[] wallHit = new boolean[WR];
    private double wKeyE = 1e9, wKeyN, wKeyU;
    private void wallScan() {
        if (Math.abs(lg[0] - wKeyE) < 0.02 && Math.abs(lg[1] - wKeyN) < 0.02 && Math.abs(lg[2] - wKeyU) < 0.02) return;
        wKeyE = lg[0]; wKeyN = lg[1]; wKeyU = lg[2];
        for (int i = 0; i < WR; i++) {
            double a = i * 2 * Math.PI / WR, se = Math.sin(a), sn = Math.cos(a); wallHit[i] = false;
            for (double t = 0.15; t < 25; t += 0.12) {
                double pe = lg[0] + se * t, pn = lg[1] + sn * t;
                if (hitsBuilding(pe, pn, lg[2] - 0.02, lg[2] + 0.02, 0.02)) { wallE[i] = pe; wallN[i] = pn; wallHit[i] = true; break; }
            }
        }
    }

    private void drawPlacement(Canvas c) {
        for (MissionPoints.P p : points().all()) drawPoint(c, p);
        drawBaseLink(c);
        drawAlign(c);
        drawSync(c);
        drawRunway(c);
        drawVR(c);
        if (!placeActive) return;
        laserGeom();
        double hr = lg[8] * D2R, fe = Math.sin(hr), fn = Math.cos(hr), re = Math.cos(hr), rn = -Math.sin(hr);
        double ce = lg[6], cn = lg[7], hl = rectL / 2, hw = rectW / 2;
        double[] xe = { ce - fe * hl - re * hw, ce - fe * hl + re * hw, ce + fe * hl + re * hw, ce + fe * hl - re * hw };
        double[] xn = { cn - fn * hl - rn * hw, cn - fn * hl + rn * hw, cn + fn * hl + rn * hw, cn + fn * hl - rn * hw };
        int LC = 0xFF00FF55;
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setPathEffect(dash);
        for (int pass = 0; pass < 2; pass++) {                         // záře + jádro laseru
            plPaint.setColor(pass == 0 ? 0x5500FF55 : LC); plPaint.setStrokeWidth((pass == 0 ? 6 : 2.2f) * d);
            for (int k = 0; k < 4; k++) floorSeg(c, xe[k], xn[k], xe[(k + 1) % 4], xn[(k + 1) % 4]);   // obdélník
            floorSeg(c, ce - fe * hl, cn - fn * hl, ce + fe * hl, cn + fn * hl);                          // kříž podélně
            floorSeg(c, ce - re * hw, cn - rn * hw, ce + re * hw, cn + rn * hw);                          // kříž napříč
            line3(c, lg[0], lg[1], lg[2], lg[3], lg[4], lg[5] + 0.01);                                   // olovnice k podlaze
            if (wallLine) {                                                                               // nivelační čára na stěnách
                wallScan();
                for (int i = 0; i < WR; i++) { int j = (i + 1) % WR; if (!wallHit[i] || !wallHit[j]) continue;
                    double gap = Math.hypot(wallE[i] - wallE[j], wallN[i] - wallN[j]), r = Math.hypot(wallE[i] - lg[0], wallN[i] - lg[1]);
                    if (gap < Math.max(0.6, r * 0.08)) line3(c, wallE[i], wallN[i], lg[2], wallE[j], wallN[j], lg[2]); }
            }
        }
        plPaint.setPathEffect(null);
        drawBox(c, lg[0], lg[1], lg[2] - 0.05, 0.14, 0.09, 0.10, lg[8] * D2R, 0xFFFFD54F, 0xFF263238);       // laser v ruce
        double cu = floorAt(ce, cn);
        if (placeType == 1) drawBaseStation(c, ce, cn, cu, tripodH, hr, rtkLedColor());                             // náhled komponenty ve středu
        else if (placeType == 3) drawVehicle(c, ce, cn, cu, hr, 0);
        else if (placeType == 4) drawVehicle(c, ce, cn, cu, hr, placeVehicle);
        java.util.Locale L = java.util.Locale.US;
        String[] ln = {
            String.format(L, "Laser %.2f × %.2f m · výška %.2f m · %s%s", rectW, rectL, laserH, laserSide < 0 ? "vlevo" : laserSide > 0 ? "vpravo" : "na ose", placeType == 1 ? String.format(L, " · stativ %.2f m", tripodH) : ""),
            String.format(L, "%s ve středu: %.7f, %.7f · směr %.0f°", MissionPoints.TYPE[placeType], lat(cn), lon(ce), lg[8]) };
        float tsz = 13 * d, lh = tsz * 1.3f, bx = 10 * d, by = H - 14 * d - lh;
        plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xAA000000);
        c.drawRect(bx - 6 * d, by - lh + 2 * d, bx + 380 * d, by + lh + 8 * d, plPaint);
        plPaint.setTextSize(tsz); plPaint.setColor(0xFFFFFFFF);
        for (int i = 0; i < ln.length; i++) c.drawText(ln[i], bx, by + i * lh, plPaint);
    }

    /** Laserová úsečka na podlaze/terénu (navzorkovaná, kopíruje terén; v domě podlaha patra). */
    private void floorSeg(Canvas c, double e1, double n1, double e2, double n2) {
        int k = 12; float[] o = new float[3]; float px = 0, py = 0; boolean have = false;
        for (int i = 0; i <= k; i++) {
            double t = (double) i / k, pe = e1 + (e2 - e1) * t, pn = n1 + (n2 - n1) * t;
            if (proj(pe, pn, floorAt(pe, pn) + 0.015, o)) { if (have) c.drawLine(px, py, o[0], o[1], plPaint); px = o[0]; py = o[1]; have = true; }
            else have = false;
        }
    }

    /** Uložený bod: kroužek + kolík s číslem, šipka směru, u typů model komponenty. */
    private void drawPoint(Canvas c, MissionPoints.P p) {
        double[] w = en(p.lat, p.lon); double ee = w[0], nn = w[1], g = floorAt(ee, nn);
        int col = MissionPoints.COLOR[p.type];
        float[] a = new float[3], b = new float[3];
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2 * d); plPaint.setColor(col);
        for (int k = 0; k < 16; k++) { double a1 = k * Math.PI / 8, a2 = (k + 1) * Math.PI / 8;
            floorSeg(c, ee + 0.25 * Math.sin(a1), nn + 0.25 * Math.cos(a1), ee + 0.25 * Math.sin(a2), nn + 0.25 * Math.cos(a2)); }
        if (p.hasHdg()) {
            double hd = p.hdg * D2R, te = ee + Math.sin(hd), tn = nn + Math.cos(hd);
            plPaint.setStrokeWidth(3 * d); floorSeg(c, ee, nn, te, tn);
            floorSeg(c, te, tn, te - 0.25 * Math.sin(hd - 0.5), tn - 0.25 * Math.cos(hd - 0.5));
            floorSeg(c, te, tn, te - 0.25 * Math.sin(hd + 0.5), tn - 0.25 * Math.cos(hd + 0.5));
        }
        if (proj(ee, nn, g, a) && proj(ee, nn, g + 1.2, b)) {
            plPaint.setStrokeWidth(2 * d); c.drawLine(a[0], a[1], b[0], b[1], plPaint);
            plPaint.setStyle(Paint.Style.FILL); c.drawCircle(b[0], b[1], 5 * d, plPaint);
            plPaint.setColor(0xFFFFFFFF); plPaint.setTextSize(12 * d);
            c.drawText("P" + p.id + (p.type > 0 ? " " + MissionPoints.TYPE[p.type] : "") + (p.hasHdg() ? " " + Math.round(p.hdg) + "°" : ""), b[0] + 8 * d, b[1] + 4 * d, plPaint);
        }
        double hd = p.hasHdg() ? p.hdg * D2R : 0;
        if (p.type == 1) drawBaseStation(c, ee, nn, g, p.tripod, hd, rtkLedColor());
        else if (p.type == 3) drawVehicle(c, ee, nn, g, hd, 0);
        else if (p.type == 4) drawVehicle(c, ee, nn, g, hd, p.vehicle);
    }


    // ============================================================ Level 1 krok 3: SLAM sync v bodu synchronizace / startu
    // Robot stojí ve skutečnosti na bodu (poloha + směr z laseru). Živý sken lidaru a poloha ze SLAM modulu se vykreslí
    // v simulaci; operátor posunem/otočením srovná sken se stěnami modelu. Potvrzení = georeference SLAM ↔ lat/lon.
    public boolean alignActive;
    public MissionPoints.P alignPt;
    public double alignRot = 0, alignDE = 0, alignDN = 0;      // ruční korekce [°], [m]
    private boolean geoHave; private double geoX0, geoY0, geoTh0;   // poloha SLAM v okamžiku kotvení
    private double slamX, slamY, slamTh; private boolean slamHave; private long slamAt;
    private static final int SCN = 4000;
    private final float[] scX = new float[SCN], scY = new float[SCN]; private int scN, scHead;

    public synchronized void alignStart(MissionPoints.P p) { alignPt = p; alignActive = true; alignRot = alignDE = alignDN = 0; geoHave = false; scN = scHead = 0; slamHave = false; postInvalidate(); }
    public synchronized void alignReanchor() { geoHave = false; scN = scHead = 0; postInvalidate(); }
    public synchronized void alignStop() { alignActive = false; alignPt = null; postInvalidate(); }
    /** Data z /api/slam modulu: poloha {x, y, th°} a sken (body v rámci SLAM mapy). */
    public synchronized void feedSlam(double x, double y, double th, float[] pts, int np) {
        if (lidarShow && !alignActive) {                         // jen náhled lidaru při polohování laserem: poslední sken
            slamX = x; slamY = y; slamTh = th; slamHave = true; slamAt = SystemClock.uptimeMillis();
            if (lastScan.length < np) lastScan = new float[np];
            System.arraycopy(pts, 0, lastScan, 0, np); lastScanN = np; postInvalidate(); return;
        }
        if (!alignActive) return;
        if (!geoHave) { geoX0 = x; geoY0 = y; geoTh0 = th; geoHave = true; }
        slamX = x; slamY = y; slamTh = th; slamHave = true; slamAt = SystemClock.uptimeMillis();
        for (int i = 0; i + 1 < np; i += 2) { scX[scHead] = pts[i]; scY[scHead] = pts[i + 1]; scHead = (scHead + 1) % SCN; if (scN < SCN) scN++; }
        postInvalidate();
    }
    private double alignHdg() { return alignPt != null && alignPt.hasHdg() ? alignPt.hdg : 0; }
    /** Otočení SLAM → svět [°]: směr bodu − kurz SLAM při kotvení + ruční korekce. */
    public double alignRotDeg() { return alignHdg() - geoTh0 + alignRot; }
    /** Bod SLAM (x, y) → svět {e, n}. */
    private void slam2w(double x, double y, double[] o) {
        double[] a = en(alignPt.lat, alignPt.lon); double r = alignRotDeg() * D2R, vx = x - geoX0, vy = y - geoY0;
        o[0] = a[0] + vx * Math.cos(r) + vy * Math.sin(r) + alignDE; o[1] = a[1] - vx * Math.sin(r) + vy * Math.cos(r) + alignDN;
    }
    /** Posun vpřed/vlevo ve směru bodu [m]. */
    public void alignNudge(double fwd, double right) {
        double h = alignHdg() * D2R; alignDE += fwd * Math.sin(h) + right * Math.cos(h); alignDN += fwd * Math.cos(h) - right * Math.sin(h); postInvalidate();
    }
    /** Georeference pro modul: SLAM (x0, y0) ↔ (lat, lon), světový azimut = SLAM kurz + rot. */
    public synchronized String geoJson() {
        if (!geoHave || alignPt == null) return null;
        double[] a = en(alignPt.lat, alignPt.lon);
        try {
            return new org.json.JSONObject().put("x0", geoX0).put("y0", geoY0).put("lat", lat(a[1] + alignDN)).put("lon", lon(a[0] + alignDE))
                .put("rot", ((alignRotDeg() % 360) + 360) % 360).put("point", alignPt.id).put("type", MissionPoints.TYPE[alignPt.type])
                .put("corr", new org.json.JSONObject().put("de", alignDE).put("dn", alignDN).put("rot", alignRot)).put("t", System.currentTimeMillis()).toString();
        } catch (Exception e) { return null; }
    }

    // ---- náhled živého lidaru při polohování laserem
    public boolean lidarShow;
    private float[] lastScan = new float[0]; private int lastScanN;
    private double[] geoSaved;                                   // {x0, y0, lat, lon, rot} z potvrzeného SLAM sync
    public void loadGeo() {
        geoSaved = null;
        try { String g = getContext().getSharedPreferences("maros", 0).getString("slamGeo", null);
            if (g != null) { org.json.JSONObject o = new org.json.JSONObject(g);
                geoSaved = new double[] { o.getDouble("x0"), o.getDouble("y0"), o.getDouble("lat"), o.getDouble("lon"), o.getDouble("rot") }; } } catch (Exception ignored) { }
    }
    /** SLAM → svět pro náhled: přes georeferenci, jinak přes GPS polohu + kurz robota. false = nejde. */
    private boolean lidar2w(double x, double y, double[] o) {
        double ae, an, r, x0, y0;
        if (geoSaved != null) { double[] a = en(geoSaved[2], geoSaved[3]); ae = a[0]; an = a[1]; r = geoSaved[4] * D2R; x0 = geoSaved[0]; y0 = geoSaved[1]; }
        else if (modValid) { double[] a = en(modLat, modLon); ae = a[0]; an = a[1]; r = (modYaw - slamTh) * D2R; x0 = slamX; y0 = slamY; }
        else return false;
        double vx = x - x0, vy = y - y0;
        o[0] = ae + vx * Math.cos(r) + vy * Math.sin(r); o[1] = an - vx * Math.sin(r) + vy * Math.cos(r); return true;
    }
    private synchronized void drawLidar(Canvas c) {
        if (!lidarShow || alignActive) return;
        String head;
        if (!slamHave) head = "Lidar: čekám na sken z modulu…";
        else {
            double[] w = new double[2]; float[] o = new float[3]; boolean ok = true;
            plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFF40C4FF);
            float ps = Math.max(1.5f, 1.6f * d);
            for (int i = 0; i + 1 < lastScanN; i += 2) {
                if (!lidar2w(lastScan[i], lastScan[i + 1], w)) { ok = false; break; }
                if (proj(w[0], w[1], floorAt(w[0], w[1]) + 0.25, o) && o[2] < 120) c.drawRect(o[0] - ps, o[1] - ps, o[0] + ps, o[1] + ps, plPaint);
            }
            if (ok && lidar2w(slamX, slamY, w)) drawVehicle(c, w[0], w[1], floorAt(w[0], w[1]), (geoSaved != null ? slamTh + geoSaved[4] : modYaw) * D2R, 0);
            head = !ok ? "Lidar: robot nemá GPS fix a SLAM není srovnán (SLAM sync)"
                : "Lidar " + (lastScanN / 2) + " bodů · " + (geoSaved != null ? "podle SLAM sync" : "podle GPS + kurzu robota") + (SystemClock.uptimeMillis() - slamAt > 3000 ? " · modul neodpovídá" : "");
        }
        plPaint.setStyle(Paint.Style.FILL); plPaint.setTextSize(13 * d);
        float tw = plPaint.measureText(head);
        plPaint.setColor(0xAA000000); c.drawRect(4 * d, 58 * d, tw + 16 * d, 80 * d, plPaint);
        plPaint.setColor(0xFF80D8FF); c.drawText(head, 10 * d, 74 * d, plPaint);
        postInvalidateDelayed(150);
    }

    private synchronized void drawAlign(Canvas c) {
        drawLidar(c);
        if (!alignActive || alignPt == null) return;
        java.util.Locale L = java.util.Locale.US;
        String head;
        if (geoHave) {
            double[] w = new double[2]; float[] o = new float[3];
            double lidarH = 0.25;
            plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFFFF4081);
            float ps = Math.max(1.5f, 1.6f * d);
            for (int i = 0; i < scN; i++) {
                slam2w(scX[i], scY[i], w);
                if (proj(w[0], w[1], floorAt(w[0], w[1]) + lidarH, o) && o[2] < 120) c.drawRect(o[0] - ps, o[1] - ps, o[0] + ps, o[1] + ps, plPaint);
            }
            if (slamHave) {                                        // robot podle SLAM
                slam2w(slamX, slamY, w);
                double hd = (slamTh + alignRotDeg() - 0) * D2R;
                drawVehicle(c, w[0], w[1], floorAt(w[0], w[1]), hd, alignPt.type == 4 ? alignPt.vehicle : 0);
            }
            head = String.format(L, "SLAM sync P%d · posun %+.2f / %+.2f m · otočení %+.1f° · bodů skenu %d%s", alignPt.id, alignDE, alignDN, alignRot, scN,
                SystemClock.uptimeMillis() - slamAt > 3000 ? " · SLAM neodpovídá" : "");
        } else head = "SLAM sync P" + alignPt.id + " · čekám na SLAM z modulu (robot musí stát na bodu)…";
        plPaint.setStyle(Paint.Style.FILL); plPaint.setTextSize(13 * d);
        float tw = plPaint.measureText(head);
        plPaint.setColor(0xAA000000); c.drawRect(4 * d, 58 * d, tw + 16 * d, 80 * d, plPaint);
        plPaint.setColor(0xFFFF80AB); c.drawText(head, 10 * d, 74 * d, plPaint);
        postInvalidateDelayed(100);
    }


    // ============================================================ synchronizace komponent v bodu: GPS → šipka od bodu, kurz, odometrie
    public SyncSession sync;
    private static final int[] SYNC_COL = { 0xFF4FC3F7, 0xFFFFB74D, 0xFFBA68C8, 0xFFFFF176, 0xFFFFC107 };
    private void drawSync(Canvas c) {
        SyncSession ss = sync; if (ss == null || !ss.active) return;
        MissionPoints.P p = ss.point; if (p == null) return;
        long now = SystemClock.uptimeMillis();
        double[] pw = en(p.lat, p.lon); double pe = pw[0], pn = pw[1], pg = floorAt(pe, pn);
        float[] oP = new float[3], oR = new float[3];
        java.util.Locale L = java.util.Locale.US;
        int i = 0;
        for (SyncSession.Comp k : ss.chosen()) {
            int col = SYNC_COL[k.kind % SYNC_COL.length];
            double fl = 1.2 + 0.25 * (i++ % 5);                                     // výšky značek, aby se nepřekrývaly
            if (k.hdg(now) && p.hasHdg()) {                                          // měřený kurz komponenty v bodu (šipka 1,5 m)
                double h = k.hdgTrue() * D2R;
                plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(col);
                floorSeg(c, pe, pn, pe + 1.5 * Math.sin(h), pn + 1.5 * Math.cos(h));
            }
            if (!k.pos(now)) continue;
            double[] rw = en(k.lat, k.lon); double re = rw[0], rn = rw[1], rg = floorAt(re, rn);
            boolean okP = proj(pe, pn, pg + fl, oP), okR = proj(re, rn, rg + fl, oR);
            if (okP && okR) {                                                       // šipka od bodu k reálné GPS poloze
                plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(col);
                c.drawLine(oP[0], oP[1], oR[0], oR[1], plPaint);
                double ang = Math.atan2(oR[1] - oP[1], oR[0] - oP[0]); float ah = 10 * d;
                c.drawLine(oR[0], oR[1], (float) (oR[0] - ah * Math.cos(ang - 0.4)), (float) (oR[1] - ah * Math.sin(ang - 0.4)), plPaint);
                c.drawLine(oR[0], oR[1], (float) (oR[0] - ah * Math.cos(ang + 0.4)), (float) (oR[1] - ah * Math.sin(ang + 0.4)), plPaint);
            }
            if (okR) {
                float r = 6 * d; Path dia = new Path();
                dia.moveTo(oR[0], oR[1] - r); dia.lineTo(oR[0] + r, oR[1]); dia.lineTo(oR[0], oR[1] + r); dia.lineTo(oR[0] - r, oR[1]); dia.close();
                plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(col); c.drawPath(dia, plPaint);
                plPaint.setStyle(Paint.Style.STROKE); plPaint.setColor(0xFF000000); plPaint.setStrokeWidth(1.5f * d); c.drawPath(dia, plPaint);
                line3c(c, re, rn, rg, re, rn, rg + fl, col);                       // svislice ke skutečné poloze na zemi
                double[] dp = ss.dPos(k); double dh = k.hdg(now) ? ss.dHdg(k) : Double.NaN;
                plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFFFFFFFF); plPaint.setTextSize(12 * d);
                c.drawText(k.title + String.format(L, " · Δ %.2f m", dp == null ? 0 : dp[2]) + (Double.isNaN(dh) ? "" : String.format(L, " · Δkurz %+.1f°", dh))
                    + " · " + ss.qText(k.q), oR[0] + 9 * d, oR[1] - 6 * d, plPaint);
            }
        }
        // podvozek podle odometrie ukotvené v bodu: x vpřed, y vlevo, th proti směru hodin od směru bodu
        if (ss.odoAnch && ss.odoKey != null && p.hasHdg()) {
            for (SyncSession.Comp k : ss.all()) {
                if (!k.key.equals(ss.odoKey) || !k.odo(now)) continue;
                double h = p.hdg * D2R, fe = Math.sin(h), fn = Math.cos(h), le = -Math.cos(h), ln = Math.sin(h);
                double oe = pe + k.odoX * fe + k.odoY * le, on = pn + k.odoX * fn + k.odoY * ln;
                drawVehicle(c, oe, on, floorAt(oe, on), (p.hdg - k.odoTh) * D2R, 0);
                if (proj(oe, on, floorAt(oe, on) + 0.6, oR)) { plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFF80CBC4); plPaint.setTextSize(12 * d);
                    c.drawText(String.format(L, "odometrie %.2f / %.2f m · %+.0f°", k.odoX, k.odoY, k.odoTh), oR[0] + 8 * d, oR[1], plPaint); }
            }
        }
        postInvalidateDelayed(250);
    }
    private void line3c(Canvas c, double e1, double n1, double u1, double e2, double n2, double u2, int col) {
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(1.5f * d); plPaint.setColor(col & 0x99FFFFFF); line3(c, e1, n1, u1, e2, n2, u2);
    }


    // ============================================================ dveře: klepnutí = otevřít / zavřít, podržení = nastavení
    public interface DoorUi { void door(Props.Prop p, PropDoors.Door d, boolean longPress, double viewX, double viewY); }
    public DoorUi doorUi;
    private float dtx, dty; private long dtAt; private boolean dtMoved, dtLong;
    private final Runnable doorLong = new Runnable() { public void run() { if (!dtMoved) { dtLong = true; doorAt(dtx, dty, true); } } };
    private void doorTouch(MotionEvent ev, int a) {
        if (doorUi == null && pickUi == null) return;
        if (a == MotionEvent.ACTION_DOWN) { dtx = ev.getX(); dty = ev.getY(); dtAt = SystemClock.uptimeMillis(); dtMoved = false; dtLong = false; postDelayed(doorLong, 650); }
        else if (a == MotionEvent.ACTION_MOVE) { if (Math.hypot(ev.getX() - dtx, ev.getY() - dty) > 14 * d) { dtMoved = true; removeCallbacks(doorLong); } }
        else if (a == MotionEvent.ACTION_POINTER_DOWN) { dtMoved = true; removeCallbacks(doorLong); }
        else if (a == MotionEvent.ACTION_UP) { removeCallbacks(doorLong); if (!dtMoved && !dtLong && SystemClock.uptimeMillis() - dtAt < 450) doorAt(dtx, dty, false); }
    }
    /** Paprsek z kamery přes bod obrazovky -> nejbližší dveře v modelech domů (do 25 m). */
    private void doorAt(float sx, float sy, boolean longPress) {
        if (pickUi != null) { pickAt(sx, sy); return; }
        if (doorUi == null) return;
        double X = sx - W / 2.0, Y = H / 2.0 - sy, xr = X * cR + Y * sR, yr = -X * sR + Y * cR;
        double de = xr * cY + yr * (-sY * sP) + F * (sY * cP), dn = xr * (-sY) + yr * (-cY * sP) + F * (cY * cP), du = yr * cP + F * sP;
        double l = Math.sqrt(de * de + dn * dn + du * du); de /= l; dn /= l; du /= l;
        Props.Prop bq = null; PropDoors.Door bd = null; double bt = 25; double[] tt = new double[1]; double[] bview = null;
        for (Props.Prop q : propList()) {
            if (q.model == null) continue;
            PropDoors pd = q.doors(getContext()); if (pd == null || pd.doors.isEmpty()) continue;
            double[] o = en(q.lat, q.lon); double base = ground(o[0], o[1]) + q.alt - q.zGround();
            if (Math.hypot(o[0] - cx, o[1] - cy) > 80) continue;
            double[] mo = q.fromEN(cx - o[0], cy - o[1]), mv = q.fromEN(de, dn);
            PropDoors.Door dd = pd.hit(new double[] { mo[0], mo[1], cz - base }, new double[] { mv[0], mv[1], du }, bt, tt);
            if (dd != null && tt[0] < bt) { bt = tt[0]; bd = dd; bq = q; bview = mo; }
        }
        if (bd != null) doorUi.door(bq, bd, longPress, bview[0], bview[1]);
    }
    /** Otevřít / zavřít (po nastavení pantu). */
    public void doorToggle(Props.Prop q, PropDoors.Door d) { d.angle = Math.abs(d.angle) > 0.5 ? 0 : d.openDeg; q.doors.save(getContext(), q.id); postInvalidate(); }
    public void doorSet(Props.Prop q, PropDoors.Door d, double angle) { d.angle = angle; q.doors.save(getContext(), q.id); postInvalidate(); }


    // ============================================================ Level 3: start na bodu, výběr na mapě, RC modely, startovací dráha, reálný prostředek
    /** Zmenšení RC modelu letadla / vrtulníku (1 = plná velikost; RC letadlo ~0,14, RC vrtulník ~0,12). */
    public double rcK = 1;
    public static final int RC_NONE = 0, RC_BIXLER = 1, RC_TORO = 2, RC_CORSAIR = 3, RC_TREX450 = 4, RC_TREX250 = 5;
    public static final String[] RC_NAME = { "", "RC letadlo Bixler 2", "RC samokřídlo Toro 300", "RC F4U Corsair", "RC vrtulník T-Rex 450", "RC vrtulník T-Rex 250" };
    /** Letadla (index typu): pádová rychlost, odlepení, max. rychlost [m/s], tah [m/s²] (Toro: silný brushless, tah > váha), rychlosti otáčení [°/s]. */
    static final double[] RC_VS = { 0, 5.5, 5.0, 8.5 }, RC_VR = { 0, 7.5, 6.5, 10.5 }, RC_VMAX = { 0, 21, 30, 30 }, RC_TH = { 0, 5.5, 17, 9.5 };
    static final double[] RC_ROLL = { 0, 160, 420, 260 }, RC_PITCH = { 0, 80, 260, 140 }, RC_YAW = { 0, 45, 0, 70 };   // Toro: bez směrovky (jen elevony)
    static final boolean[] RC_GEAR = { false, false, false, true, false, false };                                         // podvozek jen Corsair
    /** Vrtulník: 3D režim (rate, kolektiv ±, let na zádech) nebo se stabilizací. */
    public boolean heli3D;
    public int rcType;
    public void setRcType(int t) { rcType = t; rcK = t == 0 ? 1 : 0.1; }
    private boolean rcModel() { return rcType != 0 && (mode == PLANE && rcType <= 3 || mode == HELI && rcType >= 4); }
    public boolean isRcModel() { return rcModel(); }
    public boolean onGroundNow() { return onGround; }
    public double modelScale() { return rcModel() ? 0.1 : 1; }                 // RC modely jsou stavěné 10:1
    public String modeName() { return rcModel() ? RC_NAME[rcType] : MODE_NAME[mode]; }
    /** Dálkově řízený prostředek (operátor stojí za ním s mobilem): dron, robot, RC auto, RC letadlo, RC vrtulník. */
    public boolean remoteVeh() { return mode == DRONE || mode == ROBOT || mode == RC || rcModel(); }
    public float stickLX() { return lx; } public float stickLY() { return ly; } public float stickRX() { return rx; } public float stickRY() { return ry; }
    public double posLat() { return mode == FREE ? lat(cy) : camMode(mode) ? lat(spotN) : lat(n); }
    public double posLon() { return mode == FREE ? lon(cx) : camMode(mode) ? lon(spotE) : lon(e); }
    public double posHdg() { return mode == FREE ? cyaw : yaw; }

    /** Přesun na zeměpisné místo (start z bodu zájmu, z mapy, z adresy) v aktuálním režimu; hdg NaN = zachovat směr. */
    public void moveTo(double la, double lo, double hdg) {
        double[] w = en(la, lo);
        if (mode == FREE) { cx = w[0]; cy = w[1]; cz = ground(cx, cy) + 40; if (!Double.isNaN(hdg)) cyaw = hdg; cpitch = -25; postInvalidate(); return; }
        if (camMode(mode)) { spotE = w[0]; spotN = w[1]; postInvalidate(); return; }
        e = w[0]; n = w[1]; if (!Double.isNaN(hdg)) yaw = hdg;
        place(false);
        if (!Double.isNaN(hdg)) { e = w[0]; n = w[1]; yaw = hdg; u = ground(e, n); roadPending = false; }    // přesně na bodu (ne na silnici / volné místo)
        runway = null;
        postInvalidate();
    }

    /** Mise: prostředek na bodu ve směru, na zemi, připraven ke startu (bez autopilota). */
    public void prepareAt(int m, int rcT, double la, double lo, double hdg) { prepareAt(m, rcT, la, lo, hdg, Double.NaN); }
    public void prepareAt(int m, int rcT, double la, double lo, double hdg, double alt) {
        setRcType(rcT);
        if (mode != m) setMode(m);
        double[] w = en(la, lo);
        e = w[0]; n = w[1]; yaw = Double.isNaN(hdg) ? yaw : hdg;
        place(false);
        e = w[0]; n = w[1]; yaw = Double.isNaN(hdg) ? yaw : hdg; u = Double.isNaN(alt) ? ground(e, n) : floorAt(e, n, alt + 0.3); onGround = true; roadPending = false; aimPending = false;
        vr = null;
        spd = 0; thr = 0; lever = 0; apOn = atOn = false; ve_ = vn_ = vu_ = 0;
        if (remoteVeh()) figPlace(); else { fig = false; figCtl = false; }      // operátor s mobilem stojí za prostředkem
        postInvalidate();
    }

    // ---- startovací dráha letadla
    /** {e0, n0, směr°, délka, polovina šířky, 1 = volná / 0 = nejlepší možná, volná délka}; null = bez dráhy. */
    public volatile double[] runway;
    /** Potřebná délka rozjezdu [m]: z rychlosti odlepení a tahu modelu, ×1,5 + rezerva na zastavení / vzlet. */
    public double runwayLen() { return rcModel() ? 1.5 * RC_VR[rcType] * RC_VR[rcType] / (2 * RC_TH[rcType] * 0.7) + 12 : 1.5 * 30 * 30 / (2 * 3.6) + 120; }
    public boolean rcHasGear() { return rcModel() && RC_GEAR[rcType]; }
    public double runwayHalfW() { return rcModel() ? 1.5 : 8; }

    /** Najde v terénu u bodu nejlepší dráhu: bez budov a s malým sklonem, s volným stoupáním za koncem; přednost má směr pref. */
    public double[] planRunway(double pe, double pn, double pref) {
        double L = runwayLen(), hw = runwayHalfW(), climb = rcModel() ? 0.15 : 0.08;
        double bestFree = -1; double[] best = null;
        for (int k = 0; k < 36; k++) {
            int step = (k + 1) / 2 * (k % 2 == 0 ? 1 : -1);                         // pref, pref+10, pref-10, pref+20…
            double h = ((Double.isNaN(pref) ? 0 : pref) + step * 10 + 720) % 360, s = Math.sin(h * D2R), c = Math.cos(h * D2R);
            double g0 = ground(pe, pn), free = 0; boolean ok = true;
            double ds = Math.max(1, L / 50);
            for (double t = 0; t <= L * 2.5; t += ds) {
                double x = pe + s * t, y = pn + c * t, g = ground(x, y);
                boolean onRwy = t <= L;
                if (onRwy) {
                    if (Math.abs(g - g0) > 0.05 * t + 0.4) { ok = false; break; }   // sklon do 5 %
                    if (hitsBuilding(x, y, g + 0.1, g + (rcModel() ? 1.2 : 3), hw)) { ok = false; break; }
                    free = t;
                } else {
                    double need = (t - L) * climb + (rcModel() ? 1 : 10);               // stoupání za koncem dráhy
                    if (hitsBuilding(x, y, g, g + need, hw)) { ok = false; break; }
                }
            }
            if (ok) return new double[] { pe, pn, h, L, hw, 1, L };
            if (free > bestFree) { bestFree = free; best = new double[] { pe, pn, h, L, hw, 0, free }; }
        }
        return best;
    }

    /** Letadlo na začátek dráhy ve směru dráhy, na zemi (vzlet plynem + přitažením po dosažení rychlosti). */
    public void runwayStart(double[] rw) {
        runway = rw; groundStart = true;
        e = rw[0]; n = rw[1]; yaw = rw[2]; u = ground(e, n); onGround = true; spd = 0; pitch = roll = 0; thr = 0; lever = 0;
        apOn = atOn = false; ve_ = vn_ = vu_ = 0;
        msg(String.format(Locale.US, "Dráha %.0f m, směr %.0f° – plný plyn, při rychlosti přitáhni", rw[3], rw[2]));
    }

    /** Start z ruky (RC letadlo): vyhozeno ve výšce 1,8 m rychlostí těsně nad odlepením. */
    public void handLaunch(double hdg) {
        runway = null;
        yaw = Double.isNaN(hdg) ? yaw : hdg; double g = ground(e, n);
        if (fig && rcModel()) { e = figE + Math.sin(yaw * D2R) * 0.6; n = figN + Math.cos(yaw * D2R) * 0.6; g = figU; }   // z ruky operátora
        u = g + 1.8; onGround = false; spd = rcModel() ? RC_VR[rcType] * 1.3 : 32; pitch = 6; roll = 0; thr = lever = rcModel() ? 0.75f : 0.9f;
        apOn = atOn = false;
        msg("Start z ruky – drž mírně nahoru, plný plyn");
    }

    private void drawRunway(Canvas c) {
        double[] rw = runway; if (rw == null) return;
        double s = Math.sin(rw[2] * D2R), co = Math.cos(rw[2] * D2R), re = Math.cos(rw[2] * D2R), rn = -Math.sin(rw[2] * D2R);
        double e0 = rw[0], n0 = rw[1], L = rw[3], hw = rw[4];
        int col = rw[5] > 0 ? 0xFFEEEEEE : 0xFFFFB300;
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(col);
        double[][] k = { { e0 - re * hw, n0 - rn * hw }, { e0 + re * hw, n0 + rn * hw }, { e0 + re * hw + s * L, n0 + rn * hw + co * L }, { e0 - re * hw + s * L, n0 - rn * hw + co * L } };
        for (int i = 0; i < 4; i++) drapeSeg(c, k[i][0], k[i][1], k[(i + 1) % 4][0], k[(i + 1) % 4][1], 0.05);
        plPaint.setPathEffect(dash); drapeSeg(c, e0, n0, e0 + s * L, n0 + co * L, 0.05); plPaint.setPathEffect(null);     // osa dráhy
        for (int i = 1; i <= 3; i++) { double t = L * i / 4; drapeSeg(c, e0 - re * hw * 0.5 + s * t, n0 - rn * hw * 0.5 + co * t, e0 + re * hw * 0.5 + s * t, n0 + rn * hw * 0.5 + co * t, 0.05); }
        // předpokládaná dráha vzletu a stoupání za koncem
        double climb = rcModel() ? 0.15 : 0.08, g1 = ground(e0 + s * L, n0 + co * L);
        plPaint.setColor(0xFF4FC3F7); plPaint.setStrokeWidth(2 * d);
        line3(c, e0 + s * L * 0.6, n0 + co * L * 0.6, ground(e0 + s * L * 0.6, n0 + co * L * 0.6) + 0.1, e0 + s * L * 2.5, n0 + co * L * 2.5, g1 + L * 1.5 * climb + (rcModel() ? 1 : 10));
        float[] o = new float[3];
        if (proj(e0 + s * L * 0.5, n0 + co * L * 0.5, ground(e0 + s * L * 0.5, n0 + co * L * 0.5) + (rcModel() ? 1 : 5), o)) {
            plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(col); plPaint.setTextSize(13 * d);
            c.drawText(String.format(Locale.US, "Dráha %.0f m · %03.0f°%s", L, rw[2], rw[5] > 0 ? "" : String.format(Locale.US, " · volných jen %.0f m!", rw[6])), o[0] + 6 * d, o[1], plPaint);
        }
    }

    // ---- výběr bodu na mapě (pohled shora, klepnutí na terén)
    public interface PickUi { void picked(double lat, double lon); }
    public PickUi pickUi;
    public java.util.List<Props.Prop> props() { return propList(); }
    private int pickPrevMode = -1;
    public void pickStart(PickUi cb) {
        pickUi = cb; pickPrevMode = mode;
        double pe = posLonE(), pn2 = posLatN();
        if (mode != FREE) setMode(FREE);
        cx = pe; cy = pn2; cz = ground(cx, cy) + 350; cpitch = -89; cyaw = 0;
        msg("Klepni na místo v mapě (posun levou páčkou, ▲▼ výška)");
        postInvalidate();
    }
    public double posLonE() { return mode == FREE ? cx : camMode(mode) ? spotE : e; }
    public double posLatN() { return mode == FREE ? cy : camMode(mode) ? spotN : n; }
    /** Paprsek z kamery na terén. */
    private void pickAt(float sx, float sy) {
        double X = sx - W / 2.0, Y = H / 2.0 - sy, xr = X * cR + Y * sR, yr = -X * sR + Y * cR;
        double de = xr * cY + yr * (-sY * sP) + F * (sY * cP), dn = xr * (-sY) + yr * (-cY * sP) + F * (cY * cP), du = yr * cP + F * sP;
        double l = Math.sqrt(de * de + dn * dn + du * du); de /= l; dn /= l; du /= l;
        double t = 0;
        for (int i = 0; i < 4000 && t < 20000; i++) { double x = cx + de * t, y = cy + dn * t, z = cz + du * t; if (z <= ground(x, y)) break; t += Math.max(0.5, t * 0.004); }
        double pe = cx + de * t, pn2 = cy + dn * t;
        PickUi cb = pickUi; pickUi = null;
        if (pickPrevMode >= 0 && pickPrevMode != FREE) setMode(pickPrevMode);
        pickPrevMode = -1;
        if (cb != null) cb.picked(lat(pn2), lon(pe));
    }

    // ---- reálný prostředek: poloha a kurz z robota / dronu (synchronizace v reálném čase)
    public volatile boolean followReal;
    private volatile double realLat = Double.NaN, realLon, realHdg = Double.NaN, realAlt = Double.NaN; private volatile long realAt;
    public void feedReal(double la, double lo, double hdg, double altAgl) { realLat = la; realLon = lo; realHdg = hdg; realAlt = altAgl; realAt = SystemClock.uptimeMillis(); }
    private boolean followStep(double dt) {
        if (!followReal || Double.isNaN(realLat) || SystemClock.uptimeMillis() - realAt > 5000) return false;
        double[] w = en(realLat, realLon); double a = 1 - Math.exp(-dt / 0.3);
        e += (w[0] - e) * a; n += (w[1] - n) * a;
        if (!Double.isNaN(realHdg)) yaw = (yaw + (((realHdg - yaw + 540) % 360) - 180) * a + 360) % 360;
        double g = ground(e, n); u = Double.isNaN(realAlt) ? g : g + Math.max(0, realAlt); onGround = Double.isNaN(realAlt) || realAlt < 0.2;
        spd = 0; ve_ = vn_ = vu_ = 0;
        return true;
    }


    // ============================================================ figurína operátora: stojí za prostředkem s mobilem, dá se řídit (chůze, běh, skok)
    public boolean fig, figCtl, figRun;
    /** Zbraň v rukou (1 puška, 2 raketomet) po dobu figWpnT [s]; figAuto = operátor se brání sám. */
    private int figWpn; private double figWpnT, figAutoT, figJavT, figPvoT;
    public boolean figAuto;
    private double figE, figN, figU, figYaw, figVz, figVf, figVs, figPh, figAmp; private boolean figAir;
    private double figCamYaw = Double.NaN;
    /** Postaví operátora za prostředek (3 m, u malých 2 m), čelem k němu. */
    public void figPlace() {
        double back = mode == ROBOT || mode == RC || mode == DRONE ? 2.0 : 3.0, s0 = Math.sin(yaw * D2R), c0 = Math.cos(yaw * D2R);
        figE = e - s0 * back; figN = n - c0 * back; figYaw = yaw;
        double g = walkerAt(figE, figN, u + 0.3);
        figU = Double.isNaN(g) ? ground(figE, figN) : g;
        figVz = figVf = figVs = 0; figAir = false; fig = true;
    }
    public void figJump() { if (fig && !figAir) { figVz = 3.8; figAir = true; } }
    public double[] figPos() { return new double[] { figE, figN, figU, figYaw }; }
    private void stepFig(double dt, double sx, double sy, double sr) {
        figYaw = (figYaw + sr * 140 * dt + 360) % 360;
        double fw = Math.abs(sy) < 0.08 ? 0 : sy, st = Math.abs(sx) < 0.12 ? 0 : sx;
        boolean run = figRun || fw > 0.85;
        double vfT = fw * (fw > 0 ? (run ? 6.5 : 2.0) : 1.2), vsT = st * (run ? 3.0 : 1.3), acc = figAir ? 2 : run ? 9 : 5;
        figVf += clamp(vfT - figVf, -acc * dt, acc * dt); figVs += clamp(vsT - figVs, -acc * dt, acc * dt);
        double sn = Math.sin(figYaw * D2R), cs = Math.cos(figYaw * D2R);
        double dx = (figVf * sn + figVs * cs) * dt, dy = (figVf * cs - figVs * sn) * dt;
        int k = Math.max(1, (int) Math.ceil(Math.hypot(dx, dy) / 0.05));
        for (int i = 0; i < k; i++) {
            double g = walkerAt(figE + dx / k, figN + dy / k, figU + (figAir ? 0.5 : 0));
            if (Double.isNaN(g) || (!figAir && g > figU + 0.45) || (figAir && g > figU + 0.1)) { figVf *= 0.3; figVs *= 0.3; break; }   // zeď / vysoký schod
            figE += dx / k; figN += dy / k;
            if (!figAir) { if (g < figU - 0.6) { figAir = true; figVz = 0; } else figU = g; }    // sešlápnutí z hrany = pád
        }
        if (figAir) {
            figVz -= G * dt; figU += figVz * dt;
            double g = walkerAt(figE, figN, figU + 0.3); if (Double.isNaN(g)) g = ground(figE, figN);
            if (figU <= g && figVz <= 0) { figU = g; figVz = 0; figAir = false; }
        }
        double hv = Math.hypot(figVf, figVs);
        figPh = (figPh + hv * dt / 0.7 * Math.PI) % (Math.PI * 2);
        figAmp += (Math.min(1, hv / 2.2) - figAmp) * Math.min(1, dt * 6);
    }
    private void drawFig(Canvas c) {
        if (!fig || mode == FREE || mode == WALK || camMode(mode)) return;
        double[] l = sunVec();
        Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.operator(figPh, figAmp, figAir, figWpnT > 0 ? figWpn : 0), figE, figN, figU, figYaw, 0, 0, 1, l[0], l[1], l[2]);
    }
    /** Cíl náletu = právě řízený prostředek (nebo operátor, když ho řídíš). {e, n, u, velikost} */
    private boolean preyIsFig() { return fig && (raidTarget == 1 || raidTarget == 0 && figCtl); }
    private double[] prey() { return preyIsFig() ? new double[] { figE, figN, figU, 1.8 } : new double[] { e, n, u, size() }; }
    public double figHp = 100, vehHp = 100;
    /** Nesmrtelnost: zásahy jen ubírají život (i do mínusu), operátor ani prostředek nezemře. */
    public boolean immortal;
    private void preyDamage(double dmg, String why) {
        if (immortal) {
            if (preyIsFig()) figHp -= dmg; else vehHp -= dmg;
            msg(String.format(Locale.US, "%s – %s %.0f %% (nesmrtelnost)", why, preyIsFig() ? "operátor" : modeName(), preyIsFig() ? figHp : vehHp));
            return;
        }
        if (preyIsFig()) { figHp -= dmg; if (figHp <= 0) { figHp = 100; preyHit(why); } else msg(String.format(Locale.US, "%s – operátor zraněn (zdraví %.0f %%)", why, figHp)); }
        else { vehHp -= dmg; if (vehHp <= 0) { vehHp = 100; preyHit(why); } else msg(String.format(Locale.US, "%s – %s poškozen (%.0f %%)", why, modeName(), vehHp)); }
    }
    private void preyHit(String why) {
        if (immortal) { preyDamage(100, why); if (audio != null) audio.bang++; return; }   // přímý zásah = −100 %
        if (preyIsFig()) { raidHit++; msg(why + " – operátor zasažen, znovu za prostředkem"); if (audio != null) audio.bang++; figPlace(); }
        else crash(why);
    }

    // ============================================================ cvičný pozemní útok: pěchota a technika (jen efekt v simulaci)
    private static final class Unit {
        int kind; double e, n, u, hdg, hp, fireT, ph, amp, deadT, selT; boolean dead, spotted; int burst; double burstT; Object ftg;
    }
    static final int U_SOLDIER = 0, U_TANK = 1, U_APC = 2;
    private final List<Unit> units = new ArrayList<Unit>();
    private double unitNext;
    public int unitsKilled;

    private void spawnUnit(int kind) {
        double[] q = prey();
        for (int tr = 0; tr < 12; tr++) {
            double a = rnd.nextDouble() * 2 * Math.PI, dist = kind == U_SOLDIER ? 220 + rnd.nextDouble() * 250 : 600 + rnd.nextDouble() * 600;
            double ue = q[0] + dist * Math.sin(a), un = q[1] + dist * Math.cos(a), g = ground(ue, un);
            if (hitsBuilding(ue, un, g + 0.2, g + 2.5, kind == U_SOLDIER ? 0.4 : 2.5)) continue;
            Unit t = new Unit(); t.kind = kind; t.e = ue; t.n = un; t.u = g; t.hdg = Math.atan2(q[0] - ue, q[1] - un) / D2R;
            t.hp = kind == U_SOLDIER ? 100 : kind == U_APC ? 300 : 500; t.fireT = 2 + rnd.nextDouble() * 3;
            units.add(t); return;
        }
    }
    private void stepUnits(double dt) {
        if (!raid || !(rInf || rArmor)) { if (!raid) units.clear(); return; }
        int sol = 0, veh = 0;
        for (Unit t : units) if (!t.dead) { if (t.kind == U_SOLDIER) sol++; else veh++; }
        unitNext -= dt;
        if (unitNext <= 0) {
            unitNext = 6 - raidLevel * 1.5 + rnd.nextDouble() * 4;
            if (rInf && sol < 4 + raidLevel * 5) { int grp = 2 + rnd.nextInt(3); for (int k = 0; k < grp; k++) spawnUnit(U_SOLDIER); }
            if (rArmor && veh < 1 + raidLevel * 2 && rnd.nextDouble() < 0.5) spawnUnit(rnd.nextDouble() < 0.5 ? U_TANK : U_APC);
        }
        double[] q = prey();
        boolean on = preyOn();
        for (int i = units.size() - 1; i >= 0; i--) {
            Unit t = units.get(i);
            if (t.dead) { t.deadT += dt; if (t.deadT > (t.kind == U_SOLDIER ? 15 : 40)) units.remove(i); continue; }
            double dx = q[0] - t.e, dy = q[1] - t.n, dz = q[2] + q[3] * 0.4 - (t.u + (t.kind == U_SOLDIER ? 1.4 : 1.9)), d = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double range = t.kind == U_SOLDIER ? 160 : t.kind == U_APC ? 600 : 1300, sp = t.kind == U_SOLDIER ? 2.8 : t.kind == U_APC ? 9 : 7, turn = t.kind == U_SOLDIER ? 220 : 35;
            boolean los = on && d < range && los(t.e, t.n, t.u + 1.6, q[0], q[1], q[2] + q[3] * 0.4) && !smoked(t.e, t.n, t.u + 1.6, q[0], q[1], q[2] + q[3] * 0.4);
            double[] fq = new double[] { q[0], q[1], q[2], q[3], pvE, pvN, pvU }; double fd = d; boolean flos = los;
            t.selT -= dt;
            if (t.selT <= 0) { t.selT = 2; t.ftg = pickAsset(t, flos ? d : 1e9); }
            double[] ap = t.ftg != null ? assetPos(t.ftg) : null;
            if (ap == null) t.ftg = null;
            else {                                                               // palba na drony / věžičky / lasery
                double ad = Math.sqrt((ap[0] - t.e) * (ap[0] - t.e) + (ap[1] - t.n) * (ap[1] - t.n) + (ap[2] - t.u - 1.6) * (ap[2] - t.u - 1.6));
                if (los(t.e, t.n, t.u + 1.6, ap[0], ap[1], ap[2]) && !smoked(t.e, t.n, t.u + 1.6, ap[0], ap[1], ap[2])) { fq = new double[] { ap[0], ap[1], ap[2], 0, ap[4], ap[5], ap[6] }; fd = ad; flos = true; }
                else t.ftg = null;
            }
            double want = t.ftg != null ? Math.atan2(fq[0] - t.e, fq[1] - t.n) / D2R : Math.atan2(dx, dy) / D2R;
            double dh = ((want - t.hdg + 540) % 360) - 180;
            double v = 0;
            if (on && (!los || d > range * 0.7) && t.ftg == null) v = sp;         // přiblížit se na dostřel / do výhledu
            t.hdg = (t.hdg + clamp(dh, -turn * dt, turn * dt) + 360) % 360;
            if (v > 0) {
                double ne = t.e + Math.sin(t.hdg * D2R) * v * dt, nn = t.n + Math.cos(t.hdg * D2R) * v * dt, g = ground(ne, nn);
                if (hitsBuilding(ne, nn, g + 0.3, g + 2.5, t.kind == U_SOLDIER ? 0.35 : 2.2)) t.hdg = (t.hdg + (rnd.nextBoolean() ? 50 : -50) + 360) % 360;   // obejít budovu
                else { t.e = ne; t.n = nn; t.u = g; }
            }
            t.ph = (t.ph + v * dt / 0.7 * Math.PI) % (Math.PI * 2); t.amp += (Math.min(1, v / 2.2) - t.amp) * Math.min(1, dt * 5);
            if (t.burst > 0) {
                t.burstT += dt;
                double gap = t.kind == U_APC ? 0.25 : 0.1;
                while (t.burstT > gap && t.burst > 0) { t.burstT -= gap; t.burst--; enemyRound(t, fq, fd); }
            }
            t.fireT -= dt;
            if (flos && Math.abs(dh) < 8 && t.fireT <= 0) {
                if (t.kind == U_SOLDIER) { t.burst = 3; t.fireT = 1.8 + rnd.nextDouble() * 2.5; }
                else if (t.kind == U_APC) { t.burst = 5; t.fireT = 3.5 + rnd.nextDouble() * 2; }
                else { t.burst = 1; t.fireT = 7 + rnd.nextDouble() * 3; msg(String.format(Locale.US, "Tank střílí (%.0f m)%s", fd, t.ftg != null ? " na " + assetName(t.ftg).toLowerCase(Locale.ROOT) : "")); }
                t.burstT = 1;
            }
        }
    }
    /** Výstřel jednotky: pěchota 800 m/s ±0,8°, BVP 1000 m/s ±0,5°, tank 1200 m/s ±0,25°; míří s předstihem na pohyb cíle. */
    private void enemyRound(Unit t, double[] q, double d) {
        boolean sol = t.kind == U_SOLDIER, tank = t.kind == U_TANK;
        double v = sol ? 800 : tank ? 1200 : 1000, sp = (sol ? 0.8 : tank ? 0.25 : 0.5) * D2R, tgo = d / v;
        double mh = sol ? 1.4 : tank ? 1.85 : 2.15, fwd = sol ? 0.7 : tank ? 6.0 : 3.3;
        double se = t.e + Math.sin(t.hdg * D2R) * fwd, sn = t.n + Math.cos(t.hdg * D2R) * fwd, su = t.u + mh;
        double ax = q[0] + q[4] * tgo - se, ay = q[1] + q[5] * tgo - sn, az = q[2] + q[3] * 0.4 + q[6] * tgo - su, al = Math.sqrt(ax * ax + ay * ay + az * az);
        if (al < 1) return;
        Shot s = new Shot(); s.gun = true; s.enemy = true; s.shell = tank; s.dmg = sol ? 25 : tank ? 100 : 45;
        s.e = se; s.n = sn; s.u = su;
        s.ve = ax / al * v + rnd.nextGaussian() * sp * v; s.vn = ay / al * v + rnd.nextGaussian() * sp * v; s.vu = az / al * v + rnd.nextGaussian() * sp * v;
        shots.add(s);
        if (audio != null && (!sol || rnd.nextInt(3) == 0)) audio.bang++;
    }
    // ------------------------------------------------------------ nepřítel útočí i na obranu (drony, věžičky, lasery, roje)
    /** Poloha prostředku obrany: {e, n, u, poloměr zásahu, ve, vn, vu}; null = už není. */
    private double[] assetPos(Object o) {
        if (o instanceof Uav) { Uav a = (Uav) o; if (!uavs.contains(a)) return null; double v = a.kind == 0 ? 24 : 32; return new double[] { a.e, a.n, a.u, 1.6, Math.sin(a.yaw * D2R) * v, Math.cos(a.yaw * D2R) * v, 0 }; }
        if (o instanceof Def) { Def d = (Def) o; if (!defs.contains(d)) return null; return new double[] { d.e, d.n, d.u + 1.1, 1.1, 0, 0, 0 }; }
        if (o instanceof Ic) { Ic c = (Ic) o; if (!c.alive || !swarm.contains(c)) return null; return new double[] { c.e, c.n, c.u, 0.5, c.ve, c.vn, c.vu }; }
        return null;
    }
    private String assetName(Object o) { return o instanceof Uav ? (((Uav) o).kind == 0 ? "Pozorovací dron" : "Bojový dron") : o instanceof Def ? (((Def) o).kind == 0 ? "Věžička" : "Laser") : "Dron roje"; }
    /** Zásah prostředku obrany; v nesmrtelnosti jen ubírá (i do mínusu), jinak při 0 zničen (dron roje znovu za 10 s). */
    private void assetDamage(Object o, double dmg) {
        double hp;
        if (o instanceof Uav) hp = ((Uav) o).hp -= dmg; else if (o instanceof Def) hp = ((Def) o).hp -= dmg; else hp = ((Ic) o).hp -= dmg;
        double full = o instanceof Uav ? 100 : o instanceof Def ? (((Def) o).kind == 0 ? 300 : 200) : 30;
        if (immortal) { if (!(o instanceof Ic)) msg(String.format(Locale.US, "%s zasažen – %.0f %% (nesmrtelnost)", assetName(o), hp / full * 100)); return; }
        if (hp > 0) { if (!(o instanceof Ic)) msg(String.format(Locale.US, "%s zasažen – %.0f %%", assetName(o), hp / full * 100)); return; }
        double[] p0 = assetPos(o);
        if (p0 != null) { Boom b = new Boom(); b.e = p0[0]; b.n = p0[1]; b.u = Math.max(p0[2], ground(p0[0], p0[1])); b.size = o instanceof Ic ? 2.5 : 6; booms.add(b); if (audio != null) audio.bang++; }
        if (o instanceof Uav) { uavs.remove(o); if (((Uav) o).kind == 0) reconCam = false; msg(assetName(o) + " sestřelen"); }
        else if (o instanceof Def) { defs.remove(o); msg(assetName(o) + " zničen"); }
        else { Ic c = (Ic) o; c.alive = false; c.respawn = 10; c.tgt = null; }
    }
    /** Cíl palby jednotky mimo kořist: nejbližší prostředek obrany v dosahu (pěchota na drony do 500 m, BVP do 1200 m, tank jen pozemní). */
    private Object pickAsset(Unit t, double preyD) {
        Object best = null; double bd = preyD * 0.9;
        double airR = t.kind == U_SOLDIER ? 500 : t.kind == U_APC ? 1200 : 0, gndR = t.kind == U_SOLDIER ? 200 : t.kind == U_APC ? 700 : 1400;
        for (Uav a : uavs) { double dd = Math.sqrt((a.e - t.e) * (a.e - t.e) + (a.n - t.n) * (a.n - t.n) + (a.u - t.u) * (a.u - t.u)); if (dd < airR && dd < bd) { bd = dd; best = a; } }
        for (Ic c : swarm) { if (!c.alive) continue; double dd = Math.hypot(c.e - t.e, c.n - t.n); if (dd < airR * 0.6 && dd < bd) { bd = dd; best = c; } }
        for (Def d : defs) { double dd = Math.hypot(d.e - t.e, d.n - t.n); if (dd < gndR && dd < bd) { bd = dd; best = d; } }
        return best;
    }

    /** Výhled mezi dvěma body (budovy). */
    private boolean los(double ae, double an, double au, double be, double bn, double bu) {
        for (int k = 1; k < 10; k++) { double f = k / 10.0; if (hitsBuilding(ae + (be - ae) * f, an + (bn - an) * f, au + (bu - au) * f - 0.2, au + (bu - au) * f + 0.2, 0.2)) return false; }
        return true;
    }
    private static double segPoint(double ae, double an, double au, double be, double bn, double bu, double pe, double pn, double pu) {
        double dx = be - ae, dy = bn - an, dz = bu - au, l2 = dx * dx + dy * dy + dz * dz;
        double k = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, ((pe - ae) * dx + (pn - an) * dy + (pu - au) * dz) / l2));
        double qe = ae + dx * k - pe, qn = an + dy * k - pn, qu = au + dz * k - pu;
        return Math.sqrt(qe * qe + qn * qn + qu * qu);
    }
    private Unit hitUnit(double ae, double an, double au, double be, double bn, double bu, double extra) {
        for (Unit t : units) {
            if (t.dead) continue;
            double r = (t.kind == U_SOLDIER ? 0.5 : t.kind == U_APC ? 2.2 : 2.5) + extra, h = t.kind == U_SOLDIER ? 0.95 : 1.2;
            if (segPoint(ae, an, au, be, bn, bu, t.e, t.n, t.u + h) < r) return t;
        }
        return null;
    }
    private void damageUnit(Unit t, double dmg, String how) {
        if (t.dead) return;
        if (t.kind != U_SOLDIER && dmg < 60) dmg *= 0.05;                        // pancíř: puška skoro nic
        t.hp -= dmg;
        if (t.hp <= 0) {
            t.dead = true; unitsKilled++;
            if (t.kind != U_SOLDIER) { Boom b = new Boom(); b.e = t.e; b.n = t.n; b.u = t.u + 1.5; b.size = 10; booms.add(b); if (audio != null) audio.bang++; }
            msg((t.kind == U_SOLDIER ? "Voják vyřazen " : t.kind == U_TANK ? "Tank zničen " : "BVP zničeno ") + how + String.format(Locale.US, " (vyřazeno %d)", unitsKilled));
        }
    }
    private void splash(double se, double sn, double su, double r, double dmg, Unit except) {
        for (Unit t : units) {
            if (t.dead || t == except) continue;
            double dd = Math.sqrt((t.e - se) * (t.e - se) + (t.n - sn) * (t.n - sn) + (t.u + 1 - su) * (t.u + 1 - su));
            if (dd < r) damageUnit(t, dmg * (1 - dd / r), "výbuchem");
        }
    }
    private void drawUnits(Canvas c) {
        if (units.isEmpty()) return;
        double[] l = sunVec();
        for (Unit t : units) {
            double dd = Math.hypot(t.e - cx, t.n - cy);
            if (t.spotted && !t.dead && dd > 300 && proj(t.e, t.n, t.u + 4, pt)) {      // nalezeno pozorovacím dronem: žlutý kosočtverec i z dálky
                float r = 6 * d; p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFFD600);
                pth.reset(); pth.moveTo(pt[0], pt[1] - r); pth.lineTo(pt[0] + r, pt[1]); pth.lineTo(pt[0], pt[1] + r); pth.lineTo(pt[0] - r, pt[1]); pth.close(); c.drawPath(pth, p);
                p.setStyle(Paint.Style.FILL); txt.setTextSize(10 * d);
                c.drawText(String.format(Locale.US, "%s %.0f m", t.kind == U_SOLDIER ? "pěchota" : t.kind == U_TANK ? "tank" : "BVP", Math.hypot(t.e - prey()[0], t.n - prey()[1])), pt[0] + r + 2 * d, pt[1] + 3 * d, txt);
            }
            if (dd > 2500) continue;
            if (t.kind == U_SOLDIER) {
                if (t.dead) Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.soldier(0, 0), t.e, t.n, t.u + 0.15, t.hdg, -88, 0, 1, l[0], l[1], l[2]);
                else Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.soldier(t.ph, t.amp), t.e, t.n, t.u, t.hdg, 0, 0, 1, l[0], l[1], l[2]);
            } else {
                Model3D.Mesh m = t.kind == U_TANK ? (t.dead ? Model3D.M_TANK_WRECK : Model3D.M_TANK) : (t.dead ? Model3D.M_APC_WRECK : Model3D.M_APC);
                Model3D.draw(c, p, pth, projector, cx, cy, cz, m, t.e, t.n, t.u, t.hdg, 0, 0, 1, l[0], l[1], l[2]);
                if (t.dead && t.deadT < 30 && proj(t.e, t.n, t.u + 3 + t.deadT * 0.3, pt)) { p.setStyle(Paint.Style.FILL); p.setColor(0x66333333); c.drawCircle(pt[0], pt[1], (float) (F * (2 + t.deadT * 0.15) / Math.max(5, dd)), p); }   // dým z vraku
            }
            if (!t.dead && dd > 60 && proj(t.e, t.n, t.u + (t.kind == U_SOLDIER ? 2.2 : 3.6), pt)) {          // značka nepřítele na dálku
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xCCFF5252);
                float r = 4 * d; c.drawRect(pt[0] - r, pt[1] - r, pt[0] + r, pt[1] + r, p); p.setStyle(Paint.Style.FILL);
            }
        }
    }

    // ============================================================ obrana a taktika přežití: věžička, laser, roje dronů, rušička, dýmovnice (jen v simulaci)
    private static final class Def { int kind; double e, n, u, yaw, pitch, fireT, dwell, need, hp; Object tgt; }      // kind 0 věžička, 1 laser
    private static final class Ic { int role; double e, n, u, ve, vn, vu, ph, respawn, chaseT, hp = 30; Object tgt; boolean alive = true; }   // role 0 interceptor (vzduch), 1 úderný (zem)
    private static final class Smoke { double e, n, u, t; }
    private final List<Def> defs = new ArrayList<Def>();
    private final List<Ic> swarm = new ArrayList<Ic>();
    private final List<Smoke> smokes = new ArrayList<Smoke>();
    public boolean jammer;
    public int defKills;

    /** Postaví věžičku (0) nebo laser (1) 3 m vpravo od chráněného (operátor / prostředek). */
    public void defPlace(int kind) {
        double[] q = prey(); double a = (preyIsFig() ? figYaw : yaw) + 90;
        Def d = new Def(); d.kind = kind; d.hp = kind == 0 ? 300 : 200; d.e = q[0] + Math.sin(a * D2R) * 3; d.n = q[1] + Math.cos(a * D2R) * 3;
        double g = walkerAt(d.e, d.n, q[2] + 0.3); d.u = Double.isNaN(g) ? ground(d.e, d.n) : g; d.yaw = preyIsFig() ? figYaw : yaw;
        defs.add(d);
        msg(kind == 0 ? "Věžička s kanónem postavena – sama střílí na drony, střely i pěchotu (1,5 km)" : "Laser postaven – pálí na vzdušné cíle do 3 km a na pěchotu do 1 km");
    }
    public void defClear() { defs.clear(); msg("Věžičky a lasery odstraněny"); }
    public int defCount(int kind) { int k = 0; for (Def d : defs) if (d.kind == kind) k++; return k; }
    public int swarmCount(int role) { int k = 0; for (Ic c : swarm) if (c.role == role) k++; return k; }
    /** Roj: 6 dronů kolem chráněného; role 0 = interceptory na vzdušné cíle, 1 = úderný roj na pěchotu a techniku. */
    public void setSwarm(int role, boolean on) {
        for (int i = swarm.size() - 1; i >= 0; i--) if (swarm.get(i).role == role) swarm.remove(i);
        if (on) { double[] q = prey(); for (int k = 0; k < 6; k++) { Ic c = new Ic(); c.role = role; c.ph = k * Math.PI / 3; c.e = q[0]; c.n = q[1]; c.u = q[2] + 2; swarm.add(c); } }
        msg(on ? (role == 0 ? "Roj 6 interceptorů – chytá šáhidy, střely a FPV" : "Úderný roj 6 dronů – útočí na pěchotu a techniku") : "Roj odvolán");
    }
    public void setJammer(boolean on) { jammer = on; msg(on ? "Rušička zapnuta – FPV do 800 m ztratí spojení, šáhidům se v 1,5 km zmate navigace" : "Rušička vypnuta"); }
    public void throwSmoke() {
        double[] q = prey(); double a = preyIsFig() ? figYaw : yaw;
        for (int k = 0; k < 3; k++) { Smoke m = new Smoke(); double o = (k - 1) * 8; m.e = q[0] + Math.sin((a + 90) * D2R) * o + Math.sin(a * D2R) * 6; m.n = q[1] + Math.cos((a + 90) * D2R) * o + Math.cos(a * D2R) * 6; m.u = ground(m.e, m.n); smokes.add(m); }
        msg("Dýmovnice – clona 40 s: pěchota a technika přes ni nevidí, FPV ztratí cíl");
    }
    private double smokeR(Smoke m) { return Math.min(14, 3 + m.t * 3); }
    /** Prochází úsečka dýmem? */
    private boolean smoked(double ae, double an, double au, double be, double bn, double bu) {
        for (Smoke m : smokes) { if (m.t > 40) continue; double r = smokeR(m); if (segPoint(ae, an, au, be, bn, bu, m.e, m.n, m.u + r * 0.4) < r) return true; }
        return false;
    }
    private boolean inSmoke(double pe, double pn) { for (Smoke m : smokes) if (m.t < 40 && Math.hypot(pe - m.e, pn - m.n) < smokeR(m)) return true; return false; }

    private Threat nearThreat(double pe, double pn, double pu, double range, Object skip) {
        Threat best = null; double bd = range;
        for (Threat t : threats) {
            if (t == skip) continue;
            double dd = Math.sqrt((t.e - pe) * (t.e - pe) + (t.n - pn) * (t.n - pn) + (t.u - pu) * (t.u - pu));
            if (dd < bd && los(pe, pn, pu, t.e, t.n, t.u)) { bd = dd; best = t; }
        }
        return best;
    }
    private Unit nearUnit(double pe, double pn, double pu, double range, boolean infOnly) {
        Unit best = null; double bd = range;
        for (Unit t : units) {
            if (t.dead || infOnly && t.kind != U_SOLDIER) continue;
            double dd = Math.hypot(t.e - pe, t.n - pn);
            if (dd < bd && los(pe, pn, pu, t.e, t.n, t.u + 1)) { bd = dd; best = t; }
        }
        return best;
    }
    private double[] tgtPos(Object o) {
        if (o instanceof Threat) { Threat t = (Threat) o; return new double[] { t.e, t.n, t.u, t.v * Math.cos(t.pitch * D2R) * Math.sin(t.hdg * D2R), t.v * Math.cos(t.pitch * D2R) * Math.cos(t.hdg * D2R), t.v * Math.sin(t.pitch * D2R) }; }
        Unit t = (Unit) o; double v = t.amp * (t.kind == U_SOLDIER ? 2.8 : 7);
        return new double[] { t.e, t.n, t.u + (t.kind == U_SOLDIER ? 1.0 : 1.3), v * Math.sin(t.hdg * D2R), v * Math.cos(t.hdg * D2R), 0 };
    }
    private boolean tgtAlive(Object o) { return o instanceof Threat ? threats.contains(o) : o instanceof Unit && !((Unit) o).dead && units.contains(o); }

    private void stepDefense(double dt) {
        figWpnT -= dt; figJavT -= dt; figPvoT -= dt; figAutoT -= dt;
        if (fig && figAuto && figAutoT <= 0 && !camMode(mode) && mode != FREE) {      // operátor se brání sám
            figAutoT = 0.5;
            boolean wasCtl = figCtl; figCtl = false;
            double sol = 1e18, veh = 1e18, air = 1e18;
            for (Unit t : units) if (!t.dead) { double dd = Math.hypot(t.e - figE, t.n - figN); if (!los(figE, figN, figU + 1.5, t.e, t.n, t.u + 1)) continue; if (t.kind == U_SOLDIER) sol = Math.min(sol, dd); else veh = Math.min(veh, dd); }
            for (Threat t : threats) air = Math.min(air, Math.sqrt((t.e - figE) * (t.e - figE) + (t.n - figN) * (t.n - figN) + (t.u - figU) * (t.u - figU)));
            if (air < 300 && figBurst == 0) figFire(0);                          // FPV blízko: puškou
            else if (air < 4000 && figPvoT <= 0) { figFire(2); figPvoT = 4; }
            else if (veh < 2000 && figJavT <= 0) { figFire(1); figJavT = 6; }
            else if (sol < 350 && figBurst == 0) figFire(0);
            figCtl = wasCtl;
        }
        for (int i = smokes.size() - 1; i >= 0; i--) { Smoke m = smokes.get(i); m.t += dt; if (m.t > 45) smokes.remove(i); }
        double[] q = prey();
        // rušička: FPV ztratí spojení (pád), šáhidům se posune cíl
        if (jammer) for (Threat t : threats) {
            double dd = Math.hypot(t.e - q[0], t.n - q[1]);
            if (t.kind == K_FPV && dd < 800 && t.life > 0) { t.life = 0; t.hunt = false; msg("FPV dron ztratil spojení (rušička) – padá"); }
            else if (t.kind == K_SHAHED && dd < 1500 && !t.jam) { t.jam = true; double a = rnd.nextDouble() * 2 * Math.PI, r = 250 + rnd.nextDouble() * 300; t.oE += Math.sin(a) * r; t.oN += Math.cos(a) * r; }
        }
        // FPV v dýmu ztratí cíl
        for (Threat t : threats) if (t.kind == K_FPV && t.hunt && inSmoke(q[0], q[1]) && Math.hypot(t.e - q[0], t.n - q[1]) > 40) { t.hunt = false; fpvWaypoint(t); }
        for (Def d : defs) {
            double pu = d.u + (d.kind == 0 ? 1.25 : 1.3);
            if (d.tgt != null && !tgtAlive(d.tgt)) { d.tgt = null; d.dwell = 0; }
            if (d.tgt == null) {
                Object t = nearThreat(d.e, d.n, pu, d.kind == 0 ? 1500 : 3000, null);
                if (t == null) t = nearUnit(d.e, d.n, pu, d.kind == 0 ? 1200 : 1000, d.kind == 1);
                d.tgt = t; d.dwell = 0;
                d.need = t instanceof Threat ? (((Threat) t).kind == K_FPV ? 1.0 : ((Threat) t).cruise ? 3.5 : 2.5) : 1.5;
            }
            if (d.tgt == null) continue;
            double[] tp = tgtPos(d.tgt);
            double dx = tp[0] - d.e, dy = tp[1] - d.n, dz = tp[2] - pu, dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (d.kind == 0) { double tgo = dd / 1100; dx += tp[3] * tgo; dy += tp[4] * tgo; dz += tp[5] * tgo + 0.5 * G * tgo * tgo; }
            double wy = Math.atan2(dx, dy) / D2R, wp = Math.atan2(dz, Math.hypot(dx, dy)) / D2R, sl = (d.kind == 0 ? 150 : 90) * dt;
            double ey = ((wy - d.yaw + 540) % 360) - 180, ep = wp - d.pitch;
            d.yaw = (d.yaw + clamp(ey, -sl, sl) + 360) % 360; d.pitch += clamp(ep, -sl, sl);
            boolean on = Math.abs(ey) < 2 && Math.abs(ep) < 2;
            if (d.kind == 0) {                                                       // kanón: 20 ran/s, stopovky
                d.fireT -= dt;
                while (on && d.fireT <= 0) {
                    d.fireT += 0.05;
                    double cp = Math.cos(d.pitch * D2R), ux = cp * Math.sin(d.yaw * D2R), uy = cp * Math.cos(d.yaw * D2R), uz = Math.sin(d.pitch * D2R), v = 1100, sp = 0.3 * D2R * v;
                    Shot s = new Shot(); s.gun = true; s.dmg = 60; s.e = d.e + ux * 2.3; s.n = d.n + uy * 2.3; s.u = pu + uz * 2.3;
                    s.ve = ux * v + rnd.nextGaussian() * sp; s.vn = uy * v + rnd.nextGaussian() * sp; s.vu = uz * v + rnd.nextGaussian() * sp;
                    shots.add(s);
                    if (audio != null && rnd.nextInt(4) == 0) audio.bang++;
                }
                if (!on) d.fireT = Math.max(d.fireT, 0);
            } else if (on) {                                                         // laser: ohřev cíle, po době působení zničen
                d.dwell += dt;
                if (d.dwell >= d.need) {
                    defKills++;
                    if (d.tgt instanceof Threat) killThreat((Threat) d.tgt, "laserem"); else damageUnit((Unit) d.tgt, 500, "laserem");
                    d.tgt = null; d.dwell = 0;
                }
            }
        }
        for (Ic c : swarm) {
            if (!c.alive) { c.respawn -= dt; if (c.respawn <= 0) { c.alive = true; c.hp = 30; c.e = q[0]; c.n = q[1]; c.u = q[2] + 2; c.ve = c.vn = c.vu = 0; c.tgt = null; } continue; }
            if (c.tgt != null && (!tgtAlive(c.tgt) || c.chaseT > 45)) c.tgt = null;
            if (c.tgt == null) {
                c.chaseT = 0;
                if (c.role == 0) { Threat t = nearThreat(c.e, c.n, c.u, 3000, null); boolean taken = false; for (Ic o : swarm) if (o != c && o.tgt == t) taken = true; if (t != null && (!taken || t.cruise)) c.tgt = t; }
                else { Unit best = null; double bd = 1e18; for (Unit t : units) { if (t.dead) continue; int n2 = 0; for (Ic o : swarm) if (o.tgt == t) n2++; double dd = Math.hypot(t.e - c.e, t.n - c.n); if (dd < (t.spotted ? 4000 : 1500) && dd < bd && n2 < (t.kind == U_SOLDIER ? 1 : 3)) { bd = dd; best = t; } } c.tgt = best; }
            }
            double ax, ay, az, vmax;
            if (c.tgt != null) {
                c.chaseT += dt;
                double[] tp = tgtPos(c.tgt);
                double dx = tp[0] - c.e, dy = tp[1] - c.n, dz = tp[2] - c.u, dd = Math.sqrt(dx * dx + dy * dy + dz * dz), tgo = dd / 55;
                if (dd < (c.role == 0 ? 3 : 2.2)) {                                  // zásah: obranný dron se obětuje
                    c.alive = false; c.respawn = 6; c.tgt = null; defKills++;
                    Boom b = new Boom(); b.e = c.e; b.n = c.n; b.u = c.u; b.size = 3; booms.add(b); if (audio != null) audio.bang++;
                    if (c.role == 0) { Threat t = nearThreat(c.e, c.n, c.u, 6, null); if (t != null) killThreat(t, "interceptorem"); }
                    else { Unit u2 = null; double bd = 4; for (Unit t : units) { if (t.dead) continue; double d2 = Math.hypot(t.e - c.e, t.n - c.n); if (d2 < bd) { bd = d2; u2 = t; } } if (u2 != null) damageUnit(u2, u2.kind == U_SOLDIER ? 200 : 260, "úderným dronem"); splash(c.e, c.n, c.u, 5, 120, u2); }
                    continue;
                }
                ax = dx + tp[3] * tgo; ay = dy + tp[4] * tgo; az = dz + tp[5] * tgo; vmax = c.role == 0 ? 60 : 35;
            } else {                                                                 // hlídka: kroužit nad chráněným
                c.ph += dt * 0.6;
                ax = q[0] + Math.cos(c.ph) * 7 - c.e; ay = q[1] + Math.sin(c.ph) * 7 - c.n; az = q[2] + 8 + Math.sin(c.ph * 2) - c.u; vmax = 8;
            }
            double al = Math.sqrt(ax * ax + ay * ay + az * az);
            if (al > 1e-3) { double vt = Math.min(vmax, al * 1.5); c.ve += (ax / al * vt - c.ve) * Math.min(1, dt * 3); c.vn += (ay / al * vt - c.vn) * Math.min(1, dt * 3); c.vu += (az / al * vt - c.vu) * Math.min(1, dt * 3); }
            c.e += c.ve * dt; c.n += c.vn * dt; c.u += c.vu * dt;
            double g = ground(c.e, c.n); if (c.u < g + 0.5 && c.tgt == null) c.u = g + 0.5;
        }
    }
    private void drawDefs(Canvas c) {
        double[] l = sunVec();
        for (Def d : defs) {
            if (Math.hypot(d.e - cx, d.n - cy) > 3000) continue;
            Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.M_TURRET_BASE, d.e, d.n, d.u, d.yaw, 0, 0, 1, l[0], l[1], l[2]);
            Model3D.draw(c, p, pth, projector, cx, cy, cz, d.kind == 0 ? Model3D.M_TURRET_HEAD : Model3D.M_LASER_HEAD, d.e, d.n, d.u + (d.kind == 0 ? 1.25 : 1.3), d.yaw, d.pitch, 0, 1, l[0], l[1], l[2]);
            if (d.kind == 1 && d.tgt != null && d.dwell > 0 && proj(d.e, d.n, d.u + 1.3, pt)) {          // paprsek a žhnoucí bod
                float ax = pt[0], ay = pt[1]; double[] tp = tgtPos(d.tgt);
                if (proj(tp[0], tp[1], tp[2], pt)) {
                    p.setStyle(Paint.Style.STROKE); p.setStrokeCap(Paint.Cap.ROUND);
                    p.setStrokeWidth(5 * d0()); p.setColor(0x55FF1744); c.drawLine(ax, ay, pt[0], pt[1], p);
                    p.setStrokeWidth(1.6f * d0()); p.setColor(0xFFFFCDD2); c.drawLine(ax, ay, pt[0], pt[1], p);
                    p.setStyle(Paint.Style.FILL); p.setColor(0xCCFFEB3B); c.drawCircle(pt[0], pt[1], (float) (3 + 6 * d.dwell / d.need) * d0(), p);
                }
            }
        }
        for (Ic q : swarm) {
            if (!q.alive) continue;
            double yw = Math.atan2(q.ve, q.vn) / D2R;
            Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.M_INTERCEPTOR, q.e, q.n, q.u, yw, 0, 0, 1, l[0], l[1], l[2]);
            if (Math.hypot(q.e - cx, q.n - cy) > 40 && proj(q.e, q.n, q.u, pt)) { p.setStyle(Paint.Style.FILL); p.setColor(q.role == 0 ? 0xFF4FC3F7 : 0xFF69F0AE); c.drawCircle(pt[0], pt[1], 2.5f * d0(), p); }
        }
        for (Smoke m : smokes) {
            float a = (float) Math.max(0, Math.min(1, (45 - m.t) / 8));
            double r = smokeR(m);
            for (int k = 0; k < 3; k++) {
                if (!proj(m.e, m.n, m.u + r * (0.3 + k * 0.35), pt)) continue;
                float x0 = pt[0], y0 = pt[1];
                if (!proj(m.e, m.n, m.u + r * (0.3 + k * 0.35) + r, pt)) continue;
                p.setStyle(Paint.Style.FILL); p.setColor(((int) (0x88 * a) << 24) | 0xB0B6BA); c.drawCircle(x0, y0, Math.abs(pt[1] - y0) * (1.1f - k * 0.2f), p);
            }
        }
    }
    private float d0() { return d; }

    // ============================================================ bezpilotní letouny obrany: pozorovací (hledá cíle) a bojový (krouží a útočí)
    private static final class Uav { int kind; double e, n, u, yaw, roll, ph, fireT, rktT, breakT, scanT, hp = 100; Object tgt; }   // kind 0 pozorovací, 1 bojový
    private final List<Uav> uavs = new ArrayList<Uav>();
    public boolean reconCam;
    public int spotted;
    private double uavHp(int kind) { for (Uav a : uavs) if (a.kind == kind) return a.hp; return 0; }
    public int uavCount(int kind) { int k = 0; for (Uav a : uavs) if (a.kind == kind) k++; return k; }
    public void setUav(int kind, boolean on) {
        for (int i = uavs.size() - 1; i >= 0; i--) if (uavs.get(i).kind == kind) uavs.remove(i);
        if (on) { double[] q = prey(); Uav a = new Uav(); a.kind = kind; a.e = q[0]; a.n = q[1]; a.u = ground(q[0], q[1]) + 30; a.yaw = yaw; uavs.add(a); }
        if (!on && kind == 0) reconCam = false;
        msg(on ? (kind == 0 ? "Pozorovací dron vzlétl – krouží 120 m nad okolím (poloměr 350 m) a hledá cíle do 1,5 km" : "Bojový dron vzlétl – krouží nad tebou a útočí kanónem a raketami na nepřítele")
                : (kind == 0 ? "Pozorovací dron přistál" : "Bojový dron přistál"));
    }
    private boolean isSpotted(Object o) { return o instanceof Unit ? ((Unit) o).spotted : o instanceof Threat && ((Threat) o).spotted; }
    private void stepUavs(double dt) {
        if (uavs.isEmpty()) return;
        double[] q = prey();
        for (Uav a : uavs) {
            double ce = q[0], cn = q[1], R = a.kind == 0 ? 350 : 140, alt = a.kind == 0 ? 120 : 60, v = a.kind == 0 ? 24 : 32;
            double wantE, wantN, wantU;
            if (a.kind == 1 && a.tgt != null && !tgtAlive(a.tgt)) a.tgt = null;
            if (a.kind == 1 && a.tgt == null) {                                     // bojový: nejbližší nepřítel (pozorovací dron prodlužuje dosah na 3 km)
                double bd = 1e18;
                for (Unit t : units) { if (t.dead) continue; double dd = Math.hypot(t.e - ce, t.n - cn); if (dd < (t.spotted ? 3000 : 1500) && dd < bd) { bd = dd; a.tgt = t; } }
                for (Threat t : threats) { if (t.kind == K_CRUISE) continue; double dd = Math.hypot(t.e - ce, t.n - cn); if (dd < (t.spotted ? 3000 : 1200) && dd < bd && t.u - ground(t.e, t.n) < 400) { bd = dd; a.tgt = t; } }
            }
            if (a.kind == 1 && a.tgt != null) {
                double[] tp = tgtPos(a.tgt);
                double dx = tp[0] - a.e, dy = tp[1] - a.n, hd = Math.hypot(dx, dy), dz = tp[2] - a.u, dd = Math.sqrt(hd * hd + dz * dz);
                a.breakT -= dt;
                if (a.breakT > 0) { wantE = a.e + Math.sin((a.yaw) * D2R) * 200; wantN = a.n + Math.cos(a.yaw * D2R) * 200; wantU = ground(a.e, a.n) + alt; }   // odlet po náletu
                else {
                    wantE = tp[0]; wantN = tp[1]; wantU = Math.max(ground(a.e, a.n) + 25, tp[2] + Math.min(alt, hd * 0.12)); v = 40;
                    double ax = dx, ay = dy, az = dz;
                    if (dd < 700 && (dx * Math.sin(a.yaw * D2R) + dy * Math.cos(a.yaw * D2R)) / Math.max(1, hd) > 0.94) {   // na cíli: palba
                        double tgo = dd / 1000; ax += tp[3] * tgo; ay += tp[4] * tgo; az += tp[5] * tgo + 0.5 * G * tgo * tgo;
                        double al = Math.sqrt(ax * ax + ay * ay + az * az);
                        a.fireT -= dt;
                        while (a.fireT <= 0) {
                            a.fireT += 0.1;
                            Shot s = new Shot(); s.gun = true; s.dmg = 60; s.e = a.e; s.n = a.n; s.u = a.u - 0.2; double sp = 0.4 * D2R * 1000;
                            s.ve = ax / al * 1000 + rnd.nextGaussian() * sp; s.vn = ay / al * 1000 + rnd.nextGaussian() * sp; s.vu = az / al * 1000 + rnd.nextGaussian() * sp;
                            shots.add(s);
                        }
                        a.rktT -= dt;
                        if (a.rktT <= 0 && a.tgt instanceof Unit && ((Unit) a.tgt).kind != U_SOLDIER) {     // na techniku raketa
                            a.rktT = 3;
                            Shot s = new Shot(); s.e = a.e; s.n = a.n; s.u = a.u - 0.3; s.v0 = 60; s.ve = ax / al * 60; s.vn = ay / al * 60; s.vu = az / al * 60;
                            shots.add(s); if (audio != null) audio.bang++;
                        }
                    } else a.fireT = 0;
                    if (dd < 120) { a.breakT = 5; }                                  // přelet nad cílem a nový nálet
                }
            } else {                                                                 // kroužení nad chráněným
                a.ph += v / R * dt;
                wantE = ce + Math.cos(a.ph) * R; wantN = cn + Math.sin(a.ph) * R; wantU = ground(ce, cn) + alt;
            }
            double want = Math.atan2(wantE - a.e, wantN - a.n) / D2R, dh = ((want - a.yaw + 540) % 360) - 180, rate = clamp(dh * 1.5, -40, 40);
            a.yaw = (a.yaw + rate * dt + 360) % 360; a.roll = clamp(rate * 0.9, -40, 40);
            a.e += Math.sin(a.yaw * D2R) * v * dt; a.n += Math.cos(a.yaw * D2R) * v * dt;
            a.u += clamp(wantU - a.u, -6 * dt, 5 * dt); a.u = Math.max(a.u, ground(a.e, a.n) + 15);
            if (a.kind == 0) {                                                       // pozorování: senzory do 1,5 km
                a.scanT -= dt;
                if (a.scanT <= 0) {
                    a.scanT = 1;
                    int ns = 0, nv = 0, na = 0;
                    for (Unit t : units) { if (t.dead || t.spotted) continue; if (Math.hypot(t.e - a.e, t.n - a.n) < 1500 && los(a.e, a.n, a.u, t.e, t.n, t.u + 1)) { t.spotted = true; if (t.kind == U_SOLDIER) ns++; else nv++; } }
                    for (Threat t : threats) { if (t.spotted) continue; if (Math.sqrt((t.e - a.e) * (t.e - a.e) + (t.n - a.n) * (t.n - a.n) + (t.u - a.u) * (t.u - a.u)) < 2500) { t.spotted = true; na++; } }
                    if (ns + nv + na > 0) { spotted += ns + nv + na; msg("Pozorovací dron: nové cíle – " + (ns > 0 ? ns + "× pěchota " : "") + (nv > 0 ? nv + "× technika " : "") + (na > 0 ? na + "× ve vzduchu" : "")); if (audio != null) audio.bang++; }
                }
            }
        }
    }
    private void drawUavs(Canvas c) {
        double[] l = sunVec();
        for (Uav a : uavs) {
            Model3D.draw(c, p, pth, projector, cx, cy, cz, a.kind == 0 ? Model3D.M_UAV : Model3D.M_UAV_ARMED, a.e, a.n, a.u, a.yaw, 0, a.roll, 1, l[0], l[1], l[2]);
            double dd = Math.sqrt((a.e - cx) * (a.e - cx) + (a.n - cy) * (a.n - cy) + (a.u - cz) * (a.u - cz));
            if (dd > 60 && proj(a.e, a.n, a.u, pt)) {
                p.setStyle(Paint.Style.FILL); p.setColor(a.kind == 0 ? 0xFF80DEEA : 0xFF81C784); c.drawCircle(pt[0], pt[1], 3 * d, p);
                txt.setTextSize(10 * d); c.drawText(a.kind == 0 ? "pozorovací" : "bojový", pt[0] + 5 * d, pt[1] - 4 * d, txt);
            }
        }
    }
    /** Kamera pozorovacího dronu: z dronu na nejbližší nalezený cíl, jinak šikmo dolů ve směru letu. */
    private boolean reconCamera() {
        if (!reconCam) return false;
        Uav a = null; for (Uav q : uavs) if (q.kind == 0) a = q;
        if (a == null) { reconCam = false; return false; }
        cx = a.e; cy = a.n; cz = a.u - 0.3;
        Object best = null; double bd = 1e18;
        for (Unit t : units) if (!t.dead && t.spotted) { double dd = Math.hypot(t.e - a.e, t.n - a.n); if (dd < bd) { bd = dd; best = t; } }
        if (best != null) { double[] tp = tgtPos(best); lookAt(tp[0], tp[1], tp[2]); }
        else lookAt(a.e + Math.sin(a.yaw * D2R) * 150, a.n + Math.cos(a.yaw * D2R) * 150, ground(a.e, a.n));
        return true;
    }

    // ============================================================ zbraně operátora: puška, Javelin, PVO z ramene (neomezeně)
    private int figBurst; private double figBurstT;
    /** w: 0 puška (dávka 5 ran), 1 Javelin (na techniku / pěchotu, útok shora), 2 PVO (naváděná raketa na vzdušný cíl). */
    public void figFire(int w) {
        if (!fig) { msg("Operátor tu není – je u dronu, robota, RC auta a RC modelů"); return; }
        if (!figCtl) {                                                           // neřídíš ho: otočí se k nejbližšímu vhodnému cíli sám
            double[] tp = null; double bd = 1e18;
            if (w == 2) { for (Threat t : threats) { double dd = Math.hypot(t.e - figE, t.n - figN); if (dd < 6000 && dd < bd) { bd = dd; tp = new double[] { t.e, t.n }; } } }
            else for (Unit t : units) { if (t.dead || w == 0 && t.kind != U_SOLDIER && bd < 1e17) continue; double dd = Math.hypot(t.e - figE, t.n - figN) - (w == 1 && t.kind != U_SOLDIER ? 1000 : 0); if (dd < bd && dd < (w == 0 ? 500 : 2500)) { bd = dd; tp = new double[] { t.e, t.n }; } }
            if (tp == null && w == 0) for (Threat t : threats) { double dd = Math.hypot(t.e - figE, t.n - figN); if (dd < 400 && dd < bd) { bd = dd; tp = new double[] { t.e, t.n }; } }
            if (tp != null) figYaw = (Math.atan2(tp[0] - figE, tp[1] - figN) / D2R + 360) % 360;
        }
        figWpn = w == 0 ? 1 : 2; figWpnT = 3;
        if (w == 0) { figBurst += 5; return; }
        double se = figE + Math.sin(figYaw * D2R) * 0.3, sn = figN + Math.cos(figYaw * D2R) * 0.3, su = figU + 1.65;
        if (w == 1) {
            Unit best = null; double bd = 2500, bs = -1;
            for (Unit t : units) {
                if (t.dead) continue;
                double dx = t.e - figE, dy = t.n - figN, dd = Math.hypot(dx, dy);
                if (dd < 30 || dd > bd + 400) continue;
                double cs = (dx * Math.sin(figYaw * D2R) + dy * Math.cos(figYaw * D2R)) / dd;
                if (cs < 0.8) continue;                                              // zaměřovač ±37°
                double score = (t.kind == U_SOLDIER ? 0 : 1000) - dd;                // přednost technika
                if (score > bs) { bs = score; best = t; bd = dd; }
            }
            if (best == null) { msg("Javelin: žádný cíl v zaměřovači (pozemní jednotka 30–2500 m před tebou)"); return; }
            Shot s = new Shot(); s.jav = true; s.ut = best; s.ue = best.e; s.un = best.n; s.uu = best.u;
            s.e = se; s.n = sn; s.u = su; double c0 = Math.cos(35 * D2R);
            s.ve = Math.sin(figYaw * D2R) * 25 * c0; s.vn = Math.cos(figYaw * D2R) * 25 * c0; s.vu = 25 * Math.sin(35 * D2R); s.v0 = 25;
            shots.add(s); if (audio != null) audio.bang++;
            msg(String.format(Locale.US, "Javelin odpálen na %s %.0f m (útok shora)", best.kind == U_TANK ? "tank" : best.kind == U_APC ? "BVP" : "pěchotu", bd));
            return;
        }
        Threat best = null; double bd = 6000;
        for (Threat t : threats) {
            double dx = t.e - figE, dy = t.n - figN, dz = t.u - su, dd = Math.sqrt(dx * dx + dy * dy + dz * dz), hd = Math.hypot(dx, dy);
            if (dd > bd || hd < 1) continue;
            if ((dx * Math.sin(figYaw * D2R) + dy * Math.cos(figYaw * D2R)) / hd < 0.6) continue;   // zaměřovač ±53° (výška libovolná)
            best = t; bd = dd;
        }
        if (best == null) { msg(threats.isEmpty() ? "PVO: ve vzduchu nic není" : "PVO: žádný vzdušný cíl před tebou (do 6 km) – otoč se k němu"); return; }
        double dx = best.e - se, dy = best.n - sn, dz = best.u - su, dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
        Shot s = new Shot(); s.guided = true; s.manpad = true; s.tgt = best;
        s.e = se; s.n = sn; s.u = su; s.v0 = 60; s.ve = dx / dd * 60; s.vn = dy / dd * 60; s.vu = dz / dd * 60;
        shots.add(s); if (audio != null) audio.bang++;
        msg(String.format(Locale.US, "PVO raketa na %s %.1f km", best.name4(), dd / 1000));
    }
    /** Jedna rána z pušky: 900 m/s, míří na nejbližší cíl v ±30° (pěchota, technika, dron), jinak rovně. */
    private void figRound() {
        double se = figE + Math.sin(figYaw * D2R) * 0.45, sn = figN + Math.cos(figYaw * D2R) * 0.45, su = figU + 1.45, v = 900;
        double ax = Math.sin(figYaw * D2R), ay = Math.cos(figYaw * D2R), az = 0, bd = 500;
        for (Unit t : units) {
            if (t.dead) continue;
            double dx = t.e - se, dy = t.n - sn, dz = t.u + (t.kind == U_SOLDIER ? 1.0 : 1.3) - su, hd = Math.hypot(dx, dy), dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (dd > bd || hd < 1 || (dx * Math.sin(figYaw * D2R) + dy * Math.cos(figYaw * D2R)) / hd < 0.87) continue;
            ax = dx / dd; ay = dy / dd; az = dz / dd; bd = dd;
        }
        for (Threat t : threats) {
            double dx = t.e - se, dy = t.n - sn, dz = t.u - su, hd = Math.hypot(dx, dy), dd = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (dd > Math.min(bd, 400) || hd < 1 || (dx * Math.sin(figYaw * D2R) + dy * Math.cos(figYaw * D2R)) / hd < 0.87) continue;
            ax = dx / dd; ay = dy / dd; az = dz / dd; bd = dd;
        }
        Shot s = new Shot(); s.gun = true; s.dmg = 35; s.e = se; s.n = sn; s.u = su;
        double sp = 0.35 * D2R * v;
        s.ve = ax * v + rnd.nextGaussian() * sp; s.vn = ay * v + rnd.nextGaussian() * sp; s.vu = az * v + rnd.nextGaussian() * sp;
        shots.add(s);
        if (audio != null && figBurst % 2 == 0) audio.bang++;
    }
    /** Javelin: měkký start, stoupání, pak střemhlav na cíl shora (290 m/s, zatáčí 60 °/s). */
    private void steerJav(Shot s, double dt) {
        if (s.ut != null && !s.ut.dead) { s.ue = s.ut.e; s.un = s.ut.n; s.uu = s.ut.u; }
        double v = Math.sqrt(s.ve * s.ve + s.vn * s.vn + s.vu * s.vu);
        if (s.t < 0.35) { s.vu -= G * dt; return; }                             // vyhození z tubusu, pak motor
        double vt = Math.min(290, v + 180 * dt);
        double dx = s.ue - s.e, dy = s.un - s.n, hd = Math.hypot(dx, dy), top = Math.min(150, Math.max(40, hd * 0.25));
        double az = hd > (s.u - s.uu) * 1.1 ? s.uu + top - s.u : s.uu + 1.2 - s.u;   // nejdřív nad cíl, pak dolů
        double ax = dx, ay = dy, al = Math.sqrt(ax * ax + ay * ay + az * az);
        if (al < 1e-6 || v < 1) return;
        ax /= al; ay /= al; az /= al;
        double ux = s.ve / v, uy = s.vn / v, uz = s.vu / v, ang = Math.acos(clamp(ux * ax + uy * ay + uz * az, -1, 1)), mx = 60 * D2R * dt;
        if (ang > 1e-6) { double k = Math.min(1, mx / ang); ux += (ax - ux) * k; uy += (ay - uy) * k; uz += (az - uz) * k; double ul = Math.sqrt(ux * ux + uy * uy + uz * uz); ux /= ul; uy /= ul; uz /= ul; }
        s.ve = ux * vt; s.vn = uy * vt; s.vu = uz * vt;
    }

    // ============================================================ virtuální modul: simulace běží i pod panelem operátora
    /** Krok simulace, když není vidět (nahoře je panel operátora): fyzika a virtuální robot běží dál. */
    public void tickHidden() {
        long now = SystemClock.uptimeMillis();
        if (now - lastT < 15) return;
        double dt = lastT == 0 ? 0.016 : Math.min(0.1, (now - lastT) / 1000.0);
        lastT = now;
        int sub = (int) Math.ceil(dt / 0.02);
        for (int i = 0; i < sub; i++) step(dt / sub);
    }
    private Bitmap camBmp; private Canvas camCv;
    public String camErr;
    /** Snímek kamery modulu na robotu (telefon vpředu, 0,3 m nad zemí, ve směru jízdy) jako JPEG – video pro panel operátora. */
    public byte[] robotCam(int w, int h, int q) {
        if (camBmp == null || camBmp.getWidth() != w || camBmp.getHeight() != h) { camBmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888); camCv = new Canvas(camBmp); }
        int W0 = W, H0 = H; double x0 = cx, y0 = cy, z0 = cz, a0 = cyaw, p0 = cpitch, r0 = croll; GlTerrain g0 = gl;
        try {
            W = w; H = h; cx = e + Math.sin(yaw * D2R) * 0.14; cy = n + Math.cos(yaw * D2R) * 0.14; cz = u + 0.30;
            cyaw = yaw; cpitch = -4; croll = 0; gl = null; hideVeh = true;
            setupCam();
            sky(camCv); zbReset(); drawGround(camCv); drawScene(camCv);
            camErr = null;
        } catch (Throwable t) {
            camErr = t.getClass().getSimpleName() + ": " + t.getMessage();
            camCv.drawColor(0xFF101418);
        } finally {
            W = W0; H = H0; cx = x0; cy = y0; cz = z0; cyaw = a0; cpitch = p0; croll = r0; gl = g0; hideVeh = false; setupCam();
        }
        java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream(32768);
        camBmp.compress(Bitmap.CompressFormat.JPEG, q, bo);
        return bo.toByteArray();
    }
    /** Stav robota pro virtuální modul: {e, n, u, yaw, pitch, roll, spd, lat, lon}. */
    public double[] vehState() { return new double[] { e, n, u, yaw, pitch, roll, spd, lat(n), lon(e) }; }

    // ============================================================ virtuální robot: skutečný SLAM (SlamCore) a navigace (NavCore) modulu, simulovaný lidar a podvozek
    /** Plně virtuální robot jako ve skutečnosti: LiDAR Bridge (sken 360° 5 Hz) -> SLAM modulu -> NavCore -> povel drive(x, y) -> podvozek. */
    public final class VRobot {
        public final cz.maros.phonemodule.SlamCore slam = new cz.maros.phonemodule.SlamCore();
        public final cz.maros.phonemodule.NavCore core = new cz.maros.phonemodule.NavCore();
        final cz.maros.phonemodule.NavCore.MapSource map = new cz.maros.phonemodule.NavCore.MapSource() {
            public double[] boundsM() { return slam.boundsM(); }
            public byte[] sample(double x0, double y0, double cs, int w, int h) { return slam.sample(x0, y0, cs, w, h); }
        };
        public double e0, n0;                    // počátek SLAM ve světě (start)
        public boolean lidarOn = true, chassisOn = true, moduleOn = true;
        public String task = "stojí";
        public volatile float extX, extY; public volatile long extT;      // ruční povel z panelu operátora (POST /api/drive), platí 0,6 s
        public volatile boolean slamRun = true;
        public int bumps; long bumpAt;
        final int[] mm = new int[360]; final float[] of = new float[360], orr = new float[360];
        double scanT, v, w, odoF, odoR, odoTh, lastYaw = Double.NaN; boolean poseOk; long lastScanMs;
        final java.util.Random rnd = new java.util.Random(7);
        // zobrazení mapy (obnova 1× za s)
        float[] occX = new float[0], occY = new float[0], frX = new float[0], frY = new float[0]; int nOcc, nFr; long mapAt;
        VRobot(double e0, double n0) {
            this.e0 = e0; this.n0 = n0;
            slam.sigma = 0.20; slam.fastTurn = 60;                       // jako SlamEngine modulu
        }
        public double[] pose() { return new double[] { slam.px, slam.py, slam.pth }; }
        public void explore() { core.explore(); task = "automatické mapování (průzkum)"; }
        public void goTo(double we, double wn) { core.goTo(we - e0, wn - n0); task = "na bod"; }
        public void route(java.util.List<double[]> world, boolean loop) {
            java.util.List<double[]> l = new java.util.ArrayList<double[]>();
            for (double[] q : world) l.add(new double[] { q[0] - e0, q[1] - n0 });
            core.follow(l, loop); task = loop ? "hlídka" : "trasa přes body";
        }
        public void home() { core.goTo(slam.homeX, slam.homeY); task = "domů"; }
        public void stop(String why) { core.stop(why); task = "stojí"; }
        public double vNow() { return v; }
        public double wNow() { return w; }
        public long lastScan() { return lastScanMs; }
        public int[] scan() { return mm; }
        public void slamReset() { core.stop("nová mapa"); slam.reset(); task = "stojí"; }
    }
    public volatile VRobot vr;

    /** Spustí virtuálního robota na aktuálním místě (SLAM začíná zde, sever nahoře jako kompas). */
    public double[] world(double la, double lo) { return en(la, lo); }
    public VRobot vrStart(boolean lidar, boolean module, boolean chassis) {
        VRobot r = new VRobot(e, n); r.lidarOn = lidar; r.moduleOn = module; r.chassisOn = chassis; vr = r; return r;
    }

    /** Společný svět lidaru i kolize virtuálního robota: mřížka patra domu (0,1 m) + křídla dveří, v souřadnicích modelu.
     *  Lidar i podvozek vidí přesně totéž – robot nenarazí do ničeho, co lidar neviděl. */
    private final class VrWorld {
        Props.Prop q; double oe, on; boolean[] b; int gw, gh; double gx0, gy0, res;
        final java.util.List<double[]> leaves = new java.util.ArrayList<double[]>();
        double[] m(double ee, double nn) { return q.fromEN(ee - oe, nn - on); }
        boolean occ(double x, double y) {
            int ix = (int) Math.floor((x - gx0) / res), iy = (int) Math.floor((y - gy0) / res);
            if (ix >= 0 && iy >= 0 && ix < gw && iy < gh && b[iy * gw + ix]) return true;
            for (double[] lf : leaves) if (segDist(x, y, lf) < 0.025) return true;     // křídlo dveří ~5 cm
            return false;
        }
    }
    private static double segDist(double x, double y, double[] s) {
        double dx = s[2] - s[0], dy = s[3] - s[1], l2 = dx * dx + dy * dy;
        double t = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, ((x - s[0]) * dx + (y - s[1]) * dy) / l2));
        return Math.hypot(x - s[0] - t * dx, y - s[1] - t * dy);
    }
    private VrWorld vrWorld() {
        Object[] ip = inProp(e, n, u + 0.3);
        Object[] pn = ip != null ? ip : propNear(e, n, 6);
        if (pn == null) return null;
        VrWorld w = new VrWorld();
        Props.Prop q = w.q = (Props.Prop) pn[0];
        double[] o = en(q.lat, q.lon); w.oe = o[0]; w.on = o[1];
        double base = ground(o[0], o[1]) + q.alt - q.zGround();
        int st = q.storeyAt(u - base + 0.2);
        Object[] g = q.grid(st); if (g == null) return null;
        w.b = (boolean[]) g[0]; double[] mt = (double[]) g[1];
        w.gw = (int) mt[0]; w.gh = (int) mt[1]; w.gx0 = mt[2]; w.gy0 = mt[3]; w.res = mt[4];
        if (q.doors != null) for (PropDoors.Door d : q.doors.doors) {
            double fz = q.model.storeys.isEmpty() ? 0 : q.model.storeys.get(Math.max(0, Math.min(q.model.storeys.size() - 1, st))).z;
            if (fz + 0.3 < d.z0 - 0.4 || fz + 0.3 > d.z1) continue;
            double[] h = d.hinge(); double ang = (d.alongX ? 0 : Math.PI / 2) + (d.hingeEnd == 0 ? 0 : Math.PI) + d.rot();
            w.leaves.add(new double[] { h[0], h[1], h[0] + Math.cos(ang) * d.width(), h[1] + Math.sin(ang) * d.width() });
        }
        return w;
    }
    private VrWorld vw; private long vwAt;

    /** Lidar: paprsky po 1° (0 = vpřed, po směru hodin) proti mřížce překážek domu a křídlům dveří; dosah 8 m, šum 1 cm. */
    private void vrScan(VRobot r) {
        java.util.Arrays.fill(r.mm, 0);
        VrWorld w = vw; if (w == null) return;
        double[] mr = w.m(e, n);
        for (int i = 0; i < 360; i++) {
            double az = (yaw + i) * D2R; double[] dm = w.q.fromEN(Math.sin(az), Math.cos(az));
            double hit = Double.NaN;
            for (double t = 0.05; t < 8.0; t += 0.02) {
                double x = mr[0] + dm[0] * t, y = mr[1] + dm[1] * t;
                int ix = (int) Math.floor((x - w.gx0) / w.res), iy = (int) Math.floor((y - w.gy0) / w.res);
                if (ix < 0 || iy < 0 || ix >= w.gw || iy >= w.gh) break;
                if (w.b[iy * w.gw + ix]) { hit = t; break; }
            }
            for (double[] lf : w.leaves) {                                        // průsečík paprsku s křídlem
                double sx = lf[2] - lf[0], sy = lf[3] - lf[1], den = dm[0] * sy - dm[1] * sx;
                if (Math.abs(den) < 1e-9) continue;
                double ax = lf[0] - mr[0], ay = lf[1] - mr[1], tt = (ax * sy - ay * sx) / den, uu = (ax * dm[1] - ay * dm[0]) / den;
                if (tt > 0.05 && uu >= 0 && uu <= 1 && (Double.isNaN(hit) || tt < hit)) hit = Math.max(0.05, tt - 0.025);
            }
            if (!Double.isNaN(hit) && hit < 8.0) r.mm[i] = (int) Math.round(hit * 1000 + r.rnd.nextGaussian() * 10);
        }
    }

    /** Je místo pro podvozek (kruh o poloměru rad) volné? Stejný svět jako lidar; mimo dům budovy. */
    private boolean vrFree(double x, double y, double rad) {
        VrWorld w = vw;
        for (int k = 0; k < 9; k++) {
            double a = k * Math.PI / 4, rr = k == 8 ? 0 : rad, px = x + rr * Math.cos(a), py = y + rr * Math.sin(a);
            if (w != null) { double[] m = w.m(px, py); if (w.occ(m[0], m[1])) return false; }
            else if (hitsBuilding(px, py, u + 0.05, u + 0.4, 0.05)) return false;
        }
        return true;
    }

    /** Krok virtuálního robota (místo ruční jízdy): sken 5 Hz -> SLAM -> NavCore, povel do podvozku, kinematika s kolizí. */
    private boolean vrStep(double dt) {
        VRobot r = vr;
        if (r == null || mode != ROBOT) return false;
        boolean sticks = Math.abs(lx) + Math.abs(ly) + Math.abs(rx) + Math.abs(ry) > 0.25;
        boolean ext = SystemClock.uptimeMillis() - r.extT < 600 && Math.abs(r.extX) + Math.abs(r.extY) > 0.02;
        if ((sticks || ext) && r.core.mode != NavCore.IDLE) { r.stop("ukončeno ručním řízením"); r.task = "ruční řízení"; }
        if (r.core.mode == NavCore.IDLE && r.v == 0 && r.w == 0) { r.task = r.core.success ? "hotovo" : r.task.startsWith("hotovo") ? r.task : "stojí"; }
        long now = SystemClock.uptimeMillis();
        if (now - vwAt > 250 || vw == null) { vw = vrWorld(); vwAt = now; }      // svět (patro, poloha dveří) 4× za s
        r.scanT += dt;
        if (r.scanT >= 0.2) {                                                    // LiDAR Bridge: sken 5×/s
            double sdt = r.scanT; r.scanT = 0;
            if (r.lidarOn) vrScan(r); else java.util.Arrays.fill(r.mm, 0);
            double gyro = Double.isNaN(r.lastYaw) ? Double.NaN : ((yaw - r.lastYaw + 540) % 360 - 180) * 1.02 + r.rnd.nextGaussian() * 0.15;
            r.lastYaw = yaw;
            double comp = r.chassisOn ? yaw + r.rnd.nextGaussian() * 1.5 : Double.NaN;       // kompas podvozku (kalibrovaný na sever z mapy) + šum
            double[] odo = r.chassisOn ? new double[] { r.odoF * 1.01, r.odoR, r.odoTh } : null; // enkodéry + IMU
            r.odoF = r.odoR = r.odoTh = 0;
            if (r.slamRun) r.poseOk = r.slam.process(r.mm, comp, gyro, sdt, odo);
            r.lastScanMs = now;
            if (r.moduleOn) {                                                     // navigace v modulu (telefon) – stejně jako Navigator
                int nObs = 0;
                for (int i = 0; i < 360; i++) { int v = r.mm[i]; if (v < 60 || v > 12000) continue; double a = Math.toRadians(i); r.of[nObs] = (float) (v / 1000.0 * Math.cos(a)); r.orr[nObs] = (float) (v / 1000.0 * Math.sin(a)); nObs++; }
                r.core.step(now, r.map, r.pose(), r.poseOk, r.of, r.orr, r.lidarOn ? nObs : 0);
            }
        }
        float[] cmd = r.moduleOn ? r.core.control(now, r.slam.pth, Double.NaN) : new float[] { 0, 0 };
        if (r.core.mode == NavCore.IDLE) {                                       // ruční řízení: páčky simulace, nebo joystick panelu operátora
            if (ext) cmd = new float[] { r.extX, r.extY };
            else if (sticks) cmd = new float[] { (float) clamp(rx + lx, -1, 1), (float) clamp(ly != 0 ? ly : -ry, -1, 1) };
            else cmd = new float[] { 0, 0 };
        }
        // podvozek: povel x = zatáčení (+ vpravo), y = plyn; 1.0 = 0,5 m/s a 120 °/s, zpoždění 0,15 s
        double vT = r.chassisOn ? cmd[1] * 0.5 : 0, wT = r.chassisOn ? cmd[0] * 120 : 0, a = 1 - Math.exp(-dt / 0.15);
        r.v += (vT - r.v) * a; r.w += (wT - r.w) * a;
        if (Math.abs(r.v) < 1e-3) r.v = 0; if (Math.abs(r.w) < 0.05) r.w = 0;
        double dyaw = r.w * dt, ne = e + r.v * dt * Math.sin(yaw * D2R), nn = n + r.v * dt * Math.cos(yaw * D2R);
        // tělo robota = poloměr navigace (NavCore.radius): navigace i kolize počítají se stejným robotem
        double rad = r.core.radius;
        if (r.v == 0 || vrFree(ne, nn, rad)) { e = ne; n = nn; r.odoF += r.v * dt; }
        else {                                                                    // náraz: sklouznout podél stěny (jen jedna složka), jinak stát
            double se = e + (ne - e), sn = n + (nn - n);
            if (vrFree(se, n, rad)) { r.odoF += Math.abs(ne - e) * Math.signum(r.v); e = se; }
            else if (vrFree(e, sn, rad)) { r.odoF += Math.abs(nn - n) * Math.signum(r.v); n = sn; }
            else { r.v = 0; }
            if (now - r.bumpAt > 1500) { r.bumps++; r.bumpAt = now; msg("Robot se dotkl překážky (náraz " + r.bumps + ")"); }
        }
        yaw = (yaw + dyaw + 360) % 360; r.odoTh += dyaw;
        u = floorAt(e, n, u + 0.3); spd = Math.abs(r.v); pitch = roll = 0; onGround = true;
        return true;
    }

    /** SLAM mapa (stěny červeně, volno zeleně), trasa podle SLAM, plánovaná trasa, cíl, hranice průzkumu, odhad polohy. */
    private void drawVR(Canvas c) {
        VRobot r = vr; if (r == null || mode != ROBOT) return;
        long now = SystemClock.uptimeMillis();
        if (now - r.mapAt > 1000) {
            r.mapAt = now;
            double[] bm = r.slam.boundsM();
            if (bm != null) {
                double cs = 0.1; int w = (int) Math.ceil((bm[2] - bm[0]) / cs), h = (int) Math.ceil((bm[3] - bm[1]) / cs);
                if (w > 0 && h > 0 && w * h < 400000) {
                    byte[] g = r.slam.sample(bm[0], bm[1], cs, w, h);
                    int no = 0, nf = 0; for (byte bb : g) { if (bb == 2) no++; else if (bb == 1) nf++; }
                    float[] ox = new float[no], oy = new float[no], fx = new float[(nf + 3) / 4], fy = new float[(nf + 3) / 4]; int io = 0, iff = 0, kf = 0;
                    for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) { byte bb = g[j * w + i];
                        if (bb == 2) { ox[io] = (float) (bm[0] + (i + 0.5) * cs); oy[io++] = (float) (bm[1] + (j + 0.5) * cs); }
                        else if (bb == 1 && (kf++ & 3) == 0 && iff < fx.length) { fx[iff] = (float) (bm[0] + (i + 0.5) * cs); fy[iff++] = (float) (bm[1] + (j + 0.5) * cs); } }
                    r.occX = ox; r.occY = oy; r.nOcc = io; r.frX = fx; r.frY = fy; r.nFr = iff;
                }
            }
        }
        float[] o = new float[3]; double fl = u;
        plPaint.setStyle(Paint.Style.FILL);
        float ps = Math.max(1.5f, 1.4f * d);
        plPaint.setColor(0x5566BB6A);
        for (int i = 0; i < r.nFr; i++) if (proj(r.e0 + r.frX[i], r.n0 + r.frY[i], fl + 0.02, o) && o[2] < 40) c.drawRect(o[0] - ps, o[1] - ps, o[0] + ps, o[1] + ps, plPaint);
        plPaint.setColor(0xFFFF5252);
        for (int i = 0; i < r.nOcc; i++) if (proj(r.e0 + r.occX[i], r.n0 + r.occY[i], fl + 0.25, o) && o[2] < 40) c.drawRect(o[0] - ps, o[1] - ps, o[0] + ps, o[1] + ps, plPaint);
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d);
        plPaint.setColor(0xFF40C4FF);                                            // ujetá trasa podle SLAM
        java.util.List<float[]> tr = r.slam.traj;
        float[] a = new float[3], b = new float[3];
        synchronized (r.slam) { for (int i = Math.max(1, tr.size() - 1500); i < tr.size(); i++) { float[] p0 = tr.get(i - 1), p1 = tr.get(i);
            if (proj(r.e0 + p0[0], r.n0 + p0[1], fl + 0.05, a) && proj(r.e0 + p1[0], r.n0 + p1[1], fl + 0.05, b)) c.drawLine(a[0], a[1], b[0], b[1], plPaint); } }
        plPaint.setColor(0xFFFFEB3B);                                            // plánovaná trasa NavCore
        java.util.List<double[]> pth2 = new java.util.ArrayList<double[]>(r.core.path);
        for (int i = 1; i < pth2.size(); i++) { double[] p0 = pth2.get(i - 1), p1 = pth2.get(i);
            if (proj(r.e0 + p0[0], r.n0 + p0[1], fl + 0.08, a) && proj(r.e0 + p1[0], r.n0 + p1[1], fl + 0.08, b)) c.drawLine(a[0], a[1], b[0], b[1], plPaint); }
        if (!pth2.isEmpty()) { double[] gl2 = pth2.get(pth2.size() - 1); if (proj(r.e0 + gl2[0], r.n0 + gl2[1], fl + 0.3, a)) { plPaint.setStyle(Paint.Style.STROKE); c.drawCircle(a[0], a[1], 9 * d, plPaint); c.drawLine(a[0] - 13 * d, a[1], a[0] + 13 * d, a[1], plPaint); c.drawLine(a[0], a[1] - 13 * d, a[0], a[1] + 13 * d, plPaint); } }
        plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFFE040FB);       // hranice průzkumu
        for (double[] f : new java.util.ArrayList<double[]>(r.core.frontiers)) if (proj(r.e0 + f[0], r.n0 + f[1], fl + 0.1, a)) c.drawCircle(a[0], a[1], 3 * d, plPaint);
        double sx = r.e0 + r.slam.px, sy = r.n0 + r.slam.py, st = r.slam.pth * D2R;    // odhad polohy SLAM (šipka)
        if (proj(sx, sy, fl + 0.35, a) && proj(sx + 0.4 * Math.sin(st), sy + 0.4 * Math.cos(st), fl + 0.35, b)) {
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(3 * d); plPaint.setColor(r.poseOk ? 0xFF00E676 : 0xFFFF9100); c.drawLine(a[0], a[1], b[0], b[1], plPaint); c.drawCircle(a[0], a[1], 5 * d, plPaint);
        }
        String head = String.format(Locale.US, "Virtuální robot · %s · NavCore: %s · SLAM %d/%d skenů · chyba polohy %.2f m",
            r.task, r.core.state, (int) r.slam.accepted, (int) r.slam.scans, Math.hypot(sx - e, sy - n));
        plPaint.setStyle(Paint.Style.FILL); plPaint.setTextSize(12.5f * d);
        float tw = plPaint.measureText(head);
        plPaint.setColor(0xAA000000); c.drawRect(4 * d, 84 * d, tw + 16 * d, 104 * d, plPaint);
        plPaint.setColor(0xFFFFFFFF); c.drawText(head, 10 * d, 99 * d, plPaint);
        postInvalidateDelayed(100);
    }

    /** Level 1 krok 2: reálná poloha RTK base (z robota) jako plovoucí bod + šipka od pevného slotu base + odchylka [m]. */
    private void drawBaseLink(Canvas c) {
        double[] b = basePos; if (b == null) return;
        MissionSlots.Slot s = slots().get(MissionSlots.BASE); if (!s.valid) return;
        double[] ws = en(s.lat, s.lon); double se = ws[0], sn = ws[1], sg = ground(se, sn);
        double[] wr = en(b[0], b[1]); double re = wr[0], rn = wr[1], rg = ground(re, rn);
        float[] oS = new float[3], oR = new float[3];
        boolean okS = proj(se, sn, sg + Math.max(0.1, s.heightM), oS);
        boolean okR = proj(re, rn, rg + 1.8, oR);          // plovoucí bod nad reálnou base
        double off = Math.hypot(re - se, rn - sn);
        if (okS && okR) {
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(0xFFFFC107);
            c.drawLine(oS[0], oS[1], oR[0], oR[1], plPaint);
            double ang = Math.atan2(oR[1] - oS[1], oR[0] - oS[0]); float ah = 11 * d;
            c.drawLine(oR[0], oR[1], (float) (oR[0] - ah * Math.cos(ang - 0.4)), (float) (oR[1] - ah * Math.sin(ang - 0.4)), plPaint);
            c.drawLine(oR[0], oR[1], (float) (oR[0] - ah * Math.cos(ang + 0.4)), (float) (oR[1] - ah * Math.sin(ang + 0.4)), plPaint);
        }
        if (okR) {
            float r = 6 * d; Path dia = new Path();
            dia.moveTo(oR[0], oR[1] - r); dia.lineTo(oR[0] + r, oR[1]); dia.lineTo(oR[0], oR[1] + r); dia.lineTo(oR[0] - r, oR[1]); dia.close();
            plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFFFFEB3B); c.drawPath(dia, plPaint);
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setColor(0xFF000000); plPaint.setStrokeWidth(1.5f * d); c.drawPath(dia, plPaint);
            plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFFFFFFFF); plPaint.setTextSize(12 * d);
            c.drawText(String.format(java.util.Locale.US, "RTK base reál · Δ %.2f m", off), oR[0] + 9 * d, oR[1] - 6 * d, plPaint);
        }
    }

    /** Úsečka obtažená po terénu: navzorkuje body na zemi (+hAbove) a spojí je – paprsky protnou podlahu/terén. */
    private void drapeSeg(Canvas c, double e1, double n1, double e2, double n2, double hAbove) {
        int k = 10; float[] o = new float[3]; float px = 0, py = 0; boolean have = false;
        for (int i = 0; i <= k; i++) {
            double t = (double) i / k, e = e1 + (e2 - e1) * t, n = n1 + (n2 - n1) * t;
            if (proj(e, n, ground(e, n) + hAbove, o)) {
                if (have) c.drawLine(px, py, o[0], o[1], plPaint);
                px = o[0]; py = o[1]; have = true;
            } else have = false;
        }
    }
    /** Úsečka mezi dvěma 3D body (svislá rovina nivelace). */
    private void line3(Canvas c, double e1, double n1, double u1, double e2, double n2, double u2) {
        float[] a = new float[3], b = new float[3];
        if (proj(e1, n1, u1, a) && proj(e2, n2, u2, b)) c.drawLine(a[0], a[1], b[0], b[1], plPaint);
    }

    /** Kvádr L×W×H [m] se středem (e0,n0), spodkem ve výšce baseU, natočený o hd [rad]; horní stěna vyplněna, hrany obtaženy. */
    private boolean drawBox(Canvas c, double e0, double n0, double baseU, double L, double W, double H, double hd, int topCol, int outline) {
        double aE = Math.sin(hd), aN = Math.cos(hd), pE = Math.cos(hd), pN = -Math.sin(hd);
        float[][] s = new float[8][2]; float[] o = new float[3];
        for (int sx = 0; sx < 2; sx++) for (int sy = 0; sy < 2; sy++) for (int sz = 0; sz < 2; sz++) {
            int i = sx * 4 + sy * 2 + sz;
            double dx = (sx == 0 ? -1 : 1) * L / 2, dy = (sy == 0 ? -1 : 1) * W / 2, dz = (sz == 0 ? 0 : H);
            if (!proj(e0 + aE * dx + pE * dy, n0 + aN * dx + pN * dy, baseU + dz, o)) return false;
            s[i][0] = o[0]; s[i][1] = o[1];
        }
        Path top = new Path(); top.moveTo(s[1][0], s[1][1]); top.lineTo(s[3][0], s[3][1]); top.lineTo(s[7][0], s[7][1]); top.lineTo(s[5][0], s[5][1]); top.close();
        plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(topCol); c.drawPath(top, plPaint);
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2 * d); plPaint.setColor(outline);
        int[][] E = { {0,1},{2,3},{4,5},{6,7},{0,2},{1,3},{4,6},{5,7},{0,4},{1,5},{2,6},{3,7} };
        for (int[] e : E) c.drawLine(s[e[0]][0], s[e[0]][1], s[e[1]][0], s[e[1]][1], plPaint);
        return true;
    }

    /** RTK základna: bílá krabička (jako od bot) s LED stavu RTK, volitelně na stativu výšky tripodH. */
    private void drawBaseStation(Canvas c, double e0, double n0, double groundU, double tripodH, double hd, int ledCol) {
        double baseU = groundU + Math.max(0, tripodH);
        if (tripodH > 0.05) {                                 // stativ: 3 nohy od země k spodku krabičky
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2 * d); plPaint.setColor(0xFFB0BEC5);
            for (int k = 0; k < 3; k++) { double a = k * 2 * Math.PI / 3; line3(c, e0 + 0.16 * Math.sin(a), n0 + 0.16 * Math.cos(a), groundU, e0, n0, baseU); }
        }
        drawBox(c, e0, n0, baseU, 0.30, 0.18, 0.12, hd, 0xFFECEFF1, 0xFF607D8B);   // bílá krabička 30×18×12 cm
        float[] o = new float[3];                             // LED na horní straně vpředu, barva = stav RTK
        double aE = Math.sin(hd), aN = Math.cos(hd);
        if (proj(e0 + aE * 0.10, n0 + aN * 0.10, baseU + 0.125, o)) { plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(ledCol); c.drawCircle(o[0], o[1], 3.5f * d, plPaint); }
    }

    /** Model vozidla na zemi (bod kalibrace / start mise): 0 robot, 1 RC auto, 2 letadlo, 3 vrtulník, 4 dron. Kvádr + šipka směru + specifika. */
    private void drawVehicle(Canvas c, double e0, double n0, double groundU, double hd, int type) {
        double aE = Math.sin(hd), aN = Math.cos(hd), pE = Math.cos(hd), pN = -Math.sin(hd);
        double bodyTop;
        switch (type) {
            case 1: drawBox(c, e0, n0, groundU, 0.30, 0.16, 0.10, hd, 0xFF455A64, 0xFFCFD8DC); bodyTop = 0.10; break;   // RC auto
            case 2: {                                                                                                  // letadlo: trup + křídla
                drawBox(c, e0, n0, groundU + 0.05, 0.55, 0.08, 0.08, hd, 0xFF546E7A, 0xFFCFD8DC); bodyTop = 0.13;
                plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(3 * d); plPaint.setColor(0xFFCFD8DC);
                line3(c, e0 + pE * 0.32, n0 + pN * 0.32, groundU + 0.09, e0 - pE * 0.32, n0 - pN * 0.32, groundU + 0.09);   // křídla
                line3(c, e0 - aE * 0.26 + pE * 0.12, n0 - aN * 0.26 + pN * 0.12, groundU + 0.09, e0 - aE * 0.26 - pE * 0.12, n0 - aN * 0.26 - pN * 0.12, groundU + 0.09); // ocas
                break;
            }
            case 3: {                                                                                                  // vrtulník: tělo + rotor + ocas
                drawBox(c, e0, n0, groundU, 0.32, 0.16, 0.16, hd, 0xFF455A64, 0xFFCFD8DC); bodyTop = 0.16;
                plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(0xFFCFD8DC);
                line3(c, e0 + aE * 0.28, n0 + aN * 0.28, groundU + 0.22, e0 - aE * 0.28, n0 - aN * 0.28, groundU + 0.22);   // hlavní rotor
                line3(c, e0 + pE * 0.28, n0 + pN * 0.28, groundU + 0.22, e0 - pE * 0.28, n0 - pN * 0.28, groundU + 0.22);
                line3(c, e0 - aE * 0.16, n0 - aN * 0.16, groundU + 0.10, e0 - aE * 0.40, n0 - aN * 0.40, groundU + 0.10);   // ocas
                break;
            }
            case 4: {                                                                                                  // dron: tělo + 4 ramena s rotory
                drawBox(c, e0, n0, groundU + 0.03, 0.16, 0.16, 0.06, hd, 0xFF37474F, 0xFFCFD8DC); bodyTop = 0.09;
                plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2 * d); plPaint.setColor(0xFFCFD8DC);
                double[] dx = { 0.18, 0.18, -0.18, -0.18 }, dy = { 0.18, -0.18, 0.18, -0.18 };
                float[] ctr = new float[3], arm = new float[3];
                for (int i = 0; i < 4; i++) {
                    double re = e0 + aE * dx[i] + pE * dy[i], rn = n0 + aN * dx[i] + pN * dy[i];
                    if (proj(e0, n0, groundU + 0.06, ctr) && proj(re, rn, groundU + 0.06, arm)) { c.drawLine(ctr[0], ctr[1], arm[0], arm[1], plPaint); c.drawCircle(arm[0], arm[1], 5 * d, plPaint); }
                }
                break;
            }
            default: drawBox(c, e0, n0, groundU, 0.38, 0.30, 0.14, hd, 0xFF455A64, 0xFFCFD8DC); bodyTop = 0.14; break;  // robot
        }
        float[] a = new float[3], b = new float[3];                                                                     // šipka směru
        if (proj(e0, n0, groundU + bodyTop, a) && proj(e0 + aE * 0.3, n0 + aN * 0.3, groundU + bodyTop, b)) {
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(3 * d); plPaint.setColor(0xFF66BB6A);
            c.drawLine(a[0], a[1], b[0], b[1], plPaint);
            double ang = Math.atan2(b[1] - a[1], b[0] - a[0]); float ah = 8 * d;
            c.drawLine(b[0], b[1], (float) (b[0] - ah * Math.cos(ang - 0.5)), (float) (b[1] - ah * Math.sin(ang - 0.5)), plPaint);
            c.drawLine(b[0], b[1], (float) (b[0] - ah * Math.cos(ang + 0.5)), (float) (b[1] - ah * Math.sin(ang + 0.5)), plPaint);
        }
    }

    private int rtkLedColor() {   // stav RTK base z robota: 2=fix zelená, >=0 oranžová, jinak červená; při umísťování oranžová
        double[] b = basePos; if (b == null || b.length < 5) return 0xFFFFB300;
        int st = (int) b[4]; return st >= 2 ? 0xFF00E676 : st >= 0 ? 0xFFFFB300 : 0xFFFF5252;
    }

}
