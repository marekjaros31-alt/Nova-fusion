package cz.maros.phonemodule.operator;

import cz.maros.phonemodule.compat.Look;
import cz.maros.phonemodule.MapStorage;
import cz.maros.phonemodule.ChassisSize;
import cz.maros.phonemodule.FlowFusion;
import cz.maros.phonemodule.Geofence;
import cz.maros.phonemodule.GpsRoute;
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
/** Základ 3D simulace: stav, terén, kamera, kreslení, vozidla na zemi, smyčka kroku. */
abstract class SimBase extends View implements TileCache.Listener {

    SimBase(Context c, double lat, double lon) {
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
        terrainOn = prefs.getBoolean("sim.terrain", true); airOn = prefs.getBoolean("sim.air", true); treesOn = prefs.getBoolean("sim.trees", true); autoTrees = prefs.getBoolean("sim.autoTrees", true); invPitch = prefs.getBoolean("sim.invPitch", false); prefetchOn = prefs.getBoolean("sim.prefetch", true); placeNamesOn = prefs.getBoolean("sim.placeNames", true); brnoOn = prefs.getBoolean("sim.brno3d", false);
        loadTrees(); loadCloudPlaces();
        mode = prefs.getInt("sim.mode", DRONE); view = prefs.getInt("sim.view", 0); target = prefs.getInt("sim.target", 0);
        if (mode < 0 || mode >= MODE_NAME.length) mode = DRONE;
        heli3D = prefs.getBoolean("sim.heli3d", false);
        if (mode == FPV) { fpv = true; mode = DRONE; }
        if (mode == RCPLANE) { setRcType(prefs.getInt("sim.rcPlane", RC_BIXLER)); mode = PLANE; }
        else if (mode == RCHELI) { setRcType(prefs.getInt("sim.rcHeli", RC_TREX450)); mode = HELI; }
        if (view < 0 || view >= VIEW_NAME.length) view = 0;
        if (airOn) air.setEnabled(true);
        transitOn = prefs.getBoolean("transit", true); transitSynth = prefs.getBoolean("sim.transitSynth", true);
        synthN = prefs.getInt("transit.synthN", 8);
        for (int i = 0; i < transit.show.length; i++) transit.show[i] = prefs.getBoolean("transit.t" + i, i != 3);
        transit.url = prefs.getString("transit.url", Transit.STREAMS[0]);
        if (transitOn) transit.setEnabled(true);
        txt.setColor(Color.WHITE); txt.setTextSize(12 * d); txt.setTypeface(Look.medium()); txt.setShadowLayer(2 * d, 0, 0, Color.BLACK);
        bg.setColor(0xAA000000);
        reset(false);
    }

    // ------------------------------------------------------------ vyšší vrstvy (SimFlight, SimPlace, SimRobot, SimCombat)
    abstract void stepDrone(double dt);
    abstract void stepHeli(double dt);
    abstract void stepGround(double dt, double vmax, double wheelbase, double maxSteer, double mu, double rad, boolean diff);
    abstract void stepPlane(double dt);
    abstract void rearm();
    abstract void stepShots(double dt);
    abstract void drawRaid(Canvas c);
    abstract String raidLine();
    abstract double floorAt(double pe, double pn);
    abstract void drawPlacement(Canvas c);
    abstract void doorTouch(MotionEvent ev, int a);
    public abstract void setRcType(int t);
    abstract boolean rcModel();
    public abstract double modelScale();
    public abstract String modeName();
    public abstract boolean remoteVeh();
    public abstract void handLaunch(double hdg);
    public abstract java.util.List<Props.Prop> props();
    abstract boolean followStep(double dt);
    public abstract void figPlace();
    abstract void stepFig(double dt, double sx, double sy, double sr);
    abstract void drawFig(Canvas c);
    abstract float d0();
    abstract boolean reconCamera();
    public abstract double[] world(double la, double lo);
    abstract boolean vrStep(double dt);
    abstract void drawVR(Canvas c);
    abstract void drawBaseLink(Canvas c);
    abstract void drapeSeg(Canvas c, double e1, double n1, double e2, double n2, double hAbove);
    abstract void line3(Canvas c, double e1, double n1, double u1, double e2, double n2, double u2);
    abstract boolean drawBox(Canvas c, double e0, double n0, double baseU, double L, double W, double H, double hd, int topCol, int outline);
    abstract void drawBaseStation(Canvas c, double e0, double n0, double groundU, double tripodH, double hd, int ledCol);
    abstract void drawVehicle(Canvas c, double e0, double n0, double groundU, double hd, int type);
    abstract int rtkLedColor();

    public static final int FREE = 0, DRONE = 1, ROBOT = 2, RC = 3, CAR = 4, PLANE = 5;
    /** Dalsi vozidla (za kamerovymi rezimy kvuli ulozenym cislum rezimu). */
    public static final int WALK = 11, BIKE = 12, MOTO = 13, JET = 14, HELI = 15;
    /** Poradi v nabidce: vozidla, pak kamery. */
    /** FPV dron: v nabídce zvlášť, uvnitř běží jako DRONE s fpv = true (akro, plyn drží, kamera skloněná nahoru). */
    public static final int FPV = 18;
    public boolean fpv;
    /** Auto hráče jako fyzikální těleso (pneumatiky, smyk, srážky) – jen v režimu Auto. */
    VehicleDyn pcar;
    /** Plyn FPV dronu 0..1 (levá páčka svisle drží polohu: dole = 0). */
    double fpvThr;
    public static final int[] MENU = { 0, 11, 1, FPV, 2, 3, 16, 17, 12, 13, 4, 5, 14, 15, 6, 7, 8, 9, 10 };
    /** Položky nabídky RC modelů (uvnitř běží jako PLANE / HELI s rcType). */
    public static final int RCPLANE = 16, RCHELI = 17;
    /** Kamerove simulace (bez vozidla): pozorovatel, za letadlem, z letadla na modul/operatora, telefon operatora, kamera modulu. */
    public static final int SPOT = 6, CHASE = 7, AIRVIEW = 8, OPCAM = 9, MODCAM = 10;
    public static final String[] MODE_NAME = { "Volná kamera", "Mavic (dron s kamerou)", "Robot (podvozek)", "RC auto 1:10", "Auto", "Letadlo",
            "Pozorovatel 10 m → skutečné letadlo", "Za skutečným letadlem (3. osoba)", "Z letadla na modul / operátora",
            "Telefon operátora (GPS + IMU)", "Kamera vzdáleného modulu", "Chodec (pěšky)", "Jízdní kolo", "Motorka", "Stíhačka (typ F-22)", "Bitevní vrtulník", "RC letadlo", "RC vrtulník", "FPV dron 5\" (freestyle, akro)" };
    public static final String[] VIEW_NAME = { "GTA – za objektem (při stání obíhá)", "1. osoba / kokpit / FPV", "volné obíhání", "GTA – 3. osoba daleko", "shora" };
    /** Pořadí přepínače kamery (jako klávesa V v GTA): blízko → daleko → 1. osoba → shora → volné obíhání. */
    public static final int[] VIEW_CYCLE = { 0, 3, 1, 4, 2 };
    public int nextView() { for (int i = 0; i < VIEW_CYCLE.length; i++) if (VIEW_CYCLE[i] == view) return VIEW_CYCLE[(i + 1) % VIEW_CYCLE.length]; return 0; }
    public static boolean camMode(int m) { return m >= SPOT && m <= MODCAM; }
    /** Letadlo (Cessna nebo stihacka). */
    boolean airplane() { return mode == PLANE || mode == JET; }
    boolean twoWheel() { return mode == BIKE || mode == MOTO; }
    /** Cil pohledu z letadla: 0 = modul, 1 = operator. */
    public int target;


    // kamera operatora (GPS + orientace tohoto telefonu) a kamera modulu (GPS, IMU, hlava z /api/status modulu)
    public volatile boolean opValid, modValid, opPos;
    public volatile double opLat, opLon, opYaw, opPitch, opRoll, modLat, modLon, modYaw, modPitch, modRoll, modCamH = 0.35;
    public volatile long modAt;
    public volatile String modInfo = "";
    static final double D2R = Math.PI / 180, G = 9.81;

    final float d;
    final SharedPreferences prefs;
    final TileCache tiles;
    final DemCache dem;
    final OsmLayer osm;
    final TerrainGrid grid;
    final AirTraffic air;
    final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), txt = new Paint(Paint.ANTI_ALIAS_FLAG), bg = new Paint();
    final Paint tilePaint = new Paint(Paint.FILTER_BITMAP_FLAG), meshPaint = new Paint(Paint.FILTER_BITMAP_FLAG);
    final Matrix mx = new Matrix();
    final Path pth = new GPath();

    // start a prevody
    final double lat0, lon0, ox, oy, k20;
    double h0 = Double.NaN;               // teren ve startu

    // ovladani (z aktivity)
    public JoystickView joyL, joyR;
    public volatile boolean upHeld, downHeld;
    public boolean aerial = true, roadsOn = true, bldOn = true, terrainOn = true, airOn = true, treesOn = true;
    /** Přídavná vrstva stromů (soubory z PC aplikace nebo GeoJSON v MAROS/layers a Stažené). */
    public volatile SimTrees trees; public volatile String treesInfo = "";
    public static java.io.File[] layerDirs() { java.io.File ext = android.os.Environment.getExternalStorageDirectory(); return new java.io.File[] { new java.io.File(ext, "MAROS/layers"), new java.io.File(ext, "Download") }; }
    public void loadTrees() {
        new Thread(new Runnable() { public void run() {
            try {
                StringBuilder err = new StringBuilder();
                SimTrees t = SimTrees.load(SimTrees.find(layerDirs()), err);
                t.index(k20);
                trees = t; treesInfo = t.n + " stromů" + (t.files.isEmpty() ? "" : " · " + android.text.TextUtils.join(", ", t.files)) + (err.length() > 0 ? " · chyba: " + err.toString().trim() : "");
                treeMeshesClear = true; postInvalidate();
            } catch (Throwable e) { treesInfo = "Stromy: " + e; }
        } }, "sim-trees").start();
    }
    // ---------------------------------------------------------------- stromy automaticky kolem polohy (čtverce 500 m), uložené jako záloha
    public boolean autoTrees = true; volatile boolean autoTreeBusy; long autoTreeAt; public volatile String autoTreeInfo = "";
    final java.util.HashMap<Long, Long> autoTreeTried = new java.util.HashMap<Long, Long>();
    static final double AUTO_CELL = 500;
    static java.io.File autoTreeFile(long ix, long iy) { return new java.io.File(new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/layers"), "stromy auto " + ix + "_" + iy + ".json"); }
    void autoTreesTick() {
        if (!autoTrees || !treesOn || autoTreeBusy || lastT - autoTreeAt < 4000) return;
        autoTreeAt = lastT;
        double pe = mode == FREE || camMode(mode) ? cx : e, pn = mode == FREE || camMode(mode) ? cy : n;
        double cs = AUTO_CELL * k20, x = wx(pe), y = wy(pn);
        long bi = 0, bj = 0; double bd = 1e18; boolean any = false;
        long i0 = (long) Math.floor(x / cs), j0 = (long) Math.floor(y / cs);
        for (long i = i0 - 1; i <= i0 + 1; i++) for (long j = j0 - 1; j <= j0 + 1; j++) {
            double ccx = (i + 0.5) * cs, ccy = (j + 0.5) * cs, d = Math.hypot(ccx - x, ccy - y);
            if (d > 700 * k20) continue;
            long key = (i << 32) ^ (j & 0xFFFFFFFFL);
            Long tr = autoTreeTried.get(key); if (tr != null && System.currentTimeMillis() - tr < 600000) continue;
            if (autoTreeFile(i, j).isFile()) { autoTreeTried.put(key, Long.MAX_VALUE / 2); continue; }
            SimTrees t = trees;
            if (t != null && t.n > 0) {                                        // pokrytý ruční vrstvou: nedělat znovu
                java.util.ArrayList<Integer> nb = new java.util.ArrayList<Integer>(); t.near(ccx, ccy, 150 * k20, nb);
                if (nb.size() > 20) { autoTreeTried.put(key, Long.MAX_VALUE / 2); continue; }
            }
            if (d < bd) { bd = d; bi = i; bj = j; any = true; }
        }
        if (!any) return;
        final long ci = bi, cj = bj; autoTreeTried.put((ci << 32) ^ (cj & 0xFFFFFFFFL), System.currentTimeMillis());
        final double cxw = (ci + 0.5) * cs, cyw = (cj + 0.5) * cs;
        final double la = lat(bn(cyw)), lo = lon(be(cxw));
        autoTreeBusy = true;
        Thread th = new Thread(new Runnable() { public void run() {
            try {
                autoTreeInfo = "počítám čtverec " + ci + "_" + cj + "…";
                TreeGen.Result r = TreeGen.run(la, lo, AUTO_CELL / 2, "auto " + ci + "_" + cj, tiles, osm, new TreeGen.Options(), null);
                autoTreeInfo = "čtverec " + ci + "_" + cj + ": " + r.trees + " stromů (" + r.method + ")";
                if (r.trees > 0) loadTrees();
            } catch (Throwable ex) { autoTreeInfo = "stromy: " + ex.getMessage(); }
            finally { autoTreeBusy = false; }
        } }, "auto-trees");
        th.setPriority(Thread.MIN_PRIORITY); th.start();
    }

    public int mode = DRONE, view = 0;

    // kamera
    double cx, cy, cz, cyaw, cpitch, croll;
    double sY, cY, sP, cP, sR, cR, F;
    int W, H;
    double orbYaw = 200, orbPitch = 20, orbDist = -1;

    // vozidlo
    double ve_, vn_, vu_, e, n, u, yaw, pitch, roll, spd, thr, wrate;
    boolean onGround, crashed;
    // autopilot (kurz + vyska) a automaticky plyn (rychlost); paka vykonu 0..1
    public volatile float lever = 0.6f;
    public boolean apOn, atOn;
    double apHdg, apAlt, apSpd;
    boolean roadPending, aimPending;
    long roadPendingSince;
    double spotE, spotN;                   // misto pozorovatele (pohled na skutecne letadlo)
    long crashAt, lastT, msgUntil;
    String msg = "";
    float fps;

    public void onTile() { postInvalidate(); }
    public void shutdown() { prefetchStop(); SharedMaps.release(this); }

    public void savePrefs() {
        prefs.edit().putLong("sync.setT", System.currentTimeMillis()).commit();          // pro synchronizaci telefonů: novější nastavení vyhrává
        prefs.edit().putBoolean("sim.aerial", aerial).putBoolean("sim.roads", roadsOn).putBoolean("sim.bld", bldOn).putBoolean("sim.terrain", terrainOn)
                .putBoolean("sim.air", airOn).putBoolean("sim.trees", treesOn).putBoolean("sim.brno3d", brnoOn).putInt("sim.mode", rcModel() ? (mode == PLANE ? RCPLANE : RCHELI) : mode == DRONE && fpv ? FPV : mode).putInt("sim.view", view).putBoolean("sim.heli3d", heli3D).putInt("sim.target", target).commit();
        air.setEnabled(airOn);
    }

    // ------------------------------------------------------------ teren a prevody

    double wx(double ee) { return ox + ee * k20; }
    double wy(double nn) { return oy - nn * k20; }

    /** Povrch [m n. m.]: terén upravený silniční sítí (vozovka, chodník, parkoviště, násyp / zářez u silnice). */
    public double ground(double ee, double nn) {
        double h = groundRaw(ee, nn);
        RnHold rh = rnOk();
        if (rh == null) return h;
        RoadNet.Q q = rnQ.get(); rh.net.probe(ee, nn, h, q);
        return Double.isNaN(q.surf) ? h : q.surf;
    }

    /** Teren [m n. m.] bez silnic; dokud data nejsou, vyska startu (nebo 0). */
    public double groundRaw(double ee, double nn) {
        boolean far = Math.abs(ee - cx) + Math.abs(nn - cy) > 8000 && Math.abs(ee - e) + Math.abs(nn - n) > 8000;
        double h;
        dem.peekOnly = far;                                                 // vzdaleny teren: jen co uz je v pameti
        try { h = terrainOn ? dem.heightWorld(wx(ee) / 32, wy(nn) / 32) : Double.NaN; }
        finally { dem.peekOnly = false; }
        if (!Double.isNaN(h)) return gameAdj(ee, nn, h);
        return gameAdj(ee, nn, Double.isNaN(h0) ? 0 : h0);
    }
    /** Režim Hra (SimGame): výška herního ostrova, nebo skutečný terén + rampy a úpravy (bagr, krátery). Simulace: beze změny. */
    double gameAdj(double ee, double nn, double h) { return h; }
    /** Režim Hra: jemnější síť terénu u ramp a úprav (0 = běžná síť z výškových dat). */
    int gameMeshRes(int m, double e0, double n0, double L, double dist) { return 0; }
    /** Režim Hra: barevná textura herního ostrova místo mapových dlaždic (null = mapa). */
    Bitmap gameTile(int lvl, int tx, int ty, double e0, double n0, double L) { return null; }

    // ---- nemovitosti (3D modely uzivatele): kresleni, podlahy pater, steny jako prekazky
    Props props;
    final PropRender propRend = new PropRender();

    List<Props.Prop> propCache = new ArrayList<Props.Prop>();
    int propVer = -1;

    List<Props.Prop> propList() {
        if (safe) return java.util.Collections.emptyList();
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
    Object[] inProp(double ee, double nn, double hh) {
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
    /** Skutečný povrch podlahy pod bodem – plochy modelu jako u chodce (úroveň patra z IFC bývá o 5–35 cm jinde
     *  než nášlapná vrstva, terasa nebo práh); jinde, nebo když povrch není, úroveň patra / terén. */
    double surfaceAt(double ee, double nn, double hh) {
        double f = floorAt(ee, nn, hh);
        if (propNear(ee, nn, Walk.RAMP) == null) return f;
        double w = walkerAt(ee, nn, Math.max(f, hh - 0.3) + 0.05);
        return Double.isNaN(w) || Math.abs(w - f) > 0.6 ? f : w;
    }

    double floorAt(double ee, double nn, double hh) {
        double fl = floorAt0(ee, nn, hh);
        RnHold rh = rnOk();
        if (rh != null) { double dk = rh.net.deck(ee, nn, hh); if (!Double.isNaN(dk) && dk > fl) fl = dk; }      // most / nadjezd
        if (cloudPlaces.isEmpty()) return fl;
        double cf = cloudFloor(ee, nn, hh);
        if (Double.isNaN(cf)) return fl;
        return inLand(ee, nn) ? cf : Math.max(fl, cf);                         // krajina z modelu: její povrch místo terénu (najedeš do ní)
    }
    double floorAt0(double ee, double nn, double hh) {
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
    boolean hitsProp(double ee, double nn, double z0, double z1, double rr) {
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
    final double[] ge3 = new double[3], gn3 = new double[3], gu3 = new double[3];

    /** Model nemovitosti jako statická síť GPU (pevné plochy, stínování jen podle Slunce); přestaví se při změně polohy / modelu / dveří. */
    static final class PropStatic { GlTerrain.Static st; PropModel pm; double lat, lon, yaw, base; boolean raw; int[] glass; }
    final java.util.HashMap<PropModel, PropStatic> propStatics = new java.util.HashMap<PropModel, PropStatic>();   // podle modelu (plný / zjednodušený zvlášť)
    long propStaticSweep;
    /** Statické sítě modelů, které už nejsou v mapě (smazané, přesunuté jinam, jiné dveře), z grafické paměti pryč. */
    void sweepPropStatics() {
        if (lastT - propStaticSweep < 2000) return; propStaticSweep = lastT;
        java.util.HashSet<PropModel> live = new java.util.HashSet<PropModel>();
        for (Props.Prop q : propList()) { live.add(q.rModel()); live.add(q.rLod()); }
        java.util.Iterator<java.util.Map.Entry<PropModel, PropStatic>> it = propStatics.entrySet().iterator();
        while (it.hasNext()) { java.util.Map.Entry<PropModel, PropStatic> en = it.next(); if (!live.contains(en.getKey())) { if (en.getValue().st != null) en.getValue().st.release(); it.remove(); } }
    }
    PropStatic buildPropStatic(Props.Prop q, PropModel pm, double base, double ca, double sa, double lx, double ly, double lz) {
        PropStatic ps = new PropStatic(); ps.pm = pm; ps.lat = q.lat; ps.lon = q.lon; ps.yaw = q.yaw; ps.base = base;
        int nt = pm.tris(), ng = 0; smN = 0; ps.raw = GlTerrain.deriv; int[] gl = new int[16];      // raw: barvy beze stínu, světlo spočítá grafický čip
        for (int t = 0; t < nt; t++) {
            if (pm.kind.length > t && pm.kind[t] == PropModel.K_GLASS) { if (ng == gl.length) gl = java.util.Arrays.copyOf(gl, ng * 2); gl[ng++] = t; continue; }
            int o3 = t * 9;
            double ux = pm.v[o3 + 3] - pm.v[o3], uy = pm.v[o3 + 4] - pm.v[o3 + 1], uz = pm.v[o3 + 5] - pm.v[o3 + 2], wx = pm.v[o3 + 6] - pm.v[o3], wy = pm.v[o3 + 7] - pm.v[o3 + 1], wz = pm.v[o3 + 8] - pm.v[o3 + 2];
            double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nzz = ux * wy - uy * wx, nl = Math.sqrt(nx * nx + ny * ny + nzz * nzz);
            double sh = nl < 1e-12 ? 0.8 : 0.62 + 0.38 * Math.abs((nx * lx + ny * ly + nzz * lz) / nl);
            int cc = ((ps.raw ? pm.col[t] : Model3D.shade(pm.col[t], sh)) & 0x00FFFFFF) | 0xFF000000;
            for (int k = 0; k < 3; k++) {
                double x = pm.v[o3 + k * 3], y = pm.v[o3 + k * 3 + 1];
                smV(x * ca + y * sa, -x * sa + y * ca, pm.v[o3 + k * 3 + 2], 0, 0, cc);
            }
        }
        ps.st = new GlTerrain.Static(smXyz, smCol, smN); ps.st.raw = ps.raw; ps.glass = java.util.Arrays.copyOf(gl, ng);
        return ps;
    }

    boolean drawProp(Canvas c, final Props.Prop q) {
        q.doors(getContext()); q.doorsChanged();
        double[] l = sunVec();
        double[] vref = mode == FREE || camMode(mode) ? null : new double[] { e, n, u };
        {
            final double[] o = en(q.lat, q.lon);
            final double base = ground(o[0], o[1]) + q.alt - q.zGround();
            final double a = Math.toRadians(q.yaw), ca = Math.cos(a), sa = Math.sin(a);
            PropRender.ModelProj mp = new PropRender.ModelProj() {
                public boolean proj(double x, double y, double z, float[] out) { return SimBase.this.proj(o[0] + x * ca + y * sa, o[1] - x * sa + y * ca, base + z, out); }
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
                boolean useStatic = GlTerrain.deriv || !interior && Double.isNaN(cutG);   // pevné plochy ze statické sítě v grafické paměti (uvnitř a v řezu jen když je umí stínovat čip)
                int[] gls = null;
                if (useStatic) {
                    PropStatic ps = propStatics.get(pm);
                    if (ps == null || ps.raw != GlTerrain.deriv || ps.lat != q.lat || ps.lon != q.lon || ps.yaw != q.yaw || Math.abs(ps.base - base) > 0.01) {
                        if (ps != null && ps.st != null) ps.st.release();
                        ps = buildPropStatic(q, pm, base, ca, sa, lx, ly, l[2]); propStatics.put(pm, ps);
                    }
                    sweepPropStatics();
                    gls = ps.glass; if (interior || !Double.isNaN(cutG)) gs.addInside(ps.st, o[0], o[1], base, base + cutG); else gs.addStatic(ps.st, o[0], o[1], base);
                }
                for (int pass = useStatic ? 1 : 0; pass < 2; pass++)              // 0 = pevné plochy, 1 = sklo (průhledně, nakonec – je vidět ven)
                for (int ti = 0; ti < (gls != null ? gls.length : nt); ti++) {
                    int t = gls != null ? gls[ti] : ti; boolean glass = pm.kind.length > t && pm.kind[t] == PropModel.K_GLASS;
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
                    public boolean proj(double x, double y, double z, float[] out) { return SimBase.this.proj(o[0] + x * ca + y * sa, o[1] - x * sa + y * ca, base + z, out); }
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

    final ZRender zr = new ZRender();
    double zPx = 400000;

    /** Model vozidla (telo) do souradnic modelu domu – pro spolecnou hloubkovou pamet. */
    PropModel meshToModel(Model3D.Mesh m, Props.Prop q, double[] o, double base) {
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

    double[] en(double la, double lo) {
        double[] w = OsmLayer.w20(la, lo);
        return new double[] { (w[0] - ox) / k20, -(w[1] - oy) / k20 };
    }

    // ------------------------------------------------------------ vozidla: rozmery a parametry

    static final double[] SIZE = { 1, 0.35, 0.5, 0.45, 5.0, 8, 1, 1, 1, 1, 1, 0.6, 1.8, 2.1, 18.9, 16 };   // delka [m] (kamera, srazky)
    double size() { return (mode >= 0 && mode < SIZE.length ? SIZE[mode] : 1) * modelScale(); }

    /** Detail (vykon): 0 = usporny, 1 = stredni, 2 = vysoky. Dosah mapy, pocet budov a snimky za sekundu. */
    public int detail = 1;
    /** Bezpečný start (po pádu): bez vložených modelů, mračen a domů z Nemovitostí. */
    public boolean safe;
    /** Automatický výkon 0..2 podle snímků za sekundu (nejvýš {@link #detail}). */
    public int autoQ = 2; double frameAvg = 0.03; long qChangedAt;
    public int q() { return Math.min(detail, autoQ); }
    void autoQuality(double dt) {
        if (dt <= 0 || dt > 0.5) return;
        frameAvg += (dt - frameAvg) * 0.03;
        long now = SystemClock.uptimeMillis();
        if (now - qChangedAt < 5000) return;
        double fpsA = 1 / frameAvg;
        if (fpsA < 17 && autoQ > 0) { autoQ--; qChangedAt = now; msg("Plynulost: nižší detail (" + Math.round(fpsA) + " snímků/s)"); }
        else if (fpsA > 38 && autoQ < 2 && now - qChangedAt > 20000) { autoQ++; qChangedAt = now; }
    }
    public SimAudio audio;
    String lastError;

    /** Zmena rezimu: vozidlo se objevi pod volnou kamerou (pred ni), jinak na miste predchoziho vozidla. */
    public void setMode(int m) {
        if (m == RCPLANE || m == RCHELI) { setRcType(m == RCPLANE ? prefs.getInt("sim.rcPlane", RC_BIXLER) : prefs.getInt("sim.rcHeli", RC_TREX450)); m = m == RCPLANE ? PLANE : HELI; }
        if (m == FPV) { fpv = true; m = DRONE; } else if (!camMode(m)) fpv = false;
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
    void place(boolean airborne) {
        ve_ = vn_ = vu_ = 0; spd = 0; pitch = roll = 0; wrate = 0; pcar = null; thr = 0; crashed = false; orbDist = -1; gearDown = true; gearPos = 1;
        double g = ground(e, n);
        u = g; onGround = true;
        apOn = atOn = false;
        rearm();
        shots.clear();
        if (airplane() && airborne && rcModel()) { u = g + 40; spd = RC_VR[rcType] * 1.6; thr = lever = 0.6f; onGround = false; }   // RC model za letu 40 m nad operátorem
        else if (airplane() && airborne) {
            u = g + (mode == JET ? 600 : 300); spd = mode == JET ? 220 : 50; thr = lever = mode == JET ? 0.7f : 0.62f; onGround = false; if (mode == JET) { gearDown = false; gearPos = 0; }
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
    boolean onRoad() {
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

    // ------------------------------------------------------------ vkládání modelu volnou kamerou
    /** Model, který právě vkládáš / posouváš (null = nic). */
    public Props.Prop placing;
    // ---------------------------------------------------------------- mračna bodů a splaty jako body v simulaci
    public static final class CloudPlace {
        public String path, name; public double lat, lon, alt, yaw, scale = 1;
        volatile GlTerrain.Static st; volatile double builtYaw = Double.NaN, builtScale = Double.NaN; volatile boolean loading; volatile String err; volatile int pts;
        volatile float[] raw; volatile int[] rawCol; volatile float spacing, rawH;      // body kolem středu (bez otočení a měřítka)
        volatile Vox vox;                                                             // obsazené krychle pro srážky a podlahy
        float[] sample;                                                               // pro kreslení bez OpenGL
        public boolean hidden;                                                        // skryté (správce míst) – nekreslí se, nenaráží se
        public double spX = Double.NaN, spY, spZ, spYaw;                               // spawnpoint uvnitř (v rámci modelu: posun, výška nad kotvou, kurz)
        public boolean landFit;                                                       // výška už sladěná s terénem na okrajích
        FpvPark park; volatile float[] psol, pgate; volatile int pnb, png;             // vestavěný FPV park: kvádry a brány v umístěném rámci
        public boolean isPark() { return path != null && path.startsWith("builtin:park"); }
        public boolean isMesh() { return path != null && path.startsWith("mesh:"); }
        float[] mtri; int[] mcol;                                                     // 3D model jako mapa: trojúhelníky kolem středu

    }
    /** Obsazené krychle mračna v umístěném rámci (posun od kotvy, otočení, měřítko): seřazené klíče + počty bodů. */
    static final class Vox {
        double v; long[] key; byte[] cnt; int m; float minX, maxX, minY, maxY, maxZ;
        static long k(int x, int y, int z) { return ((long) (x + 1048576) << 42) | ((long) (y + 1048576) << 21) | (z + 1048576); }
        int find(long q) { int lo = 0, hi = m - 1; while (lo <= hi) { int md = (lo + hi) >>> 1; if (key[md] < q) lo = md + 1; else if (key[md] > q) hi = md - 1; else return md; } return -lo - 1; }
        int at(int x, int y, int z) { int i = find(k(x, y, z)); return i >= 0 ? cnt[i] & 0xFF : 0; }
        /** Nejvyšší obsazená krychle ve sloupci s horní hranou do zTop (místně); NaN = nic. */
        double floorBelow(double x, double y, double zTop) {
            int ix = (int) Math.floor(x / v), iy = (int) Math.floor(y / v), iz = (int) Math.floor(zTop / v);
            int i = find(k(ix, iy, iz)); if (i < 0) i = -i - 2;               // poslední klíč ≤ (ix, iy, iz)
            long base = k(ix, iy, -1048576);
            for (; i >= 0 && key[i] >= base; i--) if ((cnt[i] & 0xFF) >= 2) return ((key[i] & 0x1FFFFF) - 1048576 + 1) * v;
            return Double.NaN;
        }
        static Vox build(float[] xyz, int n, double v) {
            long[] ks = new long[n]; for (int i = 0; i < n; i++) ks[i] = k((int) Math.floor(xyz[3 * i] / v), (int) Math.floor(xyz[3 * i + 1] / v), (int) Math.floor(xyz[3 * i + 2] / v));
            java.util.Arrays.sort(ks);
            Vox o = new Vox(); o.v = v; int u = 0; for (int i = 0; i < n; i++) if (i == 0 || ks[i] != ks[i - 1]) u++;
            o.key = new long[u]; o.cnt = new byte[u]; int j = -1;
            for (int i = 0; i < n; i++) { if (i == 0 || ks[i] != ks[i - 1]) { j++; o.key[j] = ks[i]; } if ((o.cnt[j] & 0xFF) < 255) o.cnt[j]++; }
            o.m = u;
            o.minX = o.minY = Float.MAX_VALUE; o.maxX = o.maxY = o.maxZ = -Float.MAX_VALUE;
            for (int i = 0; i < n; i++) { o.minX = Math.min(o.minX, xyz[3 * i]); o.maxX = Math.max(o.maxX, xyz[3 * i]); o.minY = Math.min(o.minY, xyz[3 * i + 1]); o.maxY = Math.max(o.maxY, xyz[3 * i + 1]); o.maxZ = Math.max(o.maxZ, xyz[3 * i + 2]); }
            return o;
        }
    }
    public final java.util.List<CloudPlace> cloudPlaces = new java.util.concurrent.CopyOnWriteArrayList<CloudPlace>();
    public CloudPlace placingCloud;
    void loadCloudPlaces() {
        loadSpawns();
        if (safe) return;                                                     // bezpečný start: vložené modely a mračna se nenačítají
        try {
            org.json.JSONArray a = new org.json.JSONArray(prefs.getString("sim.clouds", "[]"));
            for (int i = 0; i < a.length(); i++) {
                org.json.JSONObject o = a.getJSONObject(i); CloudPlace c = new CloudPlace();
                c.path = o.getString("path"); c.name = o.optString("name", new java.io.File(c.path).getName());
                c.lat = o.getDouble("lat"); c.lon = o.getDouble("lon"); c.alt = o.optDouble("alt", 0); c.yaw = o.optDouble("yaw", 0); c.scale = o.optDouble("scale", 1);
                c.hidden = o.optBoolean("hidden", false); c.landFit = o.optBoolean("landFit", false);
                if (o.has("spX")) { c.spX = o.getDouble("spX"); c.spY = o.getDouble("spY"); c.spZ = o.getDouble("spZ"); c.spYaw = o.optDouble("spYaw", 0); }
                if (c.isPark() || new java.io.File(c.isMesh() ? c.path.substring(5) : c.path).isFile()) cloudPlaces.add(c);
            }
        } catch (Exception e) { }
    }
    /** Hra a cvicne mapy: ulozeny seznam vlozenych modelu se nesmi prepsat. */
    boolean noSave() { return false; }
    public void saveCloudPlaces() {
        if (noSave()) return;
        if (safe && cloudPlaces.isEmpty()) return;                            // bezpečný start: uložený seznam nepřepsat prázdným
        try {
            org.json.JSONArray a = new org.json.JSONArray();
            for (CloudPlace c : cloudPlaces) {
                org.json.JSONObject o = new org.json.JSONObject().put("path", c.path).put("name", c.name).put("lat", c.lat).put("lon", c.lon).put("alt", c.alt).put("yaw", c.yaw).put("scale", c.scale).put("hidden", c.hidden).put("landFit", c.landFit);
                if (!Double.isNaN(c.spX)) o.put("spX", c.spX).put("spY", c.spY).put("spZ", c.spZ).put("spYaw", c.spYaw);
                a.put(o);
            }
            prefs.edit().putString("sim.clouds", a.toString()).commit();
        } catch (Exception e) { }
    }
    /** Vloží mračno (nebo splat jako body) tam, kam se díváš. */
    public void addCloud(String path, String name) {
        CloudPlace c = new CloudPlace(); c.path = path; c.name = name;
        double[] q = lookPoint(), ll = llOf(q[0], q[1]); c.lat = ll[0]; c.lon = ll[1]; c.yaw = (cyaw + 180) % 360;
        cloudPlaces.add(c); placingCloud = c; placing = null; saveCloudPlaces();
        msg("Mračno „" + name + "“ se načítá – posouvej a otáčej tlačítky nahoře, Hotovo uloží");
    }
    /** Po návratu z panelů: vložená mračna a modely načíst znovu, když je někdo vyjmul. */
    public void reloadCloudPlacesIfChanged() {
        if (noSave()) return;
        java.util.HashSet<String> keep = new java.util.HashSet<String>();
        try { org.json.JSONArray a = new org.json.JSONArray(prefs.getString("sim.clouds", "[]")); for (int i = 0; i < a.length(); i++) keep.add(a.getJSONObject(i).optString("path")); } catch (Exception e) { return; }
        java.util.HashSet<String> have = new java.util.HashSet<String>();
        for (CloudPlace c : cloudPlaces) { if (!keep.contains(c.path)) { cloudPlaces.remove(c); if (c.st != null) c.st.release(); if (placingCloud == c) placingCloud = null; } else have.add(c.path); }
        if (have.size() < keep.size()) {                                       // nové (z druhého telefonu / balíku): dočíst
            List<CloudPlace> old = new ArrayList<CloudPlace>(cloudPlaces); cloudPlaces.clear(); loadCloudPlaces();
            for (int i = 0; i < cloudPlaces.size(); i++) for (CloudPlace o : old) if (o.path.equals(cloudPlaces.get(i).path)) { cloudPlaces.set(i, o); break; }
        } else loadSpawns();
        propVer = -1; postInvalidate();
    }
    /** Vyjmout soubor z mapy a simulace (vložená mračna / modely jako mapa, umístěné domy z něj); vrací počet. Simulace nemusí běžet. */
    public static int removePlaced(Context ctx, java.io.File f) {
        int k = 0;
        try {
            SharedPreferences sp = ctx.getSharedPreferences("operator_map", Context.MODE_PRIVATE);
            org.json.JSONArray a = new org.json.JSONArray(sp.getString("sim.clouds", "[]")), b = new org.json.JSONArray();
            String p0 = f.getAbsolutePath();
            for (int i = 0; i < a.length(); i++) { String pt = a.getJSONObject(i).optString("path"); if (pt.equals(p0) || pt.equals("mesh:" + p0)) { k++; PhoneSync.markGone(SyncActivity.prefs(ctx), "p:" + pt); } else b.put(a.getJSONObject(i)); }
            if (k > 0) sp.edit().putString("sim.clouds", b.toString()).commit();
        } catch (Exception e) { }
        try {
            Props st = PropertyActivity.store(ctx);
            for (Props.Prop q : st.all()) if (q.placed() && f.getName().equals(q.file)) { q.lat = Double.NaN; q.lon = Double.NaN; st.save(q); k++; }
        } catch (Exception e) { }
        return k;
    }
    public void cloudHere() { CloudPlace c = placingCloud; if (c == null) return; double[] q = lookPoint(), ll = llOf(q[0], q[1]); c.lat = ll[0]; c.lon = ll[1]; c.landFit = false; saveCloudPlaces(); postInvalidate(); }
    public void removePlacingCloud() { CloudPlace c = placingCloud; if (c == null) return; PhoneSync.markGone(SyncActivity.prefs(getContext()), "p:" + c.path); cloudPlaces.remove(c); if (c.st != null) c.st.release(); placingCloud = null; saveCloudPlaces(); }
    /** Kotva mračna: (e, n, výška spodku). */
    double[] cloudAnchor(CloudPlace c) { double[] o = en(c.lat, c.lon); return new double[] { o[0], o[1], ground(o[0], o[1]) + c.alt }; }
    void glClouds() {
        landTick();
        for (final CloudPlace c : cloudPlaces) {
            if (c.hidden) continue;
            double[] o = cloudAnchor(c);
            if (Math.hypot(o[0] - cx, o[1] - cy) > 4000) continue;
            if ((c.st == null || c.builtYaw != c.yaw || c.builtScale != c.scale) && !c.loading && c.err == null) {
                c.loading = true; final double yw = c.yaw, sc = c.scale;
                new Thread(new Runnable() { public void run() {
                    try { buildCloud(c, yw, sc); }
                    catch (Throwable t) { c.err = t instanceof OutOfMemoryError ? "málo paměti" : t.getMessage(); msg("Mračno „" + c.name + "“: " + c.err); }
                    finally { c.loading = false; postInvalidate(); }
                } }, "sim-cloud").start();
            }
            GlTerrain.Static st = c.st;
            if (gs != null && st != null) gs.addStatic(st, o[0], o[1], o[2]);
        }
    }
    /** Bez OpenGL: řídký vzorek bodů na plátno. */
    void canvasClouds(Canvas cv) {
        for (CloudPlace c : cloudPlaces) {
            float[] smp = c.sample; if (smp == null) continue;
            double[] o = cloudAnchor(c); if (Math.hypot(o[0] - cx, o[1] - cy) > 1500) continue;
            float[] q = new float[3]; android.graphics.Paint pp = cloudPaint;
            for (int i = 0; i + 3 < smp.length; i += 4) {
                if (!proj(o[0] + smp[i], o[1] + smp[i + 1], o[2] + smp[i + 2], q)) continue;
                pp.setColor(Float.floatToRawIntBits(smp[i + 3])); cv.drawRect(q[0] - 1.5f, q[1] - 1.5f, q[0] + 1.5f, q[1] + 1.5f, pp);
            }
        }
    }
    final android.graphics.Paint cloudPaint = new android.graphics.Paint();
    /** Načte body (jednou), otočí podle kurzu, zvětší, postaví síť bodů a mřížku srážek. */
    void buildCloud(CloudPlace c, double yaw, double sc) throws Exception {
        if (c.isPark()) { buildPark(c, yaw, sc); return; }
        if (c.isMesh()) { buildMeshMap(c, yaw, sc); return; }
        if (c.raw == null) {
            int lim = Math.min(getContext().getSharedPreferences("maros_clouds", 0).getInt("maxPts", Integer.MAX_VALUE), PointCloud.memCap() / 2);   // bez limitu – jen co unese paměť (simulace drží body 2×)
            PointCloud pc = PointCloud.read(new java.io.File(c.path), lim, null);
            float[] b = pc.bounds(true); double mx = (b[0] + b[3]) / 2, my = (b[1] + b[4]) / 2, mz = b[2];
            float lo = b[2], hi = Math.max(b[5], b[2] + 1e-3f);
            float[] raw = new float[pc.n * 3]; int[] col = new int[pc.n];
            for (int i = 0; i < pc.n; i++) {
                raw[3 * i] = (float) (pc.p[3 * i] - mx); raw[3 * i + 1] = (float) (pc.p[3 * i + 1] - my); raw[3 * i + 2] = (float) (pc.p[3 * i + 2] - mz);
                col[i] = pc.c != null ? pc.c[i] | 0xFF000000 : CloudView.ramp((pc.p[3 * i + 2] - lo) / (hi - lo));
            }
            c.spacing = (float) pc.spacing(); c.rawH = b[5] - b[2]; c.rawCol = col; c.raw = raw; c.pts = pc.n;
        }
        float[] raw = c.raw; int[] col = c.rawCol; int n = col.length;
        double a = -yaw * Math.PI / 180, ca = Math.cos(a) * sc, sa = Math.sin(a) * sc;
        float[] xyz = new float[n * 3];
        for (int i = 0; i < n; i++) { double x = raw[3 * i], y = raw[3 * i + 1]; xyz[3 * i] = (float) (x * ca - y * sa); xyz[3 * i + 1] = (float) (x * sa + y * ca); xyz[3 * i + 2] = (float) (raw[3 * i + 2] * sc); }
        GlTerrain.Static st = new GlTerrain.Static(xyz, col, n);
        st.pointM = (float) Math.max(0.01, Math.min(0.6, c.spacing * sc * 1.6));
        Vox vx = Vox.build(xyz, n, Math.max(0.18, Math.min(1.0, c.spacing * sc * 2.5)));
        int ns = Math.min(n, 15000); float[] smp = new float[ns * 4];
        for (int k = 0; k < ns; k++) { int i = (int) ((long) k * n / ns); smp[4 * k] = xyz[3 * i]; smp[4 * k + 1] = xyz[3 * i + 1]; smp[4 * k + 2] = xyz[3 * i + 2]; smp[4 * k + 3] = Float.intBitsToFloat(col[i]); }
        GlTerrain.Static old = c.st; c.st = st; c.vox = vx; c.sample = smp; c.builtYaw = yaw; c.builtScale = sc; if (old != null) old.release();
    }
    /** FPV park: trojúhelníky otočené a zvětšené, pevné kvádry a brány ve stejném rámci. */
    void buildPark(CloudPlace c, double yaw, double sc) {
        if (c.park == null) c.park = FpvPark.build();
        FpvPark p = c.park; double rot = -yaw * D2R, ca = Math.cos(rot), sa = Math.sin(rot);
        float[] xyz = new float[p.nt * 9]; int[] col = new int[p.nt * 3];
        for (int i = 0; i < p.nt * 3; i++) {
            double x = p.v[3 * i], y = p.v[3 * i + 1];
            xyz[3 * i] = (float) ((x * ca - y * sa) * sc); xyz[3 * i + 1] = (float) ((x * sa + y * ca) * sc); xyz[3 * i + 2] = (float) (p.v[3 * i + 2] * sc);
            col[i] = p.col[i / 3];
        }
        float[] sol = new float[p.nb * 7];
        for (int b = 0; b < p.nb; b++) {
            double x = p.box[7 * b], y = p.box[7 * b + 1];
            sol[7 * b] = (float) ((x * ca - y * sa) * sc); sol[7 * b + 1] = (float) ((x * sa + y * ca) * sc);
            sol[7 * b + 2] = (float) (p.box[7 * b + 2] * sc); sol[7 * b + 3] = (float) (p.box[7 * b + 3] * sc);
            sol[7 * b + 4] = (float) (p.box[7 * b + 4] * sc); sol[7 * b + 5] = (float) (p.box[7 * b + 5] * sc); sol[7 * b + 6] = (float) (p.box[7 * b + 6] + rot);
        }
        float[] gt = new float[p.ng * 8];
        for (int g = 0; g < p.ng; g++) {
            double x = p.gate[8 * g], y = p.gate[8 * g + 1], nx = p.gate[8 * g + 3], ny = p.gate[8 * g + 4];
            gt[8 * g] = (float) ((x * ca - y * sa) * sc); gt[8 * g + 1] = (float) ((x * sa + y * ca) * sc); gt[8 * g + 2] = (float) (p.gate[8 * g + 2] * sc);
            gt[8 * g + 3] = (float) (nx * ca - ny * sa); gt[8 * g + 4] = (float) (nx * sa + ny * ca); gt[8 * g + 5] = p.gate[8 * g + 5];
            gt[8 * g + 6] = (float) (p.gate[8 * g + 6] * sc); gt[8 * g + 7] = (float) (p.gate[8 * g + 7] * sc);
        }
        GlTerrain.Static st = new GlTerrain.Static(xyz, col, p.nt * 3);
        GlTerrain.Static old = c.st; c.st = st; c.psol = sol; c.pnb = p.nb; c.pgate = gt; c.png = p.ng; c.rawH = 16; c.pts = p.nt;
        c.builtYaw = yaw; c.builtScale = sc; if (old != null) old.release();
        raceNext = -1;
    }
    /** 3D model (GLB, OBJ, STL, síť z mračna) jako mapa: kreslí se trojúhelníky, srážky a podlahy z bodů na jeho plochách. */
    void buildMeshMap(CloudPlace c, double yaw, double sc) throws Exception {
        if (c.mtri == null) {
            java.io.File f = new java.io.File(c.path.substring(5));
            byte[] data = PointCloud.readAll(new java.io.FileInputStream(f));
            PropModel pm = PropModel.load(f.getName(), data, PropertyActivity.TEX, 0, true); data = null;
            if (pm.tris() > 400000) pm = pm.simplify(400000);
            int nt = pm.tris(); float mnx = Float.MAX_VALUE, mny = Float.MAX_VALUE, mnz = Float.MAX_VALUE, mxx = -Float.MAX_VALUE, mxy = -Float.MAX_VALUE, mxz = -Float.MAX_VALUE;
            for (int i = 0; i < nt * 3; i++) { float x = pm.v[3 * i], y = pm.v[3 * i + 1], z = pm.v[3 * i + 2]; mnx = Math.min(mnx, x); mxx = Math.max(mxx, x); mny = Math.min(mny, y); mxy = Math.max(mxy, y); mnz = Math.min(mnz, z); mxz = Math.max(mxz, z); }
            float cx0 = (mnx + mxx) / 2, cy0 = (mny + mxy) / 2;
            float[] t = new float[nt * 9]; for (int i = 0; i < nt * 3; i++) { t[3 * i] = pm.v[3 * i] - cx0; t[3 * i + 1] = pm.v[3 * i + 1] - cy0; t[3 * i + 2] = pm.v[3 * i + 2] - mnz; }
            int[] cl = new int[nt]; for (int i = 0; i < nt; i++) cl[i] = pm.col[i] | 0xFF000000;
            c.mtri = t; c.mcol = cl; c.rawH = mxz - mnz; c.pts = nt;
        }
        float[] t = c.mtri; int nt = c.mcol.length; double rot = -yaw * D2R, ca = Math.cos(rot) * sc, sa = Math.sin(rot) * sc;
        float[] xyz = new float[nt * 9]; int[] col = new int[nt * 3]; double area = 0;
        for (int i = 0; i < nt * 3; i++) { double x = t[3 * i], y = t[3 * i + 1]; xyz[3 * i] = (float) (x * ca - y * sa); xyz[3 * i + 1] = (float) (x * sa + y * ca); xyz[3 * i + 2] = (float) (t[3 * i + 2] * sc); col[i] = c.mcol[i / 3]; }
        for (int i = 0; i < nt; i++) area += triArea(xyz, i);
        double v = Math.max(0.18, Math.sqrt(4 * area / 3e6));                   // krychle srážek: do ~3 mil. vzorků
        int cap = (int) Math.min(4000000, area / (v * v / 4) + nt * 3 + 16); float[] smp = new float[cap * 3]; int ns = 0;
        java.util.Random rnd = new java.util.Random(7);
        for (int i = 0; i < nt && ns < cap; i++) {
            int k = (int) Math.min(400, Math.ceil(triArea(xyz, i) / (v * v / 4)));
            for (int q = 0; q < Math.max(3, k) && ns < cap; q++) {
                double r1 = rnd.nextDouble(), r2 = rnd.nextDouble(); if (q < 3) { r1 = q == 1 ? 1 : 0; r2 = q == 2 ? 1 : 0; } else if (r1 + r2 > 1) { r1 = 1 - r1; r2 = 1 - r2; }
                for (int d = 0; d < 3; d++) smp[3 * ns + d] = (float) (xyz[9 * i + d] + r1 * (xyz[9 * i + 3 + d] - xyz[9 * i + d]) + r2 * (xyz[9 * i + 6 + d] - xyz[9 * i + d]));
                ns++;
            }
        }
        Vox vx = Vox.build(smp, ns, v);
        GlTerrain.Static st = new GlTerrain.Static(xyz, col, nt * 3);
        GlTerrain.Static old = c.st; c.st = st; c.vox = vx; c.builtYaw = yaw; c.builtScale = sc; c.sample = null; if (old != null) old.release();
    }
    static double triArea(float[] p, int i) {
        double ux = p[9 * i + 3] - p[9 * i], uy = p[9 * i + 4] - p[9 * i + 1], uz = p[9 * i + 5] - p[9 * i + 2], wx = p[9 * i + 6] - p[9 * i], wy = p[9 * i + 7] - p[9 * i + 1], wz = p[9 * i + 8] - p[9 * i + 2];
        double ax = uy * wz - uz * wy, ay = uz * wx - ux * wz, az = ux * wy - uy * wx; return 0.5 * Math.sqrt(ax * ax + ay * ay + az * az);
    }
    /** Bod (místně vůči kotvě) v natočeném kvádru s rezervou rr. */
    static boolean inBox(float[] s, int b, double x, double y, double rr) {
        double dx = x - s[7 * b], dy = y - s[7 * b + 1], a = s[7 * b + 6], ca = Math.cos(a), sa = Math.sin(a);
        double lx = dx * ca + dy * sa, ly = -dx * sa + dy * ca;
        return Math.abs(lx) <= s[7 * b + 2] + rr && Math.abs(ly) <= s[7 * b + 3] + rr;
    }
    /** Podlaha z mračna pod bodem (nejvyšší plocha do 0,6 m nad hh) – NaN mimo mračna. */
    double cloudFloor(double ee, double nn, double hh) {
        double best = Double.NaN;
        for (CloudPlace c : cloudPlaces) {
            if (c.hidden) continue;
            if (c.isPark()) {
                float[] sol = c.psol; if (sol == null) continue;
                double[] o = cloudAnchor(c); double x = ee - o[0], y = nn - o[1], half = FpvPark.HALF * c.scale;
                double rot = -c.yaw * D2R, lx = x * Math.cos(rot) + y * Math.sin(rot), ly = -x * Math.sin(rot) + y * Math.cos(rot);
                if (Math.abs(lx) > half || Math.abs(ly) > half) continue;
                double top = hh - o[2] + 0.6, f = 0;                                   // rovná plocha parku
                for (int b = 0; b < c.pnb; b++) if (sol[7 * b + 5] <= top && sol[7 * b + 5] > f && inBox(sol, b, x, y, 0)) f = sol[7 * b + 5];
                if (f <= top && (Double.isNaN(best) || f + o[2] > best)) best = f + o[2];
                continue;
            }
            Vox v = c.vox; if (v == null) continue;
            double[] o = cloudAnchor(c); double x = ee - o[0], y = nn - o[1];
            if (x < v.minX - 0.5 || x > v.maxX + 0.5 || y < v.minY - 0.5 || y > v.maxY + 0.5) continue;
            double f = v.floorBelow(x, y, hh - o[2] + 0.6);
            if (!Double.isNaN(f) && (Double.isNaN(best) || f + o[2] > best)) best = f + o[2];
        }
        return best;
    }
    /** Srážka se zdí / sloupem / stropem mračna (krychle s aspoň dvěma body). */
    boolean hitsCloud(double ee, double nn, double z0, double z1, double rr) {
        for (CloudPlace c : cloudPlaces) {
            if (c.hidden) continue;
            if (c.isPark()) {
                float[] sol = c.psol; if (sol == null) continue;
                double[] o = cloudAnchor(c); double x = ee - o[0], y = nn - o[1], za = z0 - o[2], zb = z1 - o[2];
                if (Math.abs(x) > FpvPark.HALF * c.scale * 1.5 || Math.abs(y) > FpvPark.HALF * c.scale * 1.5) continue;
                for (int b = 0; b < c.pnb; b++) if (zb > sol[7 * b + 4] && za < sol[7 * b + 5] && inBox(sol, b, x, y, rr)) return true;
                continue;
            }
            Vox v = c.vox; if (v == null) continue;
            double[] o = cloudAnchor(c); double x = ee - o[0], y = nn - o[1];
            if (x < v.minX - rr - 1 || x > v.maxX + rr + 1 || y < v.minY - rr - 1 || y > v.maxY + rr + 1 || z0 - o[2] > v.maxZ) continue;
            int x0 = (int) Math.floor((x - rr) / v.v), x1 = (int) Math.floor((x + rr) / v.v), y0 = (int) Math.floor((y - rr) / v.v), y1 = (int) Math.floor((y + rr) / v.v);
            int za = (int) Math.floor((z0 - o[2]) / v.v), zb = (int) Math.floor((z1 - o[2]) / v.v);
            for (int ix = x0; ix <= x1; ix++) for (int iy = y0; iy <= y1; iy++) for (int iz = za; iz <= zb; iz++) if (v.at(ix, iy, iz) >= 2) return true;
        }
        return false;
    }
    // ---------------------------------------------------------------- závod v FPV parku: brány popořadě, čas kola
    int raceNext = -1, raceLaps; long raceStart, lapStart, bestLap; double rpe = Double.NaN, rpn, rpu; CloudPlace racePark;
    void stepRace() {
        planGates();
        CloudPlace pk = null; double bd = 1e9;
        for (CloudPlace c : cloudPlaces) if (c.isPark() && c.pgate != null) { double[] o = cloudAnchor(c); double d = Math.hypot(e - o[0], n - o[1]); if (d < bd) { bd = d; pk = c; } }
        if (pk == null || mode == FREE || camMode(mode) || bd > FpvPark.HALF * pk.scale * 1.6) { racePark = null; rpe = Double.NaN; return; }
        if (racePark != pk) { racePark = pk; raceNext = -1; }
        double[] o = cloudAnchor(pk); float[] g = pk.pgate; int ng = pk.png;
        if (!Double.isNaN(rpe) && Math.abs(e - rpe) + Math.abs(n - rpn) < 30) {
            int want = raceNext < 0 ? 0 : raceNext;
            double gx = o[0] + g[8 * want], gy = o[1] + g[8 * want + 1], gz = o[2] + g[8 * want + 2], nx = g[8 * want + 3], ny = g[8 * want + 4], nz = g[8 * want + 5];
            double s0 = (rpe - gx) * nx + (rpn - gy) * ny + (rpu - gz) * nz, s1 = (e - gx) * nx + (n - gy) * ny + (u - gz) * nz;
            if (s0 < 0 && s1 >= 0) {
                double t = s0 / (s0 - s1), px = rpe + (e - rpe) * t - gx, py = rpn + (n - rpn) * t - gy, pz = rpu + (u - rpu) * t - gz;
                boolean in;
                if (Math.abs(nz) > 0.5) { double rot = -pk.yaw * D2R, lx = px * Math.cos(rot) + py * Math.sin(rot), ly = -px * Math.sin(rot) + py * Math.cos(rot); in = Math.abs(lx) <= g[8 * want + 6] && Math.abs(ly) <= g[8 * want + 7]; }
                else in = Math.abs(-px * ny + py * nx) <= g[8 * want + 6] && Math.abs(pz) <= g[8 * want + 7];
                if (in) {
                    long now = SystemClock.uptimeMillis();
                    if (want == 0) {
                        if (raceNext < 0) { gateSnd(false, false); raceStart = lapStart = now; raceLaps = 0; msg("START! Brána 1/" + ng + " – leť na další (značka na obrazovce)"); }
                        else {
                            long lap = now - lapStart; raceLaps++; lapStart = now; boolean best = bestLap == 0 || lap < bestLap; if (best) bestLap = lap; gateSnd(true, best && raceLaps > 1);
                            msg(String.format(Locale.US, "KOLO %d: %s%s", raceLaps, lapTxt(lap), best ? " – NEJLEPŠÍ!" : " (nejlepší " + lapTxt(bestLap) + ")"));
                        }
                        raceNext = 1 % ng;
                    } else {
                        gateSnd(false, false); msg(String.format(Locale.US, "Brána %d/%d · %s", want + 1, ng, lapTxt(now - lapStart)));
                        raceNext = (want + 1) % ng;
                    }
                }
            }
        }
        rpe = e; rpn = n; rpu = u;
    }
    private long gateAt; private int planOk, planLap; private Object planOf; private boolean planSnd; private double planS;
    /** Zvuk průletu nebo kola v parku; letí-li stroj podle plánu, hlásí brány plán (bývají na stejném místě). */
    private void gateSnd(boolean lap, boolean best) { if (!planSnd) tone(lap, best); }
    private void tone(boolean lap, boolean best) {
        if (audio == null) return; long now = SystemClock.uptimeMillis();
        if (lap) { audio.gateHi = best; audio.lapDone++; } else if (now - gateAt > 200) { audio.gate++; gateAt = now; }
    }
    /** Brány a kola trajektorie z plánovače (i mimo park). */
    private void planGates() {
        RaceFly r = race; Traj.Guide g = trajG; planSnd = trajAp && trajT != null && g != null; if (!planSnd) { planOf = null; return; }
        Object o = r != null ? r : g; int k = r != null ? r.gatesOk : 0, l = r != null ? r.lap + (r.st == 2 ? 1 : 0) : g.loop;
        if (o == planOf) { if (l > planLap) tone(true, r != null && l > 2 && r.lapTime <= r.bestLap); else if (k > planOk) tone(false, false); }
        if (r == null && o == planOf && l == planLap && g.s > planS && trajT.ptS != null) for (int i = Math.min(trajT.ptS.length, trajT.f.pts.size()) - 1; i >= 0; i--) { FlightPlan.P q = trajT.f.pts.get(i); if (q.gate && trajT.ptS[i] > planS && trajT.ptS[i] <= g.s && g.err <= q.gateW / 2) { tone(false, false); break; } }
        planOf = o; planOk = k; planLap = l; planS = g.s;
    }
    static String lapTxt(long ms) { return String.format(Locale.US, "%d:%04.1f", ms / 60000, (ms % 60000) / 1000.0); }
    /** Značka další brány (kroužek s číslem a vzdáleností, mimo obraz šipka u okraje) a čas kola. */
    void drawRace(Canvas cv) {
        CloudPlace pk = racePark; if (pk == null || pk.pgate == null) return;
        int want = raceNext < 0 ? 0 : raceNext; double[] o = cloudAnchor(pk); float[] g = pk.pgate;
        double gx = o[0] + g[8 * want], gy = o[1] + g[8 * want + 1], gz = o[2] + g[8 * want + 2];
        android.graphics.Paint p = cloudPaint; p.setAntiAlias(true);
        float[] q = new float[3]; double dist = Math.sqrt((gx - e) * (gx - e) + (gy - n) * (gy - n) + (gz - u) * (gz - u));
        boolean on = proj(gx, gy, gz, q) && q[0] > 0 && q[0] < W && q[1] > 0 && q[1] < H;
        float x = on ? q[0] : 0, y = on ? q[1] : 0;
        if (!on) {                                                             // mimo obraz: šipka u okraje ve směru brány
            double rel = (Math.atan2(gx - cx, gy - cy) / D2R - cyaw) * D2R;
            x = (float) (W / 2 + Math.sin(rel) * W * 0.42); y = (float) (H / 2 - Math.cos(rel) * H * 0.38);
        }
        p.setStyle(android.graphics.Paint.Style.STROKE); p.setStrokeWidth(3 * d); p.setColor(0xFFFFEA00);
        cv.drawCircle(x, y, 16 * d, p);
        p.setStyle(android.graphics.Paint.Style.FILL); p.setTextSize(13 * d); p.setColor(0xFFFFEA00);
        cv.drawText((want + 1) + "  " + Math.round(dist) + " m", x + 20 * d, y + 5 * d, p);
        if (raceNext >= 0) { p.setTextSize(18 * d); p.setColor(0xFFFFFFFF); cv.drawText(lapTxt(SystemClock.uptimeMillis() - lapStart) + (bestLap > 0 ? "   nejlepší " + lapTxt(bestLap) : ""), W / 2f - 80 * d, 80 * d, p); }
    }

    /** Vstoupit do vloženého mračna (budovy): prostředek na podlahu uprostřed. */
    public void enterCloud(CloudPlace c, int m) {
        double[] o = cloudAnchor(c); double hd = yaw;
        if (c.isPark() && c.park != null) {                                      // FPV park: na startovní ploše čelem k bráně 0
            double rot = -c.yaw * D2R, x = c.park.spawnX * c.scale, y = c.park.spawnY * c.scale;
            o = new double[] { o[0] + x * Math.cos(rot) - y * Math.sin(rot), o[1] + x * Math.sin(rot) + y * Math.cos(rot), o[2] };
            hd = ((c.park.spawnYaw + c.yaw) % 360 + 360) % 360; raceNext = -1;
        } else if (!Double.isNaN(c.spX)) {                                       // uložený spawnpoint uvnitř
            double rot = -c.yaw * D2R, x = c.spX * c.scale, y = c.spY * c.scale;
            double[] ll = llOf(o[0] + x * Math.cos(rot) - y * Math.sin(rot), o[1] + x * Math.sin(rot) + y * Math.cos(rot));
            placingCloud = null;
            prepareAtAlt(m, ll[0], ll[1], ((c.spYaw + c.yaw) % 360 + 360) % 360, o[2] + c.spZ * c.scale);
            msg("Spawnpoint v „" + c.name + "“ – " + MODE_NAME[m]); return;
        }
        double[] ll = llOf(o[0], o[1]);
        placingCloud = null;
        prepareAt(m, rcType, ll[0], ll[1], hd);
        msg("Uvnitř „" + c.name + "“ – " + MODE_NAME[m]);
    }
    public abstract void prepareAt(int m, int rcT, double la, double lo, double hdg);
    abstract void prepareAtAlt(int m, double la, double lo, double hdg, double alt);

    // ---------------------------------------------------------------- krajina z modelu / mračna: najet do ní, terén pod ní snížit
    static final class Land { double ox, oy, oz; Vox v; }
    volatile List<Land> landSnap = new ArrayList<Land>(); volatile int landVer;
    String landSig = "";
    /** Plochá a velká (≥ 20 m) = krajina, ne budova. */
    static boolean landscape(Vox v) { if (v == null) return false; double w = v.maxX - v.minX, h = v.maxY - v.minY; return w >= 20 && h >= 20 && v.maxZ <= 0.5 * Math.max(w, h); }
    void landTick() {
        StringBuilder sg = new StringBuilder(); List<Land> l = new ArrayList<Land>();
        for (CloudPlace c : cloudPlaces) {
            if (c.hidden || c.isPark() || !landscape(c.vox)) continue;
            double[] o = cloudAnchor(c); Land a = new Land(); a.ox = o[0]; a.oy = o[1]; a.oz = o[2]; a.v = c.vox; l.add(a);
            sg.append(System.identityHashCode(c.vox)).append(',').append(Math.round(o[0] * 10)).append(',').append(Math.round(o[1] * 10)).append(',').append(Math.round(o[2] * 10)).append(';');
            if (!c.landFit && c.vox != null) { c.landFit = true; fitLand(c); saveCloudPlaces(); }
        }
        String s2 = sg.toString();
        if (!s2.equals(landSig)) { landSig = s2; landSnap = l; landVer++; }
    }
    boolean inLand(double ee, double nn) {
        for (Land a : landSnap) { double x = ee - a.ox, y = nn - a.oy; if (x >= a.v.minX && x <= a.v.maxX && y >= a.v.minY && y <= a.v.maxY && !Double.isNaN(a.v.floorBelow(x, y, 1e5))) return true; }
        return false;
    }
    boolean landTouches(double e0, double n0, double L) {
        for (Land a : landSnap) if (e0 + L >= a.ox + a.v.minX && e0 <= a.ox + a.v.maxX && n0 >= a.oy + a.v.minY && n0 - L <= a.oy + a.v.maxY) return true;
        return false;
    }
    /** Terén pod krajinným modelem o kousek pod jeho povrch (model ho jinak prorazí). */
    static double landCut(Land a, double ee, double nn, double t) {
        double x = ee - a.ox, y = nn - a.oy;
        if (x < a.v.minX || x > a.v.maxX || y < a.v.minY || y > a.v.maxY) return t;
        double f = a.v.floorBelow(x, y, 1e5);
        return Double.isNaN(f) ? t : Math.min(t, a.oz + f - 0.25);
    }
    /** Výšku krajiny sladit s terénem: medián rozdílu na okrajích (najede se do ní bez schodu). */
    public void fitLand(CloudPlace c) {
        Vox v = c.vox; if (v == null) return;
        double[] o = cloudAnchor(c); List<Double> d = new ArrayList<Double>();
        for (int i = 0; i <= 40; i++) for (int s3 = 0; s3 < 4; s3++) {
            double t = i / 40.0, in = 1.5;
            double x = s3 < 2 ? v.minX + (v.maxX - v.minX) * t : s3 == 2 ? v.minX + in : v.maxX - in, y = s3 >= 2 ? v.minY + (v.maxY - v.minY) * t : s3 == 0 ? v.minY + in : v.maxY - in;
            double f = v.floorBelow(x, y, 1e5); if (Double.isNaN(f)) continue;
            double g = groundRaw(o[0] + x, o[1] + y); if (Double.isNaN(g)) continue;
            d.add(g - (o[2] + f));
        }
        if (d.size() < 8) return;
        Collections.sort(d); double md = d.get(d.size() / 2);
        if (Math.abs(md) < 30) { c.alt += md; msg(String.format(Locale.US, "„%s“ sladěno s terénem (%+.1f m) – najeď do něj autem nebo pěšky", c.name, md)); }
    }
    /** Teleport vedle modelu (na okraj, čelem k němu). */
    public void besideCloud(CloudPlace c, int m) {
        double[] o = cloudAnchor(c); Vox v = c.vox;
        double r = v != null ? Math.max(Math.max(-v.minX, v.maxX), Math.max(-v.minY, v.maxY)) + 6 : 25;
        double a = Math.atan2(cx - o[0], cy - o[1]);
        double pe = o[0] + Math.sin(a) * r, pn = o[1] + Math.cos(a) * r;
        double[] ll = llOf(pe, pn); placingCloud = null;
        prepareAt(m, rcType, ll[0], ll[1], (a / D2R + 180 + 360) % 360);
        msg("U „" + c.name + "“ – " + MODE_NAME[m]);
    }
    /** Spawnpoint uvnitř modelu = kde teď jsem (poloha, výška, kurz). */
    public boolean setCloudSpawn(CloudPlace c) {
        double[] o = cloudAnchor(c); double rot = c.yaw * D2R, x = e - o[0], y = n - o[1];
        c.spX = (x * Math.cos(rot) - y * Math.sin(rot)) / c.scale; c.spY = (x * Math.sin(rot) + y * Math.cos(rot)) / c.scale;
        c.spZ = (u - o[2]) / c.scale; c.spYaw = ((yaw - c.yaw) % 360 + 360) % 360; saveCloudPlaces(); return true;
    }

    // ---------------------------------------------------------------- spawnpointy (místa k teleportu)
    public static final class Spawn { public String name; public double lat, lon, alt, yaw; public int mode; }
    public final List<Spawn> spawns = new ArrayList<Spawn>();
    void loadSpawns() {
        spawns.clear();
        try { org.json.JSONArray a = new org.json.JSONArray(prefs.getString("sim.spawns", "[]"));
            for (int i = 0; i < a.length(); i++) { org.json.JSONObject o = a.getJSONObject(i); Spawn s3 = new Spawn(); s3.name = o.optString("name", "Místo"); s3.lat = o.getDouble("lat"); s3.lon = o.getDouble("lon"); s3.alt = o.optDouble("alt", Double.NaN); s3.yaw = o.optDouble("yaw", 0); s3.mode = o.optInt("mode", CAR); spawns.add(s3); }
        } catch (Exception ex) { }
    }
    public void saveSpawns() {
        try { org.json.JSONArray a = new org.json.JSONArray();
            for (Spawn s3 : spawns) { org.json.JSONObject o = new org.json.JSONObject().put("name", s3.name).put("lat", s3.lat).put("lon", s3.lon).put("yaw", s3.yaw).put("mode", s3.mode); if (!Double.isNaN(s3.alt)) o.put("alt", s3.alt); a.put(o); }
            prefs.edit().putString("sim.spawns", a.toString()).commit();
        } catch (Exception ex) { }
    }
    public Spawn spawnHere(String name) {
        Spawn s3 = new Spawn(); double[] ll = llOf(e, n); s3.lat = ll[0]; s3.lon = ll[1]; s3.yaw = yaw; s3.mode = mode == FREE ? CAR : mode; s3.name = name;
        s3.alt = u - groundRaw(e, n) > 0.8 ? u : Double.NaN;                     // v patře / na střeše / v modelu: výška
        spawns.add(s3); saveSpawns(); return s3;
    }
    public void goSpawn(Spawn s3, int m) {
        placingCloud = null;
        if (Double.isNaN(s3.alt)) prepareAt(m, rcType, s3.lat, s3.lon, s3.yaw); else prepareAtAlt(m, s3.lat, s3.lon, s3.yaw, s3.alt);
        msg("Spawnpoint „" + s3.name + "“ – " + MODE_NAME[m]);
    }
    /** Přesná inverze {@link #en}: (e, n) → {lat, lon}. */
    public double[] llOf(double ee, double nn) {
        double la = lat(nn), lo = lon(ee);
        for (int i = 0; i < 5; i++) { double[] q = en(la, lo); la += (nn - q[1]) / 111320.0; lo += (ee - q[0]) / (111320.0 * Math.cos(la * D2R)); }
        return new double[] { la, lo };
    }
    /** Kam se dívá kamera: první bod na terénu nebo střeše (do 600 m), jinak 25 m před kamerou na zemi. */
    public double[] lookPoint() {
        double cp = Math.cos(cpitch * D2R), dx = cp * Math.sin(cyaw * D2R), dy = cp * Math.cos(cyaw * D2R), dz = Math.sin(cpitch * D2R);
        for (double t = 1; t < 600; t += t < 50 ? 0.5 : 2) {
            double x = cx + dx * t, y = cy + dy * t, z = cz + dz * t;
            if (z <= ground(x, y)) return new double[] { x, y };
        }
        double x = cx + Math.sin(cyaw * D2R) * 25, y = cy + Math.cos(cyaw * D2R) * 25;
        return new double[] { x, y };
    }
    /** Postaví model tam, kam se díváš, natočený čelem ke kameře; uloží do Nemovitostí (je pak i v mapě). */
    public void placeAtCamera(Props.Prop p) {
        double[] q = lookPoint(), ll = llOf(q[0], q[1]);
        p.lat = ll[0]; p.lon = ll[1]; p.yaw = (cyaw + 180) % 360; if (Double.isNaN(p.alt)) p.alt = 0;
        placing = p; placingCloud = null; PropertyActivity.store(getContext()).save(p);
        msg("Model „" + p.name + "“ vložen – otáčej / posouvej tlačítky dole, Hotovo uloží");
    }
    /** Posun vkládaného modelu: otočení [°], dopředu / doprava vůči kameře [m], výška [m]. */
    public void nudgePlacing(double rot, double fwd, double right, double up) {
        CloudPlace cp = placingCloud;
        if (cp != null) {
            double[] o = en(cp.lat, cp.lon); double s = Math.sin(cyaw * D2R), c = Math.cos(cyaw * D2R);
            double[] ll = llOf(o[0] + fwd * s + right * c, o[1] + fwd * c - right * s);
            cp.lat = ll[0]; cp.lon = ll[1]; cp.yaw = ((cp.yaw + rot) % 360 + 360) % 360; cp.alt += up; saveCloudPlaces(); postInvalidate();
            return;
        }
        Props.Prop p = placing; if (p == null) return;
        double[] o = en(p.lat, p.lon);
        double s = Math.sin(cyaw * D2R), c = Math.cos(cyaw * D2R);
        double[] ll = llOf(o[0] + fwd * s + right * c, o[1] + fwd * c - right * s);
        p.lat = ll[0]; p.lon = ll[1]; p.yaw = ((p.yaw + rot) % 360 + 360) % 360; p.alt += up;
        PropertyActivity.store(getContext()).save(p);
    }

    /** Přesná inverze en() (Mercator jako mapa): dřív se počítalo lineárně od startu a body dál od místa startu simulace se ukazovaly o metry vedle. */
    double lat(double nn) { double N = 256.0 * (1 << OsmLayer.ZW), wy = oy - nn * k20, t = 4 * Math.PI * (0.5 - wy / N); return Math.toDegrees(Math.asin(Math.tanh(t / 2))); }
    double lon(double ee) { double N = 256.0 * (1 << OsmLayer.ZW), wx = ox + ee * k20; return wx / N * 360 - 180; }

    public void reset(boolean airborne) {
        e = n = 0;
        if (mode == FREE) { cz = ground(0, 0) + 60; cx = cy = 0; cpitch = -20; }
        place(airborne || airplane() && !rcModel() && !groundStart);
        groundStart = false;
        msg(airplane() && !onGround ? (mode == JET ? "Stíhačka za letu" : rcModel() ? modeName() + " za letu" : "Letadlo za letu") : airborne ? "Start ve vzduchu" : "Start");
    }

    /** Letadlo jednou na zemi (volba v Resetu). */
    public boolean groundStart;
    /** Obrácená výškovka letadel (páčka nahoru = nos nahoru, jako v některých hrách). */
    public boolean invPitch;
    /** Stíhačka: podvozek (cíl) a jeho poloha 0 zasunutý … 1 venku. */
    public boolean gearDown = true; public double gearPos = 1;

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

    /** Multiplayer: vlastní rychlost (v, s, nahoru m/s) a příznaky hry pro ostatní hráče; doplňuje SimCoop. */
    double[] mpVel() { return new double[] { 0, 0, 0 }; }
    int mpFlags() { return 0; }

    void msg(String s) { msg = s; msgUntil = SystemClock.uptimeMillis() + 3000; }

    // ------------------------------------------------------------ fyzika

    double clamp(double v, double a, double b) { return v < a ? a : v > b ? b : v; }

    /** Narazi telo v (ee, nn) v rozsahu vysek [z0, z1] do budovy? (polomer rr) */
    List<OsmLayer.Tile> nearTiles;
    long nearAt = -1, nearMs; double nearX, nearY;

    /** Povrch pod autem z OSM silnic: {přilnavost μ, valivý odpor}. Asfalt 1,25 (sportovní pneu za sucha), štěrk/polní cesta 0,85, tráva a pole 0,6. */
    double[] surfaceGrip(double ee, double nn) {
        RnHold rh = rnOk();
        if (rh != null) {
            RoadNet.Q q = rh.net.probe(ee, nn, groundRaw(ee, nn), new RoadNet.Q());
            if (q.type == RoadNet.ROAD) return new double[] { 1.25, 0.011 };
            if (q.type != RoadNet.OUT) return new double[] { 1.1, 0.012 };                 // chodník, parkoviště, náměstí
            if (q.alpha > 0.6) return new double[] { 0.95, 0.018 };                       // krajnice, násyp
        }
        if (osm == null) return new double[] { 1.1, 0.013 };
        double x = wx(ee), y = wy(nn), best = 1e9; int bk = 9;
        List<OsmLayer.Tile> ts = osm.around(x, y, 40 * k20);
        if (ts.isEmpty()) return new double[] { 1.1, 0.013 };              // mapa ještě není načtená
        for (OsmLayer.Tile t : ts) for (OsmLayer.Road r : t.r) {
            double m = (r.w / 2 + 4) * k20;
            if (x < r.x0 - m || x > r.x1 + m || y < r.y0 - m || y > r.y1 + m) continue;
            for (int i = 0; i + 1 < r.x.length; i++) {
                double ax = r.x[i], ay = r.y[i], bx = r.x[i + 1], by = r.y[i + 1], dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
                double tt = L2 > 0 ? Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / L2)) : 0;
                double dd = Math.hypot(x - ax - tt * dx, y - ay - tt * dy) / k20 - r.w / 2;
                if (dd < best) { best = dd; bk = r.kind; }
            }
        }
        if (best <= 0.4) return bk <= 4 ? new double[] { 1.25, 0.011 } : bk == 5 ? new double[] { 0.85, 0.02 } : new double[] { 1.0, 0.014 };
        if (best <= 1.6) return new double[] { 0.95, 0.018 };               // krajnice
        return new double[] { 0.6, 0.045 };                                  // tráva, pole
    }

    final java.util.ArrayList<Integer> treeTmp = new java.util.ArrayList<Integer>();
    /** Srážka se stromem: kmen (válec) a koruna (zmenšený válec od nasazení koruny po vršek). */
    boolean hitsTree(double ee, double nn, double z0, double z1, double rr) {
        SimTrees t = trees; if (!treesOn || t == null || t.n == 0) return false;
        double x = ee * k20 + ox, y = oy - nn * k20;
        t.near(x, y, (rr + 8) * k20, treeTmp);
        RnHold rh = rnOk();
        for (int q : treeTmp) {
            double d = Math.hypot(t.wx[q] - x, t.wy[q] - y) / k20; if (d > rr + t.r[q] + 0.5) continue;
            if (rh != null && rh.net.paved(be(t.wx[q]), bn(t.wy[q]), 0.4)) continue;
            double g = ground(be(t.wx[q]), bn(t.wy[q])), top = g + t.h[q], cb = g + t.crownBase(q);
            double trunk = 0.14 + 0.018 * t.h[q];
            if (d < trunk + rr && z0 < top && z1 > g) return true;
            if (d < t.r[q] * 0.7 + rr && z1 > cb && z0 < top) return true;
        }
        return false;
    }

    boolean hitsBuilding(double ee, double nn, double z0, double z1, double rr) {
        if (hitsTree(ee, nn, z0, z1, rr)) return true;
        if (hitsParked(ee, nn, z0, z1, rr)) return true;
        if (!cloudPlaces.isEmpty() && hitsCloud(ee, nn, z0, z1, rr)) return true;
        if (!bldOn) return false;
        double x = wx(ee), y = wy(nn), r = rr * k20;
        if (nearTiles == null || Math.abs(x - nearX) > 300 * k20 || Math.abs(y - nearY) > 300 * k20
                || nearAt != lastT && (Math.abs(x - nearX) + Math.abs(y - nearY) > 60 * k20 || SystemClock.uptimeMillis() - nearMs > 700)) {
            nearAt = lastT; nearX = x; nearY = y; nearMs = SystemClock.uptimeMillis(); nearTiles = osm.around(x, y, 450 * k20);   // dlaždice kolem: po posunu, pro vzdálený dotaz, nebo 1,4× za s (donačtené)
        }
        if (hitsProp(ee, nn, z0, z1, rr)) return true;
        double cell = 32 * k20; int ci0 = (int) Math.floor((x - r) / cell), ci1 = (int) Math.floor((x + r) / cell), cj0 = (int) Math.floor((y - r) / cell), cj1 = (int) Math.floor((y + r) / cell);
        for (OsmLayer.Tile t : nearTiles) {
            OsmLayer.BldGrid gi = t.grid(cell);
            for (int ci = ci0; ci <= ci1; ci++) for (int cj = cj0; cj <= cj1; cj++) {
            int[] ids = gi.at(ci, cj); if (ids == null) continue;
            for (int q = 1; q <= ids[0]; q++) {
            OsmLayer.Bld b = t.b.get(ids[q]);
            if (x < b.x0 - r || x > b.x1 + r || y < b.y0 - r || y > b.y1 + r) continue;
            if (inProp((b.cx - ox) / k20, -(b.cy - oy) / k20, 0) != null) continue;          // misto ni model nemovitosti
            double base = OsmLayer.base(b, dem);
            if (Double.isNaN(base)) base = ground((b.cx - ox) / k20, -(b.cy - oy) / k20);
            if (z1 < base + b.minH || z0 > base + b.h) continue;
            if (OsmLayer.inside(b, x, y) || OsmLayer.inside(b, x + r, y) || OsmLayer.inside(b, x - r, y) || OsmLayer.inside(b, x, y + r) || OsmLayer.inside(b, x, y - r)) return true;
            } } }
        return false;
    }

    /** Po havarii: v miste nehody (letadlo znovu za letu 300 m nad terenem; v budove -> na start). */
    void recover() {
        double g = ground(e, n);
        if (hitsBuilding(e, n, g, g + 1, size() * 0.5)) { e = n = 0; }
        place(airplane());
        msg("Obnoveno");
    }

    void crash(String why) {
        if (crashed) return;
        crashed = true; crashAt = SystemClock.uptimeMillis();
        if (audio != null) audio.bang++;
        ve_ = vn_ = vu_ = 0; spd = 0; pcar = null;
        msg(why + " – reset za 2 s");
    }

    float lx, ly, rx, ry;
    /** Fyzicky ovladac MAROS RC Remote (bezi, dokud je simulace na obrazovce); dotyk na packe ma prednost. */
    public final RcInput rcIn = new RcInput(); private boolean rcOn;
    private void rcSticks() {
        boolean on = rcIn.active(), touch = joyL != null && joyL.isActive() || joyR != null && joyR.isActive();
        if (on != rcOn) { rcOn = on; msg(on ? "Řídí ovladač " + rcIn.name : "Ovladač RC se odpojil"); if (!on && joyL != null && joyL.holdY) joyL.setY(-1); }
        if (!on || touch || camMode(mode)) return;
        boolean gr = mode == ROBOT || mode == RC || mode == CAR || mode == BIKE || mode == MOTO || mode == WALK || mode == FREE;
        float[] s = rcIn.sticks(gr, airplane(), mode == DRONE && fpv); lx = s[0]; ly = s[1]; rx = s[2]; ry = s[3]; if (s[4] >= 0) leverMoved(s[4]);
    }
    /** Sahá pilot na řízení? Plyn, který zůstává stát (FPV páčka, potenciometr ovladače RC), se počítá jen při pohybu – jeho klidová poloha není nula. */
    private float thrRef = Float.NaN;
    private boolean pilotMoves() {
        boolean held = mode == DRONE && fpv || rcOn, t;
        if (held) { t = joyL != null && joyL.isActive(); if (Float.isNaN(thrRef)) thrRef = ly; if (Math.abs(ly - thrRef) > 0.08) { thrRef = ly; t = true; } } else { thrRef = Float.NaN; t = Math.abs(ly) > 0.08; }
        t |= Math.abs(lx) + Math.abs(rx) + Math.abs(ry) > 0.08;
        // převzetí závodního dronu za letu: plyn na visení, jinak by s páčkou dole hned spadl
        if (t && race != null && race.st > 0 && trajAp && !onGround && !rcOn && joyL != null && !joyL.isActive() && ly < -0.9f && SystemClock.uptimeMillis() - manualAt > 3000) { joyL.setY(-0.42f); thrRef = ly = -0.42f; }
        return t;
    }
    float slip;

    void step(double dt) {
        wheelOdo += (onGround || mode == CAR || mode == RC || mode == ROBOT ? spd : 0) * dt;
        if (joyL != null) { boolean h = mode == DRONE && fpv; if (h != joyL.holdY) { joyL.holdY = h; joyL.setY(h ? -1 : 0); } }   // FPV: plyn zůstane, start na nule
        lx = joyL != null ? joyL.getX1() : 0; ly = joyL != null ? joyL.getY1() : 0;
        rx = joyR != null ? joyR.getX1() : 0; ry = joyR != null ? joyR.getY1() : 0;
        rcSticks();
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
        if (pilotMoves()) manualAt = SystemClock.uptimeMillis();
        if (trajT != null && mode != FREE) trajTick(dt); else trajV = null;
        if (route != null && routeAp && rf != null && mode != FREE && gpsSim == null) routeAutopilot();
        if (gpsSim != null && mode != FREE) gpsSimTick(dt);
        if (fenceTry && mode != FREE) fenceTick();
        replayTick(dt);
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
        animPhase = (animPhase + Math.abs(spd) * dt / (mode == BIKE ? 5.0 : 0.7 * (1 + Math.max(0, Math.abs(spd) - 1.6) / 3.2)) * Math.PI * (mode == BIKE ? 2 : 1)) % (Math.PI * 2);   // při běhu delší krok
        double at = mode == WALK ? Math.min(1, Math.abs(spd) / 1.1) : 0;
        animAmp += (at - animAmp) * Math.min(1, dt * 6);
        stepShots(dt);
    }

    void stepFree(double dt) {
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

    /** Vrtulnik: leva paka = kolektiv (stoupani) a pedaly (otaceni), prava = cyklika (klopeni, naklon); v zatacce se stoci sam. */
    double rotorPh, rotorRps;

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

    double rpE = Double.NaN, rpN, rpU;

    double sYaw = Double.NaN, sPitch, sRoll;

    /** Kamera zadana zemepisne a natocenim (vyhlazene, at sum senzoru obrazem necuka). */
    void geoCam(double la, double lo, double hAbove, double yw, double pt2, double rl, double dt) {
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

    void lookAt(double pe, double pn, double pu) {
        double hd = Math.hypot(pe - cx, pn - cy);
        cyaw = Math.atan2(pe - cx, pn - cy) / D2R;
        cpitch = Math.atan2(pu - cz, Math.max(0.01, hd)) / D2R;
        croll = 0;
    }

    void wait(String s) { if (now() - msgUntil > -2500) msg(s); }

    void camera(double dt) {
        if (mapPick && rpFollow && replay != null && rpCur != null && !Double.isNaN(rpCur.lat)) { double[] q = en(rpCur.lat, rpCur.lon); cx = q[0]; cy = q[1]; }
        if (mapPick) { cyaw = 0; cpitch = -89.5; croll = 0; double g = ground(cx, cy); cz = (Double.isNaN(g) ? 0 : g) + mapH; return; }   // plánovač: mapa shora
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
            cyaw = yaw; cpitch = mode == WALK ? -lookPitch : pitch + (mode == DRONE ? (fpv ? 25 : 0) : mode == CAR ? -4 : -3); croll = roll;
            if (mode != WALK) {                                               // rozhlédnutí tahem, po puštění hlava zpět dopředu
                if (!gTouch && (SystemClock.uptimeMillis() - gTouchT) > 900) { double k = 1 - Math.exp(-dt / 0.3); lookOffY -= lookOffY * k; lookOffP -= lookOffP * k; }
                cyaw = (cyaw + lookOffY + 360) % 360; cpitch = clamp(cpitch + lookOffP, -85, 85);
            }
            return;
        }
        double dist, hgt, yw;
        double vv = mode == DRONE || mode == HELI ? Math.hypot(Math.hypot(ve_, vn_), vu_) : Math.max(Math.abs(spd), Math.hypot(ve_, vn_));
        double sinceT = (SystemClock.uptimeMillis() - gTouchT) / 1000.0;
        gFov += ((view == 1 ? 30 : 30 + Math.min(7, vv * 0.09)) - gFov) * (1 - Math.exp(-dt / 0.6));   // rychlost = širší záběr (jako v GTA)
        if (Double.isNaN(chaseYaw) || Math.abs(e - cx) + Math.abs(n - cy) > 500) chaseYaw = yaw;
        if (view == 4) {                                                      // shora: nad objektem, sever podle směru jízdy
            chaseYaw = (chaseYaw + wrap180(yaw - chaseYaw) * (1 - Math.exp(-dt / 0.5)) + 360) % 360;
            double base = mode == HELI ? 20 : mode == PLANE ? 22 : mode == CAR ? 9.5 : mode == DRONE ? 2.2 : mode == WALK ? 3.4 : mode == BIKE ? 4.2 : mode == MOTO ? 5 : mode == JET ? 36 : Math.max(1.4, sz * 3.2);
            double th = Math.max(8, base * 3.4) * gZoom * (1 + Math.min(1.2, vv / 35));
            if (gTopH < 0) gTopH = th; gTopH += (th - gTopH) * (1 - Math.exp(-dt / 0.8));
            double a4 = 1 - Math.exp(-dt / 0.15); if (Math.abs(e - cx) + Math.abs(n - cy) > 500) a4 = 1;
            double ty4 = chaseYaw + gOff;
            double lead = Math.min(gTopH * 0.35, vv * 0.6);                      // kousek dopředu, ať je vidět, kam jedeš
            double fe = e + lead * Math.sin(ty4 * D2R), fn = n + lead * Math.cos(ty4 * D2R);
            cx += (fe - 0.05 * Math.sin(ty4 * D2R) - cx) * a4; cy += (fn - 0.05 * Math.cos(ty4 * D2R) - cy) * a4; cz += (u + gTopH - cz) * a4;
            cz = Math.max(cz, ground(cx, cy) + 2);
            cyaw = (ty4 + 360) % 360; cpitch = -88; croll = 0;
            if (!gTouch && sinceT > 1.5) gOff -= wrap180(gOff) * (1 - Math.exp(-dt / 0.7));
            return;
        }
        if (view == 2) {
            if (orbDist < 0) orbDist = Math.max(2, sz * 3);
            dist = orbDist * Math.cos(orbPitch * D2R); hgt = orbDist * Math.sin(orbPitch * D2R); yw = orbYaw;
        } else if (mode != WALK) {                                            // GTA: za objektem, tah = obíhání (i nahoru), po puštění se za jízdy vrátí za objekt, při stání obíhá
            double R0 = mode == HELI ? 20 : mode == PLANE ? 22 : mode == CAR ? 9.5 : mode == DRONE ? 2.2 : mode == BIKE ? 4.2 : mode == MOTO ? 5 : mode == JET ? 36 : Math.max(1.4, sz * 3.2);
            if (mk < 1) R0 = Math.max(2.2, R0 * mk * 1.4);
            if (view == 3) R0 *= 1.9;
            double el0 = Math.atan(airplane() ? 0.22 : 0.38) / D2R + (view == 3 ? 4 : 0);
            boolean moving = vv > 1.2;
            if (gTouch) gIdle = 0;
            else {
                gIdle = moving ? 0 : gIdle + dt;
                if (gIdle > 4 && sinceT > 3) {                                // stojíš: kamera pomalu obíhá (filmový záběr)
                    gOff = wrap180(gOff + 9 * dt);
                    double elI = el0 + 8; gPitch = (Double.isNaN(gPitch) ? el0 : gPitch) + (elI - (Double.isNaN(gPitch) ? el0 : gPitch)) * (1 - Math.exp(-dt / 3));
                } else if (moving && sinceT > (gIdle > 0 ? 0 : 1.1)) {        // jedeš: plynule zpět za objekt (rychleji, čím rychleji jedeš)
                    double k = 1 - Math.exp(-dt / Math.max(0.35, 1.3 - vv * 0.04));
                    gOff -= wrap180(gOff) * k;
                    if (!Double.isNaN(gPitch)) { gPitch += (el0 - gPitch) * k; if (Math.abs(gPitch - el0) < 0.3) gPitch = Double.NaN; }
                }
            }
            double kY = vv > 0.5 ? 1 - Math.exp(-dt / Math.max(0.12, 0.35 - vv * 0.006)) : 1 - Math.exp(-dt / 1.2);   // za jízdy drží směr, při stání skoro ne
            chaseYaw = (chaseYaw + wrap180(yaw - chaseYaw) * kY + 360) % 360;
            double el = Double.isNaN(gPitch) ? el0 : gPitch;
            double R = R0 * gZoom * (1 + Math.min(0.3, vv / 110));
            yw = chaseYaw + gOff;
            double txx = e - R * Math.cos(el * D2R) * Math.sin(yw * D2R), tyy = n - R * Math.cos(el * D2R) * Math.cos(yw * D2R), tzz = u + eye + R * Math.sin(el * D2R);
            double fr = camClear(e, n, u + eye, txx, tyy, tzz);               // dům za objektem: kamera se přiblíží (nejde skrz zeď)
            double Rt = R * fr;
            if (gR < 0 || Rt < gR) gR = Rt; else gR += (Rt - gR) * (1 - Math.exp(-dt / 0.6));
            dist = gR * Math.cos(el * D2R); hgt = gR * Math.sin(el * D2R);
            double tx = e - dist * Math.sin(yw * D2R), ty = n - dist * Math.cos(yw * D2R), tz = u + eye + hgt;
            double a = 1 - Math.exp(-dt / (gTouch || gIdle > 4 ? 0.05 : 0.11));
            if (Math.abs(tx - cx) + Math.abs(ty - cy) > 500) a = 1;
            cx += (tx - cx) * a; cy += (ty - cy) * a; cz += (tz - cz) * a;
            cz = Math.max(cz, ground(cx, cy) + 0.3);
            double lz = u + eye * 0.7, hd = Math.hypot(e - cx, n - cy);
            cyaw = Math.atan2(e - cx, n - cy) / D2R;
            cpitch = Math.atan2(lz - cz, Math.max(0.01, hd)) / D2R;
            croll = 0;
            return;
        } else {
            dist = mode == HELI ? 20 : mode == PLANE ? 22 : mode == CAR ? 9.5 : mode == DRONE ? 2.2 : mode == WALK ? 3.4 : mode == BIKE ? 4.2 : mode == MOTO ? 5 : mode == JET ? 36 : Math.max(1.4, sz * 3.2);
            if (mk < 1) dist = Math.max(2.2, dist * mk * 1.4);                  // RC model: kamera blíž
            hgt = dist * (airplane() ? 0.22 : 0.38);
            if (mode == WALK) { double el = clamp(lookPitch + 6, -35, 75) * D2R; hgt = dist * Math.sin(el); dist *= Math.cos(el); }   // tah nahoru/dolu = vyska pohledu
            chaseYaw = (chaseYaw + (((yaw - chaseYaw + 540) % 360) - 180) * (1 - Math.exp(-dt / 0.18)) + 360) % 360;   // drzi smer vozidla
            yw = chaseYaw;
            if (view == 3) { dist *= 1.8; hgt *= 1.8; }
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

    void setupCam() {
        sY = Math.sin(cyaw * D2R); cY = Math.cos(cyaw * D2R); sP = Math.sin(cpitch * D2R); cP = Math.cos(cpitch * D2R);
        sR = Math.sin(croll * D2R); cR = Math.cos(croll * D2R);
        F = (H / 2.0) / Math.tan((mode == OPCAM || mode == MODCAM ? 24 : mode == FREE || camMode(mode) ? 30 : gFov) * D2R);      // telefonni kamery maji uzsi zaber
    }

    final float[] pt = new float[3];

    /** Bod (vychod, sever od startu, vyska n. m.) na obrazovku; false = za kamerou. */
    boolean proj(double ee, double nn, double hh, float[] out) {
        double dx = ee - cx, dy = nn - cy, dz = hh - cz;
        double zc = dx * sY * cP + dy * cY * cP + dz * sP;
        if (zc < 0.08) return false;
        double x = dx * cY - dy * sY, y = -dx * sY * sP - dy * cY * sP + dz * cP;
        double X = F * x / zc, Y = F * y / zc;
        double Xr = X * cR - Y * sR, Yr = X * sR + Y * cR;
        out[0] = (float) (W / 2.0 + Xr); out[1] = (float) (H / 2.0 - Yr); out[2] = (float) zc;
        return true;
    }

    static final double NEAR = 0.08;

    /** Do souradnic kamery: {vpravo, nahoru, hloubka}. */
    void toCam(double ee, double nn, double hh, double[] o, int k) {
        double dx = ee - cx, dy = nn - cy, dz = hh - cz;
        o[k + 2] = dx * sY * cP + dy * cY * cP + dz * sP;
        o[k] = dx * cY - dy * sY; o[k + 1] = -dx * sY * sP - dy * cY * sP + dz * cP;
    }

    /** Z kamery na obrazovku (hloubka musi byt >= NEAR). */
    void scr(double x, double y, double z, float[] out, int k) {
        double X = F * x / z, Y = F * y / z;
        out[k] = (float) (W / 2.0 + X * cR - Y * sR); out[k + 1] = (float) (H / 2.0 - (X * sR + Y * cR));
    }

    // ---- hrubý hloubkovy buffer terenu (1 bunka = ZS px): co je za kopcem, se nekresli
    static final int ZS = 8;
    float[] zb = new float[0];
    int zw, zh;

    void zbReset() {
        zw = W / ZS + 1; zh = H / ZS + 1;
        if (zb.length < zw * zh) zb = new float[zw * zh];
        java.util.Arrays.fill(zb, 0, zw * zh, Float.MAX_VALUE);
    }

    /** Trojuhelnik terenu do hloubkoveho bufferu (interpolace 1/z). */
    void zbTri(float x0, float y0, double z0, float x1, float y1, double z1, float x2, float y2, double z2) {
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
    boolean hidden(float sx, float sy, double z) {
        if (sx < 0 || sy < 0 || sx >= W || sy >= H || zb.length == 0) return false;
        int c0 = (int) (sx / ZS), r0 = (int) (sy / ZS);
        float t = zb[r0 * zw + c0];
        if (t == Float.MAX_VALUE) return false;
        return z > t * 1.05 + 6;
    }

    /** Projekce s kontrolou zakryti terenem. */
    boolean projVis(double ee, double nn, double hh, float[] out) {
        return proj(ee, nn, hh, out) && !hidden(out[0], out[1], out[2]);
    }

    // ---- mnohouhelnik orezany predni rovinou kamery -> Path (budovy blizko kamery nezmizi)
    double[] pc = new double[96], qc = new double[96];
    final float[] sp2 = new float[2];

    /** Body (e, n, h) -> orezany mnohouhelnik v pth; false = cely za kamerou. maxZ = nejvzdalenejsi hloubka. */
    boolean polyPath(double[] es, double[] ns, double[] hs, int k) {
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

    boolean projDir(double az, double el, float[] out) {
        double far = 1e6;
        return proj(cx + far * Math.cos(el * D2R) * Math.sin(az * D2R), cy + far * Math.cos(el * D2R) * Math.cos(az * D2R), cz + far * Math.sin(el * D2R), out);
    }

    // ------------------------------------------------------------ dotyk: tazeni = rozhled / obihani, dva prsty = vzdalenost

    float tx0, ty0; double pd0 = -1;

    // ------------------------------------------------------------ klikání bodů (plánovač tras): na zem v simulaci (3D) nebo na mapě shora (2D)
    public interface TapSink { void tap(double e, double n, double lat, double lon); }
    public volatile TapSink tapSink;
    public volatile boolean mapPick; public double mapH = 120; private double[] mapSave; private int mapSaveMode;
    private float tapX0, tapY0; private long tapT0; private boolean tapMoved;
    /** 2D mapa shora (ortofoto pod kamerou): tah = posun, dva prsty = přiblížení, klepnutí = bod. */
    public void mapPickOn(boolean on) {
        if (on && !mapPick) { mapSave = new double[] { cx, cy, cz, cyaw, cpitch }; mapSaveMode = mode; if (mode != FREE) { cx = e; cy = n; } }
        else if (!on && mapPick && mapSave != null && mode == FREE && mapSaveMode == FREE) { cx = mapSave[0]; cy = mapSave[1]; cz = mapSave[2]; cyaw = mapSave[3]; cpitch = mapSave[4]; }
        mapPick = on;
    }
    /** Paprsek z bodu obrazovky na zem (terén): {východ, sever} nebo null (nebe / za dohledem). */
    public double[] pickGround(float sx, float sy) {
        double Xr = sx - W / 2.0, Yr = H / 2.0 - sy, X = Xr * cR + Yr * sR, Y = -Xr * sR + Yr * cR;
        double dx = sY * cP + X / F * cY + Y / F * (-sY * sP), dy = cY * cP + X / F * (-sY) + Y / F * (-cY * sP), dz = sP + Y / F * cP;
        double L = Math.sqrt(dx * dx + dy * dy + dz * dz); dx /= L; dy /= L; dz /= L;
        double tp = 0, t = 0.3, st = 0.3;
        if (cz < ground(cx, cy)) return null;
        while (t < 6000) {
            double ge = cx + dx * t, gn = cy + dy * t, g = ground(ge, gn);
            if (!Double.isNaN(g) && cz + dz * t <= g) {
                double a0 = tp, b0 = t;
                for (int i = 0; i < 22; i++) { double m = (a0 + b0) / 2, gm = ground(cx + dx * m, cy + dy * m); if (!Double.isNaN(gm) && cz + dz * m <= gm) b0 = m; else a0 = m; }
                return new double[] { cx + dx * b0, cy + dy * b0 };
            }
            tp = t; st = Math.min(25, st * 1.07); t += st;
        }
        return null;
    }
    private boolean tapTouch(MotionEvent ev, int a) {
        TapSink ts = tapSink;
        if (ts == null && !mapPick) return false;
        if (a == MotionEvent.ACTION_DOWN) { tapX0 = ev.getX(); tapY0 = ev.getY(); tapT0 = SystemClock.uptimeMillis(); tapMoved = false; }
        else if (a == MotionEvent.ACTION_MOVE && Math.hypot(ev.getX() - tapX0, ev.getY() - tapY0) > 12 * d) tapMoved = true;
        else if (a == MotionEvent.ACTION_POINTER_DOWN) tapMoved = true;
        else if (a == MotionEvent.ACTION_UP && !tapMoved && SystemClock.uptimeMillis() - tapT0 < 450 && ts != null) {
            if (planTap != null && planTap.px(ev.getX(), ev.getY())) return true;
            double[] g = pickGround(ev.getX(), ev.getY());
            if (g != null) ts.tap(g[0], g[1], lat(g[1]), lon(g[0]));
        }
        if (!mapPick) return false;
        if (ev.getPointerCount() >= 2) {                             // mapa: dva prsty = výška nad mapou
            double dd = Math.hypot(ev.getX(0) - ev.getX(1), ev.getY(0) - ev.getY(1));
            if (pd0 > 0 && dd > 10) mapH = clamp(mapH * pd0 / dd, 12, 3000);
            pd0 = dd; return true;
        }
        if (a == MotionEvent.ACTION_DOWN) { tx0 = ev.getX(); ty0 = ev.getY(); pd0 = -1; }
        else if (a == MotionEvent.ACTION_MOVE) { double k = mapH / Math.max(1, F); cx -= (ev.getX() - tx0) * k; cy += (ev.getY() - ty0) * k; tx0 = ev.getX(); ty0 = ev.getY(); }
        else if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_CANCEL) pd0 = -1;
        return true;
    }

    @Override
    public boolean onTouchEvent(MotionEvent ev) {
        int a = ev.getAction() & MotionEvent.ACTION_MASK;
        if (tapTouch(ev, a)) return true;
        if (camMode(mode)) return true;                              // kamerove rezimy rizeni dat (letadlo, telefon, modul)
        doorTouch(ev, a);
        if (ev.getPointerCount() >= 2) {
            double dd = Math.hypot(ev.getX(0) - ev.getX(1), ev.getY(0) - ev.getY(1));
            if (pd0 > 0 && dd > 10) {
                double f = pd0 / dd;
                if (mode != FREE && view == 2) { if (orbDist < 0) orbDist = size() * 3; orbDist = clamp(orbDist * f, 0.5, 2000); }
                else if (mode != FREE && view != 1) gZoom = clamp(gZoom * f, 0.35, 5);
            }
            pd0 = dd;
            return true;
        }
        if (a == MotionEvent.ACTION_DOWN) { tx0 = ev.getX(); ty0 = ev.getY(); pd0 = -1; gTouch = true; gTouchT = SystemClock.uptimeMillis(); }
        else if (a == MotionEvent.ACTION_MOVE) {
            float dx = ev.getX() - tx0, dy = ev.getY() - ty0;
            tx0 = ev.getX(); ty0 = ev.getY();
            if (mode == FREE) { cyaw = (cyaw - dx * 0.25 + 360) % 360; cpitch = clamp(cpitch + dy * 0.25, -89, 89); }
            else if (mode == WALK && (view == 0 || view == 1 || view == 3)) { yaw = (yaw + dx * 0.25 + 360) % 360; lookPitch = clamp(lookPitch + dy * 0.15, -60, 70); }   // jako v dome: tah = rozhlednout
            else if (view == 2) { orbYaw = (orbYaw + dx * 0.4 + 360) % 360; orbPitch = clamp(orbPitch + dy * 0.3, -5, 85); }
            else if (view == 1) { lookOffY = clamp(lookOffY + dx * 0.25, -160, 160); lookOffP = clamp(lookOffP + dy * 0.2, -60, 60); }
            else {                                                            // GTA: obíhání kolem objektu (i nahoru)
                gOff = wrap180(gOff + dx * 0.4);
                if (view != 4) { double el0 = Math.atan(airplane() ? 0.22 : 0.38) / D2R + (view == 3 ? 4 : 0); gPitch = clamp((Double.isNaN(gPitch) ? el0 : gPitch) + dy * 0.3, -8, 82); }
            }
            gTouchT = SystemClock.uptimeMillis();
        } else if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_POINTER_UP || a == MotionEvent.ACTION_CANCEL) { pd0 = -1; if (a != MotionEvent.ACTION_POINTER_UP) gTouch = false; gTouchT = SystemClock.uptimeMillis(); }
        return true;
    }

    /** Pri prepnuti na obihani: zacni za vozidlem. */
    public void viewChanged() {
        sYaw = Double.NaN;
        if (view == 2) { orbYaw = yaw; orbPitch = 20; orbDist = -1; }
        gOff = 0; gPitch = Double.NaN; gIdle = 0; gR = -1; gTopH = -1; lookOffY = 0; lookOffP = 0;

    }

    long now() { return SystemClock.uptimeMillis(); }

    // ------------------------------------------------------------ kresleni

    @Override
    protected void onDraw(Canvas c) {
        try { frame(c); lastError = null; }
        catch (Throwable t) {                                      // chyba v jednom snimku nesmi shodit aplikaci
            lastError = t.getClass().getSimpleName() + ": " + t.getMessage();
            if (t instanceof OutOfMemoryError && brno != null) { brno.lowMemory(); System.gc(); lastError += " – uvolněn 3D model Brna, rozpočet paměti snížen"; }
            c.drawColor(0xFF101418);
            txt.setTextSize(13 * d);
            c.drawText("Chyba simulace: " + lastError, 10 * d, H / 2f, txt);
            txt.setTextSize(12 * d);
            postInvalidateDelayed(500);
        }
    }

    void frame(Canvas c) {
        W = getWidth(); H = getHeight();
        long now = SystemClock.uptimeMillis();
        double dt = lastT == 0 ? 0.016 : Math.min(0.1, (now - lastT) / 1000.0);
        if (lastT != 0) autoQuality((now - lastT) / 1000.0);
        lastT = now;
        fps = fps * 0.9f + (float) (1 / Math.max(0.005, dt)) * 0.1f;
        if (Double.isNaN(h0)) {                                   // vyska startu: az prijdou vyskova data (prvnich 10 s se vozidlo posadi znovu)
            double h = dem.heightWorld(ox / 32, oy / 32);
            if (Double.isNaN(h)) h = dem.heightWorld(wx(e) / 32, wy(n) / 32);          // start ještě ne: výška pod strojem (náhradní výška chybějícího terénu ≠ 0 m n. m.)
            if (Double.isNaN(h)) h = dem.heightWorld(wx(cx) / 32, wy(cy) / 32);        // nebo pod kamerou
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
        roadNetTick();
        autoTreesTick();
        planRecTick();
        if (Math.abs(lx) + Math.abs(ly) + Math.abs(rx) + Math.abs(ry) > 0.05) lastInputMs = SystemClock.uptimeMillis();
        if (prefetchOn && prefetchTh == null) prefetchStart(); else if (!prefetchOn && prefetchTh != null) prefetchStop();
        drawGround(c);
        Canvas scr = c;
        if (glF != null) { if (glCv == null) glCv = new GlCanvas(d); c = glCv.begin(gl, glF, W, H); }     // popisky, značky a trasa do stejného snímku jako terén
        if (gl != null) skyDots(c);
        osmVisible();
        gs = glF; Model3D.gl = glF;                                     // OpenGL: 3D do GPU, na platno jen popisky a HUD
        try {
            if (roadsOn) drawRoads(c);
            drawRoute(c);
            drawTraj(c);
            drawFence(c);
            drawReplay(c);
            shadow(c);
            drawScene(c);
            if (airOn) drawPlanes(c);
            drawTransit(c, dt);
            if (roadsOn) drawPeds(c, dt);
        } finally { gs = null; Model3D.gl = null; }
        if (glF != null) {
            boolean cam = mode == FREE || camMode(mode); double fe = cam ? cx + sY * 25 : e, fn = cam ? cy + cY * 25 : n, fg = ground(fe, fn); glF.focus(fe, fn, fg, cam ? Math.max(0, cz - fg - 10) : u - fg);
        }
        hudWorld(c);
        drawPlacement(c);
        if (glF != null) { gl.submit(glF, W, H, F, cyaw, cpitch, croll, glNear, Math.max(glFar, 4000), glFog0, glFog1); glF = null; }
        hud(scr, now);
        sound(dt);
        long spent = SystemClock.uptimeMillis() - now, frameMs = detail == 0 ? 50 : detail == 2 ? 16 : 33;   // 20 / 30 / 60 snimku/s
        postInvalidateDelayed(Math.max(1, frameMs - spent));
    }

    // ------------------------------------------------------------ zvuk: zdroj vozidla a nejblizsi skutecne letadlo
    int gear = 1;
    double prevVehDist = Double.NaN, prevJetDist = Double.NaN, carRpm = 800;

    void sound(double dt) {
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
                    if (fpv) {                                       // 5" FPV: vyšší otáčky podle plynu
                        boolean off = onGround && fpvThr < 0.03;
                        v.type = off ? SimAudio.NONE : SimAudio.DRONE;
                        v.rpm = (float) (260 + 520 * Math.sqrt(fpvThr)); v.load = (float) clamp(fpvThr * 1.2, 0, 1);
                        break;
                    }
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
                    v.type = SimAudio.PROP; v.rpm = (float) (600 + 1900 * thr + 200 * Math.min(1, spd / 60)); v.load = (float) thr;     // Lycoming: volnobeh ~600, max ~2700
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

    long started;
    long startedAt() { if (started == 0) started = SystemClock.uptimeMillis(); return started; }

    double[] sunAE = { 180, 35 }, moonAE;
    long skyAt;

    void sky(Canvas c) {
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
    void skyDots(Canvas c) {
        float[] s = new float[3];
        if (sunAE[1] > -2 && projDir(sunAE[0], sunAE[1], s) && !hidden(s[0], s[1], 1e7)) { p.setStyle(Paint.Style.FILL); p.setColor(0xFFFFE082); c.drawCircle(s[0], s[1], 9 * d, p); }
        if (moonAE != null && moonAE[1] > -2 && projDir(moonAE[0], moonAE[1], s) && !hidden(s[0], s[1], 1e7)) { p.setStyle(Paint.Style.FILL); p.setColor(0xFFECEFF1); c.drawCircle(s[0], s[1], 7 * d, p); }
    }

    /** OpenGL teren (beta) – null = klasicke kresleni na platno. */
    public GlTerrain gl;
    String glFail;
    /** Snimek GL pro scenu (budovy, silnice, modely) – jen behem kresleni sceny. */
    GlTerrain.Frame gs;
    double glNear, glFar, glFog0, glFog1;
    GlTerrain.Frame glF;
    GlCanvas glCv;
    /** Výška země pro kreslení: přesně ta síť terénu, která je v tomto snímku vidět (jinak plave trasa a silnice nad hrubým terénem v dálce). */
    double groundVis(double ee, double nn) {
        GlTerrain.Frame f = glF; double m = f == null ? Double.NaN : f.meshH(ee, nn); if (Double.isNaN(m)) return ground(ee, nn);
        RnHold rh = rnOk(); if (rh == null) return m;
        RoadNet.Q q = rnQ.get(); rh.net.probe(ee, nn, groundRaw(ee, nn), q);
        return Double.isNaN(q.surf) ? m : Math.max(m, q.surf);                              // vozovka, chodník, most: nakreslený povrch nad sítí
    }

    // ---- teren s dlazdicemi
    TileCache.Source src;
    final List<double[]> tileList = new ArrayList<double[]>();

    double th(double ee, double nn) { return ground(ee, nn); }

    void drawGround(Canvas c) {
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

    void collectAll(int root, int maxL, double rmax, double lod) {
        lodPx = lod;
        tileList.clear();
        double ts0 = 256.0 * (1 << (20 - root));                         // dlazdice root v px z20
        double camX = wx(cx), camY = wy(cy), rpx = rmax * k20;
        int x0 = (int) Math.floor((camX - rpx) / ts0), x1 = (int) Math.floor((camX + rpx) / ts0);
        int y0 = (int) Math.floor((camY - rpx) / ts0), y1 = (int) Math.floor((camY + rpx) / ts0);
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) collect(root, x, y, maxL, rmax);
    }

    void collect(int lvl, int tx, int ty, int maxL, double rmax) {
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

    int gLvl, gTx, gTy;
    double lodPx = 320, lodHold = 320;

    void drawTileAt(Canvas c, int lvl, int tx, int ty, double dist) {
        gLvl = lvl; gTx = tx; gTy = ty;
        double ts = 256.0 * (1 << (20 - lvl)), L = ts / k20;
        double e0 = (tx * ts - ox) / k20, n0 = -(ty * ts - oy) / k20;
        Bitmap gb = gameTile(lvl, tx, ty, e0, n0, L);
        if (gb != null) { mesh(c, gb, 0, 0, gb.getWidth(), gb.getHeight(), e0, n0, L, dist); return; }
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

    final java.util.LinkedHashMap<Bitmap, BitmapShader> shaders = new java.util.LinkedHashMap<Bitmap, BitmapShader>(256, 0.75f, true) {
        protected boolean removeEldestEntry(java.util.Map.Entry<Bitmap, BitmapShader> e) { return size() > 300; }
    };
    float[] mv = new float[0], mt = new float[0];
    int[] mc = new int[0];
    short[] mi = new short[0];
    double[] mcam = new double[0];
    Boolean hw;
    int nvOut;

    boolean meshOk(Canvas c) {
        if (CompatAccess.sdk() >= 29) return true;
        if (hw == null) { try { hw = (Boolean) Canvas.class.getMethod("isHardwareAccelerated").invoke(c); } catch (Throwable t) { hw = Boolean.FALSE; } }
        return !hw;
    }

    /** Novy vrchol sitě (orez predni rovinou): interpolace mezi a a b v pomeru t. */
    int addVert(int a, int b, double t) {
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

    int ni;
    void tri(int a, int b, int cc) {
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

    void emit(int a, int b, int cc) {
        mi[ni++] = (short) a; mi[ni++] = (short) b; mi[ni++] = (short) cc;
        zbTri(mv[a * 2], mv[a * 2 + 1], mcam[a * 3 + 2], mv[b * 2], mv[b * 2 + 1], mcam[b * 3 + 2], mv[cc * 2], mv[cc * 2 + 1], mcam[cc * 3 + 2]);
    }

    /**
     * Dlazdice jako sit trojuhelniku na terenu: trojuhelniky od vzdalenejsich k blizsim (kopec nezakryje to, co je pred nim),
     * orez predni rovinou kamery (zadne diry pod kamerou), zapis do hloubkoveho bufferu.
     */
    void mesh(Canvas c, Bitmap b, float sl, float st, float sr, float sb, double e0, double n0, double L, double dist) {
        int m = dist < L * 2 ? 8 : dist < L * 6 ? 4 : 2;
        float[] gh = terrainOn ? grid.get(gLvl, gTx, gTy, m) : null;
        int gm = gameMeshRes(m, e0, n0, L, dist);
        if (gm > 0) {                                                            // hra: výšky přímo z povrchu (rampy, krátery, ostrov)
            m = gm; gh = new float[(m + 1) * (m + 1)];
            for (int j = 0; j <= m; j++) for (int i = 0; i <= m; i++) gh[j * (m + 1) + i] = (float) groundRaw(e0 + L * i / m, n0 - L * j / m);
        }
        RnHold rh = gm == 0 && gh != null && (dist < 450 || glF != null) ? rnOk() : null;
        if (rh != null && Math.hypot(clamp(rh.net.cx, e0, e0 + L) - rh.net.cx, clamp(rh.net.cy, n0 - L, n0) - rh.net.cy) >= rh.net.radius) rh = null;
        int qq = q();
        boolean nearT = dist < (qq == 2 ? 450 : 220);
        if (gm == 0 && gh != null && qq > 0 && (nearT ? rh != null || landTouches(e0, n0, L) : rh != null)) {
            int m2 = m; int mMax = nearT && qq == 2 ? 32 : 16; double cell = nearT ? 3.2 : Math.max(6.4, dist * 0.025);   // i dál pod silnicemi: jinak vozovky plavou nad hrubou sítí
            while (m2 < mMax && L / m2 > cell) m2 *= 2;
            float[] g2 = rnTerrain(rh, gLvl, gTx, gTy, m2, e0, n0, L);           // terén srovnaný pod silnicemi (jemnější síť)
            if (g2 != null) { m = m2; gh = g2; }
        }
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
        final int zs = gf != null && m > 8 ? m / 8 : 1;                           // GPU: hloubka pro popisky jen z hrubé sítě (méně práce procesoru)
        for (int j = 0; j <= m; j++) for (int i = 0; i <= m; i++) {
            int v = j * (m + 1) + i;
            double ee = e0 + L * i / m, nn = n0 - L * j / m, h = gh == null || Float.isNaN(gh[v]) ? hDef : gh[v];
            if (gf != null) {
                int o = go + v * 5;
                gf.v[o] = (float) (ee - cx); gf.v[o + 1] = (float) (nn - cy); gf.v[o + 2] = (float) (h - cz);
                gf.v[o + 3] = (sl + (sr - sl) * i / m) / bw; gf.v[o + 4] = (st + (sb - st) * j / m) / bh;
                if (zs > 1 && (i % zs != 0 || j % zs != 0)) continue;
            }
            toCam(ee, nn, h, mcam, v * 3);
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
        int mc2 = m / zs;
        for (int jj = 0; jj < mc2; jj++) {
            int j = (camNorth ? mc2 - 1 - jj : jj) * zs;
            for (int ii = 0; ii < mc2; ii++) {
                int i = (camEast ? ii : mc2 - 1 - ii) * zs;
                int a = j * (m + 1) + i, bb = a + zs, cc = a + zs * (m + 1), dd = cc + zs;
                tri(a, bb, cc); tri(bb, dd, cc);
            }
        }
        if (ni == 0) return;
        if (gf != null) { gf.commit(b, m); gf.at(e0, n0, L); return; }                       // kresli GPU (hloubka uz v zb pro popisky)
        BitmapShader bs = shaders.get(b);                                   // bez nove alokace kazdy snimek
        if (bs == null) { bs = new BitmapShader(b, Shader.TileMode.CLAMP, Shader.TileMode.CLAMP); shaders.put(b, bs); }
        meshPaint.setShader(bs);
        c.drawVertices(Canvas.VertexMode.TRIANGLES, nvOut * 2, mv, 0, mt, 0, null, 0, mi, 0, ni, meshPaint);
    }

    // ---- silniční síť: povrch silnic, chodníků a parkovišť (jezdí se po něm), terén srovnaný pod silnicí, síť na GPU
    /** Hotová síť a počátek souřadnic, pro který platí. */
    static final class RnHold { final RoadNet net; final double ox, oy, k; final int ver; RnHold(RoadNet n, double a, double b, double c, int v) { net = n; ox = a; oy = b; k = c; ver = v; } }
    volatile RnHold rnHold;
    static final double RN_R = 900;
    static final java.util.concurrent.atomic.AtomicInteger RN_VER = new java.util.concurrent.atomic.AtomicInteger(1);
    final ThreadLocal<RoadNet.Q> rnQ = new ThreadLocal<RoadNet.Q>() { protected RoadNet.Q initialValue() { return new RoadNet.Q(); } };
    volatile boolean rnBusy; long rnAt, rnSigAt; int rnTileSig, rnDemVer = -1; boolean rnTer;
    volatile int rnFitVer; int rnFitUsed = -1; public boolean rnOrtho = true;
    final java.util.Map<Long, Float> rnFit = java.util.Collections.synchronizedMap(new java.util.HashMap<Long, Float>());
    final List<GlTerrain.Static> rnSt = new ArrayList<GlTerrain.Static>(); final List<double[]> rnStA = new ArrayList<double[]>();
    volatile Object[] rnNew; boolean rnStReady;
    public volatile String rnInfo = "";

    boolean rnSwapReady(Object[] nw) {
        @SuppressWarnings("unchecked") List<Object[]> l = (List<Object[]>) nw[1];
        for (Object[] o : l) if (!((GlTerrain.Static) o[0]).uploaded()) return false;
        return true;
    }
    RnHold rnOk() { RnHold h = rnHold; return h != null && h.ox == ox && h.oy == oy && h.k == k20 ? h : null; }

    /** Jednou za snímek: převzít hotovou síť, případně spustit novou stavbu (posun kamery, nová data, ortofoto). */
    void roadNetTick() {
        if (!roadsOn || osm == null) {
            if (rnHold != null) { rnHold = null; for (GlTerrain.Static st : rnSt) st.release(); rnSt.clear(); rnStA.clear(); rnStReady = false; }
            return;
        }
        Object[] nw = rnNew;
        if (nw != null && (gl == null || rnHold == null || rnSwapReady(nw))) {            // nová síť až je celá v grafické paměti (bez záseku a bez díry)
            rnNew = null;
            for (GlTerrain.Static st : rnSt) st.release(); rnSt.clear(); rnStA.clear();
            @SuppressWarnings("unchecked") List<Object[]> l = (List<Object[]>) nw[1];
            for (Object[] o : l) { rnSt.add((GlTerrain.Static) o[0]); rnStA.add((double[]) o[1]); }
            rnHold = (RnHold) nw[0]; rnStReady = true;
        }
        if (rnBusy) return;
        long now = lastT;
        RnHold h = rnHold;
        if (rnNew != null) return;                                                      // čeká se na nahrání předchozí
        boolean need = h == null || h.ox != ox || h.oy != oy || h.k != k20 || Math.hypot(cx - h.net.cx, cy - h.net.cy) > 380 || rnTer != terrainOn;
        if (!need && now - rnSigAt > 1200) {
            rnSigAt = now;
            need = rnSig(osm.around(wx(cx), wy(cy), RN_R * k20), osm.around(wx(cx), wy(cy), 1600 * k20)) != rnTileSig;   // i dlaždice s vodou dál od středu
        }
        if (!need && dem.version != rnDemVer && now - rnAt > 15000) need = true;
        if (!need && rnFitVer != rnFitUsed && now - rnAt > 2500) need = true;
        if (!need || now - rnAt < 800) return;
        startRoadNet();
    }

    /** Silnice, koleje, plochy a budovy z dlaždic OSM do místních metrů (pro stavbu sítě). */
    static Object[] collectNet(List<OsmLayer.Tile> ts, double ox0, double oy0, double k, double wx0, double wy0, double lim) {
        List<RoadNet.Way> ways = new ArrayList<RoadNet.Way>(); List<RoadNet.Poly> areas = new ArrayList<RoadNet.Poly>(), blds = new ArrayList<RoadNet.Poly>();
        for (OsmLayer.Tile t : ts) {
            for (OsmLayer.Road r : t.r) {
                if (r.x1 < wx0 - lim || r.x0 > wx0 + lim || r.y1 < wy0 - lim || r.y0 > wy0 + lim) continue;
                RoadNet.Way w = new RoadNet.Way(); int m = r.x.length;
                w.e = new double[m]; w.n = new double[m];
                for (int i = 0; i < m; i++) { w.e[i] = (r.x[i] - ox0) / k; w.n[i] = -(r.y[i] - oy0) / k; }
                w.w = r.w; w.kind = r.kind; w.bridge = r.bridge; w.tunnel = r.tunnel; w.track = r.track; w.unpaved = r.unpaved; w.footSidewalk = r.footSidewalk;
                w.sidewalk = r.sidewalk; w.service = r.service; w.layer = r.layer; w.key = r.key(); w.src = r;
                ways.add(w);
            }
            for (OsmLayer.Road r : t.rail) {                               // koleje: trať na náspu, tramvaj v ulici
                if (r.tunnel || r.x1 < wx0 - lim || r.x0 > wx0 + lim || r.y1 < wy0 - lim || r.y0 > wy0 + lim) continue;
                RoadNet.Way w = new RoadNet.Way(); int m = r.x.length; w.e = new double[m]; w.n = new double[m];
                for (int i = 0; i < m; i++) { w.e[i] = (r.x[i] - ox0) / k; w.n[i] = -(r.y[i] - oy0) / k; }
                w.w = 3.8; w.kind = r.kind == OsmLayer.TRAM ? RoadNet.K_TRAM : RoadNet.K_RAIL; w.bridge = r.bridge; w.layer = r.layer; w.service = r.service; w.key = r.key() ^ 0x5A5A5A5AL; w.src = r;
                ways.add(w);
            }
            for (OsmLayer.Area a : t.area) {
                if (a.type == 3) continue;                                      // vodní plochy jdou zvlášť (addWater) – jinak béžová „dlažba“ ve výšce silnice bez ostrovů
                if (a.x1 < wx0 - lim || a.x0 > wx0 + lim || a.y1 < wy0 - lim || a.y0 > wy0 + lim) continue;
                double[] e = new double[a.x.length], n = new double[a.x.length];
                for (int i = 0; i < e.length; i++) { e[i] = (a.x[i] - ox0) / k; n[i] = -(a.y[i] - oy0) / k; }
                RoadNet.Poly pa = new RoadNet.Poly(e, n, a.type); pa.key = a.id; areas.add(pa);
            }
            for (OsmLayer.Bld b : t.b) {
                if (b.x1 < wx0 - lim || b.x0 > wx0 + lim || b.y1 < wy0 - lim || b.y0 > wy0 + lim || b.minH > 2.5) continue;   // podloubí / most nad ulicí: ne
                double[] e = new double[b.x.length], n = new double[b.x.length];
                for (int i = 0; i < e.length; i++) { e[i] = (b.x[i] - ox0) / k; n[i] = -(b.y[i] - oy0) / k; }
                blds.add(new RoadNet.Poly(e, n, 0));
            }
        }
        return new Object[] { ways, areas, blds };
    }
    /** Záznam problémů generování (MAROS/sim_generovani.txt) – ke zjištění, které prvky OSM dělají potíže. */
    void rnErrLog(String m) {
        try {
            java.io.File f = new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/sim_generovani.txt"); f.getParentFile().mkdirs();
            if (f.length() > 200000) f.delete();
            java.io.FileWriter w = new java.io.FileWriter(f, true);
            try { w.write(new java.text.SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new java.util.Date()) + String.format(Locale.US, " [%.5f, %.5f] ", lat(cy), lon(cx)) + m + "\n"); } finally { w.close(); }
        } catch (Throwable ignored) { }
    }
    static int rnSig(List<OsmLayer.Tile> a, List<OsmLayer.Tile> b) { int sig = 0; for (OsmLayer.Tile t : a) sig = sig * 31 + System.identityHashCode(t); for (OsmLayer.Tile t : b) sig = sig * 37 + System.identityHashCode(t); return sig; }
    void startRoadNet() {
        final double ox0 = ox, oy0 = oy, k = k20, ccx = cx, ccy = cy, hDef = Double.isNaN(h0) ? 0 : h0;
        final boolean ter = terrainOn, glOn = gl != null;
        final List<OsmLayer.Tile> ts = osm.around(wx(cx), wy(cy), RN_R * k20), tw = osm.around(wx(cx), wy(cy), 1600 * k20);
        int sig = rnSig(ts, tw);
        rnTileSig = sig; rnDemVer = dem.version; rnAt = lastT; rnTer = terrainOn; rnFitUsed = rnFitVer;
        final java.util.HashMap<Long, Float> fitSnap; synchronized (rnFit) { fitSnap = new java.util.HashMap<Long, Float>(rnFit); }
        rnBusy = true;
        Thread th = new Thread(new Runnable() { public void run() {
            try {
                final DemCache.Sampler sm = new DemCache.Sampler(dem);
                RoadNet.Dem dm = new RoadNet.Dem() { public double h(double e, double n) { if (!ter) return hDef; double v = sm.heightWorld((ox0 + e * k) / 32, (oy0 - n * k) / 32); return v; } };
                double lim = (RN_R + 250) * k, wx0 = ox0 + ccx * k, wy0 = oy0 - ccy * k;
                @SuppressWarnings("unchecked") Object[] coll = collectNet(ts, ox0, oy0, k, wx0, wy0, lim);
                @SuppressWarnings("unchecked") List<RoadNet.Way> ways = (List<RoadNet.Way>) coll[0];
                @SuppressWarnings("unchecked") List<RoadNet.Poly> areas = (List<RoadNet.Poly>) coll[1], blds = (List<RoadNet.Poly>) coll[2];
                long t0 = System.currentTimeMillis();
                RoadNet net;
                try { net = RoadNet.build(ways, areas, blds, dm, fitSnap, ccx, ccy, RN_R); }
                catch (Throwable e1) { rnErrLog("celá síť (zkouším bez ploch): " + e1); net = RoadNet.build(ways, new ArrayList<RoadNet.Poly>(), blds, dm, fitSnap, ccx, ccy, RN_R); }   // náhradní pokus: aspoň silnice a koleje
                if (rnOrtho && aerial) net.photo = orthoSampler(ox0, oy0, k, 18);   // velké plochy (náměstí, parkoviště) barvou z ortofota
                List<RoadNet.WLine> wls = new ArrayList<RoadNet.WLine>(); List<RoadNet.Poly> wps = new ArrayList<RoadNet.Poly>();   // voda: řeky, potoky, rybníky, nádrže
                double limW = 1900 * k;
                for (OsmLayer.Tile t : tw) {
                    for (OsmLayer.Road r : t.water) {
                        if (r.x1 < wx0 - limW || r.x0 > wx0 + limW || r.y1 < wy0 - limW || r.y0 > wy0 + limW) continue;
                        RoadNet.WLine w = new RoadNet.WLine(); int m = r.x.length; w.e = new double[m]; w.n = new double[m];
                        for (int i = 0; i < m; i++) { w.e[i] = (r.x[i] - ox0) / k; w.n[i] = -(r.y[i] - oy0) / k; }
                        w.w = r.w; w.kind = r.kind; w.tunnel = r.tunnel; w.key = r.key(); wls.add(w);
                    }
                    for (OsmLayer.Area a : t.area) {
                        if (a.type != 3 || a.x1 < wx0 - limW || a.x0 > wx0 + limW || a.y1 < wy0 - limW || a.y0 > wy0 + limW) continue;
                        double[] e = new double[a.x.length], n = new double[a.x.length];
                        for (int i = 0; i < e.length; i++) { e[i] = (a.x[i] - ox0) / k; n[i] = -(a.y[i] - oy0) / k; }
                        RoadNet.Poly pw = new RoadNet.Poly(e, n, 3, a.ring); pw.sub = a.sub; pw.key = a.id != 0 ? a.id : RoadNet.wayKey(e, n); wps.add(pw);
                    }
                }
                if (!wls.isEmpty() || !wps.isEmpty()) { try { net.addWater(wls, wps, dm); } catch (Throwable e2) { rnErrLog("voda: " + e2); } }
                List<Object[]> st = new ArrayList<Object[]>(); int tris = 0;
                if (glOn) for (RoadNet.Chunk c : net.mesh(dm, 380000)) {
                    GlTerrain.Static s2 = new GlTerrain.Static(c.xyz, c.col, c.n); s2.offset = c.layer + 1;
                    st.add(new Object[] { s2, new double[] { c.ae, c.an } }); tris += c.n / 3;
                }
                RnHold hd = new RnHold(net, ox0, oy0, k, RN_VER.incrementAndGet());
                rnInfo = String.format(Locale.US, "%d úseků, %d vod, %d k trojúhelníků, %d ms, šířka z ortofota u %d", net.roadCount(), net.waterCount(), tris / 1000, System.currentTimeMillis() - t0, fitSnap.size())
                        + (net.skipped > 0 ? String.format(Locale.US, ", vynecháno %d prvků – zbytek postaven (%s)", net.skipped, net.firstErr) : "");
                if (net.skipped > 0) rnErrLog("vynecháno " + net.skipped + ": " + net.firstErr + " · " + net.badKeys);
                rnNew = new Object[] { hd, st };
                postInvalidate();
                if (rnOrtho && aerial) {                                              // šířky vozovek z ortofota (jen co ještě není)
                    int got = net.fitOrtho(orthoSampler(ox0, oy0, k, 18), 600);
                    if (got > 0) { synchronized (rnFit) { rnFit.putAll(net.fit); } rnFitVer++; MapCache mc = mapCache(); if (mc != null) mc.saveFit(rnFit); }
                }
                if (parkedOn && aerial && glOn) {                                    // parkující auta tam, kde jsou na ortofotu (ze zálohy, co už je spočítané)
                    List<double[]> found = new ArrayList<double[]>(), yardRaw = new ArrayList<double[]>(), cars = new ArrayList<double[]>();
                    orthoFromCache(net, ox0, oy0, k, ccx, ccy, found, yardRaw);
                    RoadNet.Q pq = new RoadNet.Q();
                    for (double[] c : found) { double g = dm.h(c[0], c[1]); net.probe(c[0], c[1], g, pq); double z = Double.isNaN(pq.surf) ? g : pq.surf; if (!Double.isNaN(z)) cars.add(new double[] { c[0], c[1], c[2], c[3], z, c.length > 4 ? c[4] : 4.4, c.length > 5 ? c[5] : 1.8 }); }
                    List<double[]> yard = new ArrayList<double[]>();
                    for (double[] y : yardRaw) { double z = dm.h(y[0], y[1]); if (!Double.isNaN(z)) yard.add(new double[] { y[0], y[1], y[2], y[3], y[4], z }); }
                    yardInfo = yard.size();
                    parkNew = new Object[] { hd, cars, carStatic(cars, yard, ccx, ccy) };
                    postInvalidate();
                }
            } catch (Throwable e) { rnInfo = "chyba: " + e; }
            finally { rnBusy = false; }
        } }, "road-net");
        th.setPriority(Thread.MIN_PRIORITY); th.start();
    }

    // ---------------------------------------------------------------- plánovač trasy: nahrávání jízdy v simulaci (bod po 0,5 m)
    public volatile boolean planRec; public final java.util.List<double[]> planRecPts = new java.util.ArrayList<double[]>();
    void planRecTick() {
        if (!planRec || mode == FREE || camMode(mode)) return;
        double pe = fig && figCtl ? figE : e, pn = fig && figCtl ? figN : n;
        synchronized (planRecPts) {
            if (!planRecPts.isEmpty()) { double[] l = planRecPts.get(planRecPts.size() - 1); if (Math.hypot(l[2] - pe, l[3] - pn) < 0.5) return; }
            planRecPts.add(new double[] { lat(pn), lon(pe), pe, pn });
        }
    }

    // ---------------------------------------------------------------- trvalá záloha zpracované mapy (MAROS/cache) a předpočítávání ve volné kapacitě
    MapCache mapCacheV; boolean fitLoaded;
    MapCache mapCache() {
        if (mapCacheV == null) try { mapCacheV = new MapCache(new java.io.File(android.os.Environment.getExternalStorageDirectory(), "MAROS/cache")); } catch (Throwable e) { return null; }
        if (!fitLoaded) { fitLoaded = true; int n = mapCacheV.loadFit(rnFit); if (n > 0) rnFitVer++; }
        return mapCacheV;
    }
    /** Auta a dvorky kolem (ccx, ccy): spočítané čtverce ze zálohy, zbytek z ortofota – a nově spočítané celé čtverce se uloží. */
    void orthoFromCache(RoadNet net, double ox0, double oy0, double k, double ccx, double ccy, List<double[]> cars, List<double[]> yard) {
        MapCache mc = mapCache();
        double clat = lat(ccy), clon = lon(ccx);
        List<Long> touch = MapCache.cellsTouching(clat, clon, 450);
        java.util.HashMap<Long, MapCache.Cell> have = new java.util.HashMap<Long, MapCache.Cell>();
        if (mc != null) for (long c : touch) { MapCache.Cell x = mc.load(c); if (x != null) have.put(c, x); }
        if (have.size() < touch.size()) {                                       // něco chybí: spočítat z ortofota
            RoadNet.Ortho os = orthoSampler(ox0, oy0, k, 19);
            List<double[]> fc = net.parkedCars(os, 450, 450), fy = new ArrayList<double[]>();
            try { fy = net.yardItems(os, 350, 120); } catch (Throwable ignored) { }
            java.util.HashMap<Long, MapCache.Cell> fresh = new java.util.HashMap<Long, MapCache.Cell>();
            for (double[] c : fc) { long cl = MapCache.cell(lat(c[1]), lon(c[0])); if (have.containsKey(cl)) continue; cars.add(c); cellOf(fresh, cl).cars.add(new double[] { lat(c[1]), lon(c[0]), c[2], c[3], c.length > 4 ? c[4] : 4.4, c.length > 5 ? c[5] : 1.8 }); }
            for (double[] y : fy) { long cl = MapCache.cell(lat(y[1]), lon(y[0])); if (have.containsKey(cl)) continue; yard.add(y); cellOf(fresh, cl).yard.add(new double[] { lat(y[1]), lon(y[0]), y[2], y[3], y[4] }); }
            if (mc != null && os.rgb(ccx, ccy) != 0) {                          // uložit jen celé spočítané čtverce (auta do 450 m, dvorky do 350 m) a jen s ortofotem
                for (long c : MapCache.cellsInside(clat, clon, 350)) if (!have.containsKey(c)) { MapCache.Cell x = fresh.get(c); mc.save(c, x != null ? x : new MapCache.Cell()); }
            }
        }
        for (MapCache.Cell x : have.values()) {
            for (double[] c : x.cars) { double[] w = en(c[0], c[1]); cars.add(new double[] { w[0], w[1], c[2], c[3], c[4], c[5] }); }
            for (double[] y : x.yard) { double[] w = en(y[0], y[1]); yard.add(new double[] { w[0], w[1], y[2], y[3], y[4] }); }
        }
    }
    static MapCache.Cell cellOf(java.util.HashMap<Long, MapCache.Cell> m, long c) { MapCache.Cell x = m.get(c); if (x == null) m.put(c, x = new MapCache.Cell()); return x; }

    /** Předpočítávání ve volné kapacitě: když se nehýbeš páčkami a nic se zrovna nestaví, spočítá a uloží další čtverec kolem tebe (do ~1,5 km). */
    public boolean prefetchOn = true; public volatile String prefetchInfo = ""; Thread prefetchTh; volatile boolean prefetchAlive; long lastInputMs;
    final java.util.HashMap<Long, Long> prefetchFail = new java.util.HashMap<Long, Long>();
    void prefetchStart() {
        if (prefetchTh != null || safe) return;
        prefetchAlive = true;
        prefetchTh = new Thread(new Runnable() { public void run() {
            while (prefetchAlive) {
                try { Thread.sleep(2500); } catch (InterruptedException e) { return; }
                try { prefetchStep(); } catch (Throwable e) { prefetchInfo = "předpočítávání: " + e; }
            }
        } }, "map-prefetch");
        prefetchTh.setPriority(Thread.MIN_PRIORITY); prefetchTh.start();
    }
    void prefetchStop() { prefetchAlive = false; if (prefetchTh != null) prefetchTh.interrupt(); prefetchTh = null; }
    void prefetchStep() {
        MapCache mc = mapCache(); if (mc == null) return;
        if (!prefetchOn || !aerial || !parkedOn || rnBusy || SystemClock.uptimeMillis() - lastInputMs < 5000) { if (!prefetchOn) prefetchInfo = "vypnuto"; return; }
        double pe = mode == FREE || camMode(mode) ? cx : e, pn = mode == FREE || camMode(mode) ? cy : n;
        long c0 = MapCache.cell(lat(pn), lon(pe)); long pick = 0; boolean found = false;
        for (int r = 0; r <= 6 && !found; r++) for (int di = -r; di <= r && !found; di++) for (int dj = -r; dj <= r && !found; dj++) {
            if (Math.max(Math.abs(di), Math.abs(dj)) != r) continue;
            long c = ((long) (MapCache.ci(c0) + di) << 32) ^ ((MapCache.cj(c0) + dj) & 0xFFFFFFFFL);
            if (mc.has(c)) continue;
            Long f = prefetchFail.get(c); if (f != null && System.currentTimeMillis() - f < 300000) continue;
            pick = c; found = true;
        }
        long[] st = mc.stats();
        if (!found) { prefetchInfo = String.format(Locale.US, "hotovo do 1,5 km · uloženo %d čtverců (%.1f MB)", st[0], st[1] / 1e6); return; }
        final double ox0 = ox, oy0 = oy, k = k20, hDef = Double.isNaN(h0) ? 0 : h0;
        double[] ce = MapCache.center(pick); double[] w = en(ce[0], ce[1]);
        double r0 = 450 * k20, qx = wx(w[0]), qy = wy(w[1]);
        List<OsmLayer.Tile> ts = osm.loaded(qx - r0, qy - r0, qx + r0, qy + r0);             // z paměti / telefonu, chybějící se zařadí ke stažení
        if (ts.isEmpty()) { prefetchFail.put(pick, System.currentTimeMillis()); return; }     // OSM tu ještě není
        prefetchInfo = String.format(Locale.US, "počítám čtverec %d_%d · uloženo %d (%.1f MB)", MapCache.ci(pick), MapCache.cj(pick), st[0], st[1] / 1e6);
        final DemCache.Sampler sm = new DemCache.Sampler(dem); final boolean ter = terrainOn;
        RoadNet.Dem dm = new RoadNet.Dem() { public double h(double ee, double nn) { if (!ter) return hDef; return sm.heightWorld((ox0 + ee * k) / 32, (oy0 - nn * k) / 32); } };
        Object[] coll = collectNet(ts, ox0, oy0, k, ox0 + w[0] * k, oy0 - w[1] * k, 450 * k);
        @SuppressWarnings("unchecked") List<RoadNet.Way> ways = (List<RoadNet.Way>) coll[0];
        @SuppressWarnings("unchecked") List<RoadNet.Poly> areas = (List<RoadNet.Poly>) coll[1], blds = (List<RoadNet.Poly>) coll[2];
        java.util.HashMap<Long, Float> fitSnap; synchronized (rnFit) { fitSnap = new java.util.HashMap<Long, Float>(rnFit); }
        RoadNet net = RoadNet.build(ways, areas, blds, dm, fitSnap, w[0], w[1], 450);
        RoadNet.Ortho os = orthoSampler(ox0, oy0, k, 19);
        if (os.rgb(w[0], w[1]) == 0) { prefetchFail.put(pick, System.currentTimeMillis()); return; }          // ortofoto se nestáhlo
        MapCache.Cell x = new MapCache.Cell();
        for (double[] c : net.parkedCars(os, 200, 200)) if (MapCache.cell(lat(c[1]), lon(c[0])) == pick) x.cars.add(new double[] { lat(c[1]), lon(c[0]), c[2], c[3], c.length > 4 ? c[4] : 4.4, c.length > 5 ? c[5] : 1.8 });
        for (double[] y : net.yardItems(os, 200, 80)) if (MapCache.cell(lat(y[1]), lon(y[0])) == pick) x.yard.add(new double[] { lat(y[1]), lon(y[0]), y[2], y[3], y[4] });
        mc.save(pick, x);
        if (rnOrtho && net.fitOrtho(orthoSampler(ox0, oy0, k, 18), 300) > 0) { synchronized (rnFit) { rnFit.putAll(net.fit); } mc.saveFit(rnFit); }
    }

    // ---------------------------------------------------------------- parkující auta (z ortofota) a chodci na chodnících
    public boolean parkedOn = true, pedsOn = true;
    volatile Object[] parkNew; double[][] parked = new double[0][]; GlTerrain.Static parkSt; double[] parkA = { 0, 0 }; RnHold parkFor;
    final java.util.HashMap<Long, int[]> parkGrid = new java.util.HashMap<Long, int[]>();
    public volatile int yardInfo;
    GlTerrain.Static carStatic(List<double[]> cars, double ae, double an) { return carStatic(cars, null, ae, an); }
    /** Nadzemní kulatý bazén (stěna, lem, hladina vody) nebo trampolína (rám, plachta, nohy). */
    void yardMesh(double[] y, double ae, double an, double lx, double ly) {
        double e0 = y[0], n0 = y[1], R = y[3] / 2, z = y[5]; int seg = 20;
        if (y[2] == 0) {
            int wall = 0xFF7FA7C4, rim = 0xFFE0E4E8, water = 0xFD000000 | ((int) (long) y[4] & 0xFFFFFF);
            double h = 1.1;
            for (int i = 0; i < seg; i++) {
                double a0 = i * 2 * Math.PI / seg, a1 = (i + 1) * 2 * Math.PI / seg;
                double x0 = e0 + Math.sin(a0) * R, y0 = n0 + Math.cos(a0) * R, x1 = e0 + Math.sin(a1) * R, y1 = n0 + Math.cos(a1) * R;
                int c = shade(wall, 0.75 + 0.35 * Math.max(-0.3, Math.sin((a0 + a1) / 2) * lx + Math.cos((a0 + a1) / 2) * ly));
                smV(x0, y0, z - 0.1, ae, an, c); smV(x1, y1, z - 0.1, ae, an, c); smV(x1, y1, z + h, ae, an, c);
                smV(x0, y0, z - 0.1, ae, an, c); smV(x1, y1, z + h, ae, an, c); smV(x0, y0, z + h, ae, an, c);
                double r2 = R - 0.12;                                                   // lem
                smV(x0, y0, z + h, ae, an, rim); smV(x1, y1, z + h, ae, an, rim); smV(e0 + Math.sin(a1) * r2, n0 + Math.cos(a1) * r2, z + h, ae, an, rim);
                smV(x0, y0, z + h, ae, an, rim); smV(e0 + Math.sin(a1) * r2, n0 + Math.cos(a1) * r2, z + h, ae, an, rim); smV(e0 + Math.sin(a0) * r2, n0 + Math.cos(a0) * r2, z + h, ae, an, rim);
                smV(e0, n0, z + h - 0.12, ae, an, water); smV(e0 + Math.sin(a0) * r2, n0 + Math.cos(a0) * r2, z + h - 0.12, ae, an, water); smV(e0 + Math.sin(a1) * r2, n0 + Math.cos(a1) * r2, z + h - 0.12, ae, an, water);
            }
        } else {
            int mat = 0xFF1E1F22, pad = 0xFF1E88E5, leg = 0xFF9EA4A8; double h = 0.9, rp = R + 0.35;
            for (int i = 0; i < seg; i++) {
                double a0 = i * 2 * Math.PI / seg, a1 = (i + 1) * 2 * Math.PI / seg;
                smV(e0, n0, h + z, ae, an, mat); smV(e0 + Math.sin(a0) * R, n0 + Math.cos(a0) * R, z + h, ae, an, mat); smV(e0 + Math.sin(a1) * R, n0 + Math.cos(a1) * R, z + h, ae, an, mat);
                double x0 = e0 + Math.sin(a0) * R, y0 = n0 + Math.cos(a0) * R, x1 = e0 + Math.sin(a1) * R, y1 = n0 + Math.cos(a1) * R, X0 = e0 + Math.sin(a0) * rp, Y0 = n0 + Math.cos(a0) * rp, X1 = e0 + Math.sin(a1) * rp, Y1 = n0 + Math.cos(a1) * rp;
                smV(x0, y0, z + h + 0.03, ae, an, pad); smV(X0, Y0, z + h + 0.05, ae, an, pad); smV(X1, Y1, z + h + 0.05, ae, an, pad);
                smV(x0, y0, z + h + 0.03, ae, an, pad); smV(X1, Y1, z + h + 0.05, ae, an, pad); smV(x1, y1, z + h + 0.03, ae, an, pad);
                int cs = shade(pad, 0.7);
                smV(X0, Y0, z + h - 0.12, ae, an, cs); smV(X1, Y1, z + h - 0.12, ae, an, cs); smV(X1, Y1, z + h + 0.05, ae, an, cs);
                smV(X0, Y0, z + h - 0.12, ae, an, cs); smV(X1, Y1, z + h + 0.05, ae, an, cs); smV(X0, Y0, z + h + 0.05, ae, an, cs);
            }
            for (int i = 0; i < 6; i++) { double a = i * Math.PI / 3, le = e0 + Math.sin(a) * (R + 0.1), ln = n0 + Math.cos(a) * (R + 0.1);
                box(le, ln, z, z + h - 0.1, Math.sin(a), Math.cos(a), Math.cos(a), -Math.sin(a), -0.03, 0.03, -0.03, 0.03, leg, leg, ae, an, lx, ly); }
        }
    }
    GlTerrain.Static carStatic(List<double[]> cars, List<double[]> yard, double ae, double an) {
        smN = 0;
        double sa = LIGHT_AZ * D2R, lx = Math.sin(sa), ly = Math.cos(sa);
        if (yard != null) for (double[] y : yard) yardMesh(y, ae, an, lx, ly);
        for (double[] c : cars) {
            double z = c.length > 4 ? c[4] : groundRaw(c[0], c[1]);
            int col = (int) (long) c[3];
            int r = (col >> 16) & 255, g = (col >> 8) & 255, b = col & 255, mx = Math.max(r, Math.max(g, b)), mn = Math.min(r, Math.min(g, b));
            if (mx - mn > 25) { r = Math.min(255, (int) (mn + (r - mn) * 1.35)); g = Math.min(255, (int) (mn + (g - mn) * 1.35)); b = Math.min(255, (int) (mn + (b - mn) * 1.35)); }   // lak sytější než z fotky
            col = 0xFF000000 | r << 16 | g << 8 | b;
            carBox(c[0], c[1], z, c[2], col, ae, an, lx, ly, c.length > 5 ? c[5] : 4.4, c.length > 6 ? c[6] : 1.8);
        }
        return smN > 0 ? new GlTerrain.Static(smXyz, smCol, smN) : null;
    }
    /** Jednoduché zaparkované auto: karoserie, kabina se skly, kola. */
    void carBox(double e0, double n0, double z, double hd, int col, double ae, double an, double lx, double ly, double len, double wid) {
        double fx = Math.sin(hd), fy = Math.cos(hd), rx = Math.cos(hd), ry = -Math.sin(hd), hl = len / 2, hw = wid / 2;
        boolean van = len > 4.9;                                                // dodávka: vyšší a kabina skoro po celé délce
        box(e0, n0, z + 0.3, z + (van ? 1.25 : 0.92), fx, fy, rx, ry, -hl, hl, -hw, hw, col, col, ae, an, lx, ly);
        box(e0, n0, z + (van ? 1.25 : 0.92), z + (van ? 1.95 : 1.42), fx, fy, rx, ry, van ? -hl + 0.1 : -hl * 0.57, van ? hl - 0.9 : hl * 0.43, -hw + 0.12, hw - 0.12, 0xFF27313B, col, ae, an, lx, ly);
        for (int i = 0; i < 4; i++) { double a = (i < 2 ? 1 : -1) * (hl - 0.85), s2 = i % 2 == 0 ? hw - 0.22 : -hw - 0.02; box(e0, n0, z, z + 0.62, fx, fy, rx, ry, a - 0.31, a + 0.31, s2, s2 + 0.24, 0xFF1C1C1E, 0xFF1C1C1E, ae, an, lx, ly); }
    }
    /** Kvádr natočený (f dopředu, r doprava) – boky barvou side, víko barvou top. */
    void box(double e0, double n0, double z0, double z1, double fx, double fy, double rx, double ry, double a0, double a1, double b0, double b1, int side, int top, double ae, double an, double lx, double ly) {
        double[][] p = { { a0, b0 }, { a1, b0 }, { a1, b1 }, { a0, b1 } };
        double[] xe = new double[4], xn = new double[4];
        for (int i = 0; i < 4; i++) { xe[i] = e0 + fx * p[i][0] + rx * p[i][1]; xn[i] = n0 + fy * p[i][0] + ry * p[i][1]; }
        for (int i = 0; i < 4; i++) {
            int j = (i + 1) % 4; double de = xe[j] - xe[i], dn = xn[j] - xn[i], l = Math.max(1e-6, Math.hypot(de, dn));
            int c = shade(side, 0.7 + 0.4 * Math.max(-0.3, (dn / l) * lx - (de / l) * ly));
            smV(xe[i], xn[i], z0, ae, an, c); smV(xe[j], xn[j], z0, ae, an, c); smV(xe[j], xn[j], z1, ae, an, c);
            smV(xe[i], xn[i], z0, ae, an, c); smV(xe[j], xn[j], z1, ae, an, c); smV(xe[i], xn[i], z1, ae, an, c);
        }
        int c = shade(top, 1.05);
        smV(xe[0], xn[0], z1, ae, an, c); smV(xe[1], xn[1], z1, ae, an, c); smV(xe[2], xn[2], z1, ae, an, c);
        smV(xe[0], xn[0], z1, ae, an, c); smV(xe[2], xn[2], z1, ae, an, c); smV(xe[3], xn[3], z1, ae, an, c);
    }
    /** Převzít hotová auta (UI vlákno) a kreslit je. */
    void glParked() {
        Object[] pn = parkNew;
        if (pn != null) {
            parkNew = null;
            if (parkSt != null) parkSt.release();
            @SuppressWarnings("unchecked") List<double[]> cars = (List<double[]>) pn[1];
            parked = cars.toArray(new double[0][]); parkSt = (GlTerrain.Static) pn[2]; parkFor = (RnHold) pn[0]; parkA = new double[] { ((RnHold) pn[0]).net.cx, ((RnHold) pn[0]).net.cy };
            parkGrid.clear();
            for (int i = 0; i < parked.length; i++) RoadNet.addCell(parkGrid, (int) Math.floor(parked[i][0] / 8), (int) Math.floor(parked[i][1] / 8), i);
        }
        if (!parkedOn || q() == 0 || parkSt == null || rnOk() == null || parkFor == null || parkFor.ox != ox || parkFor.oy != oy) return;
        if (gs != null) gs.addStatic(parkSt, parkA[0], parkA[1], 0);
    }
    /** Hloubka vody v bodě [m] (0 = sucho). */
    public double waterDepth(double ee, double nn) {
        RnHold rh = rnOk(); if (rh == null) return 0;
        RoadNet.Q q = rnQ.get(); rh.net.probe(ee, nn, groundRaw(ee, nn), q);
        return Double.isNaN(q.waterZ) || Double.isNaN(q.surf) ? 0 : Math.max(0, q.waterZ - q.surf);
    }
    long waterMsgAt;
    /** Voda brzdí: auto a motorka se v hloubce brodí (od ~0,3 m), chodec zpomalí. Vrací hloubku. */
    double wade(double dt) {
        double d = waterDepth(e, n);
        if (d > 0.25 && SystemClock.uptimeMillis() - waterMsgAt > 6000) { waterMsgAt = SystemClock.uptimeMillis(); msg(d > 0.9 ? String.format(Locale.US, "Hluboká voda (%.1f m)!", d) : "Brodíš se vodou"); }
        return d;
    }

    /** Náraz do zaparkovaného auta (obdélník 4,4 × 1,8 m, výška 1,45 m). */
    boolean hitsParked(double ee, double nn, double z0, double z1, double rr) {
        if (!parkedOn || parked.length == 0 || parkFor == null || parkFor.ox != ox || parkFor.oy != oy) return false;
        int ci = (int) Math.floor(ee / 8), cj = (int) Math.floor(nn / 8);
        for (int i = ci - 1; i <= ci + 1; i++) for (int j = cj - 1; j <= cj + 1; j++) {
            int[] a = parkGrid.get(RoadNet.ckey(i, j)); if (a == null) continue;
            for (int q = 1; q <= a[0]; q++) {
                double[] c = parked[a[q]]; double gz = c.length > 4 ? c[4] : groundRaw(c[0], c[1]);
                if (z0 > gz + 1.45 || z1 < gz) continue;
                double dx = ee - c[0], dy = nn - c[1], fx = Math.sin(c[2]), fy = Math.cos(c[2]);
                double al = dx * fx + dy * fy, ac = dx * fy - dy * fx;
                if (Math.abs(al) <= (c.length > 5 ? c[5] / 2 : 2.2) + rr && Math.abs(ac) <= (c.length > 6 ? c[6] / 2 : 0.9) + rr) return true;
            }
        }
        return false;
    }
    static final class Ped { int ri; double s, v, ph; int side, dir; double e, n, hd; }
    final List<Ped> peds = new ArrayList<Ped>(); final java.util.Random pedRnd = new java.util.Random(7);
    /** Chodci: pár lidí chodí po chodnících kolem kamery, na konci chodníku se otočí. */
    void drawPeds(Canvas c, double dt) {
        RnHold rh = rnOk();
        if (!pedsOn || rh == null) { peds.clear(); return; }
        int want = q() == 0 ? 0 : q() == 2 ? 14 : 6;
        for (java.util.Iterator<Ped> it = peds.iterator(); it.hasNext(); ) { Ped p0 = it.next(); if (Math.hypot(p0.e - cx, p0.n - cy) > 280) it.remove(); }
        if (peds.size() < want) {
            double[] st = rh.net.walkStart(cx, cy, 180, pedRnd);
            if (st != null) { Ped p0 = new Ped(); p0.ri = (int) st[0]; p0.s = st[1]; p0.side = (int) st[2]; p0.dir = pedRnd.nextBoolean() ? 1 : -1; p0.v = 1.0 + pedRnd.nextDouble() * 0.6; p0.ph = pedRnd.nextDouble() * 6; peds.add(p0); }
        }
        double[] l = sunVec();
        for (Ped p0 : peds) {
            double ns = p0.s + p0.dir * p0.v * dt;
            double[] w = rh.net.walkPoint(p0.ri, ns, p0.side);
            if (w == null) { p0.dir = -p0.dir; w = rh.net.walkPoint(p0.ri, p0.s, p0.side); } else p0.s = ns;
            if (w == null) { p0.e = 1e9; continue; }
            p0.e = w[0]; p0.n = w[1]; p0.hd = (w[2] / D2R + (p0.dir < 0 ? 180 : 0) + 360) % 360; p0.ph += dt * p0.v * 4.2;
            double dd = Math.hypot(p0.e - cx, p0.n - cy); if (dd > 220) continue;
            double g = ground(p0.e, p0.n);
            Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.walker(p0.ph, 1), p0.e, p0.n, g, p0.hd, 0, 0, 1, l[0], l[1], l[2]);
        }
    }

    /** Ortofoto (z18 ~0,4 m/px, z19 ~0,2 m/px) pro měření šířek a auta: dlaždice z mezipaměti / sítě, posledních 24 v paměti. */
    RoadNet.Ortho orthoSampler(final double ox0, final double oy0, final double k, final int Z) {
        final double la = lat0, lo = lon0;
        final TileCache.Source src = la > 48.5 && la < 51.1 && lo > 12 && lo < 18.9 ? TileCache.CUZK : TileCache.ESRI;
        final java.util.LinkedHashMap<Long, int[]> lru = new java.util.LinkedHashMap<Long, int[]>(32, 0.75f, true);
        final int F = 1 << (20 - Z);
        return new RoadNet.Ortho() { public int rgb(double e, double n) {
            double zx = (ox0 + e * k) / F, zy = (oy0 - n * k) / F; int tx = (int) Math.floor(zx / 256), ty = (int) Math.floor(zy / 256);
            long key = ((long) tx << 32) ^ (ty & 0xFFFFFFFFL);
            int[] a = lru.get(key);
            if (a == null && !lru.containsKey(key)) {
                android.graphics.Bitmap bm = TreeGen.tile(src, Z, tx, ty, tiles);
                if (bm != null && bm.getWidth() == 256 && bm.getHeight() == 256) { a = new int[65536]; bm.getPixels(a, 0, 256, 0, 0, 256, 256); }
                if (bm != null) bm.recycle();
                lru.put(key, a);
                if (lru.size() > 24) { java.util.Iterator<Long> it = lru.keySet().iterator(); it.next(); it.remove(); }
            }
            if (a == null) return 0;
            int ix = (int) (zx - tx * 256), iy = (int) (zy - ty * 256);
            return ix < 0 || iy < 0 || ix > 255 || iy > 255 ? 0 : a[iy * 256 + ix] | 0xFF000000;
        } };
    }

    // terén pod silnicemi: výšky jemnější sítě dlaždice upravené sítí (mezipaměť, nejvýš pár nových za snímek)
    final java.util.LinkedHashMap<Long, Object[]> rnTerC = new java.util.LinkedHashMap<Long, Object[]>(128, 0.75f, true);
    final java.util.concurrent.LinkedBlockingDeque<Object[]> rnTerQ = new java.util.concurrent.LinkedBlockingDeque<Object[]>();
    final java.util.HashSet<Long> rnTerPend = new java.util.HashSet<Long>();
    Thread rnTerTh;
    /** Výšky dlaždice srovnané pod silnicemi a krajinnými modely – počítá vlákno na pozadí, do té doby starší / žádné. */
    float[] rnTerrain(RnHold rh, int lvl, int tx, int ty, int m, double e0, double n0, double L) {
        final long key = ((long) lvl << 52) | ((long) m << 46) | ((long) tx << 23) | (ty & 0x7FFFFF);
        Object[] c; synchronized (rnTerC) { c = rnTerC.get(key); }
        int lv = landVer;
        if (c != null && (Integer) c[1] == (rh != null ? rh.ver : 0) && (Integer) c[2] == dem.version && (Integer) c[3] == lv) return (float[]) c[0];
        synchronized (rnTerPend) {
            if (!rnTerPend.contains(key) && rnTerPend.size() < 64) {
                rnTerPend.add(key);
                rnTerQ.addFirst(new Object[] { key, rh, lvl, tx, ty, m, e0, n0, L, dem.version, lv, landSnap });
                if (rnTerTh == null || !rnTerTh.isAlive()) {
                    rnTerTh = new Thread(new Runnable() { public void run() {
                        DemCache.Sampler sm = new DemCache.Sampler(dem); RoadNet.Q q = new RoadNet.Q();
                        try { while (true) {
                            Object[] j = rnTerQ.poll(20, java.util.concurrent.TimeUnit.SECONDS); if (j == null) return;
                            try { terJob(j, sm, q); } catch (Throwable t) { }
                            finally { synchronized (rnTerPend) { rnTerPend.remove((Long) j[0]); } }
                            postInvalidate();
                        } } catch (InterruptedException e) { }
                    } }, "terrain-roads");
                    rnTerTh.setPriority(Thread.MIN_PRIORITY + 1); rnTerTh.start();
                }
            }
        }
        return c != null ? (float[]) c[0] : null;
    }
    void terJob(Object[] j, DemCache.Sampler sm, RoadNet.Q q) {
        RnHold rh = (RnHold) j[1]; int lvl = (Integer) j[2], tx = (Integer) j[3], ty = (Integer) j[4], m = (Integer) j[5];
        double e0 = (Double) j[6], n0 = (Double) j[7], L = (Double) j[8]; @SuppressWarnings("unchecked") List<Land> land = (List<Land>) j[11];
        double s2 = 256.0 * Math.pow(2, DemCache.Z - lvl);
        float[] h = new float[(m + 1) * (m + 1)];
        for (int jj = 0; jj <= m; jj++) for (int i = 0; i <= m; i++) {
            int v = jj * (m + 1) + i; double ee = e0 + L * i / m, nn = n0 - L * jj / m;
            double b = sm.heightWorld((tx + i / (double) m) * s2, (ty + jj / (double) m) * s2);
            if (Double.isNaN(b)) { h[v] = Float.NaN; continue; }
            double t = rh != null ? rh.net.terrain(ee, nn, b, q) : b;
            if (land != null) for (Land la : land) t = landCut(la, ee, nn, t);
            h[v] = (float) t;
        }
        synchronized (rnTerC) {
            rnTerC.put((Long) j[0], new Object[] { h, rh != null ? rh.ver : 0, (Integer) j[9], (Integer) j[10] });
            if (rnTerC.size() > 420) { java.util.Iterator<Long> it = rnTerC.keySet().iterator(); it.next(); it.remove(); }
        }
    }

    // ---- OSM
    final List<OsmLayer.Tile> osmTiles = new ArrayList<OsmLayer.Tile>();
    double osmR;
    static final int[] ROAD_COL = { 0xF0F2A65A, 0xF0F7D06B, 0xF0F9E79F, 0xF0FFFFFF, 0xF0EDEDED, 0xE0D8D0C0, 0xC0C9A27E };

    void osmVisible() {
        osmTiles.clear();
        if (!roadsOn && !bldOn) return;
        double agl = Math.max(0, cz - ground(cx, cy));
        osmR = clamp(400 + agl * 4, 400, 1500) * (detail == 0 ? 0.6 : detail == 2 ? 1.3 : 1);
        osmTiles.addAll(osm.around(wx(cx), wy(cy), osmR * k20));
    }

    double be(double x) { return (x - ox) / k20; }
    double bn(double y) { return -(y - oy) / k20; }

    static final float[] ROAD_DP = { 3.2f, 2.8f, 2.4f, 2.0f, 1.6f, 1.2f, 1.0f };
    /** Sirka silnice v OpenGL [m] podle druhu (dalnice … cesta). */
    static final double[] ROAD_W = { 14, 9, 8, 7, 5.5, 3.5, 2 };
    /** Barvy v OpenGL: asfalt (hlavni tmavsi), obsluzne svetlejsi, polni a pesi hneda (ne bile cary navigace). */
    static final int[] ROAD_GL = { 0xFF4A4E54, 0xFF50555B, 0xFF575C62, 0xFF5E636A, 0xFF686D74, 0xFF8A8173, 0xFFA48F6E };
    double[] rgE = new double[256], rgN = new double[256], rgU = new double[256];

    /**
     * Silnice do GPU: body zhustene po ~8 m a vyska z terenu v kazdem bodu (sleduje kopce, neutika pod teren),
     * vyska z prave viditelne site terenu (i hrube v dalce), zdvih jen proti probliknuti, spoje bez mezer; u hlavnich bila stredova cara.
     */
    void glRoad(OsmLayer.Road r, int kind, double hDef) {
        long now = lastT;
        if (r.gK < 0 || r.gTer != terrainOn || r.gOx != ox || now - r.gAt > 4000 + (r.hashCode() & 1023)) {   // přepočet zhuštění a terénu jen občas (rozprostřeně)
            glRoadPrep(r, hDef); r.gAt = now; r.gTer = terrainOn; r.gOx = ox;
        }
        int k = r.gK;
        if (k >= rgE.length) { rgE = new double[k * 2]; rgN = new double[k * 2]; rgU = new double[k * 2]; }
        for (int i = 0; i < k; i++) { double pe = r.gE[i], pn = r.gN[i]; rgE[i] = pe; rgN[i] = pn; 
            double g = gs.meshH(pe, pn); g = Double.isNaN(g) ? r.gG[i] : r.bridge ? Math.max(g, r.gG[i]) : g;                    // výška přímo z viditelné sítě terénu
            rgU[i] = g + 0.10 + Math.hypot(pe - cx, pn - cy) * 0.0005; }
        gs.roadStrip(rgE, rgN, rgU, k, ROAD_W[kind], ROAD_GL[kind]);
        if (kind <= 2) {                                                         // stredova cara
            for (int i = 0; i < k; i++) rgU[i] += 0.02;
            gs.roadStrip(rgE, rgN, rgU, k, 0.15, 0xFFE8E8E8);
        }
    }
    /** Zhuštění osy silnice po ~8 m a výška terénu v každém bodu (most: výška z OSM) – do mezipaměti silnice. */
    void glRoadPrep(OsmLayer.Road r, double hDef) {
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
                rgE[k] = pe; rgN[k] = pn; rgU[k] = g;
                k++;
            }
        }
        r.gE = java.util.Arrays.copyOf(rgE, k); r.gN = java.util.Arrays.copyOf(rgN, k); r.gG = java.util.Arrays.copyOf(rgU, k); r.gK = k;
    }

    /** Silnice jako tenka osa polozena na teren (jako v navigaci); vzdalene vedlejsi se vynechaji. */
    final double[] rc = new double[3];
    final float[] rs2 = new float[2];

    void drawRoads(Canvas c) {
        RnHold rh = rnOk();
        Object[] nw = rnNew;
        if (gs != null && nw != null) { @SuppressWarnings("unchecked") List<Object[]> l = (List<Object[]>) nw[1]; for (Object[] o : l) gs.addUpload((GlTerrain.Static) o[0]); }
        if (gs != null && rh != null) for (int i = 0; i < rnSt.size(); i++) {
            double[] a = rnStA.get(i);
            if (Math.hypot(a[0] + 100 - cx, a[1] + 100 - cy) < osmR + (q() == 0 ? 100 : 400)) gs.addStatic(rnSt.get(i), a[0], a[1], 0);
        }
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
                if (gs != null) {                                                // GPU: souvisly pas na terenu; na plátně jen silnice s popiskem
                    if (rh == null || !rnStReady || r.tunnel || !rh.net.has(r.key())) glRoad(r, kind, hDef);
                    if (!lab) continue;
                }
                for (int i = 0; i < nn2; i++) {
                    double ee = be(r.sx[i]), nn = bn(r.sy[i]), h = terrainOn && !Float.isNaN(r.sh[i]) ? r.sh[i] : hDef;
                    if (gs != null && !r.bridge) { double mh = gs.meshH(ee, nn); if (!Double.isNaN(mh)) h = mh; }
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

    final OsmLayer.Labels labels = new OsmLayer.Labels();
    float[] lsx = new float[0], lsy = new float[0];
    final List<OsmLayer.Road> labR = new ArrayList<OsmLayer.Road>();
    final List<float[]> labX = new ArrayList<float[]>(), labY = new ArrayList<float[]>();

    // ---- sceny: budovy + vozidlo serazene podle vzdalenosti
    static int shade(int col, double s) {
        if (!Model3D.BLD_SHADING) return col;
        s = Math.max(0.25, Math.min(1.2, s));
        int r = (int) Math.min(255, ((col >> 16) & 255) * s), g = (int) Math.min(255, ((col >> 8) & 255) * s), b = (int) Math.min(255, (col & 255) * s);
        return (col & 0xFF000000) | (r << 16) | (g << 8) | b;
    }

    final List<OsmLayer.Bld> blds = new ArrayList<OsmLayer.Bld>();
    float[] bx = new float[0], by = new float[0], tx2 = new float[0], ty2 = new float[0];

    // ------------------------------------------------------------ OpenGL: budovy dlaždice jako statická síť (VBO)
    static final class TreeMesh { GlTerrain.Static st; double ae, an, gSum; int tris, ver, rnv; long at; }
    final java.util.HashMap<Long, TreeMesh> treeMeshes = new java.util.HashMap<Long, TreeMesh>();
    volatile boolean treeMeshesClear;
    final java.util.HashMap<Long, int[]> treeChunks = new java.util.HashMap<Long, int[]>(); int treeChunkVer = -1; SimTrees treeChunkOf;
    static final double TREE_CHUNK = 150, TREE_VIEW = 750; static final int TREE_TRIS = 520000;
    /** Stromy na GPU: statické sítě po čtvercích 150 m (nejbližší napřed, rozpočet trojúhelníků), jeden nový čtverec za snímek. */
    void glTrees() {
        SimTrees t = trees;
        if (treeMeshesClear || t == null || !treesOn) { for (TreeMesh m : treeMeshes.values()) if (m.st != null) m.st.release(); treeMeshes.clear(); treeMeshesClear = false; }
        if (!treesOn || t == null || t.n == 0 || gs == null) return;
        if (treeChunkOf != t || treeChunkVer != t.version) {                  // seznam stromů po čtvercích (v px z20)
            treeChunks.clear(); java.util.HashMap<Long, java.util.ArrayList<Integer>> tmp = new java.util.HashMap<Long, java.util.ArrayList<Integer>>();
            double cs = TREE_CHUNK * k20;
            for (int i = 0; i < t.n; i++) { long k = ((long) Math.floor(t.wx[i] / cs) << 32) ^ ((long) Math.floor(t.wy[i] / cs) & 0xFFFFFFFFL); java.util.ArrayList<Integer> l = tmp.get(k); if (l == null) { l = new java.util.ArrayList<Integer>(); tmp.put(k, l); } l.add(i); }
            for (java.util.Map.Entry<Long, java.util.ArrayList<Integer>> en : tmp.entrySet()) { int[] a = new int[en.getValue().size()]; for (int i = 0; i < a.length; i++) a[i] = en.getValue().get(i); treeChunks.put(en.getKey(), a); }
            treeChunkOf = t; treeChunkVer = t.version;
        }
        double cs = TREE_CHUNK * k20, camX = cx * k20 + ox, camY = oy - cy * k20;
        int ci = (int) Math.floor(camX / cs), cj = (int) Math.floor(camY / cs), R = (int) Math.ceil(TREE_VIEW / TREE_CHUNK);
        java.util.ArrayList<long[]> vis = new java.util.ArrayList<long[]>();
        for (int i = ci - R; i <= ci + R; i++) for (int j = cj - R; j <= cj + R; j++) {
            long k = ((long) i << 32) ^ (j & 0xFFFFFFFFL); if (!treeChunks.containsKey(k)) continue;
            double dc = Math.hypot((i + 0.5) * cs - camX, (j + 0.5) * cs - camY) / k20; if (dc > (q() == 0 ? 420 : TREE_VIEW) + TREE_CHUNK) continue;
            vis.add(new long[] { k, (long) dc });
        }
        java.util.Collections.sort(vis, new java.util.Comparator<long[]>() { public int compare(long[] a, long[] b) { return a[1] < b[1] ? -1 : a[1] > b[1] ? 1 : 0; } });
        java.util.HashSet<Long> live = new java.util.HashSet<Long>(); int tris = 0; boolean built = false;
        for (long[] v : vis) {
            int[] ids = treeChunks.get(v[0]); if (tris + ids.length * 40 > (q() == 2 ? TREE_TRIS : q() == 1 ? 220000 : 90000) && tris > 0) break;
            TreeMesh m = treeMeshes.get(v[0]);
            RnHold rq = rnOk();
            boolean stale = m == null || m.ver != t.version || m.rnv != (rq != null ? rq.ver : 0) || lastT - m.at > 3000 && Math.abs(groundSum(t, ids) - m.gSum) > 0.5 * Math.min(ids.length, 16);
            if (m != null && stale && m.ver == t.version) m.at = lastT;
            if (stale && !built) { TreeMesh nm = buildTreeMesh(t, ids, v[0]); if (m != null && m.st != null) m.st.release(); treeMeshes.put(v[0], nm); m = nm; built = true; }
            if (m != null && m.st != null) { gs.addStatic(m.st, m.ae, m.an, 0); tris += m.tris; live.add(v[0]); }
        }
        java.util.Iterator<java.util.Map.Entry<Long, TreeMesh>> it = treeMeshes.entrySet().iterator();
        while (it.hasNext()) { java.util.Map.Entry<Long, TreeMesh> en = it.next(); if (!live.contains(en.getKey())) { if (en.getValue().st != null) en.getValue().st.release(); it.remove(); } }
    }
    double groundSum(SimTrees t, int[] ids) { double s2 = 0; for (int k = 0; k < Math.min(ids.length, 16); k++) { int i = ids[k * Math.max(1, ids.length / 16) % ids.length]; s2 += ground(be(t.wx[i]), bn(t.wy[i])); } return s2; }
    TreeMesh buildTreeMesh(SimTrees t, int[] ids, long key) {
        TreeMesh m = new TreeMesh(); m.ver = t.version; m.at = lastT; m.gSum = groundSum(t, ids);
        m.ae = be(t.wx[ids[0]]); m.an = bn(t.wy[ids[0]]);
        double sa = LIGHT_AZ * D2R, lx = Math.sin(sa), ly = Math.cos(sa);
        smN = 0;
        RnHold rh = rnOk(); m.rnv = rh != null ? rh.ver : 0;
        for (int i : ids) {
            double e0 = be(t.wx[i]), n0 = bn(t.wy[i]), g = ground(e0, n0), hh = t.h[i], rr = t.r[i], cb = t.crownBase(i);
            if (rh != null && rh.net.paved(e0, n0, 0.4)) continue;                    // zatoulaný strom na silnici / chodníku
            int hs = i * 1103515245 + 12345; double rot = (hs >>> 8 & 1023) / 1023.0 * Math.PI, var = 0.85 + (hs >>> 18 & 255) / 255.0 * 0.3;
            boolean con = t.kind[i] == 1;
            int base = con ? 0xFF2C5A33 : ((hs >>> 3 & 3) == 0 ? 0xFF557A2A : 0xFF3F7A30);
            double tr = 0.14 + 0.018 * hh;
            // kmen: pětiboký, zužující se ke koruně
            for (int k = 0; k < 5; k++) {
                double a1 = rot + k * 1.2566, a2 = a1 + 1.2566, f = 0.62 + 0.45 * Math.max(0, Math.sin(a1 + 0.63) * lx + Math.cos(a1 + 0.63) * ly);
                int cc = shade(0xFF5B4632, f); double t2 = tr * 0.65, zt = g + cb + 0.4;
                double ex1 = e0 + tr * Math.sin(a1), nx1 = n0 + tr * Math.cos(a1), ex2 = e0 + tr * Math.sin(a2), nx2 = n0 + tr * Math.cos(a2);
                double ux1 = e0 + t2 * Math.sin(a1), uy1 = n0 + t2 * Math.cos(a1), ux2 = e0 + t2 * Math.sin(a2), uy2 = n0 + t2 * Math.cos(a2);
                smV(ex1, nx1, g, m.ae, m.an, cc); smV(ex2, nx2, g, m.ae, m.an, cc); smV(ux2, uy2, zt, m.ae, m.an, cc);
                smV(ex1, nx1, g, m.ae, m.an, cc); smV(ux2, uy2, zt, m.ae, m.an, cc); smV(ux1, uy1, zt, m.ae, m.an, cc);
            }
            int K = 8;
            double[] jit = new double[K]; for (int k = 0; k < K; k++) jit[k] = 0.82 + ((hs >>> (k * 3 % 24)) & 7) / 7.0 * 0.32;   // nepravidelná koruna
            if (con) {                                                        // jehličnan: tři patra kuželů
                for (int lev = 0; lev < 3; lev++) {
                    double zb = g + cb + (hh - cb) * (lev * 0.3), zt = g + cb + (hh - cb) * (lev == 2 ? 1.0 : 0.42 + lev * 0.3), rb = rr * (1 - lev * 0.27);
                    for (int k = 0; k < K; k++) {
                        double a1 = rot + k * 2 * Math.PI / K, a2 = a1 + 2 * Math.PI / K, am = (a1 + a2) / 2, r1 = rb * jit[k], r2 = rb * jit[(k + 1) % K];
                        int cc = shade(base, var * (0.6 + 0.45 * Math.max(0, Math.sin(am) * lx + Math.cos(am) * ly) + 0.08 * lev));
                        smV(e0 + r1 * Math.sin(a1), n0 + r1 * Math.cos(a1), zb, m.ae, m.an, cc); smV(e0 + r2 * Math.sin(a2), n0 + r2 * Math.cos(a2), zb, m.ae, m.an, cc); smV(e0, n0, zt, m.ae, m.an, cc);
                    }
                }
            } else {                                                          // listnáč: koruna ze tří prstenců (spodek, nejširší místo, vršek)
                double z0 = g + cb, z1 = g + cb + (hh - cb) * 0.22, z2 = g + cb + (hh - cb) * 0.55, z3 = g + cb + (hh - cb) * 0.85, zt = g + hh;
                double[] rz = { rr * 0.55, rr, rr * 0.72 }, zz = { z1, z2, z3 };
                for (int k = 0; k < K; k++) {
                    double a1 = rot + k * 2 * Math.PI / K, a2 = a1 + 2 * Math.PI / K, am = (a1 + a2) / 2;
                    double sun = Math.max(0, Math.sin(am) * lx + Math.cos(am) * ly);
                    double j1 = jit[k], j2 = jit[(k + 1) % K];
                    double[] xa = new double[3], ya = new double[3], xb = new double[3], yb = new double[3];
                    for (int q = 0; q < 3; q++) { xa[q] = e0 + rz[q] * j1 * Math.sin(a1); ya[q] = n0 + rz[q] * j1 * Math.cos(a1); xb[q] = e0 + rz[q] * j2 * Math.sin(a2); yb[q] = n0 + rz[q] * j2 * Math.cos(a2); }
                    int cB = shade(base, var * (0.45 + 0.25 * sun)), cM = shade(base, var * (0.62 + 0.4 * sun)), cU = shade(base, var * (0.72 + 0.45 * sun)), cT = shade(base, var * (0.82 + 0.4 * sun));
                    smV(xa[0], ya[0], zz[0], m.ae, m.an, cB); smV(xb[0], yb[0], zz[0], m.ae, m.an, cB); smV(e0, n0, z0, m.ae, m.an, cB);            // spodek
                    smV(xa[0], ya[0], zz[0], m.ae, m.an, cM); smV(xb[0], yb[0], zz[0], m.ae, m.an, cM); smV(xb[1], yb[1], zz[1], m.ae, m.an, cM);   // dolní pás
                    smV(xa[0], ya[0], zz[0], m.ae, m.an, cM); smV(xb[1], yb[1], zz[1], m.ae, m.an, cM); smV(xa[1], ya[1], zz[1], m.ae, m.an, cM);
                    smV(xa[1], ya[1], zz[1], m.ae, m.an, cU); smV(xb[1], yb[1], zz[1], m.ae, m.an, cU); smV(xb[2], yb[2], zz[2], m.ae, m.an, cU);   // horní pás
                    smV(xa[1], ya[1], zz[1], m.ae, m.an, cU); smV(xb[2], yb[2], zz[2], m.ae, m.an, cU); smV(xa[2], ya[2], zz[2], m.ae, m.an, cU);
                    smV(xa[2], ya[2], zz[2], m.ae, m.an, cT); smV(xb[2], yb[2], zz[2], m.ae, m.an, cT); smV(e0, n0, zt, m.ae, m.an, cT);            // vršek
                }
            }
        }
        m.tris = smN / 3;
        m.st = new GlTerrain.Static(smXyz, smCol, smN);
        return m;
    }

    static final class BldMesh { GlTerrain.Static st; double ae, an; int nb, propVer, nan, tries, roofVer, brnoVer; boolean ter; long at; }
    // ---------------------------------------------------------------- barvy střech z ortofota (vzorky uvnitř půdorysu)
    final java.util.concurrent.LinkedBlockingQueue<OsmLayer.Tile> roofQ = new java.util.concurrent.LinkedBlockingQueue<OsmLayer.Tile>();
    Thread roofThread; public boolean roofOrtho = true;
    void queueRoofs(OsmLayer.Tile t) {
        if (!roofOrtho || t.roofTried || t.b.isEmpty()) return;
        t.roofTried = true; roofQ.offer(t);
        if (roofThread == null || !roofThread.isAlive()) {
            roofThread = new Thread(new Runnable() { public void run() {
                try { while (true) { OsmLayer.Tile q = roofQ.poll(30, java.util.concurrent.TimeUnit.SECONDS); if (q == null) return; sampleRoofs(q); postInvalidate(); } }
                catch (InterruptedException e) { }
            } }, "roof-colors");
            roofThread.setPriority(Thread.MIN_PRIORITY); roofThread.start();
        }
    }
    /** Ortofoto z17 (~0,8 m/px) pod dlaždicí budov: barva střechy = průměr středních jasů z bodů uvnitř obrysu. */
    void sampleRoofs(OsmLayer.Tile t) {
        double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
        for (OsmLayer.Bld b : t.b) { x0 = Math.min(x0, b.x0); y0 = Math.min(y0, b.y0); x1 = Math.max(x1, b.x1); y1 = Math.max(y1, b.y1); }
        final int Z = 18, F = 1 << (20 - Z);                                    // px z20 → px z18 (~0,4 m/px: pozná i hřeben střechy)
        int tx0 = (int) Math.floor(x0 / F / 256), tx1 = (int) Math.floor(x1 / F / 256), ty0 = (int) Math.floor(y0 / F / 256), ty1 = (int) Math.floor(y1 / F / 256);
        if ((tx1 - tx0 + 1) * (ty1 - ty0 + 1) > 64) return;
        double la = lat0, lo = lon0;
        TileCache.Source src = la > 48.5 && la < 51.1 && lo > 12 && lo < 18.9 ? TileCache.CUZK : TileCache.ESRI;
        java.util.HashMap<Long, int[]> px = new java.util.HashMap<Long, int[]>();
        for (int ty = ty0; ty <= ty1; ty++) for (int tx = tx0; tx <= tx1; tx++) {
            android.graphics.Bitmap bm = TreeGen.tile(src, Z, tx, ty, tiles);
            if (bm == null && src != TileCache.ESRI) bm = TreeGen.tile(TileCache.ESRI, Z, tx, ty, tiles);
            if (bm == null) continue;
            int w = bm.getWidth(), h = bm.getHeight(); int[] a = new int[w * h]; bm.getPixels(a, 0, w, 0, 0, w, h); bm.recycle();
            if (w != 256 || h != 256) continue;
            px.put(((long) tx << 32) | (ty & 0xFFFFFFFFL), a);
        }
        if (px.isEmpty()) return;
        int[] smp = new int[49];
        for (OsmLayer.Bld b : t.b) {
            int k = 0; int g = 7;
            for (int i = 0; i < g; i++) for (int j = 0; j < g; j++) {
                double x = b.x0 + (b.x1 - b.x0) * (i + 0.5) / g, y = b.y0 + (b.y1 - b.y0) * (j + 0.5) / g;
                if (!OsmLayer.inside(b, x, y)) continue;
                double zx = x / F, zy = y / F; int tx = (int) Math.floor(zx / 256), ty = (int) Math.floor(zy / 256);
                int[] a = px.get(((long) tx << 32) | (ty & 0xFFFFFFFFL)); if (a == null) continue;
                int ix = (int) (zx - tx * 256), iy = (int) (zy - ty * 256); if (ix < 0 || iy < 0 || ix > 255 || iy > 255) continue;
                smp[k++] = a[iy * 256 + ix];
            }
            if (k < 2) continue;
            Integer[] o = new Integer[k]; for (int i = 0; i < k; i++) o[i] = smp[i];
            java.util.Arrays.sort(o, new Comparator<Integer>() { public int compare(Integer p1, Integer p2) { return lum(p1) - lum(p2); } });
            int r = 0, gg = 0, bl = 0, m = 0;
            for (int i = k / 4; i < Math.max(k / 4 + 1, k - k / 4); i++) { int c = o[i]; r += (c >> 16) & 255; gg += (c >> 8) & 255; bl += c & 255; m++; }
            r /= m; gg /= m; bl /= m;
            if (gg > r + 25 && gg > bl + 15) continue;                         // zelená = strom přes střechu, nechat výchozí
            b.ridge = ridgeOf(b, px, F);
            b.roofCol = 0xFF000000 | Math.min(255, (int) (r * 1.08)) << 16 | Math.min(255, (int) (gg * 1.08)) << 8 | Math.min(255, (int) (bl * 1.08));
            double aM = (b.x1 - b.x0) * (b.y1 - b.y0) / (k20 * k20);           // velká budova (hala, nákupní centrum, nádraží): střecha jako fotka
            if (aM > 300 && b.ridge != 1 && b.ridge != 2) {
                double st = 2.0 * k20; int tw = (int) Math.min(48, Math.ceil((b.x1 - b.x0) / st) + 1), th = (int) Math.min(48, Math.ceil((b.y1 - b.y0) / st) + 1);
                st = Math.max((b.x1 - b.x0) / Math.max(1, tw - 1), (b.y1 - b.y0) / Math.max(1, th - 1));
                int[] tex = new int[tw * th]; int got = 0;
                for (int jy = 0; jy < th; jy++) for (int ix2 = 0; ix2 < tw; ix2++) {
                    double zx = (b.x0 + ix2 * st) / F, zy = (b.y0 + jy * st) / F; int tx = (int) Math.floor(zx / 256), ty = (int) Math.floor(zy / 256);
                    int[] a = px.get(((long) tx << 32) | (ty & 0xFFFFFFFFL)); if (a == null) continue;
                    int qx = (int) (zx - tx * 256), qy = (int) (zy - ty * 256); if (qx < 0 || qy < 0 || qx > 255 || qy > 255) continue;
                    int c = a[qy * 256 + qx]; tex[jy * tw + ix2] = 0xFF000000 | Math.min(255, (int) (((c >> 16) & 255) * 1.06)) << 16 | Math.min(255, (int) (((c >> 8) & 255) * 1.06)) << 8 | Math.min(255, (int) ((c & 255) * 1.06)); got++;
                }
                if (got > tw * th / 2) { b.texW = tw; b.texH = th; b.texStep = st; b.roofTex = tex; }
            }
        }
        t.roofVer++;
    }
    static int lum(int c) { return ((c >> 16) & 255) * 3 + ((c >> 8) & 255) * 6 + (c & 255); }
    /** Osa hřebene z ortofota (obdélníkový dům): poloviny sedlové střechy mají od slunce různý jas. */
    static byte ridgeOf(OsmLayer.Bld b, java.util.HashMap<Long, int[]> px, int F) {
        if (b.x.length != 4) return 0;
        double cxp = (b.x[0] + b.x[1] + b.x[2] + b.x[3]) / 4, cyp = (b.y[0] + b.y[1] + b.y[2] + b.y[3]) / 4;
        double ux = (b.x[1] - b.x[0]) / 2, uy = (b.y[1] - b.y[0]) / 2, vx = (b.x[2] - b.x[1]) / 2, vy = (b.y[2] - b.y[1]) / 2;
        double sA0 = 0, sA1 = 0, sB0 = 0, sB1 = 0, s1 = 0, s2 = 0; int nA0 = 0, nA1 = 0, nB0 = 0, nB1 = 0, m = 0;
        for (int i = -4; i <= 4; i++) for (int j = -4; j <= 4; j++) {
            if (i == 0 || j == 0) continue;
            double a = i / 5.0, c = j / 5.0, x = cxp + ux * a + vx * c, y = cyp + uy * a + vy * c;
            double zx = x / F, zy = y / F; int tx = (int) Math.floor(zx / 256), ty = (int) Math.floor(zy / 256);
            int[] t = px.get(((long) tx << 32) | (ty & 0xFFFFFFFFL)); if (t == null) continue;
            int ix = (int) (zx - tx * 256), iy = (int) (zy - ty * 256); if (ix < 0 || iy < 0 || ix > 255 || iy > 255) continue;
            double l = lum(t[iy * 256 + ix]) / 10.0; s1 += l; s2 += l * l; m++;
            if (c > 0) { sA1 += l; nA1++; } else { sA0 += l; nA0++; }        // rozdělení napříč hranou 1 → hřeben podél hrany 0
            if (a > 0) { sB1 += l; nB1++; } else { sB0 += l; nB0++; }
        }
        if (m < 30 || nA0 == 0 || nA1 == 0 || nB0 == 0 || nB1 == 0) return 0;
        double dA = Math.abs(sA1 / nA1 - sA0 / nA0), dB = Math.abs(sB1 / nB1 - sB0 / nB0), sd = Math.sqrt(Math.max(0, s2 / m - (s1 / m) * (s1 / m)));
        if (Math.max(dA, dB) > 9 && Math.max(dA, dB) > 1.7 * Math.min(dA, dB)) return (byte) (dA > dB ? 1 : 2);
        double area = Math.abs((b.x[1] - b.x[0]) * (b.y[2] - b.y[1]) - (b.y[1] - b.y[0]) * (b.x[2] - b.x[1]));
        if (sd < 6 && area > 0) return 3;
        return 0;
    }
    final java.util.HashMap<OsmLayer.Tile, BldMesh> bldMeshes = new java.util.HashMap<OsmLayer.Tile, BldMesh>();
    int bldPropVer;
    float[] smXyz = new float[3 * 4096]; int[] smCol = new int[4096]; float[] smUv = new float[2 * 4096]; int smN;
    float uvU = -1, uvV = -1;                                                   // fasáda: souřadnice oken pro další vrchol (−1 = bez oken)
    void smV(double e0, double n0, double u0, double ae, double an, int c) {
        if (smN == smCol.length) { smXyz = java.util.Arrays.copyOf(smXyz, smXyz.length * 2); smCol = java.util.Arrays.copyOf(smCol, smCol.length * 2); smUv = java.util.Arrays.copyOf(smUv, smUv.length * 2); }
        smXyz[3 * smN] = (float) (e0 - ae); smXyz[3 * smN + 1] = (float) (n0 - an); smXyz[3 * smN + 2] = (float) u0; smUv[2 * smN] = uvU; smUv[2 * smN + 1] = uvV; smCol[smN++] = c;
    }
    void smF(double e0, double n0, double u0, double ae, double an, int c, double fu, double fv) { uvU = (float) fu; uvV = (float) fv; smV(e0, n0, u0, ae, an, c); uvU = uvV = -1; }
    /** Decentní barvy fasád (krémová, okrová, pískově žlutá, světle šedá, lososová, šalvějová, šedomodrá, bílá). */
    static final int[] FACADE = { 0xFFE9DEC6, 0xFFE4D0A6, 0xFFEDE1B4, 0xFFD9D8D3, 0xFFE4C6B4, 0xFFD2DABF, 0xFFCBD3DA, 0xFFEEECE6, 0xFFE8D8C0, 0xFFDCCBB4 };
    static final int[] ROOFS = { 0xFFA4523F, 0xFF8A4A3A, 0xFF545860, 0xFFB0624A, 0xFF6E5A50 };
    /** Budovy všech viditelných dlaždic do GPU: síť dlaždice se staví jen při změně (donačtení, terén, nemovitosti), nejvýš 1 za snímek. */
    // ---------------------------------------------------------------- multiplayer (stejná Wi-Fi / hotspot)
    public SimMulti multi;
    private final android.graphics.RectF tagR = new android.graphics.RectF();
    /** Odešle vlastní stav (15× za s) a nakreslí ostatní hráče s jmenovkou a vzdáleností. */
    void drawPlayers(Canvas c) {
        SimMulti m = multi;
        if (m == null || !m.on) return;
        long now = System.currentTimeMillis();
        if (mode != FREE && !camMode(mode)) {
            double[] ll = SimMulti.latLonOfW20(ox + e * k20, oy - n * k20);
            int sub = rcModel() ? rcType : mode == DRONE && fpv ? 1 : 0;
            double[] mv = mpVel();
            m.send(now, mode, sub, ll[0], ll[1], u, yaw, pitch, roll, spd, mv[0], mv[1], mv[2], size(), mpFlags());
        }
        double[] l = sunVec();
        for (SimMulti.Player q : m.players(now)) {
            double[] w = en(q.lat, q.lon);
            Model3D.Mesh mm = playerModel(q.type, q.sub);
            boolean rc = q.sub != 0 && (q.type == PLANE || q.type == HELI);
            double sc = rc ? 0.1 : 1;
            if (mm != null) Model3D.draw(c, p, pth, projector, cx, cy, cz, mm, w[0], w[1], q.alt, q.yaw, q.pitch, q.roll, sc, l[0], l[1], l[2]);
            if (q.type == HELI && mm != null)
                Model3D.draw(c, p, pth, projector, cx, cy, cz, rc ? Model3D.rcRotor(q.sub, rotorPh) : Model3D.heliRotor(rotorPh), w[0], w[1], q.alt, q.yaw, q.pitch, q.roll, sc, l[0], l[1], l[2]);
            double dist = Math.sqrt((w[0] - cx) * (w[0] - cx) + (w[1] - cy) * (w[1] - cy) + (q.alt - cz) * (q.alt - cz));
            if (proj(w[0], w[1], q.alt + (rc ? 1.2 : 3.5), pt)) {
                String tag = q.name + "  " + (dist >= 1000 ? Math.round(dist / 100) / 10.0 + " km" : Math.round(dist) + " m");
                txt.setTextSize(12 * d);
                float tw = txt.measureText(tag);
                p.setStyle(Paint.Style.FILL); p.setColor(0xAA0B1A2A);
                tagR.set(pt[0] - tw / 2 - 5 * d, pt[1] - 14 * d, pt[0] + tw / 2 + 5 * d, pt[1] + 4 * d); c.drawRoundRect(tagR, 4 * d, 4 * d, p);
                int tc = txt.getColor(); txt.setColor(0xFF81D4FA);
                c.drawText(tag, pt[0] - tw / 2, pt[1], txt);
                txt.setColor(tc);
            }
        }
    }
    /** 3D model stroje jiného hráče (druh = režim simulace, sub = typ RC modelu / FPV). */
    static Model3D.Mesh playerModel(int type, int sub) {
        switch (type) {
            case DRONE: return sub == 1 ? Model3D.M_FPV5 : Model3D.M_DRONE;
            case ROBOT: return Model3D.M_ROBOT;
            case RC: return Model3D.M_RC;
            case CAR: return Model3D.M_CAR;
            case PLANE: return sub == RC_BIXLER ? Model3D.M_BIXLER : sub == RC_TORO ? Model3D.M_TORO : sub == RC_CORSAIR ? Model3D.M_CORSAIR : Model3D.M_PLANE;
            case WALK: return Model3D.walker(0, 0);
            case BIKE: return Model3D.bike(0);
            case MOTO: return Model3D.M_MOTO;
            case JET: return Model3D.M_JET;
            case HELI: return sub == RC_TREX250 ? Model3D.M_TREX250 : sub == RC_TREX450 ? Model3D.M_TREX450 : Model3D.M_HELI;
            default: return null;
        }
    }

    // ---------------------------------------------------------------- alternativní mapa: 3D model Brna z magistrátu
    public boolean brnoOn; public BrnoCity brno;
    private int brnoSeen = -1;
    void glBrno() {
        if (brno == null && brnoOn && gs != null) {
            final DemCache.Sampler ds = new DemCache.Sampler(dem);
            brno = new BrnoCity(MapStorage.root(getContext()), new BrnoCity.Proj() {
                public double[] en(double la, double lo) { return SimBase.this.en(la, lo); }
                public double ground(double e, double n) { return terrainOn ? ds.heightWorld(wx(e) / 32, wy(n) / 32) : Double.NaN; }
            });
            brno.setOrtho(orthoSampler(ox, oy, k20, 18));
        }
        if (brno == null) return;
        boolean want = brnoOn && gs != null && bldOn;
        if (brno.enabled && !want) { brno.enabled = false; brno.clear(); }
        brno.enabled = want;
        if (!want) return;
        brno.camera(lat0 + cy / 111320.0, lon0 + cx / (111320.0 * Math.cos(Math.toRadians(lat0))));
        for (BrnoCity.Mesh m : brno.ready()) if (m.st != null) gs.addStatic(m.st, m.ae, m.an, 0);
    }
    /** Verze čtverců Brna pro OSM budovy (v místě čtverce se nekreslí). */
    double[] ovE = new double[16], ovN = new double[16];
    int brnoVer() { return brno != null && brno.enabled ? brno.version : -1; }

    void glBuildings() {
        if (!bldOn || gs == null) return;
        long now = lastT; boolean built = false;
        int pv = props != null ? props.version : 0;
        java.util.HashSet<OsmLayer.Tile> live = new java.util.HashSet<OsmLayer.Tile>(osmTiles);
        for (OsmLayer.Tile t : osmTiles) {
            if (t.b.isEmpty()) continue;
            BldMesh m = bldMeshes.get(t);
            queueRoofs(t);
            boolean stale = m == null || m.nb != t.b.size() || m.propVer != pv || m.ter != terrainOn || m.roofVer != t.roofVer || m.brnoVer != brnoVer() || m.nan > 0 && now - m.at > (m.tries < 12 ? 3000 : 15000);   // výšky terénu se donačítají (zpočátku po 3 s, pak po 15 s, dokud nejsou všechny)
            if (stale && !built) { BldMesh nm = buildBldMesh(t, pv); nm.tries = m != null && m.nb == nm.nb && m.propVer == pv ? m.tries + 1 : 0; if (m != null && m.st != null) m.st.release(); bldMeshes.put(t, nm); m = nm; built = true; }
            if (m != null && m.st != null) gs.addStatic(m.st, m.ae, m.an, 0);
        }
        java.util.Iterator<java.util.Map.Entry<OsmLayer.Tile, BldMesh>> it = bldMeshes.entrySet().iterator();
        while (it.hasNext()) { java.util.Map.Entry<OsmLayer.Tile, BldMesh> en = it.next(); if (!live.contains(en.getKey())) { if (en.getValue().st != null) en.getValue().st.release(); it.remove(); } }
    }
    BldMesh buildBldMesh(OsmLayer.Tile t, int pv) {
        BldMesh m = new BldMesh(); m.nb = t.b.size(); m.propVer = pv; m.ter = terrainOn; m.at = lastT; m.roofVer = t.roofVer; m.brnoVer = brnoVer(); BrnoCity bc = m.brnoVer >= 0 ? brno : null;
        OsmLayer.Bld b0 = t.b.get(0); m.ae = be(b0.cx); m.an = bn(b0.cy);
        boolean anyProp = !propList().isEmpty();
        double sa = LIGHT_AZ * D2R, lx = Math.sin(sa), ly = Math.cos(sa);
        smN = 0;
        for (int bi = 0; bi < m.nb; bi++) {
            OsmLayer.Bld b = t.b.get(bi);
            if (anyProp && inProp(be(b.cx), bn(b.cy), 0) != null) continue;      // místo ní model nemovitosti
            if (bc != null) {                                                    // 3D model Brna: OSM dům schovat jen tam, kde ho model opravdu má
                int kk = b.x.length; if (ovE.length < kk) { ovE = new double[kk]; ovN = new double[kk]; }
                for (int i = 0; i < kk; i++) { ovE[i] = be(b.x[i]); ovN[i] = bn(b.y[i]); }
                if (bc.overlap(be(b.cx), bn(b.cy), ovE, ovN, kk) >= 0.5) continue;
            }
            double base = terrainOn ? OsmLayer.base(b, dem) : Double.NaN;
            if (Double.isNaN(base)) { base = Double.isNaN(h0) ? 0 : h0; if (terrainOn) m.nan++; }
            int n2 = b.x.length;
            if (re.length < n2) { re = new double[n2]; rn = new double[n2]; rh = new double[n2]; }
            double gmin = base;
            boolean cornerMiss = false;
            for (int i = 0; i < n2; i++) {
                re[i] = be(b.x[i]); rn[i] = bn(b.y[i]);
                if (terrainOn) {                                                // jen skutečná výška terénu – náhradní 0 / výška startu dřív protáhla stěnu o stovky metrů dolů
                    double g = dem.heightWorld(b.x[i] / 32, b.y[i] / 32);
                    if (Double.isNaN(g)) cornerMiss = true; else gmin = Math.min(gmin, g);
                }
            }
            if (cornerMiss && terrainOn) m.nan++;                               // až terén dorazí, budova se přestaví
            gmin = Math.max(gmin, base - 12);                                  // svah pod budovou nejvýš 12 m (pojistka proti chybným výškám)
            double top = base + b.h, bot = b.minH > 0.5 ? base + b.minH : Math.min(gmin, base) - 0.4;   // spodek až pod terén u nejnižšího rohu (nelétá nad svahem)
            int hs = (int) (((long) Math.floor(b.cx) * 73856093L) ^ ((long) Math.floor(b.cy) * 19349663L)) & 0x7FFFFFFF;
            int wc = b.color == 0xFFE3D6C2 ? FACADE[hs % FACADE.length] : b.color;
            // valbová střecha u domků (obdélník do 350 m², do 16 m)
            double roofH = 0; int r0 = 0; double area = 0;
            for (int i = 0; i < n2; i++) { int j = (i + 1) % n2; area += re[i] * rn[j] - re[j] * rn[i]; }
            area = Math.abs(area) / 2;
            if (n2 == 4 && b.minH < 0.5 && b.h >= 4 && b.h <= 16 && area < 350 && b.color != 0xFFB8BCC2) {
                boolean rect = true; double[] el = new double[4];
                for (int i = 0; i < 4; i++) {
                    int j = (i + 1) % 4, k2 = (i + 2) % 4;
                    double ax = re[j] - re[i], ay = rn[j] - rn[i], bx = re[k2] - re[j], by = rn[k2] - rn[j];
                    el[i] = Math.hypot(ax, ay);
                    if (Math.abs(ax * bx + ay * by) > 0.2 * el[i] * Math.hypot(bx, by)) rect = false;
                }
                if (rect && b.ridge == 3) rect = false;                          // plochá podle ortofota
                if (rect) {
                    r0 = b.ridge == 1 ? 0 : b.ridge == 2 ? 1 : el[0] >= el[1] ? 0 : 1;
                    double sh = r0 == 0 ? el[1] : el[0];
                    roofH = Math.min(b.h * (b.ridge != 0 ? 0.5 : 0.45), Math.max(1.5, Math.min(5.0, sh * (b.ridge != 0 ? 0.5 : 0.42))));
                }
            }
            double wt = top - roofH, fh = 3.0; int lev = Math.max(1, (int) Math.round((wt - base) / fh)); fh = (wt - base) / lev;
            for (int i = 0; i < n2; i++) {
                int j = (i + 1) % n2;
                double e1 = re[i], n1 = rn[i], e2 = re[j], nn2 = rn[j];
                double de = e2 - e1, dn = nn2 - n1, len = Math.hypot(de, dn);
                if (len < 1e-6) continue;
                double ne = b.ccw ? dn / len : -dn / len, nN = b.ccw ? -de / len : de / len;
                boolean fac = b.h >= 4;
                int c = (shade(wc, 0.66 + 0.42 * Math.max(-0.25, ne * lx + nN * ly)) & 0x00FFFFFF) | (fac ? 0xFE000000 : 0xFF000000);   // alfa 254 = fasáda s okny
                int nw = (int) Math.floor(len / 2.7); double u1 = fac && nw >= 1 ? nw : -1, u0 = fac && nw >= 1 ? 0 : -1;
                double vb = (bot - base) / fh, vt = (wt - base) / fh;
                if (!fac) { vb = vt = -1; }
                smF(e1, n1, bot, m.ae, m.an, c, u0, vb); smF(e2, nn2, bot, m.ae, m.an, c, u1, vb); smF(e2, nn2, wt, m.ae, m.an, c, u1, vt);
                smF(e1, n1, bot, m.ae, m.an, c, u0, vb); smF(e2, nn2, wt, m.ae, m.an, c, u1, vt); smF(e1, n1, wt, m.ae, m.an, c, u0, vt);
            }
            int rc = b.roofCol != 0 ? b.roofCol : roofH > 0 ? ROOFS[(hs / 7) % ROOFS.length] : shade(b.h < 10 ? 0xFFA9746A : 0xFFA8ADB3, 1.1);
            if (roofH > 0) {
                int a0 = r0, a1 = (r0 + 1) % 4, a2 = (r0 + 2) % 4, a3 = (r0 + 3) % 4;
                double cxr = (re[0] + re[1] + re[2] + re[3]) / 4, cyr = (rn[0] + rn[1] + rn[2] + rn[3]) / 4;
                double ux = re[a1] - re[a0], uy = rn[a1] - rn[a0], L = Math.hypot(ux, uy), Wd = Math.hypot(re[a2] - re[a1], rn[a2] - rn[a1]); ux /= L; uy /= L;
                boolean gable = b.ridge == 1 || b.ridge == 2;
                double hl = gable ? L / 2 : Math.max(0, (L - Wd) / 2);              // sedlová: hřeben přes celou délku, štíty
                double R0e = cxr - ux * hl, R0n = cyr - uy * hl, R1e = cxr + ux * hl, R1n = cyr + uy * hl;
                double[][] face = { { re[a0], rn[a0], re[a1], rn[a1], R1e, R1n, R0e, R0n }, { re[a2], rn[a2], re[a3], rn[a3], R0e, R0n, R1e, R1n } };
                for (double[] f : face) {
                    double mx = (f[0] + f[2]) / 2 - cxr, my = (f[1] + f[3]) / 2 - cyr, ml = Math.max(1e-6, Math.hypot(mx, my));
                    int cc = shade(rc, 0.78 + 0.35 * Math.max(-0.3, (mx * lx + my * ly) / ml));
                    smV(f[0], f[1], wt, m.ae, m.an, cc); smV(f[2], f[3], wt, m.ae, m.an, cc); smV(f[4], f[5], top, m.ae, m.an, cc);
                    smV(f[0], f[1], wt, m.ae, m.an, cc); smV(f[4], f[5], top, m.ae, m.an, cc); smV(f[6], f[7], top, m.ae, m.an, cc);
                }
                double[][] tri = { { re[a1], rn[a1], re[a2], rn[a2], R1e, R1n }, { re[a3], rn[a3], re[a0], rn[a0], R0e, R0n } };
                for (double[] f : tri) {
                    double mx = (f[0] + f[2]) / 2 - cxr, my = (f[1] + f[3]) / 2 - cyr, ml = Math.max(1e-6, Math.hypot(mx, my));
                    int cc = shade(gable ? wc : rc, (gable ? 0.66 : 0.78) + (gable ? 0.42 : 0.35) * Math.max(-0.3, (mx * lx + my * ly) / ml));   // štít v barvě fasády
                    smV(f[0], f[1], wt, m.ae, m.an, cc); smV(f[2], f[3], wt, m.ae, m.an, cc); smV(f[4], f[5], top, m.ae, m.an, cc);
                }
            } else {
                if (b.roof == null) b.roof = GlTerrain.Frame.triangulate(re, rn, n2);
                for (int k = 0; k + 2 < b.roof.length; k += 3) for (int q = 0; q < 3; q++) { int v = b.roof[k + q]; smV(re[v], rn[v], top, m.ae, m.an, rc); }
                int[] tx = b.roofTex;
                if (tx != null) {                                                    // fotografická textura velké střechy: buňky celé uvnitř půdorysu, těsně nad střechou
                    int tw = b.texW, th = b.texH; double st = b.texStep, zt = top + 0.04;
                    boolean[] in = new boolean[tw * th];
                    for (int jy = 0; jy < th; jy++) for (int ix2 = 0; ix2 < tw; ix2++) in[jy * tw + ix2] = tx[jy * tw + ix2] != 0 && OsmLayer.inside(b, b.x0 + ix2 * st, b.y0 + jy * st);
                    for (int jy = 0; jy + 1 < th; jy++) for (int ix2 = 0; ix2 + 1 < tw; ix2++) {
                        int i00 = jy * tw + ix2, i10 = i00 + 1, i01 = i00 + tw, i11 = i01 + 1;
                        if (!(in[i00] && in[i10] && in[i01] && in[i11])) continue;
                        double xa = be(b.x0 + ix2 * st), xb = be(b.x0 + (ix2 + 1) * st), ya = bn(b.y0 + jy * st), yb = bn(b.y0 + (jy + 1) * st);
                        smV(xa, ya, zt, m.ae, m.an, tx[i00]); smV(xb, ya, zt, m.ae, m.an, tx[i10]); smV(xb, yb, zt, m.ae, m.an, tx[i11]);
                        smV(xa, ya, zt, m.ae, m.an, tx[i00]); smV(xb, yb, zt, m.ae, m.an, tx[i11]); smV(xa, yb, zt, m.ae, m.an, tx[i01]);
                    }
                }
                if (b.h >= 7) for (int i = 0; i < n2; i++) {                      // atika plochých střech
                    int j = (i + 1) % n2; int cc = shade(wc, 0.8);
                    smV(re[i], rn[i], top, m.ae, m.an, cc); smV(re[j], rn[j], top, m.ae, m.an, cc); smV(re[j], rn[j], top + 0.5, m.ae, m.an, cc);
                    smV(re[i], rn[i], top, m.ae, m.an, cc); smV(re[j], rn[j], top + 0.5, m.ae, m.an, cc); smV(re[i], rn[i], top + 0.5, m.ae, m.an, cc);
                }
            }
        }
        m.st = new GlTerrain.Static(smXyz, smCol, smUv, smN);
        return m;
    }

    // ------------------------------------------------------------ popisky: bez překrývání (první vykreslený vyhrává) a názvy měst a obcí na horizontu
    final ArrayList<float[]> lblRects = new ArrayList<float[]>();
    /** Je místo pro popisek (obdélník x, y vlevo nahoře, w, h)? Když ano, zabere ho. */
    boolean lblFree(float x, float y, float w, float h) {
        for (float[] r : lblRects) if (x < r[2] && x + w > r[0] && y < r[3] && y + h > r[1]) return false;
        lblRects.add(new float[] { x, y, x + w, y + h }); return true;
    }
    public boolean placeNamesOn = true; Places placesDb;
    private final Paint plcPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    static final double[] PLC_RNG = { 60000, 35000, 12000, 5000, 4000, 2000 };
    Places.Place[] plcList; long plcAt; double plcX, plcY; int plcRev = -1;
    void drawPlaceNames(Canvas c) {
        if (!placeNamesOn || mode == MODCAM || mode == OPCAM) return;
        if (placesDb == null) placesDb = new Places(getContext().getFilesDir(), new TileCache.Listener() { public void onTile() { postInvalidate(); } });
        double R = 60000 * k20, cwx = ox + cx * k20, cwy = oy - cy * k20;
        final double[] RNG = PLC_RNG;
        long nowMs = android.os.SystemClock.uptimeMillis();
        // dotaz do databáze míst + řazení jen 1× za sekundu nebo po posunu kamery o > 300 m (dřív každý snímek)
        if (plcList == null || nowMs - plcAt > 1000 || Math.hypot(cwx - plcX, cwy - plcY) > 300 * k20 || plcRev != placesDb.rev()) {
            final List<Places.Place> l = placesDb.in(cwx - R, cwy - R, cwx + R, cwy + R, 11, cwx, cwy);
            final double[] dd = new double[l.size()]; Integer[] ord = new Integer[l.size()];
            for (int i = 0; i < ord.length; i++) { Places.Place p = l.get(i); ord[i] = i; dd[i] = Math.hypot((p.wx - ox) / k20 - cx, -(p.wy - oy) / k20 - cy); }
            java.util.Arrays.sort(ord, new Comparator<Integer>() { public int compare(Integer a, Integer b) { int r = l.get(a).rank - l.get(b).rank; return r != 0 ? r : Double.compare(dd[a], dd[b]); } });
            Places.Place[] so = new Places.Place[ord.length]; for (int i = 0; i < so.length; i++) so[i] = l.get(ord[i]);
            plcList = so; plcAt = nowMs; plcX = cwx; plcY = cwy; plcRev = placesDb.rev();
        }
        if (plcList.length == 0) return;
        float[] a = new float[3];
        plcPaint.setShadowLayer(3 * d, 0, 0, 0xFF000000);
        int shown = 0;
        for (Places.Place p : plcList) {
            int rk = Math.max(0, Math.min(5, p.rank));
            double e = (p.wx - ox) / k20, n = -(p.wy - oy) / k20, dist = Math.hypot(e - cx, n - cy);
            if (dist > RNG[rk] || dist < 80 || p.name == null || p.name.length() == 0) continue;
            double g = groundVis(e, n);
            if (Double.isNaN(g)) g = Double.isNaN(h0) ? 0 : h0;
            if (!proj(e, n, g + Math.max(15, dist * 0.015), a)) continue;
            if (a[0] < -50 || a[0] > W + 50 || a[1] < 0 || a[1] > H) continue;
            boolean behind = hidden(a[0], a[1], a[2]);
            float ts = (rk == 0 ? 15 : rk == 1 ? 13.5f : rk == 2 ? 12.5f : 11) * d; plcPaint.setTextSize(ts);
            String s = p.name, s2 = dist >= 1000 ? Math.round(dist / 1000) + " km" : Math.round(dist) + " m";
            float w1 = plcPaint.measureText(s); plcPaint.setTextSize(ts * 0.8f); float w2 = plcPaint.measureText(s2); float tw = Math.max(w1, w2);
            if (!lblFree(a[0] - tw / 2 - 3 * d, a[1] - ts * 1.9f, tw + 6 * d, ts * 2.1f)) continue;
            int col = rk <= 1 ? 0xFFFFF59D : rk == 2 ? 0xFFFFFFFF : 0xFFE0E0E0;
            if (behind) col = (col & 0x00FFFFFF) | 0xA0000000;                   // za kopcem: průhledně (směr pro orientaci)
            plcPaint.setColor(col); plcPaint.setTextSize(ts); plcPaint.setFakeBoldText(rk <= 1);
            c.drawText(s, a[0] - w1 / 2, a[1] - ts * 0.9f, plcPaint);
            plcPaint.setFakeBoldText(false); plcPaint.setTextSize(ts * 0.8f); plcPaint.setColor((col & 0x00FFFFFF) | (behind ? 0x90000000 : 0xD0000000));
            c.drawText(s2, a[0] - w2 / 2, a[1] + ts * 0.05f, plcPaint);
            if (++shown >= 40) break;
        }
        plcPaint.setShadowLayer(0, 0, 0, 0);
    }

    void drawScene(Canvas c) {
        blds.clear(); lblRects.clear();
        boolean anyProp = !propList().isEmpty();
        if (gs != null) glBuildings();                                       // GPU: budovy z VBO po dlaždicích, ne po jedné
        if (gs != null) glTrees();                                           // přídavná vrstva stromů
        if (gs != null) glParked();                                          // zaparkovaná auta z ortofota
        glBrno();                                                            // alternativní mapa: 3D model Brna (magistrát)
        glClouds();                                                          // vložená mračna bodů (bez OpenGL vzorek níž)
        if (gs == null && !cloudPlaces.isEmpty()) canvasClouds(c);
        if (bldOn && gs == null) for (OsmLayer.Tile t : osmTiles) queueRoofs(t);
        if (bldOn && gs == null) for (OsmLayer.Tile t : osmTiles) for (OsmLayer.Bld b : t.b) if (Math.hypot(be(b.cx) - cx, bn(b.cy) - cy) < osmR && (!anyProp || inProp(be(b.cx), bn(b.cy), 0) == null)) blds.add(b);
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
        drawPlaceNames(c);
        drawPlayers(c);                                                          // multiplayer: ostatní hráči na stejné Wi-Fi
        if (modValid && mode != MODCAM) {                              // skutecny robot (modul) podle jeho GPS a kurzu
            double[] w = en(modLat, modLon), l = sunVec();
            Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.M_ROBOT, w[0], w[1], ground(w[0], w[1]), modYaw, 0, 0, 1.5, l[0], l[1], l[2]);
            if (proj(w[0], w[1], groundVis(w[0], w[1]) + 1.2, pt)) { txt.setTextSize(10 * d); c.drawText("Modul", pt[0] - 14 * d, pt[1], txt); txt.setTextSize(12 * d); }
        }
    }

    /** Majak nad modulem a operatorem (videt i z dalky) s popisem a vzdalenosti; z letadla i spojnice k cili. */
    void drawMarkers(Canvas c) {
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
            String ml = (t == 0 ? "Modul" : "Operátor") + String.format(Locale.US, " %.1f km", dist / 1000);
            lblFree(b[0] + 6 * d, b[1] - 8 * d, txt.measureText(ml) + 4 * d, 15 * d); c.drawText(ml, b[0] + 8 * d, b[1] + 4 * d, txt);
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

    double[] qe = new double[4], qn = new double[4], qh = new double[4], re = new double[16], rn = new double[16], rh = new double[16];

    /** Budova: steny k kamere a strecha, orez predni rovinou; vynecha se, kdyz je cela schovana za terenem. */
    void drawBld(Canvas c, OsmLayer.Bld b) {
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
            if (gs != null) { if (b.roof == null) b.roof = GlTerrain.Frame.triangulate(re, rn, n2); gs.trisIdx(re, rn, rh, b.roof, shade(b.roofCol != 0 ? b.roofCol : b.h < 10 ? 0xFFA9746A : 0xFFA8ADB3, (b.roofCol != 0 ? 1.0 : 1.1) * lit)); return; }
            if (polyPath(re, rn, rh, n2)) {
                p.setStyle(Paint.Style.FILL); p.setColor(shade(b.roofCol != 0 ? b.roofCol : b.h < 10 ? 0xFFA9746A : 0xFFA8ADB3, (b.roofCol != 0 ? 1.0 : 1.1) * lit)); c.drawPath(pth, p);
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(0x44000000); c.drawPath(pth, p);
            }
        }
    }

    Model3D.Mesh model() {
        switch (mode) {
            case DRONE: return fpv ? Model3D.M_FPV5 : Model3D.M_DRONE;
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

    final Model3D.Proj projector = new Model3D.Proj() { public boolean proj(double a, double b, double h, float[] o) { return SimBase.this.proj(a, b, h, o); } };

    static final double LIGHT_AZ = 150, LIGHT_EL = 50;

    /** Pevny smer svetla pro modely (nezavisi na slunci ani noci). */
    double[] sunVec() {
        double sa = LIGHT_AZ * D2R, se = LIGHT_EL * D2R;
        return new double[] { Math.cos(se) * Math.sin(sa), Math.cos(se) * Math.cos(sa), Math.sin(se) };
    }

    boolean hideVeh;
    void drawVehicle(Canvas c) {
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

    double wheelOdo;
    /** Pohyblivé díly vlastního vozidla: kola (kutálení, natočení, pérování), křidélka, výškovka, směrovka. */
    void setAnim() {
        double steer = 0, ail = 0, elev = 0, rud = 0, steerIn = Math.abs(rx) > 0.05 ? rx : lx;
        if (mode == CAR && pcar != null) steer = -pcar.steer;
        else if (mode == RC || mode == CAR) steer = steerIn * 0.45;
        if (airplane() || mode == RCPLANE) { ail = clamp(rx, -1, 1) * 0.35; elev = clamp(-ry, -1, 1) * 0.35; rud = -clamp(lx, -1, 1) * 0.4; if (onGround) steer = lx * 0.35; }
        Model3D.anim(wheelOdo, steer, ail, elev, rud);
        if (mode == CAR && pcar != null) {                                     // pérování: kola zůstávají na zemi, karoserie se naklání
            double pd = -clamp(pcar.ax * 0.25, -3, 3) * D2R, rd = clamp(-pcar.ay * 0.45, -5, 5) * D2R;
            double[] wx = { 1.465, 1.465, -1.465, -1.465 }, wy = { -0.845, 0.845, -0.845, 0.845 };
            for (int i = 0; i < 4; i++) Model3D.animSusp[i] = clamp(-(wx[i] * Math.sin(pd) - wy[i] * Math.sin(rd)), -0.1, 0.1);
        }
    }
    void drawVehicle2(Canvas c, Model3D.Mesh m) {
        double[] l = sunVec();
        double ms = modelScale();
        setAnim();
        try { Model3D.draw(c, p, pth, projector, cx, cy, cz, m, e, n, u, yaw, pitch, roll, ms, l[0], l[1], l[2], view == 1); } finally { Model3D.animOff(); }
        if (mode == JET) {                                                    // podvozek nizko, vyzbroj na zavesech
            if (gearPos > 0.05) Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.M_JET_GEAR, e, n, u + (1 - gearPos) * 0.9, yaw, pitch, roll, 1, l[0], l[1], l[2]);   // vysouvá se z trupu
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
    void shadow(Canvas c) {
        if (mode == FREE || camMode(mode)) return;
        double sz = size(), w = mode == HELI ? 3.5 : mode == PLANE ? 11 : mode == JET ? 13.6 : mode == CAR ? 1.8 : mode == WALK ? 0.5 : twoWheel() ? 0.7 : sz * 0.8, l = mode == WALK ? 0.4 : sz;
        double g = ground(e, n), hgt = Math.max(0, u - g);
        double el = 70 * D2R, off = hgt / Math.tan(el), sa = (LIGHT_AZ + 180) * D2R;      // stin skoro pod vozidlem (ne podle slunce)
        double se = e + off * Math.sin(sa), sn = n + off * Math.cos(sa);
        double s = Math.sin(yaw * D2R), cc = Math.cos(yaw * D2R);
        double[][] q = { { l / 2, w / 2 }, { l / 2, -w / 2 }, { -l / 2, -w / 2 }, { -l / 2, w / 2 } };
        if (gs != null) {
            if (GlTerrain.deriv && GlTerrain.shadows == 2 && hgt < 40) return;            // skutečný stín z grafiky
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
    final Transit transit;
    public boolean transitOn, transitSynth;
    int synthN;
    double synthE = Double.NaN, synthNn;
    int synthVer = -1;
    Transit.Veh nearVeh, yieldVeh;
    double nearVehD = Double.NaN;
    long hitAt;

    double[] refEN() { return mode == FREE || camMode(mode) ? new double[] { cx, cy } : new double[] { e, n }; }

    void synthUpdate() {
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

    Object[] way(OsmLayer.Road r, int type) {
        double[] ee = new double[r.x.length], nn = new double[r.x.length];
        for (int i = 0; i < ee.length; i++) { ee[i] = be(r.x[i]); nn[i] = bn(r.y[i]); }
        return new Object[] { type, ee, nn };
    }

    void drawTransit(Canvas c, double dt) {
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
            if (dd < 400) Model3D.anim(Math.hypot(v.ve, v.vn) * now / 1000.0, 0, 0, 0, 0);        // kola se točí podle rychlosti
            try { Model3D.draw(c, p, pth, projector, cx, cy, cz, Model3D.transit(v.type), w[0], w[1], g, Double.isNaN(q[2]) ? 0 : q[2], 0, 0, sc, l[0], l[1], l[2]); } finally { Model3D.animOff(); }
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
    Transit.Veh mustYield(double vE, double vN) {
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

    String transitHud() {
        if (!transitOn && !transitSynth) return null;
        String s = "Doprava: " + (transitOn ? transit.status : "živá vyp.") + (transitSynth ? " · sim " + transit.synthCount() : "");
        if (nearVeh != null) s += String.format(Locale.US, " · nejblíž %s %s %.0f m", Transit.typeName(nearVeh.type), nearVeh.label(), nearVehD);
        if (yieldVeh != null) s += " · DÁVÁM PŘEDNOST";
        return s;
    }

    // ---- skutecny letecky provoz: filtrovane trajektorie a 3D modely
    void drawPlanes(Canvas c) {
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
    List<String> hudLines = new ArrayList<String>();
    long hudAt;
    float hudW;

    /** Vsechna data v HUD (jinak jen jeden radek: rezim, rychlost, vyska) – prepina tlacitko Data. */
    public boolean hudFull;
    List<String> hudShow = new ArrayList<String>();

    void hud(Canvas c, long now) {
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
    List<String> compactHud() {
        List<String> l = new ArrayList<String>();
        String m = modeName() + (gl != null ? " · OpenGL" : glFail != null ? " · OpenGL chyba" : "");
        if (!(mode == FREE || camMode(mode))) m += String.format(Locale.US, " · %.0f m nad terénem", u - ground(e, n));
        l.add(m);
        String rdl = raidLine(); if (rdl != null) l.add(rdl);
        String rl = routeLine(); if (rl != null) l.add(rl);
        return l;
    }

    /** Max. rychlost budiku podle vozidla [km/h]. */
    double speedoMax() {
        switch (mode) {
            case CAR: return 320; case MOTO: return 300; case BIKE: return 60; case WALK: return 12; case ROBOT: return 10;
            case RC: return 100; case DRONE: return 100; case PLANE: return 320; case HELI: return 350; case JET: return 2600;
            default: return 0;
        }
    }

    /** Rychlomer: kulaty budik dole uprostred (mezi packami), rucicka + cislo; u letadel a dronu i vyska a stoupani. */
    void speedo(Canvas c) {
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
    List<String> hudText() {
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
                + (brno != null && brno.enabled ? " · Brno 3D " + brno.status : "")
                + (airOn ? " · ADS-B: " + air.status : ""));
        return l;
    }

    /** Části HUDu mířící do scény – kreslí se s ní. */
    void hudWorld(Canvas c) {
        if (mode == JET || mode == HELI) {                          // zamerny kruh: kam leti zbran (600 m pred nosem)
            double cp = Math.cos(pitch * D2R), dd = 600;
            if (proj(e + dd * cp * Math.sin(yaw * D2R), n + dd * cp * Math.cos(yaw * D2R), u + 1 + dd * Math.sin(pitch * D2R), pt)) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xCC69F0AE);
                c.drawCircle(pt[0], pt[1], 14 * d, p); c.drawLine(pt[0] - 22 * d, pt[1], pt[0] - 8 * d, pt[1], p); c.drawLine(pt[0] + 8 * d, pt[1], pt[0] + 22 * d, pt[1], p);
                p.setStyle(Paint.Style.FILL);
            }
        }
    }

    void hudPart2(Canvas c, long now, List<String> l, float lh, float x0, float y0, float mw) {
        c.drawRect(x0 - 4 * d, y0 - lh, x0 + mw + 4 * d, y0 + (l.size() - 1) * lh + 6 * d, bg);
        for (int i = 0; i < l.size(); i++) c.drawText(l.get(i), x0, y0 + i * lh, txt);
        if (now < msgUntil) {
            txt.setTextSize(18 * d);
            float tw = txt.measureText(msg);
            c.drawRect(W / 2f - tw / 2 - 10 * d, H * 0.3f - 24 * d, W / 2f + tw / 2 + 10 * d, H * 0.3f + 10 * d, bg);
            c.drawText(msg, W / 2f - tw / 2, H * 0.3f, txt);
            txt.setTextSize(12 * d);
        }
        if (airplane() || mode == DRONE) {                         // umely horizont v kokpitu
            if (view == 1) {
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xCCFFEB3B);
                c.drawLine(W / 2f - 40 * d, H / 2f, W / 2f - 12 * d, H / 2f, p); c.drawLine(W / 2f + 12 * d, H / 2f, W / 2f + 40 * d, H / 2f, p);
                c.drawCircle(W / 2f, H / 2f, 3 * d, p);
            }
        }
    }

    // ============================================================ trajektorie z planovace misi (FlightPlan / Traj): zobrazeni, let, uprava ve 3D
    /** Klepnuti na bod planu na obrazovce; true = zpracovano. */
    public interface PxTap { boolean px(float x, float y); }
    public volatile PxTap planTap;
    public volatile Traj trajT; public Traj.Guide trajG; public boolean trajAp; public int planSel = -1;
    /** Pozadovana rychlost {E, N, U, kurz} pro dron (stepDrone), jinak null. */
    double[] trajV; private long trajResAt; private double[] tE, tN;

    /** Nastavi plan; teren a budovy bere ze simulace. Vola se z hlavniho vlakna. */
    public void setPlan(FlightPlan f) {
        Traj t = new Traj(f); tE = new double[t.n]; tN = new double[t.n];
        double[] o = en(f.oLat(), f.oLon());
        for (int i = 0; i < t.n; i++) { double[] q = en(f.lat(t.N[i]), f.lon(t.E[i])); tE[i] = q[0] - o[0]; tN[i] = q[1] - o[1]; }
        resolveTraj(t); trajG = new Traj.Guide(t); race = null; trajT = t; trajAp = false; postInvalidate();
    }
    private void resolveTraj(final Traj t) {
        t.resolve(new Traj.Env() { public double ground(double la, double lo) { double[] q = en(la, lo); return SimBase.this.ground(q[0], q[1]); } public double top(double la, double lo) { return Double.NaN; } });
        trajResAt = SystemClock.uptimeMillis();
    }
    /** Postavi stroj na zacatek: dron a vrtulnik na zem u startu, auto na zacatek trasy, letadlo za letu na zacatek. */
    public void planToStart() {
        Traj t = trajT; if (t == null || t.n < 2) return;
        resolveTraj(t); trajG = new Traj.Guide(t); FlightPlan f = t.f; boolean air = f.plane(); double[] o = en(f.oLat(), f.oLon()), s = en(f.lat(t.N[0]), f.lon(t.E[0])), q = air || f.ground() ? s : o;
        e = q[0]; n = q[1]; yaw = t.Y[0]; place(air); e = q[0]; n = q[1]; roadPending = false; yaw = t.Y[0]; u = ground(e, n);
        if (air) { u = t.U[0]; onGround = false; spd = f.speed; thr = lever = 0.6f; apHdg = yaw; apAlt = u; apSpd = f.speed; trajG.st = Traj.Guide.FOLLOW; aimPending = false; }
        race = f.veh == FlightPlan.V_RACE && t.U != null ? new RaceFly(t) : null;
        if (race != null) { e = s[0]; n = s[1]; u = race.p[2]; ve_ = vn_ = vu_ = 0; yaw = t.Y[0]; pitch = roll = 0; }
        planHome = false; mavicReset(); planRth(false);
        if (f.veh == FlightPlan.V_MAVIC) { Mavic mq = new Mavic(); mq.reset(yaw); double[] w = Mavic.wind(f); mq.mE = w[0]; mq.mN = w[1]; mavic = mq; } else mavic = null;
        manualAt = 0;
    }
    /** Zavodni 3D let (RaceFly) misto obycejneho vedeni; raceBusy = poloha uz je spocitana, fyzika dronu se v tomhle kroku preskoci. */
    public volatile RaceFly race; boolean raceBusy;
    void racePose(RaceFly r) { }
    /** Letovy model Mavicu, kdyz ho plan pouziva; planHome = po konci trasy uz zacal navrat. */
    public volatile Mavic mavic; boolean mavicHome, planHome; void mavicReset() { } void planRth(boolean on) { }
    private void raceTick(double dt, Traj t, double[] o) {
        RaceFly r = race; if (crashed) return;
        r.p[0] = e - o[0]; r.p[1] = n - o[1]; r.p[2] = u; r.v[0] = ve_; r.v[1] = vn_; r.v[2] = vu_;
        int k = Math.max(1, (int) Math.ceil(dt / 0.004)); for (int i = 0; i < k; i++) r.step(dt / k);
        double ne = o[0] + r.p[0], nn = o[1] + r.p[1];
        if (r.st == 1 && hitsBuilding(ne, nn, r.p[2] - 0.05, r.p[2] + 0.05, 0.12)) { trajAp = false; raceBusy = true; crash(String.format(Locale.US, "Náraz %.0f km/h – dej ↺ Na start", spd * 3.6)); return; }
        e = ne; n = nn; u = r.p[2]; ve_ = r.v[0]; vn_ = r.v[1]; vu_ = r.v[2]; spd = Math.sqrt(ve_ * ve_ + vn_ * vn_ + vu_ * vu_); onGround = false; racePose(r); raceBusy = true; if (trajG != null) { trajG.s = r.s; trajG.st = r.st == 2 ? Traj.Guide.DONE : Traj.Guide.FOLLOW; }
    }
    /** Rizeni po trajektorii: z pozadovane rychlosti (vektorove pole) vypocita packy stroje. Pilot ho packou prerusi, po 3 s pokracuje. */
    void trajTick(double dt) {
        Traj t = trajT; Traj.Guide g = trajG; trajV = null;
        if (!trajAp || g == null || t.n < 2) return;
        long now = SystemClock.uptimeMillis();
        if (now - manualAt < 3000) return;
        if (race == null && now - trajResAt > 3000) resolveTraj(t);                                 // teren se nacita postupne
        double[] o = en(t.f.oLat(), t.f.oLon()); double k = 1;                       // plan pocita v rovine od sveho pocatku; na stovky metru stejne jako mapa
        if (race != null && mode == DRONE) { raceTick(dt, t, o); return; }
        Mavic mv = mode == DRONE ? mavic : null; if (mv == null) g.step((e - o[0]) * k, (n - o[1]) * k, u, dt); else g.step(e - o[0] + mv.errE(), n - o[1] + mv.errN(), u + mv.errU(), dt);      // Mavic se ridi polohou z GPS
        double s = Math.sin(yaw * D2R), c = Math.cos(yaw * D2R), hv = Math.hypot(g.vE, g.vN), cr = hv > 0.2 ? (Math.atan2(g.vE, g.vN) / D2R + 360) % 360 : yaw, he = ((cr - yaw + 540) % 360) - 180, hy = ((g.yaw - yaw + 540) % 360) - 180;
        lx = ly = rx = ry = 0;
        if (mode == DRONE) {
            trajV = new double[] { g.vE, g.vN, g.vU, g.yaw };
            if (g.st == Traj.Guide.DONE && t.f.end == FlightPlan.E_LAND) { if (onGround) { trajV = null; return; } trajV[2] = u - ground(e, n) > 3 ? -Math.min(2, t.f.vDown) : -0.7; }
            else if (g.st == Traj.Guide.DONE && t.f.end == FlightPlan.E_RTH) { trajV = null; if (!planHome) { planHome = true; mavicReset(); planRth(true); msg("Konec trasy, návrat domů"); } }
            return;
        }
        if (mode == HELI) {
            double aE = clamp((g.vE - ve_) * 1.4 + 0.3 * g.vE, -4, 4), aN = clamp((g.vN - vn_) * 1.4 + 0.3 * g.vN, -4, 4), af = aE * s + aN * c, ar = aE * c - aN * s;
            ry = (float) clamp(Math.atan(af / G) / D2R / 35, -1, 1); rx = (float) clamp(Math.atan(ar / G) / D2R / 40, -1, 1); lx = (float) clamp(hy / 60, -1, 1); ly = (float) clamp(g.vU / 9, -1, 1);
            if (g.st == Traj.Guide.CLIMB) ly = (float) Math.max(ly, 0.2);
        } else if (mode == RC || mode == CAR) {
            double vT = g.st == Traj.Guide.DONE || g.st == Traj.Guide.WAIT ? 0 : hv * Math.max(0.35, Math.cos(clamp(he, -80, 80) * D2R)), v = Math.abs(spd), ld = Math.max(1.0, v * 0.6), wb = mode == RC ? 0.27 : 2.93, mx = mode == RC ? 30 : 34;
            double st = Math.atan2(2 * wb * Math.sin(clamp(he, -90, 90) * D2R), ld) / D2R; rx = (float) clamp(st / (mx / (1 + v * v / 400)), -1, 1);
            ly = (float) clamp((vT - spd) * 0.5 + (vT > 0.3 ? 0.2 : 0), -1, 1);
        } else if (airplane()) {
            apOn = atOn = true; apSpd = g.st == Traj.Guide.DONE ? t.f.speed : t.V[t.idx(g.s)];
            if (g.st == Traj.Guide.DONE) apHdg = (yaw + 30) % 360; else { apHdg = cr; apAlt = u + clamp(g.vU, -t.f.vDown, t.f.vUp) / 0.12; }
        } else trajAp = false;
    }
    private String mvTxt() { Mavic q = mavic; return q == null || mode != DRONE ? "" : q.text(); }
    String trajInfo() {
        Traj t = trajT; Traj.Guide g = trajG;
        if (t.n < 2) return "Plán: klepni na zem a přidej body";
        if (!trajAp) return "Plán: " + t.f.summary(t);
        return SystemClock.uptimeMillis() - manualAt < 3000 ? "Řídíš ručně – trajektorie pokračuje za 3 s bez páčky" : race != null ? race.text() : g == null ? "" : g.st == Traj.Guide.DONE && mode == DRONE && t.f.end != FlightPlan.E_HOLD ? (onGround ? "Přistáno" : t.f.end == FlightPlan.E_LAND ? "Trajektorie: přistávám" : "Trajektorie: návrat domů") + mvTxt() : g.text() + mvTxt();
    }
    /** Bod planu nejbliz k mistu na obrazovce (do 28 dp), -1 = zadny. */
    public int planAt(float x, float y) {
        Traj t = trajT; if (t == null) return -1; float[] a = new float[3]; int b = -1; double bd = 28 * d;
        for (int i = 0; i < t.f.pts.size(); i++) { double[] q = planPos(i); if (proj(q[0], q[1], q[2], a)) { double z = Math.hypot(a[0] - x, a[1] - y); if (z < bd) { bd = z; b = i; } } }
        return b;
    }
    private double[] planPos(int i) {
        Traj t = trajT; FlightPlan.P p = t.f.pts.get(i); double[] q = en(p.lat, p.lon); double g = ground(q[0], q[1]);
        return new double[] { q[0], q[1], t.f.ground() ? g + 0.2 : t.f.altRef == FlightPlan.AGL ? g + p.alt : t.homeG + p.alt, g };
    }
    static int speedCol(double k) { k = Math.max(0, Math.min(1, k)); int r = (int) (255 * Math.min(1, 2 * (1 - k))), g = (int) (230 * Math.min(1, 2 * k)); return 0xFF000040 | r << 16 | g << 8; }
    /** Krivka (barva = rychlost), sloupky bodu, vektory Bezier, brany. */
    void drawTraj(Canvas c) {
        Traj t = trajT; double[] te = tE, tn = tN; if (t == null) return;
        double[] o = en(t.f.oLat(), t.f.oLon()); float[] a = new float[3], b = new float[3];
        p.setStrokeCap(Paint.Cap.ROUND); p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(4 * d);
        if (t.n > 1 && t.U != null && te.length == t.n) {
            int st = Math.max(1, t.n / 500); boolean ok = false; double off = t.f.ground() ? 0.15 : 0;
            for (int i = 0; ; i = Math.min(t.n - 1, i + st)) {
                boolean v = Math.hypot(o[0] + te[i] - cx, o[1] + tn[i] - cy) < 2500 && projVis(o[0] + te[i], o[1] + tn[i], t.U[i] + off, b);
                if (v && ok) { p.setColor(trajAp && trajG != null && t.S[i] < trajG.s ? 0xFF9E9E9E : speedCol(t.V[i] / Math.max(0.5, t.vMax))); c.drawLine(a[0], a[1], b[0], b[1], p); }
                ok = v; a[0] = b[0]; a[1] = b[1]; if (i == t.n - 1) break;
            }
        }
        txt.setTextSize(11 * d);
        for (int i = 0; i < t.f.pts.size(); i++) {
            FlightPlan.P q = t.f.pts.get(i); double[] w = planPos(i); if (Math.hypot(w[0] - cx, w[1] - cy) > 3000) continue;
            if (q.gate && i < t.ptS.length && t.n > 1) {                                  // brana: ctverec kolmo na smer letu
                int k = t.idx(t.ptS[i]), k1 = Math.min(t.n - 1, k + 1), k0 = Math.max(0, k - 1); double h = Math.atan2(t.E[k1] - t.E[k0], t.N[k1] - t.N[k0]), pe = Math.cos(h) * q.gateW / 2, pn = -Math.sin(h) * q.gateW / 2, z = q.gateW / 2; float[][] s = new float[4][3];
                if (projVis(w[0] - pe, w[1] - pn, w[2] - z, s[0]) && projVis(w[0] + pe, w[1] + pn, w[2] - z, s[1]) && projVis(w[0] + pe, w[1] + pn, w[2] + z, s[2]) && projVis(w[0] - pe, w[1] - pn, w[2] + z, s[3])) { p.setStyle(Paint.Style.STROKE); p.setColor(0xFFFF6D00); p.setStrokeWidth(5 * d); for (int j = 0; j < 4; j++) c.drawLine(s[j][0], s[j][1], s[(j + 1) % 4][0], s[(j + 1) % 4][1], p); }
            }
            if (!projVis(w[0], w[1], w[2], b)) continue; float bx = b[0], by = b[1]; boolean sel = i == planSel;
            if (projVis(w[0], w[1], w[3], a)) { p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0x9900E5FF); c.drawLine(a[0], a[1], bx, by, p); }
            if (sel && t.f.curve == FlightPlan.C_BEZIER) { double[] h = t.handle(i); if (projVis(w[0] + h[0], w[1] + h[1], w[2] + h[2], a)) { p.setStrokeWidth(3 * d); p.setColor(0xFFE040FB); c.drawLine(bx, by, a[0], a[1], p); p.setStyle(Paint.Style.FILL); c.drawCircle(a[0], a[1], 6 * d, p); } }
            p.setStyle(Paint.Style.FILL); p.setColor(sel ? 0xFFE040FB : q.hold > 0 ? 0xFF42A5F5 : i == 0 ? 0xFF43A047 : 0xFF00838F); c.drawCircle(bx, by, (sel ? 12 : 9) * d, p);
            String s = String.valueOf(i + 1); c.drawText(s, bx - txt.measureText(s) / 2, by + 4 * d, txt);
        }
        p.setStrokeCap(Paint.Cap.BUTT); txt.setTextSize(12 * d);
    }

    // ============================================================ trasa z mapy: zobrazeni a autopilot
    // Stejny RouteFollower jako navigace na mape; vystupem jsou "packy" (rychlost, zataceni, vyska) –
    // stejne rozhrani pujde pozdeji poslat podvozku robota nebo letovemu kontroleru.

    public RoutePlan route;
    public boolean routeAp;
    RouteFollower rf;
    RouteFollower.State rs;
    long manualAt;
    String apState = "";
    double[] rtE = new double[0], rtN = new double[0], rtA = new double[0], rtS = new double[0];

    /** Nastavi trasu; s autopilotem postavi vozidlo na start natocene po trase. */
    boolean keepPos;
    /** Nová trasa za jízdy (přepočet): bez přesunu vozidla na start trasy. */
    void setRouteLive(RoutePlan r) { keepPos = true; try { setRoute(r, true); } finally { keepPos = false; } }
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
        if (ap && np >= 2 && !camMode(mode) && mode != FREE && !keepPos) {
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
    double apLimit = Double.NaN;

    /**
     * Rychlostni limit silnice pod vozidlem podle druhu z OSM (nejblizsi usek do 25 m): dalnice/rychlostni 130, silnice I. tridy 90,
     * II. tridy 80, III. tridy 60, mistni/obytna 50, obsluzna a polni 30, cesta 15. Bez dat 50.
     */
    double roadLimitKmh(double pe, double pn) {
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

    double apAcc; long offSince, rerouteAt; volatile boolean rerouting;
    /** Mimo trasu déle než 4 s a dál než 25 m: přepočítat trasu po silnicích z místa, kde auto je (ne se vracet přes pole). */
    void rerouteTick(RouteFollower.State s) {
        long now = SystemClock.uptimeMillis();
        if (!s.off || Math.abs(s.xtrack) < 25) { offSince = 0; return; }
        if (offSince == 0) offSince = now;
        if (rerouting || now - offSince < 4000 || now - rerouteAt < 20000 || route == null || route.wps.size() < 2) return;
        rerouteAt = now; rerouting = true;
        RoutePlan p = route.copyInput();
        RoutePlan.Wp last = p.wps.get(p.wps.size() - 1);
        p.wps.clear(); p.wps.add(new RoutePlan.Wp(lat(n), lon(e), 0)); p.wps.add(last);
        apState = "mimo trasu – přepočítávám po silnicích";
        Router.compute(p, osm, new Router.Done() { public void done(final RoutePlan np, String err) {
            rerouting = false;
            if (np == null) { msg("Přepočet trasy nevyšel – vracím se na původní"); return; }
            post(new Runnable() { public void run() { setRouteLive(np); msg(String.format(Locale.US, "Nová trasa z tohoto místa: %.1f km", np.dist / 1000)); } });
        } });
    }
    void routeAutopilot() {
        long now = SystemClock.uptimeMillis();
        yieldVeh = null;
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
                double vT = cruise;
                if (car) {
                    // předvídání: zatáčky a nižší limity před sebou (výjezd z dálnice) → včas zpomalit; a_boční 3 m/s², brzdění 2,8 m/s²
                    double aLat = 3.0, aBr = 2.8, scan = Math.min(s.remain, spd * spd / (2 * aBr) + 80);
                    for (double d = 0; d < scan; d += 5) {
                        double[] q0 = route.at(s.along + d), q1 = route.at(s.along + d + 8), q2 = route.at(s.along + d + 16);
                        double ba = RoutePlan.bearing(q0[0], q0[1], q1[0], q1[1]), bb = RoutePlan.bearing(q1[0], q1[1], q2[0], q2[1]);
                        double kap = Math.abs(((bb - ba + 540) % 360) - 180) * D2R / 8;          // křivost 1/m
                        double vc = Math.sqrt(aLat / Math.max(kap, 1e-4));
                        if (d > 20 && d % 20 < 5) { double[] w = en(q1[0], q1[1]); vc = Math.min(vc, roadLimitKmh(w[0], w[1]) / 3.6); }
                        vT = Math.min(vT, Math.sqrt(vc * vc + 2 * aBr * Math.max(0, d + 8 - 4)));
                    }
                    if (vT < spd - 2 && !s.off) apState = String.format(Locale.US, "autopilot · zpomaluji na %.0f km/h (zatáčka / limit před sebou)", vT * 3.6);
                } else {
                    double ahead = 12;
                    double[] p1 = route.at(s.along + 3), p2 = route.at(s.along + ahead);
                    double b2 = RoutePlan.bearing(p1[0], p1[1], p2[0], p2[1]);
                    double turn = Math.abs(((b2 - s.routeBrg + 540) % 360) - 180);
                    vT = cruise * (turn > 70 ? 0.3 : turn > 35 ? 0.55 : turn > 15 ? 0.8 : 1);
                }
                vT = Math.min(vT, Math.sqrt(2 * 2.5 * Math.max(0, s.remain - 2)));
                if (Math.abs(he) > 15) vT = Math.min(vT, Math.max(3, 4 + 22 * Math.max(0, 1 - (Math.abs(he) - 15) / 60)));   // velký úhel k trase: pomalu, ne prudký plyn
                if (s.off) vT = Math.min(vT, car ? 9 : 3);                                   // mimo trasu: opatrně, než se napojí / přepočítá
                if (car) rerouteTick(s);
                yieldVeh = mustYield(Math.max(vT, spd) * Math.sin(yaw * D2R), Math.max(vT, spd) * Math.cos(yaw * D2R));
                if (yieldVeh != null) { apState = "čekám – projíždí " + Transit.typeName(yieldVeh.type) + " " + yieldVeh.label(); vT = 0; }
                double ld = Math.max(1, Math.hypot(aim[0] - e, aim[1] - n));
                double delta = Math.atan2(2 * wb * Math.sin(he * D2R), ld) / D2R;          // pure pursuit
                double eff = maxSteer / (1 + (car ? v * v / 300 : v * v / 400));
                rx = (float) clamp(delta / eff, -1, 1);
                if (car) {                                                                    // plyn přes požadované zrychlení: plynule, bez prudkých záběrů
                    double aCmd = clamp((vT - spd) * 0.5, -6, Math.abs(he) > 15 || s.off ? 1.2 : 2.2);
                    double dtA = 0.02;
                    apAcc = aCmd < apAcc ? Math.max(aCmd, apAcc - 8 * dtA) : Math.min(aCmd, apAcc + 1.5 * dtA);   // přidávání plynu pomalu, brzdění rychle
                    ly = (float) clamp(apAcc > 0 ? apAcc / 7 + spd * spd * 0.00008 : apAcc / 8, -1, 0.7);
                } else ly = (float) clamp((vT - spd) * 0.5 + (vT > 0.5 ? 0.12 : 0), -1, 1);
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
    void drawRoute(Canvas c) {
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
                double h = groundVis(rtE[i], rtN[i]) + (air && !Double.isNaN(rtA[i]) ? rtA[i] : 0.35);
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
                Path dm = new GPath(); dm.moveTo(a[0], a[1] - 7 * d); dm.lineTo(a[0] + 7 * d, a[1]); dm.lineTo(a[0], a[1] + 7 * d); dm.lineTo(a[0] - 7 * d, a[1]); dm.close();
                c.drawPath(dm, p);
            }
        }
        p.setStrokeCap(Paint.Cap.BUTT);
        txt.setTextSize(12 * d);
    }

    // ------------------------------------------------------------ trasa podle polohy kódem modulu (GpsRoute + FlowFusion) se simulovanými senzory
    public GpsRoute gpsSim; public FlowFusion gpsFus;
    /** sens: 0 RTK + optický tok + kola, 1 RTK + kola, 2 RTK + tok, 3 jen RTK; outage = výpadky fixu; imuOff = IMU vůči severu [°]. */
    public int gsSens; public boolean gsOutage; public double gsImuOff; public String gsInfo = "";
    private double gsMs, gsGpsAt, gsFlowAt, gsOx, gsOy, gsOth, gsYaw0, gsFe, gsFn, gsLy, gsErrMax, gsErrSum, gsXtMax, gsXtSum; private int gsErrN, gsXtN; private java.util.Random gsR;
    private double gsOutStart;
    public void gpsSimStart(java.util.List<double[]> ll, java.util.List<Boolean> marks, int sens, boolean outage, double imuOff) {
        GpsRoute g = new GpsRoute(ll, marks);
        double vm = mode == ROBOT ? 0.7 : mode == RC ? 2.5 : mode == CAR ? 7 : 1.2;
        g.vmax = vm; g.look = Math.max(1.2, vm * 1.1); g.goalTol = mode == CAR ? 1.5 : 0.5; g.offTol = mode == CAR ? 5 : 3;
        int near = g.nearest(lat(n), lon(e), 10); if (near > 0) g.startAt(near);
        gpsFus = new FlowFusion(); gsSens = sens; gsOutage = outage; gsImuOff = imuOff;
        gsMs = 0; gsGpsAt = -1e9; gsFlowAt = 0; gsOx = gsOy = 0; gsYaw0 = yaw; gsOth = 0; gsFe = gsFn = 0; gsLy = 0; gsR = new java.util.Random(4);
        gsErrMax = gsErrSum = gsXtMax = gsXtSum = 0; gsErrN = gsXtN = 0; gsOutStart = 25000;
        routeAp = false; gpsSim = g; msg("Trasa podle polohy – kód modulu (GpsRoute + fúze)");
    }
    public void gpsSimStop() { gpsSim = null; lx = ly = 0; }
    private boolean gsOut() { return gsOutage && gsMs >= gsOutStart && (gsMs - gsOutStart) % 45000 < 10000; }   // 10 s bez fixu každých 45 s
    private void gpsSimTick(double dt) {
        GpsRoute g = gpsSim; FlowFusion f = gpsFus; if (g == null) return;
        if (Math.abs(lx) > 0.3 || Math.abs(ly) > 0.3) { gpsSim = null; msg("Jízda podle polohy přerušena – řídíš ručně"); return; }
        gsMs += dt * 1000; long now = (long) gsMs;
        double imu = ((yaw - gsImuOff + 0.2 * gsR.nextGaussian()) % 360 + 360) % 360;
        // pohyb za krok v rámci podvozku (vpřed, vpravo) pro tok a kola
        double sy = Math.sin(yaw * D2R), cy = Math.cos(yaw * D2R), de = ve_ * dt, dn = vn_ * dt;
        gsFe += de * sy + dn * cy; gsFn += de * cy - dn * sy;
        double dd = Math.hypot(de, dn) * Math.signum(ve_ * sy + vn_ * cy + 1e-9) * 1.04;          // kola: o 4 % víc (prokluz / průměr)
        gsOth = -(yaw - gsYaw0); double ot = Math.toRadians(gsOth); gsOx += dd * Math.cos(ot); gsOy += dd * Math.sin(ot);
        if (gsMs - gsFlowAt >= 50) {
            gsFlowAt = gsMs;
            if (gsSens == 0 || gsSens == 2) {
                double k = f.height * f.radPerCount * 1.15;                                    // senzor měří o 13 % málo: kalibrace z RTK
                f.onFlow((int) Math.round(gsFe / k), (int) Math.round(gsFn / k), 90, imu, now);
            }
            gsFe = gsFn = 0;
            if (gsSens == 0 || gsSens == 1) f.onOdo(gsOx, gsOy, gsOth, imu, now);
        }
        if (gsMs - gsGpsAt >= 200) {
            gsGpsAt = gsMs;
            boolean out = gsOut(); double sd = out ? 1.5 : 0.015;
            f.onGps(lat(n + sd * gsR.nextGaussian()), lon(e + sd * gsR.nextGaussian()), out ? 1 : 4, out ? 3 : 0.02, now);
        }
        double sig = f.have ? f.sigma : 99;
        int o = g.step(f.have ? f.lat() : Double.NaN, f.have ? f.lon() : Double.NaN, sig, imu, now);
        if (f.have) { double[] p = f.ll(lat(n), lon(e)); double err = Math.hypot(p[0] - f.e, p[1] - f.n); gsErrMax = Math.max(gsErrMax, err); gsErrSum += err; gsErrN++; }
        if (g.state == GpsRoute.FOLLOW && g.along > 2 && g.remain > 1) { gsXtMax = Math.max(gsXtMax, Math.abs(g.xtrack)); gsXtSum += Math.abs(g.xtrack); gsXtN++; }
        double tgt = 0, steer = 0;
        if (o == 1) { tgt = g.power * g.vmax; double err = ((g.hdg - imu) % 360 + 540) % 360 - 180; steer = clamp(err / 35, -1, 1); }   // podvozek drží kurz (jako firmware "hdg")
        else if (o == 2) { tgt = g.fwd * g.vmax; steer = g.turn; }
        if (o == 0) gsLy = (float) clamp(-spd * 0.5, -1, 0);
        else gsLy = clamp(gsLy + (tgt - spd) * dt * (mode == CAR ? 0.25 : 1.2), -1, 1);
        lx = (float) steer; ly = (float) gsLy; rx = ry = 0;
        gsInfo = String.format(Locale.US, "Poloha (kód modulu): %s · fúze %s ±%.2f m · chyba odhadu %.2f m (max %.2f) · od trasy průměr %.2f / max %.2f m%s%s",
                g.msg, f.srcName(), sig, gsErrN > 0 ? gsErrSum / gsErrN : 0, gsErrMax, gsXtN > 0 ? gsXtSum / gsXtN : 0, gsXtMax,
                f.hdgOffN > 0 ? String.format(Locale.US, " · IMU zaměřeno %+.0f° (skutečně %+.0f°)", f.hdgOff, gsImuOff) : "",
                gsOut() ? " · VÝPADEK RTK" : "");
        if (g.state == GpsRoute.DONE || g.state == GpsRoute.FAIL) { msg(g.msg + String.format(Locale.US, " · od trasy průměr %.2f m, max %.2f m", gsXtN > 0 ? gsXtSum / gsXtN : 0, gsXtMax)); gpsSim = null; lx = 0; ly = (float) clamp(-spd * 0.5, -1, 0); }
    }

    // ------------------------------------------------------------ hranice oblasti (geofence): kreslení a zkoušení v simulaci stejným kódem jako modul
    public volatile Geofence simFence; public volatile java.util.List<double[]> fenceEdit; public volatile boolean fenceEditAllow = true;
    public boolean fenceTry; public String fenceInfo = "";
    private void fenceTick() {
        Geofence g = simFence; if (g == null || !g.active()) { fenceInfo = ""; return; }
        if (!(mode == ROBOT || mode == RC || mode == CAR)) return;
        boolean st = Math.abs(ly) < 0.02f; int sg = ly >= 0 ? 1 : -1;
        if (sg < 0 && spd > 0.3 && (mode == CAR || mode == RC)) return;                         // brzda při jízdě vpřed se neomezuje
        double dir = sg > 0 ? yaw : yaw + 180;
        double k = g.gate(lat(n), lon(e), 0.02, ((dir % 360) + 360) % 360, st, sg, (long) (SystemClock.uptimeMillis()));
        if (k < 1) { ly = (float) (ly * k); if (k == 0 && spd > 0.3 && (mode == CAR || mode == RC)) ly = -0.6f; }   // auto: plyn na nulu a brzda
        fenceInfo = String.format(Locale.US, "Hranice: %s%s", g.state, Double.isNaN(g.clear) ? "" : String.format(Locale.US, " · volno %.1f m", g.clear));
    }
    void drawFence(Canvas c) {
        Geofence g = simFence; java.util.List<double[]> ed = fenceEdit;
        if ((g == null || g.zones.isEmpty()) && (ed == null || ed.isEmpty())) return;
        p.setStyle(Paint.Style.STROKE); p.setStrokeCap(Paint.Cap.ROUND);
        if (g != null) for (Geofence.Zone z : g.zones) fencePoly(c, z.ll, z.allow ? 0xFF00E676 : 0xFFFF1744, true);
        if (ed != null && !ed.isEmpty()) fencePoly(c, ed, 0xFFFFEA00, ed.size() >= 3);
    }
    private final float[] fa = new float[3], fb = new float[3];
    private void fencePoly(Canvas c, java.util.List<double[]> ll, int col, boolean closed) {
        int m = ll.size(); if (m == 0) return;
        double[][] q = new double[m][]; for (int i = 0; i < m; i++) q[i] = en(ll.get(i)[0], ll.get(i)[1]);
        int segs = closed ? m : m - 1;
        for (int i = 0; i < segs; i++) {
            double[] A = q[i], B = q[(i + 1) % m]; double L = Math.hypot(B[0] - A[0], B[1] - A[1]); int st = Math.max(1, (int) Math.min(200, L / 1.5));
            boolean hv = false;
            for (int k = 0; k <= st; k++) {
                double t = (double) k / st, ee = A[0] + (B[0] - A[0]) * t, nn = A[1] + (B[1] - A[1]) * t;
                if (Math.hypot(ee - cx, nn - cy) > 2500) { hv = false; continue; }
                boolean v = projVis(ee, nn, groundVis(ee, nn) + 0.25, fb);
                if (v && hv) { p.setColor(0x90000000); p.setStrokeWidth(6 * d); c.drawLine(fa[0], fa[1], fb[0], fb[1], p); p.setColor(col); p.setStrokeWidth(3.5f * d); c.drawLine(fa[0], fa[1], fb[0], fb[1], p); }
                if (v) { fa[0] = fb[0]; fa[1] = fb[1]; } hv = v;
            }
        }
        for (int i = 0; i < m; i++) {                                                         // sloupky v rozích
            double g0 = groundVis(q[i][0], q[i][1]);
            if (projVis(q[i][0], q[i][1], g0, fa) && projVis(q[i][0], q[i][1], g0 + 1.5, fb)) { p.setColor(col); p.setStrokeWidth(3 * d); c.drawLine(fa[0], fa[1], fb[0], fb[1], p); }
        }
    }

    // ------------------------------------------------------------ přehrání záznamu jízdy (černá skříňka z modulu)
    public static final class RpS { public long t; public double lat = Double.NaN, lon, hdg = Double.NaN; public boolean stop; public String info = ""; }
    public volatile java.util.List<RpS> replay; public double rpT; public boolean rpPlay, rpFollow = true; public double rpSpeed = 1; public String rpInfo = ""; public RpS rpCur;
    public void replayStart(java.util.List<RpS> l) { replay = l; rpT = 0; rpPlay = true; rpCur = l.isEmpty() ? null : l.get(0); }
    public void replayStop() { replay = null; rpCur = null; rpInfo = ""; }
    public double replayLen() { java.util.List<RpS> l = replay; return l == null || l.size() < 2 ? 0 : (l.get(l.size() - 1).t - l.get(0).t); }
    private void replayTick(double dt) {
        java.util.List<RpS> l = replay; if (l == null || l.isEmpty()) return;
        if (rpPlay) rpT += dt * rpSpeed * 1000;
        double len = replayLen(); if (rpT >= len) { rpT = len; rpPlay = false; } if (rpT < 0) rpT = 0;
        long t = l.get(0).t + (long) rpT; int lo = 0, hi = l.size() - 1;
        while (lo < hi) { int m = (lo + hi + 1) / 2; if (l.get(m).t <= t) lo = m; else hi = m - 1; }
        rpCur = l.get(lo);
        rpInfo = String.format(Locale.US, "Záznam %s %.0f / %.0f s (×%.0f): %s", rpPlay ? "▶" : "❚❚", rpT / 1000, len / 1000, rpSpeed, rpCur.info);
    }
    void drawReplay(Canvas c) {
        java.util.List<RpS> l = replay; if (l == null || l.size() < 2) return;
        p.setStyle(Paint.Style.STROKE); p.setStrokeCap(Paint.Cap.ROUND);
        boolean hv = false;
        for (int i = 0; i < l.size(); i += Math.max(1, l.size() / 1500)) {
            RpS r = l.get(i); if (Double.isNaN(r.lat)) { hv = false; continue; }
            double[] q = en(r.lat, r.lon); if (Math.hypot(q[0] - cx, q[1] - cy) > 2500) { hv = false; continue; }
            boolean v = projVis(q[0], q[1], groundVis(q[0], q[1]) + 0.2, fb);
            if (v && hv) { p.setColor(r.stop ? 0xFFFF5252 : r.t <= l.get(0).t + rpT ? 0xFF00E5FF : 0x8800E5FF); p.setStrokeWidth(3 * d); c.drawLine(fa[0], fa[1], fb[0], fb[1], p); }
            if (v) { fa[0] = fb[0]; fa[1] = fb[1]; } hv = v;
        }
        RpS r = rpCur; if (r == null || Double.isNaN(r.lat)) return;
        double[] q = en(r.lat, r.lon); double g = groundVis(q[0], q[1]) + 0.3;
        if (projVis(q[0], q[1], g, fa)) {
            p.setStyle(Paint.Style.FILL); p.setColor(r.stop ? 0xFFFF5252 : 0xFFFFEA00); c.drawCircle(fa[0], fa[1], 8 * d, p);
            if (!Double.isNaN(r.hdg) && projVis(q[0] + 1.5 * Math.sin(r.hdg * D2R), q[1] + 1.5 * Math.cos(r.hdg * D2R), g, fb)) { p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(3 * d); c.drawLine(fa[0], fa[1], fb[0], fb[1], p); }
        }
    }

    /** Radek HUD o trase. */
    String routeLine() {
        if (replay != null) return rpInfo;
        if (trajT != null) return trajInfo();
        if (fenceTry && fenceInfo.length() > 0 && gpsSim == null && route == null) return fenceInfo;
        if (fenceTry && fenceInfo.length() > 0 && gpsSim != null) return gsInfo + " · " + fenceInfo;
        if (gpsSim != null) return gsInfo;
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
    double animPhase, animAmp;
    final double[] tw3 = new double[3];
    final boolean[] mslOn = new boolean[4], bombOn = new boolean[2];

    static final class Shot {
        boolean bomb, gun, guided, enemy, jav, manpad, shell;   // enemy: střela pozemní jednotky; jav: Javelin; manpad: PVO z ramene; shell: tankový granát
        double dmg = 35;                                   // poškození (pěchota 100 HP, BVP 300, tank 500; operátor 100)
        Unit ut;                                           // Javelin: cíl
        double ue, un, uu;                                 // poslední známá poloha cíle Javelinu
        Threat tgt;                                        // navadena raketa (hra): cil z cvicneho naletu
        double e, n, u, ve, vn, vu, t, v0;
        final float[] trail = new float[60];              // posledni polohy (e, n, u) x 20
        int tn;
    }

    static final class Boom { double e, n, u, t, size, hitR; int id; }   // hitR: poloměr zásahu hráčů (multiplayer), id: číslo pro rozeslání

    final List<Shot> shots = new ArrayList<Shot>();
    final List<Boom> booms = new ArrayList<Boom>();

    int rockets = 38, ammo = 500, burst, nextPod;
    double burstT;
    static final int ROCKETS = 38, AMMO = 500;

    // ------------------------------------------------------------ hra: navadene rakety proti cilum cvicneho naletu
    // Zamyka se jen na simulovane cile naletu (threats) - nikdy na letadla, vozidla ani jine objekty mapy.
    int guided = 8;
    static final int GUIDED = 8;

    static int count(boolean[] b) { int k = 0; for (boolean q : b) if (q) k++; return k; }

    final java.util.Random rnd = new java.util.Random();

    // ------------------------------------------------------------ cvicny nalet: simulovane utocne drony a strely s plochymi kridly
    // (jen v simulaci: prilet od vychodu na nahodna mista kolem hrace, sestrel kanonem nebo raketou, dopad = efekt bez skod na mape)
    static final class Threat {
        boolean cruise;                                     // = kind == K_CRUISE
        int kind;                                           // K_SHAHED, K_CRUISE, K_FPV
        double e, n, u, hdg, v, pitch, tE, tN, alt, oE, oN;                // oE, oN: odchylka zásahu od cíle
        boolean dive;
        boolean hunt; double life, wpE, wpN, wpAlt, lostT; // FPV: lov hrace, vydrz baterie, bod hledani
        boolean jam, spotted;                              // šáhid zmaten rušičkou; spotted = našel pozorovací dron
        boolean patrol; double pcE, pcN, orbR, orbA, orbDir = 1, pT, bank;   // cvičný režim: krouží kolem bodu, hledá, neútočí
        int id; long tgt; boolean tgtSet, remote;          // multiplayer: číslo cíle, na kterého hráče letí (0 = já), cíl z hostitele
        double rve, rvn, rvu; long rAt;                     // multiplayer (u hráče): rychlost a čas posledního stavu od hostitele

        String name() { return kind == K_CRUISE ? "střela" : kind == K_FPV ? "FPV" : kind == K_JETE ? "stíhačka" : kind == K_HELIE ? "vrtulník" : "šáhid"; }
        String name4() { return kind == K_CRUISE ? "střelu" : kind == K_FPV ? "FPV dron" : kind == K_JETE ? "stíhačku" : kind == K_HELIE ? "vrtulník" : "šáhid"; }
        String name7() { return kind == K_CRUISE ? "střelou" : kind == K_FPV ? "FPV dronem" : kind == K_JETE ? "stíhačkou" : kind == K_HELIE ? "vrtulníkem" : "šáhidem"; }
        double radius() { return kind == K_CRUISE ? 2.5 : kind == K_FPV ? 0.7 : kind == K_JETE ? 6 : kind == K_HELIE ? 5 : 1.5; }
    }

    static final int K_SHAHED = 0, K_CRUISE = 1, K_FPV = 2, K_JETE = 3, K_HELIE = 4;

    // ------------------------------------------------------------ RTK zakladna (z modulu): stativ s anténou a popisek
    volatile double[] basePos;
    volatile String baseLbl = "";

    public void setBase(double[] b, String label) { basePos = b; baseLbl = label == null ? "" : label; }

    /** RTK rovery a dalsi pohyblive prijimace GNSS (Sensor Hub, dron) z uzlu modulu: tyc se znackou, sipka smeru na zemi, popisek. */
    volatile java.util.List<Rovers.R> rovers = new java.util.ArrayList<Rovers.R>();

    public void setRovers(java.util.List<Rovers.R> r) { rovers = r == null ? new java.util.ArrayList<Rovers.R>() : r; }

    void drawRovers(Canvas c) {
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
                    Path ar = new GPath(); ar.moveTo(t[0], t[1]); ar.lineTo(l[0], l[1]); ar.lineTo(m[0], m[1]); ar.lineTo(q[0], q[1]); ar.close();
                    p.setStyle(Paint.Style.FILL); p.setColor(col & a); c.drawPath(ar, p);
                }
            }
            p.setStyle(Paint.Style.FILL); p.setColor(col & a); c.drawCircle(top[0], top[1], Math.max(3 * d, 5 * d * (float) Math.min(1, 60 / Math.max(1, dist))), p);
            txt.setTextSize(11 * d); txt.setColor(hid ? 0x99FFFFFF : Color.WHITE);
            c.drawText(r.label() + String.format(Locale.US, " · %.0f m", dist), top[0] + 9 * d, top[1] - 4 * d, txt);
            txt.setColor(Color.WHITE); txt.setTextSize(12 * d);
        }
    }

    void drawBase(Canvas c) {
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
        Path tri = new GPath();
        tri.moveTo(lx, ly - 9 * d); tri.lineTo(lx + 8 * d, ly + 5 * d); tri.lineTo(lx - 8 * d, ly + 5 * d); tri.close();
        p.setStyle(Paint.Style.FILL); p.setColor((b[4] == 2 ? 0xFFBA68C8 : 0xFFFFB74D) & (hid ? 0x88FFFFFF : 0xFFFFFFFF)); c.drawPath(tri, p);
        txt.setTextSize(11 * d); txt.setColor(hid ? 0x99FFFFFF : Color.WHITE);
        c.drawText((baseLbl.length() > 0 ? baseLbl : "RTK základna") + String.format(Locale.US, " · %.0f m", Math.hypot(w[0] - cx, w[1] - cy)), lx + 11 * d, ly + 4 * d, txt);
        txt.setColor(Color.WHITE); txt.setTextSize(12 * d);
    }

    /** Strely, kour a vybuchy (pres scenu). */
    void drawShots(Canvas c) {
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
    double chaseYaw = Double.NaN, lookPitch = 8, walkVf, walkVs;
    // GTA kamera: posun kolem objektu tahem (vrací se za objekt), při stání pomalé obíhání, sevření prstů = vzdálenost
    double gOff, gPitch = Double.NaN, gIdle, gZoom = 1, gR = -1, gFov = 30, gTopH = -1, lookOffY, lookOffP;
    boolean gTouch; long gTouchT = -100000;
    static double wrap180(double a) { a = (a + 540) % 360; if (a < 0) a += 360; return a - 180; }
    /** Kamera v této vzdálenosti od bodu (te,tn,tz) směrem k (cx2,cy2,cz2) nenarazí do domu: vrátí podíl 0..1 volné cesty. */
    double camClear(double te, double tn, double tz, double ex, double ey, double ez) {
        if (!bldOn) return 1;
        for (int k = 2; k <= 8; k++) {
            double t = k / 8.0, pe = te + (ex - te) * t, pn = tn + (ey - tn) * t, pz = tz + (ez - tz) * t;
            if (hitsBuilding(pe, pn, pz - 0.3, pz + 0.3, 0.35)) return Math.max(0.12, (k - 1.4) / 8.0);
        }
        return 1;
    }
    final java.util.HashMap<Props.Prop, Walk> walks = new java.util.HashMap<Props.Prop, Walk>();

    Walk walkOf(Props.Prop q) {
        Walk w = walks.get(q);
        if (w == null && q.model != null) { w = new Walk(q); w.doorExits(q.doors(getContext())); walks.put(q, w); }
        return w;
    }

    /** Dum, v jehoz obdelniku (+ okraj) bod lezi: {prop, {x, y modelu}, base}. */
    Object[] propNear(double ee, double nn, double margin) {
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
    double walkerAt(double x, double y, double uu) {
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
    /** Sprint (tlačítko, nebo páčka na doraz chvíli držená); po zastavení se vypne. */
    public boolean walkSprint; double walkHold, walkYawRate;
    static double dz(double v, double d) { double a = Math.abs(v); return a < d ? 0 : Math.signum(v) * (a - d) / (1 - d); }
    public boolean sprinting() { return mode == WALK && (walkSprint || walkHold > 0.45) && Math.abs(spd) > 2.5; }
    void stepWalk(double dt) {
        double fx0 = dz(lx, 0.10), fy0 = dz(ly, 0.08), rxs = dz(rx, 0.06), ry0 = dz(ry, 0.1);
        double mag = Math.min(1, Math.hypot(fx0, fy0));
        if (mag > 0.93) walkHold += dt; else walkHold = 0;
        if (mag < 0.1 && Math.hypot(walkVf, walkVs) < 0.4) walkSprint = false;
        boolean sprint = walkSprint || walkHold > 0.45;
        double v = sprint ? 6.8 * Math.max(0.6, mag) : mag < 0.72 ? 1.6 * mag / 0.72 : 1.6 + (mag - 0.72) / 0.28 * 1.8;   // chůze → klus → sprint
        double vfT, vsT;
        if (view != 1 && view != 2) {                                        // 3. osoba: páčka vůči kameře (jako v GTA), postava se natočí po směru
            vsT = 0;
            if (mag > 0.05) {
                double want = cyaw + Math.atan2(fx0, fy0) / D2R, err = wrap180(want - yaw);
                double turn = clamp(err, -(sprint ? 420 : 600) * dt, (sprint ? 420 : 600) * dt);
                yaw = (yaw + turn + 360) % 360; walkYawRate = turn / Math.max(1e-3, dt);
                vfT = v * Math.max(0, Math.cos(wrap180(want - yaw) * D2R));
            } else { vfT = 0; walkYawRate = 0; }
            if (rxs != 0) { gOff += rxs * 150 * dt; gTouchT = SystemClock.uptimeMillis(); }   // pravá páčka = obíhání kamery
            if (ry0 != 0) lookPitch = clamp(lookPitch + ry0 * 70 * dt, -35, 70);
        } else {                                                             // 1. osoba / shora: dopředu, úkrok, otáčení pravou páčkou
            double tgt = Math.signum(rxs) * (0.35 * Math.abs(rxs) + 0.65 * rxs * rxs) * (sprint ? 95 : 150);
            walkYawRate += (tgt - walkYawRate) * (1 - Math.exp(-dt / 0.08));
            yaw = (yaw + walkYawRate * dt + 360) % 360;
            vfT = fy0 >= 0 ? v * (mag > 0 ? fy0 / mag : 0) : fy0 * 1.3; vsT = fx0 * (sprint ? 2.2 : 1.4);
        }
        double wd = wade(dt); if (wd > 0.15) { double f = 1 / (1 + wd * 2.5); vfT *= f; vsT *= f; }   // ve vodě pomaleji
        double acc = sprint ? 5.5 : 7, dec = 10;
        walkVf += clamp(vfT - walkVf, -(vfT < walkVf ? dec : acc) * dt, (vfT > walkVf ? acc : dec) * dt);
        walkVs += clamp(vsT - walkVs, -dec * dt, dec * dt);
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
        onGround = true; pitch = 0; roll = 0; wrate = walkYawRate;
    }

    /** Start chodce / robota mimo budovy a zdi (spirala do 300 m). */
    void freeSpot() {
        if (free(e, n)) return;
        for (double r = 2; r <= 300; r += 2) {
            int na = Math.max(8, (int) (r * 1.5));
            for (int i = 0; i < na; i++) {
                double a = i * 2 * Math.PI / na, x = e + Math.sin(a) * r, y = n + Math.cos(a) * r;
                if (free(x, y)) { e = x; n = y; u = ground(x, y); msg("Start mimo budovy (" + Math.round(r) + " m)"); return; }
            }
        }
    }

    boolean free(double x, double y) {
        if (propNear(x, y, 1.0) != null) return false;
        double g = ground(x, y);
        return !hitsBuilding(x, y, g + 0.05, g + 1.8, 0.6);
    }

    /** 3. osoba u chodce: kamera se pred zdi priblizi. */
    double walkCamDist(double dist, double yw) {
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
    public int placeType = 1;                      // typ bodu (MissionPoints.TYPE), výchozí RTK base
    final Paint plPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    final android.graphics.DashPathEffect dash = new android.graphics.DashPathEffect(new float[] { 14, 9 }, 0);
    float[] lastScan = new float[0]; int lastScanN;


    // ============================================================ Level 3: start na bodu, výběr na mapě, RC modely, startovací dráha, reálný prostředek
    /** Zmenšení RC modelu letadla / vrtulníku (1 = plná velikost; RC letadlo ~0,14, RC vrtulník ~0,12). */
    public double rcK = 1;
    public static final int RC_NONE = 0, RC_BIXLER = 1, RC_TORO = 2, RC_CORSAIR = 3, RC_TREX450 = 4, RC_TREX250 = 5;
    public static final String[] RC_NAME = { "", "RC letadlo Bixler 2", "RC samokřídlo Toro 300", "RC F4U Corsair", "RC vrtulník T-Rex 450", "RC vrtulník T-Rex 250" };
    /** Letadla (index typu): pádová rychlost, odlepení, max. rychlost [m/s], tah [m/s²] (Toro: silný brushless, tah > váha), rychlosti otáčení [°/s]. */
    static final double[] RC_VS = { 0, 5.5, 5.0, 8.5 }, RC_VR = { 0, 7.5, 6.5, 10.5 }, RC_VMAX = { 0, 21, 30, 30 }, RC_TH = { 0, 5.5, 17, 9.5 };
    static final boolean[] RC_GEAR = { false, false, false, true, false, false };                                         // podvozek jen Corsair
    /** Vrtulník: 3D režim (rate, kolektiv ±, let na zádech) nebo se stabilizací. */
    public boolean heli3D;
    public int rcType;


    // ============================================================ figurína operátora: stojí za prostředkem s mobilem, dá se řídit (chůze, běh, skok)
    public boolean fig, figCtl, figRun;
    /** Zbraň v rukou (1 puška, 2 raketomet) po dobu figWpnT [s]; figAuto = operátor se brání sám. */
    int figWpn; double figWpnT, figAutoT, figJavT, figPvoT;
    double figE, figN, figU, figYaw, figVz, figVf, figVs, figPh, figAmp; boolean figAir;
    double figCamYaw = Double.NaN;

    // ============================================================ cvičný pozemní útok: pěchota a technika (jen efekt v simulaci)
    static final class Unit {
        int kind; double e, n, u, hdg, hp, fireT, ph, amp, deadT, selT; boolean dead, spotted; int burst; double burstT; Object ftg;
        boolean patrol; double wpE, wpN, wait;                // cvičný režim: hlídkuje po bodech, nestřílí
    }
    public int spotted;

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
        // RC auto (Ackermann): rozvor, max. rejd, rychlost; odometrie z optical flow MTF-01P + gyro (auto nemá enkodéry kol)
        public boolean car; public final cz.maros.phonemodule.CarDrive cd = new cz.maros.phonemodule.CarDrive(); public double steer; public int manoeuvres;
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
        public double len = 0, wid = 0;              // rozměr podvozku [m] (0 = výchozí poloměr)
        /** Nastavení jako /api/nav modulu: len, wid [m] (poloměr navigace), ovd (rychlost autonomie 0,1-3), speed, radius. */
        public void setParams(java.util.Map<String, String> q) {
            try {
                if (q.containsKey("len")) len = Math.max(0, Math.min(3, Double.parseDouble(q.get("len"))));
                if (q.containsKey("wid")) wid = Math.max(0, Math.min(2, Double.parseDouble(q.get("wid"))));
                double rr = ChassisSize.radius(len, wid, car); if (!Double.isNaN(rr)) core.radius = rr;
                if (q.containsKey("radius") && !q.containsKey("len")) core.radius = Math.max(0.1, Math.min(1, Double.parseDouble(q.get("radius"))));
                if (q.containsKey("ovd")) core.ovd = Math.max(0.1, Math.min(3, Double.parseDouble(q.get("ovd"))));
                if (q.containsKey("speed")) core.maxFwd = Math.max(0.1, Math.min(1, Double.parseDouble(q.get("speed"))));
            } catch (NumberFormatException ignored) { }
        }
        public void slamReset() { core.stop("nová mapa"); slam.reset(); task = "stojí"; }
    }
    public volatile VRobot vr;
}
