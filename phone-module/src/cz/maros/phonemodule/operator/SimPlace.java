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
/** Level 1: ruční laser pro body, SLAM sync, synchronizace komponent, dveře. */
abstract class SimPlace extends SimFlight {
    SimPlace(Context c, double lat, double lon) { super(c, lat, lon); }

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
    public double tripodH = 0;                     // výška stativu RTK base [m] (0 = na zemi)
    public int placeVehicle = 0;
    public static final String[] VEH_NAME = { "Robot", "RC auto", "RC letadlo", "RC vrtulník", "Dron" };

    MissionSlots slotStore;
    MissionPoints pointStore;
    public MissionSlots slots() { if (slotStore == null) slotStore = new MissionSlots(getContext()); return slotStore; }
    public MissionPoints points() { if (pointStore == null) pointStore = new MissionPoints(getContext()); return pointStore; }

    // ---- geometrie laseru z polohy figury: {laserE, laserN, laserU, olovniceE, olovniceN, podlaha, středE, středN, směr°}
    final double[] lg = new double[9];
    /** Kdo drží laser: operátor (figura), když je ve scéně – i když řídíš robota / dron; jinak prostředek. */
    boolean laserByFig() { return fig && mode != FREE && !camMode(mode); }
    double holdE() { return laserByFig() ? figE : e; }
    double holdN() { return laserByFig() ? figN : n; }
    double holdYaw() { return laserByFig() ? figYaw : yaw; }
    double feetU() { return laserByFig() ? figU : mode == WALK ? u : ground(e, n); }
    /** Výška podlahy v bodě: uvnitř modelu domu podlaha patra figury, jinak terén. */
    double floorAt(double pe, double pn) { return propNear(pe, pn, 0.2) != null ? feetU() : ground(pe, pn); }
    void laserGeom() {
        double hy = holdYaw(), h = (hy + laserRot) % 360, hr = h * D2R, fe = Math.sin(hr), fn = Math.cos(hr), re = Math.cos(hr), rn = -Math.sin(hr);
        double de = holdE() + Math.sin(hy * D2R) * 0.35, dn = holdN() + Math.cos(hy * D2R) * 0.35, fl = feetU();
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
    static final int WR = 120;
    final double[] wallE = new double[WR], wallN = new double[WR];
    final boolean[] wallHit = new boolean[WR];
    double wKeyE = 1e9, wKeyN, wKeyU;
    void wallScan() {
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

    void drawPlacement(Canvas c) {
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
    void floorSeg(Canvas c, double e1, double n1, double e2, double n2) {
        int k = 12; float[] o = new float[3]; float px = 0, py = 0; boolean have = false;
        for (int i = 0; i <= k; i++) {
            double t = (double) i / k, pe = e1 + (e2 - e1) * t, pn = n1 + (n2 - n1) * t;
            if (proj(pe, pn, floorAt(pe, pn) + 0.015, o)) { if (have) c.drawLine(px, py, o[0], o[1], plPaint); px = o[0]; py = o[1]; have = true; }
            else have = false;
        }
    }

    /** Uložený bod: kroužek + kolík s číslem, šipka směru, u typů model komponenty. */
    void drawPoint(Canvas c, MissionPoints.P p) {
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
            String lb = "P" + p.id + (p.type > 0 ? " " + MissionPoints.TYPE[p.type] : "") + (p.hasHdg() ? " " + Math.round(p.hdg) + "°" : "");
            if (lblFree(b[0] + 6 * d, b[1] - 9 * d, plPaint.measureText(lb) + 4 * d, 16 * d)) c.drawText(lb, b[0] + 8 * d, b[1] + 4 * d, plPaint);   // překrytý popisek vynechat (jen značka)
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
    boolean geoHave; double geoX0, geoY0, geoTh0;   // poloha SLAM v okamžiku kotvení
    double slamX, slamY, slamTh; boolean slamHave; long slamAt;
    static final int SCN = 4000;
    final float[] scX = new float[SCN], scY = new float[SCN]; int scN, scHead;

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
    double alignHdg() { return alignPt != null && alignPt.hasHdg() ? alignPt.hdg : 0; }
    /** Otočení SLAM → svět [°]: směr bodu − kurz SLAM při kotvení + ruční korekce. */
    public double alignRotDeg() { return alignHdg() - geoTh0 + alignRot; }
    /** Bod SLAM (x, y) → svět {e, n}. */
    void slam2w(double x, double y, double[] o) {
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
    /** Stav spojení s reálným robotem (modul, LiDAR Bridge, SLAM) – ukáže se místo hlavičky náhledu lidaru. */
    public volatile String realStatus;
    // SLAM mapa reálného robota z modulu (/api/slam/map.png + /api/slam): body v souřadnicích SLAM
    volatile float[] rmOx = new float[0], rmOy = new float[0], rmFx = new float[0], rmFy = new float[0], rPath = new float[0], rFront = new float[0];
    public void setRealMap(float[] ox, float[] oy, float[] fx, float[] fy) { rmOx = ox; rmOy = oy; rmFx = fx; rmFy = fy; postInvalidate(); }
    public void setRealNav(float[] path, float[] front) { rPath = path; rFront = front; }
    /** Reálný robot: stopa SLAM a stopa odometrie podvozku (obě v souřadnicích SLAM, odometrie ukotvená na start), údaje pro panel. */
    volatile float[] rTrSlam = new float[0], rTrOdo = new float[0]; volatile String[] realInfo = new String[0];
    public volatile double realWallH = 0.30;                 // výška zvýrazněné SLAM mapy nad podlahou [m]
    public void setRealTrails(float[] slamXY, float[] odoXY) { rTrSlam = slamXY; rTrOdo = odoXY; }
    public void setRealInfo(String[] lines) { realInfo = lines; }
    /** Georeference pro reálný robot: z modulu nebo automaticky z bodu startu (null = loadGeo z telefonu). */
    public synchronized void setGeo(double[] g) { geoSaved = g; postInvalidate(); }
    double[] geoSaved;                                   // {x0, y0, lat, lon, rot} z potvrzeného SLAM sync
    public void loadGeo() {
        geoSaved = null;
        try { String g = getContext().getSharedPreferences("maros", 0).getString("slamGeo", null);
            if (g != null) { org.json.JSONObject o = new org.json.JSONObject(g);
                geoSaved = new double[] { o.getDouble("x0"), o.getDouble("y0"), o.getDouble("lat"), o.getDouble("lon"), o.getDouble("rot") }; } } catch (Exception ignored) { }
    }
    /** SLAM → svět pro náhled: přes georeferenci, jinak přes GPS polohu + kurz robota. false = nejde. */
    boolean lidar2w(double x, double y, double[] o) {
        double ae, an, r, x0, y0;
        if (geoSaved != null) { double[] a = en(geoSaved[2], geoSaved[3]); ae = a[0]; an = a[1]; r = geoSaved[4] * D2R; x0 = geoSaved[0]; y0 = geoSaved[1]; }
        else if (modValid) { double[] a = en(modLat, modLon); ae = a[0]; an = a[1]; r = (modYaw - slamTh) * D2R; x0 = slamX; y0 = slamY; }
        else return false;
        double vx = x - x0, vy = y - y0;
        o[0] = ae + vx * Math.cos(r) + vy * Math.sin(r); o[1] = an - vx * Math.sin(r) + vy * Math.cos(r); return true;
    }
    synchronized void drawLidar(Canvas c) {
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
            if (ok && !followReal && lidar2w(slamX, slamY, w)) drawVehicle(c, w[0], w[1], floorAt(w[0], w[1]), (geoSaved != null ? slamTh + geoSaved[4] : modYaw) * D2R, 0);
            head = !ok ? "Lidar: robot nemá GPS fix a SLAM není srovnán (SLAM sync)"
                : "Lidar " + (lastScanN / 2) + " bodů · " + (geoSaved != null ? "podle SLAM sync" : "podle GPS + kurzu robota") + (SystemClock.uptimeMillis() - slamAt > 3000 ? " · modul neodpovídá" : "");
        }
        if (followReal && realStatus != null) { head = realStatus; drawRealMap(c); }
        plPaint.setStyle(Paint.Style.FILL); plPaint.setTextSize(13 * d);
        float tw = plPaint.measureText(head);
        plPaint.setColor(0xAA000000); c.drawRect(4 * d, 58 * d, tw + 16 * d, 80 * d, plPaint);
        plPaint.setColor(0xFF80D8FF); c.drawText(head, 10 * d, 74 * d, plPaint);
        String[] ri = realInfo;
        if (followReal && ri.length > 0) {                                          // panel reálných údajů (SLAM, odometrie, podvozek)
            plPaint.setTextSize(12 * d); float mw = 0; for (String l : ri) mw = Math.max(mw, plPaint.measureText(l));
            float y0 = 86 * d, lh = 16 * d;
            plPaint.setColor(0xCC1A1206); c.drawRoundRect(new android.graphics.RectF(4 * d, y0, mw + 20 * d, y0 + ri.length * lh + 10 * d), 8 * d, 8 * d, plPaint);
            plPaint.setColor(0xFFFFB300); c.drawRect(4 * d, y0, 7 * d, y0 + ri.length * lh + 10 * d, plPaint);
            for (int i = 0; i < ri.length; i++) { plPaint.setColor(i == 0 ? 0xFFFFE0B2 : 0xFFE0E0E0); c.drawText(ri[i], 12 * d, y0 + 16 * d + i * lh, plPaint); }
        }
        postInvalidateDelayed(150);
    }

    /** SLAM mapa reálného robota jako poloprůhledná překážka nad podlahou (výška realWallH), volno, stopy SLAM a odometrie,
     *  plánovaná trasa a hranice průzkumu (přes georeferenci). Rozdíl proti geometrii simulace je vidět na první pohled. */
    void drawRealMap(Canvas c) {
        double[] w = new double[2]; float[] o = new float[3], b = new float[3]; float ps = Math.max(1.5f, 1.4f * d);
        float[] fx = rmFx, fy = rmFy, ox = rmOx, oy = rmOy, pa = rPath, fr = rFront;
        plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0x3366BB6A);
        for (int i = 0; i < fx.length && i < fy.length; i++) if (lidar2w(fx[i], fy[i], w) && proj(w[0], w[1], floorAt(w[0], w[1]) + 0.01, o) && o[2] < 30) c.drawRect(o[0] - ps, o[1] - ps, o[0] + ps, o[1] + ps, plPaint);
        // stěny SLAM: svislý pás 10 cm široký od podlahy do realWallH (poloprůhledný), světlejší horní hrana
        double hw = realWallH;
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeCap(Paint.Cap.BUTT);
        for (int i = 0; i < ox.length && i < oy.length; i++) {
            if (!lidar2w(ox[i], oy[i], w)) continue;
            double g = floorAt(w[0], w[1]);
            if (!proj(w[0], w[1], g, o) || o[2] > 40 || !proj(w[0], w[1], g + hw, b)) continue;
            float sw = (float) Math.max(1.2 * d, F * 0.1 / o[2]);
            plPaint.setStrokeWidth(sw); plPaint.setColor(0x55FF5252); c.drawLine(o[0], o[1], b[0], b[1], plPaint);
            plPaint.setStrokeWidth(Math.max(1f, sw * 0.35f)); plPaint.setColor(0xCCFF8A80); c.drawLine(b[0] - sw * 0.5f, b[1], b[0] + sw * 0.5f, b[1], plPaint);
        }
        // stopy: SLAM (oranžová) a odometrie podvozku (tyrkysová) – rozdíl = ujíždění odometrie
        trail(c, rTrSlam, 0xFFFFB300, 0.04, w, o, b);
        float[] to = rTrOdo; trail(c, to, 0xFF00E5FF, 0.06, w, o, b);
        if (to.length >= 2 && lidar2w(to[to.length - 2], to[to.length - 1], w) && proj(w[0], w[1], floorAt(w[0], w[1]) + 0.06, o)) {
            plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(0xFF00E5FF); c.drawCircle(o[0], o[1], 8 * d, plPaint);
            plPaint.setStyle(Paint.Style.FILL); plPaint.setTextSize(11 * d); c.drawText("odometrie", o[0] + 10 * d, o[1] - 4 * d, plPaint);
        }
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.5f * d); plPaint.setColor(0xFFFFEB3B);
        for (int i = 2; i + 1 < pa.length; i += 2) {
            if (!lidar2w(pa[i - 2], pa[i - 1], w) || !proj(w[0], w[1], floorAt(w[0], w[1]) + 0.08, o)) continue;
            if (lidar2w(pa[i], pa[i + 1], w) && proj(w[0], w[1], floorAt(w[0], w[1]) + 0.08, b)) c.drawLine(o[0], o[1], b[0], b[1], plPaint);
        }
        plPaint.setStyle(Paint.Style.FILL); plPaint.setColor(0xFFE040FB);
        for (int i = 0; i + 1 < fr.length; i += 2) if (lidar2w(fr[i], fr[i + 1], w) && proj(w[0], w[1], floorAt(w[0], w[1]) + 0.1, o)) c.drawCircle(o[0], o[1], 3 * d, plPaint);
    }
    private void trail(Canvas c, float[] t, int col, double h, double[] w, float[] o, float[] b) {
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(2.2f * d); plPaint.setColor(col); plPaint.setStrokeCap(Paint.Cap.ROUND);
        boolean have = false;
        for (int i = 0; i + 1 < t.length; i += 2) {
            if (!lidar2w(t[i], t[i + 1], w) || !proj(w[0], w[1], floorAt(w[0], w[1]) + h, b)) { have = false; continue; }
            if (have) c.drawLine(o[0], o[1], b[0], b[1], plPaint);
            o[0] = b[0]; o[1] = b[1]; o[2] = b[2]; have = true;
        }
        plPaint.setStrokeCap(Paint.Cap.BUTT);
    }

    synchronized void drawAlign(Canvas c) {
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
    static final int[] SYNC_COL = { 0xFF4FC3F7, 0xFFFFB74D, 0xFFBA68C8, 0xFFFFF176, 0xFFFFC107 };
    void drawSync(Canvas c) {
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
                float r = 6 * d; Path dia = new GPath();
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
    void line3c(Canvas c, double e1, double n1, double u1, double e2, double n2, double u2, int col) {
        plPaint.setStyle(Paint.Style.STROKE); plPaint.setStrokeWidth(1.5f * d); plPaint.setColor(col & 0x99FFFFFF); line3(c, e1, n1, u1, e2, n2, u2);
    }


    // ============================================================ dveře: klepnutí = otevřít / zavřít, podržení = nastavení
    public interface DoorUi { void door(Props.Prop p, PropDoors.Door d, boolean longPress, double viewX, double viewY); }
    public DoorUi doorUi;
    float dtx, dty; long dtAt; boolean dtMoved, dtLong;
    final Runnable doorLong = new Runnable() { public void run() { if (!dtMoved) { dtLong = true; doorAt(dtx, dty, true); } } };
    void doorTouch(MotionEvent ev, int a) {
        if (doorUi == null && pickUi == null) return;
        if (a == MotionEvent.ACTION_DOWN) { dtx = ev.getX(); dty = ev.getY(); dtAt = SystemClock.uptimeMillis(); dtMoved = false; dtLong = false; postDelayed(doorLong, 650); }
        else if (a == MotionEvent.ACTION_MOVE) { if (Math.hypot(ev.getX() - dtx, ev.getY() - dty) > 14 * d) { dtMoved = true; removeCallbacks(doorLong); } }
        else if (a == MotionEvent.ACTION_POINTER_DOWN) { dtMoved = true; removeCallbacks(doorLong); }
        else if (a == MotionEvent.ACTION_UP) { removeCallbacks(doorLong); if (!dtMoved && !dtLong && SystemClock.uptimeMillis() - dtAt < 450) doorAt(dtx, dty, false); }
    }
    /** Paprsek z kamery přes bod obrazovky -> nejbližší dveře v modelech domů (do 25 m). */
    void doorAt(float sx, float sy, boolean longPress) {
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
}
