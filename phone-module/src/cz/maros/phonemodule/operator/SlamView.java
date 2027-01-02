package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.os.SystemClock;
import android.view.MotionEvent;
import android.view.View;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.Locale;

/**
 * Nahled SLAM mapy, kterou sestavuje modul (GET /api/slam + /api/slam/map.png): mapa, trajektorie, posledni sken, robot
 * a vyhodnoceni (shoda, prijate skeny, plocha). Okno (mini) nebo cela obrazovka; klepnuti prepina.
 */
public class SlamView extends View {

    private final float d;
    private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), txt = new Paint(Paint.ANTI_ALIAS_FLAG), bg = new Paint();
    private final Paint bmpPaint = new Paint();
    private volatile String base = "";
    private volatile JSONObject data;
    private volatile Bitmap map;
    private volatile String err = "";
    private volatile int seq = -1;
    private volatile boolean showPlan;                 // false = jen mapa z lidaru na ctvercove siti (puvodni SLAM), true = s planem domu
    private Thread poller;
    private volatile boolean polling;

    public boolean mini = true;
    public Runnable onTap;

    /** Prikaz pro modul (POST /api/slam?k=v): run=0/1, reset=1, save=1. */
    public interface Cmd { void send(String k, String v); }
    public Cmd onCmd;
    private final RectF bRun = new RectF(), bMap = new RectF(), bDrive = new RectF(), bSet = new RectF(), bNavStop = new RectF(), bCenter = new RectF(), bInfo = new RectF(), bGoalCancel = new RectF();
    private boolean goalMode, infoFull;
    private final android.os.Handler ui = new android.os.Handler();
    private final Paint card = new Paint(Paint.ANTI_ALIAS_FLAG), small = new Paint(Paint.ANTI_ALIAS_FLAG);
    private float zoom = 60;          // px na metr (v plnem okne; mini = polovina)
    private float offX, offY;         // posun od robota [px]
    private float lx, ly, tx, ty, lastDist;
    private boolean moved;

    public SlamView(Context c) {
        super(c);
        d = c.getResources().getDisplayMetrics().density;
        showPlan = c.getSharedPreferences("slamview", 0).getBoolean("plan", false);
        txt.setColor(Color.WHITE);
        txt.setTextSize(12 * d);
        txt.setTypeface(cz.maros.phonemodule.compat.Look.medium());
        txt.setShadowLayer(2 * d, 0, 0, Color.BLACK);
        bg.setColor(0xAA000000);
        card.setColor(0xD9121A22);
        small.setColor(0xFFB0BEC5); small.setTextSize(11 * d); small.setTypeface(Typeface.DEFAULT);
        infoFull = c.getSharedPreferences("slamview", 0).getBoolean("info", true);
        setBackgroundColor(0xFF0B0D10);
    }

    public void setModule(String url) {
        base = url == null ? "" : url;
        data = null; map = null; seq = -1; err = "";
        postInvalidate();
    }

    /** Dotazovani bezi, jen kdyz je okno videt. */
    public void setActive(boolean on) {
        if (on == polling) return;
        polling = on;
        if (on) {
            poller = new Thread("slam-view") { public void run() { loop(); } };
            poller.setDaemon(true);
            poller.start();
        } else if (poller != null) {
            poller.interrupt();
            poller = null;
        }
    }

    private void loop() {
        while (polling) {
            String b = base;
            if (b.length() > 0) {
                try {
                    JSONObject o = new JSONObject(new String(get(b + "/api/slam"), "UTF-8"));
                    data = o;
                    err = "";
                    int s = o.optInt("mapSeq", -1);
                    if (s != seq) {
                        byte[] png = get(b + "/api/slam/map.png?s=" + s + (showPlan ? "" : "&learned=1"));   // bez planu: jen mapa z lidaru (pruhledne pozadi, mrizka)
                        Bitmap bm = BitmapFactory.decodeByteArray(png, 0, png.length);
                        if (bm != null) { map = bm; seq = s; }
                    }
                } catch (Throwable e) {
                    err = "SLAM: " + e.getMessage();
                }
                postInvalidate();
            }
            try { Thread.sleep(mini ? 2000 : 1000); } catch (InterruptedException e) { return; }
        }
    }

    private static byte[] get(String u) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(u).openConnection();
        c.setConnectTimeout(3000);
        c.setReadTimeout(8000);
        try {
            if (c.getResponseCode() != 200) throw new Exception("HTTP " + c.getResponseCode() + (c.getResponseCode() == 404 ? " (modul bez SLAM – aktualizuj na 1.16)" : ""));
            InputStream in = c.getInputStream();
            ByteArrayOutputStream bo = new ByteArrayOutputStream();
            byte[] buf = new byte[8192];
            int r;
            while ((r = in.read(buf)) > 0) bo.write(buf, 0, r);
            return bo.toByteArray();
        } finally { c.disconnect(); }
    }

    // ------------------------------------------------------------ dotyk

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        int a = e.getAction() & MotionEvent.ACTION_MASK;
        if (a == MotionEvent.ACTION_DOWN) { lx = tx = e.getX(); ly = ty = e.getY(); moved = false; lastDist = 0; }
        else if (a == MotionEvent.ACTION_POINTER_DOWN && e.getPointerCount() == 2) { lastDist = (float) Math.hypot(e.getX(1) - e.getX(0), e.getY(1) - e.getY(0)); moved = true; }
        else if (a == MotionEvent.ACTION_MOVE && !mini) {
            if (e.getPointerCount() >= 2 && lastDist > 0) {
                float nd = (float) Math.hypot(e.getX(1) - e.getX(0), e.getY(1) - e.getY(0));
                zoom = Math.max(2, Math.min(400, zoom * nd / lastDist));
                lastDist = nd;
            } else if (e.getPointerCount() == 1) {
                offX += e.getX() - lx; offY += e.getY() - ly;
                if (Math.hypot(e.getX() - tx, e.getY() - ty) > 12 * d) moved = true;
            }
            lx = e.getX(); ly = e.getY();
            invalidate();
        } else if (a == MotionEvent.ACTION_UP) {
            if (!moved && Math.hypot(e.getX() - tx, e.getY() - ty) < 12 * d) {
                float x = e.getX(), y = e.getY();
                JSONObject o = data;
                if (!mini && goalMode && bGoalCancel.contains(x, y)) { goalMode = false; invalidate(); }
                else if (!mini && onCmd != null && goalMode) {      // cil kliknutim (i mimo mapu)
                    JSONObject pz = o != null ? o.optJSONObject("pose") : null;
                    if (pz != null) {
                        float k = zoom * d * 0.5f;
                        double gx = pz.optDouble("x") + (x - (getWidth() / 2f + offX)) / k, gy = pz.optDouble("y") - (y - (getHeight() / 2f + offY)) / k;
                        onCmd.send("nav.goto", String.format(Locale.US, "%.2f,%.2f", gx, gy));
                    }
                    goalMode = false;
                    invalidate();
                }
                else if (!mini && onCmd != null && bRun.contains(x, y)) { onCmd.send("run", o != null && o.optBoolean("running") ? "0" : "1"); }
                else if (!mini && onCmd != null && bMap.contains(x, y)) mapMenu(o);
                else if (!mini && onCmd != null && bDrive.contains(x, y)) driveMenu(o);
                else if (!mini && bSet.contains(x, y)) SlamSettings.show(getContext(), base, o, ui);
                else if (!mini && onCmd != null && bNavStop.contains(x, y)) { onCmd.send("nav.stop", "1"); }
                else if (!mini && bCenter.contains(x, y)) { offX = offY = 0; invalidate(); }
                else if (!mini && bInfo.contains(x, y)) { infoFull = !infoFull; getContext().getSharedPreferences("slamview", 0).edit().putBoolean("info", infoFull).commit(); invalidate(); }
                else if (onTap != null) onTap.run();
            }
        }
        return true;
    }

    // ------------------------------------------------------------ kresleni

    private final RectF rMap = new RectF();
    private final Path pTraj = new Path(), pBand = new Path(), pPath = new Path(), pArrow = new Path();
    private android.graphics.DashPathEffect dash;
    private float[] scanPts = new float[720];
    @Override
    protected void onDraw(Canvas c) {
        int W = getWidth(), H = getHeight();
        JSONObject o = data;
        if (o == null) {
            c.drawText(base.length() == 0 ? (mini ? "SLAM" : "SLAM: žádný modul") : mini ? (err.length() > 0 ? "SLAM –" : "SLAM…") : err.length() > 0 ? err : "SLAM: načítám…", 8 * d, 20 * d, txt);
            border(c, W, H);
            return;
        }
        JSONObject pose = o.optJSONObject("pose");
        double px = pose != null ? pose.optDouble("x") : 0, py = pose != null ? pose.optDouble("y") : 0, th = pose != null ? pose.optDouble("th") : 0;
        float k = zoom * d * (mini ? 0.2f : 0.5f);     // px na metr (zoom 60 = 30 dp/m na cele obrazovce)
        float cx = W / 2f + (mini ? 0 : offX), cy = H / 2f + (mini ? 0 : offY);
        // mapa (bez planu: tmave pozadi + jen lidarova mapa)
        if (!showPlan) c.drawColor(0xFF101418);
        JSONObject b = o.optJSONObject("bounds");
        Bitmap m = map;
        if (b != null && m != null) {
            RectF r = rMap; r.set(cx + (float) ((b.optDouble("x0") - px) * k), cy - (float) ((b.optDouble("y1") - py) * k),
                    cx + (float) ((b.optDouble("x1") - px) * k), cy - (float) ((b.optDouble("y0") - py) * k));
            bmpPaint.setFilterBitmap(k < 20 * d);
            c.drawBitmap(m, null, r, bmpPaint);
        }
        // ctvercova sit: 1 m (a kazdych 5 m silneji) v souradnicich SLAM
        if (!mini && k > 3 * d) {
            p.setStyle(Paint.Style.STROKE);
            double x0 = px - cx / k, x1 = px + (W - cx) / k, y0 = py - (H - cy) / k, y1 = py + cy / k;
            for (long gx = (long) Math.floor(x0); gx <= (long) Math.ceil(x1); gx++) {
                float sx = cx + (float) ((gx - px) * k);
                p.setStrokeWidth(gx % 5 == 0 ? 1.6f : 1f); p.setColor(gx % 5 == 0 ? 0x553A6A80 : 0x33405060);
                c.drawLine(sx, 0, sx, H, p);
            }
            for (long gy = (long) Math.floor(y0); gy <= (long) Math.ceil(y1); gy++) {
                float sy = cy - (float) ((gy - py) * k);
                p.setStrokeWidth(gy % 5 == 0 ? 1.6f : 1f); p.setColor(gy % 5 == 0 ? 0x553A6A80 : 0x33405060);
                c.drawLine(0, sy, W, sy, p);
            }
        }
        // trajektorie
        JSONArray t = o.optJSONArray("traj");
        if (t != null && t.length() > 1) {
            Path path = pTraj; path.reset();
            for (int i = 0; i < t.length(); i++) {
                JSONArray q = t.optJSONArray(i);
                float x = cx + (float) ((q.optDouble(0) - px) * k), y = cy - (float) ((q.optDouble(1) - py) * k);
                if (i == 0) path.moveTo(x, y); else path.lineTo(x, y);
            }
            p.setStyle(Paint.Style.STROKE); p.setStrokeJoin(Paint.Join.ROUND); p.setStrokeCap(Paint.Cap.ROUND);
            p.setStrokeWidth(5 * d); p.setColor(0x33FFB300); c.drawPath(path, p);              // měkký lem
            p.setStrokeWidth(2 * d); p.setColor(0xFFFFB300); c.drawPath(path, p);
            p.setStrokeCap(Paint.Cap.BUTT);
        }
        // navigace: hranice, trasa, cil
        JSONObject nv = o.optJSONObject("nav");
        if (nv != null) {
            JSONArray fr = nv.optJSONArray("frontiers");
            p.setStyle(Paint.Style.FILL); p.setColor(0xE6CE93D8);
            for (int i = 0; fr != null && i < fr.length(); i++) {
                JSONArray q = fr.optJSONArray(i);
                c.drawCircle(cx + (float) ((q.optDouble(0) - px) * k), cy - (float) ((q.optDouble(1) - py) * k), 3.5f * d, p);
            }
            JSONArray bd = nv.optJSONArray("band");          // pas stopy sirky podvozku
            if (bd != null && bd.length() > 1) {
                Path bp = pBand; bp.reset();
                for (int i = 0; i < bd.length(); i++) { JSONArray q = bd.optJSONArray(i); float x = cx + (float) ((q.optDouble(0) - px) * k), y = cy - (float) ((q.optDouble(1) - py) * k); if (i == 0) bp.moveTo(x, y); else bp.lineTo(x, y); }
                for (int i = bd.length() - 1; i >= 0; i--) { JSONArray q = bd.optJSONArray(i); bp.lineTo(cx + (float) ((q.optDouble(2) - px) * k), cy - (float) ((q.optDouble(3) - py) * k)); }
                bp.close();
                p.setStyle(Paint.Style.FILL); p.setColor(0x3329B6F6); c.drawPath(bp, p);
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1 * d); p.setColor(0x9929B6F6); c.drawPath(bp, p);
            }
            JSONArray tz = nv.optJSONArray("threats");       // predpovezene hrozby kolize v pasu: oranzove tesne, cervene kolize
            for (int i = 0; tz != null && i < tz.length(); i++) {
                JSONArray q = tz.optJSONArray(i); float x = cx + (float) ((q.optDouble(0) - px) * k), y = cy - (float) ((q.optDouble(1) - py) * k);
                boolean col = q.optInt(2) >= 2;
                p.setStyle(Paint.Style.FILL); p.setColor(col ? 0x99FF1744 : 0x66FFAB00); c.drawCircle(x, y, (col ? 7 : 5) * d, p);
                if (col) { p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFF1744); c.drawLine(x - 5 * d, y - 5 * d, x + 5 * d, y + 5 * d, p); c.drawLine(x - 5 * d, y + 5 * d, x + 5 * d, y - 5 * d, p); }
            }
            JSONArray pa = nv.optJSONArray("path");
            if (pa != null && pa.length() > 1) {
                Path pp = pPath; pp.reset();
                for (int i = 0; i < pa.length(); i++) {
                    JSONArray q = pa.optJSONArray(i);
                    float x = cx + (float) ((q.optDouble(0) - px) * k), y = cy - (float) ((q.optDouble(1) - py) * k);
                    if (i == 0) pp.moveTo(x, y); else pp.lineTo(x, y);
                }
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(3 * d); p.setColor(0xFF4FC3F7);
                if (dash == null) dash = new android.graphics.DashPathEffect(new float[] { 10 * d, 6 * d }, 0);
                p.setPathEffect(dash);
                c.drawPath(pp, p);
                p.setPathEffect(null);
            }
            JSONArray gl = nv.optJSONArray("goal");
            if (gl != null) {
                float x = cx + (float) ((gl.optDouble(0) - px) * k), y = cy - (float) ((gl.optDouble(1) - py) * k);
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2.5f * d); p.setColor(0xFFEF5350);
                c.drawCircle(x, y, 9 * d, p); c.drawLine(x - 13 * d, y, x + 13 * d, y, p); c.drawLine(x, y - 13 * d, x, y + 13 * d, p);
            }
        }
        // sken
        JSONArray sc = o.optJSONArray("scan");
        p.setStyle(Paint.Style.FILL); p.setColor(0xE64DD0E1);
        float ps = Math.max(1.5f, (mini ? 1.0f : 1.4f) * d);
        if (sc != null && sc.length() > 0) {                                  // jedno drawPoints místo stovek drawRect
            int ns = sc.length(); if (scanPts.length < ns * 2) scanPts = new float[ns * 2];
            for (int i = 0; i < ns; i++) {
                JSONArray q = sc.optJSONArray(i);
                scanPts[2 * i] = cx + (float) ((q.optDouble(0) - px) * k); scanPts[2 * i + 1] = cy - (float) ((q.optDouble(1) - py) * k);
            }
            p.setStrokeWidth(2 * ps); p.setStrokeCap(Paint.Cap.SQUARE);
            c.drawPoints(scanPts, 0, ns * 2, p);
            p.setStrokeCap(Paint.Cap.BUTT);
        }
        // robot
        if (!mini) {                                                           // halo robota
            p.setStyle(Paint.Style.FILL); p.setColor(0x2229B6F6); c.drawCircle(cx, cy, 22 * d, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.2f * d); p.setColor(0x6629B6F6); c.drawCircle(cx, cy, 22 * d, p);
        }
        c.save(); c.translate(cx, cy); c.rotate((float) th);
        Path ar = pArrow; ar.reset();
        float s = mini ? 0.7f : 1f;
        ar.moveTo(0, -14 * d * s); ar.lineTo(-9 * d * s, 10 * d * s); ar.lineTo(0, 5 * d * s); ar.lineTo(9 * d * s, 10 * d * s); ar.close();
        p.setColor(0xFFE6E9EC); c.drawPath(ar, p);
        p.setStyle(Paint.Style.STROKE); p.setColor(Color.BLACK); p.setStrokeWidth(1.5f * d); c.drawPath(ar, p);
        c.restore();
        // vyhodnoceni
        double score = o.optDouble("score"), avg = o.optDouble("avgScore");
        int col = avg >= 0.5 ? 0xFF66BB6A : avg >= 0.25 ? 0xFFFFB300 : 0xFFEF5350;
        String head = String.format(Locale.US, "SLAM %s · shoda %.2f", o.optBoolean("running") ? "běží" : "stojí", score);
        if (mini) {
            head = String.format(Locale.US, "SLAM %.2f", score);
            c.drawRect(0, 0, txt.measureText(head) + 12 * d, 18 * d, bg);
            p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawCircle(W - 9 * d, 9 * d, 5 * d, p);
            c.drawText(head, 6 * d, 13 * d, txt);
        } else {
            // ---- karta stavu vlevo nahoře (klepnutí = podrobně / stručně)
            JSONObject ms = nv != null ? nv.optJSONObject("mission") : null;
            String drive = nv == null ? "jízda: modul ji nemá" : "jízda: " + ("explore".equals(nv.optString("mode")) ? "auto mapování" : "goto".equals(nv.optString("mode")) ? "k cíli" : "follow".equals(nv.optString("mode")) ? nv.optString("task", "trasa") : "vypnuto")
                    + " · " + nv.optString("state") + (nv.optString("msg").length() > 0 ? " · " + nv.optString("msg") : "");
            String[] lines = infoFull ? new String[] {
                    String.format(Locale.US, "shoda %.2f (Ø %.2f) · přijato %.0f %% · %d ms/sken", score, avg, o.optDouble("acceptPct"), o.optLong("ms")),
                    String.format(Locale.US, "x %.2f  y %.2f m · kurz %03.0f° · ujeto %.1f m · %.1f m²", px, py, th, o.optDouble("distM"), o.optDouble("areaM2")),
                    "kurz z: " + o.optString("headingSrc") + (o.optBoolean("edge") ? " · ⚠ okraj mapy" : ""),
                    drive, nv == null ? "" : missionLine(nv), priorLine(o) }
                    : new String[] { String.format(Locale.US, "shoda %.2f · x %.1f y %.1f m · %03.0f°", score, px, py, th) };
            float x0 = 116 * d, y0 = 10 * d, lh = 15 * d, pad = 10 * d, cw = 0;
            small.setTextSize(11.5f * d);
            String title = (o.optBoolean("running") ? "SLAM běží" : "SLAM pozastaven") + (ms != null && ms.optBoolean("active") ? String.format(Locale.US, " · úloha %d/%d", ms.optInt("step"), ms.optInt("n")) : "");
            txt.setTypeface(Typeface.DEFAULT_BOLD); txt.setTextSize(13 * d);
            cw = txt.measureText(title) + 22 * d;
            int nl = 0; for (String l : lines) if (l.length() > 0) { cw = Math.max(cw, small.measureText(l)); nl++; }
            cw = Math.min(cw, W - x0 - 70 * d);
            JSONArray hs = o.optJSONArray("scoreHist");
            float gh = infoFull && hs != null && hs.length() > 1 ? 34 * d : 0;
            float ch = pad + 16 * d + nl * lh + (gh > 0 ? gh + 6 * d : 0) + pad * 0.6f;
            bInfo.set(x0, y0, x0 + cw + 2 * pad, y0 + ch);
            c.drawRoundRect(bInfo, 10 * d, 10 * d, card);
            p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawCircle(x0 + pad + 5 * d, y0 + pad + 6 * d, 5 * d, p);
            c.drawText(title, x0 + pad + 16 * d, y0 + pad + 11 * d, txt);
            txt.setTypeface(cz.maros.phonemodule.compat.Look.medium()); txt.setTextSize(12 * d);
            float ly = y0 + pad + 16 * d + lh - 3 * d;
            for (String l : lines) {
                if (l.length() == 0) continue;
                String sh = l; while (sh.length() > 6 && small.measureText(sh) > cw) sh = sh.substring(0, sh.length() - 2);
                c.drawText(sh.equals(l) ? l : sh + "…", x0 + pad, ly, small); ly += lh;
            }
            if (gh > 0) {                                                    // graf shody s prahem přijetí
                float gx = x0 + pad, gy = ly - 6 * d, gw = cw;
                JSONObject pr = o.optJSONObject("params");
                if (pr != null) { float ty0 = gy + gh * (1 - (float) pr.optDouble("accept", 0.2)); p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1 * d); p.setColor(0x88EF5350); c.drawLine(gx, ty0, gx + gw, ty0, p); }
                Path g = new Path();
                for (int i = 0; i < hs.length(); i++) {
                    float x = gx + i * gw / (hs.length() - 1), y = gy + gh * (1 - (float) Math.min(1, hs.optDouble(i)));
                    if (i == 0) g.moveTo(x, y); else g.lineTo(x, y);
                }
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.6f * d); p.setStrokeJoin(Paint.Join.ROUND); p.setColor(0xFF4FC3F7); c.drawPath(g, p);
            }
            // ---- vpravo nahoře: sever a návrat na robota
            float rc = 22 * d, rx = W - rc - 12 * d, ry = rc + 12 * d;
            bCenter.set(rx - rc, ry - rc, rx + rc, ry + rc);
            p.setStyle(Paint.Style.FILL); p.setColor(0xD9121A22); c.drawCircle(rx, ry, rc, p);
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(offX != 0 || offY != 0 ? 0xFFFFB300 : 0xFF455A64); c.drawCircle(rx, ry, rc, p);
            Path nn = new Path(); nn.moveTo(rx, ry - rc * 0.7f); nn.lineTo(rx - 6 * d, ry); nn.lineTo(rx + 6 * d, ry); nn.close();
            p.setStyle(Paint.Style.FILL); p.setColor(0xFFEF5350); c.drawPath(nn, p);
            small.setTextSize(10 * d); c.drawText("S", rx - small.measureText("S") / 2, ry + rc * 0.62f, small);
            // ---- měřítko
            float[] st = { 0.5f, 1, 2, 5, 10, 20 };
            float sm = 50; for (float v : st) if (v * k > 60 * d) { sm = v; break; }
            float sy0 = H - 70 * d;
            p.setStyle(Paint.Style.FILL); p.setColor(0xFFCFD8DC);
            c.drawRect(116 * d, sy0, 116 * d + sm * k, sy0 + 3 * d, p);
            c.drawRect(116 * d, sy0 - 4 * d, 116 * d + 2 * d, sy0 + 3 * d, p); c.drawRect(116 * d + sm * k - 2 * d, sy0 - 4 * d, 116 * d + sm * k, sy0 + 3 * d, p);
            small.setTextSize(11 * d); c.drawText((sm < 1 ? (int) (sm * 100) + " cm" : (int) sm + " m"), 116 * d + sm * k + 6 * d, sy0 + 4 * d, small);
            // ---- lišta ovládání dole (vpravo zůstává místo pro joystick)
            boolean run = o.optBoolean("running"), expl = nv != null && "explore".equals(nv.optString("mode")), moving = nv != null && !"vypnuto".equals(nv.optString("state")) && nv.optString("mode").length() > 0 && !"idle".equals(nv.optString("mode"));
            float bh = 40 * d, by = H - bh - 12 * d, bx = 116 * d, gap = 6 * d;
            bx = tool(c, bRun, bx, by, bh, run ? "⏸ Pauza" : "▶ Start", run ? 0xFF2E7D32 : 0xFF37474F, false) + gap;
            bx = tool(c, bMap, bx, by, bh, "Mapa ▾", 0xFF263340, false) + gap;
            bx = tool(c, bDrive, bx, by, bh, expl ? "Jízda ▾ · mapuje" : ms != null && ms.optBoolean("active") ? "Jízda ▾ · úloha" : "Jízda ▾", expl || (ms != null && ms.optBoolean("active")) ? 0xFF1565C0 : 0xFF263340, false) + gap;
            bx = tool(c, bSet, bx, by, bh, "⚙ Nastavení", 0xFF263340, false) + gap;
            tool(c, bNavStop, bx, by, bh, "■ STOP JÍZDY", 0xFFC62828, moving);
            if (goalMode) {
                p.setStyle(Paint.Style.FILL); p.setColor(0xE6EF5350);
                RectF gb = new RectF(116 * d, by - 40 * d, W - 70 * d, by - 8 * d);
                c.drawRoundRect(gb, 8 * d, 8 * d, p);
                txt.setTypeface(Typeface.DEFAULT_BOLD); c.drawText("Klepni do mapy na cíl (i mimo prozkoumanou oblast)", gb.left + 12 * d, gb.centerY() + 5 * d, txt); txt.setTypeface(cz.maros.phonemodule.compat.Look.medium());
                bGoalCancel.set(gb.right - 80 * d, gb.top, gb.right, gb.bottom);
                c.drawText("Zrušit ✕", bGoalCancel.left + 8 * d, gb.centerY() + 5 * d, txt);
            } else bGoalCancel.setEmpty();
        }
        if (err.length() > 0) c.drawText(err, 8 * d, H - 8 * d, txt);
        border(c, W, H);
    }

    private void menu(String title, final String[] it, final Runnable[] act) {
        new android.app.AlertDialog.Builder(getContext()).setTitle(title).setItems(cz.maros.phonemodule.compat.Look.items(it), new android.content.DialogInterface.OnClickListener() {
            public void onClick(android.content.DialogInterface dl, int w) { act[w].run(); }
        }).show();
    }

    private void mapMenu(final JSONObject o) {
        java.util.List<String> it = new java.util.ArrayList<String>(); java.util.List<Runnable> a = new java.util.ArrayList<Runnable>();
        it.add("Uložit mapu do modulu (PNG + ROS)"); a.add(new Runnable() { public void run() { onCmd.send("save", "1"); } });
        it.add("Zostřit stěny (ztenčí zdvojené)"); a.add(new Runnable() { public void run() { onCmd.send("sharpen", "1"); } });
        it.add("Celá mapa do obrazu"); a.add(new Runnable() { public void run() { fit(o); } });
        it.add("Zpět na robota"); a.add(new Runnable() { public void run() { offX = offY = 0; invalidate(); } });
        it.add(showPlan ? "Skrýt plán domu (jen mapa z lidaru)" : "Zobrazit plán domu pod mapou"); a.add(new Runnable() { public void run() { showPlan = !showPlan; seq = -2; getContext().getSharedPreferences("slamview", 0).edit().putBoolean("plan", showPlan).commit(); invalidate(); } });
        if (o != null && o.has("prior")) { it.add("Mapovat bez plánu domu…"); a.add(new Runnable() { public void run() { onCmd.send("freeMap", "1"); } }); }
        it.add("Nová mapa… (zahodí stávající)"); a.add(new Runnable() { public void run() { onCmd.send("reset", "1"); } });
        menu("Mapa", it.toArray(new String[0]), a.toArray(new Runnable[0]));
    }

    private void driveMenu(final JSONObject o) {
        JSONObject nv = o != null ? o.optJSONObject("nav") : null;
        final boolean expl = nv != null && "explore".equals(nv.optString("mode"));
        JSONObject ms = nv != null ? nv.optJSONObject("mission") : null;
        String[] it = { expl ? "Ukončit automatické mapování" : "Automatické mapování (robot sám prozkoumá prostor)", "Cíl klepnutím do mapy",
                "Úlohy…" + (ms != null && ms.optBoolean("active") ? String.format(Locale.US, " (běží krok %d/%d)", ms.optInt("step"), ms.optInt("n")) : ""), "Zastavit jízdu" };
        menu("Jízda", it, new Runnable[] {
                new Runnable() { public void run() { onCmd.send(expl ? "nav.stop" : "nav.explore", "1"); } },
                new Runnable() { public void run() { goalMode = true; invalidate(); } },
                new Runnable() { public void run() { onCmd.send("tasks", "1"); } },
                new Runnable() { public void run() { onCmd.send("nav.stop", "1"); } } });
    }

    private void fit(JSONObject o) {
        JSONObject b = o != null ? o.optJSONObject("bounds") : null, pz = o != null ? o.optJSONObject("pose") : null;
        if (b == null || pz == null || getWidth() == 0) return;
        double w = Math.max(1, b.optDouble("x1") - b.optDouble("x0")), hh = Math.max(1, b.optDouble("y1") - b.optDouble("y0"));
        float k = (float) Math.min((getWidth() - 140 * d) / w, (getHeight() - 140 * d) / hh) * 0.9f;
        zoom = Math.max(2, Math.min(400, k / (d * 0.5f))); k = zoom * d * 0.5f;
        double mx = (b.optDouble("x0") + b.optDouble("x1")) / 2, my = (b.optDouble("y0") + b.optDouble("y1")) / 2;
        offX = (float) (-(mx - pz.optDouble("x")) * k) + 58 * d; offY = (float) ((my - pz.optDouble("y")) * k);
        invalidate();
    }

    /** Stav pripravene mapy domu: hledani polohy = mapa se netvori. */
    private static String priorLine(JSONObject o) {
        if (!o.has("prior")) return "";
        JSONObject se = o.optJSONObject("search");
        if ("loc".equals(o.optString("mapMode"))) return "Plán domu: jen lokalizace – mapa se nemění" + (se != null ? " · ⚠ robot hledá polohu" : "");
        if (se != null) return "⚠ Robot hledá polohu v plánu domu (" + se.optInt("tries") + ") – mapa se zatím netvoří · Domy → Kde je robot, nebo ÚLOHY → Mapovat bez plánu";
        return "Plán domu: mapování nad plánem (zdi pevné)";
    }

    /** Mise, drzeni trasy, uzke misto. */
    private static String missionLine(JSONObject nv) {
        StringBuilder b = new StringBuilder();
        JSONObject m = nv.optJSONObject("mission"), f = nv.optJSONObject("follow"), n = nv.optJSONObject("narrow"), cv = nv.optJSONObject("coverage");
        if (m != null) b.append(m.optBoolean("active") ? String.format(Locale.US, "Úloha %s: krok %d/%d", m.optString("name"), m.optInt("step"), m.optInt("n")) : m.optString("msg"));
        if (f != null && "follow".equals(nv.optString("mode"))) b.append(b.length() > 0 ? " · " : "").append(String.format(Locale.US, "trasa %.0f %% · odchylka %.2f m (Ø %.2f) · objížďky %d", f.optDouble("progress"), f.optDouble("xte"), f.optDouble("xteAvg"), f.optInt("detours")));
        if (cv != null && "follow".equals(nv.optString("mode"))) b.append(String.format(Locale.US, " · %d pásů po %.0f cm, %.0f m²", cv.optInt("lanes"), cv.optDouble("spacing") * 100, cv.optDouble("areaM2")));
        if (n != null && n.optInt("state") != 0) b.append(" · úzké místo").append(n.optInt("gapMm") > 0 ? " " + n.optInt("gapMm") + " mm" : "");
        return b.toString();
    }

    /** Tlačítko lišty: šířka podle textu; vrací pravý okraj. */
    private float tool(Canvas c, RectF r, float x, float y, float h, String s, int col, boolean pulse) {
        txt.setTypeface(Typeface.DEFAULT_BOLD); txt.setTextSize(13 * d);
        float w = txt.measureText(s) + 24 * d;
        r.set(x, y, x + w, y + h);
        p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawRoundRect(r, 10 * d, 10 * d, p);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth((pulse ? 2.5f : 1f) * d); p.setColor(pulse ? 0xFFFFFFFF : 0x40FFFFFF); c.drawRoundRect(r, 10 * d, 10 * d, p);
        c.drawText(s, r.centerX() - txt.measureText(s) / 2, r.centerY() + 4.5f * d, txt);
        txt.setTypeface(cz.maros.phonemodule.compat.Look.medium()); txt.setTextSize(12 * d);
        return r.right;
    }

    private void btn(Canvas c, RectF r, String s) {
        p.setStyle(Paint.Style.FILL); p.setColor(0xCC101820); c.drawRoundRect(r, 8 * d, 8 * d, p);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xFFFFB300); c.drawRoundRect(r, 8 * d, 8 * d, p);
        c.drawText(s, r.centerX() - txt.measureText(s) / 2, r.centerY() + 4 * d, txt);
    }

    private void border(Canvas c, int W, int H) {
        if (!mini) return;
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xFF33434F);
        c.drawRect(1, 1, W - 1, H - 1, p);
    }

    @Override
    protected void onDetachedFromWindow() { setActive(false); super.onDetachedFromWindow(); }
}
