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
    private final RectF bRun = new RectF(), bReset = new RectF(), bSave = new RectF(), bSharp = new RectF(), bTasks = new RectF(), bPlan = new RectF(), bFree = new RectF(), bExpl = new RectF(), bGoal = new RectF(), bNavStop = new RectF();
    private boolean goalMode;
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
        txt.setTypeface(Typeface.MONOSPACE);
        txt.setShadowLayer(2 * d, 0, 0, Color.BLACK);
        bg.setColor(0xAA000000);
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
                if (!mini && onCmd != null && goalMode && !bGoal.contains(x, y)) {      // cil kliknutim (i mimo mapu)
                    JSONObject pz = o != null ? o.optJSONObject("pose") : null;
                    if (pz != null) {
                        float k = zoom * d * 0.5f;
                        double gx = pz.optDouble("x") + (x - (getWidth() / 2f + offX)) / k, gy = pz.optDouble("y") - (y - (getHeight() / 2f + offY)) / k;
                        onCmd.send("nav.goto", String.format(Locale.US, "%.2f,%.2f", gx, gy));
                    }
                    goalMode = false;
                    invalidate();
                }
                else if (!mini && onCmd != null && bExpl.contains(x, y)) { JSONObject nv = o != null ? o.optJSONObject("nav") : null; onCmd.send(nv != null && "explore".equals(nv.optString("mode")) ? "nav.stop" : "nav.explore", "1"); }
                else if (!mini && onCmd != null && bGoal.contains(x, y)) { goalMode = !goalMode; invalidate(); }
                else if (!mini && onCmd != null && bNavStop.contains(x, y)) { onCmd.send("nav.stop", "1"); }
                else if (!mini && onCmd != null && bRun.contains(x, y)) { onCmd.send("run", o != null && o.optBoolean("running") ? "0" : "1"); }
                else if (!mini && onCmd != null && bReset.contains(x, y)) { onCmd.send("reset", "1"); }
                else if (!mini && onCmd != null && bSave.contains(x, y)) { onCmd.send("save", "1"); }
                else if (!mini && onCmd != null && bSharp.contains(x, y)) { onCmd.send("sharpen", "1"); }
                else if (!mini && onCmd != null && bTasks.contains(x, y)) { onCmd.send("tasks", "1"); }
                else if (!mini && bPlan.contains(x, y)) { showPlan = !showPlan; seq = -2; getContext().getSharedPreferences("slamview", 0).edit().putBoolean("plan", showPlan).commit(); invalidate(); }
                else if (!mini && onCmd != null && bFree.contains(x, y)) { onCmd.send("freeMap", "1"); }
                else if (!mini && x > getWidth() - 60 * d && y < 60 * d) { offX = offY = 0; invalidate(); }   // roh: zpet na robota
                else if (onTap != null) onTap.run();
            }
        }
        return true;
    }

    // ------------------------------------------------------------ kresleni

    @Override
    protected void onDraw(Canvas c) {
        int W = getWidth(), H = getHeight();
        JSONObject o = data;
        if (o == null) {
            c.drawText(base.length() == 0 ? "SLAM: žádný modul" : err.length() > 0 ? err : "SLAM: načítám…", 8 * d, 20 * d, txt);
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
            RectF r = new RectF(cx + (float) ((b.optDouble("x0") - px) * k), cy - (float) ((b.optDouble("y1") - py) * k),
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
            Path path = new Path();
            for (int i = 0; i < t.length(); i++) {
                JSONArray q = t.optJSONArray(i);
                float x = cx + (float) ((q.optDouble(0) - px) * k), y = cy - (float) ((q.optDouble(1) - py) * k);
                if (i == 0) path.moveTo(x, y); else path.lineTo(x, y);
            }
            p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFFB300); c.drawPath(path, p);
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
                Path bp = new Path();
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
                Path pp = new Path();
                for (int i = 0; i < pa.length(); i++) {
                    JSONArray q = pa.optJSONArray(i);
                    float x = cx + (float) ((q.optDouble(0) - px) * k), y = cy - (float) ((q.optDouble(1) - py) * k);
                    if (i == 0) pp.moveTo(x, y); else pp.lineTo(x, y);
                }
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(3 * d); p.setColor(0xFF4FC3F7);
                p.setPathEffect(new android.graphics.DashPathEffect(new float[] { 10 * d, 6 * d }, 0));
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
        p.setStyle(Paint.Style.FILL); p.setColor(0xE666BB6A);
        float ps = Math.max(1.5f, 1.2f * d);
        for (int i = 0; sc != null && i < sc.length(); i++) {
            JSONArray q = sc.optJSONArray(i);
            float x = cx + (float) ((q.optDouble(0) - px) * k), y = cy - (float) ((q.optDouble(1) - py) * k);
            c.drawRect(x - ps, y - ps, x + ps, y + ps, p);
        }
        // robot
        c.save(); c.translate(cx, cy); c.rotate((float) th);
        Path ar = new Path();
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
            c.drawRect(0, 0, txt.measureText(head) + 12 * d, 18 * d, bg);
            p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawCircle(W - 9 * d, 9 * d, 5 * d, p);
            c.drawText(head, 6 * d, 13 * d, txt);
        } else {
            String[] lines = {
                    head + String.format(Locale.US, " (průměr %.2f)", avg),
                    String.format(Locale.US, "Skeny %d · přijato %.1f %% · %d ms/sken", o.optLong("scans"), o.optDouble("acceptPct"), o.optLong("ms")),
                    String.format(Locale.US, "Poloha %.2f / %.2f m · kurz %.0f° · ujeto %.1f m", px, py, th, o.optDouble("distM")),
                    String.format(Locale.US, "Zmapováno %.1f m² · kurz z: %s%s", o.optDouble("areaM2"), o.optString("headingSrc"), o.optBoolean("edge") ? " · ⚠ okraj mapy" : ""),
                    nv == null ? "Autonomní jízda: modul ji nemá (aktualizuj modul)" :
                            "Jízda: " + ("explore".equals(nv.optString("mode")) ? "auto mapování" : "goto".equals(nv.optString("mode")) ? "k cíli" : "follow".equals(nv.optString("mode")) ? nv.optString("task", "trasa") : "vypnuto")
                                    + " · " + nv.optString("state") + (nv.optString("msg").length() > 0 ? " · " + nv.optString("msg") : ""),
                    nv == null ? "" : missionLine(nv),
                    priorLine(o),
            };
            float lh = 15 * d, x0 = 116 * d, y0 = 40 * d, mw = 0;
            for (String l : lines) mw = Math.max(mw, txt.measureText(l));
            c.drawRect(x0 - 6 * d, y0 - lh, x0 + mw + 6 * d, y0 + (lines.length - 1) * lh + 6 * d, bg);
            p.setStyle(Paint.Style.FILL); p.setColor(col); c.drawCircle(x0 - 14 * d, y0 - 4 * d, 5 * d, p);
            for (int i = 0; i < lines.length; i++) c.drawText(lines[i], x0, y0 + i * lh, txt);
            // graf shody
            JSONArray hs = o.optJSONArray("scoreHist");
            if (hs != null && hs.length() > 1) {
                float gx = x0, gy = y0 + lines.length * lh + 6 * d, gw = Math.min(260 * d, mw), gh = 40 * d;
                c.drawRect(gx - 6 * d, gy - 4 * d, gx + gw + 6 * d, gy + gh + 4 * d, bg);
                Path g = new Path();
                for (int i = 0; i < hs.length(); i++) {
                    float x = gx + i * gw / (hs.length() - 1), y = gy + gh * (1 - (float) Math.min(1, hs.optDouble(i)));
                    if (i == 0) g.moveTo(x, y); else g.lineTo(x, y);
                }
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xFF4FC3F7); c.drawPath(g, p);
            }
            // meritko
            float[] st = { 0.5f, 1, 2, 5, 10, 20 };
            float sm = 50; for (float v : st) if (v * k > 60 * d) { sm = v; break; }
            p.setStyle(Paint.Style.FILL); p.setColor(Color.WHITE);
            c.drawRect(116 * d, H - 18 * d, 116 * d + sm * k, H - 15 * d, p);
            c.drawText((sm < 1 ? (int) (sm * 100) + " cm" : (int) sm + " m"), 116 * d, H - 22 * d, txt);
            c.drawText("◎", W - 36 * d, 40 * d, txt);
            // ovladani: pozastavit/spustit, nova mapa, ulozit (vpravo dole nad joystickem nechavame misto -> vlevo dole)
            float bw = 84 * d, bh = 36 * d, by = H - 64 * d, bx = 116 * d;
            bRun.set(bx, by, bx + bw, by + bh);
            bReset.set(bx + bw + 8 * d, by, bx + 2 * bw + 8 * d, by + bh);
            bSave.set(bx + 2 * bw + 16 * d, by, bx + 3 * bw + 16 * d, by + bh);
            btn(c, bRun, o.optBoolean("running") ? "⏸ STOP" : "▶ START");
            btn(c, bReset, "NOVÁ");
            btn(c, bSave, "ULOŽIT");
            bSharp.set(bx + 3 * bw + 24 * d, by, bx + 4 * bw + 24 * d, by + bh);
            btn(c, bSharp, "ZOSTŘIT");
            bTasks.set(bx + 4 * bw + 32 * d, by, bx + 5 * bw + 32 * d, by + bh);
            JSONObject nvm = o.optJSONObject("nav"); JSONObject ms = nvm != null ? nvm.optJSONObject("mission") : null;
            btn(c, bTasks, ms != null && ms.optBoolean("active") ? "ÚLOHA " + ms.optInt("step") + "/" + ms.optInt("n") : "ÚLOHY");
            // autonomni jizda: druha rada
            float by2 = by - bh - 8 * d;
            bExpl.set(bx, by2, bx + bw, by2 + bh);
            bGoal.set(bx + bw + 8 * d, by2, bx + 2 * bw + 8 * d, by2 + bh);
            bNavStop.set(bx + 2 * bw + 16 * d, by2, bx + 3 * bw + 16 * d, by2 + bh);
            boolean expl = nv != null && "explore".equals(nv.optString("mode"));
            btn(c, bExpl, expl ? "MAPUJI…" : "AUTO MAP");
            btn(c, bGoal, goalMode ? "KLIKNI" : "CÍL");
            btn(c, bNavStop, "STOP JÍZDY");
            bPlan.set(bx + 3 * bw + 24 * d, by2, bx + 4 * bw + 24 * d, by2 + bh);
            btn(c, bPlan, showPlan ? "PLÁN ✓" : "PLÁN ✗");
            if (o.has("prior")) { bFree.set(bx + 4 * bw + 32 * d, by2, bx + 5 * bw + 32 * d, by2 + bh); btn(c, bFree, "BEZ PLÁNU"); }
            else bFree.setEmpty();
            if (goalMode) {
                p.setStyle(Paint.Style.FILL); p.setColor(0xD9EF5350);
                c.drawRect(0, 0, W, 22 * d, p);
                c.drawText("Klepni do mapy na cíl (i mimo prozkoumanou oblast)", 116 * d, 15 * d, txt);
            }
        }
        if (err.length() > 0) c.drawText(err, 8 * d, H - 8 * d, txt);
        border(c, W, H);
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

    private void btn(Canvas c, RectF r, String s) {
        p.setStyle(Paint.Style.FILL); p.setColor(0xCC101820); c.drawRoundRect(r, 8 * d, 8 * d, p);
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1.5f * d); p.setColor(0xFFFFB300); c.drawRoundRect(r, 8 * d, 8 * d, p);
        c.drawText(s, r.centerX() - txt.measureText(s) / 2, r.centerY() + 4 * d, txt);
    }

    private void border(Canvas c, int W, int H) {
        if (!mini) return;
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFFB300);
        c.drawRect(1, 1, W - 1, H - 1, p);
    }

    @Override
    protected void onDetachedFromWindow() { setActive(false); super.onDetachedFromWindow(); }
}
