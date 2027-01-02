package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.Typeface;
import android.net.wifi.WifiManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.InputType;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import org.json.JSONArray;
import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

import cz.maros.phonemodule.D800Link;
import cz.maros.phonemodule.LidarLink;

/**
 * Panel Lidary → Surová data: poslední otáčka každého lidaru jako body na čtvercové síti, více lidarů najednou.
 * Zdroje: přímo z ESP po Wi-Fi (MLD1 360 binů na UDP 4213, D800 plné rozlišení na UDP 4215 – telefon operátora se
 * přihlásí beaconem {"lidar-viewer":1}, ESP ho bere jen do volného slotu) a skeny, které používá SLAM v modulech (/api/lidar).
 * Každý lidar má vlastní barvu a montáž (posun + natočení), aby šlo složit víc lidarů jednoho robota do jedné sítě.
 */
public class LidarRawActivity extends Activity {
    private final Handler h = new Handler();
    private final LidarRaw raw = new LidarRaw();
    private RemoteApi api;
    private SharedPreferences prefs;
    private float d;
    private String[] urls = new String[0], names = new String[0];
    private volatile boolean alive;
    private boolean frozen;
    private final Set<String> busy = new HashSet<String>();
    private WifiManager.MulticastLock bcast;
    private WifiManager.WifiLock fast;
    private GridView view;
    private Button freezeBtn;
    private volatile String rxErr = "";
    private int dotMode;          // 0 malé body, 1 velké body
    private boolean showRing = true;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        api = new RemoteApi(h);
        prefs = getSharedPreferences("lidarraw", MODE_PRIVATE);
        dotMode = prefs.getInt("dot", 0);
        showRing = prefs.getBoolean("ring", true);
        String[] u = getIntent().getStringArrayExtra("urls"), n = getIntent().getStringArrayExtra("names");
        if (u != null) urls = u; if (n != null) names = n;
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = new cz.maros.phonemodule.compat.Bar(this);
        btn(bar, "Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } });
        btn(bar, "Lidary…", 0xFF37474F, new Runnable() { public void run() { sourcesDialog(); } });
        btn(bar, "Střed", 0xFF37474F, new Runnable() { public void run() { view.reset(); } });
        freezeBtn = btn(bar, "Zastavit", 0xFF6D4C41, new Runnable() { public void run() { frozen = !frozen; freezeBtn.setText(frozen ? "Pokračovat" : "Zastavit"); } });
        btn(bar, "Zobrazení…", 0xFF37474F, new Runnable() { public void run() { viewDialog(); } });
        root.addView(bar);
        view = new GridView(this);
        root.addView(view, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
    }

    private View hsWrap(LinearLayout bar) {
        if (bar.getParent() != null) ((android.view.ViewGroup) bar.getParent()).removeView(bar);
        android.widget.HorizontalScrollView hs = new android.widget.HorizontalScrollView(this);
        hs.setBackgroundColor(0xFF1B242C);
        hs.addView(bar);
        return hs;
    }

    private Button btn(LinearLayout bar, String t, int col, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this); b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(13); b.setBackgroundColor(col);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-2, (int) (44 * d)); lp.leftMargin = (int) (4 * d); lp.topMargin = lp.bottomMargin = (int) (3 * d);
        bar.addView(b, lp);
        return b;
    }

    @Override protected void onResume() {
        super.onResume();
        alive = true;
        try {
            WifiManager wm = (WifiManager) getApplicationContext().getSystemService(WIFI_SERVICE);
            fast = wm.createWifiLock(android.os.Build.VERSION.SDK_INT >= 29 ? 4 : android.os.Build.VERSION.SDK_INT >= 12 ? 3 : WifiManager.WIFI_MODE_FULL, "maros:lidarraw"); fast.setReferenceCounted(false); fast.acquire();   // bez usínání Wi-Fi
            bcast = wm.createMulticastLock("maros:lidarraw"); bcast.setReferenceCounted(false); bcast.acquire();
        } catch (Throwable ignored) { }
        new Thread(new Runnable() { public void run() { rxBins(); } }, "lraw-4213").start();
        new Thread(new Runnable() { public void run() { rxD800(); } }, "lraw-4215").start();
        new Thread(new Runnable() { public void run() { beacon(); } }, "lraw-beacon").start();
        h.post(tick);
    }

    @Override protected void onPause() {
        alive = false;
        h.removeCallbacks(tick);
        synchronized (socks) { for (DatagramSocket s : socks) try { s.close(); } catch (Exception ignored) { } socks.clear(); }
        if (bcast != null && bcast.isHeld()) bcast.release();
        if (fast != null && fast.isHeld()) fast.release();
        super.onPause();
    }

    // ------------------------------------------------------------ příjem

    private final java.util.List<DatagramSocket> socks = new java.util.ArrayList<DatagramSocket>();

    private DatagramSocket bind(int port) throws Exception {
        DatagramSocket s = new DatagramSocket(null); s.setReuseAddress(true); s.setSoTimeout(1000); s.setReceiveBufferSize(D800Link.RCVBUF); s.bind(new InetSocketAddress(port));
        synchronized (socks) { socks.add(s); }
        return s;
    }

    private void applyPrefs(LidarRaw.Src s, boolean defShow) {
        String m = prefs.getString("m." + s.key, null);
        if (m != null) {
            String[] p = m.split(",");
            try { s.dx = Float.parseFloat(p[0]); s.dy = Float.parseFloat(p[1]); s.yaw = Float.parseFloat(p[2]); } catch (Exception ignored) { }
        }
        s.show = prefs.getBoolean("s." + s.key, defShow);
    }

    private LidarRaw.Src source(String from, int kind, String name) {
        boolean fresh = true;
        for (LidarRaw.Src q : raw.list()) if (q.key.equals(LidarRaw.key(from, kind))) { fresh = false; break; }
        LidarRaw.Src s = raw.src(from, kind, name);
        if (fresh) {
            // Hub posílá stejný lidar dvakrát (360 binů pro starý SLAM + D800 v plném rozlišení): ukaž jen plné rozlišení.
            String ip = from.contains("#") ? from.substring(0, from.indexOf('#')) : from;
            boolean hasD800 = false;
            for (LidarRaw.Src q : raw.list()) if (q.kind == LidarRaw.KIND_D800 && q.from.equals(ip)) hasD800 = true;
            boolean direct = false;      // stejny lidar uz chodi primo z ESP -> kopie pres modul skryta
            if (kind == LidarRaw.KIND_MODULE) for (LidarRaw.Src q : raw.list()) if (q.kind != LidarRaw.KIND_MODULE && name.contains(q.from.contains("#") ? q.from.substring(0, q.from.indexOf('#')) : q.from)) direct = true;
            applyPrefs(s, !(kind == LidarRaw.KIND_BINS && hasD800) && !direct);
            if (kind == LidarRaw.KIND_D800)
                for (LidarRaw.Src q : raw.list())
                    if (q.kind == LidarRaw.KIND_BINS && q.from.startsWith(ip + "#") && !prefs.contains("s." + q.key)) q.show = false;
        }
        return s;
    }

    private void rxBins() {
        byte[] buf = new byte[1500]; int[] mm = new int[LidarLink.BINS]; int[] meta = new int[17];
        while (alive) {
            try {
                DatagramSocket s = bind(LidarLink.PORT);
                while (alive) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length); s.receive(p);
                        if (!LidarLink.decode(p.getData(), p.getLength(), mm, meta)) continue;
                        if (frozen) continue;
                        String ip = p.getAddress() != null ? p.getAddress().getHostAddress() : "?";
                        int src = meta[3] < LidarLink.SRC_N ? meta[3] : 0;
                        LidarRaw.Src sr = source(ip + "#" + src, LidarRaw.KIND_BINS, LidarLink.SRC_NAME[src] + " · " + ip);
                        raw.putBins(sr, mm, meta[1], SystemClock.uptimeMillis());
                    } catch (SocketTimeoutException ignored) { }
                }
                s.close();
            } catch (Exception e) {
                if (alive) rxErr = "UDP 4213 nejde otevřít (" + e.getMessage() + ")";
                try { Thread.sleep(2000); } catch (InterruptedException ignored) { }
            }
        }
    }

    private void rxD800() {
        byte[] buf = new byte[1500];
        Map<String, D800Link.RevAssembler> asm = new HashMap<String, D800Link.RevAssembler>();
        D800Link.Cloud cl = new D800Link.Cloud();
        while (alive) {
            try {
                DatagramSocket s = bind(D800Link.PORT);
                while (alive) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length); s.receive(p);
                        String ip = p.getAddress() != null ? p.getAddress().getHostAddress() : "?";
                        D800Link.RevAssembler a = asm.get(ip);
                        if (a == null) { a = new D800Link.RevAssembler(0.03f, 25f, true); asm.put(ip, a); }
                        if (!a.feed(p.getData(), p.getLength(), cl) || frozen) continue;
                        LidarRaw.Src sr = source(ip, LidarRaw.KIND_D800, "D800 / STL-27L · " + ip);
                        raw.putPolar(sr, cl.ang, cl.dist, cl.n, cl.rpm, SystemClock.uptimeMillis()); sr.cover = cl.cover; view.postInvalidate();
                    } catch (SocketTimeoutException ignored) { }
                }
                s.close();
            } catch (Exception e) {
                if (alive) rxErr = "UDP 4215 nejde otevřít (" + e.getMessage() + ")";
                try { Thread.sleep(2000); } catch (InterruptedException ignored) { }
            }
        }
    }

    /** Beacon prohlížeče (UDP 4210, broadcast, každé 2 s): ESP pak posílá skeny i sem (jen do volného slotu). */
    private void beacon() {
        while (alive) {
            DatagramSocket ds = null;
            try {
                String ip = myIp();
                byte[] b = ("{\"lidar-viewer\":1,\"d8\":2,\"ip\":\"" + ip + "\"}").getBytes("UTF-8");
                ds = new DatagramSocket(); ds.setBroadcast(true);
                ds.send(new DatagramPacket(b, b.length, InetAddress.getByName("255.255.255.255"), 4210));
            } catch (Exception ignored) { } finally { if (ds != null) ds.close(); }
            try { Thread.sleep(2000); } catch (InterruptedException ignored) { }
        }
    }

    private String myIp() {
        try {
            WifiManager wm = (WifiManager) getApplicationContext().getSystemService(WIFI_SERVICE);
            int ip = wm != null && wm.getConnectionInfo() != null ? wm.getConnectionInfo().getIpAddress() : 0;
            if (ip != 0) return (ip & 0xff) + "." + ((ip >> 8) & 0xff) + "." + ((ip >> 16) & 0xff) + "." + ((ip >> 24) & 0xff);
        } catch (Throwable ignored) { }
        return "0.0.0.0";
    }

    private final Runnable tick = new Runnable() { public void run() {
        if (!alive) return;
        if (!frozen) for (int i = 0; i < urls.length; i++) pollModule(urls[i], i < names.length && names[i] != null && names[i].length() > 0 ? names[i] : urls[i]);
        raw.drop(SystemClock.uptimeMillis());
        view.invalidate();
        h.postDelayed(this, 250);
    } };

    private void pollModule(final String url, final String name) {
        if (busy.contains(url)) return;
        busy.add(url);
        api.getFrom(url, "/api/lidar?all=1", 1500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            busy.remove(url);
            if (o == null || frozen) return;
            long now = SystemClock.uptimeMillis();
            // Kazdy lidar, ktery modul prijima (LiDAR Bridge i dron), zvlast - i ten, ktery SLAM zrovna nepouziva.
            JSONArray ss = o.optJSONArray("sources");
            boolean any = false;
            for (int k = 0; ss != null && k < ss.length(); k++) {
                JSONObject q = ss.optJSONObject(k);
                JSONArray r = q == null ? null : q.optJSONArray("r");
                if (r == null || r.length() < 360 || q.optLong("ageMs", 99999) > 2000) continue;
                int[] mm = new int[360]; for (int i = 0; i < 360; i++) mm[i] = r.optInt(i, 0);
                String ip = q.optString("from", "");
                LidarRaw.Src s = source(url + "#" + q.optInt("src"), LidarRaw.KIND_MODULE, q.optString("name", "lidar") + (ip.length() > 0 ? " · " + ip : "") + " (přes modul " + name + ")");
                raw.putBins(s, mm, q.optInt("rpm"), now);
                any = true;
            }
            if (any) return;
            // starsi modul bez ?all=1: jen sken, ktery bere SLAM
            JSONArray r = o.optJSONArray("r");
            if (r == null || r.length() < 360 || o.optLong("ageMs", 99999) > 2000) return;
            int[] mm = new int[360];
            for (int i = 0; i < 360; i++) mm[i] = r.optInt(i, 0);
            LidarRaw.Src s = source(url, LidarRaw.KIND_MODULE, "SLAM modulu " + name + " (" + o.optString("srcName", "lidar") + ")");
            raw.putBins(s, mm, o.optInt("rpm"), now);
        } });
    }

    // ------------------------------------------------------------ dialogy

    private void sourcesDialog() {
        final List<LidarRaw.Src> l = raw.list();
        if (l.isEmpty()) { new AlertDialog.Builder(this).setTitle("Lidary").setMessage(emptyText()).setPositiveButton("OK", null).show(); return; }
        LinearLayout col = new LinearLayout(this); col.setOrientation(LinearLayout.VERTICAL); col.setPadding((int) (12 * d), (int) (8 * d), (int) (12 * d), 0);
        for (final LidarRaw.Src s : l) {
            LinearLayout row = new LinearLayout(this); row.setGravity(Gravity.CENTER_VERTICAL);
            final CheckBox cb = new CheckBox(this); cb.setChecked(s.show); cb.setText(s.name); cb.setTextColor(s.color);
            cb.setOnCheckedChangeListener(new android.widget.CompoundButton.OnCheckedChangeListener() {
                public void onCheckedChanged(android.widget.CompoundButton b, boolean v) { s.show = v; prefs.edit().putBoolean("s." + s.key, v).commit(); view.invalidate(); } });
            row.addView(cb, new LinearLayout.LayoutParams(0, -2, 1));
            Button m = new cz.maros.phonemodule.compat.Btn(this); m.setText("Montáž…"); m.setTextSize(12);
            m.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { mountDialog(s); } });
            row.addView(m);
            col.addView(row);
            TextView info = new TextView(this);
            info.setText("   " + LidarRaw.KIND_NAME[s.kind] + String.format(Locale.US, " · posun %.2f / %.2f m · natočení %.0f°", s.dx, s.dy, s.yaw));
            info.setTextSize(11); info.setTextColor(0xFF90A4AE);
            col.addView(info);
        }
        ScrollView sv = new ScrollView(this); sv.addView(col);
        new AlertDialog.Builder(this).setTitle("Lidary – zobrazit a montáž").setView(sv).setPositiveButton("Hotovo", null).show();
    }

    private void mountDialog(final LidarRaw.Src s) {
        LinearLayout col = new LinearLayout(this); col.setOrientation(LinearLayout.VERTICAL); col.setPadding((int) (16 * d), (int) (8 * d), (int) (16 * d), 0);
        TextView t = new TextView(this);
        t.setText("Kde je lidar vůči středu sítě (robota). Natočení = o kolik je nula lidaru (šipka) otočená po směru hodin vůči předku.");
        t.setTextSize(12);
        col.addView(t);
        final EditText ex = num(col, "Posun vpravo [m]", s.dx), ey = num(col, "Posun vpřed [m]", s.dy), ea = num(col, "Natočení [° po směru hodin]", s.yaw);
        new AlertDialog.Builder(this).setTitle("Montáž: " + s.name).setView(col)
                .setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                    try {
                        s.dx = f(ex); s.dy = f(ey); s.yaw = f(ea);
                        prefs.edit().putString("m." + s.key, s.dx + "," + s.dy + "," + s.yaw).commit();
                        view.invalidate();
                    } catch (Exception x) { android.widget.Toast.makeText(LidarRawActivity.this, "Neplatné číslo", android.widget.Toast.LENGTH_LONG).show(); }
                } })
                .setNeutralButton("Vynulovat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
                    s.dx = s.dy = s.yaw = 0; prefs.edit().remove("m." + s.key).commit(); view.invalidate();
                } })
                .setNegativeButton("Zrušit", null).show();
    }

    private static float f(EditText e) { return Float.parseFloat(e.getText().toString().trim().replace(',', '.')); }

    private EditText num(LinearLayout col, String label, float v) {
        TextView l = new TextView(this); l.setText(label); l.setTextSize(12); l.setPadding(0, (int) (8 * d), 0, 0); col.addView(l);
        EditText e = new EditText(this);
        e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
        e.setText(v == Math.rint(v) ? String.valueOf((long) v) : String.valueOf(v));
        col.addView(e);
        return e;
    }

    private void viewDialog() {
        String[] it = { dotMode == 0 ? "Body: velké" : "Body: malé", showRing ? "Skrýt kruhy vzdálenosti" : "Ukázat kruhy vzdálenosti" };
        new AlertDialog.Builder(this).setTitle("Zobrazení").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w == 0) { dotMode = 1 - dotMode; prefs.edit().putInt("dot", dotMode).commit(); }
            else { showRing = !showRing; prefs.edit().putBoolean("ring", showRing).commit(); }
            view.invalidate();
        } }).show();
    }

    private String emptyText() {
        return "Zatím nepřišel žádný sken.\n\n• Sensor Hub Drone a LiDAR Bridge musí být ve stejné Wi-Fi jako tento telefon (posílají sem po přihlášení beaconem, firmware 2.9.404+).\n"
                + "• Skeny ze SLAM modulů chodí z modulů v seznamu operátora.\n"
                + (rxErr.length() > 0 ? "\n" + rxErr : "");
    }

    // ------------------------------------------------------------ síť

    final class GridView extends View {
        final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), t = new Paint(Paint.ANTI_ALIAS_FLAG);
        float pxPerM = -1, ox, oy;            // střed sítě na obrazovce, měřítko
        float lastX, lastY, downX, downY; long lastTap; boolean multi;
        final ScaleGestureDetector sg;
        final float[] q = new float[2];

        GridView(Context c) {
            super(c);
            sg = new ScaleGestureDetector(c, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
                @Override public boolean onScale(ScaleGestureDetector g) {
                    float k = g.getScaleFactor(), fx = g.getFocusX(), fy = g.getFocusY();
                    float np = Math.max(2f, Math.min(4000f, pxPerM * k)); k = np / pxPerM;
                    ox = fx + (ox - fx) * k; oy = fy + (oy - fy) * k; pxPerM = np;
                    invalidate(); return true;
                }
            });
        }

        void reset() { pxPerM = -1; invalidate(); }

        @Override public boolean onTouchEvent(MotionEvent e) {
            sg.onTouchEvent(e);
            int a = e.getAction() & MotionEvent.ACTION_MASK;
            if (a == MotionEvent.ACTION_DOWN) {
                lastX = downX = e.getX(); lastY = downY = e.getY(); multi = false;
                long now = SystemClock.uptimeMillis();
                if (now - lastTap < 300) reset();
                lastTap = now;
            } else if (a == MotionEvent.ACTION_POINTER_DOWN) multi = true;
            else if (a == MotionEvent.ACTION_MOVE && !multi && e.getPointerCount() == 1) {
                ox += e.getX() - lastX; oy += e.getY() - lastY; lastX = e.getX(); lastY = e.getY(); invalidate();
            }
            return true;
        }

        @Override protected void onDraw(Canvas c) {
            int W = getWidth(), H = getHeight();
            long now = SystemClock.uptimeMillis();
            List<LidarRaw.Src> l = raw.list();
            if (pxPerM <= 0) {
                float far = 4f;
                for (LidarRaw.Src s : l) if (s.show) for (int i = 0; i < s.n; i++) far = Math.max(far, Math.max(Math.abs(s.x[i] + s.dx), Math.abs(s.y[i] + s.dy)));
                far = Math.min(far, 30f);
                pxPerM = Math.min(W, H) * 0.45f / far; ox = W / 2f; oy = H / 2f;
            }
            c.drawColor(0xFF0B1015);
            // čtvercová síť: jemná + hlavní každý 5. čtverec, osy přes střed
            double st = LidarRaw.gridStep(pxPerM, 28 * d);
            double x0 = (0 - ox) / pxPerM, x1 = (W - ox) / pxPerM, y0 = (oy - H) / pxPerM, y1 = oy / pxPerM;
            p.setStyle(Paint.Style.STROKE);
            for (long i = (long) Math.floor(x0 / st); i <= (long) Math.ceil(x1 / st); i++) {
                float sx = (float) (ox + i * st * pxPerM);
                p.setStrokeWidth(i == 0 ? 2 * d : 1); p.setColor(i == 0 ? 0xFF546E7A : i % 5 == 0 ? 0xFF2E3D4A : 0xFF18232D);
                c.drawLine(sx, 0, sx, H, p);
            }
            for (long j = (long) Math.floor(y0 / st); j <= (long) Math.ceil(y1 / st); j++) {
                float sy = (float) (oy - j * st * pxPerM);
                p.setStrokeWidth(j == 0 ? 2 * d : 1); p.setColor(j == 0 ? 0xFF546E7A : j % 5 == 0 ? 0xFF2E3D4A : 0xFF18232D);
                c.drawLine(0, sy, W, sy, p);
            }
            // popisky hlavních čar
            t.setTextSize(10 * d); t.setColor(0xFF607D8B); t.setTypeface(Typeface.DEFAULT);
            double maj = st * 5;
            for (long i = (long) Math.floor(x0 / maj); i <= (long) Math.ceil(x1 / maj); i++) if (i != 0)
                c.drawText(LidarRaw.stepText(Math.abs(i * maj)), (float) (ox + i * maj * pxPerM) + 3 * d, Math.min(H - 4 * d, Math.max(14 * d, oy - 4 * d)), t);
            for (long j = (long) Math.floor(y0 / maj); j <= (long) Math.ceil(y1 / maj); j++) if (j != 0)
                c.drawText(LidarRaw.stepText(Math.abs(j * maj)), Math.min(W - 40 * d, Math.max(3 * d, ox + 3 * d)), (float) (oy - j * maj * pxPerM) - 3 * d, t);
            if (showRing) {
                p.setStrokeWidth(1); p.setColor(0x332E7D32);
                for (int r = 1; r <= 25; r++) { float rr = r * pxPerM; if (rr > 3 * Math.max(W, H)) break; if (r % 5 == 0 || pxPerM > 40) c.drawCircle(ox, oy, rr, p); }
            }
            // body lidarů
            p.setStyle(Paint.Style.FILL);
            float dot = (dotMode == 1 ? 2.6f : 1.4f) * d;
            for (LidarRaw.Src s : l) {
                if (!s.show) continue;
                boolean stale = s.stale(now);
                p.setColor(stale ? (s.color & 0x00FFFFFF) | 0x55000000 : s.color);
                synchronized (raw) {
                    for (int i = 0; i < s.n; i++) {
                        LidarRaw.toGrid(s, s.x[i], s.y[i], q);
                        float sx = ox + q[0] * pxPerM, sy = oy - q[1] * pxPerM;
                        if (sx < -4 || sy < -4 || sx > W + 4 || sy > H + 4) continue;
                        if (dot < 1.8f) c.drawRect(sx - dot, sy - dot, sx + dot, sy + dot, p); else c.drawCircle(sx, sy, dot, p);
                    }
                }
                // poloha a natočení lidaru
                LidarRaw.toGrid(s, 0, 0, q); float lx = ox + q[0] * pxPerM, ly = oy - q[1] * pxPerM;
                LidarRaw.toGrid(s, 0, 18 * d / Math.max(pxPerM, 1f), q);
                p.setStrokeWidth(2 * d); p.setStyle(Paint.Style.STROKE);
                c.drawCircle(lx, ly, 5 * d, p);
                c.drawLine(lx, ly, ox + q[0] * pxPerM, oy - q[1] * pxPerM, p);
                p.setStyle(Paint.Style.FILL);
            }
            // střed sítě = robot, vpřed nahoru
            p.setColor(Color.WHITE);
            Path tri = new Path(); tri.moveTo(ox, oy - 9 * d); tri.lineTo(ox - 6 * d, oy + 6 * d); tri.lineTo(ox + 6 * d, oy + 6 * d); tri.close();
            c.drawPath(tri, p);
            // legenda
            float y = 18 * d;
            t.setTextSize(12 * d); t.setTypeface(Typeface.DEFAULT_BOLD);
            p.setColor(0xCC0B1015); c.drawRect(0, 0, Math.min(W, 420 * d), 10 * d + 18 * d * Math.max(1, l.size() + 1), p);
            t.setColor(0xFFB0BEC5);
            c.drawText("čtverec " + LidarRaw.stepText(st) + " · silná čára " + LidarRaw.stepText(maj) + (frozen ? " · ZASTAVENO" : ""), 8 * d, y, t);
            y += 18 * d;
            if (l.isEmpty()) {
                t.setTypeface(Typeface.DEFAULT); t.setColor(0xFF90A4AE);
                c.drawText("Čekám na skeny lidarů (UDP 4213 / 4215 a moduly)…" + (rxErr.length() > 0 ? "  " + rxErr : ""), 8 * d, y, t);
            }
            for (LidarRaw.Src s : l) {
                boolean stale = s.stale(now);
                p.setColor(s.color); c.drawRect(8 * d, y - 10 * d, 18 * d, y, p);
                t.setTypeface(Typeface.DEFAULT); t.setColor(!s.show ? 0xFF546E7A : stale ? 0xFFFF8A65 : 0xFFE0E0E0);
                String st2 = !s.show ? "skryto" : stale ? "bez dat " + (now - s.at) / 1000 + " s" : s.kind == LidarRaw.KIND_D800
                        ? String.format(Locale.US, "%d bodů · otáčky %.1f Hz · přijato %.1f/s · úplnost %.0f %%", s.n, s.rpm / 60, s.hz, s.cover)
                        : String.format(Locale.US, "%d bodů%s · přijato %.1f/s", s.n, s.rpm > 0 ? String.format(Locale.US, " · otáčky %.1f Hz", s.rpm / 60) : "", s.hz);
                c.drawText(s.name + " – " + st2, 24 * d, y, t);
                y += 18 * d;
            }
        }
    }
}
