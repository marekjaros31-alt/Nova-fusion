package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Handler;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.util.concurrent.LinkedBlockingQueue;

/**
 * UDP 4220 k radiovym uzlum MAROS (RTK base station, Sensor Hub Drone): fronta odchozich povelu, prijem odpovedi do UI vlakna.
 * Kazdy povel nese "now" (cas telefonu) - uzel si podle nej nastavi hodiny (MeshCore casova razitka, logger).
 * Pomocne prvky UI spolecne pro panely Komunikace / ELRS / Komunikacni centrum / Logger.
 */
public final class RadioNet {
    public static final int PORT = 4220;
    public interface Listener { void onMsg(String ip, JSONObject o); }

    private final Handler h; private final Listener l;
    private volatile boolean run; private DatagramSocket sock;
    private final LinkedBlockingQueue<String[]> out = new LinkedBlockingQueue<String[]>();
    public volatile String error;

    public RadioNet(Handler h, Listener l) { this.h = h; this.l = l; }

    public void start() {
        if (run) return;
        run = true;
        new Thread(new Runnable() { public void run() {
            try {
                sock = new DatagramSocket(); sock.setBroadcast(true); sock.setSoTimeout(200);
                byte[] buf = new byte[4096];
                while (run) {
                    String[] o = out.poll();
                    while (o != null) { byte[] m = o[1].getBytes("UTF-8"); sock.send(new DatagramPacket(m, m.length, InetAddress.getByName(o[0]), PORT)); o = out.poll(); }
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length); sock.receive(p);
                        final String ip = p.getAddress().getHostAddress(); final String s = new String(p.getData(), 0, p.getLength(), "UTF-8");
                        final JSONObject j; try { j = new JSONObject(s); } catch (Exception e) { continue; }
                        h.post(new Runnable() { public void run() { l.onMsg(ip, j); } });
                    } catch (java.net.SocketTimeoutException ignored) { }
                }
            } catch (Exception e) { error = String.valueOf(e.getMessage()); }
            finally { if (sock != null) sock.close(); }
        } }, "radio-udp").start();
    }
    public void stop() { run = false; }

    /** Povel radiu: {"cmd":"radio","op":op, ...}. ip null = vsem (broadcast). */
    public void send(String ip, String op, JSONObject extra) {
        try {
            JSONObject o = extra != null ? new JSONObject(extra.toString()) : new JSONObject();
            o.put("cmd", "radio").put("op", op).put("now", System.currentTimeMillis() / 1000L);
            out.offer(new String[] { ip == null ? "255.255.255.255" : ip, o.toString() });
        } catch (Exception ignored) { }
    }
    public void send(String ip, String op) { send(ip, op, null); }
    public static JSONObject slot(int s) { JSONObject o = new JSONObject(); try { o.put("slot", s); } catch (Exception ignored) { } return o; }

    // ------------------------------------------------------------ UI
    public static Button btn(Activity a, String t, int bg, final Runnable r) {
        Button b = new Button(a); b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(12); b.setBackgroundColor(bg); b.setPadding(6, 0, 6, 0);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    public static TextView tv(Activity a, String s, int col, int sz, boolean bold) {
        TextView t = new TextView(a); t.setText(s); t.setTextColor(col); t.setTextSize(sz); if (bold) t.setTypeface(Typeface.DEFAULT_BOLD);
        t.setPadding(0, (int) (2 * a.getResources().getDisplayMetrics().density), 0, 0); return t;
    }
    /** Horni lista: titulek + tlacitka (vraci lištu pro pridani dalsich tlacitek). */
    public static LinearLayout bar(Activity a, String title) {
        float d = a.getResources().getDisplayMetrics().density;
        LinearLayout bar = new LinearLayout(a); bar.setGravity(android.view.Gravity.CENTER_VERTICAL); bar.setBackgroundColor(0xFF1B242C); bar.setMinimumHeight((int) (48 * d));
        TextView t = new TextView(a); t.setText("  " + title); t.setTextColor(Color.WHITE); t.setTextSize(16); t.setTypeface(Typeface.DEFAULT_BOLD);
        bar.addView(t, new LinearLayout.LayoutParams(0, -2, 1));
        return bar;
    }
    public static LinearLayout.LayoutParams wl(Activity a) { float d = a.getResources().getDisplayMetrics().density; LinearLayout.LayoutParams p = new LinearLayout.LayoutParams(0, -1, 1); p.setMargins((int) (2 * d), (int) (3 * d), (int) (2 * d), 0); return p; }
    public static LinearLayout.LayoutParams fixed(Activity a, int dpW) { float d = a.getResources().getDisplayMetrics().density; return new LinearLayout.LayoutParams((int) (dpW * d), (int) (46 * d)); }
    public static String age(long s) { if (s < 0) return "?"; if (s < 90) return s + " s"; if (s < 5400) return (s / 60) + " min"; if (s < 172800) return (s / 3600) + " h"; return (s / 86400) + " d"; }
}
