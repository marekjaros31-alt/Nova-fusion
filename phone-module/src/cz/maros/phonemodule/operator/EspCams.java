package cz.maros.phonemodule.operator;

import android.content.Context;
import android.content.SharedPreferences;
import android.net.wifi.WifiManager;

import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.URL;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Kamery ESP32-CAM (firmware esp32-cam.yaml, az tri kusy): hleda je v podsiti telefonu (a v 10.0.0.x) na portu 8081
 * (jeden JPEG snimek), obraz je MJPEG na portu 8080. Nalezene IP pamatuje v nastaveni ("espcams"), aby byly v seznamu hned.
 * Poradi = podle IP (stejne jako kokpit, CAM 1/2/3).
 */
public final class EspCams {
    public static final int SNAP_PORT = 8081, STREAM_PORT = 8080, MAX = 3;

    public interface Done { void found(List<String> ips); }

    private EspCams() { }

    public static String streamUrl(String ip) { return "http://" + ip + ":" + STREAM_PORT + "/"; }
    public static String snapUrl(String ip) { return "http://" + ip + ":" + SNAP_PORT + "/"; }

    /** Naposledy nalezene kamery (IP), nejvys 3. */
    public static List<String> known(Context c) {
        List<String> l = new ArrayList<String>();
        String s = prefs(c).getString("espcams", "");
        for (String ip : s.split(",")) if (ip.trim().length() > 0 && l.size() < MAX) l.add(ip.trim());
        return l;
    }

    static SharedPreferences prefs(Context c) { return c.getSharedPreferences("maros_operator", Context.MODE_PRIVATE); }

    /** Popisky "ESP32-CAM 1 (10.0.0.51)". */
    public static String label(int i, String ip) { return "ESP32-CAM " + (i + 1) + " (" + ip + ")"; }

    /** Prohleda podsit na pozadi (asi 3 s) a vysledek vrati ve vlakne prohledavani. */
    public static void scan(final Context ctx, final Done done) {
        final Context app = ctx.getApplicationContext();
        new Thread(new Runnable() { public void run() {
            List<String> nets = new ArrayList<String>();
            try {
                WifiManager wm = (WifiManager) app.getSystemService(Context.WIFI_SERVICE);
                int ip = wm != null && wm.getConnectionInfo() != null ? wm.getConnectionInfo().getIpAddress() : 0;
                if (ip != 0) nets.add((ip & 0xff) + "." + ((ip >> 8) & 0xff) + "." + ((ip >> 16) & 0xff));
            } catch (Throwable ignored) { }
            if (!nets.contains("10.0.0")) nets.add("10.0.0");
            final List<String> open = Collections.synchronizedList(new ArrayList<String>());
            for (final String net : nets) {
                List<Thread> ts = new ArrayList<Thread>();
                for (int b = 0; b < 8; b++) {
                    final int part = b;
                    Thread t = new Thread(new Runnable() { public void run() {
                        for (int i = 1 + part; i <= 254; i += 8) {
                            String host = net + "." + i;
                            Socket s = new Socket();
                            try { s.connect(new InetSocketAddress(host, SNAP_PORT), 250); open.add(host); }
                            catch (Exception ignored) { }
                            finally { try { s.close(); } catch (Exception ignored) { } }
                        }
                    } });
                    t.start(); ts.add(t);
                }
                for (Thread t : ts) { try { t.join(); } catch (InterruptedException ignored) { } }
            }
            List<String> cams = new ArrayList<String>();
            List<String> cand = new ArrayList<String>(open);
            Collections.sort(cand, new java.util.Comparator<String>() { public int compare(String a, String b) { return ipKey(a) < ipKey(b) ? -1 : (ipKey(a) > ipKey(b) ? 1 : 0); } });
            for (String h : cand) { if (cams.size() >= MAX) break; if (!cams.contains(h) && isJpeg(snapUrl(h))) cams.add(h); }
            StringBuilder sb = new StringBuilder();
            for (String h : cams) { if (sb.length() > 0) sb.append(','); sb.append(h); }
            if (cams.size() > 0) prefs(app).edit().putString("espcams", sb.toString()).commit();
            done.found(cams);
        } }, "espcams").start();
    }

    static long ipKey(String ip) {
        long k = 0;
        for (String p : ip.split("\\.")) { try { k = k * 256 + Integer.parseInt(p); } catch (NumberFormatException e) { k = k * 256; } }
        return k;
    }

    /** Odpovi adresa obrazkem JPEG (FF D8)? */
    static boolean isJpeg(String url) {
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) new URL(url).openConnection();
            c.setConnectTimeout(1500); c.setReadTimeout(2500);
            if (c.getResponseCode() != 200) return false;
            InputStream in = c.getInputStream();
            int a = in.read(), b = in.read();
            return a == 0xFF && b == 0xD8;
        } catch (Exception e) {
            return false;
        } finally {
            if (c != null) c.disconnect();
        }
    }
}
