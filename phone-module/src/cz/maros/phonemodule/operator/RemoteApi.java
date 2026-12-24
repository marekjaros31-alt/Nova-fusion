package cz.maros.phonemodule.operator;

import android.os.Handler;

import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.net.URLEncoder;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** HTTP client for a remote MAROS module (commands + live event stream). */
public class RemoteApi {

    public interface Result {
        void done(JSONObject o, String error);
    }

    public interface EventListener {
        void onEvent(JSONObject o);
        void onLink(boolean up);
    }

    private final Handler main;
    private volatile String base = "";
    private final ExecutorService cmd = Executors.newSingleThreadExecutor();
    private final java.util.concurrent.ExecutorService probe = java.util.concurrent.Executors.newFixedThreadPool(4);
    private final ExecutorService driveEx = Executors.newSingleThreadExecutor();
    private volatile boolean driveBusy;
    private EventThread events;

    public RemoteApi(Handler main) { this.main = main; }

    public void setBase(String b) { base = b; }
    public String getBase() { return base; }

    // ------------------------------------------------------------ commands

    public void post(final String path, final Map<String, String> params, final Result cb) {
        final String b = base;
        if (b.length() == 0) return;
        cmd.execute(new Runnable() {
            public void run() {
                JSONObject o = null;
                String err = null;
                try { o = request(b + path + query(params), "POST", 30000); }
                catch (Exception e) { err = e.getMessage(); }
                deliver(cb, o, err);
            }
        });
    }

    /** Rychly povel rizeni (vlastni vlakno jako drive, kratky timeout): zaseknuta sit nezdrzi dalsi povely. */
    public void postFast(final String path, final Map<String, String> params, final int timeoutMs, final Result cb) {
        final String b = base;
        if (b.length() == 0) return;
        driveEx.execute(new Runnable() {
            public void run() {
                JSONObject o = null; String err = null;
                try { o = request(b + path + query(params), "POST", timeoutMs); } catch (Exception e) { err = e.getMessage(); }
                deliver(cb, o, err);
            }
        });
    }

    public void get(final String path, final Result cb) {
        final String b = base;
        if (b.length() == 0) return;
        cmd.execute(new Runnable() {
            public void run() {
                JSONObject o = null;
                String err = null;
                try { o = request(b + path, "GET", 8000); }
                catch (Exception e) { err = e.getMessage(); }
                deliver(cb, o, err);
            }
        });
    }

    public interface Bytes { void done(byte[] b, String err); }
    /** GET binárních dat (soubor z modulu, např. mračno PLY). */
    public void getBytes(final String path, final Bytes cb) {
        final String b = base;
        if (b.length() == 0) return;
        cmd.execute(new Runnable() {
            public void run() {
                byte[] out = null; String err = null; HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL(b + path).openConnection(); c.setConnectTimeout(5000); c.setReadTimeout(60000);
                    if (c.getResponseCode() != 200) throw new Exception("HTTP " + c.getResponseCode());
                    java.io.InputStream in = c.getInputStream(); java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream(); byte[] buf = new byte[65536];
                    try { for (int r; (r = in.read(buf)) > 0; ) bo.write(buf, 0, r); } finally { in.close(); }
                    out = bo.toByteArray();
                } catch (Exception e) { err = e.getMessage(); } finally { if (c != null) c.disconnect(); }
                final byte[] o2 = out; final String e2 = err;
                main.post(new Runnable() { public void run() { cb.done(o2, e2); } });
            }
        });
    }

    /** POST na jiny modul (ne aktualni), napr. poloha operatora do vsech modulu. */
    public void postTo(final String b, final String path, final Map<String, String> params) {
        if (b == null || b.length() == 0) return;
        cmd.execute(new Runnable() {
            public void run() { try { request(b + path + query(params), "POST", 4000); } catch (Exception ignored) { } }
        });
    }

    /** POST na zadany modul s odpovedi. */
    public void postTo(final String b, final String path, final Map<String, String> params, final Result cb) {
        if (b == null || b.length() == 0) return;
        cmd.execute(new Runnable() {
            public void run() {
                JSONObject o = null; String err = null;
                try { o = request(b + path + query(params), "POST", 4000); } catch (Exception e) { err = e.getMessage(); }
                deliver(cb, o, err);
            }
        });
    }

    /** GET na libovolny modul s kratkym limitem (stav v seznamu modulu). */
    public void getFrom(final String b, final String path, final int timeoutMs, final Result cb) {
        probe.execute(new Runnable() {
            public void run() {
                JSONObject o = null;
                String err = null;
                try { o = request(b + path, "GET", timeoutMs); }
                catch (Exception e) { err = e.getMessage(); }
                deliver(cb, o, err);
            }
        });
    }

    /** Okamzite STOP na zadany modul (pred prepnutim na jiny). */
    public void stopDrive(final String b) {
        if (b == null || b.length() == 0) return;
        driveEx.execute(new Runnable() {
            public void run() { try { request(b + "/api/drive?x=0&y=0", "POST", 1500); } catch (Exception ignored) { } }
        });
    }

    /** Drive command: dropped if the previous one is still in flight (keeps latency low). */
    public void drive(final float x, final float y) {
        final String b = base;
        if (b.length() == 0 || driveBusy) return;
        driveBusy = true;
        driveEx.execute(new Runnable() {
            public void run() {
                try {
                    request(b + "/api/drive?x=" + r2(x) + "&y=" + r2(y), "POST", 700);   // zaseknuty pozadavek uvolnit rychle (dalsi jde za 100 ms)
                } catch (Exception ignored) {
                } finally {
                    driveBusy = false;
                }
            }
        });
    }

    static String r2(float v) { return String.valueOf(Math.round(v * 100) / 100.0); }

    private void deliver(final Result cb, final JSONObject o, final String err) {
        if (cb == null) return;
        main.post(new Runnable() { public void run() { cb.done(o, err); } });
    }

    static String query(Map<String, String> p) {
        if (p == null || p.isEmpty()) return "";
        StringBuilder b = new StringBuilder("?");
        try {
            for (Map.Entry<String, String> e : p.entrySet()) {
                if (b.length() > 1) b.append('&');
                b.append(URLEncoder.encode(e.getKey(), "UTF-8")).append('=')
                        .append(URLEncoder.encode(e.getValue(), "UTF-8"));
            }
        } catch (IOException ignored) { }
        return b.toString();
    }

    /** Vzdaleny modul chce heslo (ZeroTier / VPN): aktivita se zepta a prihlasi (cookie). */
    public interface AuthListener { void needLogin(String base, String msg); }
    public static volatile AuthListener auth;

    static String baseOf(String url) {
        int i = url.indexOf("://");
        int j = i < 0 ? -1 : url.indexOf('/', i + 3);
        return j < 0 ? url : url.substring(0, j);
    }

    /** Prihlaseni heslem (modul nastavi cookie maros_key; CookieManager ji pak posila se vsemi pozadavky). */
    public static void login(String base, String pw) throws Exception {
        request(base + "/api/login?key=" + java.net.URLEncoder.encode(pw, "UTF-8"), "GET", 5000);
    }

    static JSONObject request(String url, String method, int timeout) throws Exception { return request(url, method, timeout, null); }

    /** POST s telem JSON (napr. trasa do modulu). */
    public void postJson(final String path, final String json, final Result cb) {
        final String b = base;
        if (b.length() == 0) { deliver(cb, null, "modul není připojen"); return; }
        cmd.execute(new Runnable() {
            public void run() {
                JSONObject o = null;
                String err = null;
                try { o = request(b + path, "POST", 15000, json.getBytes("UTF-8")); }
                catch (Exception e) { err = e.getMessage(); }
                deliver(cb, o, err);
            }
        });
    }

    static JSONObject request(String url, String method, int timeout, byte[] reqBody) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
        try {
            c.setConnectTimeout(4000);
            c.setReadTimeout(timeout);
            c.setUseCaches(false);
            c.setRequestMethod(method);
            if ("POST".equals(method)) {
                c.setDoOutput(true);
                c.setFixedLengthStreamingMode(reqBody == null ? 0 : reqBody.length);
                if (reqBody != null) c.setRequestProperty("Content-Type", "application/json; charset=utf-8");
                OutputStream o = c.getOutputStream();
                if (reqBody != null) o.write(reqBody);
                o.close();
            }
            int code = c.getResponseCode();
            InputStream in = code >= 400 ? c.getErrorStream() : c.getInputStream();
            String body = in == null ? "" : readAll(in);
            JSONObject j = body.length() > 0 && body.charAt(0) == '{' ? new JSONObject(body) : new JSONObject();
            if ((code == 401 || (code == 403 && body.contains("Vzdálen"))) && auth != null && !url.contains("/api/login")) {
                auth.needLogin(baseOf(url), code == 401 ? "" : body.replaceAll("<[^>]+>", " ").trim());
            }
            if (code == 401) throw new IOException("vzdálený přístup: potřeba heslo");
            if (code >= 400 || !j.optBoolean("ok", true)) {
                throw new IOException(j.optString("error", "HTTP " + code));
            }
            return j;
        } finally {
            c.disconnect();
        }
    }

    static String readAll(InputStream in) throws IOException {
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        byte[] buf = new byte[8192];
        int n;
        try {
            while ((n = in.read(buf)) > 0) b.write(buf, 0, n);
        } finally {
            in.close();
        }
        return b.toString("UTF-8");
    }

    // ------------------------------------------------------------ live events (SSE)

    public synchronized void startEvents(EventListener l) {
        stopEvents();
        events = new EventThread(l);
        events.start();
    }

    public synchronized void stopEvents() {
        if (events != null) events.quit();
        events = null;
    }

    private class EventThread extends Thread {
        private final EventListener l;
        private volatile boolean run = true;
        private volatile HttpURLConnection conn;

        EventThread(EventListener l) { super("maros-events"); this.l = l; setDaemon(true); }

        void quit() {
            run = false;
            HttpURLConnection c = conn;
            if (c != null) {
                try { c.disconnect(); } catch (Throwable ignored) { }
            }
            interrupt();
        }

        public void run() {
            boolean up = false;
            while (run) {
                String b = base;
                if (b.length() == 0) { sleepMs(500); continue; }
                try {
                    HttpURLConnection c = (HttpURLConnection) new URL(b + "/api/events").openConnection();
                    conn = c;
                    c.setConnectTimeout(4000);
                    c.setReadTimeout(5000);
                    c.setUseCaches(false);
                    BufferedReader r = new BufferedReader(new InputStreamReader(c.getInputStream(), "UTF-8"), 8192);
                    String line;
                    while (run && (line = r.readLine()) != null) {
                        if (!line.startsWith("data: ")) continue;
                        final JSONObject o;
                        try { o = new JSONObject(line.substring(6)); } catch (Exception e) { continue; }
                        if (!up) { up = true; link(true); }
                        main.post(new Runnable() { public void run() { l.onEvent(o); } });
                        if (!b.equals(base)) break; // device switched
                    }
                    c.disconnect();
                } catch (Exception ignored) {
                }
                if (up) { up = false; link(false); }
                if (run) sleepMs(1500);
            }
        }

        private void link(final boolean u) {
            main.post(new Runnable() { public void run() { l.onLink(u); } });
        }
    }

    static void sleepMs(long ms) {
        try { Thread.sleep(ms); } catch (InterruptedException ignored) { }
    }

    public void shutdown() {
        stopEvents();
        cmd.shutdownNow();
        driveEx.shutdownNow();
    }
}
