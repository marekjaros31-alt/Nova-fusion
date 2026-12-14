package cz.maros.phonemodule.http;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.io.UnsupportedEncodingException;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.URLDecoder;
import java.util.HashMap;
import java.util.Map;

/**
 * Small HTTP/1.1 server (one thread per connection, Connection: close).
 * Pure Java so it can be tested on a desktop JVM. Only LAN / private
 * addresses are accepted.
 */
public class HttpServer implements Runnable {

    public interface Handler {
        void handle(Request req, Response res) throws IOException;
    }

    public static final int MAX_CONNECTIONS = 32;

    private final int port;
    private final Handler handler;
    private volatile ServerSocket server;
    private volatile boolean running;
    private Thread thread;
    private int active;
    private final Object activeLock = new Object();
    private volatile boolean lanOnly = true;

    public HttpServer(int port, Handler handler) {
        this.port = port;
        this.handler = handler;
    }

    public void setLanOnly(boolean lanOnly) { this.lanOnly = lanOnly; }

    public int getPort() { return port; }

    public int getActiveConnections() {
        synchronized (activeLock) { return active; }
    }

    public synchronized void start() throws IOException {
        if (running) return;
        ServerSocket s = new ServerSocket();
        s.setReuseAddress(true);
        s.bind(new InetSocketAddress(port), 50);
        server = s;
        running = true;
        thread = new Thread(this, "http-accept");
        thread.start();
    }

    public synchronized void stop() {
        running = false;
        try { if (server != null) server.close(); } catch (IOException ignored) { }
        server = null;
    }

    public void run() {
        while (running) {
            final Socket sock;
            try {
                sock = server.accept();
            } catch (IOException e) {
                if (!running) break;
                sleep(200);
                continue;
            }
            boolean ok;
            synchronized (activeLock) {
                ok = active < MAX_CONNECTIONS;
                if (ok) active++;
            }
            if (!ok) { closeQuietly(sock); continue; }
            Thread t = new Thread(new Runnable() {
                public void run() {
                    try { serve(sock); }
                    finally {
                        closeQuietly(sock);
                        synchronized (activeLock) { active--; }
                    }
                }
            }, "http-conn");
            t.setDaemon(true);
            t.start();
        }
    }

    private void serve(Socket sock) {
        try {
            InetAddress ra = sock.getInetAddress();
            sock.setSoTimeout(20000);
            sock.setTcpNoDelay(true);
            InputStream in = new BufferedInputStream(sock.getInputStream(), 16384);
            OutputStream out = new BufferedOutputStream(sock.getOutputStream(), 32768);
            Response res = new Response(out);
            if (lanOnly && !isPrivate(ra)) {
                res.sendText(403, "LAN only");
                return;
            }
            Request req = parse(in, ra);
            if (req == null) return;
            res.headOnly = "HEAD".equals(req.method);
            try {
                handler.handle(req, res);
            } catch (IOException e) {
                throw e;
            } catch (Throwable e) {
                if (!res.isCommitted()) res.sendText(500, "Error: " + e);
            }
            res.finish();
        } catch (IOException ignored) {
            // client went away
        }
    }

    // ------------------------------------------------------------ parsing

    static Request parse(InputStream in, InetAddress remote) throws IOException {
        String line = readLine(in);
        if (line == null || line.length() == 0) return null;
        String[] parts = line.split(" ");
        if (parts.length < 2) return null;
        Request r = new Request();
        r.method = parts[0].toUpperCase();
        r.remote = remote;
        String target = parts[1];
        int q = target.indexOf('?');
        String rawPath = q >= 0 ? target.substring(0, q) : target;
        r.path = decode(rawPath, false);
        if (q >= 0) parseQuery(target.substring(q + 1), r.query);
        int headerBytes = 0;
        while (true) {
            String h = readLine(in);
            if (h == null) return null;
            if (h.length() == 0) break;
            headerBytes += h.length();
            if (headerBytes > 32768) return null;
            int c = h.indexOf(':');
            if (c > 0) r.headers.put(h.substring(0, c).trim().toLowerCase(), h.substring(c + 1).trim());
        }
        String cl = r.headers.get("content-length");
        long len = 0;
        if (cl != null) {
            try { len = Long.parseLong(cl); } catch (NumberFormatException e) { len = 0; }
        }
        r.contentLength = len;
        r.body = new LimitedInputStream(in, len);
        return r;
    }

    static String readLine(InputStream in) throws IOException {
        ByteArrayOutputStream b = new ByteArrayOutputStream(128);
        int c;
        while ((c = in.read()) != -1) {
            if (c == '\n') break;
            if (c != '\r') b.write(c);
            if (b.size() > 16384) throw new IOException("line too long");
        }
        if (c == -1 && b.size() == 0) return null;
        return b.toString("UTF-8");
    }

    public static void parseQuery(String qs, Map<String, String> into) {
        if (qs == null || qs.length() == 0) return;
        String[] pairs = qs.split("&");
        for (String p : pairs) {
            if (p.length() == 0) continue;
            int e = p.indexOf('=');
            String k = e >= 0 ? p.substring(0, e) : p;
            String v = e >= 0 ? p.substring(e + 1) : "";
            into.put(decode(k, true), decode(v, true));
        }
    }

    static String decode(String s, boolean plusIsSpace) {
        try {
            if (!plusIsSpace) s = s.replace("+", "%2B");
            return URLDecoder.decode(s, "UTF-8");
        } catch (UnsupportedEncodingException e) {
            return s;
        } catch (IllegalArgumentException e) {
            return s;
        }
    }

    public static boolean isPrivate(InetAddress a) {
        if (a == null) return false;
        if (a.isLoopbackAddress() || a.isSiteLocalAddress() || a.isLinkLocalAddress()) return true;
        byte[] b = a.getAddress();
        if (b.length == 4) {
            int b0 = b[0] & 0xff, b1 = b[1] & 0xff;
            if (b0 == 100 && b1 >= 64 && b1 <= 127) return true; // CGNAT / hotspot ranges
        }
        if (b.length == 16 && (b[0] & 0xfe) == 0xfc) return true; // IPv6 ULA
        return false;
    }

    static void closeQuietly(Socket s) {
        try { s.close(); } catch (IOException ignored) { }
    }

    static void sleep(long ms) {
        try { Thread.sleep(ms); } catch (InterruptedException ignored) { }
    }

    // ------------------------------------------------------------ request

    public static class Request {
        public String method;
        public String path;
        public InetAddress remote;
        public final Map<String, String> query = new HashMap<String, String>();
        public final Map<String, String> headers = new HashMap<String, String>();
        public long contentLength;
        public InputStream body;

        public String q(String key, String def) {
            String v = query.get(key);
            return v == null ? def : v;
        }

        public int qi(String key, int def) {
            String v = query.get(key);
            if (v == null) return def;
            try { return Integer.parseInt(v.trim()); } catch (NumberFormatException e) { return def; }
        }

        public float qf(String key, float def) {
            String v = query.get(key);
            if (v == null) return def;
            try { return Float.parseFloat(v.trim()); } catch (NumberFormatException e) { return def; }
        }

        public boolean qb(String key) {
            String v = query.get(key);
            return v != null && (v.equals("1") || v.equalsIgnoreCase("true") || v.equalsIgnoreCase("on"));
        }

        public String readBodyString(int max) throws IOException {
            ByteArrayOutputStream b = new ByteArrayOutputStream();
            byte[] buf = new byte[4096];
            int n;
            while ((n = body.read(buf)) > 0) {
                b.write(buf, 0, n);
                if (b.size() > max) throw new IOException("body too large");
            }
            return b.toString("UTF-8");
        }
    }

    // ------------------------------------------------------------ response

    public static class Response {
        private final OutputStream out;
        private boolean committed;
        boolean headOnly;

        Response(OutputStream out) { this.out = out; }

        /** Doplnkova hlavicka pro kazdou odpoved (napr. Set-Cookie po prihlaseni). */
        public String extraHeader;

        public boolean isCommitted() { return committed; }

        public OutputStream stream() { return out; }

        /** length < 0 = unknown (body ends when the connection closes). */
        public void head(int code, String type, long length, Map<String, String> extra) throws IOException {
            if (committed) return;
            committed = true;
            StringBuilder sb = new StringBuilder(256);
            sb.append("HTTP/1.1 ").append(code).append(' ').append(reason(code)).append("\r\n");
            if (type != null) sb.append("Content-Type: ").append(type).append("\r\n");
            if (length >= 0) sb.append("Content-Length: ").append(length).append("\r\n");
            sb.append("Connection: close\r\n");
            sb.append("Access-Control-Allow-Origin: *\r\n");
            sb.append("Server: MAROS-Phone\r\n");
            if (extraHeader != null) sb.append(extraHeader).append("\r\n");
            if (extra != null) {
                for (Map.Entry<String, String> e : extra.entrySet()) {
                    sb.append(e.getKey()).append(": ").append(e.getValue()).append("\r\n");
                }
            }
            sb.append("\r\n");
            out.write(sb.toString().getBytes("UTF-8"));
        }

        public void send(int code, String type, byte[] body, Map<String, String> extra) throws IOException {
            head(code, type, body.length, extra);
            if (!headOnly) out.write(body);
            out.flush();
        }

        public void send(int code, String type, byte[] body) throws IOException {
            send(code, type, body, null);
        }

        public void sendText(int code, String text) throws IOException {
            send(code, "text/plain; charset=utf-8", text.getBytes("UTF-8"));
        }

        public void sendJson(String json) throws IOException {
            Map<String, String> h = new HashMap<String, String>();
            h.put("Cache-Control", "no-store");
            send(200, "application/json; charset=utf-8", json.getBytes("UTF-8"), h);
        }

        public void sendError(int code, String msg) throws IOException {
            String j = "{\"ok\":false,\"error\":\"" + jsonEscape(msg) + "\"}";
            send(code, "application/json; charset=utf-8", j.getBytes("UTF-8"));
        }

        void finish() throws IOException {
            if (!committed) sendText(204, "");
            out.flush();
        }
    }

    public static String jsonEscape(String s) {
        if (s == null) return "";
        StringBuilder b = new StringBuilder(s.length() + 8);
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case '"': b.append("\\\""); break;
                case '\\': b.append("\\\\"); break;
                case '\n': b.append("\\n"); break;
                case '\r': b.append("\\r"); break;
                case '\t': b.append("\\t"); break;
                default:
                    if (c < 0x20) b.append(String.format("\\u%04x", (int) c));
                    else b.append(c);
            }
        }
        return b.toString();
    }

    static String reason(int code) {
        switch (code) {
            case 200: return "OK";
            case 204: return "No Content";
            case 206: return "Partial Content";
            case 400: return "Bad Request";
            case 403: return "Forbidden";
            case 404: return "Not Found";
            case 405: return "Method Not Allowed";
            case 409: return "Conflict";
            case 416: return "Range Not Satisfiable";
            case 500: return "Internal Server Error";
            case 503: return "Service Unavailable";
            default: return "Status";
        }
    }

    /** Body stream limited to Content-Length. */
    static class LimitedInputStream extends InputStream {
        private final InputStream in;
        private long left;
        LimitedInputStream(InputStream in, long len) { this.in = in; this.left = len; }
        public int read() throws IOException {
            if (left <= 0) return -1;
            int c = in.read();
            if (c >= 0) left--;
            return c;
        }
        public int read(byte[] b, int off, int len) throws IOException {
            if (left <= 0) return -1;
            if (len > left) len = (int) left;
            int n = in.read(b, off, len);
            if (n > 0) left -= n;
            return n;
        }
    }
}
