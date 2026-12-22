package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.Locale;

import cz.maros.phonemodule.vision.Tsdf;

/**
 * Spojení panelu Vize se serverem MASt3R-SLAM na PC s GPU (pc-tools/mast3r/maros_mast3r_server.py).
 * Posílá snímky kamery (JPEG ze streamu, nejvýš ~8 za s, vždy nejnovější) s polohou kamery z panelu Vize; server je zarovná
 * do souřadnic MAROS. Zpět bere stav, polohu a husté mračno bodů (náhled) a při uložení celé mračno (PLY) a body klíčových snímků,
 * ze kterých se v telefonu postaví síť (TSDF + Surface Nets, Tsdf) jako u vlastního 3D modelu.
 */
public final class Mast3rLink {
    public volatile String url = "";
    public volatile boolean on;
    public volatile String status = "MASt3R-SLAM: nepřipojeno";
    public volatile float[] pts = new float[0];             // {x, y, z, rgb bity} × n, souřadnice MAROS (po zarovnání)
    public volatile boolean aligned;
    public volatile double[] pose;                          // {e, n, u, kurz} kamery z MASt3R-SLAM v MAROS
    public volatile long sent, failed;
    private volatile byte[] job; private volatile String jobQ;
    private Thread tx, rx; private volatile boolean alive = true;

    /** Nový snímek: JPEG a poloha kamery (c = střed {e, n, výška}, R = rotace kamera -> svět), nebo bez polohy. */
    public void offer(byte[] jpeg, long tMs, double[] c, double[] R) {
        if (!on || url.length() == 0) return;
        StringBuilder q = new StringBuilder("t=").append(tMs);
        if (c != null && R != null) {
            q.append("&c=").append(String.format(Locale.US, "%.4f,%.4f,%.4f", c[0], c[1], c[2])).append("&R=");
            for (int i = 0; i < 9; i++) q.append(i > 0 ? "," : "").append(String.format(Locale.US, "%.5f", R[i]));
        }
        jobQ = q.toString(); job = jpeg;
        start();
    }

    private synchronized void start() {
        if (tx != null) return;
        tx = new Thread("mast3r-tx") { public void run() {
            long last = 0;
            while (alive) {
                byte[] j = job; String q = jobQ;
                long now = System.currentTimeMillis();
                if (j == null || !on || now - last < 120) { nap(20); continue; }
                job = null; last = now;
                try { http("POST", "/frame?" + q, j, 4000); sent++; } catch (Exception e) { failed++; status = "MASt3R-SLAM: server " + url + " neodpovídá (" + e.getMessage() + ")"; nap(1000); }
            }
        } };
        rx = new Thread("mast3r-rx") { public void run() {
            int k = 0;
            while (alive) {
                nap(1000); if (!on || url.length() == 0) continue;
                try {
                    JSONObject s = new JSONObject(new String(http("GET", "/state", null, 4000), "UTF-8"));
                    aligned = s.optBoolean("aligned");
                    JSONObject p = s.optJSONObject("pose");
                    pose = p != null ? new double[] { p.optDouble("e"), p.optDouble("n"), p.optDouble("u"), p.optDouble("hdg") } : null;
                    status = String.format(Locale.US, "MASt3R-SLAM: %s, %.1f snímků/s, %d klíčových%s · odesláno %d", s.optString("mode"), s.optDouble("fps"), s.optInt("kfs"),
                        aligned ? String.format(Locale.US, ", zarovnáno (měřítko %.2f, chyba %.2f m)", s.optDouble("scale"), s.optDouble("fit_m")) : ", čeká na pohyb (zarovnání)", sent);
                    if (k++ % 2 == 0) {
                        JSONObject o = new JSONObject(new String(http("GET", "/points?max=8000", null, 8000), "UTF-8"));
                        JSONArray a = o.optJSONArray("pts");
                        if (a != null && o.optBoolean("aligned")) {
                            float[] f = new float[a.length()];
                            for (int i = 0; i + 3 < f.length; i += 4) { f[i] = (float) a.optDouble(i); f[i + 1] = (float) a.optDouble(i + 1); f[i + 2] = (float) a.optDouble(i + 2); f[i + 3] = Float.intBitsToFloat(a.optInt(i + 3) & 0xFFFFFF); }
                            pts = f;
                        }
                    }
                } catch (Exception e) { status = "MASt3R-SLAM: server " + url + " neodpovídá"; }
            }
        } };
        tx.setDaemon(true); rx.setDaemon(true); tx.start(); rx.start();
    }

    public void stop() { alive = false; }
    public void reset() { try { http("POST", "/reset", new byte[0], 3000); } catch (Exception ignored) { } pts = new float[0]; aligned = false; }

    /** Celé mračno ze serveru (PLY). */
    public byte[] ply() throws Exception { return http("GET", "/ply", null, 30000); }

    /** Síť z bodů klíčových snímků: každý bod jako měření od středu kamery do TSDF 3 cm, pak Surface Nets. */
    public Tsdf.Mesh mesh() throws Exception {
        JSONObject o = new JSONObject(new String(http("GET", "/keyframes?step=2", null, 60000), "UTF-8"));
        if (!o.optBoolean("aligned")) return null;
        Tsdf t = new Tsdf(0.03f, 40000);
        JSONArray k = o.optJSONArray("kfs");
        for (int i = 0; k != null && i < k.length(); i++) {
            JSONObject f = k.getJSONObject(i); JSONArray c = f.getJSONArray("c"), p = f.getJSONArray("pts"), col = f.getJSONArray("rgb");
            float cx = (float) c.getDouble(0), cy = (float) c.getDouble(1), cz = (float) c.getDouble(2);
            for (int j = 0; j + 2 < p.length() && j / 3 < col.length(); j += 3) {
                float x = (float) p.getDouble(j), y = (float) p.getDouble(j + 1), z = (float) p.getDouble(j + 2);
                double d = Math.sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy) + (z - cz) * (z - cz));
                if (d < 0.15 || d > 8) continue;
                t.integrate(cx, cy, cz, x, y, z, col.getInt(j / 3) & 0xFFFFFF, d < 2 ? 2 : 1);
            }
        }
        Tsdf.Mesh m = t.extract(2); m = Tsdf.dropSmall(m, 40); return Tsdf.smooth(m, 2);
    }

    private byte[] http(String method, String path, byte[] body, int timeout) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(url + path).openConnection();
        c.setConnectTimeout(3000); c.setReadTimeout(timeout); c.setRequestMethod(method);
        if (body != null) { c.setDoOutput(true); c.setRequestProperty("Content-Type", "image/jpeg"); c.setFixedLengthStreamingMode(body.length); OutputStream os = c.getOutputStream(); os.write(body); os.close(); }
        try {
            InputStream in = c.getInputStream(); ByteArrayOutputStream bo = new ByteArrayOutputStream(); byte[] b = new byte[16384]; int n;
            while ((n = in.read(b)) > 0) bo.write(b, 0, n);
            in.close(); return bo.toByteArray();
        } finally { c.disconnect(); }
    }
    private static void nap(long ms) { try { Thread.sleep(ms); } catch (InterruptedException ignored) { } }
}
