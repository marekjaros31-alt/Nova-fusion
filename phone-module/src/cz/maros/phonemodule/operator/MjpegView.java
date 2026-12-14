package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Matrix;
import android.graphics.Paint;
import android.os.SystemClock;
import android.view.View;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;

/** Displays an MJPEG stream (multipart/x-mixed-replace) from the remote module. */
public class MjpegView extends View {

    private final Object lock = new Object();
    private Bitmap frame;
    private Reader reader;
    private final Paint paint = new Paint(Paint.FILTER_BITMAP_FLAG);
    private final Matrix m = new Matrix();
    private volatile int rotation;
    private volatile boolean mirror;

    public volatile float fps;
    public volatile int frameW, frameH, frameBytes;
    public volatile long lastFrameAt;

    public MjpegView(Context c) {
        super(c);
        setBackgroundColor(Color.BLACK);
    }

    public void setRotation90(int deg) { rotation = ((deg % 360) + 360) % 360; postInvalidate(); }
    public int getRotation90() { return rotation; }
    public void setMirror(boolean m) { mirror = m; postInvalidate(); }
    public boolean getMirror() { return mirror; }

    public synchronized void start(String url) {
        stop();
        reader = new Reader(url);
        reader.start();
    }

    public synchronized void stop() {
        if (reader != null) reader.quit();
        reader = null;
        fps = 0;
    }

    @Override
    protected void onDraw(Canvas c) {
        synchronized (lock) {
            if (frame == null || frame.isRecycled()) return;
            int vw = getWidth(), vh = getHeight();
            float bw = frame.getWidth(), bh = frame.getHeight();
            boolean side = rotation == 90 || rotation == 270;
            float rw = side ? bh : bw, rh = side ? bw : bh;
            float s = Math.min(vw / rw, vh / rh);
            m.reset();
            m.postTranslate(-bw / 2, -bh / 2);
            if (mirror) m.postScale(-1, 1);
            m.postRotate(rotation);
            m.postScale(s, s);
            m.postTranslate(vw / 2f, vh / 2f);
            c.drawBitmap(frame, m, paint);
        }
    }

    private void setFrame(Bitmap b) {
        synchronized (lock) {
            Bitmap old = frame;
            frame = b;
            if (old != null && old != b) old.recycle();
        }
        postInvalidate();
    }

    private class Reader extends Thread {
        private final String url;
        private volatile boolean run = true;
        private volatile HttpURLConnection conn;

        Reader(String url) { super("mjpeg"); this.url = url; setDaemon(true); }

        void quit() {
            run = false;
            HttpURLConnection c = conn;
            if (c != null) {
                try { c.disconnect(); } catch (Throwable ignored) { }
            }
            interrupt();
        }

        public void run() {
            BitmapFactory.Options o = new BitmapFactory.Options();
            o.inPreferredConfig = Bitmap.Config.RGB_565;
            byte[] buf = new byte[256 * 1024];
            while (run) {
                try {
                    HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
                    conn = c;
                    c.setConnectTimeout(4000);
                    c.setReadTimeout(8000);
                    c.setUseCaches(false);
                    InputStream in = new BufferedInputStream(c.getInputStream(), 65536);
                    long t0 = SystemClock.uptimeMillis();
                    int n = 0;
                    while (run) {
                        int len = nextPart(in);
                        if (len < 0) break;
                        if (len > buf.length) buf = new byte[len + 65536];
                        readFully(in, buf, len);
                        Bitmap b = BitmapFactory.decodeByteArray(buf, 0, len, o);
                        if (b != null) {
                            frameW = b.getWidth();
                            frameH = b.getHeight();
                            frameBytes = len;
                            lastFrameAt = SystemClock.uptimeMillis();
                            setFrame(b);
                        }
                        n++;
                        long now = SystemClock.uptimeMillis();
                        if (now - t0 >= 1000) { fps = n * 1000f / (now - t0); n = 0; t0 = now; }
                    }
                    c.disconnect();
                } catch (Exception ignored) {
                }
                fps = 0;
                if (run) RemoteApi.sleepMs(1500);
            }
        }
    }

    /** Skips to the next part and returns its Content-Length (-1 = stream ended). */
    static int nextPart(InputStream in) throws IOException {
        int len = -1;
        boolean inHeaders = false;
        while (true) {
            String line = readLine(in);
            if (line == null) return -1;
            if (!inHeaders) {
                if (line.startsWith("--")) inHeaders = true;
                continue;
            }
            if (line.length() == 0) {
                if (len >= 0) return len;
                inHeaders = false; // part without length: not produced by MAROS
                continue;
            }
            int c = line.indexOf(':');
            if (c > 0 && line.substring(0, c).trim().equalsIgnoreCase("content-length")) {
                try { len = Integer.parseInt(line.substring(c + 1).trim()); } catch (NumberFormatException ignored) { }
            }
        }
    }

    static String readLine(InputStream in) throws IOException {
        ByteArrayOutputStream b = new ByteArrayOutputStream(64);
        int c;
        while ((c = in.read()) != -1) {
            if (c == '\n') break;
            if (c != '\r') b.write(c);
            if (b.size() > 4096) break;
        }
        if (c == -1 && b.size() == 0) return null;
        return b.toString("ISO-8859-1");
    }

    static void readFully(InputStream in, byte[] buf, int len) throws IOException {
        int off = 0;
        while (off < len) {
            int n = in.read(buf, off, len - off);
            if (n < 0) throw new IOException("eof");
            off += n;
        }
    }
}
