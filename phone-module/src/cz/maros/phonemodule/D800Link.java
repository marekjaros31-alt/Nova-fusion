package cz.maros.phonemodule;

import android.os.SystemClock;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;

/**
 * Prijem bezztratoveho streamu D800 (LDROBOT STL-27L) z ESP mostu po WiFi (d800_wifi.h, zaznam "MD8" na UDP 4215).
 * Na rozdil od {@link LidarLink} (360 binu po 1 deg, puvodni Xiaomi LDS) se tu nic nebinuje: kazdy LD paket nese
 * 12 bodu s presnymi uhly (0,01 deg) a ty se skladaji do plne otacky (~2160 bodu) pro novy ROS2 SLAM ({@link D800Slam}).
 * Otacka se uzavira pri pretoceni uhlu pres 0. Ztrata UDP paketu se pozna z nespojite sekvence (seq).
 */
public class D800Link implements Runnable {
    public static final int PORT = 4215;
    static final int HDR = 10, LD = 47, REC = HDR + LD, PTS = 12, MAXPTS = 4096;   // horni mez bodu na otacku

    /** Hotova otacka: plne rozliseni, uhel [deg] po smeru hodin od predku, vzdalenost [m]. */
    public static final class Cloud {
        public final float[] ang = new float[MAXPTS];   // deg, 0 = vpred, po smeru hodin
        public final float[] dist = new float[MAXPTS];  // m
        public int n = 0;                                // pocet platnych bodu
        public long tEndMs = 0;                          // cas mostu na konci otacky (dewarp)
        public float rpm = 0;
        public long counter = 0;                         // roste s kazdou otackou
    }

    /** CRC8 LD (polynom 0x4D, MSB napred) - stejne jako ld_lidar.h. */
    static int crc8(byte[] d, int off, int n) {
        int c = 0;
        for (int i = 0; i < n; i++) {
            c ^= d[off + i] & 0xFF;
            for (int b = 0; b < 8; b++) c = ((c & 0x80) != 0) ? ((c << 1) ^ 0x4D) & 0xFF : (c << 1) & 0xFF;
        }
        return c & 0xFF;
    }

    static int u16(byte[] d, int o) { return (d[o] & 0xFF) | ((d[o + 1] & 0xFF) << 8); }

    /** Rozbor zaznamu MD8; vraci false u cizich / poskozenych dat (vcetne CRC LD). meta: {seq, tMs}. */
    static boolean decode(byte[] d, int n, int[] meta, float[] a0a1speed, int[] dist, int[] q) {
        if (n != REC || d[0] != 'M' || d[1] != 'D' || d[2] != '8' || d[3] != 1) return false;
        int ld = HDR;
        if ((d[ld] & 0xFF) != 0x54 || (d[ld + 1] & 0xFF) != 0x2C) return false;
        if (crc8(d, ld, LD - 1) != (d[ld + LD - 1] & 0xFF)) return false;
        meta[0] = u16(d, 4);                                            // seq
        meta[1] = (d[6] & 0xFF) | ((d[7] & 0xFF) << 8) | ((d[8] & 0xFF) << 16) | ((d[9] & 0xFF) << 24);   // tMs
        a0a1speed[2] = u16(d, ld + 2);                                  // deg/s
        a0a1speed[0] = u16(d, ld + 4) * 0.01f;                          // a0 deg
        a0a1speed[1] = u16(d, ld + 42) * 0.01f;                         // a1 deg
        for (int i = 0; i < PTS; i++) { int p = ld + 6 + 3 * i; dist[i] = u16(d, p); q[i] = d[p + 2] & 0xFF; }
        return true;
    }

    static float angleAt(float a0, float a1, int i) {
        float span = a1 - a0; if (span < 0) span += 360f;
        float a = a0 + span * i / (PTS - 1);
        while (a >= 360f) a -= 360f;
        while (a < 0f) a += 360f;
        return a;
    }

    /**
     * Skladac otacky z LD paketu (ciste Java, host test). feed() vrati true, kdyz se uzavrela otacka (pak je v out).
     * Uzavreni: uhel pretoci pres 0 (klesne o vic nez 180 deg). Ztrata paketu (skok seq) otacku zahodi a zacne novou.
     */
    public static final class RevAssembler {
        private final float[] ang = new float[MAXPTS], dist = new float[MAXPTS];
        private int n = 0; private float last = -1; private int lastSeq = -1; private long t0 = 0, tLast = 0;
        private final float minM, maxM;
        public long lost = 0, revs = 0;
        public RevAssembler(float minM, float maxM) { this.minM = minM; this.maxM = maxM; }

        private final int[] meta = new int[2]; private final float[] aas = new float[3]; private final int[] di = new int[PTS], qi = new int[PTS];

        public boolean feed(byte[] d, int len, Cloud out) {
            if (!decode(d, len, meta, aas, di, qi)) return false;
            boolean dropped = false;
            if (lastSeq >= 0) { int gap = (meta[0] - lastSeq) & 0xFFFF; if (gap != 1) { lost += Math.max(0, gap - 1); dropped = gap != 1; } }
            lastSeq = meta[0];
            boolean done = false;
            for (int i = 0; i < PTS; i++) {
                float a = angleAt(aas[0], aas[1], i);
                if (last >= 0 && last - a > 180f && n > 0) { emit(out, meta[1], aas[2]); done = true; }   // pretoceni pres 0 = hotova otacka
                last = a;
                float m = di[i] * 0.001f;
                if (di[i] > 0 && m >= minM && m <= maxM && n < MAXPTS) { ang[n] = a; dist[n] = m; n++; }
            }
            tLast = meta[1];
            if (dropped && !done) { n = 0; last = -1; }      // ztrata uprostred otacky: radsi zahodit neuplnou
            return done;
        }

        private void emit(Cloud out, long tMs, float speedDps) {
            System.arraycopy(ang, 0, out.ang, 0, n); System.arraycopy(dist, 0, out.dist, 0, n);
            out.n = n; out.tEndMs = tMs; out.rpm = speedDps / 6f; out.counter = ++revs;
            n = 0;   // uhly dalsi otacky zacnou od 0 (last zustava pro navaznost)
        }
        public long lost() { return lost; }
    }

    // ---- sit ----
    private volatile boolean running; private Thread thread; private DatagramSocket sock;
    private final RevAssembler asm = new RevAssembler(0.03f, 25.0f);     // D800: 0,03 - 25 m
    private final Object lock = new Object();
    private final Cloud shared = new Cloud();
    private long at; private float hz;

    public synchronized void start() { if (running) return; running = true; thread = new Thread(this, "d800-link"); thread.setDaemon(true); thread.start(); }
    public synchronized void stop() { running = false; if (sock != null) sock.close(); }

    public void run() {
        byte[] buf = new byte[256];
        Cloud tmp = new Cloud();
        while (running) {
            try {
                DatagramSocket s = new DatagramSocket(null); s.setReuseAddress(true); s.setSoTimeout(1000);
                s.bind(new InetSocketAddress(PORT)); sock = s;
                while (running) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length); s.receive(p);
                        if (asm.feed(p.getData(), p.getLength(), tmp)) {
                            long now = SystemClock.uptimeMillis();
                            synchronized (lock) {
                                System.arraycopy(tmp.ang, 0, shared.ang, 0, tmp.n); System.arraycopy(tmp.dist, 0, shared.dist, 0, tmp.n);
                                shared.n = tmp.n; shared.tEndMs = tmp.tEndMs; shared.rpm = tmp.rpm; shared.counter = tmp.counter;
                                if (at > 0) { float h = 1000f / Math.max(1, now - at); hz = hz == 0 ? h : hz * 0.8f + h * 0.2f; }
                                at = now;
                            }
                        }
                    } catch (SocketTimeoutException ignored) { } catch (RuntimeException ignored) { }
                }
                s.close();
            } catch (Exception e) { try { Thread.sleep(2000); } catch (InterruptedException ignored) { } }
        }
    }

    /** Kopie posledni otacky do out; vraci pocitadlo (0 = zatim nic). */
    public long copy(Cloud out) {
        synchronized (lock) {
            System.arraycopy(shared.ang, 0, out.ang, 0, shared.n); System.arraycopy(shared.dist, 0, out.dist, 0, shared.n);
            out.n = shared.n; out.tEndMs = shared.tEndMs; out.rpm = shared.rpm; out.counter = shared.counter;
            return shared.counter;
        }
    }
    public long lost() { return asm.lost(); }
    public float hz() { synchronized (lock) { return hz; } }
    public long ageMs() { synchronized (lock) { return at == 0 ? -1 : SystemClock.uptimeMillis() - at; } }
}
