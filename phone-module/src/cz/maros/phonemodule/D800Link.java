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
 * Firmware 2.9.436+ posila davky (v2: 15 novych + 15 minulych LD paketu, ~120 datagramu/s), starsi po jednom (v1, ~1800/s).
 */
public class D800Link implements Runnable {
    public static final int PORT = 4215, RCVBUF = 512 * 1024;                       // prijem vydrzi zaseknuti aplikace ~2 s
    static final int HDR = 10, LD = 47, REC = HDR + LD, PTS = 12, MAXPTS = 4096;   // horni mez bodu na otacku

    /** Hotova otacka: plne rozliseni, uhel [deg] po smeru hodin od predku, vzdalenost [m]. */
    public static final class Cloud {
        public final float[] ang = new float[MAXPTS];   // deg, 0 = vpred, po smeru hodin
        public final float[] dist = new float[MAXPTS];  // m
        public int n = 0;                                // pocet platnych bodu
        public long tEndMs = 0;                          // cas mostu na konci otacky (dewarp)
        public float rpm = 0;                            // otacky hlasene lidarem
        public float cover = 0;                          // kolik % otacky doopravdy prislo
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

    static final int HDR2 = 12;
    /** Kolik LD paketu (po 12 bodech) nese datagram: v1 = 1, davka v2 = az 30 (z toho pulka opakuje minulou davku); 0 = cizi data. */
    static int count(byte[] d, int n) {
        if (n < REC || d[0] != 'M' || d[1] != 'D' || d[2] != '8') return 0;
        if (d[3] == 1) return n == REC ? 1 : 0;
        int k = d[10] & 0xFF; return d[3] == 2 && k > 0 && n == HDR2 + k * LD ? k : 0;
    }
    static boolean ldOk(byte[] d, int ld) { return (d[ld] & 0xFF) == 0x54 && (d[ld + 1] & 0xFF) == 0x2C && crc8(d, ld, LD - 1) == (d[ld + LD - 1] & 0xFF); }

    static float angleAt(float a0, float a1, int i) {
        float span = a1 - a0; if (span < 0) span += 360f;
        float a = a0 + span * i / (PTS - 1);
        while (a >= 360f) a -= 360f;
        while (a < 0f) a += 360f;
        return a;
    }

    /**
     * Skladac otacky z LD paketu (ciste Java, host test). feed() vrati true, kdyz se uzavrela otacka (pak je v out).
     * Hranice otacky = pretoceni uhlu pres 0, i kdyz se pakety kolem nuly ztratily. Ztracene pakety stoji jen sve body, zbytek otacky
     * zustava; opakovane pakety (davka v2 nese i minulou) se preskoci. Neuplna otacka (pod 40 %) se nevyda.
     * fill = pro kresleni: chybejici stupne doplnit body z predchozi otacky (SLAM bere jen skutecne body, fill = false).
     */
    public static final class RevAssembler {
        private final float[] ang = new float[MAXPTS], dist = new float[MAXPTS];
        private int n = 0, k = 0, lastSeq = -1; private float last = -1, rate = 0; private boolean sync;   // sync: otacka se sbira od zacatku
        private final boolean[] seen = new boolean[360]; private float[] pAng, pDist; private int pn;
        private final float minM, maxM; private final boolean fill;
        public long lost = 0, revs = 0;
        public RevAssembler(float minM, float maxM) { this(minM, maxM, false); }
        public RevAssembler(float minM, float maxM, boolean fill) { this.minM = minM; this.maxM = maxM; this.fill = fill; if (fill) { pAng = new float[MAXPTS]; pDist = new float[MAXPTS]; } }

        public boolean feed(byte[] d, int len, Cloud out) {
            int c = count(d, len); if (c == 0) return false;
            int seq0 = u16(d, 4); long t = u16(d, 6) | (long) u16(d, 8) << 16; boolean done = false;
            for (int i = 0; i < c; i++) { int ld = (c == 1 && d[3] == 1 ? HDR : HDR2) + i * LD; if (ldOk(d, ld)) done |= packet(d, ld, (seq0 + i) & 0xFFFF, t, out); }
            return done;
        }

        private boolean packet(byte[] d, int ld, int seq, long t, Cloud out) {
            int gap = 1;
            if (lastSeq >= 0) {
                gap = (short) (seq - lastSeq);
                if (gap <= 0 && gap > -2000) return false;                       // uz ho mam (opakovani, zamenene poradi)
                if (gap <= 0 || gap > 2000) { gap = 1; restart(); }              // hub se restartoval nebo dlouhy vypadek
            }
            lastSeq = seq; lost += gap - 1;
            float a0 = u16(d, ld + 4) * 0.01f, a1 = u16(d, ld + 42) * 0.01f, span = a1 - a0; if (span < 0) span += 360f;
            if (a0 >= 360f || span > 60f) return false;                          // nesmysl
            boolean done = false;
            if (gap > 1 && gap * span * PTS / (PTS - 1) > 330f) restart();       // vypadla skoro cela otacka: hranice by se nepoznala
            if (last >= 0 && a0 < last - 2) { done = wrap(out, t); last = a0; }  // uhel jen roste: pokles = nova otacka (i kdyz se pakety kolem nuly ztratily)
            for (int i = 0; i < PTS; i++) {
                float a = angleAt(a0, a1, i);
                if (last - a > 180f) done |= wrap(out, t);
                last = a; seen[Math.min(359, (int) a)] = true;
                float m = u16(d, ld + 6 + 3 * i) * 0.001f;
                if (m > 0 && m >= minM && m <= maxM && n < MAXPTS) { ang[n] = a; dist[n] = m; n++; }
            }
            rate += u16(d, ld + 2); k++;
            return done;
        }

        private void clear() { n = 0; k = 0; rate = 0; java.util.Arrays.fill(seen, false); }
        private void restart() { clear(); sync = false; last = -1; pn = 0; }

        /** Uhel presel pres 0: vydat otacku a zacit dalsi. */
        private boolean wrap(Cloud out, long t) {
            int c = 0; for (boolean b : seen) if (b) c++;
            boolean ok = sync && k > 0 && c >= 144;
            if (ok) {
                System.arraycopy(ang, 0, out.ang, 0, n); System.arraycopy(dist, 0, out.dist, 0, n); int m = n;
                if (fill) for (int i = 0; i < pn && m < MAXPTS; i++) if (!seen[Math.min(359, (int) pAng[i])]) { out.ang[m] = pAng[i]; out.dist[m] = pDist[i]; m++; }
                out.n = m; out.tEndMs = t; out.rpm = rate / k / 6f; out.cover = c / 3.6f; out.counter = ++revs;      // otacky hlasi primo lidar (deg/s), prumer za otacku
            }
            if (fill) { System.arraycopy(ang, 0, pAng, 0, n); System.arraycopy(dist, 0, pDist, 0, n); pn = n; }
            clear(); sync = true;
            return ok;
        }
        public long lost() { return lost; }
    }

    /** Pocet otacek za sekundu z oken po ~2 s: Wi-Fi je dorucuje ve shlucich, z casu mezi dvema by vychazely nesmysly. */
    public static final class Rate {
        private long t0; private int c; private float v;
        public void tick(long now) { if (t0 == 0 || now - t0 > 6000) { t0 = now; c = 0; v = 0; return; } c++; if (now - t0 >= 2000) { v = c * 1000f / (now - t0); t0 = now; c = 0; } }
        public float hz(long now) { return t0 == 0 || now - t0 > 6000 ? 0 : v; }
    }

    // ---- sit ----
    private volatile boolean running; private Thread thread; private DatagramSocket sock;
    private final RevAssembler asm = new RevAssembler(0.03f, 25.0f);     // D800: 0,03 - 25 m
    private final Object lock = new Object();
    private final Cloud shared = new Cloud();
    private long at; private final Rate rate = new Rate();

    public synchronized void start() { if (running) return; running = true; thread = new Thread(this, "d800-link"); thread.setDaemon(true); thread.start(); }
    public synchronized void stop() { running = false; if (sock != null) sock.close(); }

    public void run() {
        byte[] buf = new byte[1500];
        Cloud tmp = new Cloud();
        while (running) {
            try {
                DatagramSocket s = new DatagramSocket(null); s.setReuseAddress(true); s.setSoTimeout(1000); s.setReceiveBufferSize(RCVBUF);
                s.bind(new InetSocketAddress(PORT)); sock = s;
                while (running) {
                    try {
                        DatagramPacket p = new DatagramPacket(buf, buf.length); s.receive(p);
                        if (asm.feed(p.getData(), p.getLength(), tmp)) {
                            long now = SystemClock.uptimeMillis();
                            synchronized (lock) {
                                System.arraycopy(tmp.ang, 0, shared.ang, 0, tmp.n); System.arraycopy(tmp.dist, 0, shared.dist, 0, tmp.n);
                                shared.n = tmp.n; shared.tEndMs = tmp.tEndMs; shared.rpm = tmp.rpm; shared.cover = tmp.cover; shared.counter = tmp.counter;
                                rate.tick(now); at = now;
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
            out.n = shared.n; out.tEndMs = shared.tEndMs; out.rpm = shared.rpm; out.cover = shared.cover; out.counter = shared.counter;
            return shared.counter;
        }
    }
    public long lost() { return asm.lost(); }
    /** Otacky lidaru [Hz], jak je sam hlasi. */
    public float hz() { synchronized (lock) { return shared.rpm / 60f; } }
    /** Kolik celych otacek za sekundu doopravdy prichazi. */
    public float rxHz() { synchronized (lock) { return rate.hz(SystemClock.uptimeMillis()); } }
    public float cover() { synchronized (lock) { return shared.cover; } }
    public long ageMs() { synchronized (lock) { return at == 0 ? -1 : SystemClock.uptimeMillis() - at; } }
}
