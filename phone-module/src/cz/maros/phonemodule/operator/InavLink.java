package cz.maros.phonemodule.operator;

import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.util.LinkedList;

/**
 * Spojeni telefonu s INAV pres Sensor Hub Drone (MSP po TCP 5761). Jedno vlakno: vzdy nejvys jeden dotaz v letu (jako hub),
 * poradi: prikazy uzivatele > MSP RC override (20 Hz, jen kdyz je zapnuty) > telemetrie po kolech. Ciste Java (test na PC).
 * Hub mezitim do FC sam nic neposila; telemetrii do kokpitu bere z odpovedi na tyto dotazy.
 */
public final class InavLink {

    public interface Listener {
        void onLink(boolean up, String msg);
        void onState();
        /** odpoved na prikaz uzivatele (send): ok = FC potvrdil */
        void onReply(int cmd, InavProto.Msg m, boolean ok, Object tag);
    }

    public static final int PORT = 5761;
    static final long TIMEOUT_MS = 500, RC_MS = 50;

    public final InavProto.State st = new InavProto.State();
    private final Listener l;
    private volatile String host;
    private volatile boolean run;
    private Thread th;
    private Socket sock;
    public volatile boolean up;
    public volatile long rxBytes, txFrames, timeouts;
    public volatile String err = "";
    /** Posledni platna odpoved a pocet timeoutu po prikazech MSP (panel ukaze, co z radice nechodi). */
    private final java.util.HashMap<Integer, long[]> stat = new java.util.HashMap<Integer, long[]>();
    public long okAt(int cmd) { synchronized (stat) { long[] v = stat.get(cmd); return v == null ? 0 : v[0]; } }
    public long missed(int cmd) { synchronized (stat) { long[] v = stat.get(cmd); return v == null ? 0 : v[1]; } }
    private void mark(int cmd, boolean ok) { synchronized (stat) { long[] v = stat.get(cmd); if (v == null) { v = new long[2]; stat.put(cmd, v); } if (ok) v[0] = System.currentTimeMillis(); else v[1]++; } }

    /** MSP RC override: hodnoty kanalu (null = neposilat). Pripravuje panel rizeni / autonomie. */
    public volatile int[] rc;

    private static final class Req { int cmd; byte[] p; Object tag; boolean user; }
    private final LinkedList<Req> q = new LinkedList<Req>();

    // telemetrie: prikaz, perioda [ms]
    private static final int[][] POLL = {
            { InavProto.MSP2_INAV_STATUS, 200 }, { InavProto.MSP_RAW_IMU, 500 }, { InavProto.MSP_ATTITUDE, 100 }, { InavProto.MSP_ALTITUDE, 200 }, { InavProto.MSP_RAW_GPS, 250 },
            { InavProto.MSP_COMP_GPS, 500 }, { InavProto.MSP_ANALOG, 500 }, { InavProto.MSP_NAV_STATUS, 300 }, { InavProto.MSP_RC, 200 },
            { InavProto.MSP_WP_GETINFO, 2000 },
    };
    private static final int[] ONCE = { InavProto.MSP_FC_VARIANT, InavProto.MSP_FC_VERSION, InavProto.MSP_API_VERSION, InavProto.MSP_BOARD_INFO,
            InavProto.MSP_NAME, InavProto.MSP_BOXNAMES, InavProto.MSP_BOXIDS, InavProto.MSP_MODE_RANGES, InavProto.MSP_RX_MAP };
    private final long[] due = new long[POLL.length];
    public volatile boolean pollOn = true;

    public InavLink(Listener l) { this.l = l; }

    public void start(String host) {
        stop();
        this.host = host;
        run = true;
        th = new Thread("inav-link") { public void run() { loop(); } };
        th.start();
    }

    public void stop() {
        run = false;
        rc = null;
        try { if (sock != null) sock.close(); } catch (Exception ignored) { }
        if (th != null) th.interrupt();
        th = null;
    }

    public String host() { return host; }

    /** Prikaz uzivatele (nastaveni, mise, kalibrace...). tag se vrati v onReply. */
    public void send(int cmd, byte[] p, Object tag) {
        Req r = new Req(); r.cmd = cmd; r.p = p; r.tag = tag; r.user = true;
        synchronized (q) { q.add(r); }
    }

    /** Znovu nacist rezimy, spinace a mapovani kanalu (po zmene nastaveni). */
    public void refreshInfo() { for (int c : ONCE) send(c, null, null); }

    public int queued() { synchronized (q) { return q.size(); } }

    private void loop() {
        byte[] buf = new byte[2048];
        while (run) {
            InavProto.Parser par = new InavProto.Parser();
            try {
                sock = new Socket();
                sock.connect(new InetSocketAddress(host, PORT), 4000);
                sock.setTcpNoDelay(true);
                sock.setSoTimeout(15);
                InputStream in = sock.getInputStream();
                OutputStream out = sock.getOutputStream();
                up = true; err = "";
                l.onLink(true, "");
                refreshInfo();
                Req cur = null; long sent = 0, lastRc = 0;
                long lastRx = System.currentTimeMillis();
                int pi = 0;
                while (run) {
                    int n = 0;
                    try { n = in.read(buf); } catch (java.net.SocketTimeoutException ignored) { }
                    long now = System.currentTimeMillis();
                    if (n < 0) throw new java.io.IOException("hub ukončil spojení");
                    if (n > 0) {
                        rxBytes += n; lastRx = now;
                        for (InavProto.Msg m : par.feed(buf, n)) {
                            boolean ok = !m.err && InavProto.apply(st, m);
                            mark(m.cmd, ok);
                            st.updated = now;
                            boolean mine = cur != null && m.cmd == cur.cmd;
                            if (mine) { if (cur.user) l.onReply(m.cmd, m, ok, cur.tag); cur = null; }
                            l.onState();
                        }
                    }
                    if (cur != null && now - sent > TIMEOUT_MS) {
                        timeouts++; mark(cur.cmd, false);
                        if (cur.user) l.onReply(cur.cmd, null, false, cur.tag);
                        cur = null;
                    }
                    if (now - lastRx > 6000) throw new java.io.IOException("řadič neodpovídá (MSP UART, rychlost?)");
                    if (cur != null) continue;
                    Req r = null;
                    synchronized (q) { if (!q.isEmpty()) r = q.removeFirst(); }
                    int[] ov = rc;
                    if (r == null && ov != null && now - lastRc >= RC_MS) {
                        r = new Req(); r.cmd = InavProto.MSP_SET_RAW_RC; r.p = InavProto.rawRc(ov); lastRc = now;
                    }
                    if (r == null && pollOn) {
                        for (int k = 0; k < POLL.length; k++) {
                            int i = (pi + k) % POLL.length;
                            if (now >= due[i]) { due[i] = now + POLL[i][1]; r = new Req(); r.cmd = POLL[i][0]; pi = i + 1; break; }
                        }
                    }
                    if (r == null) continue;
                    out.write(InavProto.req(r.cmd, r.p));
                    out.flush();
                    txFrames++;
                    cur = r; sent = now;
                }
            } catch (Exception e) {
                err = String.valueOf(e.getMessage());
            }
            up = false;
            try { if (sock != null) sock.close(); } catch (Exception ignored) { }
            if (!run) break;
            l.onLink(false, err);
            try { Thread.sleep(2000); } catch (InterruptedException ie) { break; }
        }
        up = false;
    }
}
