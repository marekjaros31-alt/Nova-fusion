package cz.maros.phonemodule.operator;

import cz.maros.phonemodule.D800Link;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Surová data lidarů pro panel Lidary → Surová data (čistá Java, host test LidarRawTest).
 * Každý lidar je samostatný zdroj (klíč = IP odesílatele + druh), drží poslední otáčku jako body v rovině lidaru
 * (x vpravo, y vpřed, metry) a vlastní montáž (posun dx, dy a natočení) pro složení více lidarů do jedné sítě.
 */
public final class LidarRaw {
    public static final int KIND_BINS = 0, KIND_D800 = 1, KIND_MODULE = 2;
    public static final String[] KIND_NAME = { "360 binů (MLD1)", "D800 plné rozlišení", "modul (SLAM)" };
    public static final int[] COLORS = { 0xFF4FC3F7, 0xFFFFB74D, 0xFF81C784, 0xFFF06292, 0xFFBA68C8, 0xFFFFF176, 0xFF4DD0E1, 0xFFE57373 };
    public static final long STALE_MS = 3000, DROP_MS = 60000;

    public static final class Src {
        public final String key, from; public final int kind; public String name; public int color;
        public float[] x = new float[0], y = new float[0]; public int n;
        public long at, frames; public float rpm, hz, cover = 100;            // otáčky hlášené lidarem, přijaté skeny za s, úplnost otáčky [%]
        final D800Link.Rate rate = new D800Link.Rate();
        public boolean show = true;
        public float dx, dy, yaw;                       // montáž: posun [m] vpravo / vpřed, natočení [° po směru hodin]
        Src(String key, String from, int kind) { this.key = key; this.from = from; this.kind = kind; }
        public boolean stale(long now) { return now - at > STALE_MS; }
    }

    private final Map<String, Src> srcs = new LinkedHashMap<String, Src>();
    private int colorNext;

    public static String key(String from, int kind) { return kind + "/" + from; }

    public synchronized Src src(String from, int kind, String name) {
        String k = key(from, kind);
        Src s = srcs.get(k);
        if (s == null) { s = new Src(k, from, kind); s.name = name; s.color = COLORS[colorNext++ % COLORS.length]; srcs.put(k, s); }
        return s;
    }

    public synchronized List<Src> list() { return new ArrayList<Src>(srcs.values()); }

    public synchronized void drop(long now) {
        for (java.util.Iterator<Src> it = srcs.values().iterator(); it.hasNext(); ) if (now - it.next().at > DROP_MS) it.remove();
    }

    private static void ensure(Src s, int n) { if (s.x.length < n) { s.x = new float[n]; s.y = new float[n]; } }

    private static void stamp(Src s, long now) {
        s.rate.tick(now); s.hz = s.rate.hz(now);
        s.at = now; s.frames++;
    }

    /** 360 binů po 1° [mm, 0 = bez návratu], bin 0 = vpřed, po směru hodin. */
    public synchronized void putBins(Src s, int[] mm, float rpm, long now) {
        ensure(s, mm.length); int n = 0;
        for (int i = 0; i < mm.length; i++) {
            if (mm[i] <= 0) continue;
            double a = Math.toRadians(i * 360.0 / mm.length), d = mm[i] / 1000.0;
            s.x[n] = (float) (Math.sin(a) * d); s.y[n] = (float) (Math.cos(a) * d); n++;
        }
        s.n = n; s.rpm = rpm; stamp(s, now);
    }

    /** Body D800: úhel [°] po směru hodin od předku, vzdálenost [m]. */
    public synchronized void putPolar(Src s, float[] angDeg, float[] distM, int count, float rpm, long now) {
        ensure(s, count); int n = 0;
        for (int i = 0; i < count; i++) {
            if (!(distM[i] > 0)) continue;
            double a = Math.toRadians(angDeg[i]);
            s.x[n] = (float) (Math.sin(a) * distM[i]); s.y[n] = (float) (Math.cos(a) * distM[i]); n++;
        }
        s.n = n; s.rpm = rpm; stamp(s, now);
    }

    /** Bod lidaru -> síť (montáž: natočení po směru hodin, pak posun). out = {x, y}. */
    public static void toGrid(Src s, float lx, float ly, float[] out) {
        double a = Math.toRadians(s.yaw), c = Math.cos(a), sn = Math.sin(a);
        out[0] = (float) (lx * c + ly * sn + s.dx);
        out[1] = (float) (-lx * sn + ly * c + s.dy);
    }

    /** Krok mřížky 1-2-5 × 10^k [m] tak, aby čtverec měl na obrazovce aspoň minPx pixelů. */
    public static double gridStep(double pxPerM, double minPx) {
        double want = minPx / Math.max(1e-9, pxPerM);
        double p = Math.pow(10, Math.floor(Math.log10(want)));
        for (double m : new double[] { 1, 2, 5, 10 }) if (m * p >= want - 1e-12) return m * p;
        return 10 * p;
    }

    /** Text kroku mřížky. */
    public static String stepText(double st) {
        if (st >= 1) return (st == Math.rint(st) ? String.valueOf((long) st) : String.valueOf(st)) + " m";
        if (st >= 0.01) return Math.round(st * 100) + " cm";
        return Math.round(st * 1000) + " mm";
    }
}
