package cz.maros.phonemodule.operator;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Trvalá záloha zpracované mapy (MAROS/cache): výsledky rozpoznávání z ortofota po čtvercích ~250 m – parkující auta
 * (poloha, směr, barva, rozměr) a dvorky (bazény, trampolíny) – a šířky vozovek z ortofota. Když jednou spočítané místo
 * znovu navštívíš, načte se hned (bez ortofota a bez počítání) a funguje i bez podkladů. Polohy jsou zeměpisné (lat/lon),
 * takže nezávisí na počátku souřadnic simulace. Čistá Java (host test).
 */
public final class MapCache {
    public static final double CELL_LAT = 0.00225, CELL_LON = 0.0035;    // ~250 × 250 m ve střední Evropě
    static final String VER = "MC1";
    public final File dir;
    public MapCache(File dir) { this.dir = dir; }

    public static long cell(double lat, double lon) { return ((long) Math.floor(lat / CELL_LAT) << 32) ^ ((long) Math.floor(lon / CELL_LON) & 0xFFFFFFFFL); }
    public static int ci(long c) { return (int) (c >> 32); }
    public static int cj(long c) { return (int) c; }
    /** Střed čtverce [lat, lon]. */
    public static double[] center(long c) { return new double[] { (ci(c) + 0.5) * CELL_LAT, (cj(c) + 0.5) * CELL_LON }; }
    /** Čtverce, které leží CELÉ v kruhu (lat, lon, r metrů). */
    public static List<Long> cellsInside(double lat, double lon, double r) {
        List<Long> out = new ArrayList<Long>(); double mLat = 111320, mLon = 111320 * Math.cos(Math.toRadians(lat));
        int i0 = (int) Math.floor((lat - r / mLat) / CELL_LAT), i1 = (int) Math.floor((lat + r / mLat) / CELL_LAT);
        int j0 = (int) Math.floor((lon - r / mLon) / CELL_LON), j1 = (int) Math.floor((lon + r / mLon) / CELL_LON);
        for (int i = i0; i <= i1; i++) for (int j = j0; j <= j1; j++) {
            boolean in = true;
            for (int q = 0; q < 4 && in; q++) { double la = (i + (q & 1)) * CELL_LAT, lo = (j + (q >> 1)) * CELL_LON; if (Math.hypot((la - lat) * mLat, (lo - lon) * mLon) > r) in = false; }
            if (in) out.add(((long) i << 32) ^ (j & 0xFFFFFFFFL));
        }
        return out;
    }
    /** Čtverce, které kruh aspoň částečně zasahuje. */
    public static List<Long> cellsTouching(double lat, double lon, double r) {
        List<Long> out = new ArrayList<Long>(); double mLat = 111320, mLon = 111320 * Math.cos(Math.toRadians(lat));
        int i0 = (int) Math.floor((lat - r / mLat) / CELL_LAT), i1 = (int) Math.floor((lat + r / mLat) / CELL_LAT);
        int j0 = (int) Math.floor((lon - r / mLon) / CELL_LON), j1 = (int) Math.floor((lon + r / mLon) / CELL_LON);
        for (int i = i0; i <= i1; i++) for (int j = j0; j <= j1; j++) {
            double la = Math.max(i * CELL_LAT, Math.min((i + 1) * CELL_LAT, lat)), lo = Math.max(j * CELL_LON, Math.min((j + 1) * CELL_LON, lon));
            if (Math.hypot((la - lat) * mLat, (lo - lon) * mLon) <= r) out.add(((long) i << 32) ^ (j & 0xFFFFFFFFL));
        }
        return out;
    }

    /** Obsah čtverce: auta {lat, lon, kurz rad, barva, délka, šířka}, dvorky {lat, lon, druh, průměr, barva}. */
    public static final class Cell { public final List<double[]> cars = new ArrayList<double[]>(), yard = new ArrayList<double[]>(); public long time; }

    File file(long c) { return new File(new File(dir, "ortho"), "c_" + ci(c) + "_" + cj(c) + ".txt"); }
    public boolean has(long c) { return file(c).isFile(); }

    public synchronized void save(long c, Cell x) {
        File f = file(c), tmp = new File(f.getPath() + ".part");
        try {
            f.getParentFile().mkdirs();
            Writer w = new OutputStreamWriter(new FileOutputStream(tmp), "UTF-8");
            try {
                w.write(VER + " " + System.currentTimeMillis() + "\n");
                for (double[] a : x.cars) w.write(String.format(Locale.US, "car %.7f %.7f %.4f %d %.2f %.2f\n", a[0], a[1], a[2], (long) a[3] & 0xFFFFFFFFL, a[4], a[5]));
                for (double[] a : x.yard) w.write(String.format(Locale.US, "yard %.7f %.7f %d %.2f %d\n", a[0], a[1], (int) a[2], a[3], (long) a[4] & 0xFFFFFFFFL));
            } finally { w.close(); }
            if (f.exists()) f.delete();
            tmp.renameTo(f);
        } catch (Exception e) { tmp.delete(); }
    }
    public synchronized Cell load(long c) {
        File f = file(c); if (!f.isFile()) return null;
        try {
            BufferedReader r = new BufferedReader(new InputStreamReader(new FileInputStream(f), "UTF-8"));
            try {
                String h = r.readLine(); if (h == null || !h.startsWith(VER)) return null;
                Cell x = new Cell(); try { x.time = Long.parseLong(h.substring(VER.length()).trim()); } catch (Exception ignored) { }
                for (String l; (l = r.readLine()) != null; ) {
                    String[] p = l.trim().split(" ");
                    if (p[0].equals("car") && p.length >= 7) x.cars.add(new double[] { Double.parseDouble(p[1]), Double.parseDouble(p[2]), Double.parseDouble(p[3]), (int) Long.parseLong(p[4]), Double.parseDouble(p[5]), Double.parseDouble(p[6]) });
                    else if (p[0].equals("yard") && p.length >= 6) x.yard.add(new double[] { Double.parseDouble(p[1]), Double.parseDouble(p[2]), Integer.parseInt(p[3]), Double.parseDouble(p[4]), (int) Long.parseLong(p[5]) });
                }
                return x;
            } finally { r.close(); }
        } catch (Exception e) { return null; }
    }

    // ---------------------------------------------------------------- šířky vozovek z ortofota (klíč silnice -> šířka)
    File fitFile() { return new File(dir, "road_width.txt"); }
    public synchronized void saveFit(Map<Long, Float> m) {
        File f = fitFile(), tmp = new File(f.getPath() + ".part");
        try {
            f.getParentFile().mkdirs();
            Writer w = new OutputStreamWriter(new FileOutputStream(tmp), "UTF-8");
            try { w.write(VER + "\n"); synchronized (m) { for (Map.Entry<Long, Float> e : m.entrySet()) w.write(e.getKey() + " " + e.getValue() + "\n"); } } finally { w.close(); }
            if (f.exists()) f.delete();
            tmp.renameTo(f);
        } catch (Exception e) { tmp.delete(); }
    }
    public synchronized int loadFit(Map<Long, Float> m) {
        File f = fitFile(); if (!f.isFile()) return 0; int n = 0;
        try {
            BufferedReader r = new BufferedReader(new InputStreamReader(new FileInputStream(f), "UTF-8"));
            try {
                String h = r.readLine(); if (h == null || !h.startsWith(VER)) return 0;
                for (String l; (l = r.readLine()) != null; ) { String[] p = l.trim().split(" "); if (p.length < 2) continue; try { m.put(Long.parseLong(p[0]), Float.parseFloat(p[1])); n++; } catch (NumberFormatException ignored) { } }
            } finally { r.close(); }
        } catch (Exception e) { }
        return n;
    }
    /** Počet uložených čtverců a velikost [B]. */
    public long[] stats() {
        File[] fs = new File(dir, "ortho").listFiles(); long n = 0, b = 0;
        if (fs != null) for (File f : fs) if (f.getName().endsWith(".txt")) { n++; b += f.length(); }
        return new long[] { n, b };
    }
}
