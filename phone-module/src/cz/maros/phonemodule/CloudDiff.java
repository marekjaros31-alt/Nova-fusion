package cz.maros.phonemodule;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.HashSet;
import java.util.Locale;

/**
 * Kontrola opakovaných měření: porovnání dvou 3D mračen (průjezdy stejné trasy, stejná SLAM mapa → stejné souřadnice).
 * Voxely 10 cm; porovnává se jen tam, kde oba průjezdy něco naměřily (sloupce 1 × 1 m pokryté v obou), aby nezměřené místo
 * nebylo „změna“. Přibylo = voxel v novém mračnu bez souseda (±1 voxel) ve starém, ubylo = naopak.
 * Výstup: počty, mračno změn (PLY s barvou: zelená přibylo, červená ubylo) a souhrn. Čistá Java (host test TeachRepeatTest).
 */
public final class CloudDiff {
    public double voxel = 0.10, column = 1.0;
    public int added, removed, compared, commonCols;
    public float[] addXyz = new float[0], remXyz = new float[0];

    static long key(int x, int y, int z) { return ((long) (x & 0x1FFFFF) << 42) | ((long) (y & 0x1FFFFF) << 21) | (long) (z & 0x1FFFFF); }
    static long col(int x, int y) { return ((long) x << 32) ^ (y & 0xFFFFFFFFL); }

    HashSet<Long> vox(float[] p, int n, HashSet<Long> cols) {
        HashSet<Long> s = new HashSet<Long>(n * 2);
        for (int i = 0; i < n; i++) {
            float x = p[3 * i], y = p[3 * i + 1], z = p[3 * i + 2];
            s.add(key((int) Math.floor(x / voxel), (int) Math.floor(y / voxel), (int) Math.floor(z / voxel)));
            cols.add(col((int) Math.floor(x / column), (int) Math.floor(y / column)));
        }
        return s;
    }
    static boolean near(HashSet<Long> s, int x, int y, int z) {
        for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) for (int dz = -1; dz <= 1; dz++) if (s.contains(key(x + dx, y + dy, z + dz))) return true;
        return false;
    }
    /** Porovnání: a = starší průjezd, b = nový (xyz po trojicích). */
    public CloudDiff compare(float[] a, int na, float[] b, int nb) {
        HashSet<Long> ca = new HashSet<Long>(), cb = new HashSet<Long>();
        HashSet<Long> va = vox(a, na, ca), vb = vox(b, nb, cb);
        HashSet<Long> common = new HashSet<Long>(ca); common.retainAll(cb); commonCols = common.size();
        float[] ad = new float[0], rm = new float[0]; int nAd = 0, nRm = 0; compared = 0;
        for (int pass = 0; pass < 2; pass++) {
            HashSet<Long> src = pass == 0 ? vb : va, other = pass == 0 ? va : vb;
            for (long k : src) {
                int x = (int) (k >> 42), y = (int) ((k >> 21) & 0x1FFFFF), z = (int) (k & 0x1FFFFF);
                if (x >= 0x100000) x -= 0x200000; if (y >= 0x100000) y -= 0x200000; if (z >= 0x100000) z -= 0x200000;
                double cx = (x + 0.5) * voxel, cy = (y + 0.5) * voxel, cz = (z + 0.5) * voxel;
                if (!common.contains(col((int) Math.floor(cx / column), (int) Math.floor(cy / column)))) continue;
                if (pass == 0) compared++;
                if (near(other, x, y, z)) continue;
                if (pass == 0) { if (3 * nAd + 3 > ad.length) ad = java.util.Arrays.copyOf(ad, Math.max(96, ad.length * 2)); ad[3 * nAd] = (float) cx; ad[3 * nAd + 1] = (float) cy; ad[3 * nAd + 2] = (float) cz; nAd++; }
                else { if (3 * nRm + 3 > rm.length) rm = java.util.Arrays.copyOf(rm, Math.max(96, rm.length * 2)); rm[3 * nRm] = (float) cx; rm[3 * nRm + 1] = (float) cy; rm[3 * nRm + 2] = (float) cz; nRm++; }
            }
        }
        added = nAd; removed = nRm; addXyz = java.util.Arrays.copyOf(ad, 3 * nAd); remXyz = java.util.Arrays.copyOf(rm, 3 * nRm);
        return this;
    }
    public String summary() {
        return String.format(Locale.US, "porovnáno %d voxelů (%d m² společně změřeno) · přibylo %d (%.2f m³) · ubylo %d (%.2f m³)", compared, commonCols, added, added * voxel * voxel * voxel, removed, removed * voxel * voxel * voxel);
    }

    // ---------------------------------------------------------------- PLY (binární little-endian, x východ, y sever, z nahoru [m])
    public static byte[] ply(float[] xyz, int n, int[] rgb) {
        StringBuilder h = new StringBuilder("ply\nformat binary_little_endian 1.0\ncomment MAROS (x vychod, y sever, z nahoru, m)\nelement vertex ").append(n)
                .append("\nproperty float x\nproperty float y\nproperty float z\n");
        if (rgb != null) h.append("property uchar red\nproperty uchar green\nproperty uchar blue\n");
        h.append("end_header\n");
        ByteArrayOutputStream bo = new ByteArrayOutputStream(h.length() + n * 15);
        try { bo.write(h.toString().getBytes("US-ASCII")); } catch (Exception ignored) { }
        for (int i = 0; i < n; i++) {
            for (int k = 0; k < 3; k++) { int f = Float.floatToIntBits(xyz[3 * i + k]); bo.write(f); bo.write(f >> 8); bo.write(f >> 16); bo.write(f >> 24); }
            if (rgb != null) { bo.write(rgb[i] >> 16); bo.write(rgb[i] >> 8); bo.write(rgb[i]); }
        }
        return bo.toByteArray();
    }
    /** Změny jako jedno mračno: přibylo zeleně, ubylo červeně. */
    public byte[] changesPly() {
        int n = added + removed; float[] xyz = new float[3 * n]; int[] c = new int[n];
        System.arraycopy(addXyz, 0, xyz, 0, 3 * added); System.arraycopy(remXyz, 0, xyz, 3 * added, 3 * removed);
        for (int i = 0; i < n; i++) c[i] = i < added ? 0x2EE84A : 0xF0402E;
        return ply(xyz, n, c);
    }
    /** Načtení PLY bez barev / s barvami (jen x, y, z jako float, binární LE – jak zapisuje MAROS). Vrací {xyz} nebo null. */
    public static float[] readPly(File f) {
        try {
            FileInputStream in = new FileInputStream(f); byte[] b;
            try { ByteArrayOutputStream bo = new ByteArrayOutputStream((int) Math.min(f.length(), 1 << 30)); byte[] buf = new byte[65536]; for (int r; (r = in.read(buf)) > 0; ) bo.write(buf, 0, r); b = bo.toByteArray(); } finally { in.close(); }
            String head = new String(b, 0, Math.min(b.length, 1024), "US-ASCII"); int e = head.indexOf("end_header\n"); if (e < 0 || !head.contains("binary_little_endian")) return null;
            int n = 0, stride = 12; for (String l : head.substring(0, e).split("\n")) { if (l.startsWith("element vertex ")) n = Integer.parseInt(l.substring(15).trim()); if (l.startsWith("property uchar")) stride++; }
            int o = e + 11; if ((long) n * stride > b.length - o) return null;
            float[] xyz = new float[3 * n];
            for (int i = 0; i < n; i++) for (int k = 0; k < 3; k++) { int q = o + i * stride + 4 * k; xyz[3 * i + k] = Float.intBitsToFloat((b[q] & 255) | (b[q + 1] & 255) << 8 | (b[q + 2] & 255) << 16 | (b[q + 3] & 255) << 24); }
            return xyz;
        } catch (Exception e) { return null; }
    }

    // ---------------------------------------------------------------- průjezdy trasy (MAROS/missions/<trasa>/runs/<čas>/)
    /** Uloží průjezd: mračno (cloud.ply) a souhrn; když existuje předchozí průjezd, porovná a uloží změny (changes.ply). Vrací text souhrnu. */
    public static String saveRun(File missionDir, String stamp, float[] xyz, int n, String info) throws Exception {
        File runs = new File(missionDir, "runs"), d = new File(runs, stamp); d.mkdirs();
        write(new File(d, "cloud.ply"), ply(xyz, n, null));
        String prev = null; File[] fs = runs.listFiles();
        if (fs != null) for (File r : fs) if (r.isDirectory() && !r.getName().equals(stamp) && new File(r, "cloud.ply").isFile() && r.getName().compareTo(stamp) < 0 && (prev == null || r.getName().compareTo(prev) > 0)) prev = r.getName();
        String sum = String.format(Locale.US, "průjezd %s: %d bodů%s", stamp, n, info == null ? "" : " · " + info);
        if (prev != null) {
            float[] a = readPly(new File(new File(runs, prev), "cloud.ply"));
            if (a != null) { CloudDiff cd = new CloudDiff().compare(a, a.length / 3, xyz, n); write(new File(d, "changes.ply"), cd.changesPly()); sum += "\nproti " + prev + ": " + cd.summary(); }
        }
        write(new File(d, "summary.txt"), sum.getBytes("UTF-8"));
        return sum;
    }
    public static byte[] readFile(File f) throws java.io.IOException {
        FileInputStream in = new FileInputStream(f);
        try { ByteArrayOutputStream bo = new ByteArrayOutputStream(); byte[] b = new byte[65536]; for (int r; (r = in.read(b)) > 0; ) bo.write(b, 0, r); return bo.toByteArray(); } finally { in.close(); }
    }
    static void write(File f, byte[] b) throws Exception {
        File t = new File(f.getPath() + ".part"); FileOutputStream o = new FileOutputStream(t);
        try { o.write(b); } finally { o.close(); }
        if (f.exists()) f.delete();
        if (!t.renameTo(f)) throw new Exception("nejde uložit " + f.getName());
    }
}
