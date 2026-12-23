package cz.maros.phonemodule.operator;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.ByteArrayOutputStream;
import java.io.EOFException;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Mračno bodů (čistá Java, bez Androidu – testuje se na PC).
 *  - Čtení: PLY (ascii / binární LE+BE, i Gaussovy splaty jako body), PCD (ascii / binary / binary_compressed LZF),
 *    LAS 1.0–1.4 (formáty bodů 0–10), XYZ / TXT / CSV / PTS / ASC. Velké soubory se při čtení rovnoměrně zředí na limit bodů.
 *  - Body jsou float vůči počátku (ox,oy,oz v double) – georeferencované skeny (S-JTSK, UTM) neztratí přesnost.
 *  - Úpravy jsou jen mazání (del[i] = číslo kroku) → libovolný krok jde vrátit. Zředění mřížkou, odstranění šumu, ořez lasem.
 *  - Spojování: každé mračno má umístění ve scéně (rotace R kolem pivotu + posun t), ICP doladí umístění na ostatní mračna.
 *  - Zápis: binární PLY (double souřadnice u georeferencovaných dat, barva, intenzita).
 */
public class PointCloud {
    public String name = "", src = "", format = "";
    public double ox, oy, oz;                 // počátek místních souřadnic
    public float[] p = new float[0];          // x,y,z místně
    public int[] c;                           // barva ARGB (null = bez barvy)
    public float[] in;                        // intenzita 0..1 (null = není)
    public int n;
    public byte[] del;                        // 0 = živý bod, jinak číslo kroku, kterým byl smazán
    public long fileCount;                    // bodů v souboru (před zředěním)
    // umístění ve scéně: svět = R·(p − piv) + piv + o + t
    public double[] R = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    public double tx, ty, tz;
    public float pvx, pvy, pvz;

    public interface Progress { boolean step(String what, double frac); }   // false = zrušit

    // ================================================================= základ
    public int alive() { int k = 0; for (int i = 0; i < n; i++) if (del[i] == 0) k++; return k; }
    void alloc(int cap, boolean col, boolean inten) {
        p = new float[cap * 3]; c = col ? new int[cap] : null; in = inten ? new float[cap] : null; n = 0;
    }
    void grow() {
        int cap = Math.max(1024, p.length / 3 * 2);
        p = java.util.Arrays.copyOf(p, cap * 3);
        if (c != null) c = java.util.Arrays.copyOf(c, cap);
        if (in != null) in = java.util.Arrays.copyOf(in, cap);
    }
    boolean first = true;
    void add(double x, double y, double z, int col, float it) {
        if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(z) || Double.isInfinite(x) || Double.isInfinite(y) || Double.isInfinite(z)) return;
        if (first) { first = false; ox = Math.floor(x); oy = Math.floor(y); oz = Math.floor(z); }
        if (n * 3 >= p.length) grow();
        p[3 * n] = (float) (x - ox); p[3 * n + 1] = (float) (y - oy); p[3 * n + 2] = (float) (z - oz);
        if (c != null) c[n] = col;
        if (in != null) in[n] = it;
        n++;
    }
    void finish() {
        p = java.util.Arrays.copyOf(p, n * 3);
        if (c != null) c = java.util.Arrays.copyOf(c, n);
        if (in != null) in = java.util.Arrays.copyOf(in, n);
        del = new byte[n];
        float[] b = bounds(false);
        pvx = (b[0] + b[3]) / 2; pvy = (b[1] + b[4]) / 2; pvz = (b[2] + b[5]) / 2;
    }
    /** min x,y,z, max x,y,z místně (jen živé body, nebo všechny). */
    public float[] bounds(boolean aliveOnly) {
        float[] b = { Float.MAX_VALUE, Float.MAX_VALUE, Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE };
        for (int i = 0; i < n; i++) {
            if (aliveOnly && del[i] != 0) continue;
            for (int k = 0; k < 3; k++) { float v = p[3 * i + k]; if (v < b[k]) b[k] = v; if (v > b[k + 3]) b[k + 3] = v; }
        }
        if (b[0] > b[3]) for (int k = 0; k < 6; k++) b[k] = 0;
        return b;
    }
    /** Bod i ve světových souřadnicích vůči (sx,sy,sz). */
    public void world(int i, double sx, double sy, double sz, double[] out) {
        double x = p[3 * i] - pvx, y = p[3 * i + 1] - pvy, z = p[3 * i + 2] - pvz;
        out[0] = R[0] * x + R[1] * y + R[2] * z + pvx + ox + tx - sx;
        out[1] = R[3] * x + R[4] * y + R[5] * z + pvy + oy + ty - sy;
        out[2] = R[6] * x + R[7] * y + R[8] * z + pvz + oz + tz - sz;
    }
    /** Matice 4×4 (po sloupcích, pro OpenGL): místní bod → scéna s počátkem (sx,sy,sz). */
    public float[] modelMatrix(double sx, double sy, double sz) {
        double qx = pvx + ox + tx - sx - (R[0] * pvx + R[1] * pvy + R[2] * pvz);
        double qy = pvy + oy + ty - sy - (R[3] * pvx + R[4] * pvy + R[5] * pvz);
        double qz = pvz + oz + tz - sz - (R[6] * pvx + R[7] * pvy + R[8] * pvz);
        return new float[] { (float) R[0], (float) R[3], (float) R[6], 0, (float) R[1], (float) R[4], (float) R[7], 0,
                (float) R[2], (float) R[5], (float) R[8], 0, (float) qx, (float) qy, (float) qz, 1 };
    }
    /** Přidá k umístění rotaci Ri a posun ti (ve světě vůči sx,sy,sz): svět' = Ri·svět + ti. */
    public void applyWorld(double[] Ri, double[] ti, double sx, double sy, double sz) {
        double wx = pvx + ox + tx - sx, wy = pvy + oy + ty - sy, wz = pvz + oz + tz - sz;   // pivot ve světě
        double nx = Ri[0] * wx + Ri[1] * wy + Ri[2] * wz + ti[0], ny = Ri[3] * wx + Ri[4] * wy + Ri[5] * wz + ti[1], nz = Ri[6] * wx + Ri[7] * wy + Ri[8] * wz + ti[2];
        tx += nx - wx; ty += ny - wy; tz += nz - wz;
        R = mul3(Ri, R);
    }
    /** Otočení kolem svislé osy pivotu (stupně). */
    public void rotateYaw(double deg) { double a = Math.toRadians(deg), s = Math.sin(a), co = Math.cos(a); R = mul3(new double[] { co, -s, 0, s, co, 0, 0, 0, 1 }, R); }
    /** Osy: Y nahoru → Z nahoru (otočení +90° kolem X). */
    public void yUpToZUp() { R = mul3(new double[] { 1, 0, 0, 0, 0, -1, 0, 1, 0 }, R); }
    public boolean placed() { return tx != 0 || ty != 0 || tz != 0 || R[0] != 1 || R[4] != 1 || R[8] != 1; }
    static double[] mul3(double[] a, double[] b) {
        double[] r = new double[9];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
        return r;
    }

    // ================================================================= čtení
    public static boolean cloudFile(String nm) {
        String s = nm.toLowerCase(Locale.ROOT);
        return s.endsWith(".ply") || s.endsWith(".pcd") || s.endsWith(".las") || s.endsWith(".laz") || s.endsWith(".xyz") || s.endsWith(".pts")
                || s.endsWith(".txt") || s.endsWith(".csv") || s.endsWith(".asc") || s.endsWith(".xyzrgb");
    }
    /** Kolik bodů se vejde do paměti aplikace (~24 B na bod s barvou, intenzitou a značkou smazání, polovina haldy). */
    public static int memCap() { long m = Runtime.getRuntime().maxMemory(); return (int) Math.max(200000, Math.min(400000000L, m / 2 / 24)); }
    public static PointCloud read(File f, int maxPoints, Progress pr) throws IOException {
        maxPoints = Math.min(maxPoints <= 0 ? Integer.MAX_VALUE : maxPoints, memCap());       // bez limitu = co unese paměť
        String s = f.getName().toLowerCase(Locale.ROOT);
        PointCloud pc = new PointCloud();
        pc.name = f.getName().replaceFirst("\\.[^.]+$", ""); pc.src = f.getAbsolutePath();
        if (s.endsWith(".laz")) throw new IOException("LAZ je komprimované LAS – zatím ho neumím přečíst. Ulož sken jako LAS, PLY, PCD nebo XYZ.");
        InputStream is = new BufferedInputStream(new FileInputStream(f), 1 << 16);
        try {
            byte[] head = new byte[4]; is.mark(16); int hn = is.read(head); is.reset();
            String mg = hn == 4 ? new String(head, "ISO-8859-1") : "";
            if (mg.startsWith("ply")) pc.readPly(is, f.length(), maxPoints, pr);
            else if (mg.equals("LASF")) pc.readLas(is, maxPoints, pr);
            else if (s.endsWith(".pcd") || mg.startsWith("# .P") || mg.startsWith("VERS")) pc.readPcd(is, maxPoints, pr);
            else pc.readXyz(is, f.length(), maxPoints, pr);
        } finally { is.close(); }
        pc.finish();
        if (pc.n == 0) throw new IOException("v souboru nejsou žádné body");
        return pc;
    }

    // ---------- pomocné čtení
    static String line(InputStream is) throws IOException {
        StringBuilder sb = new StringBuilder(); int b;
        while ((b = is.read()) >= 0) { if (b == '\n') break; if (b != '\r') sb.append((char) b); }
        if (b < 0 && sb.length() == 0) return null;
        return sb.toString();
    }
    static void fully(InputStream is, byte[] b, int len) throws IOException {
        int o = 0; while (o < len) { int r = is.read(b, o, len - o); if (r < 0) throw new EOFException(); o += r; }
    }
    static void skipFully(InputStream is, long k) throws IOException {
        while (k > 0) { long r = is.skip(k); if (r <= 0) { if (is.read() < 0) throw new EOFException(); r = 1; } k -= r; }
    }
    static int stride(long total, int max) { return total <= max || max <= 0 ? 1 : (int) ((total + max - 1) / max); }
    static int rgb(int r, int g, int b) { return 0xFF000000 | (clamp8(r) << 16) | (clamp8(g) << 8) | clamp8(b); }
    static double num(String t) {
        char c0 = t.isEmpty() ? ' ' : t.charAt(0);
        if (c0 == 'n' || c0 == 'N') return Double.NaN;
        if (c0 == 'i' || c0 == 'I' || t.startsWith("-i") || t.startsWith("-I")) return Double.NaN;
        return Double.parseDouble(t);
    }
    static int clamp8(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }

    /** Načte hodnotu typu t (0 i8,1 u8,2 i16,3 u16,4 i32,5 u32,6 f32,7 f64) z b na offsetu o. */
    static double val(byte[] b, int o, int t, boolean le) {
        switch (t) {
            case 0: return b[o];
            case 1: return b[o] & 0xFF;
            case 2: return (short) u16(b, o, le);
            case 3: return u16(b, o, le);
            case 4: return i32(b, o, le);
            case 5: return i32(b, o, le) & 0xFFFFFFFFL;
            case 6: return Float.intBitsToFloat(i32(b, o, le));
            default: return Double.longBitsToDouble(le ? (i32(b, o, true) & 0xFFFFFFFFL) | ((long) i32(b, o + 4, true) << 32) : ((long) i32(b, o, false) << 32) | (i32(b, o + 4, false) & 0xFFFFFFFFL));
        }
    }
    static int u16(byte[] b, int o, boolean le) { return le ? (b[o] & 0xFF) | (b[o + 1] & 0xFF) << 8 : (b[o] & 0xFF) << 8 | (b[o + 1] & 0xFF); }
    static int i32(byte[] b, int o, boolean le) {
        return le ? (b[o] & 0xFF) | (b[o + 1] & 0xFF) << 8 | (b[o + 2] & 0xFF) << 16 | (b[o + 3] & 0xFF) << 24
                  : (b[o] & 0xFF) << 24 | (b[o + 1] & 0xFF) << 16 | (b[o + 2] & 0xFF) << 8 | (b[o + 3] & 0xFF);
    }
    static int typeOf(String t) {
        t = t.toLowerCase(Locale.ROOT);
        if (t.equals("char") || t.equals("int8")) return 0;
        if (t.equals("uchar") || t.equals("uint8")) return 1;
        if (t.equals("short") || t.equals("int16")) return 2;
        if (t.equals("ushort") || t.equals("uint16")) return 3;
        if (t.equals("int") || t.equals("int32")) return 4;
        if (t.equals("uint") || t.equals("uint32")) return 5;
        if (t.equals("float") || t.equals("float32")) return 6;
        if (t.equals("double") || t.equals("float64")) return 7;
        return -1;
    }
    static final int[] TSIZE = { 1, 1, 2, 2, 4, 4, 4, 8 };

    // ---------- PLY
    void readPly(InputStream is, long fileLen, int max, Progress pr) throws IOException {
        String ln; int fmt = 0; // 0 ascii, 1 LE, 2 BE
        List<String[]> elems = new ArrayList<String[]>();          // {name, count}
        List<List<String[]>> props = new ArrayList<List<String[]>>();
        while ((ln = line(is)) != null) {
            ln = ln.trim();
            if (ln.startsWith("format")) fmt = ln.contains("binary_little") ? 1 : ln.contains("binary_big") ? 2 : 0;
            else if (ln.startsWith("element")) { String[] t = ln.split("\\s+"); elems.add(new String[] { t[1], t[2] }); props.add(new ArrayList<String[]>()); }
            else if (ln.startsWith("property") && !props.isEmpty()) props.get(props.size() - 1).add(ln.split("\\s+"));
            else if (ln.startsWith("end_header")) break;
        }
        format = "PLY" + (fmt == 0 ? " ascii" : " binární");
        boolean le = fmt == 1;
        for (int ei = 0; ei < elems.size(); ei++) {
            long cnt = Long.parseLong(elems.get(ei)[1]);
            List<String[]> pl = props.get(ei);
            boolean vertex = elems.get(ei)[0].equals("vertex");
            boolean hasList = false; for (String[] q : pl) if (q[1].equals("list")) hasList = true;
            if (!vertex) {
                if (fmt == 0) { for (long k = 0; k < cnt; k++) line(is); continue; }
                if (hasList) return;                                  // seznam (plochy) před body neumíme přeskočit – body už máme / nejsou
                int rs = 0; for (String[] q : pl) rs += TSIZE[Math.max(0, typeOf(q[1]))];
                skipFully(is, rs * cnt); continue;
            }
            int np = pl.size(); int[] off = new int[np], typ = new int[np]; int rs = 0;
            int ix = -1, iy = -1, iz = -1, ir = -1, ig = -1, ib = -1, ii = -1, d0 = -1, d1 = -1, d2 = -1;
            for (int k = 0; k < np; k++) {
                String[] q = pl.get(k); String nm = q[q.length - 1].toLowerCase(Locale.ROOT);
                typ[k] = typeOf(q[1]); off[k] = rs; rs += TSIZE[Math.max(0, typ[k])];
                if (nm.equals("x")) ix = k; else if (nm.equals("y")) iy = k; else if (nm.equals("z")) iz = k;
                else if (nm.equals("red") || nm.equals("r") || nm.equals("diffuse_red")) ir = k;
                else if (nm.equals("green") || nm.equals("g") || nm.equals("diffuse_green")) ig = k;
                else if (nm.equals("blue") || nm.equals("b") || nm.equals("diffuse_blue")) ib = k;
                else if (nm.equals("intensity") || nm.equals("scalar_intensity") || nm.equals("reflectance") || nm.equals("scalar_reflectance")) ii = k;
                else if (nm.equals("f_dc_0")) d0 = k; else if (nm.equals("f_dc_1")) d1 = k; else if (nm.equals("f_dc_2")) d2 = k;
            }
            if (ix < 0 || iy < 0 || iz < 0) throw new IOException("PLY bez souřadnic x y z");
            if (d0 >= 0 && ir < 0) format += " (Gaussovy splaty)";
            boolean col = ir >= 0 && ig >= 0 && ib >= 0 || d0 >= 0 && d1 >= 0 && d2 >= 0;
            fileCount = cnt;
            int st = stride(cnt, max);
            alloc((int) Math.min(cnt / st + 2, Integer.MAX_VALUE / 4), col, ii >= 0);
            double imax = ii >= 0 && typ[ii] >= 0 && typ[ii] <= 5 ? (typ[ii] == 1 || typ[ii] == 0 ? 255 : typ[ii] <= 3 ? 65535 : 1) : 1;
            boolean ci = ir >= 0 && (typ[ir] == 6 || typ[ir] == 7), c16 = ir >= 0 && typ[ir] == 3;
            byte[] rec = new byte[Math.max(1, rs)];
            for (long k = 0; k < cnt; k++) {
                if ((k & 0xFFFF) == 0 && pr != null && !pr.step("Čtu body", (double) k / cnt)) throw new IOException("zrušeno");
                double x, y, z, r = 0, g = 0, b = 0, it = 0;
                if (fmt == 0) {
                    String l2 = line(is); if (l2 == null) break;
                    if (k % st != 0) continue;
                    String[] t = l2.trim().split("\\s+"); if (t.length < np) continue;
                    x = num(t[ix]); y = num(t[iy]); z = num(t[iz]);
                    if (ir >= 0 && ig >= 0 && ib >= 0) { r = num(t[ir]); g = num(t[ig]); b = num(t[ib]); }
                    else if (d0 >= 0) { r = num(t[d0]); g = num(t[d1]); b = num(t[d2]); }
                    if (ii >= 0) it = num(t[ii]);
                } else {
                    if (k % st != 0) { long sk = (long) rs * Math.min(st - k % st, cnt - k); skipFully(is, sk); k += sk / rs - 1; continue; }
                    fully(is, rec, rs);
                    x = val(rec, off[ix], typ[ix], le); y = val(rec, off[iy], typ[iy], le); z = val(rec, off[iz], typ[iz], le);
                    if (ir >= 0 && ig >= 0 && ib >= 0) { r = val(rec, off[ir], typ[ir], le); g = val(rec, off[ig], typ[ig], le); b = val(rec, off[ib], typ[ib], le); }
                    else if (d0 >= 0) { r = val(rec, off[d0], typ[d0], le); g = val(rec, off[d1], typ[d1], le); b = val(rec, off[d2], typ[d2], le); }
                    if (ii >= 0) it = val(rec, off[ii], typ[ii], le);
                }
                int cc = 0;
                if (col) {
                    if (ir < 0) cc = rgb((int) ((0.5 + 0.28209479 * r) * 255), (int) ((0.5 + 0.28209479 * g) * 255), (int) ((0.5 + 0.28209479 * b) * 255));
                    else if (ci) cc = rgb((int) (r * 255), (int) (g * 255), (int) (b * 255));
                    else if (c16) cc = rgb((int) r >> 8, (int) g >> 8, (int) b >> 8);
                    else cc = rgb((int) r, (int) g, (int) b);
                }
                add(x, y, z, cc, (float) Math.max(0, Math.min(1, it / imax)));
            }
            if (in != null) normIntensity();
            return;
        }
    }
    /** Intenzita v jiném rozsahu než 0..1 (float z laseru): přeškálovat podle 99. percentilu. */
    void normIntensity() {
        if (n == 0) return;
        float[] smp = new float[Math.min(n, 20000)]; for (int k = 0; k < smp.length; k++) smp[k] = Math.abs(in[(int) ((long) k * n / smp.length)]);
        java.util.Arrays.sort(smp); float mx = smp[(int) (smp.length * 0.99)];
        if (mx <= 0) { in = null; return; }
        if (mx > 1 || mx < 0.05f) for (int i = 0; i < n; i++) in[i] = Math.min(1, Math.abs(in[i]) / mx);
    }

    // ---------- PCD
    void readPcd(InputStream is, int max, Progress pr) throws IOException {
        String[] fields = null; int[] size = null; char[] type = null; int[] count = null; long pts = -1, w = 0, h = 1; String data = "ascii";
        String ln;
        while ((ln = line(is)) != null) {
            ln = ln.trim(); if (ln.isEmpty() || ln.startsWith("#")) continue;
            String[] t = ln.split("\\s+"); String k = t[0].toUpperCase(Locale.ROOT);
            if (k.equals("FIELDS") || k.equals("COLUMNS")) { fields = new String[t.length - 1]; System.arraycopy(t, 1, fields, 0, fields.length); }
            else if (k.equals("SIZE")) { size = new int[t.length - 1]; for (int i = 1; i < t.length; i++) size[i - 1] = Integer.parseInt(t[i]); }
            else if (k.equals("TYPE")) { type = new char[t.length - 1]; for (int i = 1; i < t.length; i++) type[i - 1] = t[i].toUpperCase(Locale.ROOT).charAt(0); }
            else if (k.equals("COUNT")) { count = new int[t.length - 1]; for (int i = 1; i < t.length; i++) count[i - 1] = Integer.parseInt(t[i]); }
            else if (k.equals("WIDTH")) w = Long.parseLong(t[1]);
            else if (k.equals("HEIGHT")) h = Long.parseLong(t[1]);
            else if (k.equals("POINTS")) pts = Long.parseLong(t[1]);
            else if (k.equals("DATA")) { data = t[1].toLowerCase(Locale.ROOT); break; }
        }
        if (fields == null) throw new IOException("PCD bez FIELDS");
        int nf = fields.length;
        if (size == null) { size = new int[nf]; java.util.Arrays.fill(size, 4); }
        if (type == null) { type = new char[nf]; java.util.Arrays.fill(type, 'F'); }
        if (count == null) { count = new int[nf]; java.util.Arrays.fill(count, 1); }
        if (pts < 0) pts = w * h;
        format = "PCD " + data;
        int ix = -1, iy = -1, iz = -1, ic = -1, ii = -1;
        int[] off = new int[nf], col = new int[nf]; int rs = 0, cols = 0;      // bajtový offset v záznamu, index sloupce v textu
        for (int k = 0; k < nf; k++) {
            String f = fields[k].toLowerCase(Locale.ROOT);
            if (f.equals("x")) ix = k; else if (f.equals("y")) iy = k; else if (f.equals("z")) iz = k;
            else if (f.equals("rgb") || f.equals("rgba")) ic = k; else if (f.equals("intensity")) ii = k;
            off[k] = rs; col[k] = cols; rs += size[k] * count[k]; cols += count[k];
        }
        if (ix < 0 || iy < 0 || iz < 0) throw new IOException("PCD bez x y z");
        fileCount = pts; int st = stride(pts, max);
        alloc((int) (pts / st + 2), ic >= 0, ii >= 0);
        int[] tt = new int[nf];
        for (int k = 0; k < nf; k++) tt[k] = type[k] == 'F' ? (size[k] == 8 ? 7 : 6) : type[k] == 'U' ? (size[k] == 1 ? 1 : size[k] == 2 ? 3 : 5) : (size[k] == 1 ? 0 : size[k] == 2 ? 2 : 4);
        float imx = ii >= 0 && type[ii] != 'F' ? (size[ii] == 1 ? 255 : size[ii] == 2 ? 65535 : 1) : 1;
        if (data.equals("ascii")) {
            long k = 0;
            while ((ln = line(is)) != null) {
                if (ln.trim().isEmpty()) continue;
                if ((k++ % st) != 0) continue;
                String[] t = ln.trim().split("\\s+"); if (t.length < cols) continue;
                double x = num(t[col[ix]]), y = num(t[col[iy]]), z = num(t[col[iz]]);
                int cc = 0;
                if (ic >= 0) {
                    String cs = t[col[ic]];
                    int bits = type[ic] == 'F' ? Float.floatToRawIntBits(Float.parseFloat(cs)) : (int) Long.parseLong(cs);
                    cc = 0xFF000000 | bits & 0xFFFFFF;
                }
                add(x, y, z, cc, ii >= 0 ? (float) (num(t[col[ii]]) / imx) : 0);
                if ((k & 0xFFFF) == 0 && pr != null && !pr.step("Čtu body", (double) k / pts)) throw new IOException("zrušeno");
            }
        } else if (data.equals("binary")) {
            byte[] rec = new byte[rs];
            for (long k = 0; k < pts; k++) {
                if (k % st != 0) { long sk = Math.min(st - k % st, pts - k); skipFully(is, sk * rs); k += sk - 1; continue; }
                fully(is, rec, rs);
                double x = val(rec, off[ix], tt[ix], true), y = val(rec, off[iy], tt[iy], true), z = val(rec, off[iz], tt[iz], true);
                add(x, y, z, ic >= 0 ? 0xFF000000 | i32(rec, off[ic], true) & 0xFFFFFF : 0, ii >= 0 ? (float) (val(rec, off[ii], tt[ii], true) / imx) : 0);
                if ((k & 0xFFFF) == 0 && pr != null && !pr.step("Čtu body", (double) k / pts)) throw new IOException("zrušeno");
            }
        } else if (data.equals("binary_compressed")) {
            byte[] h8 = new byte[8]; fully(is, h8, 8);
            int csz = i32(h8, 0, true), usz = i32(h8, 4, true);
            byte[] cd = new byte[csz]; fully(is, cd, csz);
            byte[] ud = lzf(cd, usz);
            // rozložení po polích: nejdřív všechna x, pak všechna y, … (každé pole size·count·pts bajtů)
            long[] fo = new long[nf]; long acc = 0;
            for (int k = 0; k < nf; k++) { fo[k] = acc; acc += (long) size[k] * count[k] * pts; }
            for (int k = 0; k < pts; k += st) {
                double x = val(ud, (int) (fo[ix] + (long) k * size[ix] * count[ix]), tt[ix], true);
                double y = val(ud, (int) (fo[iy] + (long) k * size[iy] * count[iy]), tt[iy], true);
                double z = val(ud, (int) (fo[iz] + (long) k * size[iz] * count[iz]), tt[iz], true);
                int cc = ic >= 0 ? 0xFF000000 | i32(ud, (int) (fo[ic] + (long) k * size[ic] * count[ic]), true) & 0xFFFFFF : 0;
                float it = ii >= 0 ? (float) (val(ud, (int) (fo[ii] + (long) k * size[ii] * count[ii]), tt[ii], true) / imx) : 0;
                add(x, y, z, cc, it);
            }
        } else throw new IOException("PCD: neznámé DATA " + data);
        if (in != null) normIntensity();
    }
    /** Dekomprese LZF (PCL binary_compressed). */
    static byte[] lzf(byte[] in, int outLen) throws IOException {
        byte[] out = new byte[outLen]; int ip = 0, op = 0;
        while (ip < in.length) {
            int ctrl = in[ip++] & 0xFF;
            if (ctrl < 32) {
                int len = ctrl + 1;
                if (op + len > outLen || ip + len > in.length) throw new IOException("LZF: poškozená data");
                System.arraycopy(in, ip, out, op, len); ip += len; op += len;
            } else {
                int len = ctrl >> 5;
                int ref = op - ((ctrl & 0x1f) << 8) - 1;
                if (len == 7) len += in[ip++] & 0xFF;
                ref -= in[ip++] & 0xFF;
                len += 2;
                if (ref < 0 || op + len > outLen) throw new IOException("LZF: poškozená data");
                for (int k = 0; k < len; k++) out[op++] = out[ref++];
            }
        }
        return out;
    }

    // ---------- LAS
    void readLas(InputStream is, int max, Progress pr) throws IOException {
        byte[] hd = new byte[375]; is.mark(400);
        int got = 0; while (got < 227) { int r = is.read(hd, got, hd.length - got); if (r < 0) break; got += r; }
        is.reset();
        int vmaj = hd[24], vmin = hd[25];
        int hsize = u16(hd, 94, true); long dataOff = i32(hd, 96, true) & 0xFFFFFFFFL;
        int pfmt = hd[104] & 0xFF, rlen = u16(hd, 105, true);
        if ((pfmt & 0xC0) != 0) throw new IOException("LAZ (komprimované LAS) zatím neumím – ulož sken jako LAS, PLY, PCD nebo XYZ.");
        long cnt = i32(hd, 107, true) & 0xFFFFFFFFL;
        if (vmaj == 1 && vmin >= 4 && got >= 255) { long c64 = (i32(hd, 247, true) & 0xFFFFFFFFL) | ((long) i32(hd, 251, true) << 32); if (c64 > 0) cnt = c64; }
        double sx = val(hd, 131, 7, true), sy = val(hd, 139, 7, true), sz = val(hd, 147, 7, true);
        double qx = val(hd, 155, 7, true), qy = val(hd, 163, 7, true), qz = val(hd, 171, 7, true);
        format = "LAS " + vmaj + "." + vmin + " (formát bodů " + pfmt + ")";
        int co = pfmt == 2 ? 20 : pfmt == 3 || pfmt == 5 ? 28 : pfmt == 7 || pfmt == 8 || pfmt == 10 ? 30 : -1;
        skipFully(is, dataOff);
        fileCount = cnt; int st = stride(cnt, max);
        alloc((int) (cnt / st + 2), co >= 0, true);
        byte[] rec = new byte[rlen]; int shift = -1; int seen = 0, cmax = 0;
        List<int[]> pend = co >= 0 ? new ArrayList<int[]>() : null;   // barvy prvních bodů, než se pozná 8/16 bitů
        for (long k = 0; k < cnt; k++) {
            if (k % st != 0) { long sk = Math.min(st - k % st, cnt - k); skipFully(is, sk * rlen); k += sk - 1; continue; }
            fully(is, rec, rlen);
            double x = i32(rec, 0, true) * sx + qx, y = i32(rec, 4, true) * sy + qy, z = i32(rec, 8, true) * sz + qz;
            float it = u16(rec, 12, true) / 65535f;
            int cc = 0;
            if (co >= 0 && co + 6 <= rlen) {
                int r = u16(rec, co, true), g = u16(rec, co + 2, true), b = u16(rec, co + 4, true);
                if (shift < 0) {
                    cmax = Math.max(cmax, Math.max(r, Math.max(g, b))); seen++;
                    pend.add(new int[] { n, r, g, b });
                    if (seen >= 3000) { shift = cmax > 255 ? 8 : 0; flushPend(pend, shift); }
                } else cc = rgb(r >> shift, g >> shift, b >> shift);
            }
            add(x, y, z, cc, it);
            if ((k & 0xFFFF) == 0 && pr != null && !pr.step("Čtu body", (double) k / cnt)) throw new IOException("zrušeno");
        }
        if (shift < 0 && pend != null) flushPend(pend, cmax > 255 ? 8 : 0);
        if (in != null) { float mx = 0; for (int i = 0; i < n; i++) mx = Math.max(mx, in[i]); if (mx == 0) in = null; else if (mx < 0.2f) for (int i = 0; i < n; i++) in[i] = Math.min(1, in[i] / mx); }
    }
    void flushPend(List<int[]> pend, int shift) { for (int[] q : pend) if (q[0] < n) c[q[0]] = rgb(q[1] >> shift, q[2] >> shift, q[3] >> shift); pend.clear(); }

    // ---------- XYZ / TXT / CSV / PTS
    void readXyz(InputStream is, long len, int max, Progress pr) throws IOException {
        format = "text XYZ";
        long est = Math.max(1, len / 30); int st = stride(est, max);
        boolean init = false; int ncol = 0; long k = 0, bytes = 0;
        String ln;
        while ((ln = line(is)) != null) {
            bytes += ln.length() + 1;
            String t0 = ln.trim(); if (t0.isEmpty() || t0.startsWith("#") || t0.startsWith("//")) continue;
            String[] t = t0.split("[\\s,;]+");
            if (!init) {
                if (t.length == 1) continue;                                   // PTS: první řádek = počet bodů
                try { Double.parseDouble(t[0]); } catch (NumberFormatException ex) { continue; }   // hlavička CSV
                ncol = t.length; init = true;
                alloc((int) Math.min(est / st + 1024, 50000000), ncol >= 6, ncol == 4 || ncol >= 7);
            }
            if (t.length < 3) continue;
            if ((k++ % st) != 0) continue;
            try {
                double x = Double.parseDouble(t[0]), y = Double.parseDouble(t[1]), z = Double.parseDouble(t[2]);
                int cc = 0; float it = 0;
                if (ncol == 4) it = Float.parseFloat(t[3]);
                else if (ncol >= 7 && t.length >= 7) { it = Float.parseFloat(t[3]); cc = col3(t[4], t[5], t[6]); }
                else if (ncol >= 6 && t.length >= 6) cc = col3(t[3], t[4], t[5]);
                add(x, y, z, cc, it);
            } catch (NumberFormatException ex) { }
            if ((k & 0xFFFF) == 0 && pr != null && !pr.step("Čtu body", Math.min(1, (double) bytes / len))) throw new IOException("zrušeno");
        }
        fileCount = k;
        if (in != null) {
            float mx = 0; for (int i = 0; i < n; i++) mx = Math.max(mx, Math.abs(in[i]));
            if (mx > 1) for (int i = 0; i < n; i++) in[i] = Math.abs(in[i]) / (mx > 255 ? (mx > 4096 ? mx : 4095) : 255);
            else if (mx > 0 && mx < 0.05f) for (int i = 0; i < n; i++) in[i] /= mx;
        }
    }
    static int col3(String a, String b, String c) {
        double r = Double.parseDouble(a), g = Double.parseDouble(b), bl = Double.parseDouble(c);
        if (r <= 1 && g <= 1 && bl <= 1 && (a.contains(".") || b.contains(".") || c.contains("."))) { r *= 255; g *= 255; bl *= 255; }
        else if (r > 255 || g > 255 || bl > 255) { r /= 257; g /= 257; bl /= 257; }
        return rgb((int) r, (int) g, (int) bl);
    }

    // ================================================================= zápis
    /** Uloží živé body všech mračen (s jejich umístěním) do jednoho binárního PLY. */
    public static long writePly(File f, List<PointCloud> cl, Progress pr) throws IOException {
        PointCloud a = cl.get(0);
        double sx = a.ox, sy = a.oy, sz = a.oz;
        long tot = 0; boolean col = false, inten = true;
        for (PointCloud q : cl) { tot += q.alive(); if (q.c != null) col = true; if (q.in == null) inten = false; }
        boolean dbl = Math.abs(sx) > 50000 || Math.abs(sy) > 50000 || Math.abs(sz) > 50000;
        File tmp = new File(f.getPath() + ".part");
        OutputStream os = new BufferedOutputStream(new FileOutputStream(tmp), 1 << 16);
        try {
            String t = dbl ? "double" : "float";
            String hdr = "ply\nformat binary_little_endian 1.0\ncomment MAROS mracno bodu\nelement vertex " + tot + "\nproperty " + t + " x\nproperty " + t + " y\nproperty " + t + " z\n"
                    + (col ? "property uchar red\nproperty uchar green\nproperty uchar blue\n" : "") + (inten ? "property float intensity\n" : "") + "end_header\n";
            os.write(hdr.getBytes("US-ASCII"));
            int rs = (dbl ? 24 : 12) + (col ? 3 : 0) + (inten ? 4 : 0);
            byte[] buf = new byte[rs * 4096]; int bp = 0; double[] w = new double[3]; long done = 0;
            for (PointCloud q : cl) {
                for (int i = 0; i < q.n; i++) {
                    if (q.del[i] != 0) continue;
                    q.world(i, dbl ? 0 : sx, dbl ? 0 : sy, dbl ? 0 : sz, w);
                    if (dbl) { for (int k = 0; k < 3; k++) { long v = Double.doubleToLongBits(w[k]); putI(buf, bp, (int) v); putI(buf, bp + 4, (int) (v >>> 32)); bp += 8; } }
                    else for (int k = 0; k < 3; k++) { putI(buf, bp, Float.floatToIntBits((float) w[k])); bp += 4; }
                    if (col) { int cc = q.c != null ? q.c[i] : 0xFFB0B0B0; buf[bp++] = (byte) (cc >> 16); buf[bp++] = (byte) (cc >> 8); buf[bp++] = (byte) cc; }
                    if (inten) { putI(buf, bp, Float.floatToIntBits(q.in[i])); bp += 4; }
                    if (bp == buf.length) { os.write(buf, 0, bp); bp = 0; }
                    if ((++done & 0xFFFF) == 0 && pr != null && !pr.step("Ukládám", (double) done / tot)) throw new IOException("zrušeno");
                }
            }
            os.write(buf, 0, bp);
        } finally { os.close(); }
        if (f.exists() && !f.delete()) throw new IOException("nejde přepsat " + f.getName());
        if (!tmp.renameTo(f)) throw new IOException("nejde uložit " + f.getName());
        return tot;
    }
    /**
     * Místo do paměti rovnou do souboru PLY (stahování celých velkých mračen – omezuje jen místo v telefonu).
     * Souřadnice float od prvního bodu (jako {@link #writePly}), barva a intenzita, počet bodů se dopíše na konci.
     */
    public static class PlySink extends PointCloud {
        final File f, tmp; OutputStream os; byte[] buf = new byte[31 * 8192]; int bp; boolean col, inten, dbl; long cnt; final long maxBytes; long hdrLen; int rs;
        public PlySink(File f, long maxBytes) { this.f = f; tmp = new File(f.getPath() + ".part"); this.maxBytes = maxBytes; }
        @Override void alloc(int cap, boolean col, boolean inten) {
            this.col = col; this.inten = inten; n = 0;
        }
        /** Hlavička až u prvního bodu: velké (zeměpisné) souřadnice jako double, jinak float – vždy absolutně. */
        void open(double x, double y, double z) {
            dbl = Math.abs(x) > 50000 || Math.abs(y) > 50000 || Math.abs(z) > 50000;
            rs = (dbl ? 24 : 12) + (col ? 3 : 0) + (inten ? 4 : 0);
            try { os = new BufferedOutputStream(new FileOutputStream(tmp), 1 << 16); byte[] h = header(0).getBytes("US-ASCII"); hdrLen = h.length; os.write(h); }
            catch (IOException e) { throw new RuntimeException(e); }
        }
        String header(long count) {
            return "ply\nformat binary_little_endian 1.0\ncomment MAROS mracno bodu (stazeno cele)\nelement vertex " + String.format(java.util.Locale.US, "%012d", count)
                    + (dbl ? "\nproperty double x\nproperty double y\nproperty double z\n" : "\nproperty float x\nproperty float y\nproperty float z\n") + (col ? "property uchar red\nproperty uchar green\nproperty uchar blue\n" : "") + (inten ? "property float intensity\n" : "") + "end_header\n";
        }
        @Override void add(double x, double y, double z, int cc, float it) {
            if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(z) || Double.isInfinite(x) || Double.isInfinite(y) || Double.isInfinite(z)) return;
            if (first) { first = false; open(x, y, z); }
            if (hdrLen + (cnt + 1) * rs > maxBytes) return;                         // místo v telefonu došlo: dál nepsat
            if (dbl) { double[] q = { x, y, z }; for (int k = 0; k < 3; k++) { long v = Double.doubleToLongBits(q[k]); putI(buf, bp, (int) v); putI(buf, bp + 4, (int) (v >>> 32)); bp += 8; } }
            else { putI(buf, bp, Float.floatToIntBits((float) x)); putI(buf, bp + 4, Float.floatToIntBits((float) y)); putI(buf, bp + 8, Float.floatToIntBits((float) z)); bp += 12; }
            if (col) { buf[bp++] = (byte) (cc >> 16); buf[bp++] = (byte) (cc >> 8); buf[bp++] = (byte) cc; }
            if (inten) { putI(buf, bp, Float.floatToIntBits(it)); bp += 4; }
            if (bp > buf.length - 40) { try { os.write(buf, 0, bp); } catch (IOException e) { throw new RuntimeException(e); } bp = 0; }
            cnt++; n = (int) Math.min(Integer.MAX_VALUE, cnt);
        }
        @Override void normIntensity() { }
        @Override void finish() {
            try {
                if (os == null) open(0, 0, 0);
                os.write(buf, 0, bp); bp = 0; os.close();
                java.io.RandomAccessFile r = new java.io.RandomAccessFile(tmp, "rw"); try { r.seek(0); r.write(header(cnt).getBytes("US-ASCII")); } finally { r.close(); }
                if (f.exists()) f.delete();
                if (!tmp.renameTo(f)) throw new IOException("nejde uložit " + f);
            } catch (IOException e) { tmp.delete(); throw new RuntimeException(e); }
        }
        public long count() { return cnt; }
        public void abort() { try { if (os != null) os.close(); } catch (IOException e) { } tmp.delete(); }
    }

    static void putI(byte[] b, int o, int v) { b[o] = (byte) v; b[o + 1] = (byte) (v >> 8); b[o + 2] = (byte) (v >> 16); b[o + 3] = (byte) (v >> 24); }

    // ================================================================= prostorová mřížka (seřazené klíče buněk)
    /** Buňky velikosti cell nad body (sx,sy,sz-relativní světové souřadnice v pts); klíče seřazené, idx = pořadí bodů. */
    public static final class Grid {
        public double cell, x0, y0, z0; public long[] key; public int[] idx; public int m;
        public float[] pts;
        public Grid(float[] pts, int m, double cell) {
            this.pts = pts; this.m = m; this.cell = cell;
            double a = Double.MAX_VALUE, b = Double.MAX_VALUE, c = Double.MAX_VALUE;
            for (int i = 0; i < m; i++) { a = Math.min(a, pts[3 * i]); b = Math.min(b, pts[3 * i + 1]); c = Math.min(c, pts[3 * i + 2]); }
            x0 = a; y0 = b; z0 = c;
            key = new long[m]; idx = new int[m];
            for (int i = 0; i < m; i++) { key[i] = k(cx(pts[3 * i]), cy(pts[3 * i + 1]), cz(pts[3 * i + 2])); idx[i] = i; }
            sort(key, idx, 0, m - 1);
        }
        int cx(double v) { return (int) Math.min(2097151, Math.max(0, Math.floor((v - x0) / cell))); }
        int cy(double v) { return (int) Math.min(2097151, Math.max(0, Math.floor((v - y0) / cell))); }
        int cz(double v) { return (int) Math.min(2097151, Math.max(0, Math.floor((v - z0) / cell))); }
        static long k(int x, int y, int z) { return ((long) x << 42) | ((long) y << 21) | z; }
        /** První index v key s klíčem ≥ q. */
        int lower(long q) { int lo = 0, hi = m; while (lo < hi) { int md = (lo + hi) >>> 1; if (key[md] < q) lo = md + 1; else hi = md; } return lo; }
        /** Počet bodů v buňce. */
        public int count(int x, int y, int z) { if (x < 0 || y < 0 || z < 0) return 0; long q = k(x, y, z); int a = lower(q); int b = a; while (b < m && key[b] == q) b++; return b - a; }
        /** Nejbližší bod do vzdálenosti maxD (index do pts), −1 = žádný. */
        public int nearest(double x, double y, double z, double maxD) {
            int ix = (int) Math.floor((x - x0) / cell), iy = (int) Math.floor((y - y0) / cell), iz = (int) Math.floor((z - z0) / cell);
            double best = maxD * maxD; int bi = -1;
            for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) for (int dz = -1; dz <= 1; dz++) {
                int X = ix + dx, Y = iy + dy, Z = iz + dz;
                if (X < 0 || Y < 0 || Z < 0 || X > 2097151 || Y > 2097151 || Z > 2097151) continue;
                long q = k(X, Y, Z);
                for (int j = lower(q); j < m && key[j] == q; j++) {
                    int i = idx[j]; double ex = pts[3 * i] - x, ey = pts[3 * i + 1] - y, ez = pts[3 * i + 2] - z, d = ex * ex + ey * ey + ez * ez;
                    if (d < best) { best = d; bi = i; }
                }
            }
            return bi;
        }
    }
    /** Řazení dvojic (klíč, index) podle klíče – quicksort + vkládání. */
    static void sort(long[] a, int[] b, int lo, int hi) {
        while (hi - lo > 16) {
            int md = (lo + hi) >>> 1;
            if (a[md] < a[lo]) sw(a, b, md, lo); if (a[hi] < a[lo]) sw(a, b, hi, lo); if (a[hi] < a[md]) sw(a, b, hi, md);
            long pv = a[md]; int i = lo, j = hi;
            while (i <= j) { while (a[i] < pv) i++; while (a[j] > pv) j--; if (i <= j) { sw(a, b, i, j); i++; j--; } }
            if (j - lo < hi - i) { sort(a, b, lo, j); lo = i; } else { sort(a, b, i, hi); hi = j; }
        }
        for (int i = lo + 1; i <= hi; i++) { long v = a[i]; int w = b[i], j = i - 1; while (j >= lo && a[j] > v) { a[j + 1] = a[j]; b[j + 1] = b[j]; j--; } a[j + 1] = v; b[j + 1] = w; }
    }
    static void sw(long[] a, int[] b, int i, int j) { long t = a[i]; a[i] = a[j]; a[j] = t; int u = b[i]; b[i] = b[j]; b[j] = u; }

    /** Živé body (místní souřadnice) a jejich indexy. */
    int[] aliveIdx() { int[] r = new int[alive()]; int k = 0; for (int i = 0; i < n; i++) if (del[i] == 0) r[k++] = i; return r; }
    float[] gather(int[] ix) { float[] r = new float[ix.length * 3]; for (int k = 0; k < ix.length; k++) { r[3 * k] = p[3 * ix[k]]; r[3 * k + 1] = p[3 * ix[k] + 1]; r[3 * k + 2] = p[3 * ix[k] + 2]; } return r; }

    // ================================================================= úpravy (vrací počet smazaných bodů; krok = číslo pro Zpět)
    /** Zředění mřížkou: v každé krychli o hraně cell zůstane jeden bod (nejblíž středu krychle). */
    public int voxelThin(double cell, int step) {
        int[] ix = aliveIdx(); if (ix.length == 0) return 0;
        Grid g = new Grid(gather(ix), ix.length, cell);
        int removed = 0, j = 0;
        while (j < g.m) {
            int e = j; while (e < g.m && g.key[e] == g.key[j]) e++;
            int best = -1; double bd = Double.MAX_VALUE;
            for (int q = j; q < e; q++) {
                int i = g.idx[q];
                double cxx = (Math.floor((g.pts[3 * i] - g.x0) / cell) + 0.5) * cell + g.x0, cyy = (Math.floor((g.pts[3 * i + 1] - g.y0) / cell) + 0.5) * cell + g.y0, czz = (Math.floor((g.pts[3 * i + 2] - g.z0) / cell) + 0.5) * cell + g.z0;
                double d = sq(g.pts[3 * i] - cxx) + sq(g.pts[3 * i + 1] - cyy) + sq(g.pts[3 * i + 2] - czz);
                if (d < bd) { bd = d; best = i; }
            }
            for (int q = j; q < e; q++) { int i = g.idx[q]; if (i != best) { del[ix[i]] = (byte) step; removed++; } }
            j = e;
        }
        return removed;
    }
    static double sq(double v) { return v * v; }
    /** Průměrná vzdálenost sousedních bodů (odhad z hustoty v mřížce). */
    public double spacing() {
        float[] b = bounds(true); int m = alive(); if (m < 2) return 0.01;
        double vol = Math.max(1e-9, (b[3] - b[0] + 1e-3) * (b[4] - b[1] + 1e-3) * (b[5] - b[2] + 1e-3));
        double cell = Math.cbrt(vol / m) * 4;
        int[] ix = aliveIdx(); if (ix.length > 200000) { int[] s2 = new int[200000]; for (int k = 0; k < s2.length; k++) s2[k] = ix[(int) ((long) k * ix.length / s2.length)]; ix = s2; }
        Grid g = new Grid(gather(ix), ix.length, cell);
        long occ = 0; int j = 0, cells = 0;
        while (j < g.m) { int e = j; while (e < g.m && g.key[e] == g.key[j]) e++; occ += e - j; cells++; j = e; }
        double perCell = (double) occ / Math.max(1, cells) * ((double) alive() / ix.length);
        return cell / Math.sqrt(Math.max(1, perCell));                     // body leží hlavně na plochách: ~ hrana / √(bodů v buňce)
    }
    /** Odstranění šumu: bod s méně než minN sousedy v okolí (27 buněk velikosti r) se smaže. */
    public int removeNoise(double r, int minN, int step) {
        int[] ix = aliveIdx(); if (ix.length == 0) return 0;
        Grid g = new Grid(gather(ix), ix.length, r);
        int removed = 0;
        for (int i = 0; i < g.m; i++) {
            int X = g.cx(g.pts[3 * i]), Y = g.cy(g.pts[3 * i + 1]), Z = g.cz(g.pts[3 * i + 2]);
            int cnt = 0;
            for (int dx = -1; dx <= 1 && cnt <= minN; dx++) for (int dy = -1; dy <= 1 && cnt <= minN; dy++) for (int dz = -1; dz <= 1 && cnt <= minN; dz++) cnt += g.count(X + dx, Y + dy, Z + dz);
            if (cnt - 1 < minN) { del[ix[i]] = (byte) step; removed++; }
        }
        return removed;
    }
    /** Smaže body, jejichž průmět (mvp 4×4 po sloupcích, scéna) padne do masky obrazovky (inside=true) nebo mimo ni (inside=false). */
    public int maskDelete(float[] mvp, boolean[] mask, int mw, int mh, boolean inside, int step, double sx, double sy, double sz) {
        float[] mm = mulM(mvp, modelMatrix(sx, sy, sz)); int removed = 0;
        for (int i = 0; i < n; i++) {
            if (del[i] != 0) continue;
            float x = p[3 * i], y = p[3 * i + 1], z = p[3 * i + 2];
            float cw = mm[3] * x + mm[7] * y + mm[11] * z + mm[15];
            boolean in2 = false;
            if (cw > 1e-6f) {
                float px = (mm[0] * x + mm[4] * y + mm[8] * z + mm[12]) / cw, py = (mm[1] * x + mm[5] * y + mm[9] * z + mm[13]) / cw;
                int u = (int) ((px * 0.5f + 0.5f) * mw), v = (int) ((0.5f - py * 0.5f) * mh);
                in2 = u >= 0 && v >= 0 && u < mw && v < mh && mask[v * mw + u];
            }
            if (in2 == inside) { del[i] = (byte) step; removed++; }
        }
        return removed;
    }
    public int undo(int step) { int k = 0; for (int i = 0; i < n; i++) if (del[i] == step) { del[i] = 0; k++; } return k; }
    /** Trvale vyhodí smazané body (před uložením nebo když dojdou čísla kroků). */
    public void compact() {
        int k = 0;
        for (int i = 0; i < n; i++) if (del[i] == 0) { p[3 * k] = p[3 * i]; p[3 * k + 1] = p[3 * i + 1]; p[3 * k + 2] = p[3 * i + 2]; if (c != null) c[k] = c[i]; if (in != null) in[k] = in[i]; k++; }
        n = k; p = java.util.Arrays.copyOf(p, 3 * n); if (c != null) c = java.util.Arrays.copyOf(c, n); if (in != null) in = java.util.Arrays.copyOf(in, n); del = new byte[n];
    }
    /** Maska obrazovky z mnohoúhelníku (laso) – vyplnění po řádcích, sudý-lichý. */
    public static boolean[] polyMask(float[] xs, float[] ys, int np, int w, int h) {
        boolean[] m = new boolean[w * h]; float[] cr = new float[np];
        for (int y = 0; y < h; y++) {
            float yc = y + 0.5f; int k = 0;
            for (int i = 0, j = np - 1; i < np; j = i++) {
                if ((ys[i] > yc) != (ys[j] > yc)) cr[k++] = xs[i] + (yc - ys[i]) / (ys[j] - ys[i]) * (xs[j] - xs[i]);
            }
            java.util.Arrays.sort(cr, 0, k);
            for (int q = 0; q + 1 < k; q += 2) { int a = Math.max(0, (int) Math.ceil(cr[q] - 0.5f)), b = Math.min(w - 1, (int) Math.floor(cr[q + 1] - 0.5f)); for (int x = a; x <= b; x++) m[y * w + x] = true; }
        }
        return m;
    }
    static float[] mulM(float[] a, float[] b) {
        float[] r = new float[16];
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { float s = 0; for (int k = 0; k < 4; k++) s += a[k * 4 + i] * b[j * 4 + k]; r[j * 4 + i] = s; }
        return r;
    }

    // ================================================================= ICP (bod–bod, Hornova metoda s kvaterniony)
    public static final class IcpResult { public double rms, inliers; public int iters, pairs; public double[] R, t; }
    /**
     * Doladí umístění mračna src na mračna dst (jen živé body). maxD = počáteční vzdálenost dvojic (m), postupně se zmenšuje.
     * Vrací přírůstek (už aplikovaný na src.R/t).
     */
    public static IcpResult icp(PointCloud src, List<PointCloud> dst, double maxD, int iters, Progress pr) {
        double sx = src.ox, sy = src.oy, sz = src.oz; double[] w = new double[3];
        int tot = 0; for (PointCloud q : dst) tot += q.alive();
        if (tot == 0) return null;
        int dmax = 400000, dst2 = Math.max(1, tot / dmax + (tot % dmax > 0 ? 1 : 0));
        float[] D = new float[(tot / dst2 + 2) * 3]; int m = 0, cnt = 0;
        for (PointCloud q : dst) for (int i = 0; i < q.n; i++) if (q.del[i] == 0 && (cnt++ % dst2) == 0) { q.world(i, sx, sy, sz, w); D[3 * m] = (float) w[0]; D[3 * m + 1] = (float) w[1]; D[3 * m + 2] = (float) w[2]; m++; }
        int sa = src.alive(), smax = 40000, sst = Math.max(1, sa / smax);
        double[] S = new double[(sa / sst + 2) * 3]; int ns = 0; cnt = 0;
        for (int i = 0; i < src.n; i++) if (src.del[i] == 0 && (cnt++ % sst) == 0) { src.world(i, sx, sy, sz, w); S[3 * ns] = w[0]; S[3 * ns + 1] = w[1]; S[3 * ns + 2] = w[2]; ns++; }
        double[] Rt = { 1, 0, 0, 0, 1, 0, 0, 0, 1 }, tt = { 0, 0, 0 };
        IcpResult res = new IcpResult(); double d = maxD; Grid g = null; double gCell = -1;
        for (int it = 0; it < iters; it++) {
            if (pr != null && !pr.step("Doladění ICP", (double) it / iters)) break;
            if (g == null || d < gCell * 0.6) { g = new Grid(D, m, d); gCell = d; }
            double[] P = new double[ns * 3], Q = new double[ns * 3]; int k = 0; double err = 0;
            for (int i = 0; i < ns; i++) {
                double x = Rt[0] * S[3 * i] + Rt[1] * S[3 * i + 1] + Rt[2] * S[3 * i + 2] + tt[0];
                double y = Rt[3] * S[3 * i] + Rt[4] * S[3 * i + 1] + Rt[5] * S[3 * i + 2] + tt[1];
                double z = Rt[6] * S[3 * i] + Rt[7] * S[3 * i + 1] + Rt[8] * S[3 * i + 2] + tt[2];
                int j = g.nearest(x, y, z, d); if (j < 0) continue;
                P[3 * k] = x; P[3 * k + 1] = y; P[3 * k + 2] = z; Q[3 * k] = D[3 * j]; Q[3 * k + 1] = D[3 * j + 1]; Q[3 * k + 2] = D[3 * j + 2];
                err += sq(x - D[3 * j]) + sq(y - D[3 * j + 1]) + sq(z - D[3 * j + 2]); k++;
            }
            res.pairs = k; res.iters = it + 1; res.inliers = (double) k / Math.max(1, ns); res.rms = k > 0 ? Math.sqrt(err / k) : Double.NaN;
            if (k < 6) break;
            double[][] Rp = horn(P, Q, k);
            Rt = mul3(Rp[0], Rt);
            tt = new double[] { Rp[0][0] * tt[0] + Rp[0][1] * tt[1] + Rp[0][2] * tt[2] + Rp[1][0], Rp[0][3] * tt[0] + Rp[0][4] * tt[1] + Rp[0][5] * tt[2] + Rp[1][1], Rp[0][6] * tt[0] + Rp[0][7] * tt[1] + Rp[0][8] * tt[2] + Rp[1][2] };
            double step = Math.abs(Rp[1][0]) + Math.abs(Rp[1][1]) + Math.abs(Rp[1][2]) + Math.abs(Rp[0][1]) + Math.abs(Rp[0][2]) + Math.abs(Rp[0][5]);
            if (it > 3 && res.rms < d * 0.25) d = Math.max(d * 0.7, res.rms * 2.5 + 1e-4);
            if (step < 1e-6 && it > 8) break;
        }
        src.applyWorld(Rt, tt, sx, sy, sz);
        res.R = Rt; res.t = tt;
        return res;
    }
    /** Optimální rotace a posun P→Q (Horn 1987): vrací {R[9], t[3]}. */
    static double[][] horn(double[] P, double[] Q, int k) {
        double px = 0, py = 0, pz = 0, qx = 0, qy = 0, qz = 0;
        for (int i = 0; i < k; i++) { px += P[3 * i]; py += P[3 * i + 1]; pz += P[3 * i + 2]; qx += Q[3 * i]; qy += Q[3 * i + 1]; qz += Q[3 * i + 2]; }
        px /= k; py /= k; pz /= k; qx /= k; qy /= k; qz /= k;
        double Sxx = 0, Sxy = 0, Sxz = 0, Syx = 0, Syy = 0, Syz = 0, Szx = 0, Szy = 0, Szz = 0;
        for (int i = 0; i < k; i++) {
            double a = P[3 * i] - px, b = P[3 * i + 1] - py, c = P[3 * i + 2] - pz, x = Q[3 * i] - qx, y = Q[3 * i + 1] - qy, z = Q[3 * i + 2] - qz;
            Sxx += a * x; Sxy += a * y; Sxz += a * z; Syx += b * x; Syy += b * y; Syz += b * z; Szx += c * x; Szy += c * y; Szz += c * z;
        }
        double[][] N = {
            { Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx },
            { Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz },
            { Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy },
            { Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz } };
        double[] q = maxEigen4(N);
        double w = q[0], x = q[1], y = q[2], z = q[3];
        double[] R = { w * w + x * x - y * y - z * z, 2 * (x * y - w * z), 2 * (x * z + w * y),
                       2 * (x * y + w * z), w * w - x * x + y * y - z * z, 2 * (y * z - w * x),
                       2 * (x * z - w * y), 2 * (y * z + w * x), w * w - x * x - y * y + z * z };
        double[] t = { qx - (R[0] * px + R[1] * py + R[2] * pz), qy - (R[3] * px + R[4] * py + R[5] * pz), qz - (R[6] * px + R[7] * py + R[8] * pz) };
        return new double[][] { R, t };
    }
    /** Vlastní vektor největšího vlastního čísla symetrické 4×4 (Jacobiho metoda). */
    static double[] maxEigen4(double[][] A0) {
        double[][] A = new double[4][4], V = new double[4][4];
        for (int i = 0; i < 4; i++) { for (int j = 0; j < 4; j++) A[i][j] = A0[i][j]; V[i][i] = 1; }
        for (int sweep = 0; sweep < 60; sweep++) {
            double off = 0; for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) off += A[i][j] * A[i][j];
            if (off < 1e-22) break;
            for (int pI = 0; pI < 4; pI++) for (int qI = pI + 1; qI < 4; qI++) {
                if (Math.abs(A[pI][qI]) < 1e-300) continue;
                double th = (A[qI][qI] - A[pI][pI]) / (2 * A[pI][qI]);
                double t = Math.signum(th) / (Math.abs(th) + Math.sqrt(th * th + 1)); if (th == 0) t = 1;
                double cs = 1 / Math.sqrt(t * t + 1), sn = t * cs;
                for (int k = 0; k < 4; k++) { double akp = A[k][pI], akq = A[k][qI]; A[k][pI] = cs * akp - sn * akq; A[k][qI] = sn * akp + cs * akq; }
                for (int k = 0; k < 4; k++) { double apk = A[pI][k], aqk = A[qI][k]; A[pI][k] = cs * apk - sn * aqk; A[qI][k] = sn * apk + cs * aqk; }
                for (int k = 0; k < 4; k++) { double vkp = V[k][pI], vkq = V[k][qI]; V[k][pI] = cs * vkp - sn * vkq; V[k][qI] = sn * vkp + cs * vkq; }
            }
        }
        int b = 0; for (int i = 1; i < 4; i++) if (A[i][i] > A[b][b]) b = i;
        double[] q = { V[0][b], V[1][b], V[2][b], V[3][b] };
        double L = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]); for (int i = 0; i < 4; i++) q[i] /= L;
        return q;
    }

    // ================================================================= rychlé info o souboru (bez čtení bodů)
    public static String headerInfo(File f) {
        try {
            InputStream is = new BufferedInputStream(new FileInputStream(f), 8192);
            try {
                byte[] h = new byte[400]; int got = 0; while (got < h.length) { int r = is.read(h, got, h.length - got); if (r < 0) break; got += r; }
                String s = new String(h, 0, got, "ISO-8859-1");
                if (s.startsWith("LASF")) { long c = i32(h, 107, true) & 0xFFFFFFFFL; if (h[25] >= 4 && got > 255) { long c64 = (i32(h, 247, true) & 0xFFFFFFFFL) | ((long) i32(h, 251, true) << 32); if (c64 > 0) c = c64; } return fmtCount(c) + " bodů · LAS"; }
                java.util.regex.Matcher m = java.util.regex.Pattern.compile("element vertex (\\d+)").matcher(s);
                if (s.startsWith("ply") && m.find()) return fmtCount(Long.parseLong(m.group(1))) + " bodů · PLY";
                m = java.util.regex.Pattern.compile("POINTS (\\d+)").matcher(s);
                if (m.find()) return fmtCount(Long.parseLong(m.group(1))) + " bodů · PCD";
            } finally { is.close(); }
        } catch (IOException e) { }
        return String.format(Locale.US, "%.1f MB", f.length() / 1048576.0);
    }
    public static String fmtCount(long c) { return c >= 1000000 ? String.format(Locale.US, "%.1f mil.", c / 1e6) : c >= 1000 ? String.format(Locale.US, "%.0f tis.", c / 1e3) : String.valueOf(c); }

    static byte[] readAll(InputStream is) throws IOException { ByteArrayOutputStream bo = new ByteArrayOutputStream(); byte[] b = new byte[1 << 16]; int r; while ((r = is.read(b)) > 0) bo.write(b, 0, r); return bo.toByteArray(); }
}
