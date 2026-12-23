package cz.maros.phonemodule.operator;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.util.zip.Inflater;

/**
 * Jednopásmový GeoTIFF z ArcGIS ImageServer (exportImage): výšky float32 / int16 / uint16 / int32, pruhy i dlaždice,
 * komprese žádná / LZW / Deflate / PackBits, prediktor 1 (žádný), 2 (rozdíly celých čísel), 3 (rozdíly bajtů float).
 */
public final class TiffReader {
    public int w, h; public float[] data;                        // řádek 0 = sever

    public static TiffReader read(byte[] b) throws IOException {
        if (b.length < 8) throw new IOException("TIFF: krátký soubor");
        boolean le = b[0] == 'I';
        if (!(le || b[0] == 'M') || u16(b, 2, le) != 42) throw new IOException("není TIFF" + (b[0] == '{' ? ": " + new String(b, 0, Math.min(200, b.length), "UTF-8") : ""));
        int ifd = (int) u32(b, 4, le);
        int ne = u16(b, ifd, le);
        long W = 0, H = 0, comp = 1, pred = 1, rps = 0, tw = 0, th = 0; int bps = 32, fmt = 1, spp = 1, planar = 1;
        long[] offs = null, cnts = null;
        for (int i = 0; i < ne; i++) {
            int e = ifd + 2 + i * 12, tag = u16(b, e, le), typ = u16(b, e + 2, le); long cnt = u32(b, e + 4, le);
            long[] v = vals(b, e + 8, typ, cnt, le);
            switch (tag) {
                case 256: W = v[0]; break; case 257: H = v[0]; break; case 258: bps = (int) v[0]; break; case 259: comp = v[0]; break;
                case 273: case 324: offs = v; break; case 279: case 325: cnts = v; break; case 277: spp = (int) v[0]; break;
                case 278: rps = v[0]; break; case 284: planar = (int) v[0]; break; case 317: pred = v[0]; break; case 339: fmt = (int) v[0]; break;
                case 322: tw = v[0]; break; case 323: th = v[0]; break;
                default: break;
            }
        }
        if (offs == null || cnts == null) throw new IOException("TIFF bez dat");
        TiffReader t = new TiffReader(); t.w = (int) W; t.h = (int) H; t.data = new float[t.w * t.h];
        int bpp = bps / 8 * spp;                                 // bere se první pásmo
        boolean tiled = tw > 0;
        int bw = tiled ? (int) tw : t.w, bh = tiled ? (int) th : (int) (rps > 0 ? Math.min(rps, H) : H);
        int across = tiled ? (t.w + bw - 1) / bw : 1;
        for (int k = 0; k < offs.length; k++) {
            byte[] raw = java.util.Arrays.copyOfRange(b, (int) offs[k], (int) Math.min(b.length, offs[k] + cnts[k]));
            int rowsIn = bh, need = bw * rowsIn * bpp;
            byte[] d = comp == 1 ? raw : comp == 5 ? lzw(raw, need) : comp == 8 || comp == 32946 ? inflate(raw, need) : comp == 32773 ? packbits(raw, need) : null;
            if (d == null) throw new IOException("TIFF: nepodporovaná komprese " + comp);
            if (pred == 2) unpred2(d, bw, rowsIn, bps / 8, spp, le);
            else if (pred == 3) d = unpred3(d, bw, rowsIn, bps / 8 * spp);
            int x0 = tiled ? (k % across) * bw : 0, y0 = tiled ? (k / across) * bh : k * bh;
            boolean le2 = pred == 3 ? false : le;                 // prediktor 3 ukládá bajty od nejvyššího
            for (int yy = 0; yy < rowsIn; yy++) {
                int y = y0 + yy; if (y >= t.h) break;
                for (int xx = 0; xx < bw; xx++) {
                    int x = x0 + xx; if (x >= t.w) continue;
                    int o = (yy * bw + xx) * bpp; if (o + bps / 8 > d.length) continue;
                    t.data[y * t.w + x] = sample(d, o, bps, fmt, le2);
                }
            }
        }
        return t;
    }
    static float sample(byte[] d, int o, int bps, int fmt, boolean le) {
        if (fmt == 3) return bps == 64 ? (float) Double.longBitsToDouble(le ? (u32(d, o, true) | (u32(d, o + 4, true) << 32)) : ((u32(d, o, false) << 32) | u32(d, o + 4, false))) : Float.intBitsToFloat((int) u32(d, o, le));
        if (bps == 16) { int v = u16(d, o, le); return fmt == 2 ? (short) v : v; }
        if (bps == 32) { long v = u32(d, o, le); return fmt == 2 ? (int) v : v; }
        return fmt == 2 ? d[o] : d[o] & 0xFF;
    }
    static int u16(byte[] b, int o, boolean le) { return le ? (b[o] & 0xFF) | (b[o + 1] & 0xFF) << 8 : (b[o] & 0xFF) << 8 | (b[o + 1] & 0xFF); }
    static long u32(byte[] b, int o, boolean le) {
        return le ? ((b[o] & 0xFFL) | (b[o + 1] & 0xFFL) << 8 | (b[o + 2] & 0xFFL) << 16 | (b[o + 3] & 0xFFL) << 24)
                  : ((b[o] & 0xFFL) << 24 | (b[o + 1] & 0xFFL) << 16 | (b[o + 2] & 0xFFL) << 8 | (b[o + 3] & 0xFFL));
    }
    static long[] vals(byte[] b, int at, int typ, long cnt, boolean le) {
        int sz = typ == 3 ? 2 : typ == 4 ? 4 : typ == 16 ? 8 : 1;
        int o = sz * cnt <= 4 ? at : (int) u32(b, at, le);
        long[] v = new long[(int) Math.max(1, cnt)];
        for (int i = 0; i < cnt; i++) v[i] = typ == 3 ? u16(b, o + 2 * i, le) : typ == 4 ? u32(b, o + 4 * i, le) : typ == 16 ? u32(b, o + 8 * i, le) : b[o + i] & 0xFF;
        return v;
    }
    static byte[] inflate(byte[] in, int need) throws IOException {
        Inflater f = new Inflater(); f.setInput(in); byte[] out = new byte[Math.max(need, 16)]; int k = 0;
        try { while (!f.finished() && k < out.length) { int r = f.inflate(out, k, out.length - k); if (r == 0 && (f.needsInput() || f.needsDictionary())) break; k += r; } }
        catch (java.util.zip.DataFormatException e) { throw new IOException("TIFF: poškozený Deflate"); }
        finally { f.end(); }
        return out;
    }
    static byte[] packbits(byte[] in, int need) {
        ByteArrayOutputStream o = new ByteArrayOutputStream(need); int i = 0;
        while (i < in.length && o.size() < need) {
            int n = in[i++];
            if (n >= 0) { int l = Math.min(n + 1, in.length - i); o.write(in, i, l); i += l; }
            else if (n != -128 && i < in.length) { byte v = in[i++]; for (int k = 0; k < 1 - n; k++) o.write(v); }
        }
        return o.toByteArray();
    }
    /** TIFF LZW (MSB napřed, kódy 9–12 bitů, 256 vymazat, 257 konec). */
    static byte[] lzw(byte[] in, int need) {
        byte[] out = new byte[Math.max(need, 16)]; int op = 0;
        byte[][] tab = new byte[4096][]; for (int i = 0; i < 256; i++) tab[i] = new byte[] { (byte) i };
        int next = 258, width = 9; long bits = 0; int nb = 0, ip = 0; byte[] prev = null;
        while (true) {
            while (nb < width && ip < in.length) { bits = (bits << 8) | (in[ip++] & 0xFF); nb += 8; }
            if (nb < width) break;
            int code = (int) ((bits >> (nb - width)) & ((1 << width) - 1)); nb -= width;
            if (code == 257) break;
            if (code == 256) { next = 258; width = 9; prev = null; continue; }
            byte[] cur;
            if (code < next && tab[code] != null) cur = tab[code];
            else if (prev != null) { cur = java.util.Arrays.copyOf(prev, prev.length + 1); cur[prev.length] = prev[0]; }
            else break;
            if (op + cur.length > out.length) out = java.util.Arrays.copyOf(out, Math.max(out.length * 2, op + cur.length));
            System.arraycopy(cur, 0, out, op, cur.length); op += cur.length;
            if (prev != null && next < 4096) { byte[] e = java.util.Arrays.copyOf(prev, prev.length + 1); e[prev.length] = cur[0]; tab[next++] = e; }
            prev = cur;
            if (next + 1 >= (1 << width) && width < 12) width++;
        }
        return op == out.length ? out : java.util.Arrays.copyOf(out, Math.max(op, need));
    }
    static void unpred2(byte[] d, int w, int rows, int bytes, int spp, boolean le) {
        for (int y = 0; y < rows; y++) for (int x = 1; x < w; x++) for (int s = 0; s < spp; s++) {
            int o = ((y * w + x) * spp + s) * bytes, p = ((y * w + x - 1) * spp + s) * bytes; if (o + bytes > d.length) return;
            if (bytes == 1) d[o] = (byte) (d[o] + d[p]);
            else if (bytes == 2) { int v = u16(d, o, le) + u16(d, p, le); if (le) { d[o] = (byte) v; d[o + 1] = (byte) (v >> 8); } else { d[o] = (byte) (v >> 8); d[o + 1] = (byte) v; } }
            else { long v = u32(d, o, le) + u32(d, p, le); for (int k = 0; k < 4; k++) d[o + (le ? k : 3 - k)] = (byte) (v >> (8 * k)); }
        }
    }
    /** Prediktor 3: po řádcích rozdíly bajtů, pak přeskládání z pásem bajtů (nejvyšší napřed) zpět na čísla. */
    static byte[] unpred3(byte[] d, int w, int rows, int bytes) {
        byte[] out = new byte[d.length]; int rl = w * bytes;
        for (int y = 0; y < rows; y++) {
            int o = y * rl; if (o + rl > d.length) break;
            for (int i = 1; i < rl; i++) d[o + i] = (byte) (d[o + i] + d[o + i - 1]);
            for (int x = 0; x < w; x++) for (int k = 0; k < bytes; k++) out[o + x * bytes + k] = d[o + k * w + x];
        }
        return out;
    }
}
