package cz.maros.phonemodule;

import android.content.Context;
import android.os.Environment;
import android.os.StatFs;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Mezipamet mapovych dlazdic v modulu (SD karta: MAROS/tiles/zdroj/z/x/y.img).
 * Kdo mapu otevre (webove GUI v prohlizeci, MAROS Mobile, rezim Operator), uklada sem nactene dlazdice
 * a pri pristim zobrazeni je dostane z modulu, i kdyz nema internet. Limit 500 MB, nejstarsi se mazou.
 */
public class TileStore {

    static final long MAX_BYTES = 500L * 1024 * 1024, MIN_FREE = 50L * 1024 * 1024;
    static final int MAX_TILE = 600 * 1024;
    private final File dir;
    private volatile long bytes = -1, count;

    public TileStore(Context c) {
        File base = Compat.allFiles() ? new File(Environment.getExternalStorageDirectory(), "MAROS/tiles") : null;
        if (base == null || !(base.isDirectory() || base.mkdirs())) {
            File ext = c.getExternalFilesDir(null);
            base = new File(ext != null ? ext : c.getFilesDir(), "tiles");
        }
        dir = base;
    }

    public File dir() { return dir; }

    static boolean validSrc(String s) { return "osm".equals(s) || "cuzk".equals(s) || "esri".equals(s) || "terr".equals(s); }

    File file(String s, int z, int x, int y) {
        if (!validSrc(s) || z < 0 || z > 22) return null;
        int n = 1 << z;
        if (x < 0 || x >= n || y < 0 || y >= n) return null;
        return new File(dir, s + "/" + z + "/" + x + "/" + y + ".img");
    }

    /** MIME typ podle hlavicky dat (jen PNG a JPEG), jinak null. */
    public static String type(byte[] b, int len) {
        if (len > 8 && (b[0] & 0xFF) == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G') return "image/png";
        if (len > 3 && (b[0] & 0xFF) == 0xFF && (b[1] & 0xFF) == 0xD8) return "image/jpeg";
        return null;
    }

    public byte[] read(String s, int z, int x, int y) {
        File f = file(s, z, x, y);
        if (f == null || !f.isFile() || f.length() > MAX_TILE) return null;
        try {
            byte[] b = new byte[(int) f.length()];
            FileInputStream in = new FileInputStream(f);
            try {
                int off = 0, r;
                while (off < b.length && (r = in.read(b, off, b.length - off)) > 0) off += r;
                return off == b.length ? b : null;
            } finally { in.close(); }
        } catch (IOException e) { return null; }
    }

    public boolean write(String s, int z, int x, int y, byte[] b, int len) {
        File f = file(s, z, x, y);
        if (f == null || len <= 0 || len > MAX_TILE || type(b, len) == null) return false;
        if (f.isFile() && f.length() == len) return true;
        try {
            StatFs st = new StatFs(dir.getPath());
            if ((long) st.getAvailableBlocks() * st.getBlockSize() < MIN_FREE) return false;
        } catch (Throwable ignored) { }
        try {
            File d = f.getParentFile();
            if (!d.isDirectory() && !d.mkdirs()) return false;
            File part = new File(d, y + ".part");
            FileOutputStream o = new FileOutputStream(part);
            try { o.write(b, 0, len); } finally { o.close(); }
            if (f.exists()) f.delete();
            if (!part.renameTo(f)) { part.delete(); return false; }
            if (bytes >= 0) { bytes += len; count++; }
            if (bytes > MAX_BYTES) trimAsync();
            return true;
        } catch (IOException e) { return false; }
    }

    public long bytes() { return bytes; }

    public org.json.JSONObject statsJson() {
        org.json.JSONObject o = new org.json.JSONObject();
        try {
            long free = -1;
            try { StatFs st = new StatFs(dir.getPath()); free = (long) st.getAvailableBlocks() * st.getBlockSize(); } catch (Throwable ignored) { }
            o.put("dir", dir.getPath()).put("count", count).put("mb", Math.max(0, bytes) / 1048576.0).put("maxMb", MAX_BYTES >> 20).put("free", free);
        } catch (org.json.JSONException ignored) { }
        return o;
    }
    public long count() { return count; }

    private volatile boolean trimming;

    /** Spocita velikost a pri prekroceni limitu smaze nejstarsi dlazdice (na pozadi). */
    public void trimAsync() {
        if (trimming) return;
        trimming = true;
        new Thread("tiles-trim") {
            public void run() {
                try { trim(dir, MAX_BYTES); } finally { trimming = false; }
            }
        }.start();
    }

    private void trim(File root, long max) {
        List<File> all = new ArrayList<File>();
        collect(root, all, 0);
        long sum = 0;
        for (File f : all) sum += f.length();
        if (sum > max) {
            final java.util.HashMap<File, Long> tm = new java.util.HashMap<File, Long>();   // casy zachytit pred razenim (behem nej se meni)
            for (File f : all) tm.put(f, f.lastModified());
            Collections.sort(all, new Comparator<File>() {
                public int compare(File a, File b) { long x = tm.get(a), y = tm.get(b); return x < y ? -1 : x > y ? 1 : 0; }
            });
            long target = max * 8 / 10;
            for (int i = 0; i < all.size() && sum > target; i++) {
                long l = all.get(i).length();
                if (all.get(i).delete()) sum -= l;
            }
        }
        long n = 0;
        for (File f : all) if (f.exists()) n++;
        count = n;
        bytes = sum;
    }

    private static void collect(File d, List<File> out, int depth) {
        File[] fs = d.listFiles();
        if (fs == null || depth > 5) return;
        for (File f : fs) {
            if (f.isDirectory()) collect(f, out, depth + 1);
            else if (f.getName().endsWith(".part")) f.delete();
            else out.add(f);
        }
    }
}
