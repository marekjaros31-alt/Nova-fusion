package cz.maros.phonemodule;

import android.content.Context;
import android.content.Intent;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.net.Uri;
import android.os.Environment;
import android.os.StatFs;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import cz.maros.phonemodule.http.HttpServer;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.io.RandomAccessFile;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/** SD card / storage access for the web GUI. Only paths under the storage roots are allowed. */
public class FileApi {

    private final Context ctx;
    private volatile List<File> roots = new ArrayList<File>();

    public FileApi(Context ctx) {
        this.ctx = ctx;
        detectRoots();
    }

    private void detectRoots() {
        List<File> found = new ArrayList<File>();
        String[] cand = {
                Environment.getExternalStorageDirectory().getAbsolutePath(),
                "/mnt/sdcard/external_sd", "/mnt/external_sd", "/mnt/extSdCard",
                "/sdcard/external_sd", "/storage/sdcard1", "/mnt/sdcard2", "/mnt/usb_storage"
        };
        List<String> all = new ArrayList<String>();
        for (String c : cand) all.add(c);
        all.addAll(Compat.storageRoots(ctx)); // removable SD cards on Android 4.4+
        all.add("/storage/emulated/0");
        List<String> seen = new ArrayList<String>();
        for (String c : all) {
            try {
                File f = new File(c).getCanonicalFile();
                if (f.isDirectory() && f.canRead() && !seen.contains(f.getPath())) {
                    seen.add(f.getPath());
                    found.add(f);
                }
            } catch (IOException ignored) { }
        }
        roots = found;
    }

    /** Resolves a client path; null if it is outside the allowed roots. */
    public File resolve(String path) {
        List<File> roots = this.roots;
        if (path == null || path.length() == 0) return roots.isEmpty() ? null : roots.get(0);
        try {
            File f = new File(path).getCanonicalFile();
            String p = f.getPath();
            for (File r : roots) {
                String rp = r.getPath();
                if (p.equals(rp) || p.startsWith(rp + "/")) return f;
            }
        } catch (IOException ignored) { }
        return null;
    }

    private boolean isRoot(File f) {
        for (File r : roots) if (r.getPath().equals(f.getPath())) return true;
        return false;
    }

    // ------------------------------------------------------------ JSON

    public JSONArray rootsJson() throws JSONException {
        detectRoots();
        JSONArray a = new JSONArray();
        for (File r : roots) {
            JSONObject o = new JSONObject();
            o.put("path", r.getPath());
            o.put("name", r.getName());
            try {
                StatFs st = new StatFs(r.getPath());
                long bs = st.getBlockSize();
                o.put("free", (long) st.getAvailableBlocks() * bs);
                o.put("total", (long) st.getBlockCount() * bs);
            } catch (Throwable ignored) { }
            a.put(o);
        }
        return a;
    }

    public JSONObject list(File dir) throws JSONException {
        JSONObject o = new JSONObject();
        o.put("path", dir.getPath());
        File parent = dir.getParentFile();
        o.put("parent", isRoot(dir) || parent == null || resolve(parent.getPath()) == null ? "" : parent.getPath());
        JSONArray a = new JSONArray();
        File[] files = dir.listFiles();
        if (files != null) {
            Arrays.sort(files, new Comparator<File>() {
                public int compare(File x, File y) {
                    if (x.isDirectory() != y.isDirectory()) return x.isDirectory() ? -1 : 1;
                    return x.getName().compareToIgnoreCase(y.getName());
                }
            });
            for (File f : files) {
                JSONObject e = new JSONObject();
                e.put("name", f.getName());
                e.put("dir", f.isDirectory());
                if (!f.isDirectory()) e.put("size", f.length());
                e.put("mtime", f.lastModified());
                a.put(e);
            }
        }
        o.put("items", a);
        return o;
    }

    /** Images in the photo folders, newest first. */
    public JSONArray photos() throws JSONException {
        File base = Environment.getExternalStorageDirectory();
        File[] dirs = { new File(base, "DCIM/MAROS"), new File(base, "DCIM/Camera") };
        List<File> all = new ArrayList<File>();
        for (File d : dirs) {
            File[] fs = d.listFiles();
            if (fs == null) continue;
            for (File f : fs) {
                String n = f.getName().toLowerCase(Locale.US);
                if (f.isFile() && (n.endsWith(".jpg") || n.endsWith(".jpeg") || n.endsWith(".png"))) all.add(f);
            }
        }
        final java.util.HashMap<File, Long> tm = new java.util.HashMap<File, Long>();      // casy zachytit pred razenim
        for (File f : all) tm.put(f, f.lastModified());
        java.util.Collections.sort(all, new Comparator<File>() {
            public int compare(File x, File y) {
                long d = tm.get(y) - tm.get(x);
                return d > 0 ? 1 : (d < 0 ? -1 : 0);
            }
        });
        JSONArray a = new JSONArray();
        for (File f : all) {
            JSONObject e = new JSONObject();
            e.put("path", f.getPath());
            e.put("name", f.getName());
            e.put("folder", f.getParentFile().getName());
            e.put("size", f.length());
            e.put("mtime", f.lastModified());
            a.put(e);
        }
        return a;
    }

    // ------------------------------------------------------------ download

    public void download(HttpServer.Request req, HttpServer.Response res, File f, boolean inline) throws IOException {
        long len = f.length();
        long start = 0, end = len - 1;
        boolean partial = false;
        String range = req.headers.get("range");
        if (range != null && range.startsWith("bytes=") && len > 0) {
            String r = range.substring(6);
            int c = r.indexOf(',');
            if (c >= 0) r = r.substring(0, c);
            int dash = r.indexOf('-');
            try {
                if (dash == 0) {
                    long n = Long.parseLong(r.substring(1).trim());
                    start = Math.max(0, len - n);
                } else if (dash > 0) {
                    start = Long.parseLong(r.substring(0, dash).trim());
                    String e = r.substring(dash + 1).trim();
                    if (e.length() > 0) end = Math.min(len - 1, Long.parseLong(e));
                }
                partial = true;
            } catch (NumberFormatException ignored) { }
            if (start > end || start >= len) {
                Map<String, String> h = new HashMap<String, String>();
                h.put("Content-Range", "bytes */" + len);
                res.send(416, "text/plain", new byte[0], h);
                return;
            }
        }
        Map<String, String> h = new HashMap<String, String>();
        h.put("Accept-Ranges", "bytes");
        h.put("Cache-Control", "no-cache");
        String name = f.getName().replace("\"", "_");
        h.put("Content-Disposition", (inline ? "inline" : "attachment") + "; filename=\"" + asciiName(name)
                + "\"; filename*=UTF-8''" + java.net.URLEncoder.encode(name, "UTF-8").replace("+", "%20"));
        long count = end - start + 1;
        if (partial) h.put("Content-Range", "bytes " + start + "-" + end + "/" + len);
        res.head(partial ? 206 : 200, mime(name), count, h);
        if ("HEAD".equals(req.method)) return;
        OutputStream out = res.stream();
        RandomAccessFile raf = new RandomAccessFile(f, "r");
        try {
            raf.seek(start);
            byte[] buf = new byte[32768];
            long left = count;
            while (left > 0) {
                int n = raf.read(buf, 0, (int) Math.min(buf.length, left));
                if (n <= 0) break;
                out.write(buf, 0, n);
                left -= n;
            }
            out.flush();
        } finally {
            raf.close();
        }
    }

    static String asciiName(String s) {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            b.append(c >= 32 && c < 127 ? c : '_');
        }
        return b.toString();
    }

    // ------------------------------------------------------------ upload / modify

    /** Streams the request body into dir/name (via a .part file). */
    public File upload(HttpServer.Request req, File dir, String name) throws IOException {
        if (!validName(name)) throw new IOException("invalid name");
        if (!dir.isDirectory()) throw new IOException("not a directory");
        File target = new File(dir, name);
        if (resolve(target.getPath()) == null) throw new IOException("outside storage");
        try {
            StatFs st = new StatFs(dir.getPath());
            long free = (long) st.getAvailableBlocks() * st.getBlockSize();
            if (req.contentLength > free - 1024 * 1024) throw new IOException("not enough space");
        } catch (IllegalArgumentException ignored) { }
        File part = new File(dir, name + ".part");
        OutputStream out = new FileOutputStream(part);
        long got = 0;
        try {
            byte[] buf = new byte[32768];
            InputStream in = req.body;
            int n;
            while ((n = in.read(buf)) > 0) {
                out.write(buf, 0, n);
                got += n;
            }
        } finally {
            out.close();
        }
        if (got != req.contentLength) {
            part.delete();
            throw new IOException("upload incomplete (" + got + "/" + req.contentLength + ")");
        }
        if (target.exists() && !target.delete()) {
            part.delete();
            throw new IOException("cannot replace " + name);
        }
        if (!part.renameTo(target)) throw new IOException("rename failed");
        String n = name.toLowerCase(Locale.US);
        if (n.endsWith(".jpg") || n.endsWith(".jpeg") || n.endsWith(".png") || n.endsWith(".mp4")) Compat.mediaScan(ctx, target);
        return target;
    }

    public void mkdir(File parent, String name) throws IOException {
        if (!validName(name)) throw new IOException("invalid name");
        File d = new File(parent, name);
        if (!d.mkdirs() && !d.isDirectory()) throw new IOException("mkdir failed");
    }

    public void delete(File f) throws IOException {
        if (isRoot(f)) throw new IOException("cannot delete storage root");
        if (!deleteRec(f)) throw new IOException("delete failed");
    }

    private boolean deleteRec(File f) {
        if (f.isDirectory()) {
            File[] k = f.listFiles();
            if (k != null) for (File c : k) if (!deleteRec(c)) return false;
        }
        return f.delete();
    }

    public File rename(File f, String newName) throws IOException {
        if (!validName(newName)) throw new IOException("invalid name");
        if (isRoot(f)) throw new IOException("cannot rename storage root");
        File t = new File(f.getParentFile(), newName);
        if (t.exists()) throw new IOException("already exists");
        if (!f.renameTo(t)) throw new IOException("rename failed");
        return t;
    }

    static boolean validName(String n) {
        return n != null && n.length() > 0 && n.length() < 200 && !n.contains("/") && !n.contains("\\")
                && !n.equals(".") && !n.equals("..") && !n.contains("\0");
    }

    // ------------------------------------------------------------ thumbnails

    public byte[] thumbnail(File f, int maxSide) throws IOException {
        BitmapFactory.Options o = new BitmapFactory.Options();
        o.inJustDecodeBounds = true;
        BitmapFactory.decodeFile(f.getPath(), o);
        if (o.outWidth <= 0) throw new IOException("not an image");
        int sample = 1;
        while (Math.max(o.outWidth, o.outHeight) / (sample * 2) >= maxSide) sample *= 2;
        BitmapFactory.Options d = new BitmapFactory.Options();
        d.inSampleSize = sample;
        d.inPreferredConfig = Bitmap.Config.RGB_565;
        Bitmap b = BitmapFactory.decodeFile(f.getPath(), d);
        if (b == null) throw new IOException("decode failed");
        try {
            int w = b.getWidth(), h = b.getHeight();
            float s = Math.min(1f, maxSide / (float) Math.max(w, h));
            if (s < 1f) {
                Bitmap sc = Bitmap.createScaledBitmap(b, Math.round(w * s), Math.round(h * s), true);
                if (sc != b) { b.recycle(); b = sc; }
            }
            ByteArrayOutputStream bo = new ByteArrayOutputStream();
            b.compress(Bitmap.CompressFormat.JPEG, 75, bo);
            return bo.toByteArray();
        } finally {
            b.recycle();
        }
    }

    // ------------------------------------------------------------ APK install

    /** Opens the system installer on the phone (the user confirms on the screen). */
    public void installApk(File apk) throws IOException {
        if (!apk.getName().toLowerCase(Locale.US).endsWith(".apk")) throw new IOException("not an apk");
        if (!Compat.canInstall(ctx)) {
            Intent s = Compat.unknownSourcesIntent(ctx);
            if (s != null) {
                s.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK);
                try { ctx.startActivity(s); } catch (Throwable ignored) { }
            }
            throw new IOException("V telefonu povol pro MAROS Phone 'Instalace neznámých aplikací' a zkus to znovu");
        }
        InstallReceiver.last = "probíhá: " + apk.getName();
        Intent status = new Intent(ctx, InstallReceiver.class);
        if (Compat.installSession(ctx, apk, status)) return; // Android 5+
        // Android 2.3 - 4.4: classic installer screen
        apk.setReadable(true, false);
        Intent i = new Intent(Intent.ACTION_VIEW);
        i.setDataAndType(Uri.fromFile(apk), "application/vnd.android.package-archive");
        i.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK);
        ctx.startActivity(i);
    }

    public boolean storageAccess() { return Compat.allFiles(); }

    // ------------------------------------------------------------ mime

    static String mime(String name) {
        String n = name.toLowerCase(Locale.US);
        if (n.endsWith(".jpg") || n.endsWith(".jpeg")) return "image/jpeg";
        if (n.endsWith(".png")) return "image/png";
        if (n.endsWith(".gif")) return "image/gif";
        if (n.endsWith(".bmp")) return "image/bmp";
        if (n.endsWith(".mp4") || n.endsWith(".m4v")) return "video/mp4";
        if (n.endsWith(".3gp")) return "video/3gpp";
        if (n.endsWith(".mp3")) return "audio/mpeg";
        if (n.endsWith(".ogg")) return "audio/ogg";
        if (n.endsWith(".txt") || n.endsWith(".log") || n.endsWith(".csv") || n.endsWith(".yaml")
                || n.endsWith(".yml") || n.endsWith(".ini") || n.endsWith(".cfg")) return "text/plain; charset=utf-8";
        if (n.endsWith(".json")) return "application/json";
        if (n.endsWith(".gpx") || n.endsWith(".xml")) return "application/xml";
        if (n.endsWith(".html") || n.endsWith(".htm")) return "text/html; charset=utf-8";
        if (n.endsWith(".pdf")) return "application/pdf";
        if (n.endsWith(".apk")) return "application/vnd.android.package-archive";
        if (n.endsWith(".zip")) return "application/zip";
        return "application/octet-stream";
    }

    /** Copies an input stream fully (used for assets). */
    static byte[] readAll(InputStream in) throws IOException {
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        byte[] buf = new byte[8192];
        int n;
        while ((n = in.read(buf)) > 0) b.write(buf, 0, n);
        return b.toByteArray();
    }

}
