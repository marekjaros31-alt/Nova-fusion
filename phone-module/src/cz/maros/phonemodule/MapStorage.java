package cz.maros.phonemodule;

import android.content.Context;
import android.content.Intent;
import android.content.SharedPreferences;
import android.os.Environment;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/**
 * Kde lezi mapova data operatora (dlazdice mapy a leteckych snimku, teren, budovy OSM).
 * Ve zvolene korenove slozce je vzdy stejna struktura (viz CTI-ME.txt, ktery se tam zapisuje):
 *   tiles/<id vrstvy>/<z>/<x>/<y>.img   – XYZ dlazdice (PNG/JPEG podle zdroje), id = osm, esri, cuzk …
 *   tiles/ov/…                          – slozene oddalene dlazdice (JPEG)
 *   tiles/terr/15/<x>/<y>.img           – vyskovy teren (Terrarium PNG)
 *   osm/15_<x>_<y>.bin (+ raw/*.json.gz) – budovy, silnice a koleje (puvodni odpoved Overpass zustava)
 * Volby: telefon (soukroma slozka aplikace), telefon – slozka MAROS/mapy (viditelna, prezije odinstalaci),
 * SD karta (slozka aplikace na karte, nebo MAROS/mapy na karte s pristupem ke vsem souborum).
 */
public final class MapStorage {
    private MapStorage() { }

    public static final String PREF = "maps.root";

    public static final class Opt {
        public String name, hint, why;
        public File root;
        public boolean ok;
        public long free = -1;
        public boolean needsAllFiles;
    }

    private static SharedPreferences prefs(Context c) { return c.getSharedPreferences("operator_map", Context.MODE_PRIVATE); }

    /** Korenova slozka map (vychozi = soukroma slozka aplikace, kde data byla i dosud). */
    public static File root(Context c) {
        String p = prefs(c).getString(PREF, null);
        if (p != null) {
            File f = new File(p);
            if ((f.isDirectory() || f.mkdirs()) && f.canWrite()) return f;
        }
        // po přeinstalaci je volba zapomenutá: když už ve viditelné MAROS/mapy (telefon) data jsou a přístup je povolen, vezmi je
        if (p == null && allFiles()) {
            File m = new File(Environment.getExternalStorageDirectory(), "MAROS/mapy");
            String[] in = m.list();
            if (in != null && in.length > 0 && m.canWrite()) { setRoot(c, m); return m; }
        }
        return c.getApplicationContext().getFilesDir();
    }

    public static void setRoot(Context c, File f) { prefs(c).edit().putString(PREF, f.getPath()).commit(); }

    public static boolean allFiles() { return Compat.allFiles(); }

    public static Intent allFilesIntent(Context c) { return Compat.allFilesIntent(c); }

    /** Mozna umisteni (dostupna i nedostupna s duvodem). */
    public static List<Opt> options(Context c) {
        List<Opt> l = new ArrayList<Opt>();
        Opt a = new Opt();
        a.name = "Telefon – složka aplikace";
        a.hint = "soukromá, zůstane při aktualizaci aplikace, smaže se při odinstalaci";
        a.root = c.getApplicationContext().getFilesDir();
        a.ok = true; a.free = free(a.root);
        l.add(a);
        Opt m = new Opt();
        m.name = "Telefon – složka MAROS/mapy";
        m.hint = "viditelná ve správci souborů i z PC přes USB, přežije odinstalaci";
        m.root = new File(Environment.getExternalStorageDirectory(), "MAROS/mapy");
        m.needsAllFiles = true;
        m.ok = allFiles();
        if (!m.ok) m.why = "potřebuje povolit přístup ke všem souborům";
        m.free = free(Environment.getExternalStorageDirectory());
        l.add(m);
        boolean sd = false;
        File[] ext = externalFilesDirs(c);
        for (int i = 1; ext != null && i < ext.length; i++) {
            if (ext[i] == null) continue;
            sd = true;
            String p = ext[i].getPath();
            int k = p.indexOf("/Android/data/");
            File vol = k > 0 ? new File(p.substring(0, k)) : null;
            Opt s = new Opt();
            if (vol != null && allFiles() && vol.canWrite()) {
                s.name = "SD karta – složka MAROS/mapy";
                s.hint = "na kartě " + vol.getName() + ", viditelná, přežije odinstalaci";
                s.root = new File(vol, "MAROS/mapy");
            } else {
                s.name = "SD karta – složka aplikace";
                s.hint = "na kartě" + (vol != null ? " " + vol.getName() : "") + ", smaže se při odinstalaci" + (allFiles() ? "" : " (s přístupem ke všem souborům i MAROS/mapy)");
                s.root = new File(ext[i], "mapy");
            }
            s.ok = true; s.free = free(ext[i]);
            l.add(s);
        }
        if (!sd) {
            Opt s = new Opt();
            s.name = "SD karta";
            s.hint = "není vložená";
            s.why = "SD karta není vložená";
            s.ok = false;
            l.add(s);
        }
        return l;
    }

    private static File[] externalFilesDirs(Context c) {
        try { return (File[]) Context.class.getMethod("getExternalFilesDirs", String.class).invoke(c, (Object) null); }   // API 19+
        catch (Throwable t) { File e = c.getExternalFilesDir(null); return e != null ? new File[] { e } : null; }
    }

    public static long free(File f) {
        try {
            File q = f;
            while (q != null && !q.exists()) q = q.getParentFile();
            if (q == null) return -1;
            android.os.StatFs st = new android.os.StatFs(q.getPath());
            return (long) st.getAvailableBlocks() * st.getBlockSize();
        } catch (Throwable t) { return -1; }
    }

    /** Stejne misto (i pres ruzne zapisy cesty)? */
    public static boolean same(File a, File b) {
        try { return a.getCanonicalPath().equals(b.getCanonicalPath()); } catch (Exception e) { return a.getPath().equals(b.getPath()); }
    }
}
