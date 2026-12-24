package cz.maros.phonemodule;

import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Černá skříňka jízdy: při každé jízdě (povel podvozku / trasa / SLAM navigace) zapisuje 10× za sekundu jeden řádek JSON
 * se vším, co řízení rozhodlo – poloha a zdroj fúze, kurz, povel před a po pojistkách, hranice, ToF brzda, objíždění,
 * stav trasy. Nový soubor po 30 s klidu; drží posledních keep souborů (MAROS/drivelog/jizda_RRRRMMDD_HHMMSS.jsonl).
 * Přehrává se v simulaci (Plánovač tras → Záznamy jízd). Čistá Java (host test DriveLogTest).
 */
public final class DriveLog {
    public final File dir; public boolean enabled = true; public int keep = 40; public long idleMs = 30000;
    private FileOutputStream out; private String name = ""; private long lastActive, lastWrite; private int lines;

    public DriveLog(File dir) { this.dir = dir; }
    public synchronized String current() { return out == null ? "" : name; }
    public synchronized int lines() { return lines; }

    /** Krok smyčky (~10 Hz): active = něco jede; row = řádek (bez "t", přidá se). */
    public synchronized void tick(boolean active, long nowWall, long now, JSONObject row) {
        if (!enabled) { close(); return; }
        if (active) lastActive = now;
        if (out == null) {
            if (!active) return;
            try {
                dir.mkdirs();
                name = "jizda_" + new java.text.SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new java.util.Date(nowWall)) + ".jsonl";
                out = new FileOutputStream(new File(dir, name), true); lines = 0; prune();
            } catch (Exception e) { out = null; return; }
        }
        if (now - lastActive > idleMs) { close(); return; }
        if (now - lastWrite < 90) return;
        lastWrite = now;
        try { row.put("t", nowWall); out.write((row.toString() + "\n").getBytes("UTF-8")); lines++; if (lines % 20 == 0) out.flush(); }
        catch (Exception e) { close(); }
    }
    public synchronized void close() { if (out != null) { try { out.close(); } catch (Exception ignored) { } out = null; } }
    void prune() {
        File[] f = dir.listFiles(); if (f == null) return;
        List<File> l = new ArrayList<File>(); for (File x : f) if (x.getName().startsWith("jizda_") && x.getName().endsWith(".jsonl")) l.add(x);
        File[] a = l.toArray(new File[0]); Arrays.sort(a);
        for (int i = 0; i < a.length - keep; i++) a[i].delete();
    }
    /** Seznam záznamů (nejnovější první): název, velikost [B]. */
    public synchronized List<String[]> list() {
        List<String[]> o = new ArrayList<String[]>(); File[] f = dir.listFiles(); if (f == null) return o;
        Arrays.sort(f);
        for (int i = f.length - 1; i >= 0; i--) if (f[i].getName().startsWith("jizda_") && f[i].getName().endsWith(".jsonl")) o.add(new String[] { f[i].getName(), String.valueOf(f[i].length()) });
        return o;
    }
    /** Pojistka zastavila povel (chtěl jet, ven šla nula)? */
    public static boolean stopped(JSONObject r) { return r.has("raw") && Math.abs(r.optDouble("raw")) > 0.05 && Math.abs(r.optDouble("out")) < 0.01; }
    /** Čitelný popis řádku záznamu pro přehrávání. */
    public static String describe(JSONObject r) {
        StringBuilder b = new StringBuilder(new java.text.SimpleDateFormat("HH:mm:ss", Locale.US).format(new java.util.Date(r.optLong("t", 0))));
        int src = r.optInt("src"); String[] sn = { "bez fúze", "RTK", "tok", "SLAM", "GPS", "kola" };
        if (r.has("lat")) b.append(String.format(Locale.US, " · %s ±%.2f m", src >= 0 && src < sn.length ? sn[src] : "?", r.optDouble("sig")));
        else b.append(" · bez polohy");
        if (r.has("v")) b.append(String.format(Locale.US, " · %.1f m/s", r.optDouble("v")));
        if (r.has("cmd")) b.append(String.format(Locale.US, " · povel %.2f→%.2f", r.optDouble("raw"), r.optDouble("out")));
        if (stopped(r)) b.append(" ZASTAVENO");
        if (r.has("fence")) b.append(" · hranice: ").append(r.optString("fence"));
        if (r.has("tof")) b.append(" · ").append(r.optString("tof"));
        else if (r.has("td")) b.append(String.format(Locale.US, " · ToF %.2f m", r.optDouble("td")));
        if (r.has("bm")) b.append(" · ").append(r.optString("bm"));
        if (r.has("rm")) b.append(" · ").append(r.optString("rm"));
        else if (r.has("nav") && r.optString("nav").length() > 0) b.append(" · ").append(r.optString("nav"));
        return b.toString();
    }
    /** Soubor záznamu podle jména (jen jizda_*.jsonl v adresáři), null = není. */
    public synchronized File file(String n) {
        if (n == null || !n.matches("jizda_[0-9_]+\\.jsonl")) return null;
        if (n.equals(name) && out != null) { try { out.flush(); } catch (Exception ignored) { } }
        File f = new File(dir, n); return f.isFile() ? f : null;
    }
}
