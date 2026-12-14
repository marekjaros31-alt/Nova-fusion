package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;

/**
 * Popis ulozenych vrstev v korenove slozce map: MAROS-mapy.json (strojove) a CTI-ME.txt (pro cloveka).
 * Data se ukladaji podle ID vrstvy – zmena kodu (dalsi zdroj, jiny pocet vrstev, jine zpracovani) stara data
 * zachova: nova vrstva = nova slozka, zrusena vrstva = slozka zustane (panel Data ji ukaze jako nepouzivanou).
 */
public final class MapManifest {
    private MapManifest() { }

    public static final int FORMAT = 1;

    static String name(String id) {
        if ("osm".equals(id)) return "Mapa OpenStreetMap";
        if ("esri".equals(id)) return "Letecké snímky Esri";
        if ("cuzk".equals(id)) return "Ortofoto ČÚZK";
        if ("ov".equals(id)) return "Přehledové (oddálené) dlaždice";
        if ("terr".equals(id)) return "Výškový terén (Terrarium)";
        return null;
    }

    public static void write(File root) {
        try {
            JSONObject o = new JSONObject();
            o.put("format", "MAROS mapy " + FORMAT);
            o.put("schema", "XYZ / Web Mercator (EPSG:3857), stejné jako tile.openstreetmap.org: <z>/<x>/<y>, y od severu");
            JSONArray l = new JSONArray();
            for (TileCache.Source s : TileCache.SOURCES) {
                JSONObject q = new JSONObject();
                q.put("id", s.id); q.put("name", name(s.id)); q.put("folder", "tiles/" + s.id + "/<z>/<x>/<y>.img");
                q.put("type", "raster"); q.put("maxZoom", s.maxZoom); q.put("attribution", s.attribution);
                q.put("content", "PNG nebo JPEG podle zdroje (přípona .img)");
                l.put(q);
            }
            l.put(new JSONObject().put("id", "ov").put("name", name("ov")).put("folder", "tiles/ov/<zdroj>/<z>/<x>/<y>.jpg").put("type", "raster-derived")
                    .put("content", "zmenšeniny složené z nejpodrobnějších dlaždic v telefonu (dají se kdykoli smazat, složí se znovu)"));
            l.put(new JSONObject().put("id", "terr").put("name", name("terr")).put("folder", "tiles/terr/" + DemCache.Z + "/<x>/<y>.img").put("type", "dem")
                    .put("content", "Terrarium PNG: výška = R*256 + G + B/256 − 32768 m"));
            l.put(new JSONObject().put("id", "osm-vector").put("name", "Budovy, silnice a koleje").put("folder", "osm/" + OsmLayer.Z + "_<x>_<y>.bin + osm/raw/" + OsmLayer.Z + "_<x>_<y>.json.gz").put("type", "vector")
                    .put("content", ".bin = zpracovaná data pro kreslení; raw = původní odpověď Overpass API (nový kód z ní data přepočítá bez stahování)"));
            o.put("layers", l);
            o.put("updated", System.currentTimeMillis());
            save(new File(root, "MAROS-mapy.json"), o.toString(2));
            save(new File(root, "CTI-ME.txt"),
                    "MAROS – offline mapová data operátora\n\n"
                    + "tiles/<vrstva>/<z>/<x>/<y>.img  dlaždice XYZ (osm = mapa, esri / cuzk = letecké snímky)\n"
                    + "tiles/ov/…                      zmenšeniny pro oddálení (lze smazat, vzniknou znovu)\n"
                    + "tiles/terr/15/<x>/<y>.img       výškový terén (Terrarium PNG)\n"
                    + "osm/15_<x>_<y>.bin              budovy, silnice, koleje (zpracované)\n"
                    + "osm/raw/15_<x>_<y>.json.gz      původní odpověď Overpass API\n\n"
                    + "Data jsou podle ID vrstvy: nová verze aplikace je použije bez nového stahování.\n"
                    + "Celou složku lze zkopírovat na jiný telefon (panel Data › Úložiště map) nebo zálohovat na PC.\n"
                    + "Popis vrstev pro programy: MAROS-mapy.json\n");
        } catch (Throwable ignored) { }
    }

    private static void save(File f, String s) throws Exception {
        f.getParentFile().mkdirs();
        File tmp = new File(f.getPath() + ".tmp");
        FileOutputStream o = new FileOutputStream(tmp);
        try { o.write(s.getBytes("UTF-8")); } finally { o.close(); }
        tmp.renameTo(f);
    }
}
