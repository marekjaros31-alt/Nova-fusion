package cz.maros.phonemodule.operator;

import android.content.Context;

import java.util.ArrayList;
import java.util.List;

/**
 * Spolecne mapove mezipameti (dlazdice, vyskova data, OSM budovy a silnice) pro mapu operatora a simulaci:
 * jedna sada vlaken a jedna pamet bitmap, i kdyz bezi obe obrazovky. Pocita uzivatele, posledni je zastavi.
 */
public final class SharedMaps {
    private SharedMaps() { }

    private static TileCache tiles;
    private static DemCache dem;
    private static OsmLayer osm;
    private static AirTraffic air;
    private static Transit transit;
    private static TerrainGrid grid;
    private static final List<TileCache.Listener> users = new ArrayList<TileCache.Listener>();

    private static final TileCache.Listener fan = new TileCache.Listener() {
        public void onTile() {
            TileCache.Listener[] a;
            synchronized (users) { a = users.toArray(new TileCache.Listener[0]); }
            for (TileCache.Listener l : a) l.onTile();
        }
    };

    public static synchronized void acquire(Context c, TileCache.Listener l) {
        if (tiles == null) {
            Context a = c.getApplicationContext();
            final java.io.File root = cz.maros.phonemodule.MapStorage.root(a);   // telefon / slozka MAROS / SD karta
            tiles = new TileCache(root, a.getCacheDir(), fan);
            dem = new DemCache(root, fan);
            osm = new OsmLayer(root, fan);
            new Thread("maps-manifest") { public void run() { MapManifest.write(root); } }.start();
            air = new AirTraffic(fan);
            transit = new Transit(new Runnable() { public void run() { fan.onTile(); } });
            grid = new TerrainGrid(dem);
        }
        synchronized (users) { if (!users.contains(l)) users.add(l); }
    }

    public static synchronized void release(TileCache.Listener l) {
        boolean last;
        synchronized (users) { users.remove(l); last = users.isEmpty(); }
        if (last && tiles != null) {
            tiles.shutdown(); dem.shutdown(); osm.shutdown(); air.shutdown(); transit.shutdown();
            tiles = null; dem = null; osm = null; air = null; grid = null; transit = null;
        }
    }

    public static synchronized TileCache tiles() { return tiles; }
    public static synchronized DemCache dem() { return dem; }
    public static synchronized OsmLayer osm() { return osm; }
    public static synchronized AirTraffic air() { return air; }
    public static synchronized Transit transit() { return transit; }
    public static synchronized TerrainGrid grid() { return grid; }
}
