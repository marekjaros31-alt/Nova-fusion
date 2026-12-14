package cz.maros.phonemodule.operator;

import java.util.Iterator;
import java.util.LinkedHashMap;

/**
 * Mrizka vysek terenu pro dlazdici mapy (lvl, tx, ty) s m x m polickami: pocita se jednou a drzi v pameti,
 * prepocita se jen, dokud nebyla vsechna vyskova data nactena a mezitim pribyla nova. Setri tisice dotazu za snimek.
 */
public final class TerrainGrid {
    private static final int MAX = 1500;
    private final DemCache dem;
    private final LinkedHashMap<Long, Object[]> lru = new LinkedHashMap<Long, Object[]>(256, 0.75f, true);

    public TerrainGrid(DemCache d) { dem = d; }

    /** Vysky [m n. m.] (m+1)^2 bodu po radcich od severozapadu; NaN = data zatim nejsou. */
    public float[] get(int lvl, int tx, int ty, int m) {
        long key = ((long) lvl << 52) | ((long) m << 46) | ((long) tx << 23) | (ty & 0x7FFFFF);
        Object[] g = lru.get(key);
        if (g != null && ((Boolean) g[1] || (Integer) g[2] == dem.version)) return (float[]) g[0];
        float[] h = g != null ? (float[]) g[0] : new float[(m + 1) * (m + 1)];
        double s = 256.0 * Math.pow(2, DemCache.Z - lvl);
        boolean all = true;
        for (int j = 0; j <= m; j++) for (int i = 0; i <= m; i++) {
            double v = dem.heightWorld((tx + i / (double) m) * s, (ty + j / (double) m) * s);
            h[j * (m + 1) + i] = (float) v;
            if (Double.isNaN(v)) all = false;
        }
        lru.put(key, new Object[] { h, all, dem.version });
        if (lru.size() > MAX) { Iterator<Long> it = lru.keySet().iterator(); it.next(); it.remove(); }
        return h;
    }

    /** Jas svahu (0..1) v bode mrizky: L = velikost dlazdice v m, (lx, ly, lz) = smer ke svetlu. */
    public static double light(float[] h, int m, int i, int j, double L, double fill, double lx, double ly, double lz) {
        int w = m + 1;
        double c = h[j * w + i];
        if (Double.isNaN(c)) return 0.85;
        double cell = L / m;
        double hl = i > 0 ? h[j * w + i - 1] : c, hr = i < m ? h[j * w + i + 1] : c, hu = j > 0 ? h[(j - 1) * w + i] : c, hd = j < m ? h[(j + 1) * w + i] : c;
        if (Double.isNaN(hl)) hl = c; if (Double.isNaN(hr)) hr = c; if (Double.isNaN(hu)) hu = c; if (Double.isNaN(hd)) hd = c;
        double ge = (hr - hl) / ((i > 0 && i < m ? 2 : 1) * cell), gn = (hu - hd) / ((j > 0 && j < m ? 2 : 1) * cell);
        double len = Math.sqrt(ge * ge + gn * gn + 1);
        return (-ge * lx - gn * ly + lz) / len;
    }
}
