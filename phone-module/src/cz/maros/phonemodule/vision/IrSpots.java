package cz.maros.phonemodule.vision;

/**
 * Jasné body (IR LED, maják) v obraze ve stupních šedi – stejný algoritmus jako firmware kamery (ir_spots.h):
 * skupiny sousedních pixelů nad prahem minPeak (4-okolí), těžiště vážené jasem nad prahem, velké plochy (okno, slunce) se vyřadí,
 * zůstanou body nejvýš rel pod nejjasnější LED (ne pod oknem), nejvýš max bodů podle síly. Souřadnice normalizované 0..1.
 */
public final class IrSpots {
    private IrSpots() { }

    /** Bod: x, y (0..1), plocha [px], špička jasu, síla (součet vah). */
    public static final class Spot { public float x, y; public int area, peak; public float weight; }

    private static int[] lab = new int[0], stack = new int[0];

    /** @param maxAreaFrac největší plocha bodu jako podíl obrazu (např. 0.02 = 2 %). */
    public static synchronized Spot[] detect(int[] g, int w, int h, int minPeak, int rel, double maxAreaFrac, int max) {
        int n = w * h, mx = 0;
        for (int i = 0; i < n; i++) if (g[i] > mx) mx = g[i];
        if (mx < minPeak) return new Spot[0];
        int thr = minPeak;
        if (lab.length < n) { lab = new int[n]; stack = new int[n]; }
        java.util.Arrays.fill(lab, 0, n, 0);
        int maxArea = Math.max(1, (int) (maxAreaFrac * n));
        Spot[] best = new Spot[max]; int nb = 0, id = 0;
        for (int s = 0; s < n; s++) {
            if (lab[s] != 0 || g[s] < thr) continue;
            id++;
            int sp = 0; stack[sp++] = s; lab[s] = id;
            double sw = 0; int area = 0, peak = 0, bx0 = w, by0 = h, bx1 = -1, by1 = -1;
            while (sp > 0) {
                int p = stack[--sp], x = p % w, y = p / w, v = g[p];
                sw += v - thr + 1; area++; if (v > peak) peak = v;
                if (x < bx0) bx0 = x; if (x > bx1) bx1 = x; if (y < by0) by0 = y; if (y > by1) by1 = y;
                if (x > 0 && lab[p - 1] == 0 && g[p - 1] >= thr) { lab[p - 1] = id; stack[sp++] = p - 1; }
                if (x < w - 1 && lab[p + 1] == 0 && g[p + 1] >= thr) { lab[p + 1] = id; stack[sp++] = p + 1; }
                if (y > 0 && lab[p - w] == 0 && g[p - w] >= thr) { lab[p - w] = id; stack[sp++] = p - w; }
                if (y < h - 1 && lab[p + w] == 0 && g[p + w] >= thr) { lab[p + w] = id; stack[sp++] = p + w; }
            }
            if (area > maxArea) continue;                                   // velká jasná plocha – není to LED
            int lo = thr / 2; double cw = 0, sx = 0, sy = 0;               // těžiště z okolí ±2 px včetně okraje světla (přesnější u malých LED)
            for (int y = Math.max(0, by0 - 2); y <= Math.min(h - 1, by1 + 2); y++)
                for (int x = Math.max(0, bx0 - 2); x <= Math.min(w - 1, bx1 + 2); x++) {
                    int v = g[y * w + x]; if (v <= lo) continue;
                    int l = lab[y * w + x]; if (l != 0 && l != id) continue;
                    double wt = v - lo; cw += wt; sx += wt * (x + 0.5); sy += wt * (y + 0.5);
                }
            Spot o = new Spot(); o.x = (float) (sx / cw / w); o.y = (float) (sy / cw / h); o.area = area; o.peak = peak; o.weight = (float) sw;
            // zařadit podle síly (nejvýš max)
            int k;
            if (nb < max) k = nb++;
            else { if (best[max - 1].weight >= o.weight) continue; k = max - 1; }
            best[k] = o;
            while (k > 0 && best[k - 1].weight < best[k].weight) { Spot t = best[k - 1]; best[k - 1] = best[k]; best[k] = t; k--; }
        }
        int top = 0; for (int i = 0; i < nb; i++) top = Math.max(top, best[i].peak);   // slabé odlesky pod nejjasnější LED pryč
        int k = 0; for (int i = 0; i < nb; i++) if (best[i].peak + rel >= top) best[k++] = best[i];
        Spot[] out = new Spot[k]; System.arraycopy(best, 0, out, 0, k); return out;
    }

    /** Body z UDP zprávy kamery: {"cam":"…","t":ms,"n":2,"p":[[x,y,plocha,špička],…]} (x, y 0..1). null = jiná zpráva. */
    public static Spot[] parse(String js) {
        try {
            org.json.JSONObject o = new org.json.JSONObject(js);
            if (!o.has("p")) return null;
            org.json.JSONArray a = o.getJSONArray("p");
            Spot[] r = new Spot[Math.min(a.length(), 16)];
            for (int i = 0; i < r.length; i++) {
                org.json.JSONArray q = a.getJSONArray(i);
                Spot s = new Spot(); s.x = (float) q.getDouble(0); s.y = (float) q.getDouble(1);
                s.area = q.length() > 2 ? q.getInt(2) : 0; s.peak = q.length() > 3 ? q.getInt(3) : 0;
                if (!(s.x >= 0 && s.x <= 1 && s.y >= 0 && s.y <= 1)) return null;
                r[i] = s;
            }
            return r;
        } catch (Exception e) { return null; }
    }
}
