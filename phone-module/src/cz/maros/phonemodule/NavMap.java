package cz.maros.phonemodule;

/**
 * Pripravena navigacni mapa patra (ciste Java, spolecne pro operatora i modul).
 * Mrizka w x h bunek po res m, levy dolni roh (x0, y0) v m; radek j = y0 + j*res (sever nahoru).
 * Hodnoty: 0 = neznamo, 1 = volno, 2 = stena (pevna prekazka pro LiDAR), 3 = zakazana zona (geofence, LiDAR ji nevidi).
 * Prenos: text "w,h,res,x0,y0;RLE" kde RLE = "hodnota*pocet" oddelene carkou.
 */
public final class NavMap {

    public static final byte UNKNOWN = 0, FREE = 1, WALL = 2, FENCE = 3;

    public int w, h;
    public double res, x0, y0;
    public byte[] c;

    public NavMap(int w, int h, double res, double x0, double y0) {
        this.w = Math.max(1, w); this.h = Math.max(1, h); this.res = res; this.x0 = x0; this.y0 = y0;
        c = new byte[this.w * this.h];
    }

    public NavMap copy() { NavMap m = new NavMap(w, h, res, x0, y0); System.arraycopy(c, 0, m.c, 0, c.length); return m; }

    public int ix(double x) { return (int) Math.floor((x - x0) / res); }
    public int iy(double y) { return (int) Math.floor((y - y0) / res); }
    public double cx(int i) { return x0 + (i + 0.5) * res; }
    public double cy(int j) { return y0 + (j + 0.5) * res; }

    public byte get(int i, int j) { return i < 0 || j < 0 || i >= w || j >= h ? UNKNOWN : c[j * w + i]; }
    public byte at(double x, double y) { return get(ix(x), iy(y)); }
    public void set(int i, int j, byte v) { if (i >= 0 && j >= 0 && i < w && j < h) c[j * w + i] = v; }

    public int count(byte v) { int n = 0; for (byte b : c) if (b == v) n++; return n; }

    // ------------------------------------------------------------ kresleni (editor)

    /** Kruh polomeru r [m] kolem (x, y). keep: hodnoty, ktere se neprepisuji (napr. stena pri kresleni volna); -1 = vse. */
    public void disc(double x, double y, double r, byte v, int keep) {
        int i0 = ix(x - r), i1 = ix(x + r), j0 = iy(y - r), j1 = iy(y + r);
        for (int j = Math.max(0, j0); j <= Math.min(h - 1, j1); j++)
            for (int i = Math.max(0, i0); i <= Math.min(w - 1, i1); i++) {
                double dx = cx(i) - x, dy = cy(j) - y;
                if (dx * dx + dy * dy > r * r + res * res * 0.25) continue;
                if (keep >= 0 && c[j * w + i] == keep) continue;
                c[j * w + i] = v;
            }
    }

    /** Usecka tloustky th [m]. */
    public void line(double ax, double ay, double bx, double by, double th, byte v, int keep) {
        double L = Math.hypot(bx - ax, by - ay);
        int n = Math.max(1, (int) Math.ceil(L / (res * 0.5)));
        for (int k = 0; k <= n; k++) disc(ax + (bx - ax) * k / n, ay + (by - ay) * k / n, Math.max(res * 0.5, th / 2), v, keep);
    }

    /** Vyplneny mnohouhelnik {x0, y0, x1, y1, ...}. */
    public void poly(double[] p, byte v) {
        if (p.length < 6) return;
        for (int j = 0; j < h; j++) {
            double y = cy(j);
            for (int i = 0; i < w; i++) if (inPoly(p, cx(i), y)) c[j * w + i] = v;
        }
    }

    public static boolean inPoly(double[] p, double x, double y) {
        boolean in = false;
        for (int i = 0, k = p.length / 2 - 1; i < p.length / 2; k = i++) {
            double xi = p[i * 2], yi = p[i * 2 + 1], xk = p[k * 2], yk = p[k * 2 + 1];
            if ((yi > y) != (yk > y) && x < (xk - xi) * (y - yi) / (yk - yi) + xi) in = !in;
        }
        return in;
    }

    // ------------------------------------------------------------ cisteni

    /**
     * Vycisteni: osamele shluky sten mensi nez minWall bunek (sum, nohy zidli) -> volno, kdyz je kolem volno;
     * male diry neznama uvnitr volna (do 4 sousedu volno) -> volno. Vraci pocet zmenenych bunek.
     */
    public int clean(int minWall) {
        int changed = 0;
        int[] lab = new int[w * h];
        int[] stack = new int[w * h];
        int id = 0;
        for (int s = 0; s < c.length; s++) {
            if (c[s] != WALL || lab[s] != 0) continue;
            id++;
            int sp = 0, n = 0, freeAround = 0, other = 0;
            stack[sp++] = s; lab[s] = id;
            int[] cells = new int[Math.min(minWall + 1, c.length)];
            boolean big = false;
            while (sp > 0) {
                int q = stack[--sp];
                if (n < cells.length) cells[n] = q;
                n++;
                if (n > minWall) big = true;
                int qi = q % w, qj = q / w;
                for (int dj = -1; dj <= 1; dj++) for (int di = -1; di <= 1; di++) {
                    if (di == 0 && dj == 0) continue;
                    int ni = qi + di, nj = qj + dj;
                    if (ni < 0 || nj < 0 || ni >= w || nj >= h) continue;
                    int r = nj * w + ni;
                    if (c[r] == WALL) { if (lab[r] == 0) { lab[r] = id; stack[sp++] = r; } }
                    else if (c[r] == FREE) freeAround++;
                    else other++;
                }
            }
            if (!big && freeAround > other * 2) { for (int k = 0; k < n && k < cells.length; k++) c[cells[k]] = FREE; changed += n; }
        }
        byte[] o = c.clone();
        for (int j = 1; j < h - 1; j++) for (int i = 1; i < w - 1; i++) {
            int s = j * w + i;
            if (o[s] != UNKNOWN) continue;
            int f = (o[s - 1] == FREE ? 1 : 0) + (o[s + 1] == FREE ? 1 : 0) + (o[s - w] == FREE ? 1 : 0) + (o[s + w] == FREE ? 1 : 0);
            if (f >= 3) { c[s] = FREE; changed++; }
        }
        return changed;
    }

    /** Volna oblast dostupna z bodu (x, y) (vyplneni po volnych bunkach) – oddeli vnitrek budovy od okoli. */
    public boolean[] reach(double x, double y) {
        boolean[] r = new boolean[w * h];
        int s = iy(y) * w + ix(x);
        if (ix(x) < 0 || iy(y) < 0 || ix(x) >= w || iy(y) >= h || c[s] == WALL || c[s] == FENCE) return r;
        int[] st = new int[w * h];
        int sp = 0;
        st[sp++] = s; r[s] = true;
        while (sp > 0) {
            int q = st[--sp], qi = q % w, qj = q / w;
            int[] nb = { qi > 0 ? q - 1 : -1, qi < w - 1 ? q + 1 : -1, qj > 0 ? q - w : -1, qj < h - 1 ? q + w : -1 };
            for (int t : nb) if (t >= 0 && !r[t] && c[t] == FREE) { r[t] = true; st[sp++] = t; }
        }
        return r;
    }

    // ------------------------------------------------------------ prenos

    public String encode() {
        StringBuilder b = new StringBuilder(64 + c.length / 8);
        b.append(w).append(',').append(h).append(',').append(fmt(res)).append(',').append(fmt(x0)).append(',').append(fmt(y0)).append(';');
        int i = 0;
        boolean firstRun = true;
        while (i < c.length) {
            int j = i;
            while (j < c.length && c[j] == c[i]) j++;
            if (!firstRun) b.append(',');
            b.append(c[i]);
            if (j - i > 1) b.append('*').append(j - i);
            firstRun = false;
            i = j;
        }
        return b.toString();
    }

    private static String fmt(double v) { return String.valueOf(Math.round(v * 10000) / 10000.0); }

    public static NavMap decode(String s) {
        int semi = s.indexOf(';');
        if (semi < 0) throw new IllegalArgumentException("mapa: chybí hlavička");
        String[] hd = s.substring(0, semi).split(",");
        int w = Integer.parseInt(hd[0].trim()), h = Integer.parseInt(hd[1].trim());
        if (w <= 0 || h <= 0 || (long) w * h > 4000000) throw new IllegalArgumentException("mapa: neplatná velikost " + w + "×" + h);
        NavMap m = new NavMap(w, h, Double.parseDouble(hd[2]), Double.parseDouble(hd[3]), Double.parseDouble(hd[4]));
        if (!(m.res > 0.005 && m.res < 1)) throw new IllegalArgumentException("mapa: neplatné rozlišení");
        int k = 0;
        String body = s.substring(semi + 1);
        int p = 0, L = body.length();
        while (p < L && k < m.c.length) {
            int e = body.indexOf(',', p);
            if (e < 0) e = L;
            String tok = body.substring(p, e);
            p = e + 1;
            if (tok.length() == 0) continue;
            int st = tok.indexOf('*');
            byte v = (byte) Integer.parseInt(st < 0 ? tok : tok.substring(0, st));
            int n = st < 0 ? 1 : Integer.parseInt(tok.substring(st + 1));
            if (v < 0 || v > 3) v = 0;
            for (int q = 0; q < n && k < m.c.length; q++) m.c[k++] = v;
        }
        return m;
    }
}
