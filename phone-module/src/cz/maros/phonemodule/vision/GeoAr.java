package cz.maros.phonemodule.vision;

/**
 * GPS body v obraze kamery: poloha robota (lat, lon, alt) a absolutni kurz (kompas) -> pixel bodu, vzdalenost a smer.
 * Mala vzdalenost (do par km): rovinna aproximace kolem robota.
 */
public final class GeoAr {
    public static final class Pt {
        public String name; public double lat, lon, alt = Double.NaN; public int color; public int kind;   // kind: 0 bod trasy, 1 uzel GNSS, 2 vlastni bod
        public Pt(String name, double lat, double lon, double alt, int color, int kind) { this.name = name; this.lat = lat; this.lon = lon; this.alt = alt; this.color = color; this.kind = kind; }
    }

    /** {E, N} [m] bodu vuci (lat0, lon0). */
    public static double[] enu(double lat0, double lon0, double lat, double lon) {
        double kN = 111132.954 - 559.822 * Math.cos(2 * Math.toRadians(lat0)), kE = 111412.84 * Math.cos(Math.toRadians(lat0));
        return new double[] { (lon - lon0) * kE, (lat - lat0) * kN };
    }

    /** Opacne: {lat, lon} bodu posunuteho o (E, N) metru. */
    public static double[] offset(double lat0, double lon0, double E, double N) {
        double kN = 111132.954 - 559.822 * Math.cos(2 * Math.toRadians(lat0)), kE = 111412.84 * Math.cos(Math.toRadians(lat0));
        return new double[] { lat0 + N / kN, lon0 + E / kE };
    }

    /**
     * Umisteni bodu: {u, v, vzdalenost m, smer vuci predku st (+ vpravo), 1 = v obraze / 0 = mimo}.
     * U neznamych vysek se bod klade na zem; u vzdalenych bodu (> 30 m) se kresli na horizont (vyska kamery), at je videt.
     */
    public static double[] place(CamModel cam, double lat0, double lon0, double alt0, double hdgDeg, Pt p) {
        double[] en = enu(lat0, lon0, p.lat, p.lon);
        double h = Math.toRadians(hdgDeg), s = Math.sin(h), c = Math.cos(h);
        double F = en[0] * s + en[1] * c, R = en[0] * c - en[1] * s, dist = Math.hypot(F, R);
        double U = !Double.isNaN(p.alt) && !Double.isNaN(alt0) ? p.alt - alt0 : 0;
        if (dist > 30 && Double.isNaN(p.alt)) U = cam.heightM;          // daleko a bez vysky: na horizont
        double rel = Math.toDegrees(Math.atan2(R, F));
        double[] q = cam.projectBody(F, R, cam.heightM - U);
        boolean in = q != null && q[0] >= 0 && q[0] < cam.w && q[1] >= 0 && q[1] < cam.h;
        return new double[] { q == null ? Double.NaN : q[0], q == null ? Double.NaN : q[1], dist, rel, in ? 1 : 0 };
    }

    public static String distText(double m) { return m < 10 ? String.format(java.util.Locale.US, "%.1f m", m) : m < 1000 ? String.format(java.util.Locale.US, "%.0f m", m) : String.format(java.util.Locale.US, "%.2f km", m / 1000); }
}
