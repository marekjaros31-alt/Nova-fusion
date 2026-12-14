package cz.maros.phonemodule.operator;

import java.util.Calendar;
import java.util.Locale;

/**
 * Poloha Slunce a Mesice (azimut od severu po smeru hodin, vyska nad obzorem) a faze Mesice, vychod/zapad.
 * Zjednodusene vzorce (Slunce ~0,01°, Mesic ~0,5°) – na mapu a do simulace bohate staci.
 */
public final class Sky {
    private Sky() { }

    private static final double R = Math.PI / 180;

    /** {azimut, vyska} Slunce [st]; vyska vcetne refrakce. */
    public static double[] sun(long ms, double lat, double lon) {
        double d = ms / 86400000.0 + 2440587.5 - 2451545.0;
        double g = (357.529 + 0.98560028 * d) * R, q = 280.459 + 0.98564736 * d;
        double L = (q + 1.915 * Math.sin(g) + 0.020 * Math.sin(2 * g)) * R, e = (23.439 - 0.00000036 * d) * R;
        double ra = Math.atan2(Math.cos(e) * Math.sin(L), Math.cos(L)), dec = Math.asin(Math.sin(e) * Math.sin(L));
        return azEl(d, ra, dec, lat, lon, 0);
    }

    /** {azimut, vyska, osvetleni 0..1, dorusta (1/0), ekliptikalni delka} Mesice. */
    public static double[] moon(long ms, double lat, double lon) {
        double d = ms / 86400000.0 + 2440587.5 - 2451545.0;
        double L = 218.316 + 13.176396 * d, M = (134.963 + 13.064993 * d) * R, F = (93.272 + 13.229350 * d) * R;
        double D = (297.850 + 12.190749 * d) * R, Ms = (357.529 + 0.98560028 * d) * R;
        double lam = L + 6.289 * Math.sin(M) - 1.274 * Math.sin(M - 2 * D) + 0.658 * Math.sin(2 * D) - 0.186 * Math.sin(Ms)
                - 0.059 * Math.sin(2 * M - 2 * D) - 0.057 * Math.sin(M - 2 * D + Ms) + 0.053 * Math.sin(M + 2 * D) - 0.114 * Math.sin(2 * F);
        double bet = 5.128 * Math.sin(F) + 0.281 * Math.sin(M + F) - 0.278 * Math.sin(F - M) - 0.173 * Math.sin(F - 2 * D);
        double la = lam * R, be = bet * R, e = (23.439 - 0.00000036 * d) * R;
        double ra = Math.atan2(Math.sin(la) * Math.cos(e) - Math.tan(be) * Math.sin(e), Math.cos(la));
        double dec = Math.asin(Math.sin(be) * Math.cos(e) + Math.cos(be) * Math.sin(e) * Math.sin(la));
        double[] ae = azEl(d, ra, dec, lat, lon, 0.95);
        double g = (357.529 + 0.98560028 * d) * R, q = 280.459 + 0.98564736 * d;
        double sunL = q + 1.915 * Math.sin(g) + 0.020 * Math.sin(2 * g);
        double el = ((lam - sunL) % 360 + 360) % 360;
        return new double[] { ae[0], ae[1], (1 - Math.cos(el * R)) / 2, el < 180 ? 1 : 0, lam };
    }

    private static double[] azEl(double d, double ra, double dec, double lat, double lon, double parallax) {
        double gmst = (280.46061837 + 360.98564736629 * d) % 360;
        double H = (gmst + lon) * R - ra, ph = lat * R;
        double alt = Math.asin(Math.sin(ph) * Math.sin(dec) + Math.cos(ph) * Math.cos(dec) * Math.cos(H));
        double az = Math.atan2(-Math.sin(H) * Math.cos(dec), Math.cos(ph) * Math.sin(dec) - Math.sin(ph) * Math.cos(dec) * Math.cos(H));
        double a = alt / R - parallax * Math.cos(alt);
        if (a > -1) a += 1.02 / Math.tan((a + 10.3 / (a + 5.11)) * R) / 60;          // refrakce
        return new double[] { (az / R + 360) % 360, a };
    }

    /** Vychod a zapad dnes (mistni cas, "HH:MM" nebo "–"); moon = Mesic. */
    public static String[] riseSet(long now, double lat, double lon, boolean moon) {
        Calendar c = Calendar.getInstance();
        c.setTimeInMillis(now);
        c.set(Calendar.HOUR_OF_DAY, 0); c.set(Calendar.MINUTE, 0); c.set(Calendar.SECOND, 0); c.set(Calendar.MILLISECOND, 0);
        long t0 = c.getTimeInMillis(), step = 600000;
        double h0 = moon ? 0.125 : -0.833, prev = Double.NaN;
        String rise = "–", set = "–";
        for (long t = t0; t <= t0 + 86400000L; t += step) {
            double a = (moon ? moon(t, lat, lon) : sun(t, lat, lon))[1] - h0;
            if (!Double.isNaN(prev) && (prev < 0) != (a < 0)) {
                long tc = t - step + (long) (step * prev / (prev - a));
                Calendar k = Calendar.getInstance(); k.setTimeInMillis(tc);
                String s = String.format(Locale.US, "%d:%02d", k.get(Calendar.HOUR_OF_DAY), k.get(Calendar.MINUTE));
                if (a > 0) rise = s; else set = s;
            }
            prev = a;
        }
        return new String[] { rise, set };
    }

    public static String phaseName(double illum, boolean waxing) {
        if (illum < 0.03) return "nov";
        if (illum > 0.97) return "úplněk";
        if (Math.abs(illum - 0.5) < 0.06) return waxing ? "první čtvrť" : "poslední čtvrť";
        return (waxing ? "dorůstá " : "ubývá ") + Math.round(illum * 100) + " %";
    }
}
