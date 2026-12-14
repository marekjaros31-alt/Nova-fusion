package cz.maros.phonemodule.compat;

/**
 * NMEA veta GGA: nadmorska vyska (nad geoidem = stejna reference jako vyskove mapy) a vyska geoidu.
 * Android Location.getAltitude() je nad elipsoidem WGS84 (v Cesku asi o 45 m vys), proto se vyska bere z GGA.
 * Ciste Java, pouzitelne na kazdem Androidu.
 */
public final class Nmea {
    private Nmea() { }

    /** Prijemce NMEA vet (Android 7+ pres OnNmeaMessageListener). */
    public interface Sink { void onNmea(String msg); }

    /** {vyska n. m. [m], vyska geoidu [m] nebo NaN, pocet satelitu} nebo null, kdyz to neni GGA s fixem. */
    public static double[] parseGga(String s) {
        if (s == null || s.length() < 6 || s.charAt(0) != '$' || !s.startsWith("GGA", 3)) return null;
        int star = s.indexOf('*');
        String[] f = (star > 0 ? s.substring(0, star) : s).split(",", -1);
        if (f.length < 12) return null;
        try {
            if (f[6].length() == 0 || Integer.parseInt(f[6].trim()) <= 0) return null;   // bez fixu
            if (f[9].length() == 0) return null;
            double alt = Double.parseDouble(f[9].trim());
            double geoid = f[11].length() > 0 ? Double.parseDouble(f[11].trim()) : Double.NaN;
            double sats = f[7].length() > 0 ? Double.parseDouble(f[7].trim()) : -1;
            return new double[] { alt, geoid, sats };
        } catch (NumberFormatException e) { return null; }
    }
}
