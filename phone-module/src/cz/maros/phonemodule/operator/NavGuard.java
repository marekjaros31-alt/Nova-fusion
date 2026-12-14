package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.Locale;

/**
 * Ochrana dronu pri rizeni z telefonu (panel INAV, MSP RC override): strop (ToF VL53L1X na Sensor Hub Drone) a prekazky
 * (8 sektoru lidaru STL-27L po 45 deg, 0 = vpred, po smeru hodin). Data prichazeji paketem {"maros":"nav",...} 10x za s.
 *  - strop bliz nez ceilWarn: plyn se omezi na drzeni vysky (ALTHOLD: 1500, jinak plyn pro vznaseni); pod polovinou prahu mirne klesat,
 *  - prekazka bliz nez obstWarn ve smeru paky: ta slozka paky se vynuluje (od prekazky se jet da).
 * Data starsi nez 1 s se neberou (ochrana pak nic nemeni - pilot ma vzdy prednost a muze override vypnout spinacem).
 * Cista logika (bez Androidu krome org.json), test na PC.
 */
public final class NavGuard {
    public int ceil = -1, ceilWarn = 600, obstWarn = 800, rf = -1, fq = -1;
    public final int[] sec = { -1, -1, -1, -1, -1, -1, -1, -1 };
    public long at;
    public boolean lidar;
    public String node = "", ip = "";

    // posledni vysledek limit()
    public boolean ceilBlocked, ceilDescend;
    public int blockedDir = -1;              // 0 vpred, 2 vpravo, 4 vzad, 6 vlevo (posledni blokovana), -1 nic
    public String why = "";

    public boolean fresh(long now) { return at > 0 && now - at < 1000; }

    /** Paket "nav" z huba; rxAt = cas prijeti (monotonni ms). */
    public void update(JSONObject o, long rxAt) {
        if (o == null) return;
        ceil = o.optInt("ceil", -1); ceilWarn = o.optInt("ceilWarn", ceilWarn); obstWarn = o.optInt("obstWarn", obstWarn);
        rf = o.optInt("rf", -1); fq = o.optInt("fq", -1); lidar = o.optBoolean("lidar", false);
        node = o.optString("node", node); ip = o.optString("ip", ip);
        JSONArray a = o.optJSONArray("sec");
        for (int i = 0; i < 8; i++) sec[i] = a != null && i < a.length() ? a.optInt(i, -1) : -1;
        at = rxAt;
    }

    /** Nejblizsi prekazka ze tri sousednich sektoru kolem smeru s (mm, -1 = nic). */
    public int near(int s) {
        int m = -1;
        for (int k = -1; k <= 1; k++) { int v = sec[(s + k + 8) % 8]; if (v > 0 && (m < 0 || v < m)) m = v; }
        return m;
    }

    /**
     * Omezi povel. stick = {roll -1..1 (vpravo +), pitch -1..1 (vpred +)}, thr = PWM plynu, altHold = drzi vysku (plyn 1500 = stoupani 0),
     * hoverPwm = plyn pro vznaseni bez ALTHOLD. Vraci novy plyn; stick se upravi na miste.
     */
    public int limit(long now, float[] stick, int thr, boolean altHold, int hoverPwm) {
        ceilBlocked = false; ceilDescend = false; blockedDir = -1; why = "";
        if (!fresh(now)) return thr;
        int neutral = altHold ? 1500 : hoverPwm;
        if (ceil > 0 && ceil < ceilWarn) {
            ceilBlocked = true;
            int cap = neutral;
            if (ceil < ceilWarn / 2) { cap = neutral - 60; ceilDescend = true; }
            if (thr > cap) thr = cap;
            why = String.format(Locale.US, "STROP %.2f m – stoupání blokováno", ceil / 1000.0);
        }
        if (stick != null && stick.length >= 2) {
            if (stick[1] > 0.02f && block(0)) stick[1] = 0;
            if (stick[1] < -0.02f && block(4)) stick[1] = 0;
            if (stick[0] > 0.02f && block(2)) stick[0] = 0;
            if (stick[0] < -0.02f && block(6)) stick[0] = 0;
        }
        return thr;
    }

    private boolean block(int dir) {
        int v = near(dir);
        if (v <= 0 || v >= obstWarn) return false;
        blockedDir = dir;
        String[] n = { "vpředu", "", "vpravo", "", "vzadu", "", "vlevo", "" };
        String w = String.format(Locale.US, "PŘEKÁŽKA %s %.2f m", n[dir], v / 1000.0);
        why = why.length() > 0 ? why + " · " + w : w;
        return true;
    }
}
