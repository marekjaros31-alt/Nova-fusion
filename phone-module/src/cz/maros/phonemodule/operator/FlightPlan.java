package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Plan letu (panel Planovac misi): body, krivka mezi nimi, brany trati, natoceni, konec. Cista Java bez Androidu (test FlightPlanTest).
 * Krivku, rychlostni profil a navadeni pocita {@link Traj}; soubory a prevody pro INAV / Sensor Hub Drone jsou v {@link PlanIo}.
 * Mistni souradnice: E, N [m] od pocatku planu (domov, jinak prvni bod), vyska A podle altRef.
 */
public final class FlightPlan {
    public static final int FLY = 0, HOLD = 1, LAND = 2;
    /** Vyklad krivky: primky / hladka body (Catmull-Rom) / Bezier s vektory v bodech / B-spline (body jen pritahuji). */
    public static final int C_LINE = 0, C_SMOOTH = 1, C_BEZIER = 2, C_BSPLINE = 3;
    public static final String[] CURVE = { "Přímky", "Hladká", "Bézier (vektory)", "B-spline" };
    /** Vyska bodu: nad mistem startu (jako INAV), nebo nad terenem (kopiruje svah). */
    public static final int REL = 0, AGL = 1;
    public static final int Y_PATH = 0, Y_POI = 1, Y_FIXED = 2;
    public static final String[] YAW = { "po směru letu", "na cíl (POI)", "pevný kurz" };
    public static final int E_HOLD = 0, E_LAND = 1, E_RTH = 2;
    public static final String[] END = { "zůstat viset", "přistát v posledním bodě", "návrat domů a přistát" };
    public static final double K = 111319.49;

    public static final class P {
        public double lat, lon, alt = 10, speed;             // speed 0 = vychozi rychlost planu
        public int act = FLY, hold;                          // hold [s]
        public double hE, hN, hU; public boolean hSet;       // vektor tecny (Bezier) [m]; hSet = zadany rucne
        public boolean gate; public double gateW = 2;        // brana trati: sirka [m]
        public P() { }
        public P(double la, double lo, double a) { lat = la; lon = lo; alt = a; }
        public P copy() { P q = new P(lat, lon, alt); q.speed = speed; q.act = act; q.hold = hold; q.hE = hE; q.hN = hN; q.hU = hU; q.hSet = hSet; q.gate = gate; q.gateW = gateW; return q; }
    }

    /** Stroje podle simulace: {vychozi, nejmensi, nejvyssi rychlost, bocni, podelne zrychleni, stoupani, klesani}. Letadla: nejmensi rychlost = nad padovou, zatacka naklonem ~25 st. */
    public static final int V_DISCOVERY = 0, V_BIXLER = 1, V_TORO = 2, V_CORSAIR = 3, V_TREX450 = 4, V_TREX250 = 5, V_CAR = 6, V_RACE = 7, V_MAVIC = 8;
    public static final String[] VEH = { "TBS Discovery (dron, INAV)", "Bixler 2", "Toro 300 (samokřídlo)", "F4U Corsair", "T-Rex 450", "T-Rex 250", "RC auto 1:10", "FPV závodní dron 5\"", "DJI Mavic Pro (Litchi)" };
    public static final double[][] VEH_P = { { 4, 0, 12, 3, 2, 2.5, 1.5 }, { 13, 12, 18, 3, 2, 2, 2.5 }, { 14, 12, 26, 3, 3, 4, 3 }, { 18, 15.5, 28, 3, 3, 3, 3 }, { 6, 0, 15, 3, 2, 3, 2 }, { 5, 0, 12, 3, 2, 3, 2 }, { 3, 0, 12, 3, 2.5, 99, 99 }, { 16, 0, 32, 26, 13, 99, 99 }, { 5, 0, 15, 2.5, 2, 3, 2 } };       // zavodni dron: aLat = celkovy tah vcetne gravitace
    public int veh = V_DISCOVERY;
    public boolean plane() { return veh >= V_BIXLER && veh <= V_CORSAIR; }
    public boolean ground() { return veh == V_CAR; }
    public double vMin() { return VEH_P[veh][1]; }
    public double vCap() { return VEH_P[veh][2]; }
    /** Vymena stroje: nastavi rychlost a limity podle nej. */
    public void setVeh(int v) { veh = v; double[] p = VEH_P[v]; speed = p[0]; aLat = p[3]; aLong = p[4]; vUp = p[5]; vDown = p[6]; if (plane()) { if (curve == C_LINE) curve = C_SMOOTH; if (end == E_LAND) end = E_HOLD; } }

    // ------------------------------------------------------------ rezimy planovace (vyber v lobby)
    public static final int M_INAV = 0, M_CURVE = 1, M_FPV = 2, M_AIR = 3, M_CAR = 4, M_RACE = 5, M_DJI = 6;
    public static final String[] MODE = { "Mise pro INAV", "Vlastní křivky", "FPV trať", "Letadla a heli", "RC auto", "Závodní 3D", "Mavic (Litchi)" };
    public static final int[][] MODE_VEH = { { V_DISCOVERY, V_BIXLER, V_TORO, V_CORSAIR }, { V_DISCOVERY, V_TREX450, V_TREX250, V_BIXLER, V_TORO, V_CORSAIR }, { V_DISCOVERY }, { V_BIXLER, V_TORO, V_CORSAIR, V_TREX450, V_TREX250 }, { V_CAR }, { V_RACE }, { V_MAVIC } };
    public int mode = M_INAV;
    /** Bezier a B-spline jen tam, kde poleti (pojede) nas algoritmus. */
    public static boolean curves(int m) { return m == M_CURVE || m == M_FPV || m == M_CAR || m == M_RACE || m == M_DJI; }
    /** Prazdny plan s vychozim nastavenim rezimu. */
    public static FlightPlan fresh(int m) { FlightPlan f = new FlightPlan(); f.setMode(m); f.curve = m == M_INAV || m == M_DJI ? C_LINE : m == M_CURVE ? C_BEZIER : C_SMOOTH; return f; }
    /** Prepne rezim: vybere povoleny stroj; ze zeme do vzduchu doplni vysku. Krivky, ktere rezim neumi, predtim rozlozi Traj.flatten. */
    public void setMode(int m) {
        mode = m; boolean g = ground(); if (!vehIn(m)) setVeh(MODE_VEH[m][0]);
        if (g && !ground()) for (P p : pts) if (p.alt < 1) p.alt = plane() ? 40 : 10; if (m == M_DJI) clear = Math.max(clear, 5);
        if (curve > C_SMOOTH && !curves(m)) curve = C_SMOOTH;
    }
    boolean vehIn(int m) { for (int v : MODE_VEH[m]) if (v == veh) return true; return false; }
    /** Rezim pro soubor, ktery ho nema ulozeny nebo mu neodpovida (stroj a krivka se nikdy nemeni). */
    int guessMode() {
        if (ground()) return M_CAR; if (veh == V_RACE) return M_RACE; if (veh == V_MAVIC) return M_DJI; for (P p : pts) if (p.gate && veh == V_DISCOVERY) return M_FPV;
        return curve > C_SMOOTH ? M_CURVE : vehIn(M_INAV) ? M_INAV : M_AIR;
    }

    public String name = "mise";
    /** Cvicna mapa (DemoWorld): 0 = skutecny svet. Plan z cvicne mapy nejde nahrat do stroje. chap = kapitola dema "rezim.cislo". */
    public int world; public String chap = "";
    public final List<P> pts = new ArrayList<P>();
    public int curve = C_LINE, altRef = REL, yawMode = Y_PATH, end = E_HOLD, loops = 1;
    public double speed = 4, yawFix, poiLat = Double.NaN, poiLon = Double.NaN, homeLat = Double.NaN, homeLon = Double.NaN;
    /** Profil stroje: bocni a podelne zrychleni [m/s2], stoupani a klesani [m/s], odstup od prekazek [m]. */
    public double aLat = 3, aLong = 2, vUp = 2.5, vDown = 1.5, clear = 3;

    /** Podminky letu a kamera (Mavic): vitr [m/s] a odkud fouka [st], sklon kamery [st], fotka kazdych shot metru (0 = nic, S_VIDEO = video cely let), vyska cile kamery nad startem. */
    public double wind, windDir, gimbal = -15, shot, poiAlt; public static final double S_VIDEO = -1;
    /** Cekani v bode [s], ktere stroj opravdu udela: Mavic na krivce body jen proleti. */
    public int hold(P p) { return veh == V_MAVIC && curve != C_LINE ? 0 : p.hold; }

    /** Zastaveni v bode [s] vcetne ustaleni: mise DJI po primkach v kazdem bode zastavi a natoci se. */
    public int stop(P p) { return veh == V_MAVIC && curve == C_LINE ? Math.max(1, p.hold) : hold(p); }

    public double oLat() { return !Double.isNaN(homeLat) ? homeLat : pts.isEmpty() ? 0 : pts.get(0).lat; }
    public double oLon() { return !Double.isNaN(homeLat) ? homeLon : pts.isEmpty() ? 0 : pts.get(0).lon; }
    static double kLon(double lat) { return K * Math.max(0.01, Math.cos(Math.toRadians(lat))); }
    public double e(double lon) { return (lon - oLon()) * kLon(oLat()); }
    public double n(double lat) { return (lat - oLat()) * K; }
    public double lat(double n) { return oLat() + n / K; }
    public double lon(double e) { return oLon() + e / kLon(oLat()); }

    // ------------------------------------------------------------ JSON
    public JSONObject toJson() {
        JSONObject o = new JSONObject();
        try {
            o.put("format", "maros-flightplan"); o.put("version", 1); o.put("name", name); o.put("veh", veh); o.put("mode", mode); if (world != 0) { o.put("world", world); o.put("chap", chap); } o.put("curve", curve); o.put("altRef", altRef == AGL ? "agl" : "rel");
            o.put("yaw", yawMode); o.put("yawFix", yawFix); o.put("end", end); o.put("loops", loops); o.put("speed", speed);
            o.put("aLat", aLat); o.put("aLong", aLong); o.put("vUp", vUp); o.put("vDown", vDown); o.put("clear", clear);
            if (!Double.isNaN(homeLat)) o.put("home", new JSONArray().put(r8(homeLat)).put(r8(homeLon)));
            if (!Double.isNaN(poiLat)) o.put("poi", new JSONArray().put(r8(poiLat)).put(r8(poiLon)));
            if (veh == V_MAVIC || wind > 0) o.put("wind", r3(wind)).put("windDir", r3(windDir)).put("gimbal", r3(gimbal)).put("shot", r3(shot)).put("poiAlt", r3(poiAlt));
            JSONArray a = new JSONArray();
            for (P p : pts) {
                JSONObject j = new JSONObject();
                j.put("lat", r8(p.lat)); j.put("lon", r8(p.lon)); j.put("alt", r3(p.alt));
                if (p.speed > 0) j.put("speed", r3(p.speed));
                if (p.act != FLY) j.put("act", p.act);
                if (p.hold > 0) j.put("hold", p.hold);
                if (p.hSet) j.put("vec", new JSONArray().put(r3(p.hE)).put(r3(p.hN)).put(r3(p.hU)));
                if (p.gate) j.put("gate", r3(p.gateW));
                a.put(j);
            }
            o.put("points", a);
        } catch (Exception ignored) { }
        return o;
    }
    static double r8(double v) { return Math.round(v * 1e8) / 1e8; }
    static double r3(double v) { return Math.round(v * 1e3) / 1e3; }
    static double num(double v, double lo, double hi, double def) { return Double.isNaN(v) || Double.isInfinite(v) ? def : Math.max(lo, Math.min(hi, v)); }
    static boolean okLL(double la, double lo) { return la >= -85 && la <= 85 && lo >= -180 && lo <= 180 && !(la == 0 && lo == 0); }

    public static FlightPlan fromJson(JSONObject o) {
        if (!"maros-flightplan".equals(o.optString("format"))) throw new IllegalArgumentException("Soubor není plán letu MAROS");
        FlightPlan f = new FlightPlan();
        f.name = o.optString("name", "mise"); f.veh = (int) num(o.optDouble("veh", 0), 0, VEH.length - 1, 0); f.curve = (int) num(o.optDouble("curve", 0), 0, 3, 0); f.altRef = "agl".equals(o.optString("altRef")) ? AGL : REL;
        f.yawMode = (int) num(o.optDouble("yaw", 0), 0, 2, 0); f.yawFix = num(o.optDouble("yawFix", 0), 0, 360, 0); f.end = (int) num(o.optDouble("end", 0), 0, 2, 0);
        f.loops = (int) num(o.optDouble("loops", 1), 1, 99, 1); f.speed = num(o.optDouble("speed", 4), 0.3, 40, 4);
        f.aLat = num(o.optDouble("aLat", 3), 0.3, 40, 3); f.aLong = num(o.optDouble("aLong", 2), 0.3, 40, 2); f.vUp = num(o.optDouble("vUp", 2.5), 0.2, 99, 2.5); f.vDown = num(o.optDouble("vDown", 1.5), 0.2, 99, 1.5);
        f.clear = num(o.optDouble("clear", 3), 0, 50, 3);
        JSONArray h = o.optJSONArray("home"), q = o.optJSONArray("poi");
        if (h != null && okLL(h.optDouble(0), h.optDouble(1))) { f.homeLat = h.optDouble(0); f.homeLon = h.optDouble(1); }
        if (q != null && okLL(q.optDouble(0), q.optDouble(1))) { f.poiLat = q.optDouble(0); f.poiLon = q.optDouble(1); }
        f.wind = num(o.optDouble("wind", 0), 0, 30, 0); f.windDir = num(o.optDouble("windDir", 0), 0, 360, 0); f.gimbal = num(o.optDouble("gimbal", -15), -90, 20, -15); f.shot = num(o.optDouble("shot", 0), S_VIDEO, 500, 0); f.poiAlt = num(o.optDouble("poiAlt", 0), -200, 500, 0);
        JSONArray a = o.optJSONArray("points");
        for (int i = 0; a != null && i < a.length() && i < 2000; i++) {
            JSONObject j = a.optJSONObject(i);
            if (j == null || !okLL(j.optDouble("lat"), j.optDouble("lon"))) throw new IllegalArgumentException("Bod " + (i + 1) + ": neplatná poloha");
            P p = new P(j.optDouble("lat"), j.optDouble("lon"), num(j.optDouble("alt", 10), -500, 5000, 10));
            p.speed = num(j.optDouble("speed", 0), 0, 40, 0); p.act = (int) num(j.optDouble("act", 0), 0, 2, 0); p.hold = (int) num(j.optDouble("hold", 0), 0, 3600, 0);
            JSONArray v = j.optJSONArray("vec");
            if (v != null) { p.hSet = true; p.hE = num(v.optDouble(0), -2000, 2000, 0); p.hN = num(v.optDouble(1), -2000, 2000, 0); p.hU = num(v.optDouble(2), -2000, 2000, 0); }
            double g = j.optDouble("gate"); if (!Double.isNaN(g) && g > 0) { p.gate = true; p.gateW = num(g, 0.3, 50, 2); }
            f.pts.add(p);
        }
        f.world = (int) num(o.optDouble("world", 0), 0, 3, 0); if (f.world != 0) f.chap = o.optString("chap", "");
        int m = (int) num(o.optDouble("mode", -1), -1, MODE.length - 1, -1); f.mode = m < 0 || !f.vehIn(m) || f.curve > C_SMOOTH && !curves(m) ? f.guessMode() : m;
        return f;
    }
    public FlightPlan copy() { return fromJson(toJson()); }

    // ------------------------------------------------------------ cela trasa
    double[] centroid() { double a = 0, b = 0; for (P p : pts) { a += p.lat; b += p.lon; } int k = Math.max(1, pts.size()); return new double[] { a / k, b / k }; }
    /** Posun [m], otoceni po smeru hodin [st], meritko a zmena vysky kolem stredu trasy. */
    public void transform(double dE, double dN, double rotDeg, double scale, double dAlt) {
        if (pts.isEmpty()) return;
        double[] c = centroid(); double kl = kLon(c[0]), s = Math.sin(Math.toRadians(rotDeg)), co = Math.cos(Math.toRadians(rotDeg));
        for (P p : pts) {
            double x = (p.lon - c[1]) * kl * scale, y = (p.lat - c[0]) * K * scale;
            p.lon = c[1] + (x * co + y * s + dE) / kl; p.lat = c[0] + (y * co - x * s + dN) / K; p.alt += dAlt;
            double hx = p.hE * scale, hy = p.hN * scale; p.hE = hx * co + hy * s; p.hN = hy * co - hx * s; p.hU *= scale;
        }
    }
    /**
     * Prenese trasu (z cvicne mapy nebo z knihovny trati) na skutecne misto: stred trasy do bodu lat, lon, otoceni a meritko.
     * full = nechat rychlosti a limity trati, jinak bezpecne vychozi hodnoty stroje. Start (nula vysek) je prvni bod trasy, dokud se nezada jiny.
     */
    public FlightPlan place(double lat, double lon, double rotDeg, double scale, boolean full) {
        FlightPlan f = copy(); if (f.pts.isEmpty()) return f; double[] c = f.centroid(); double k0 = kLon(c[0]), k1 = kLon(lat), s = Math.sin(Math.toRadians(rotDeg)), co = Math.cos(Math.toRadians(rotDeg)); boolean poi = !Double.isNaN(f.poiLat);
        double[][] q = new double[f.pts.size() + 1][]; for (int i = 0; i < q.length; i++) { double la = i < f.pts.size() ? f.pts.get(i).lat : f.poiLat, lo = i < f.pts.size() ? f.pts.get(i).lon : f.poiLon, x = (lo - c[1]) * k0 * scale, y = (la - c[0]) * K * scale; q[i] = new double[] { lat + (y * co - x * s) / K, lon + (x * co + y * s) / k1 }; }
        int cv = f.curve, en = f.end; if (!full) { f.setVeh(f.veh); f.curve = cv; f.end = en; } double lo = 1e9; for (P p : f.pts) lo = Math.min(lo, p.alt); f.clear = f.plane() ? 3 : Math.max(0.8, Math.min(3, lo * 0.65));
        for (int i = 0; i < f.pts.size(); i++) { P p = f.pts.get(i); p.lat = q[i][0]; p.lon = q[i][1]; if (!full) p.speed = Math.min(p.speed, f.speed); double x = p.hE * scale, y = p.hN * scale; p.hE = x * co + y * s; p.hN = y * co - x * s; p.hU *= scale; }
        if (poi) { f.poiLat = q[q.length - 1][0]; f.poiLon = q[q.length - 1][1]; } if (f.yawMode == Y_FIXED) f.yawFix = (f.yawFix + rotDeg + 360) % 360;
        f.homeLat = f.homeLon = Double.NaN; f.world = 0; f.chap = ""; return f;
    }
    public void reverse() { java.util.Collections.reverse(pts); for (P p : pts) { p.hE = -p.hE; p.hN = -p.hN; p.hU = -p.hU; } }
    public void mirror() { if (pts.isEmpty()) return; double c = centroid()[1]; for (P p : pts) { p.lon = 2 * c - p.lon; p.hE = -p.hE; } }

    // ------------------------------------------------------------ efekty
    public static final String[] FX = { "Kruh", "Spirála (plochá)", "Stoupavá spirála", "Tornádo (kužel)", "Osmička", "Čtverec", "Pás (sekačka)", "Hvězda", "Vlna", "Svislý kruh", "Srdce", "Fasáda (svislé řady)", "Tam a zpět", "FPV trať s branami" };
    /** Popisky parametru {velikost, druhy rozmer, konecna vyska, otacky / pocet}; "" = nepouziva se. */
    public static final String[][] FX_P = {
            { "Poloměr [m]", "", "", "" }, { "Vnější poloměr [m]", "Vnitřní poloměr [m]", "", "Otáčky" }, { "Poloměr [m]", "", "Konečná výška [m]", "Otáčky" },
            { "Poloměr dole [m]", "Poloměr nahoře [m]", "Konečná výška [m]", "Otáčky" }, { "Délka [m]", "Šířka [m]", "", "" }, { "Strana [m]", "", "", "" },
            { "Délka řady [m]", "Šířka plochy [m]", "", "Počet řad" }, { "Vnější poloměr [m]", "Vnitřní poloměr [m]", "", "Cípů" }, { "Délka [m]", "Výkyv do stran [m]", "Horní výška [m]", "Vln" },
            { "Poloměr [m]", "", "", "" }, { "Velikost [m]", "", "", "" }, { "Šířka fasády [m]", "", "Horní výška [m]", "Počet řad" }, { "Vzdálenost [m]", "", "", "" }, { "Délka trati [m]", "Šířka trati [m]", "Horní výška [m]", "Bran" } };
    public static final double[][] FX_D = { { 20, 0, 0, 0 }, { 30, 4, 0, 3 }, { 15, 0, 40, 3 }, { 8, 30, 40, 4 }, { 60, 25, 0, 0 }, { 40, 0, 0, 0 }, { 60, 40, 0, 5 }, { 30, 12, 0, 5 }, { 80, 10, 20, 3 },
            { 8, 0, 0, 0 }, { 40, 0, 0, 0 }, { 30, 0, 25, 6 }, { 50, 0, 0, 0 }, { 60, 25, 5, 8 } };
    /** Efekty, ktere jsou z podstaty oble: planovac pro ne zapne hladkou krivku. */
    public static boolean fxCurved(int k) { return k <= 4 || k == 8 || k == 9 || k == 10 || k == 13; }

    /** Body efektu kolem stredu (lat0, lon0). prm = {velikost, druhy rozmer, konecna vyska, otacky}; hdg = natoceni [st]; det = bodu na otacku. */
    public static List<P> effect(int kind, double lat0, double lon0, double[] prm, double alt, double hdg, int det) {
        double r = Math.max(1, prm[0]), b = Math.max(0, prm[1]), a1 = prm[2]; int cnt = (int) Math.max(1, Math.min(60, Math.round(prm[3]))); double turns = Math.max(0.25, Math.min(30, prm[3]));
        det = Math.max(4, Math.min(36, det));
        List<double[]> o = new ArrayList<double[]>();                                                    // {vpravo, vpred, vyska, brana}
        switch (kind) {
            case 0: for (int i = 0; i <= det; i++) { double t = 2 * Math.PI * (i % det) / det; o.add(new double[] { r * Math.sin(t), r * Math.cos(t), alt, 0 }); } break;
            case 1: case 2: case 3: {
                int k = (int) Math.max(4, Math.round(turns * det));
                for (int i = 0; i <= k; i++) {
                    double u = i / (double) k, t = 2 * Math.PI * turns * u, q = kind == 1 ? b + (r - b) * u : kind == 2 ? r : r + (b - r) * u;
                    o.add(new double[] { q * Math.sin(t), q * Math.cos(t), kind == 1 ? alt : alt + (a1 - alt) * u, 0 });
                }
                break;
            }
            case 4: { int k = Math.max(8, det); for (int i = 0; i <= k; i++) { double t = 2 * Math.PI * (i % k) / k; o.add(new double[] { b * Math.sin(2 * t) / 2 * 1.0, r / 2 * Math.sin(t), alt, 0 }); } break; }
            case 5: { double h = r / 2; double[][] q = { { -h, -h }, { -h, h }, { h, h }, { h, -h }, { -h, -h } }; for (double[] x : q) o.add(new double[] { x[0], x[1], alt, 0 }); break; }
            case 6: { int k = Math.max(2, cnt); for (int i = 0; i < k; i++) { double x = -b / 2 + b * i / (k - 1); int s = i % 2 == 0 ? -1 : 1; o.add(new double[] { x, s * r / 2, alt, 0 }); o.add(new double[] { x, -s * r / 2, alt, 0 }); } break; }
            case 7: { int k = Math.max(3, cnt); for (int i = 0; i <= 2 * k; i++) { double t = Math.PI * (i % (2 * k)) / k, q = i % 2 == 0 ? r : b; o.add(new double[] { q * Math.sin(t), q * Math.cos(t), alt, 0 }); } break; }
            case 8: { int k = Math.max(4, cnt * 4); for (int i = 0; i <= k; i++) { double t = 2 * Math.PI * cnt * i / k; o.add(new double[] { b * Math.sin(t), -r / 2 + r * i / k, alt + (a1 - alt) * (1 - Math.cos(t)) / 2, 0 }); } break; }
            case 9: for (int i = 0; i <= det; i++) { double t = 2 * Math.PI * (i % det) / det; o.add(new double[] { 0, r * Math.sin(t), alt + r * (1 - Math.cos(t)), 0 }); } break;
            case 10: { int k = Math.max(16, det); for (int i = 0; i <= k; i++) { double t = 2 * Math.PI * (i % k) / k, s = Math.sin(t);
                o.add(new double[] { r / 32 * 16 * s * s * s, r / 32 * (13 * Math.cos(t) - 5 * Math.cos(2 * t) - 2 * Math.cos(3 * t) - Math.cos(4 * t)), alt, 0 }); } break; }
            case 11: { int k = Math.max(2, cnt); for (int i = 0; i < k; i++) { double x = -r / 2 + r * i / (k - 1); boolean up = i % 2 == 0; o.add(new double[] { x, 0, up ? alt : a1, 0 }); o.add(new double[] { x, 0, up ? a1 : alt, 0 }); } break; }
            case 12: o.add(new double[] { 0, 0, alt, 0 }); o.add(new double[] { 0, r, alt, 0 }); o.add(new double[] { 0, 0, alt, 0 }); break;
            default: { int k = Math.max(4, cnt); for (int i = 0; i <= k; i++) { double t = 2 * Math.PI * (i % k) / k; double w = 1 + 0.25 * Math.sin(3 * t);
                o.add(new double[] { b / 2 * Math.sin(t) * w, r / 2 * Math.cos(t) * w, (i % k) % 2 == 0 ? alt : a1, 1 }); } break; }
        }
        double s = Math.sin(Math.toRadians(hdg)), c = Math.cos(Math.toRadians(hdg)); List<P> out = new ArrayList<P>();
        for (double[] q : o) { P p = new P(lat0 + (q[1] * c - q[0] * s) / K, lon0 + (q[0] * c + q[1] * s) / kLon(lat0), q[2]); p.gate = q[3] > 0; out.add(p); }
        return out;
    }

    public String summary(Traj t) {
        if (pts.isEmpty()) return "prázdný plán";
        String s = VEH[veh] + " · " + pts.size() + " bodů · " + CURVE[curve];
        return t == null || t.n < 2 ? s : s + String.format(Locale.US, " · %.0f m · %d:%02d · max %.1f m/s · výška %.0f–%.0f m", t.len, (int) t.time / 60, (int) t.time % 60, t.vMax, t.aMin, t.aMax);
    }
}
