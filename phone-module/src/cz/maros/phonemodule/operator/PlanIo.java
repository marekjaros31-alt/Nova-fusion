package cz.maros.phonemodule.operator;

import org.json.JSONArray;
import org.json.JSONObject;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;

import java.io.ByteArrayInputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import javax.xml.parsers.DocumentBuilderFactory;

/**
 * Soubory planovace misi a prevod planu na misi INAV. Cista Java (test FlightPlanTest).
 *  cteni: MAROS plan (.json), mise MAROS z PC (.json), trasa simulace (.json), INAV / mwp (.mission), GPX, KML, CSV
 *  zapis: MAROS plan, mise pro PC a kokpit, INAV .mission, GPX, KML, CSV (husta trajektorie s rychlosti a kurzem)
 */
public final class PlanIo {
    private PlanIo() { }

    public static final String[] FMT = { "Plán MAROS (.json) – všechno včetně křivek", "INAV Configurator / mwp (.mission)", "Mise pro PC a kokpit MAROS (.mise.json)", "GPX – body trasy", "KML – 3D trasa (Google Earth)", "CSV – hustá trajektorie (čas, poloha, rychlost, kurz)", "Trasa pro podvozek a simulaci (MAROS/routes)", "Litchi Mission Hub – DJI Mavic (.litchi.csv)" };
    public static final String[] EXT = { ".plan.json", ".mission", ".mise.json", ".gpx", ".kml", ".csv", ".json", ".litchi.csv" };

    // ------------------------------------------------------------ INAV
    /** Limit INAV 9 (NAV_MAX_WAYPOINTS u bezneho radice). Skutecny limit hlasi radic (MSP_WP_GETINFO). */
    public static final int INAV_MAX = 120;

    /** Vyska vzorku nad mistem startu [m] (INAV: relativne k domovu). */
    static double rel(Traj t, int i) { return t.f.altRef == FlightPlan.REL || t.U == null ? t.A[i] : t.U[i] - t.homeG; }

    /**
     * Mise INAV: primky = bod na bod, krivky = co nejmene bodu tak, aby odchylka zustala mala. t musi mit resolve() pri vysce nad terenem.
     * Vyhodi IllegalArgumentException, kdyz se plan nevejde nebo nema smysl.
     */
    public static List<InavProto.Wp> toInav(Traj t, int max) {
        FlightPlan f = t.f; if (t.n < 2) throw new IllegalArgumentException("Plán potřebuje aspoň dva body");
        if (f.altRef == FlightPlan.AGL && (t.U == null || t.noTerrain)) throw new IllegalArgumentException("Výška nad terénem: v telefonu chybí výšková data. Otevři místo s internetem, nebo přepni výšky na „nad startem“.");
        if (f.world != 0) throw new IllegalArgumentException("Trasa je na cvičné mapě, nejdřív ji umísti do reality");
        if (f.ground()) throw new IllegalArgumentException("RC auto nejezdí s INAV – ulož trasu pro podvozek (MAROS/routes)");
        max = Math.min(max, 250); List<InavProto.Wp> o = new ArrayList<InavProto.Wp>();
        if (f.yawMode == FlightPlan.Y_POI && !Double.isNaN(f.poiLat)) o.add(wp(InavProto.WPA_SET_POI, f.poiLat, f.poiLon, 0, 0));
        else if (f.yawMode == FlightPlan.Y_FIXED) o.add(new InavProto.Wp(InavProto.WPA_SET_HEAD, 0, 0, 0, (int) Math.round(f.yawFix) % 360));
        int lead = o.size(), tail = (f.loops > 1 ? 1 : 0) + (f.end == FlightPlan.E_RTH ? 1 : 0), room = max - lead - tail; if (room < 2) throw new IllegalArgumentException("Řadič má málo místa na misi");
        int[] ix; int np = f.pts.size();
        if (f.curve == FlightPlan.C_LINE && (f.altRef == FlightPlan.REL)) { if (np > room) throw new IllegalArgumentException("Mise má " + np + " bodů, do řadiče se vejde " + room); ix = new int[np]; for (int i = 0; i < np; i++) ix[i] = t.idx(t.ptS[i]); }
        else ix = t.simplify(room, 0.4);
        for (int q = 0; q < ix.length; q++) {
            int i = ix[q]; int hold = 0; double la = f.lat(t.N[i]), lo = f.lon(t.E[i]), al = rel(t, i);
            for (int k = 0; k < np; k++) if (f.pts.get(k).hold > 0 && Math.abs(t.ptS[k] - t.S[i]) <= t.ds) hold = Math.max(hold, f.pts.get(k).hold);
            if (f.curve == FlightPlan.C_LINE && ix.length == np) { FlightPlan.P p = f.pts.get(q); la = p.lat; lo = p.lon; }
            double v = 0; int a = q == 0 ? 0 : ix[q - 1]; for (int j = a; j <= i; j++) v = Math.max(v, t.V[j]);                                 // rychlost useku k bodu
            if (q == 0) v = f.speed; int cms = (int) Math.round(Math.max(0.5, Math.min(v, 40)) * 100);
            boolean land = q == ix.length - 1 && f.end == FlightPlan.E_LAND;
            if (land) { InavProto.Wp w = wp(InavProto.WPA_LAND, la, lo, al, cms); o.add(w); }
            else if (hold > 0) { InavProto.Wp w = wp(InavProto.WPA_HOLD_TIME, la, lo, al, Math.min(hold, 32000)); w.p2 = cms; o.add(w); }
            else o.add(wp(InavProto.WPA_WAYPOINT, la, lo, al, cms));
        }
        if (f.loops > 1 && f.end != FlightPlan.E_LAND) {                                                                  // JUMP: cil (od 1), pocet opakovani; INAV nedovoli skok na sousedni bod
            if (ix.length < 3) throw new IllegalArgumentException("Opakování potřebuje aspoň 3 body");
            InavProto.Wp j = new InavProto.Wp(InavProto.WPA_JUMP, 0, 0, 0, lead + 1); j.p2 = f.loops - 1; o.add(j);
        } else if (f.loops > 1) throw new IllegalArgumentException("Opakování nejde s přistáním v posledním bodě – zvol konec „viset“ nebo „domů“");
        if (f.end == FlightPlan.E_RTH) o.add(new InavProto.Wp(InavProto.WPA_RTH, 0, 0, 0, 1));
        for (int i = 0; i < o.size(); i++) o.get(i).flag = i == o.size() - 1 ? InavProto.WP_LAST : 0;
        return o;
    }
    static InavProto.Wp wp(int act, double la, double lo, double alt, int p1) { return new InavProto.Wp(act, (int) Math.round(la * 1e7), (int) Math.round(lo * 1e7), (int) Math.round(alt * 100), p1); }

    /** Mise nactena z radice nebo ze souboru .mission -> plan. */
    public static FlightPlan fromInav(List<InavProto.Wp> l) {
        FlightPlan f = new FlightPlan(); f.name = "inav";
        for (InavProto.Wp w : l) {
            double la = w.lat / 1e7, lo = w.lon / 1e7;
            switch (w.action) {
                case InavProto.WPA_WAYPOINT: case InavProto.WPA_HOLD_TIME: case InavProto.WPA_LAND: {
                    if (!FlightPlan.okLL(la, lo)) throw new IllegalArgumentException("Bod bez polohy");
                    if ((w.p3 & 1) != 0) throw new IllegalArgumentException("Mise má výšky nad mořem – planovač umí jen nad startem");
                    FlightPlan.P p = new FlightPlan.P(la, lo, w.altCm / 100.0); boolean h = w.action == InavProto.WPA_HOLD_TIME; p.hold = h ? w.p1 : 0; p.speed = Math.max(0, (h ? w.p2 : w.p1) / 100.0);
                    f.pts.add(p); if (w.action == InavProto.WPA_LAND) f.end = FlightPlan.E_LAND; break;
                }
                case InavProto.WPA_RTH: f.end = FlightPlan.E_RTH; break;
                case InavProto.WPA_JUMP: f.loops = Math.max(1, Math.min(99, w.p2 + 1)); break;
                case InavProto.WPA_SET_POI: f.yawMode = FlightPlan.Y_POI; f.poiLat = la; f.poiLon = lo; break;
                case InavProto.WPA_SET_HEAD: if (w.p1 >= 0) { f.yawMode = FlightPlan.Y_FIXED; f.yawFix = w.p1; } break;
                default: throw new IllegalArgumentException("Neznámá akce " + w.action);
            }
        }
        return f;
    }

    private static final String[] ACT = { "", "WAYPOINT", "", "POSHOLD_TIME", "RTH", "SET_POI", "JUMP", "SET_HEAD", "LAND" };
    public static String missionXml(List<InavProto.Wp> l) {
        StringBuilder s = new StringBuilder("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<mission>\n <version value=\"2.3-pre8\"></version>\n");
        for (int i = 0; i < l.size(); i++) { InavProto.Wp w = l.get(i); s.append(String.format(Locale.US, " <missionitem no=\"%d\" action=\"%s\" lat=\"%.7f\" lon=\"%.7f\" alt=\"%s\" parameter1=\"%d\" parameter2=\"%d\" parameter3=\"%d\" flag=\"%d\"></missionitem>\n",
                i + 1, ACT[w.action], w.lat / 1e7, w.lon / 1e7, num(w.altCm / 100.0), w.p1, w.p2, w.p3, w.flag)); }
        return s.append("</mission>\n").toString();
    }
    /** Configurator ocekava cele metry; desetiny jen kdyz jsou potreba. */
    static String num(double v) { return v == Math.rint(v) ? String.valueOf((long) v) : String.format(Locale.US, "%.2f", v); }

    // ------------------------------------------------------------ zapis
    public static String write(int fmt, Traj t) throws Exception {
        FlightPlan f = t.f; if (f.pts.isEmpty()) throw new IllegalArgumentException("Plán je prázdný");
        switch (fmt) {
            case 0: return f.toJson().toString();
            case 1: return missionXml(toInav(t, INAV_MAX));
            case 2: return pc(t).toString();
            case 3: {
                StringBuilder s = new StringBuilder("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"MAROS\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n<rte><name>" + esc(f.name) + "</name>\n");
                for (int i = 0; i < f.pts.size(); i++) { FlightPlan.P p = f.pts.get(i); s.append(String.format(Locale.US, "<rtept lat=\"%.8f\" lon=\"%.8f\"><ele>%.2f</ele><name>%d</name></rtept>\n", p.lat, p.lon, p.alt, i + 1)); }
                return s.append("</rte>\n</gpx>\n").toString();
            }
            case 4: {
                StringBuilder s = new StringBuilder("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\"><Document><name>" + esc(f.name) + "</name>\n<Placemark><name>trajektorie</name><Style><LineStyle><color>ff00ffff</color><width>4</width></LineStyle></Style><LineString><extrude>1</extrude><altitudeMode>relativeToGround</altitudeMode><coordinates>\n");
                int st = Math.max(1, t.n / 1500); boolean abs = t.U != null && !t.noTerrain;
                for (int i = 0; i < t.n; i += st) s.append(String.format(Locale.US, "%.8f,%.8f,%.2f\n", f.lon(t.E[i]), f.lat(t.N[i]), abs ? t.U[i] - t.G[i] : t.A[i]));
                s.append("</coordinates></LineString></Placemark>\n");
                for (int i = 0; i < f.pts.size(); i++) { FlightPlan.P p = f.pts.get(i); s.append(String.format(Locale.US, "<Placemark><name>%d</name><Point><altitudeMode>relativeToGround</altitudeMode><coordinates>%.8f,%.8f,%.2f</coordinates></Point></Placemark>\n", i + 1, p.lon, p.lat, p.alt)); }
                return s.append("</Document></kml>\n").toString();
            }
            case 7: return Litchi.write(t);
            case 6: {
                if (t.n < 2) throw new IllegalArgumentException("Plán potřebuje aspoň dva body"); JSONArray a = new JSONArray();
                if (f.curve == FlightPlan.C_LINE) for (FlightPlan.P p : f.pts) a.put(new JSONArray().put(FlightPlan.r8(p.lat)).put(FlightPlan.r8(p.lon)).put(""));
                else for (int i : t.simplify(200, 0.15)) a.put(new JSONArray().put(FlightPlan.r8(f.lat(t.N[i]))).put(FlightPlan.r8(f.lon(t.E[i]))).put(""));
                return new JSONObject().put("name", f.name).put("frame", "geo").put("pts", a).toString();
            }
            default: {
                StringBuilder s = new StringBuilder("t_s,lat,lon,alt_m,speed_ms,yaw_deg,s_m\n"); if (t.n < 2) throw new IllegalArgumentException("Plán potřebuje aspoň dva body");
                for (int i = 0; i < t.n; i++) s.append(String.format(Locale.US, "%.2f,%.8f,%.8f,%.2f,%.2f,%.1f,%.2f\n", t.T[i], f.lat(t.N[i]), f.lon(t.E[i]), t.A[i], t.V[i], t.Y[i], t.S[i]));
                return s.toString();
            }
        }
    }
    static String esc(String s) { return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\"", "&quot;"); }

    /** Mise pro PC (maros/mission.py): nejvys 24 bodu, vyska nad mistem vzletu, 1-9 kol. */
    static JSONObject pc(Traj t) throws Exception {
        FlightPlan f = t.f; if (t.n < 2) throw new IllegalArgumentException("Plán potřebuje aspoň dva body"); boolean line = f.curve == FlightPlan.C_LINE && f.pts.size() <= 24 && f.altRef == FlightPlan.REL; int[] ix;
        if (line) { ix = new int[f.pts.size()]; for (int i = 0; i < ix.length; i++) ix[i] = t.idx(t.ptS[i]); } else ix = t.simplify(24, 0.4);
        JSONObject o = new JSONObject(); o.put("format", "maros-mission"); o.put("version", 1); o.put("name", f.name.length() > 16 ? f.name.substring(0, 16) : f.name);
        o.put("end", f.end == FlightPlan.E_LAND ? "LAND" : f.end == FlightPlan.E_RTH ? "RTH+LAND" : "HOLD"); o.put("loops", Math.min(9, f.loops)); o.put("takeoff_m", Math.max(0.5, Math.min(25, FlightPlan.r3(rel(t, 0)))));
        if (!Double.isNaN(f.homeLat)) o.put("home", new JSONArray().put(f.homeLat).put(f.homeLon));
        JSONArray a = new JSONArray();
        for (int q = 0; q < ix.length; q++) {
            int i = ix[q], hold = 0; double v = 0; for (int j = q == 0 ? 0 : ix[q - 1]; j <= i; j++) v = Math.max(v, t.V[j]); if (q == 0) v = f.speed;
            for (int k = 0; k < f.pts.size(); k++) if (f.pts.get(k).hold > 0 && Math.abs(t.ptS[k] - t.S[i]) <= t.ds) hold = f.pts.get(k).hold;
            JSONObject j = new JSONObject(); j.put("lat", FlightPlan.r8(line ? f.pts.get(q).lat : f.lat(t.N[i]))); j.put("lon", FlightPlan.r8(line ? f.pts.get(q).lon : f.lon(t.E[i])));
            j.put("alt_m", FlightPlan.r3(rel(t, i))); j.put("speed_ms", Math.round(Math.max(0.5, v) * 10) / 10.0); j.put("hold_s", Math.min(250, hold)); j.put("action", "FLY"); a.put(j);
        }
        o.put("waypoints", a); return o;
    }

    // ------------------------------------------------------------ cteni
    public static FlightPlan read(String fileName, byte[] b) throws Exception {
        String s = new String(b, "UTF-8"); if (s.startsWith("\uFEFF")) s = s.substring(1); String q = s.trim(); FlightPlan f;
        if (q.startsWith("{")) f = json(new JSONObject(q));
        else if (q.startsWith("<")) f = xml(q);
        else f = Litchi.is(q.substring(0, Math.max(0, q.indexOf('\n')))) ? Litchi.read(q) : csv(q);
        if (f.pts.isEmpty()) throw new IllegalArgumentException("V souboru nejsou žádné body");
        String n = fileName.replaceAll("(?i)(\\.plan|\\.mise|\\.litchi)?\\.(json|mission|gpx|kml|csv|xml)$", ""); if (n.length() > 0) f.name = n;
        return f;
    }
    private static FlightPlan json(JSONObject o) {
        if ("maros-flightplan".equals(o.optString("format"))) return FlightPlan.fromJson(o);
        FlightPlan f = new FlightPlan();
        if ("maros-mission".equals(o.optString("format"))) {
            String e = o.optString("end", "LAND"); f.end = e.startsWith("RTH") ? FlightPlan.E_RTH : e.equals("LAND") ? FlightPlan.E_LAND : FlightPlan.E_HOLD; f.loops = Math.max(1, o.optInt("loops", 1));
            JSONArray h = o.optJSONArray("home"); if (h != null && FlightPlan.okLL(h.optDouble(0), h.optDouble(1))) { f.homeLat = h.optDouble(0); f.homeLon = h.optDouble(1); }
            JSONArray a = o.optJSONArray("waypoints");
            for (int i = 0; a != null && i < a.length(); i++) { JSONObject j = a.optJSONObject(i); FlightPlan.P p = pt(j.optDouble("lat"), j.optDouble("lon"), j.optDouble("alt_m", 3), i); p.speed = j.optDouble("speed_ms", 0); p.hold = j.optInt("hold_s", 0); f.pts.add(p); if ("LAND".equals(j.optString("action"))) f.end = FlightPlan.E_LAND; }
            return f;
        }
        if (o.optJSONArray("pts") != null) { JSONArray a = o.optJSONArray("pts"); for (int i = 0; i < a.length(); i++) { JSONArray q = a.optJSONArray(i); f.pts.add(pt(q.optDouble(0), q.optDouble(1), 10, i)); } return f; }      // MAROS/routes
        if (o.optJSONArray("wps") != null) { f.altRef = FlightPlan.AGL; JSONArray a = o.optJSONArray("wps"); for (int i = 0; i < a.length(); i++) { JSONObject q = a.optJSONObject(i); f.pts.add(pt(q.optDouble("lat"), q.optDouble("lon"), q.optDouble("alt", 50), i)); } return f; }      // trasa z mapy
        throw new IllegalArgumentException("Neznámý JSON");
    }
    static FlightPlan.P pt(double la, double lo, double al, int i) { if (!FlightPlan.okLL(la, lo)) throw new IllegalArgumentException("Bod " + (i + 1) + ": neplatná poloha"); return new FlightPlan.P(la, lo, FlightPlan.num(al, -500, 9000, 10)); }

    private static FlightPlan xml(String s) throws Exception {
        if (s.contains("<!DOCTYPE") || s.contains("<!ENTITY")) throw new IllegalArgumentException("XML s DOCTYPE nečtu");
        Element r = DocumentBuilderFactory.newInstance().newDocumentBuilder().parse(new ByteArrayInputStream(s.getBytes("UTF-8"))).getDocumentElement(); String root = local(r.getNodeName()); FlightPlan f = new FlightPlan();
        if (root.equalsIgnoreCase("mission")) {
            List<InavProto.Wp> l = new ArrayList<InavProto.Wp>(); List<Element> it = new ArrayList<Element>(); all(r, "missionitem", it); all(r, "MISSIONITEM", it);
            for (Element e : it) {
                String a = at(e, "action").toUpperCase(Locale.ROOT); int act = -1; for (int i = 1; i < ACT.length; i++) if (ACT[i].length() > 0 && ACT[i].equals(a)) act = i;
                if (act < 0) throw new IllegalArgumentException("Akce „" + a + "“ není podporovaná");
                InavProto.Wp w = new InavProto.Wp(act, (int) Math.round(d(at(e, "lat")) * 1e7), (int) Math.round(d(at(e, "lon")) * 1e7), (int) Math.round(d(at(e, "alt")) * 100), (int) d(at(e, "parameter1")));
                w.p2 = (int) d(at(e, "parameter2")); w.p3 = (int) d(at(e, "parameter3")); w.flag = (int) d(at(e, "flag")); l.add(w); if (w.flag == InavProto.WP_LAST) break;      // vic misi v souboru: jen prvni
            }
            return fromInav(l);
        }
        if (root.equalsIgnoreCase("gpx")) {
            for (String tag : new String[] { "rtept", "trkpt", "wpt" }) { List<Element> l = new ArrayList<Element>(); all(r, tag, l); if (l.isEmpty()) continue;
                int st = Math.max(1, (l.size() + 499) / 500); for (int i = 0; i < l.size(); i += st) { Element e = l.get(i); List<Element> el = new ArrayList<Element>(); all(e, "ele", el); f.pts.add(pt(d(at(e, "lat")), d(at(e, "lon")), el.isEmpty() ? 10 : d(el.get(0).getTextContent()), i)); }
                if (tag.equals("trkpt")) f.curve = FlightPlan.C_SMOOTH; return f; }
            return f;
        }
        if (root.equalsIgnoreCase("kml")) {
            List<Element> l = new ArrayList<Element>(), c = new ArrayList<Element>(); all(r, "LineString", l); if (!l.isEmpty()) all(l.get(0), "coordinates", c); else all(r, "coordinates", c); f.altRef = FlightPlan.AGL; int i = 0;
            StringBuilder all = new StringBuilder(); for (Element e : c) all.append(e.getTextContent()).append(' '); String[] q = all.toString().trim().split("\\s+"); int st = Math.max(1, (q.length + 499) / 500);
            for (int k = 0; k < q.length; k += st) { String[] x = q[k].split(","); if (x.length < 2) continue; f.pts.add(pt(d(x[1]), d(x[0]), x.length > 2 ? d(x[2]) : 10, i++)); }
            return f;
        }
        throw new IllegalArgumentException("Neznámé XML <" + root + ">");
    }
    static String local(String n) { int i = n.indexOf(':'); return i < 0 ? n : n.substring(i + 1); }
    static String at(Element e, String n) { return e.hasAttribute(n) ? e.getAttribute(n) : ""; }
    static double d(String s) { s = s.trim(); if (s.length() == 0) return 0; return Double.parseDouble(s); }
    static void all(Element e, String tag, List<Element> o) { NodeList l = e.getChildNodes(); for (int i = 0; i < l.getLength(); i++) if (l.item(i).getNodeType() == Node.ELEMENT_NODE) { Element x = (Element) l.item(i); if (local(x.getNodeName()).equals(tag)) o.add(x); all(x, tag, o); } }

    /** CSV s hlavickou (lat, lon, alt / alt_m, speed_ms) nebo bez ni: lat, lon, vyska. Husta trajektorie se zjednodusi. */
    private static FlightPlan csv(String s) {
        FlightPlan f = new FlightPlan(); int la = 0, lo = 1, al = 2, sp = -1; boolean first = true; int row = 0; List<FlightPlan.P> l = new ArrayList<FlightPlan.P>();
        for (String ln : s.split("\r?\n")) {
            row++; if (ln.trim().length() == 0 || ln.startsWith("#")) continue; String[] c = ln.split("[,;\t]");
            if (first) { first = false; if (ln.matches(".*[A-Za-z]{3}.*")) { la = lo = -1; al = -1; for (int i = 0; i < c.length; i++) { String h = c[i].trim().toLowerCase(Locale.ROOT); if (h.startsWith("lat")) la = i; else if (h.startsWith("lon") || h.equals("lng")) lo = i; else if (al < 0 && (h.startsWith("alt") || h.startsWith("vys"))) al = i; else if (h.startsWith("speed")) sp = i; } if (la < 0 || lo < 0) throw new IllegalArgumentException("CSV potřebuje sloupce lat a lon"); continue; } }
            try { FlightPlan.P p = pt(d(c[la]), d(c[lo]), al >= 0 && al < c.length ? d(c[al]) : 10, l.size()); if (sp >= 0 && sp < c.length) p.speed = Math.max(0, d(c[sp])); l.add(p); }
            catch (RuntimeException e) { throw new IllegalArgumentException("CSV řádek " + row + " nejde přečíst"); }
        }
        if (l.size() <= 60) { f.pts.addAll(l); return f; }
        FlightPlan q = new FlightPlan(); int st = Math.max(1, l.size() / 1500); for (int i = 0; i < l.size(); i += st) { FlightPlan.P p = l.get(i).copy(); p.speed = 0; q.pts.add(p); } q.pts.add(l.get(l.size() - 1).copy());
        double vm = 0; for (FlightPlan.P p : l) vm = Math.max(vm, p.speed); Traj t = new Traj(q); if (t.n < 2) return q;
        for (int i : t.simplify(60, 0.3)) f.pts.add(new FlightPlan.P(q.lat(t.N[i]), q.lon(t.E[i]), t.A[i])); f.curve = FlightPlan.C_SMOOTH; if (vm > 0) f.speed = Math.max(0.3, Math.min(40, vm)); return f;
    }
}
