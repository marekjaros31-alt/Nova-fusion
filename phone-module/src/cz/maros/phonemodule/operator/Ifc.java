package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Cteni IFC (STEP, IFC2x3 / IFC4) bez knihoven: patra (IfcBuildingStorey), mistnosti (IfcSpace s nazvem, cislem
 * a plochou), stavebni prvky jako trojuhelniky s barvou ze stylu. Geometrie: IfcExtrudedAreaSolid (profil libovolny
 * polygon – IfcIndexedPolyCurve / IfcPolyline –, obdelnik, kruh), IfcTriangulatedFaceSet, IfcPolygonalFaceSet,
 * IfcFacetedBrep; umisteni IfcLocalPlacement (retezec) a IfcAxis2Placement3D. Oblouky v krivkach se nahradi usecku.
 * Ciste Java (testy na PC).
 */
final class Ifc {
    private Ifc() { }

    /** Entita: typ a argumenty (String, Double, Ref, List, Enum, null). */
    static final class E { String type; List<Object> a; }
    static final class Ref { final int id; Ref(int i) { id = i; } }
    static final class Enum { final String v; Enum(String s) { v = s; } }

    private final Map<Integer, E> ents = new HashMap<Integer, E>();
    private final Map<Integer, double[]> plc = new HashMap<Integer, double[]>();
    private final Map<Integer, Integer> itemColor = new HashMap<Integer, Integer>();
    private final Map<Integer, Integer> itemAlpha = new HashMap<Integer, Integer>();

    static PropModel.Raw parse(String text) throws Exception {
        Ifc f = new Ifc();
        f.read(text);
        return f.build();
    }

    // ------------------------------------------------------------ STEP

    private void read(String t) throws Exception {
        int d = t.indexOf("DATA;");
        if (d < 0 || !t.startsWith("ISO-10303-21")) throw new Exception("Není soubor IFC (STEP)");
        int i = d + 5, n = t.length();
        while (i < n) {
            int h = t.indexOf('#', i);
            if (h < 0) break;
            int eq = t.indexOf('=', h);
            if (eq < 0) break;
            int id;
            try { id = Integer.parseInt(t.substring(h + 1, eq).trim()); } catch (NumberFormatException e) { i = h + 1; continue; }
            int p = eq + 1;
            while (p < n && Character.isWhitespace(t.charAt(p))) p++;
            int lp = t.indexOf('(', p);
            if (lp < 0) break;
            E e = new E();
            e.type = t.substring(p, lp).trim().toUpperCase(java.util.Locale.ROOT);
            int[] pos = { lp };
            e.a = list(t, pos);
            ents.put(id, e);
            int semi = pos[0];
            while (semi < n && t.charAt(semi) != ';') semi++;
            i = semi + 1;
            if (t.startsWith("ENDSEC", skipWs(t, i))) break;
        }
        if (ents.isEmpty()) throw new Exception("IFC bez entit");
    }

    private static int skipWs(String t, int i) { while (i < t.length() && Character.isWhitespace(t.charAt(i))) i++; return i; }

    /** Seznam od '(' na pos[0]; po navratu pos[0] za ')'. */
    private static List<Object> list(String t, int[] pos) {
        List<Object> out = new ArrayList<Object>();
        int i = pos[0] + 1, n = t.length();
        while (i < n) {
            char c = t.charAt(i);
            if (Character.isWhitespace(c) || c == ',') { i++; continue; }
            if (c == ')') { i++; break; }
            if (c == '(') { int[] p = { i }; out.add(list(t, p)); i = p[0]; continue; }
            if (c == '\'') {
                StringBuilder sb = new StringBuilder();
                i++;
                while (i < n) {
                    char q = t.charAt(i);
                    if (q == '\'') { if (i + 1 < n && t.charAt(i + 1) == '\'') { sb.append('\''); i += 2; continue; } i++; break; }
                    sb.append(q); i++;
                }
                out.add(decode(sb.toString()));
                continue;
            }
            if (c == '$' || c == '*') { out.add(null); i++; continue; }
            if (c == '#') { int j = i + 1; while (j < n && Character.isDigit(t.charAt(j))) j++; out.add(new Ref(Integer.parseInt(t.substring(i + 1, j)))); i = j; continue; }
            if (c == '.') { int j = t.indexOf('.', i + 1); out.add(new Enum(t.substring(i + 1, j))); i = j + 1; continue; }
            if (Character.isLetter(c)) {                                   // typovana hodnota IFCLABEL('x')
                int j = i; while (j < n && (Character.isLetterOrDigit(t.charAt(j)) || t.charAt(j) == '_')) j++;
                if (j < n && t.charAt(j) == '(') { int[] p = { j }; List<Object> v = list(t, p); out.add(v.isEmpty() ? null : v.get(0)); i = p[0]; }
                else i = j;
                continue;
            }
            int j = i; while (j < n && "+-0123456789.eE".indexOf(t.charAt(j)) >= 0) j++;
            if (j == i) { i++; continue; }
            try { out.add(Double.parseDouble(t.substring(i, j))); } catch (NumberFormatException e) { out.add(null); }
            i = j;
        }
        pos[0] = i;
        return out;
    }

    /** Retezce STEP: \X2\hhhh\X0\ (UTF-16), \X\hh (Latin-1), \S\c. */
    static String decode(String s) {
        if (s.indexOf('\\') < 0) return s;
        StringBuilder o = new StringBuilder();
        for (int i = 0; i < s.length(); ) {
            if (s.startsWith("\\X2\\", i)) {
                int e = s.indexOf("\\X0\\", i + 4);
                if (e < 0) break;
                String h = s.substring(i + 4, e);
                for (int k = 0; k + 4 <= h.length(); k += 4) o.append((char) Integer.parseInt(h.substring(k, k + 4), 16));
                i = e + 4;
            } else if (s.startsWith("\\X\\", i) && i + 5 <= s.length()) { o.append((char) Integer.parseInt(s.substring(i + 3, i + 5), 16)); i += 5; }
            else if (s.startsWith("\\S\\", i) && i + 4 <= s.length()) { o.append((char) (s.charAt(i + 3) + 128)); i += 4; }
            else { o.append(s.charAt(i)); i++; }
        }
        return o.toString();
    }

    private E ent(Object r) { return r instanceof Ref ? ents.get(((Ref) r).id) : null; }
    private static double num(Object o, double def) { return o instanceof Double ? (Double) o : def; }
    private static String str(Object o) { return o instanceof String ? (String) o : ""; }
    @SuppressWarnings("unchecked")
    private static List<Object> lst(Object o) { return o instanceof List ? (List<Object>) o : new ArrayList<Object>(); }
    private static Object arg(E e, int i) { return e != null && i < e.a.size() ? e.a.get(i) : null; }

    // ------------------------------------------------------------ souradnice

    private double[] pt(Object r) {
        E e = ent(r);
        List<Object> c = lst(arg(e, 0));
        return new double[] { num(c.size() > 0 ? c.get(0) : null, 0), num(c.size() > 1 ? c.get(1) : null, 0), num(c.size() > 2 ? c.get(2) : null, 0) };
    }

    private double[] dir(Object r, double[] def) {
        E e = ent(r);
        if (e == null) return def;
        List<Object> c = lst(arg(e, 0));
        double x = num(c.size() > 0 ? c.get(0) : null, 0), y = num(c.size() > 1 ? c.get(1) : null, 0), z = num(c.size() > 2 ? c.get(2) : null, 0);
        double l = Math.sqrt(x * x + y * y + z * z);
        return l < 1e-12 ? def : new double[] { x / l, y / l, z / l };
    }

    /** IfcAxis2Placement3D / 2D -> matice (sloupce x, y, z, posun). */
    private double[] axis(Object r) {
        E e = ent(r);
        if (e == null) return PropModel.ident();
        double[] o = pt(arg(e, 0));
        boolean d2 = e.type.equals("IFCAXIS2PLACEMENT2D");
        double[] z = d2 ? new double[] { 0, 0, 1 } : dir(arg(e, 1), new double[] { 0, 0, 1 });
        double[] x = dir(arg(e, d2 ? 1 : 2), new double[] { 1, 0, 0 });
        double dt = x[0] * z[0] + x[1] * z[1] + x[2] * z[2];
        x = new double[] { x[0] - dt * z[0], x[1] - dt * z[1], x[2] - dt * z[2] };
        double l = Math.sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
        if (l < 1e-9) x = Math.abs(z[0]) < 0.9 ? new double[] { 1, 0, 0 } : new double[] { 0, 1, 0 }; else { x[0] /= l; x[1] /= l; x[2] /= l; }
        double[] y = { z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0] };
        return new double[] { x[0], x[1], x[2], 0, y[0], y[1], y[2], 0, z[0], z[1], z[2], 0, o[0], o[1], o[2], 1 };
    }

    private double[] placement(Object r, int depth) {
        E e = ent(r);
        if (e == null || depth > 32) return PropModel.ident();
        int id = ((Ref) r).id;
        double[] c = plc.get(id);
        if (c != null) return c;
        double[] m = e.type.equals("IFCLOCALPLACEMENT") ? PropModel.mulM(placement(arg(e, 0), depth + 1), axis(arg(e, 1))) : PropModel.ident();
        plc.put(id, m);
        return m;
    }

    private static double[] tr(double[] m, double x, double y, double z) {
        return new double[] { m[0] * x + m[4] * y + m[8] * z + m[12], m[1] * x + m[5] * y + m[9] * z + m[13], m[2] * x + m[6] * y + m[10] * z + m[14] };
    }

    // ------------------------------------------------------------ styly

    private void styles() {
        for (E e : ents.values()) {
            if (!e.type.equals("IFCSTYLEDITEM")) continue;
            Object item = arg(e, 0);
            if (!(item instanceof Ref)) continue;
            int[] ca = color(arg(e, 1), 0);
            if (ca != null) { itemColor.put(((Ref) item).id, ca[0]); itemAlpha.put(((Ref) item).id, ca[1]); }
        }
    }

    /** {barva, pruhlednost 0..255} z libovolneho stylu (seznamy, prirazeni, povrch, stinovani/rendering). */
    private int[] color(Object o, int depth) {
        if (depth > 6) return null;
        if (o instanceof List) { for (Object x : lst(o)) { int[] c = color(x, depth + 1); if (c != null) return c; } return null; }
        E e = ent(o);
        if (e == null) return null;
        if (e.type.equals("IFCPRESENTATIONSTYLEASSIGNMENT")) return color(arg(e, 0), depth + 1);
        if (e.type.equals("IFCSURFACESTYLE")) return color(arg(e, 2), depth + 1);
        if (e.type.equals("IFCSURFACESTYLESHADING") || e.type.equals("IFCSURFACESTYLERENDERING")) {
            E c = ent(arg(e, 0));
            if (c == null || !c.type.equals("IFCCOLOURRGB")) return null;
            double tp = num(arg(e, 1), 0);
            return new int[] { PropModel.rgb(num(arg(c, 1), 0.8), num(arg(c, 2), 0.8), num(arg(c, 3), 0.8)), (int) Math.round(Math.max(0, Math.min(1, tp)) * 255) };
        }
        return null;
    }

    // ------------------------------------------------------------ geometrie

    private static final String[] PRODUCTS = { "IFCWALL", "IFCWALLSTANDARDCASE", "IFCSLAB", "IFCWINDOW", "IFCDOOR", "IFCROOF", "IFCSTAIR", "IFCSTAIRFLIGHT",
            "IFCRAILING", "IFCCHIMNEY", "IFCBEAM", "IFCCOLUMN", "IFCMEMBER", "IFCPLATE", "IFCCOVERING", "IFCFOOTING", "IFCRAMP", "IFCRAMPFLIGHT",
            "IFCBUILDINGELEMENTPROXY", "IFCFURNISHINGELEMENT", "IFCFURNITURE", "IFCCURTAINWALL", "IFCFLOWTERMINAL", "IFCSANITARYTERMINAL",
            "IFCSHADINGDEVICE", "IFCOPENINGELEMENT", "IFCSPACE" };

    private PropModel.Raw build() throws Exception {
        PropModel.Raw r = new PropModel.Raw();
        r.fmt = "IFC"; r.yUp = false;
        double unit = 1;
        for (E e : ents.values())
            if (e.type.equals("IFCSIUNIT") && arg(e, 1) instanceof Enum && ((Enum) arg(e, 1)).v.equals("LENGTHUNIT")) {
                Object pre = arg(e, 2);
                String p = pre instanceof Enum ? ((Enum) pre).v : "";
                unit = p.equals("MILLI") ? 0.001 : p.equals("CENTI") ? 0.01 : p.equals("DECI") ? 0.1 : p.equals("KILO") ? 1000 : 1;
            }
        r.unitHint = unit;
        styles();
        // patra
        Map<Integer, Integer> storeyOf = new HashMap<Integer, Integer>();
        List<int[]> st = new ArrayList<int[]>();
        for (Map.Entry<Integer, E> en : ents.entrySet()) {
            E e = en.getValue();
            if (!e.type.equals("IFCBUILDINGSTOREY")) continue;
            PropModel.Storey s = new PropModel.Storey();
            s.name = str(arg(e, 2));
            double[] m = placement(arg(e, 5), 0);
            s.z = arg(e, 5) != null ? m[14] : num(arg(e, 9), 0);
            r.storeys.add(s);
            st.add(new int[] { en.getKey() });
        }
        // serazeni pater podle vysky
        for (int i = 0; i < r.storeys.size(); i++) for (int j = i + 1; j < r.storeys.size(); j++)
            if (r.storeys.get(j).z < r.storeys.get(i).z) {
                PropModel.Storey a = r.storeys.get(i); r.storeys.set(i, r.storeys.get(j)); r.storeys.set(j, a);
                int[] b = st.get(i); st.set(i, st.get(j)); st.set(j, b);
            }
        Map<Integer, Integer> storeyIdx = new HashMap<Integer, Integer>();
        for (int i = 0; i < st.size(); i++) storeyIdx.put(st.get(i)[0], i);
        for (E e : ents.values()) {
            boolean agg = e.type.equals("IFCRELAGGREGATES"), cont = e.type.equals("IFCRELCONTAINEDINSPATIALSTRUCTURE");
            if (!agg && !cont) continue;
            Object parent = arg(e, agg ? 4 : 5), kids = arg(e, agg ? 5 : 4);
            if (!(parent instanceof Ref) || !storeyIdx.containsKey(((Ref) parent).id)) continue;
            for (Object k : lst(kids)) if (k instanceof Ref) storeyOf.put(((Ref) k).id, storeyIdx.get(((Ref) parent).id));
        }
        // adresa a nazev
        for (E e : ents.values()) {
            if (e.type.equals("IFCPOSTALADDRESS")) {
                StringBuilder sb = new StringBuilder();
                for (Object l : lst(arg(e, 4))) if (l instanceof String) sb.append(sb.length() > 0 ? ", " : "").append(l);
                String town = str(arg(e, 7));
                r.address = sb + (town.length() > 0 ? (sb.length() > 0 ? ", " : "") + town : "");
            }
            if (e.type.equals("IFCBUILDING") && r.title.length() == 0) r.title = str(arg(e, 2));
            if (e.type.equals("IFCPROJECT") && r.title.length() == 0) r.title = str(arg(e, 2));
        }
        // plochy mistnosti z vlastnosti
        Map<Integer, Double> roomArea = new HashMap<Integer, Double>();
        for (E e : ents.values()) {
            if (!e.type.equals("IFCRELDEFINESBYPROPERTIES")) continue;
            E ps = ent(arg(e, 5));
            if (ps == null || !ps.type.equals("IFCPROPERTYSET")) continue;
            for (Object pr : lst(arg(ps, 4))) {
                E pv = ent(pr);
                if (pv == null || !pv.type.equals("IFCPROPERTYSINGLEVALUE")) continue;
                String nm = str(arg(pv, 0)).toLowerCase(java.util.Locale.ROOT);
                if ((nm.startsWith("plocha") || nm.equals("netfloorarea") || nm.equals("grossfloorarea")) && arg(pv, 2) instanceof Double)
                    for (Object o : lst(arg(e, 4))) if (o instanceof Ref) roomArea.put(((Ref) o).id, (Double) arg(pv, 2));
            }
        }
        // prvky
        for (Map.Entry<Integer, E> en : ents.entrySet()) {
            E e = en.getValue();
            boolean prod = false;
            for (String p : PRODUCTS) if (e.type.equals(p)) prod = true;
            if (!prod || e.type.equals("IFCOPENINGELEMENT")) continue;
            double[] m = placement(arg(e, 5), 0);
            E pds = ent(arg(e, 6));
            if (pds == null) continue;
            boolean space = e.type.equals("IFCSPACE");
            byte k = e.type.equals("IFCDOOR") ? PropModel.K_DOOR : e.type.equals("IFCWINDOW") ? PropModel.K_GLASS : e.type.startsWith("IFCSTAIR") || e.type.startsWith("IFCRAMP") ? PropModel.K_STAIR
                    : e.type.equals("IFCROOF") ? PropModel.K_ROOF : PropModel.K_SOLID;
            int def = e.type.equals("IFCWINDOW") ? 0xFF8CBFE5 : e.type.equals("IFCDOOR") ? 0xFF8C6640 : e.type.equals("IFCROOF") ? 0xFF9E4533 : e.type.equals("IFCSLAB") ? 0xFFCCCCCC : 0xFFEDE5D6;
            List<float[]> tris = new ArrayList<float[]>();
            List<Integer> cols = new ArrayList<Integer>();
            List<double[]> outline = new ArrayList<double[]>();
            for (Object rep : lst(arg(pds, 2))) {
                E sr = ent(rep);
                if (sr == null) continue;
                String id = str(arg(sr, 1));
                if (id.length() > 0 && !id.equalsIgnoreCase("Body") && !id.equalsIgnoreCase("Facetation")) continue;
                for (Object it : lst(arg(sr, 3))) item(it, m, def, tris, cols, outline, 0);
            }
            if (space) {
                if (outline.isEmpty() && tris.isEmpty()) continue;
                PropModel.Room rm = new PropModel.Room();
                rm.number = str(arg(e, 2)); rm.name = str(arg(e, 7));
                if (rm.name.length() == 0) { rm.name = rm.number; rm.number = ""; }
                Integer si = storeyOf.get(en.getKey());
                double z0 = Double.MAX_VALUE, z1 = -Double.MAX_VALUE;
                for (float[] t : tris) for (int q = 0; q < 3; q++) { z0 = Math.min(z0, t[q * 3 + 2]); z1 = Math.max(z1, t[q * 3 + 2]); }
                if (outline.isEmpty()) { for (float[] t : tris) for (int q = 0; q < 3; q++) outline.add(new double[] { t[q * 3], t[q * 3 + 1], t[q * 3 + 2] }); outline = hull(outline); }
                rm.x = new double[outline.size()]; rm.y = new double[outline.size()];
                double a = 0, cx = 0, cy = 0;
                for (int i = 0; i < outline.size(); i++) { rm.x[i] = outline.get(i)[0]; rm.y[i] = outline.get(i)[1]; }
                for (int i = 0, j = rm.x.length - 1; i < rm.x.length; j = i++) {
                    double c = rm.x[j] * rm.y[i] - rm.x[i] * rm.y[j];
                    a += c; cx += (rm.x[j] + rm.x[i]) * c; cy += (rm.y[j] + rm.y[i]) * c;
                }
                if (Math.abs(a) > 1e-9) { rm.cx = cx / (3 * a); rm.cy = cy / (3 * a); } else { rm.cx = rm.x.length > 0 ? rm.x[0] : 0; rm.cy = rm.y.length > 0 ? rm.y[0] : 0; }
                rm.z0 = z0 == Double.MAX_VALUE ? 0 : z0; rm.z1 = z1 == -Double.MAX_VALUE ? 0 : z1;
                rm.area = roomArea.containsKey(en.getKey()) ? roomArea.get(en.getKey()) : Math.abs(a) / 2 * unit * unit;
                if (si != null) rm.storey = si;
                else for (int i = 0; i < r.storeys.size(); i++) if (r.storeys.get(i).z <= rm.z0 + 0.3 / unit) rm.storey = i;
                r.rooms.add(rm);
                continue;
            }
            for (int i = 0; i < tris.size(); i++) {
                float[] t = tris.get(i);
                r.add(new float[] { t[0], t[1], t[2] }, new float[] { t[3], t[4], t[5] }, new float[] { t[6], t[7], t[8] }, cols.get(i), k);
            }
        }
        if (r.tri.isEmpty()) throw new Exception("V IFC není podporovaná geometrie (vytažené profily, sítě trojúhelníků, B-rep)");
        return r;
    }

    /** Polozka tvaru -> trojuhelniky (v souradnicich projektu), barva ze stylu polozky. outline = pudorys u vytazeni. */
    private void item(Object it, double[] m, int def, List<float[]> tris, List<Integer> cols, List<double[]> outline, int depth) {
        E e = ent(it);
        if (e == null || depth > 8) return;
        int col = def;
        Integer c = itemColor.get(((Ref) it).id);
        if (c != null) col = c;
        if (e.type.equals("IFCEXTRUDEDAREASOLID")) {
            List<double[]> prof = profile(arg(e, 0));
            if (prof.size() < 3) return;
            double[] pm = PropModel.mulM(m, arg(e, 1) != null ? axis(arg(e, 1)) : PropModel.ident());
            double[] d = dir(arg(e, 2), new double[] { 0, 0, 1 });
            double depthV = num(arg(e, 3), 0);
            extrude(prof, pm, d, depthV, col, tris, cols);
            if (outline.isEmpty()) for (double[] p : prof) outline.add(tr(pm, p[0], p[1], 0));
        } else if (e.type.equals("IFCTRIANGULATEDFACESET") || e.type.equals("IFCPOLYGONALFACESET")) {
            List<double[]> pts = new ArrayList<double[]>();
            E pl = ent(arg(e, 0));
            for (Object p : lst(arg(pl, 0))) { List<Object> q = lst(p); pts.add(tr(m, num(q.get(0), 0), num(q.get(1), 0), q.size() > 2 ? num(q.get(2), 0) : 0)); }
            if (e.type.equals("IFCTRIANGULATEDFACESET")) {
                for (Object f : lst(arg(e, 3))) { List<Object> q = lst(f); if (q.size() < 3) continue; poly(new int[] { idx(q.get(0)), idx(q.get(1)), idx(q.get(2)) }, pts, col, tris, cols); }
            } else for (Object f : lst(arg(e, 2))) {
                E fe = ent(f);
                if (fe == null) continue;
                List<Object> q = lst(arg(fe, 0));
                int[] ix = new int[q.size()];
                for (int i = 0; i < ix.length; i++) ix[i] = idx(q.get(i));
                poly(ix, pts, col, tris, cols);
            }
        } else if (e.type.equals("IFCFACETEDBREP") || e.type.equals("IFCSHELLBASEDSURFACEMODEL") || e.type.equals("IFCFACEBASEDSURFACEMODEL")) {
            List<Object> shells = e.type.equals("IFCFACETEDBREP") ? java.util.Collections.singletonList(arg(e, 0)) : lst(arg(e, 0));
            for (Object sh : shells) {
                E s = ent(sh);
                if (s == null) continue;
                for (Object f : lst(arg(s, 0))) {
                    E face = ent(f);
                    if (face == null) continue;
                    List<Object> bounds = lst(arg(face, 0));
                    if (bounds.isEmpty()) continue;
                    E fb = ent(bounds.get(0));
                    E loop = fb != null ? ent(arg(fb, 0)) : null;
                    if (loop == null || !loop.type.equals("IFCPOLYLOOP")) continue;
                    List<double[]> pts = new ArrayList<double[]>();
                    for (Object p : lst(arg(loop, 0))) { double[] q = pt(p); pts.add(tr(m, q[0], q[1], q[2])); }
                    int[] ix = new int[pts.size()];
                    for (int i = 0; i < ix.length; i++) ix[i] = i;
                    poly(ix, pts, col, tris, cols);
                }
            }
        } else if (e.type.equals("IFCMAPPEDITEM")) {
            E src = ent(arg(e, 0));
            E tgt = ent(arg(e, 1));
            if (src == null) return;
            double[] om = PropModel.mulM(m, PropModel.mulM(cart(tgt), axis(arg(src, 0))));
            E rep = ent(arg(src, 1));
            for (Object x : lst(arg(rep, 3))) item(x, om, col, tris, cols, outline, depth + 1);
        } else if (e.type.equals("IFCBOOLEANCLIPPINGRESULT") || e.type.equals("IFCBOOLEANRESULT")) {
            item(arg(e, 1), m, col, tris, cols, outline, depth + 1);        // jen prvni operand (orezani se vynecha)
        }
    }

    /** IfcCartesianTransformationOperator3D -> matice (meritko jednotne). */
    private double[] cart(E t) {
        if (t == null) return PropModel.ident();
        double[] x = dir(arg(t, 0), new double[] { 1, 0, 0 }), y = dir(arg(t, 1), new double[] { 0, 1, 0 });
        double[] o = pt(arg(t, 2));
        double s = num(arg(t, 3), 1);
        double[] z = t.a.size() > 4 ? dir(arg(t, 4), new double[] { 0, 0, 1 }) : new double[] { x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0] };
        return new double[] { x[0] * s, x[1] * s, x[2] * s, 0, y[0] * s, y[1] * s, y[2] * s, 0, z[0] * s, z[1] * s, z[2] * s, 0, o[0], o[1], o[2], 1 };
    }

    private static int idx(Object o) { return (int) Math.round(num(o, 1)) - 1; }

    private static void poly(int[] ix, List<double[]> pts, int col, List<float[]> tris, List<Integer> cols) {
        for (int i : ix) if (i < 0 || i >= pts.size()) return;
        for (int i = 1; i + 1 < ix.length; i++) {
            double[] a = pts.get(ix[0]), b = pts.get(ix[i]), c = pts.get(ix[i + 1]);
            tris.add(new float[] { (float) a[0], (float) a[1], (float) a[2], (float) b[0], (float) b[1], (float) b[2], (float) c[0], (float) c[1], (float) c[2] });
            cols.add(col);
        }
    }

    /** Profil v rovine XY profilu (s jeho umistenim). */
    private List<double[]> profile(Object r) {
        List<double[]> out = new ArrayList<double[]>();
        E e = ent(r);
        if (e == null) return out;
        if (e.type.equals("IFCARBITRARYCLOSEDPROFILEDEF") || e.type.equals("IFCARBITRARYPROFILEDEFWITHVOIDS")) out = curve(arg(e, 2));
        else if (e.type.equals("IFCRECTANGLEPROFILEDEF") || e.type.equals("IFCRECTANGLEHOLLOWPROFILEDEF")) {
            double w = num(arg(e, 3), 0) / 2, h = num(arg(e, 4), 0) / 2;
            out.add(new double[] { -w, -h }); out.add(new double[] { w, -h }); out.add(new double[] { w, h }); out.add(new double[] { -w, h });
        } else if (e.type.equals("IFCCIRCLEPROFILEDEF") || e.type.equals("IFCCIRCLEHOLLOWPROFILEDEF")) {
            double rr = num(arg(e, 3), 0);
            for (int i = 0; i < 16; i++) { double a = 2 * Math.PI * i / 16; out.add(new double[] { rr * Math.cos(a), rr * Math.sin(a) }); }
        } else if (e.type.equals("IFCELLIPSEPROFILEDEF")) {
            double a1 = num(arg(e, 3), 0), a2 = num(arg(e, 4), 0);
            for (int i = 0; i < 16; i++) { double a = 2 * Math.PI * i / 16; out.add(new double[] { a1 * Math.cos(a), a2 * Math.sin(a) }); }
        }
        if (!e.type.startsWith("IFCARBITRARY") && arg(e, 2) != null) {         // umisteni parametrickeho profilu
            double[] m = axis(arg(e, 2));
            for (double[] p : out) { double x = p[0], y = p[1]; p[0] = m[0] * x + m[4] * y + m[12]; p[1] = m[1] * x + m[5] * y + m[13]; }
        }
        // odstranit zdvojene a uzaviraci body
        List<double[]> clean = new ArrayList<double[]>();
        for (double[] p : out) if (clean.isEmpty() || Math.hypot(p[0] - clean.get(clean.size() - 1)[0], p[1] - clean.get(clean.size() - 1)[1]) > 1e-6) clean.add(p);
        if (clean.size() > 1 && Math.hypot(clean.get(0)[0] - clean.get(clean.size() - 1)[0], clean.get(0)[1] - clean.get(clean.size() - 1)[1]) < 1e-6) clean.remove(clean.size() - 1);
        return clean;
    }

    private List<double[]> curve(Object r) {
        List<double[]> out = new ArrayList<double[]>();
        E e = ent(r);
        if (e == null) return out;
        if (e.type.equals("IFCPOLYLINE")) for (Object p : lst(arg(e, 0))) { double[] q = pt(p); out.add(new double[] { q[0], q[1] }); }
        else if (e.type.equals("IFCINDEXEDPOLYCURVE")) {
            E pl = ent(arg(e, 0));
            List<double[]> pts = new ArrayList<double[]>();
            for (Object p : lst(arg(pl, 0))) { List<Object> q = lst(p); pts.add(new double[] { num(q.get(0), 0), num(q.get(1), 0) }); }
            List<Object> seg = lst(arg(e, 1));
            if (seg.isEmpty()) out.addAll(pts);
            else for (Object s : seg) for (Object i : lst(s)) {               // IfcLineIndex / IfcArcIndex: body po sobe
                int k = idx(i);
                if (k >= 0 && k < pts.size() && (out.isEmpty() || out.get(out.size() - 1) != pts.get(k))) out.add(pts.get(k));
            }
        } else if (e.type.equals("IFCCOMPOSITECURVE")) {
            for (Object s : lst(arg(e, 0))) { E seg = ent(s); if (seg != null) out.addAll(curve(arg(seg, 2))); }
        } else if (e.type.equals("IFCTRIMMEDCURVE")) out.addAll(curve(arg(e, 0)));
        return out;
    }

    /** Vytazeni polygonu: dno, vrch (ear clipping) a boky. */
    private static void extrude(List<double[]> prof, double[] m, double[] d, double depth, int col, List<float[]> tris, List<Integer> cols) {
        int n = prof.size();
        double[][] lo = new double[n][], hi = new double[n][];
        for (int i = 0; i < n; i++) {
            double x = prof.get(i)[0], y = prof.get(i)[1];
            lo[i] = tr(m, x, y, 0);
            hi[i] = tr(m, x + d[0] * depth, y + d[1] * depth, d[2] * depth);
        }
        List<int[]> cap = triangulate(prof);
        for (int[] t : cap) {
            add(lo[t[0]], lo[t[2]], lo[t[1]], col, tris, cols);
            add(hi[t[0]], hi[t[1]], hi[t[2]], col, tris, cols);
        }
        boolean ccw = area(prof) > 0;
        for (int i = 0; i < n; i++) {
            int j = (i + 1) % n;
            if (ccw) { add(lo[i], lo[j], hi[j], col, tris, cols); add(lo[i], hi[j], hi[i], col, tris, cols); }
            else { add(lo[i], hi[j], lo[j], col, tris, cols); add(lo[i], hi[i], hi[j], col, tris, cols); }
        }
    }

    private static void add(double[] a, double[] b, double[] c, int col, List<float[]> tris, List<Integer> cols) {
        tris.add(new float[] { (float) a[0], (float) a[1], (float) a[2], (float) b[0], (float) b[1], (float) b[2], (float) c[0], (float) c[1], (float) c[2] });
        cols.add(col);
    }

    static double area(List<double[]> p) {
        double a = 0;
        for (int i = 0, j = p.size() - 1; i < p.size(); j = i++) a += p.get(j)[0] * p.get(i)[1] - p.get(i)[0] * p.get(j)[1];
        return a / 2;
    }

    /** Ear clipping (vystup proti smeru hodin). */
    static List<int[]> triangulate(List<double[]> p) {
        List<int[]> out = new ArrayList<int[]>();
        int n = p.size();
        List<Integer> idx = new ArrayList<Integer>();
        boolean ccw = area(p) > 0;
        for (int i = 0; i < n; i++) idx.add(ccw ? i : n - 1 - i);
        int guard = 0;
        while (idx.size() > 3 && guard++ < n * n + 10) {
            boolean cut = false;
            for (int k = 0; k < idx.size(); k++) {
                int a = idx.get((k + idx.size() - 1) % idx.size()), b = idx.get(k), c = idx.get((k + 1) % idx.size());
                double[] A = p.get(a), B = p.get(b), C = p.get(c);
                double cr = (B[0] - A[0]) * (C[1] - A[1]) - (B[1] - A[1]) * (C[0] - A[0]);
                if (cr <= 1e-12) continue;
                boolean inside = false;
                for (int q : idx) {
                    if (q == a || q == b || q == c) continue;
                    double[] P = p.get(q);
                    if (side(A, B, P) > 0 && side(B, C, P) > 0 && side(C, A, P) > 0) { inside = true; break; }
                }
                if (inside) continue;
                out.add(new int[] { a, b, c });
                idx.remove(k);
                cut = true;
                break;
            }
            if (!cut) break;                                                 // degenerovany: zbytek vejirem
        }
        for (int i = 1; i + 1 < idx.size(); i++) out.add(new int[] { idx.get(0), idx.get(i), idx.get(i + 1) });
        return out;
    }

    private static double side(double[] a, double[] b, double[] p) { return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]); }

    private static List<double[]> hull(List<double[]> pts) {
        java.util.Collections.sort(pts, new java.util.Comparator<double[]>() { public int compare(double[] a, double[] b) { return a[0] != b[0] ? Double.compare(a[0], b[0]) : Double.compare(a[1], b[1]); } });
        List<double[]> h = new ArrayList<double[]>();
        for (int pass = 0; pass < 2; pass++) {
            int start = h.size();
            for (int i = 0; i < pts.size(); i++) {
                double[] q = pts.get(pass == 0 ? i : pts.size() - 1 - i);
                while (h.size() >= start + 2 && side(h.get(h.size() - 2), h.get(h.size() - 1), q) <= 0) h.remove(h.size() - 1);
                h.add(q);
            }
            h.remove(h.size() - 1);
        }
        return h;
    }
}
