package org.json;
import java.util.LinkedHashMap;
public class JSONObject {
    final LinkedHashMap<String, Object> m = new LinkedHashMap<String, Object>();
    public JSONObject() { }
    public JSONObject(String s) { int[] p = { 0 }; Object o = val(s, p); if (!(o instanceof JSONObject)) throw new JSONException("not object"); m.putAll(((JSONObject) o).m); }
    static void ws(String s, int[] p) { while (p[0] < s.length() && Character.isWhitespace(s.charAt(p[0]))) p[0]++; }
    static Object val(String s, int[] p) {
        ws(s, p); char c = s.charAt(p[0]);
        if (c == '{') { JSONObject o = new JSONObject(); p[0]++; ws(s, p); if (s.charAt(p[0]) == '}') { p[0]++; return o; }
            while (true) { ws(s, p); String k = (String) val(s, p); ws(s, p); p[0]++; o.m.put(k, val(s, p)); ws(s, p); char e = s.charAt(p[0]++); if (e == '}') return o; } }
        if (c == '[') { JSONArray a = new JSONArray(); p[0]++; ws(s, p); if (s.charAt(p[0]) == ']') { p[0]++; return a; }
            while (true) { a.put(val(s, p)); ws(s, p); char e = s.charAt(p[0]++); if (e == ']') return a; } }
        if (c == '"') { StringBuilder b = new StringBuilder(); p[0]++; while (s.charAt(p[0]) != '"') { char ch = s.charAt(p[0]++); if (ch == '\\') ch = s.charAt(p[0]++); b.append(ch); } p[0]++; return b.toString(); }
        if (s.startsWith("true", p[0])) { p[0] += 4; return Boolean.TRUE; }
        if (s.startsWith("false", p[0])) { p[0] += 5; return Boolean.FALSE; }
        if (s.startsWith("null", p[0])) { p[0] += 4; return null; }
        int st = p[0]; while (p[0] < s.length() && "+-0123456789.eE".indexOf(s.charAt(p[0])) >= 0) p[0]++;
        String n = s.substring(st, p[0]); if (n.contains(".") || n.contains("e") || n.contains("E")) return Double.valueOf(n); return Long.valueOf(n);
    }
    public boolean has(String k) { return m.containsKey(k); }
    public Object opt(String k) { return m.get(k); }
    public int optInt(String k, int d) { Object o = m.get(k); return o instanceof Number ? ((Number) o).intValue() : d; }
    public int optInt(String k) { return optInt(k, 0); }
    public long optLong(String k, long d) { Object o = m.get(k); return o instanceof Number ? ((Number) o).longValue() : d; }
    public double optDouble(String k, double d) { Object o = m.get(k); return o instanceof Number ? ((Number) o).doubleValue() : d; }
    public boolean optBoolean(String k, boolean d) { Object o = m.get(k); return o instanceof Boolean ? (Boolean) o : d; }
    public boolean optBoolean(String k) { return optBoolean(k, false); }
    public String optString(String k, String d) { Object o = m.get(k); return o == null ? d : o.toString(); }
    public String optString(String k) { return optString(k, ""); }
    public JSONArray optJSONArray(String k) { Object o = m.get(k); return o instanceof JSONArray ? (JSONArray) o : null; }
    public JSONObject optJSONObject(String k) { Object o = m.get(k); return o instanceof JSONObject ? (JSONObject) o : null; }
    public JSONObject put(String k, Object v) { m.put(k, v); return this; }
    public JSONObject put(String k, long v) { m.put(k, v); return this; }
    public JSONObject put(String k, double v) { m.put(k, v); return this; }
    public JSONObject put(String k, boolean v) { m.put(k, v); return this; }
}
