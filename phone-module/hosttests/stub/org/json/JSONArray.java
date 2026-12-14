package org.json;
import java.util.ArrayList;
public class JSONArray {
    final ArrayList<Object> l = new ArrayList<Object>();
    public JSONArray() { }
    public int length() { return l.size(); }
    public Object opt(int i) { return i >= 0 && i < l.size() ? l.get(i) : null; }
    public int optInt(int i, int def) { Object o = opt(i); return o instanceof Number ? ((Number) o).intValue() : def; }
    public double optDouble(int i, double def) { Object o = opt(i); return o instanceof Number ? ((Number) o).doubleValue() : def; }
    public JSONObject optJSONObject(int i) { Object o = opt(i); return o instanceof JSONObject ? (JSONObject) o : null; }
    public JSONArray put(Object o) { l.add(o); return this; }
}
