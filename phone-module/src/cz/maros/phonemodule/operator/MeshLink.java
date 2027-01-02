package cz.maros.phonemodule.operator;

/** Odkaz na sdileni kanalu Meshtastic a kontrola klice (cista Java, host test MeshLinkTest). Obsah odkazu rozebira uzel (mesh_tastic.h). */
public final class MeshLink {
    private MeshLink() { }

    /** Najde v textu (schranka, sdilena zprava) odkaz na kanaly; "" = neni tam. */
    public static String find(String s) {
        if (s == null) return "";
        int i = s.indexOf("meshtastic.org/e/"); if (i < 0) return "";
        int a = i; while (a > 0 && !Character.isWhitespace(s.charAt(a - 1))) a--;
        int b = i; while (b < s.length() && !Character.isWhitespace(s.charAt(b))) b++;
        String u = s.substring(a, b); int h = u.indexOf('#');
        return h > 0 && u.length() - h > 8 ? u : "";
    }

    /** Klic kanalu: prazdny, nebo base64 s 1, 16 ci 32 bajty. */
    public static boolean keyOk(String k) {
        if (k.length() == 0) return true;
        int n = 0; boolean pad = false;
        for (int i = 0; i < k.length(); i++) {
            char c = k.charAt(i);
            if (c == '=') { pad = true; continue; }
            if (pad || !(c >= 'A' && c <= 'Z' || c >= 'a' && c <= 'z' || c >= '0' && c <= '9' || c == '+' || c == '/' || c == '-' || c == '_')) return false;
            n++;
        }
        int b = n * 6 / 8; return n % 4 != 1 && (b == 1 || b == 16 || b == 32);
    }
}
