package cz.maros.phonemodule;

import org.json.JSONArray;
import org.json.JSONObject;

import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.InterfaceAddress;
import java.net.NetworkInterface;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Sitova rozhrani telefonu (Android 2.3+): Wi-Fi, ZeroTier / VPN (ZeroTier One na Androidu = VPN rozhrani tun),
 * mobilni data. Rozliseni "mistni" klient (stejna podsit jako Wi-Fi/ethernet) vs. "vzdaleny" (ZeroTier, VPN, smerovana sit).
 */
public final class NetInfo {
    private NetInfo() { }

    public static class If {
        public String name, ip, kind;
        public int prefix;
        public InetAddress addr, bcast;
        public boolean vpn;
    }

    static String kind(String n) {
        if (n.startsWith("zt")) return "ZeroTier";
        if (n.startsWith("tun") || n.startsWith("ppp") || n.startsWith("ipsec") || n.startsWith("wg") || n.startsWith("tap")) return "VPN (ZeroTier / jiná)";
        if (n.startsWith("wlan") || n.startsWith("swlan") || n.startsWith("ap") || n.startsWith("softap")) return "Wi-Fi";
        if (n.startsWith("eth") || n.startsWith("usb") || n.startsWith("rndis")) return "kabel / USB";
        if (n.startsWith("rmnet") || n.startsWith("ccmni") || n.startsWith("pdp") || n.startsWith("v4-rmnet")) return "mobilní data";
        return "jiné";
    }

    /** IPv4 adresy zapnutych rozhrani (bez loopbacku). */
    public static List<If> list() {
        List<If> out = new ArrayList<If>();
        try {
            for (NetworkInterface ni : Collections.list(NetworkInterface.getNetworkInterfaces())) {
                try { if (!ni.isUp() || ni.isLoopback()) continue; } catch (Throwable ignored) { }
                for (InterfaceAddress ia : ni.getInterfaceAddresses()) {
                    InetAddress a = ia.getAddress();
                    if (!(a instanceof Inet4Address)) continue;
                    If f = new If();
                    f.name = ni.getName();
                    f.ip = a.getHostAddress();
                    f.prefix = ia.getNetworkPrefixLength();
                    f.addr = a;
                    f.bcast = ia.getBroadcast();
                    f.kind = kind(f.name);
                    f.vpn = f.kind.startsWith("ZeroTier") || f.kind.startsWith("VPN");
                    out.add(f);
                }
            }
        } catch (Throwable ignored) { }
        return out;
    }

    private static volatile List<If> cache;
    private static volatile long cacheAt;

    public static boolean vpnUp() {
        for (If f : list()) if (f.vpn) return true;
        return false;
    }

    private static boolean samePrefix(byte[] a, byte[] b, int prefix) {
        if (a.length != b.length || prefix <= 0) return false;
        for (int i = 0; i < prefix; i++) {
            int bit = 7 - (i % 8);
            if (((a[i / 8] >> bit) & 1) != ((b[i / 8] >> bit) & 1)) return false;
        }
        return true;
    }

    /** Klient z mistni site: loopback nebo stejna podsit jako Wi-Fi / kabel (ne VPN/ZeroTier, ne mobilni data). */
    public static boolean isLocal(InetAddress c) {
        if (c == null) return false;
        if (c.isLoopbackAddress()) return true;
        byte[] cb = c.getAddress();
        if (cb.length == 16) {   // IPv4 mapovana v IPv6 (::ffff:a.b.c.d)
            boolean mapped = true;
            for (int i = 0; i < 10; i++) if (cb[i] != 0) mapped = false;
            if (mapped && (cb[10] & 0xff) == 0xff && (cb[11] & 0xff) == 0xff) cb = new byte[] { cb[12], cb[13], cb[14], cb[15] };
            else return c.isLinkLocalAddress();
        }
        long now = System.currentTimeMillis();
        List<If> l = cache;
        if (l == null || now - cacheAt > 5000) { l = list(); cache = l; cacheAt = now; }   // vycet rozhrani neni zadarmo
        for (If f : l) {
            if (f.vpn || "mobilní data".equals(f.kind)) continue;
            int p = f.prefix > 0 && f.prefix <= 32 ? f.prefix : 24;
            if (samePrefix(f.addr.getAddress(), cb, p)) return true;
        }
        return false;
    }

    public static JSONArray json() {
        JSONArray a = new JSONArray();
        for (If f : list()) {
            try { a.put(new JSONObject().put("name", f.name).put("ip", f.ip).put("prefix", f.prefix).put("kind", f.kind).put("vpn", f.vpn)); }
            catch (Exception ignored) { }
        }
        return a;
    }

    /** SHA-256 hesla (hex) - v modulu se uklada jen tohle. */
    public static String hash(String pw) {
        try {
            java.security.MessageDigest md = java.security.MessageDigest.getInstance("SHA-256");
            byte[] d = md.digest(("maros-remote:" + pw).getBytes("UTF-8"));
            StringBuilder sb = new StringBuilder();
            for (byte b : d) sb.append(String.format("%02x", b & 0xff));
            return sb.toString();
        } catch (Exception e) { return ""; }
    }
}
