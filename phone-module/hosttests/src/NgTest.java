import cz.maros.phonemodule.operator.NavGuard;
import org.json.JSONObject;
public class NgTest {
    static int fails = 0;
    static void check(boolean c, String m) { if (!c) { System.out.println("FAIL " + m); fails++; } }
    public static void main(String[] a) throws Exception {
        NavGuard g = new NavGuard();
        float[] s = { 0.5f, 0.8f };
        check(g.limit(1000, s, 1700, true, 1450) == 1700 && s[1] == 0.8f, "bez dat nic");
        g.update(new JSONObject("{\"maros\":\"nav\",\"ceil\":450,\"ceilWarn\":600,\"obstWarn\":800,\"sec\":[700,-1,1500,-1,-1,-1,300,-1],\"rf\":120}"), 1000);
        s = new float[] { 0.5f, 0.8f };
        int thr = g.limit(1100, s, 1700, true, 1450);
        check(thr == 1500 && g.ceilBlocked && !g.ceilDescend, "strop: althold 1500 " + thr);
        check(s[1] == 0 && s[0] == 0.5f && g.why.contains("vpředu"), "vpred blokovano (700 < 800), vpravo ne (1500)");
        s = new float[] { -0.4f, -0.6f };
        g.limit(1100, s, 1400, true, 1450);
        check(s[0] == 0 && s[1] == -0.6f, "vlevo 300 blokovano, vzad volno");
        g.update(new JSONObject("{\"ceil\":250,\"ceilWarn\":600,\"sec\":[-1,-1,-1,-1,-1,-1,-1,-1]}"), 2000);
        thr = g.limit(2100, new float[] { 0, 0 }, 1800, false, 1450);
        check(thr == 1390 && g.ceilDescend, "pod polovinou prahu: mirne klesat bez ALTHOLD " + thr);
        check(g.limit(3500, new float[] { 0, 0 }, 1800, false, 1450) == 1800, "stara data (>1 s) se neberou");
        g.update(new JSONObject("{\"ceil\":-1,\"sec\":[-1,650,-1,-1,-1,-1,-1,-1]}"), 4000);
        s = new float[] { 0.3f, 0.3f };
        g.limit(4100, s, 1500, true, 1450);
        check(s[0] == 0 && s[1] == 0, "sektor vpravo vpredu blokuje vpred i vpravo");
        System.out.println(fails == 0 ? "NavGuard OK" : "NavGuard FAIL " + fails);
        if (fails > 0) System.exit(1);
    }
}
