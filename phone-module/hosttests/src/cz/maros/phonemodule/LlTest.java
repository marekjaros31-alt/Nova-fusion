package cz.maros.phonemodule;
public class LlTest {
    public static void main(String[] a) {
        int f = 0;
        byte[] d = new byte[LidarLink.PKT_LEN];
        d[0] = 'M'; d[1] = 'L'; d[2] = 'D'; d[3] = '1'; d[4] = 7; d[5] = 50; d[6] = 0; d[7] = 1; d[8] = (byte) 104; d[9] = 1;
        d[10 + 90 * 2] = (byte) 0xDC; d[11 + 90 * 2] = 5;
        int[] out = new int[360], meta = new int[4];
        if (!LidarLink.decode(d, d.length, out, meta) || meta[3] != 1 || meta[1] != 100 || out[90] != 1500) { System.out.println("FAIL decode"); f++; }
        // auto: drzi aktivni zdroj, dokud 2 s mlci
        if (!LidarLink.acceptTest(-1, -1, 1, 0)) { System.out.println("FAIL first"); f++; }
        if (LidarLink.acceptTest(-1, 0, 1, 500)) { System.out.println("FAIL hold active"); f++; }
        if (!LidarLink.acceptTest(-1, 0, 1, 2500)) { System.out.println("FAIL switch stale"); f++; }
        if (LidarLink.acceptTest(0, 1, 1, 0) || !LidarLink.acceptTest(1, 0, 1, 0)) { System.out.println("FAIL prefer"); f++; }
        System.out.println(f == 0 ? "LidarLink OK" : "LidarLink FAIL");
        if (f > 0) System.exit(1);
    }
}
