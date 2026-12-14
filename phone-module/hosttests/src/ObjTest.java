import cz.maros.phonemodule.vision.*;
import java.util.*;
public class ObjTest {
    static int fails = 0;
    static void check(boolean c, String m) { System.out.println((c ? "ok   " : "FAIL ") + m); if (!c) fails++; }
    /** vykresli znacku id jako svisly ctverec strany s ve vzdalenosti d pred kamerou (natocena o yaw), do sedeho obrazu */
    static Img scene(CamModel cam, int id, double s, double d, double yawDeg, double offR) {
        int w = cam.w, h = cam.h; int[] g = new int[w * h], rgb = new int[w * h];
        boolean[][] b = Detect.bits(id);
        double cy = Math.cos(Math.toRadians(yawDeg)), sy = Math.sin(Math.toRadians(yawDeg));
        Random r = new Random(3);
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
            double[] ray = cam.ray(x + 0.5, y + 0.5);              // F, R, D
            // rovina znacky: stred (d, offR, Hc - 0.3), normala (cos yaw, sin yaw, 0)
            double nx = cy, ny = sy, cxp = d, cyp = offR, czp = 0.0;
            double den = ray[0] * nx + ray[1] * ny;
            int v = 170 + r.nextInt(20) - 10;
            if (Math.abs(den) > 1e-6) {
                double t = (cxp * nx + cyp * ny) / den;
                if (t > 0) {
                    double px = ray[0] * t - cxp, py = ray[1] * t - cyp, pz = ray[2] * t - czp;
                    double u = (-sy * px + cy * py) / s + 0.5, vv = pz / s + 0.5;   // vodorovne v rovine, svisle dolu
                    if (u >= 0 && u < 1 && vv >= 0 && vv < 1) { int c = (int) (u * 6), rr = (int) (vv * 6); v = b[rr][c] ? 230 : 25; }
                }
            }
            g[y * w + x] = v; rgb[y * w + x] = 0xFF000000 | v * 0x010101;
        }
        return new Img(w, h, g, rgb);
    }
    public static void main(String[] a) {
        check(Detect.CODES.length >= 20, "slovnik znacek: " + Detect.CODES.length + " kodu");
        { double[] H = Detect.homography(new float[] { 10, 10, 50, 12, 48, 60, 8, 55 }); double z = H[6] + H[7] + H[8]; check(Math.abs((H[0] + H[1] + H[2]) / z - 48) < 1e-6 && Math.abs((H[3] + H[4] + H[5]) / z - 60) < 1e-6, "homografie: roh (1,1)"); }
        CamModel cam = new CamModel(); cam.hfovDeg = 62; cam.heightM = 0.3; cam.pitchDeg = 0; cam.set(320, 240);
        int[][] cases = { { 5, 150, 0, 0 }, { 17, 250, 25, 20 }, { 0, 120, -30, -15 } };
        for (int[] c : cases) {
            double d = c[1] / 100.0;
            Img im = scene(cam, c[0], 0.15, d, c[2], c[3] / 100.0);
            List<Detect.Obj> m = Detect.markers(im, cam, 0.15);
            boolean ok = m.size() == 1 && m.get(0).id == c[0];
            double dist = ok ? m.get(0).dist : -1;
            check(ok && Math.abs(dist - Math.hypot(d, c[3] / 100.0)) / d < 0.08, String.format(Locale.US, "znacka %d ve %.1f m natocena %d deg: nalezeno %s, vzdalenost %.2f", c[0], d, c[2], ok ? "ano" : "ne (" + m.size() + ")", dist));
        }
        { Img im = scene(cam, 3, 0.15, 1.5, 0, 0); for (int i = 0; i < im.gray.length; i++) { im.gray[i] = 180; } check(Detect.markers(im, cam, 0.15).isEmpty(), "prazdny obraz: zadna znacka"); }
        // barevny objekt: cerveny ctverec na sedem
        { int w = 160, h = 120; int[] rgb = new int[w * h], g = new int[w * h];
          for (int i = 0; i < w * h; i++) { int x = i % w, y = i / w; boolean in = x >= 60 && x < 90 && y >= 40 && y < 80; rgb[i] = in ? 0xFFD22020 : 0xFF808080; g[i] = in ? 80 : 128; }
          Img im = new Img(w, h, g, rgb);
          Detect.ColorModel cm = Detect.learn(im, 75, 60, 3);
          List<Detect.Obj> bl = Detect.colorBlobs(im, cm, 20);
          check(bl.size() == 1 && bl.get(0).x0 == 60 && bl.get(0).x1 == 90 && bl.get(0).y0 == 40 && bl.get(0).y1 == 80, "barevny objekt: ctverec 30x40 nalezen presne");
          // sledovani: posun obrazu o 7, 4 px
          int[] g2 = new int[w * h];
          Random r = new Random(1); int[] tex = new int[w * h]; for (int i = 0; i < w * h; i++) tex[i] = r.nextInt(255); tex = Img.boxBlur(tex, w, h, 2);
          for (int i = 0; i < w * h; i++) { int x = i % w, y = i / w; g2[i] = tex[Math.max(0, Math.min(h - 1, y - 4)) * w + Math.max(0, Math.min(w - 1, x - 7))]; }
          Img a0 = new Img(w, h, tex, null), a1 = new Img(w, h, g2, null);
          Detect.Template t = new Detect.Template(a0, 80, 60, 24); t.update(a1, 15);
          check(!t.lost && Math.abs(t.x - 87) < 1 && Math.abs(t.y - 64) < 1, String.format(Locale.US, "sledovani: posun (7,4) -> (%.0f,%.0f), shoda %.2f", t.x - 80, t.y - 60, t.score));
          // pohyb
          int[] p0 = new int[w * h], p1 = new int[w * h]; java.util.Arrays.fill(p0, 100); java.util.Arrays.fill(p1, 100); for (int y = 20; y < 30; y++) for (int x = 20; x < 35; x++) p1[y * w + x] = 200;
          check(Detect.motion(new Img(w, h, p1, null), p0, p1, 30, 20).size() == 1, "pohyb: jedna oblast");
          // tracker: stale ID a poloha na zemi
          Detect.Tracker tr = new Detect.Tracker(); CamModel c2 = new CamModel(); c2.pitchDeg = 20; c2.heightM = 0.3; c2.set(160, 120);
          Detect.Obj o1 = new Detect.Obj(); o1.kind = "color"; o1.x0 = 70; o1.x1 = 90; o1.y0 = 70; o1.y1 = 100;
          List<Detect.Obj> l1 = tr.update(new ArrayList<Detect.Obj>(Collections.singletonList(o1)), c2, 0, 0, 0);
          Detect.Obj o2 = new Detect.Obj(); o2.kind = "color"; o2.x0 = 74; o2.x1 = 94; o2.y0 = 70; o2.y1 = 100;
          List<Detect.Obj> l2 = tr.update(new ArrayList<Detect.Obj>(Collections.singletonList(o2)), c2, 0, 0, 0);
          check(l1.get(0).id == l2.get(0).id && l2.get(0).age == 1 && l2.get(0).dist > 0.3 && l2.get(0).n > 0.3, String.format(Locale.US, "tracker: stejne ID, vzdalenost %.2f m, sever %.2f m", l2.get(0).dist, l2.get(0).n));
        }
        System.out.println(fails == 0 ? "OBJECTS OK" : "OBJECTS FAIL " + fails);
        if (fails > 0) System.exit(1);
    }
}
