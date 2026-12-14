package cz.maros.phonemodule.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Retezec zpracovani obrazu panelu Vize: jeden snimek -> body obrazu, opticka odometrie, vizualni SLAM, 3D sken, objekty.
 * Ciste Java (Android dodava snimky, obliceje a kreslí).
 */
public final class Vision {
    // ---- zapnute algoritmy
    public boolean odo = true, slam = true, scan3d = true, markers = true, color = false, motion = false, track = false, showFeatures = true;
    public double markerSizeM = 0.15;
    public int procWidth = 320;

    public final VSlam vs = new VSlam();
    public Detect.ColorModel colorModel;
    public Detect.Template tpl;
    final Detect.Tracker tracker = new Detect.Tracker();
    int[] prevBlur; double lastE, lastN, lastH, trackLastH = Double.NaN;
    List<Features.Kp> prevKps;

    boolean imageStill(List<Features.Kp> k) {
        if (prevKps == null || prevKps.isEmpty() || k.isEmpty()) return false;
        int[] m = Features.match(k, prevKps, 64, 0.85f, null, 30);
        List<Float> d = new ArrayList<Float>();
        for (int i = 0; i < m.length; i++) if (m[i] >= 0) d.add((float) Math.hypot(k.get(i).x - prevKps.get(m[i]).x, k.get(i).y - prevKps.get(m[i]).y));
        if (d.size() < 8) return false;
        java.util.Collections.sort(d);
        return d.get(d.size() / 2) < 1.0f;
    }

    // ---- vysledek posledniho snimku
    public Img img;
    public List<Features.Kp> kps = new ArrayList<Features.Kp>();
    public List<Detect.Obj> objs = new ArrayList<Detect.Obj>();
    public long procMs, frames;
    public float fps;
    long fpsT0; int fpsN;

    /** Zpracuj snimek. imuHdg = kurz z IMU robota nebo null; extra = objekty z Androidu (obliceje) v pixelech tohoto snimku. */
    public synchronized void process(Img im, long tMs, Double imuHdg, List<Detect.Obj> extra) {
        long t0 = System.nanoTime();
        img = im; frames++;
        vs.doSlam = slam; vs.do3d = scan3d;
        if (odo) { vs.process(im, tMs, imuHdg); kps = vs.cur; }
        else if (showFeatures || motion) { if (vs.cam.w != im.w || vs.cam.h != im.h) vs.cam.set(im.w, im.h); kps = Features.detect(im, vs.fastT, 32, 8); }
        else kps = new ArrayList<Features.Kp>();
        List<Detect.Obj> det = new ArrayList<Detect.Obj>();
        if (markers) det.addAll(Detect.markers(im, vs.cam, markerSizeM));
        if (color && colorModel != null) det.addAll(Detect.colorBlobs(im, colorModel, Math.max(20, im.w * im.h / 800)));
        boolean still;
        if (odo) still = Math.hypot(vs.e - lastE, vs.n - lastN) < 0.004 && Math.abs(VSlam.wrap180(vs.hdg - lastH)) < 0.3;
        else still = !motion || imageStill(kps);                           // bez odometrie: stoji, kdyz se body obrazu nehnuly (medián < 1 px)
        prevKps = kps;
        int[] blur = motion ? im.blur2() : null;
        if (motion && still) det.addAll(Detect.motion(im, prevBlur, blur, 28, Math.max(30, im.w * im.h / 500)));
        prevBlur = blur;
        lastE = vs.e; lastN = vs.n; lastH = vs.hdg;
        if (track && tpl != null) {                                       // otoceni robota z odometrie posune objekt v obraze
            float shift = 0;
            if (odo && !Double.isNaN(trackLastH)) shift = (float) (-vs.cam.fx() * Math.tan(Math.toRadians(VSlam.wrap180(vs.hdg - trackLastH))));
            tpl.update(im, Math.max(16, im.w / 12), shift); det.add(tpl.obj());
        }
        trackLastH = odo ? vs.hdg : Double.NaN;
        if (extra != null) det.addAll(extra);
        objs = tracker.update(det, vs.cam, vs.e, vs.n, vs.hdg);
        procMs = (System.nanoTime() - t0) / 1000000;
        fpsN++;
        if (tMs - fpsT0 >= 1000) { fps = fpsN * 1000f / Math.max(1, tMs - fpsT0); fpsN = 0; fpsT0 = tMs; }
    }

    public synchronized void reset() { vs.reset(); tpl = null; prevBlur = null; objs = new ArrayList<Detect.Obj>(); }

    public synchronized void learnColor(int x, int y) { if (img != null && img.rgb != null) { colorModel = Detect.learn(img, x, y, 4); color = true; } }

    public synchronized void startTrack(int x, int y) { if (img != null) { int s = Math.max(16, img.w / 10); tpl = new Detect.Template(img, x, y, s); track = true; } }

    /** Seznam objektu pro export (CSV). */
    public synchronized String objectsCsv() {
        StringBuilder b = new StringBuilder("druh,id,popis,vzdalenost_m,vychod_m,sever_m,smer_deg\n");
        for (Detect.Obj o : objs) b.append(String.format(Locale.US, "%s,%d,%s,%.2f,%.2f,%.2f,%.1f\n", o.kind, o.id, o.label.replace(',', ' '), o.dist, o.e, o.n, o.bearing));
        return b.toString();
    }

    public synchronized String status() {
        return String.format(Locale.US, "%.1f snímku/s · %d ms · ", fps, procMs) + (odo ? vs.summary() : "odometrie vypnutá") + " · objekty " + objs.size();
    }
}
