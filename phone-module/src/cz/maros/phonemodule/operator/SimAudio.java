package cz.maros.phonemodule.operator;

import android.media.AudioFormat;
import android.media.AudioManager;
import android.media.AudioTrack;

import java.util.Random;

/**
 * Zvuk simulace syntetizovany v realnem case (AudioTrack, stereo 22 kHz): motor auta (spalovaci, otacky z prevodovky,
 * zatizeni), elektromotor robota a RC auta, rotory dronu, pistovy motor a vrtule letadla, proudove letadlo z radaru,
 * vitr, hluk pneumatik, piskani ve smyku, varovani pred preetazenim, naraz. Kazdy zdroj se tlumi vzdalenosti od kamery,
 * vzdalenost ubira vysky (pohlcovani vzduchem), smer od kamery dava stereo, priblizovani/vzdalovani meni vysku tonu
 * (Doppler), zevnitr kokpitu je motor tlumeny.
 */
public class SimAudio implements Runnable {
    public static final int NONE = 0, CAR = 1, ELECTRIC = 2, DRONE = 3, PROP = 4, JET = 5;
    private static final int RATE = 22050, CH = 512;

    /** Parametry zdroje (nastavuje SimView kazdy snimek, zvuk je plynule prevezme). */
    public static final class Src {
        public volatile int type;
        public volatile float rpm, load, speed, gain, pan, doppler = 1, muffle, slip, stall, small;
        // vnitrni stav synteze
        float g, p, d = 1, m, ld, rp, sp, sl, st;
        double ph, ph2, ph3, ph4, ph5, env;
        float lp1, lp2, lp3, hp;
    }

    public final Src veh = new Src(), jet = new Src();
    public volatile boolean enabled = true;
    public volatile float volume = 0.8f;
    public volatile int bang;
    /** Hra: cinknutí (mince, cíl) – hodnota = výška tónu 1…3; zvyšuj ding; fire = šum plamene / vody 0…1. */
    /** Závod: průlet bránou (tiché dvojité cinknutí) a dokončené kolo (stoupající znělka) – zvyšuj; gateHi = nejlepší kolo. */
    public volatile int gate, lapDone; public volatile boolean gateHi;
    public volatile int ding, dingPitch = 1; public volatile float hiss;
    /** Sirena (cvicny nalet): kolisavy ton 350-750 Hz, perioda 8 s. */
    public volatile boolean siren;
    /** Honička: policejní siréna (houkání 650–1250 Hz) a rotor vrtulníku – hlasitost 0..1, stereo −1..1. */
    public volatile float police, policePan, rotor, rotorPan;
    private double polPh, polT, rotPh; private float polG, rotG, rlp1, rlp2;
    private double sirPh, sirT;
    private float sirG;
    private int bangSeen;
    private float bangEnv;
    private volatile boolean alive;
    private Thread th;
    private AudioTrack at;
    private final Random rnd = new Random(1);

    public synchronized void start() {
        if (alive) return;
        alive = true;
        th = new Thread(this, "sim-audio");
        th.start();
    }

    public synchronized void stop() {
        alive = false;
        if (th != null) { try { th.join(800); } catch (InterruptedException ignored) { } th = null; }
    }

    public void run() {
        try { android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_URGENT_AUDIO); } catch (Throwable ignored) { }
        try {
            int min = AudioTrack.getMinBufferSize(RATE, AudioFormat.CHANNEL_OUT_STEREO, AudioFormat.ENCODING_PCM_16BIT);
            at = new AudioTrack(AudioManager.STREAM_MUSIC, RATE, AudioFormat.CHANNEL_OUT_STEREO, AudioFormat.ENCODING_PCM_16BIT,
                    Math.max(min, CH * 4 * 4), AudioTrack.MODE_STREAM);
            at.play();
            short[] buf = new short[CH * 2];
            float[] l = new float[CH], r = new float[CH];
            while (alive) {
                java.util.Arrays.fill(l, 0); java.util.Arrays.fill(r, 0);
                if (enabled) {
                    synth(veh, l, r);
                    synth(jet, l, r);
                    impact(l, r);
                    chime(l, r);
                    gateTone(l, r);
                    siren(l, r);
                    chase(l, r);
                }
                for (int i = 0; i < CH; i++) {
                    buf[i * 2] = clip(l[i] * volume); buf[i * 2 + 1] = clip(r[i] * volume);
                }
                at.write(buf, 0, buf.length);
            }
        } catch (Throwable ignored) {
        } finally {
            try { if (at != null) { at.stop(); at.release(); } } catch (Throwable ignored) { }
            at = null;
        }
    }

    private static short clip(float v) {
        v = (float) Math.tanh(v * 0.9) * 30000;                  // mekke omezeni, zadne praskani
        return (short) Math.max(-32767, Math.min(32767, v));
    }

    private float noise() { return rnd.nextFloat() * 2 - 1; }

    private void chase(float[] l, float[] r) {
        float tp = police * 0.3f, tr = rotor * 0.5f;
        if (tp == 0 && tr == 0 && polG < 1e-4f && rotG < 1e-4f) { polG = rotG = 0; return; }
        float pp = policePan, rp = rotorPan;
        float pl = (float) Math.sqrt(0.5 * (1 - pp)), pr = (float) Math.sqrt(0.5 * (1 + pp)), ql = (float) Math.sqrt(0.5 * (1 - rp)), qr = (float) Math.sqrt(0.5 * (1 + rp));
        for (int i = 0; i < l.length; i++) {
            polG += (tp - polG) * 0.0004f; rotG += (tr - rotG) * 0.0004f;
            polT += 1.0 / RATE;
            double f = 650 + 600 * (0.5 - 0.5 * Math.cos(2 * Math.PI * polT / 2.6));
            polPh += 2 * Math.PI * f / RATE; if (polPh > 2 * Math.PI) polPh -= 2 * Math.PI;
            float sv = (float) (Math.sin(polPh) * 0.7 + Math.sin(3 * polPh) * 0.18) * polG;
            rlp1 += (noise() - rlp1) * 0.08f; rlp2 += (rlp1 - rlp2) * 0.08f;           // tmavý šum
            rotPh += 2 * Math.PI * 22 / RATE; if (rotPh > 2 * Math.PI) rotPh -= 2 * Math.PI;
            float env = (float) Math.pow(0.5 + 0.5 * Math.sin(rotPh), 6);
            float rv = rlp2 * 7 * (0.25f + env) * rotG;
            l[i] += sv * pl + rv * ql; r[i] += sv * pr + rv * qr;
        }
    }

    private void siren(float[] l, float[] r) {
        float tg = siren ? 0.22f : 0;
        if (tg == 0 && sirG < 1e-4f) { sirG = 0; return; }
        for (int i = 0; i < l.length; i++) {
            sirG += (tg - sirG) * 0.00005f;
            sirT += 1.0 / RATE;
            double f = 550 - 200 * Math.cos(2 * Math.PI * sirT / 8);
            sirPh += 2 * Math.PI * f / RATE;
            if (sirPh > 2 * Math.PI) sirPh -= 2 * Math.PI;
            float v = (float) (Math.sin(sirPh) + 0.3 * Math.sin(2 * sirPh)) * sirG;
            l[i] += v; r[i] += v;
        }
    }

    private static final float[] N_GATE = { 988, 1319 }, N_LAP = { 784, 988, 1175 }, N_BEST = { 784, 988, 1175, 1568 };
    private int gateSeen, lapSeen, toneI = -1; private float[] tone = N_GATE;
    /** Měkké tóny: každý má náběh 6 ms a dozvuk, takže nelupne; nový průlet přeruší jen dozvuk předchozího. */
    void gateTone(float[] l, float[] r) {
        if (lapDone != lapSeen) { lapSeen = lapDone; gateSeen = gate; tone = gateHi ? N_BEST : N_LAP; toneI = 0; }
        else if (gate != gateSeen) { gateSeen = gate; if (toneI < 0 || tone == N_GATE) { tone = N_GATE; toneI = 0; } }
        if (toneI < 0) return;
        boolean g = tone == N_GATE; double gap = g ? 0.055 : 0.1, tau = g ? 0.06 : 0.13, amp = g ? 0.13 : 0.17, end = (tone.length - 1) * gap + tau * 7;
        for (int i = 0; i < CH; i++, toneI++) {
            double t = toneI / (double) RATE, v = 0; if (t > end) { toneI = -1; return; }
            for (int k = 0; k < tone.length; k++) { double q = t - k * gap; if (q < 0) break; double a = 2 * Math.PI * tone[k] * q; v += (Math.sin(a) + 0.18 * Math.sin(2 * a)) * Math.min(1, q / 0.006) * Math.exp(-q / tau); }
            l[i] += v * amp; r[i] += v * amp;
        }
    }

    private float bangLp;
    private int dingSeen; private float dingEnv, dingPh, dingF, hissLp, hissG;
    /** Hra: krátké dvojité cinknutí a šum (plamenomet, voda). */
    private void chime(float[] l, float[] r) {
        if (ding != dingSeen) { dingSeen = ding; dingEnv = 0.6f; dingF = 880f * (1 + 0.25f * (dingPitch - 1)); }
        float hg = hiss;
        for (int i = 0; i < CH; i++) {
            float v = 0;
            if (dingEnv > 0.001f) { dingPh += 2 * (float) Math.PI * dingF / RATE; v += (float) (Math.sin(dingPh) + 0.5 * Math.sin(dingPh * 1.5)) * dingEnv * 0.35f; dingEnv *= 0.99965f; }
            hissG += (hg - hissG) * 0.002f;
            if (hissG > 0.002f) { hissLp += (noise() - hissLp) * 0.55f; v += hissLp * hissG * 0.25f; }
            l[i] += v; r[i] += v;
        }
    }

    private void impact(float[] l, float[] r) {
        if (bang != bangSeen) { bangSeen = bang; bangEnv = 1.2f; }
        if (bangEnv < 0.001f) return;
        for (int i = 0; i < CH; i++) {
            bangLp += (noise() - bangLp) * 0.25f;                 // filtr drží stav mezi buffery (jinak praská 43× za s)
            float s = bangLp * bangEnv * 1.5f;
            l[i] += s; r[i] += s;
            bangEnv *= 0.99975f;
        }
    }

    /** Jeden zdroj do stereo bufferu; parametry se v ramci bufferu linearne prolnou. */
    private void synth(Src s, float[] l, float[] r) {
        int type = s.type;
        float tg = type == NONE ? 0 : s.gain;
        if (tg < 1e-4f && s.g < 1e-4f) { s.g = 0; return; }
        float g0 = s.g, p0 = s.p, d0 = s.d, m0 = s.m, ld0 = s.ld, rp0 = s.rp, sp0 = s.sp, sl0 = s.sl, st0 = s.st;
        float g1 = tg, p1 = s.pan, d1 = s.doppler, m1 = s.muffle, ld1 = s.load, rp1 = s.rpm, sp1 = s.speed, sl1 = s.slip, st1 = s.stall;
        if (rp0 == 0) rp0 = rp1;
        double dt = 1.0 / RATE;
        for (int i = 0; i < CH; i++) {
            float a = (i + 1f) / CH;
            float g = g0 + (g1 - g0) * a, pan = p0 + (p1 - p0) * a, dop = d0 + (d1 - d0) * a, muf = m0 + (m1 - m0) * a;
            float load = ld0 + (ld1 - ld0) * a, rpm = rp0 + (rp1 - rp0) * a, spd = sp0 + (sp1 - sp0) * a, slip = sl0 + (sl1 - sl0) * a, stall = st0 + (st1 - st0) * a;
            float v = 0;
            switch (type) {
                case CAR: {                                       // 4valec: 2 zaplaty na otacku
                    double f = rpm / 60.0 * 2 * dop;
                    s.ph += f * dt;
                    if (s.ph >= 1) { s.ph -= Math.floor(s.ph); s.env = 0.65 + 0.5 * rnd.nextFloat() * (0.3 + load); }
                    s.env *= Math.exp(-dt * f * 4.5);
                    s.ph2 += f * 0.5 * dt; if (s.ph2 > 1) s.ph2 -= 1;
                    float pulse = (float) (s.env * Math.sin(2 * Math.PI * s.ph * 2.2));
                    float hum = (float) Math.sin(2 * Math.PI * s.ph2) * 0.25f;
                    float raw = (pulse * (0.45f + 0.75f * load) + hum + noise() * 0.12f * (0.3f + load)) * (0.45f + rpm / 7000f);
                    float k = (float) Math.min(0.9, (350 + 2600 * load + rpm * 0.4) / RATE * 6.28);
                    s.lp1 += (raw - s.lp1) * k;
                    v = s.lp1 * 1.5f;
                    v += road(s, spd, slip, dop);
                    break;
                }
                case ELECTRIC: {                                  // stridavy motor + prevodovka: hvizd roste s rychlosti
                    double f = (s.small > 0.5f ? 260 + 230 * Math.abs(spd) : 120 + 700 * Math.abs(spd)) * dop;
                    s.ph += f * dt; if (s.ph > 1) s.ph -= 1;
                    s.ph2 += f * 2.03 * dt; if (s.ph2 > 1) s.ph2 -= 1;
                    s.ph3 += (s.small > 0.5f ? 8000 : 4000) * dt; if (s.ph3 > 1) s.ph3 -= 1;     // PWM
                    float on = Math.min(1, Math.abs(spd) * 3 + load);
                    v = (float) (Math.sin(2 * Math.PI * s.ph) * 0.45 + Math.sin(2 * Math.PI * s.ph2) * 0.2 * load + Math.sin(2 * Math.PI * s.ph3) * 0.04) * on * (0.4f + 0.6f * load);
                    float k = 0.35f; s.lp1 += (noise() - s.lp1) * k;
                    v += s.lp1 * 0.08f * Math.min(1, Math.abs(spd) / 3);
                    v += road(s, spd, slip, dop) * (s.small > 0.5f ? 0.6f : 0.4f);
                    v *= s.small > 0.5f ? 0.75f : 0.35f;                                 // robot je tichy, RC auto hlasitejsi
                    break;
                }
                case DRONE: {                                     // 4 rotory, kazdy trochu jinak (nesoumerny tah)
                    double f = rpm * dop;
                    s.ph += f * dt; s.ph2 += f * 1.013 * dt; s.ph3 += f * 0.987 * dt; s.ph4 += f * 1.021 * dt;
                    s.ph -= Math.floor(s.ph); s.ph2 -= Math.floor(s.ph2); s.ph3 -= Math.floor(s.ph3); s.ph4 -= Math.floor(s.ph4);
                    float saw = (float) ((s.ph - 0.5) + (s.ph2 - 0.5) + (s.ph3 - 0.5) + (s.ph4 - 0.5)) * 0.35f;
                    s.lp2 += (saw - s.lp2) * 0.35f;
                    s.lp1 += (noise() - s.lp1) * 0.5f;
                    v = (s.lp2 * 1.2f + s.lp1 * 0.12f) * (0.35f + 0.65f * load);
                    break;
                }
                case PROP: {                                      // Lycoming 4valec + dvoulista vrtule, vitr
                    double f = rpm / 60.0 * 2 * dop;
                    s.ph += f * dt;
                    if (s.ph >= 1) { s.ph -= Math.floor(s.ph); s.env = 0.7 + 0.4 * rnd.nextFloat(); }
                    s.env *= Math.exp(-dt * f * 3.5);
                    s.ph2 += f * dt; if (s.ph2 > 1) s.ph2 -= 1;                         // list vrtule
                    float prop = (float) ((s.ph2 < 0.15 ? 1 - s.ph2 / 0.15 : 0) - 0.15);
                    float eng = (float) (s.env * Math.sin(2 * Math.PI * s.ph * 1.7));
                    float raw = eng * (0.4f + 0.6f * load) + prop * (0.5f + 0.5f * load) + noise() * 0.1f;
                    s.lp1 += (raw - s.lp1) * 0.3f;
                    v = s.lp1 * 0.95f;
                    s.lp3 += (noise() - s.lp3) * 0.12f;                                  // vitr
                    v += s.lp3 * Math.min(1.2f, (spd / 45f) * (spd / 45f)) * 0.6f;
                    if (stall > 0.5f) {                                                  // varovani pred preetazenim (prerusovany ton)
                        s.ph5 += 1550 * dt; if (s.ph5 > 1) s.ph5 -= 1;
                        s.ph4 += 3 * dt; if (s.ph4 > 1) s.ph4 -= 1;
                        if (s.ph4 < 0.6) v += (s.ph5 < 0.5 ? 0.16f : -0.16f) / Math.max(0.2f, g);   // v kabine, ne podle vzdalenosti
                    }
                    break;
                }
                case JET: {                                       // proudovy motor: hucivy sum + ton dmychadla
                    s.lp1 += (noise() - s.lp1) * 0.08f;
                    s.lp2 += (s.lp1 - s.lp2) * 0.15f;
                    s.ph += 1900 * dop * dt; if (s.ph > 1) s.ph -= 1;
                    v = s.lp2 * 2.6f + (float) Math.sin(2 * Math.PI * s.ph) * 0.05f;
                    break;
                }
            }
            // vzdalenost: ubrat vysky (pohlcovani vzduchem); kokpit: tlumeni
            float cut = 0.15f + 0.85f * (1 - muf);
            s.hp += (v - s.hp) * cut;
            v = s.hp * g;
            float pl = (float) Math.sqrt(0.5 * (1 - pan)), pr = (float) Math.sqrt(0.5 * (1 + pan));
            l[i] += v * pl; r[i] += v * pr;
        }
        s.g = g1; s.p = p1; s.d = d1; s.m = m1; s.ld = ld1; s.rp = rp1; s.sp = sp1; s.sl = sl1; s.st = st1;
    }

    /** Pneumatiky a smyk (piskani ~ 900 Hz). */
    private float road(Src s, float spd, float slip, float dop) {
        s.lp3 += (noise() - s.lp3) * 0.2f;
        float v = s.lp3 * Math.min(0.5f, Math.abs(spd) / 60f);
        if (slip > 0.05f) {
            s.ph5 += (850 + 120 * rnd.nextFloat()) * dop / RATE; if (s.ph5 > 1) s.ph5 -= 1;
            v += (float) Math.sin(2 * Math.PI * s.ph5) * 0.35f * Math.min(1, slip);
        }
        return v;
    }
}
