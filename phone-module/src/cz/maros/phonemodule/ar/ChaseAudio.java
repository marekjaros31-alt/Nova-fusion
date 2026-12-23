package cz.maros.phonemodule.ar;

import android.media.AudioFormat;
import android.media.AudioManager;
import android.media.AudioTrack;

/** Zvuk honičky syntézou: siréna (houkání 650–1250 Hz) podle vzdálenosti auta, rotor vrtulníku (bušení ~ 22 Hz) podle vzdálenosti vrtulníku. */
final class ChaseAudio implements Runnable {
    static final int SR = 22050;
    volatile float siren, heli;                     // hlasitost 0..1
    volatile boolean run;
    private Thread th;

    void start() { if (run) return; run = true; th = new Thread(this, "chase-audio"); th.setPriority(Thread.MAX_PRIORITY - 1); th.start(); }
    void stop() { run = false; if (th != null) th.interrupt(); th = null; }

    @Override public void run() {
        int min = AudioTrack.getMinBufferSize(SR, AudioFormat.CHANNEL_OUT_MONO, AudioFormat.ENCODING_PCM_16BIT);
        AudioTrack at;
        try { at = new AudioTrack(AudioManager.STREAM_MUSIC, SR, AudioFormat.CHANNEL_OUT_MONO, AudioFormat.ENCODING_PCM_16BIT, Math.max(min, 4096) * 2, AudioTrack.MODE_STREAM); at.play(); }
        catch (Throwable t) { run = false; return; }
        short[] buf = new short[1024]; double ph = 0, t = 0, hp = 0; float lp = 0, lp2 = 0, gs = 0, gh = 0; java.util.Random rnd = new java.util.Random();
        try {
            while (run) {
                float ts = siren, th2 = heli;
                for (int i = 0; i < buf.length; i++) {
                    gs += (ts - gs) * 0.0008f; gh += (th2 - gh) * 0.0008f;
                    double sw = 0.5 - 0.5 * Math.cos(2 * Math.PI * t / 2.6);           // houkání nahoru a dolů za 2,6 s
                    double f = 650 + 600 * sw; ph += 2 * Math.PI * f / SR; if (ph > 2 * Math.PI) ph -= 2 * Math.PI;
                    double s = Math.sin(ph) * 0.6 + Math.sin(3 * ph) * 0.18;             // trochu „plechový“ tón
                    lp += (float) ((rnd.nextFloat() * 2 - 1) - lp) * 0.08f; lp2 += (lp - lp2) * 0.08f;   // tmavý šum
                    hp += 2 * Math.PI * 22 / SR; double env = Math.pow(0.5 + 0.5 * Math.sin(hp), 6);
                    double hv = lp2 * 6 * (0.25 + env);
                    double v = s * gs * 0.55 + hv * gh * 0.9;
                    buf[i] = (short) Math.max(-32767, Math.min(32767, v * 26000));
                    t += 1.0 / SR;
                }
                at.write(buf, 0, buf.length);
            }
        } catch (Throwable ignored) { }
        try { at.stop(); } catch (Throwable ignored) { }
        at.release();
    }
}
