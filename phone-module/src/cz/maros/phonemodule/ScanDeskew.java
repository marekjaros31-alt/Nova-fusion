package cz.maros.phonemodule;

/**
 * Narovnani skenu LiDARu za jizdy: otacka trva ~200 ms a bin i se meri v case tEnd - dur * (1 - (i + 0,5) / 360) (bridge sklada otacku
 * od paketu A0 = bin 0 nejstarsi). Pohyb robota behem otacky (odometrie podvozku: posun + otoceni, rovnomerne) se odecte - kazdy bod
 * se prepocita do polohy robota na konci otacky (stejny okamzik jako poloha SLAM). Bez toho je sken pri 60 deg/s zkroucen o 12 deg
 * a pri 0,6 m/s natazen o 12 cm.
 */
public final class ScanDeskew {
    /**
     * @param mm vstup/vystup: 360 binu [mm], bin = uhel po smeru hodin od predku
     * @param dF, dR, dTh pohyb robota za celou otacku v souradnicich robota na zacatku otacky: vpred [m], vpravo [m], otoceni [deg po smeru hodin]
     * @return pocet presunutych bodu (0 = robot stal, beze zmeny)
     */
    public static int apply(int[] mm, double dF, double dR, double dTh, int[] tmp) {
        if (Math.abs(dF) < 0.004 && Math.abs(dR) < 0.004 && Math.abs(dTh) < 0.4) return 0;
        java.util.Arrays.fill(tmp, 0);
        int moved = 0;
        double th1 = Math.toRadians(dTh), s1 = Math.sin(th1), c1 = Math.cos(th1);
        for (int i = 0; i < 360; i++) {
            int v = mm[i];
            if (v <= 0) continue;
            double fr = (i + 0.5) / 360.0;                         // podil otacky v okamziku mereni
            // poloha robota v case mereni vuci zacatku otacky (rovnomerny pohyb)
            double pf = dF * fr, pr = dR * fr, ph = Math.toRadians(dTh * fr);
            double a = Math.toRadians(i), f = v * 0.001 * Math.cos(a), r = v * 0.001 * Math.sin(a);
            // bod v souradnicich zacatku otacky (vpred, vpravo); otoceni po smeru hodin
            double sh = Math.sin(ph), ch = Math.cos(ph);
            double wf = pf + f * ch - r * sh, wr = pr + f * sh + r * ch;
            // do souradnic robota na konci otacky
            double ef = wf - dF, er = wr - dR;
            double nf = ef * c1 + er * s1, nr = -ef * s1 + er * c1;
            double ang = Math.toDegrees(Math.atan2(nr, nf)); if (ang < 0) ang += 360;
            int b = (int) Math.round(ang) % 360, d = (int) Math.round(Math.hypot(nf, nr) * 1000);
            if (b != i) moved++;
            if (d > 0 && (tmp[b] == 0 || d < tmp[b])) tmp[b] = d;
        }
        System.arraycopy(tmp, 0, mm, 0, 360);
        return moved;
    }
}
