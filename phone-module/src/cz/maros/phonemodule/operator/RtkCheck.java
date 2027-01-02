package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Srozumitelne "jede RTK?": projde retez zakladna -> korekce -> rover a rekne prvni misto, kde to vazne. Ciste Java. */
public final class RtkCheck {
    private RtkCheck() { }

    /** Vstup: co je videt z telemetrie obou uzlu. */
    public static final class In {
        public boolean base, rover;          // uzel je videt (cerstva telemetrie)
        public boolean rtcm, pos;            // zakladna posila RTCM / zna a posila svou polohu (1005)
        public int baseStrong = -1;          // druzice zakladny se signalem >= 35 dB-Hz (-1 = nevim)
        public boolean svin;                 // zakladna jeste meri polohu
        public int corrAge = -2;             // stari korekci v hubu [s], -1 nikdy, -2 hub to nehlasi
        public String src = "";              // kudy korekce jdou
        public int q, sats, roverStrong = -1;
        public int common = -1;              // signaly (druzice + pasmo) >= 35 dB-Hz na zakladne i na hubu zaroven
        public String ver = "";              // firmware prijimace v hubu
    }

    /** LC29HEANR11A03S -> true (verze A01-A03 modulu s RTK). */
    static boolean oldFw(String v) {
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("^LC29H[DE]AN[A-Z]\\d\\dA(\\d\\d)").matcher(v == null ? "" : v);
        return m.find() && Integer.parseInt(m.group(1)) < 4;
    }

    public static final int OK = 0, WAIT = 1, BAD = 2;
    /** {barva OK/WAIT/BAD} v level[0]; radek 0 = verdikt, dalsi = co s tim. */
    public static List<String> run(In i, int[] level) {
        List<String> o = new ArrayList<String>();
        int lv = BAD;
        String str = i.baseStrong >= 0 ? " (" + i.baseStrong + " družic se silným signálem)" : "";
        if (i.rover && i.q == 4) { lv = OK; o.add("RTK FIX – jede, poloha na centimetry vůči základně"); }
        else if (!i.rover) o.add("Hub není vidět – nemá napájení nebo není ve stejné Wi-Fi jako telefon");
        else if (!i.base && i.corrAge != 0 && (i.corrAge < 0 || i.corrAge > 5)) o.add("Základna není vidět – nemá napájení nebo není ve stejné Wi-Fi jako telefon");
        else if (i.base && !i.rtcm) { o.add("Základna neposílá korekce"); o.add("Zkontroluj kabel k modulu LC29H a jeho anténu."); }
        else if (i.base && !i.pos) {
            lv = WAIT; o.add(i.svin ? "Základna ještě měří svou polohu – do té doby RTK nejde" : "Základna nezná svou polohu – bez ní RTK nejde");
            o.add("Nech ji chvíli být. Když to trvá přes 3 minuty: SURVEY-IN › Spustit (100 s, 100 m).");
        } else if (i.corrAge == -1 || i.corrAge > 5) {
            o.add(i.corrAge < 0 ? "Korekce do hubu nedochází" : "Korekce do hubu přestaly chodit (poslední před " + i.corrAge + " s)");
            o.add("Základna i hub musí být ve stejné Wi-Fi, nebo mít zapnuté rádio / ESP-NOW na stejném kanálu.");
        } else if (i.base && i.baseStrong >= 0 && i.baseStrong < 8) {
            o.add((i.q == 5 ? "RTK FLOAT" : "RTK se nechytá") + ": základna má slabý příjem" + str);
            o.add("Její anténa musí vidět oblohu – dej ji ven nebo za okno. Uvnitř domu RTK FIX nebývá.");
        } else if (i.roverStrong >= 0 && i.roverStrong < 8 && i.sats < 15) {
            o.add((i.q == 5 ? "RTK FLOAT" : "RTK se nechytá") + String.format(Locale.US, ": hub má slabý příjem (%d družic se silným signálem)", i.roverStrong));
            o.add("Anténu hubu dej na volné místo, dál od zdí, stromů a vysílačů.");
        } else {
            lv = WAIT; o.add(i.q == 5 ? "RTK FLOAT – korekce chodí, čeká se na FIX" : "Korekce chodí, hub počítá RTK");
            o.add("Obvykle do 3 minut pod volným nebem. Anténou hubu nehýbej.");
        }
        if (lv != OK && i.rover && i.base && i.common >= 0) o.add("Silné signály společné základně i hubu: " + i.common + (i.common < 12 ? " – na FIX málo, potřeba asi 12 a víc" : " – na FIX by to mělo stačit"));
        if (i.q == 5 && oldFw(i.ver)) o.add("Firmware přijímače " + i.ver + ": uživatelé s touto verzí hlásí, že zůstává ve FLOAT. Novější (A04 a vyšší) dává podpora Quectel.");
        if (i.corrAge >= 0 && i.corrAge <= 5) o.add("Korekce jdou přes " + ("wifi".equals(i.src) ? "Wi-Fi" : "radio".equals(i.src) ? "rádio" : "ESP-NOW") + ", stáří " + i.corrAge + " s.");
        if (level != null) level[0] = lv;
        return o;
    }
}
