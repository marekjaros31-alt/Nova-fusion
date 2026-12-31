package cz.maros.phonemodule.operator;

import java.util.ArrayList;
import java.util.List;

/**
 * Demo planovace misi: kapitoly pro kazdy rezim (tvorba, ovladani, simulace, extrem) na cvicnych mapach a knihovna extremnich trati pro kazdy stroj,
 * ktere jdou umistit kamkoliv. Kazda trat je obycejny FlightPlan, takze ji jde upravit, preletet v simulaci a nahrat. Cista Java; DemoTest vsechny proleti modelem stroje.
 */
public final class DemoLib {
    private DemoLib() { }
    // ukol v lekci: splneni se pozna porovnanim planu s vychozim stavem kapitoly
    public static final int T_READ = 0, T_MOVE = 1, T_ALT = 2, T_ADD = 3, T_SPEED = 4, T_VEC = 5, T_GATE = 6, T_SIM = 7, T_REAL = 8, T_WIND = 9, T_CAM = 10;
    public static final class Step { public final String text; public final int task; Step(int task, String text) { this.task = task; this.text = text; } }
    public static final class Chapter {
        public final int mode, no, world; public final String kind, title, desc; public final Step[] steps; public final String[] cues;       // "cislo bodu|text" titulku v simulaci
        Chapter(int mode, int no, int world, String kind, String title, String desc, Step[] steps, String... cues) { this.mode = mode; this.no = no; this.world = world; this.kind = kind; this.title = title; this.desc = desc; this.steps = steps; this.cues = cues; }
        public String id() { return mode + "." + no; }
        public FlightPlan plan() { FlightPlan f = build(mode, no); f.mode = mode; f.world = world; f.chap = id(); f.name = title; return f; }
    }
    public static final class Track {
        public final int no, veh; public final String title, desc; Track(int no, int veh, String title, String desc) { this.no = no; this.veh = veh; this.title = title; this.desc = desc; }
        /** Trat kolem nuly cvicnych souradnic; umisti se pres FlightPlan.place. */
        public FlightPlan plan() { FlightPlan f = track(no); f.name = title; if (!f.vehIn(f.mode)) f.mode = f.guessMode(); return f; }
    }
    private static Step s(int t, String x) { return new Step(t, x); }
    private static final Step SIM = s(T_SIM, "Spusť ▶ Simulace 3D a dívej se, jak stroj trasu projede. Tlačítkem Hotovo se vrátíš sem."), REAL = s(T_REAL, "Hotovo? Tlačítkem Umístit do reality… trasu přeneseš na skutečné místo a můžeš ji nahrát.");

    // ------------------------------------------------------------ kapitoly
    public static final Chapter[][] CH = {
        {
            new Chapter(0, 0, DemoWorld.ISLAND, "Tvorba", "Okruh nad náměstím", "První mise: pár bodů, výška a návrat domů.", new Step[] {
                s(T_READ, "Žluté body spojuje trasa, barva čáry je rychlost. INAV letí z bodu do bodu rovně."), s(T_MOVE, "Chyť některý bod prstem a posuň ho na mapě."), s(T_ADD, "Klepni na čáru mezi dvěma body: vloží se tam nový bod."), SIM, REAL },
                "0|Dron sám vystoupá do výšky prvního bodu", "2|Mezi body letí rovně, v rohu přibrzdí", "4|Na konci návrat domů a přistání"),
            new Chapter(0, 1, DemoWorld.ISLAND, "Ovládání", "Snímkování městečka", "Pravidelné řady nad domy, dron se dívá pořád stejným směrem.", new Step[] {
                s(T_READ, "Tohle je efekt Pás (sekačka). Vytvoří se jedním klepnutím v nabídce Efekty."), s(T_ALT, "Vyber bod a změň mu výšku: tlačítky vpravo, nebo tažením ve výškovém profilu dole."), s(T_SPEED, "Zruš výběr (tlačítko Plán) a změň rychlost celé trasy. Pro ostré fotky pomaleji."), SIM, REAL },
                "0|Řady 25 m nad střechami", "3|Kurz zůstává stejný, fotky na sebe navazují", "7|Poslední řady nad jižní ulicí"),
            new Chapter(0, 2, DemoWorld.ISLAND, "Simulace", "Kamera na vrchol Kopce", "Kruh kolem hory, kamera pořád míří na vrchol.", new Step[] {
                s(T_READ, "Oranžová značka CÍL je místo, na které se dron dívá. Nastavuje se tlačítkem Kurz v panelu Plán."), SIM, s(T_ALT, "Zvedni některý bod o pár metrů a podívej se, jak se změní profil."), REAL },
                "0|Stoupání nad vrchol Kopce, 48 m", "3|Dron letí bokem, kamera míří na vrchol", "8|Druhé kolo"),
            new Chapter(0, 3, DemoWorld.ISLAND, "Extrém", "Výstup na Kopec 12 m/s", "Spirála kolem hory nejvyšší rychlostí dronu, INAV ji dostane jako stovku bodů.", new Step[] {
                s(T_READ, "INAV křivky neumí. Při nahrání se spirála rozloží na nejvýš 120 bodů s odchylkou do půl metru."), SIM, s(T_SPEED, "Zkus rychlost změnit a sleduj, jak se změní čas letu nahoře."), REAL },
                "0|Rozjezd na 12 m/s", "14|Třetina výšky, náklon 30°", "28|Utahuje se zatáčka, dron brzdí", "40|Vrchol: 75 m nad ostrovem"),
        }, {
            new Chapter(1, 0, DemoWorld.ISLAND, "Tvorba", "Vektory Bézier", "Tvar křivky kreslíš fialovou šipkou v bodě.", new Step[] {
                s(T_READ, "Klepni na bod: objeví se fialový vektor. Jeho směr určuje, kudy křivka bodem projde, délka určuje, jak je oblá."), s(T_VEC, "Táhni za konec fialového vektoru, nebo ho změň vpravo (Délka, Směr, Stoupání)."), SIM, REAL },
                "0|Křivka prochází každým bodem ve směru vektoru", "2|Delší vektor = větší oblouk", "4|Vektor může i stoupat"),
            new Chapter(1, 1, DemoWorld.ISLAND, "Ovládání", "Slalom mezi lampami", "Hlavní ulice městečka ve výšce 3 m, lampy střídavě vlevo a vpravo.", new Step[] {
                s(T_READ, "Body leží vedle lamp a hladká křivka je propojí. Šedé kroužky na mapě jsou překážky."), s(T_MOVE, "Posuň jeden bod blíž k lampě. Kontrola nahoře pohlídá, jestli to ještě projde."), SIM, REAL },
                "0|Výška 3 m, lampy mají 5 m", "4|Dron zpomaluje jen v zatáčkách", "9|Poslední lampy, konec ulice"),
            new Chapter(1, 2, DemoWorld.ISLAND, "Simulace", "Dvojitá šroubovice", "Nahoru těsně kolem hasičské věže, dolů širším kruhem.", new Step[] {
                SIM, s(T_READ, "V simulaci zkus páčku: řízení převezmeš a po 3 sekundách bez páčky dron sám pokračuje."), s(T_SPEED, "Zvyš rychlost. Šroubovice má malý poloměr, takže dron stejně poletí jen tak rychle, jak dovolí zatáčka."), REAL },
                "0|Stoupání kolem věže", "18|Nejvyšší bod, přechod na širší kruh", "30|Sestup v protějším kruhu"),
            new Chapter(1, 3, DemoWorld.ISLAND, "Extrém", "Tornádo nad stadionem", "Rozšiřující se kužel z trávníku do 45 m a střemhlavý návrat na střed hřiště.", new Step[] {
                SIM, s(T_ALT, "Změň výšku vrcholu tornáda a pusť ho znovu."), REAL },
                "0|Start ze středového kruhu", "16|Kužel se otevírá", "32|45 m nad trávníkem", "37|Návrat na střed"),
        }, {
            new Chapter(2, 0, DemoWorld.PARK, "Tvorba", "První tři brány", "Krátký okruh kolem startu, naučíš se přidat a nastavit bránu.", new Step[] {
                s(T_READ, "Oranžová čára je brána, trať jí prolétá kolmo. V tomhle režimu je každý nový bod rovnou brána."), s(T_GATE, "Vyber bod a vypni nebo zapni Bránu, případně změň její šířku."), s(T_ADD, "Přidej další bod klepnutím na čáru."), SIM, REAL },
                "0|Poslední brána před cílem", "2|Start a cíl pod šachovnicovým obloukem", "5|Zpátky nad stany diváků"),
            new Chapter(2, 1, DemoWorld.PARK, "Ovládání", "Průlet bandem", "Oknem do prvního patra opuštěné stavby a bokem ven.", new Step[] {
                s(T_READ, "Uvnitř má dron jen pár decimetrů místa. Body před vchodem a za ním ho srovnají do osy."), s(T_SPEED, "Vyber bod u vchodu a nastav mu vlastní rychlost."), SIM, REAL },
                "0|Nálet na čelní stěnu", "2|Vchod do 1. patra", "4|Ven bokem", "6|Kolem stavby zpátky"),
            new Chapter(2, 2, DemoWorld.PARK, "Simulace", "Celý okruh 12 bran", "Slalom, dvojitá brána, střemhlavá věž, power loop, bando, kontejnery.", new Step[] {
                SIM, s(T_READ, "Zelené a červené úseky ukazují, kde dron zrychluje a kde brzdí. Nejpomalejší místo je nejlepší začátek pro ladění."), s(T_MOVE, "Posuň některý bod mezi branami a zkus zrychlit kolo."), REAL },
                "0|Start", "2|Slalom vlajek", "6|Horní patro dvojité brány", "9|Střemhlav věží", "17|Pod obloukem a smyčka přes něj", "27|Bando", "37|Mezi kontejnery"),
            new Chapter(2, 3, DemoWorld.ISLAND, "Extrém", "Střechy a stadion", "Velká trať přes ostrov 12 m/s: náměstí, střecha nemocnice, dvě brány ve stadionu.", new Step[] {
                SIM, s(T_GATE, "Zužuj brány, dokud je dron ještě trefí. Počet proletěných bran vidíš v simulaci."), REAL },
                "0|Start z náměstí", "2|Nad střechou nemocnice", "5|Do stadionu", "8|Otočka za brankou", "12|Zpátky na náměstí"),
        }, {
            new Chapter(3, 0, DemoWorld.ISLAND, "Tvorba", "Bixler nad pobřežím", "Letadlo nemůže zastavit, trasa musí být z velkých oblouků.", new Step[] {
                s(T_READ, "Bixler potřebuje při 13 m/s poloměr aspoň 50 m. Ostřejší místo Kontrola označí červeně."), s(T_MOVE, "Posuň bod tak, aby Kontrola zůstala zelená."), SIM, REAL },
                "0|Letadlo začíná za letu", "3|Kopec po levé straně", "6|Jižní pobřeží"),
            new Chapter(3, 1, DemoWorld.ISLAND, "Ovládání", "Toro 300: kolem Kopce", "Samokřídlo stoupá a klesá kolem hory v osmičce.", new Step[] {
                s(T_ALT, "Změň výšku některého bodu. Moc strmé stoupání Kontrola ohlásí."), SIM, s(T_SPEED, "Zvyš rychlost: potřebný poloměr roste s druhou mocninou."), REAL },
                "0|Nálet na horu", "4|Průlet sedlem", "8|Druhá smyčka"),
            new Chapter(3, 2, DemoWorld.ISLAND, "Simulace", "T-Rex 450: záchranka", "Z náměstí na vrchol Kopce, čekání na pacienta a zpět nad heliport nemocnice.", new Step[] {
                s(T_READ, "Modrý bod je čekání. Vrtulník v něm visí na místě."), SIM, s(T_READ, "Vyber modrý bod a zkus změnit dobu čekání."), REAL },
                "0|Vzlet z náměstí", "3|Visí nad vrcholem a nabírá", "6|Nad heliport nemocnice"),
            new Chapter(3, 3, DemoWorld.ISLAND, "Extrém", "Corsair: pylonový závod", "Dvě kola kolem ostrovních pylonů 20 m/s, nízko nad náměstím.", new Step[] {
                SIM, s(T_SPEED, "Zvyšuj rychlost, dokud Kontrola neohlásí ostrou zatáčku."), REAL },
                "0|Startovní rovinka", "3|Severní pylon", "7|Nízký průlet nad náměstím", "10|Jižní pylon"),
        }, {
            new Chapter(4, 0, DemoWorld.ISLAND, "Tvorba", "Kolem náměstí", "První trasa po zemi: kruh kolem barevné růžice.", new Step[] {
                s(T_READ, "Auto nemá výšku, jen polohu a rychlost. Trasa se ukládá pro podvozek do MAROS/routes."), s(T_MOVE, "Posuň bod. Pozor na lavičky, na mapě jsou jako malé obdélníky."), SIM, REAL },
                "0|Kolečko kolem růžice", "5|Lavičky zůstávají uvnitř"),
            new Chapter(4, 1, DemoWorld.ISLAND, "Ovládání", "Ulice městečka", "Kolem bloků po silnici, v rozích auto samo přibrzdí.", new Step[] {
                s(T_SPEED, "Změň rychlost. Rohy auto projede pořád stejně, limit je boční zrychlení."), s(T_ADD, "Přidej bod a pošli auto i hlavní ulicí."), SIM, REAL },
                "0|Severní ulice", "3|Roh: brzda před zatáčkou", "7|Zpátky na začátek"),
            new Chapter(4, 2, DemoWorld.ISLAND, "Simulace", "Driftová osmička", "Dvě kola osmičky na trávníku stadionu.", new Step[] {
                SIM, s(T_READ, "V řádku nahoře vidíš délku a čas. Zkus Celá trasa › Změnit velikost a porovnej je."), REAL },
                "0|Křížení ve středu hřiště", "6|Druhá smyčka"),
            new Chapter(4, 3, DemoWorld.ISLAND, "Extrém", "Rallye do městečka", "Od stadionu přes náměstí a kolem bloků městečka, na rovinkách 12 m/s.", new Step[] {
                SIM, s(T_MOVE, "Najdi rychlejší stopu: posuň body v zatáčce k vnějšímu okraji silnice."), REAL },
                "0|Start u stadionu", "2|Rovinka 12 m/s", "4|Kruhák na náměstí", "8|Hlavní ulice městečka"),
        }, {
            new Chapter(5, 0, DemoWorld.HALL, "Tvorba", "Svislý looping", "Dron udělá přemet. Rychlost v něm určuje tah motorů, ne náklon.", new Step[] {
                s(T_READ, "Závodní dron se neřídí náklonem do 30°, ale směrem tahu. Nahoře v loopingu letí vzhůru nohama."), s(T_ALT, "Zvedni nejvyšší bod loopingu ve výškovém profilu. Větší kruh = vyšší rychlost."), SIM, REAL },
                "0|Rozjezd", "2|Nahoru do přemetu", "4|Vzhůru nohama", "6|Vyrovnání"),
            new Chapter(5, 1, DemoWorld.HALL, "Ovládání", "Split-S dvojitou bránou", "Horní bránou tam, půlpřemet dolů a spodní bránou zpátky.", new Step[] {
                s(T_READ, "Dvě brány jsou přesně nad sebou. Body mezi nimi určují, jak ostře se dron otočí."), s(T_SPEED, "Změň rychlost nebo Největší tah v Limitech stroje a sleduj čas nahoře."), SIM, REAL },
                "0|Nálet na horní bránu", "2|Horní brána, 4,7 m", "4|Půlpřemet dolů", "6|Spodní brána, opačný směr"),
            new Chapter(5, 2, DemoWorld.HALL, "Simulace", "Halová trať: 7 bran", "Závodní trať v hale podle vzoru výzkumníků z Curychu, tři kola na čas.", new Step[] {
                SIM, s(T_READ, "První kolo je z místa, druhé letmo a bývá nejrychlejší. Čas kola a počet bran vidíš v simulaci."), s(T_MOVE, "Posuň bod mezi branami a zkus zkrátit čas kola."), REAL },
                "0|Start z pódia", "5|Brána 2", "8|Brána 3 nízko u země", "11|Split-S", "17|Brána 6 napříč halou", "20|Poslední brána a letmé kolo"),
            new Chapter(5, 3, DemoWorld.PARK, "Extrém", "Park v závodním tempu", "Celý okruh 12 bran FPV parku plným tahem.", new Step[] {
                SIM, s(T_SPEED, "Zkus změnit Největší tah a porovnej čas kola."), REAL },
                "0|Start", "2|Slalom vlajek naplno", "9|Střemhlav věží", "17|Power loop", "27|Bando", "37|Kontejnery"),
        }, {
            new Chapter(6, 0, DemoWorld.ISLAND, "Tvorba", "První mise s Mavicem", "Pět bodů po přímkách. Mavic v každém bodě zastaví, natočí se a letí dál.", new Step[] {
                s(T_READ, "Mavic neřídí MAROS, misi mu předá aplikace Litchi. Tady ji navrhneš a vyzkoušíš, na konci ji uložíš jako soubor."), s(T_MOVE, "Posuň některý bod prstem."), s(T_ALT, "Změň mu výšku. Počítá se od místa vzletu."), SIM, s(T_READ, "Kontrola nahoře hlídá i baterii, vítr a pravidla Litchi. Zkus na ni klepnout."), s(T_REAL, "Hotovo? Umístit do reality… přenese trasu na skutečné místo. Oranžové tlačítko Litchi… ji pak uloží a ukáže postup nahrání.") },
                "0|Stoupá do výšky prvního bodu", "1|V bodě zastaví, tak to dělá i skutečný Mavic", "4|Poslední bod, pak návrat domů"),
            new Chapter(6, 1, DemoWorld.ISLAND, "Ovládání", "Oblet s kamerou", "Dva kruhy kolem Kopce plynulou křivkou, kamera pořád míří na vrchol.", new Step[] {
                s(T_READ, "Hladká křivka = v Litchi Curved Turns. Mavic body jen prolétne a nezastavuje. Čekání v bodě se na křivce přeskočí."), s(T_READ, "Oranžová značka CÍL je místo, na které kamera míří. Litchi podle ní natáčí dron i kameru."), s(T_CAM, "V panelu Plán změň Fotky nebo Výšku cíle kamery."), SIM, REAL },
                "0|Nálet na kruh", "3|Letí bokem, kamera míří na vrchol", "8|Druhé kolo"),
            new Chapter(6, 2, DemoWorld.ISLAND, "Simulace", "Vítr a baterie", "Stejná cesta tam a zpátky v osmimetrovém větru. Proti němu se víc naklání a letí dráž.", new Step[] {
                SIM, s(T_READ, "Dole v simulaci vidíš baterii a vítr v nárazech. Kolem bodů si všimni odchylky, GPS a vítr ji dělají i doopravdy."), s(T_WIND, "V panelu Plán změň Vítr nebo jeho směr a sleduj odhad baterie nahoře."), s(T_READ, "Bez větru vydrží nová baterie asi 24 minut visení. Plánuj nejvýš do 85 %, zbytek je rezerva."), REAL },
                "0|Po větru, malý náklon", "2|Otočka", "3|Proti větru: větší náklon a spotřeba", "5|Zpátky doma"),
            new Chapter(6, 3, DemoWorld.ISLAND, "Extrém", "Filmový průlet 14 m/s", "Křivka přes náměstí a stadion kolem Kopce, skoro nejvyšší rychlostí misí.", new Step[] {
                SIM, s(T_READ, "Litchi v misi letí nejvýš 15 m/s. Do 65 km/h se Mavic dostane jen ručně ve Sportu."), s(T_SPEED, "Změň rychlost. V zatáčkách rozhoduje boční zrychlení, na rovinkách rychlost."), REAL },
                "0|Rozjezd nad náměstím", "3|Nad stadionem", "6|Kolem Kopce", "9|Návrat nad náměstí"),
        } };

    // ------------------------------------------------------------ extremni trate pro jednotlive stroje
    public static final Track[] TR = {
        new Track(0, FlightPlan.V_DISCOVERY, "Závodní okruh 10 bran", "FPV okruh do 45 m od středu, výška 1,5–6 m, brány 5 m. Vejde se do limitů Sensor Hub Drone."),
        new Track(1, FlightPlan.V_DISCOVERY, "Spirála smrti", "Zužující se šroubovice do 7 m a střemhlav středem dolů. Vejde se do limitů Sensor Hub Drone."),
        new Track(2, FlightPlan.V_DISCOVERY, "Blesk 12 m/s", "Dlouhá osmička s výškovým skokem 15–45 m, pro let s INAV na volném poli (asi 240 × 100 m)."),
        new Track(3, FlightPlan.V_BIXLER, "Horská dráha", "Ovál se stoupáním a klesáním 48–72 m, asi 420 × 200 m."),
        new Track(4, FlightPlan.V_BIXLER, "Velká osmička", "Dvě smyčky o poloměru 80 m ve výšce 50 m."),
        new Track(5, FlightPlan.V_TORO, "Stíhací trojúhelník", "Rychlý trojúhelník se zaoblenými rohy, 18 m/s, asi 600 × 520 m."),
        new Track(6, FlightPlan.V_TORO, "Vlna přes údolí", "Slalom s houpáním 53–77 m a rovný návrat, asi 270 × 860 m."),
        new Track(7, FlightPlan.V_CORSAIR, "Pylonový závod", "Dva pylony 500 m od sebe, 20 m/s, 30 m nad zemí."),
        new Track(8, FlightPlan.V_CORSAIR, "Letecký den", "Velká osmička před publikem s nízkým průletem 30 m."),
        new Track(9, FlightPlan.V_TREX450, "Tornádo", "Kužel z 3 m do 35 m a rychlý sestup vnějším kruhem."),
        new Track(10, FlightPlan.V_TREX450, "Mořská vlna", "Slalom s výškou 5–25 m tam a zpět."),
        new Track(11, FlightPlan.V_TREX250, "Motýl", "Čtyři malé smyčky kolem středu, výška 4–8 m, vejde se na 50 × 50 m."),
        new Track(12, FlightPlan.V_CAR, "Šnek a únik", "Zavíjející se spirála a rovný výjezd plnou rychlostí, asi 40 × 60 m."),
        new Track(13, FlightPlan.V_CAR, "Závodní okruh", "Šikana, vlásenka a rovinka 12 m/s, asi 90 × 45 m."),
        new Track(14, FlightPlan.V_RACE, "Halová trať (styl Curych)", "Sedm bran v prostoru asi 30 × 25 × 6 m se Split-S, tři kola."),
        new Track(15, FlightPlan.V_RACE, "Trojitý looping", "Tři přemety za sebou s rostoucím poloměrem."),
        new Track(16, FlightPlan.V_MAVIC, "Filmový oblet", "Kruh 40 m kolem cíle se stoupáním z 15 na 35 m, kamera míří do středu."),
        new Track(17, FlightPlan.V_MAVIC, "Mapování pole", "Řady 30 m od sebe ve výšce 50 m, fotka kolmo dolů každých 15 m, asi 200 × 120 m.") };

    // ------------------------------------------------------------ stavba planu (metry od nuly cvicne mapy)
    private static FlightPlan mk(int veh, int curve, double speed) { FlightPlan f = new FlightPlan(); f.setVeh(veh); f.curve = curve; f.speed = speed; f.clear = 0.5; return f; }
    private static FlightPlan.P p(FlightPlan f, double e, double n, double h) { FlightPlan.P q = new FlightPlan.P(DemoWorld.lat(n), DemoWorld.lon(e), h); f.pts.add(q); return q; }
    private static void pts(FlightPlan f, double... v) { for (int i = 0; i + 2 < v.length; i += 3) p(f, v[i], v[i + 1], v[i + 2]); }
    private static void gate(FlightPlan f, double w, double e, double n, double h) { FlightPlan.P q = p(f, e, n, h); q.gate = true; q.gateW = w; }
    /** Pomalu uvnitr banda ve FPV parku. */
    private static void slow(FlightPlan f, double v) { for (FlightPlan.P q : f.pts) { double e = DemoWorld.e(q.lon), n = DemoWorld.n(q.lat); if (e > -44 && e < -30 && n > 40 && n < 58) q.speed = v; } }
    private static void hg(FlightPlan f, int i) { float[] q = FpvPark.HALL_G[i]; gate(f, 1.5, q[0], q[1], q[2]); }
    private static void home(FlightPlan f, double e, double n) { f.homeLat = DemoWorld.lat(n); f.homeLon = DemoWorld.lon(e); }
    private static void close(FlightPlan f) { FlightPlan.P a = f.pts.get(0).copy(); a.hold = 0; a.gate = false; f.pts.add(a); }
    /** Oblouk: stred, polomer r0..r1, uhel od severu a0..a1 [st], vyska h0..h1, k bodu. */
    private static void arc(FlightPlan f, double ce, double cn, double r0, double r1, double a0, double a1, double h0, double h1, int k) { for (int i = 0; i < k; i++) { double u = k == 1 ? 0 : i / (double) (k - 1), a = Math.toRadians(a0 + (a1 - a0) * u), r = r0 + (r1 - r0) * u; p(f, ce + r * Math.sin(a), cn + r * Math.cos(a), h0 + (h1 - h0) * u); } }
    private static void fast(FlightPlan f) { if (f.veh == FlightPlan.V_DISCOVERY) { f.aLat = 4.5; f.aLong = 3.5; f.vUp = 5; f.vDown = 3.5; } else if (f.veh == FlightPlan.V_CAR) { f.aLat = 4; f.aLong = 3.5; } else if (!f.plane()) { f.aLat = 3.2; f.aLong = 2.5; } }

    static FlightPlan track(int k) {
        FlightPlan f;
        switch (k) {
            case 0: f = mk(0, FlightPlan.C_SMOOTH, 8); fast(f); f.loops = 2; f.mode = FlightPlan.M_FPV;
                gate(f, 5, 0, -30, 2); gate(f, 5, 25, -28, 3); gate(f, 5, 40, -8, 5); gate(f, 5, 28, 8, 2); gate(f, 5, 38, 26, 4); gate(f, 5, 14, 36, 6); gate(f, 5, -4, 14, 1.5); gate(f, 5, -26, 32, 4); gate(f, 5, -40, 8, 6); gate(f, 5, -26, -20, 3); close(f); break;
            case 1: f = mk(0, FlightPlan.C_SMOOTH, 7); fast(f); f.mode = FlightPlan.M_CURVE; arc(f, 0, 0, 14, 4, 0, 1080, 1.5, 7, 37); pts(f, 0, 0, 6.5, 4, -9, 2.5, 13, -14, 2); f.end = FlightPlan.E_LAND; break;
            case 2: f = mk(0, FlightPlan.C_SMOOTH, 12); fast(f); f.loops = 2; f.mode = FlightPlan.M_INAV; for (int i = 0; i <= 16; i++) { double t = 2 * Math.PI * (i % 16) / 16; p(f, 120 * Math.sin(t), 50 * Math.sin(2 * t), 30 + 15 * Math.cos(t)); } f.end = FlightPlan.E_RTH; break;
            case 3: f = mk(1, FlightPlan.C_SMOOTH, 13); f.loops = 2; f.mode = FlightPlan.M_INAV; oval(f, 100, 110, 60, 12); break;
            case 4: f = mk(1, FlightPlan.C_SMOOTH, 13); f.loops = 2; f.mode = FlightPlan.M_INAV; eight(f, 80, 100, 50, 0); break;
            case 5: f = mk(2, FlightPlan.C_SMOOTH, 18); f.loops = 2; f.mode = FlightPlan.M_INAV; for (int q = 0; q < 3; q++) { double a = q * 120, e = 165 * Math.sin(Math.toRadians(a)), n = 165 * Math.cos(Math.toRadians(a)); arc(f, e, n, 125, 125, a - 60, a + 60, 60, 60, 5); } close(f); break;
            case 6: f = mk(2, FlightPlan.C_SMOOTH, 16); f.mode = FlightPlan.M_INAV; for (int i = 0; i <= 12; i++) p(f, 35 * Math.sin(i * Math.PI / 3), -400 + i * 800.0 / 12, 65 - 12 * Math.cos(i * Math.PI / 3)); arc(f, 101, 345, 115, 115, -30, 90, 54, 60, 5); pts(f, 216, 200, 60, 216, 0, 60, 216, -200, 60, 216, -400, 60); break;
            case 7: f = mk(3, FlightPlan.C_SMOOTH, 20); f.loops = 2; f.mode = FlightPlan.M_INAV; oval(f, 150, 250, 30, 0); break;
            case 8: f = mk(3, FlightPlan.C_SMOOTH, 18); f.loops = 2; f.mode = FlightPlan.M_INAV; eight(f, 135, 180, 42, 12); break;
            case 9: f = mk(4, FlightPlan.C_SMOOTH, 9); fast(f); f.mode = FlightPlan.M_AIR; arc(f, 0, 0, 6, 26, 0, 1080, 3, 35, 37); arc(f, 0, 0, 34, 34, 45, 540, 33, 6, 14); break;
            case 10: f = mk(4, FlightPlan.C_SMOOTH, 10); fast(f); f.mode = FlightPlan.M_AIR; for (int i = 0; i <= 16; i++) p(f, 16 * Math.sin(i * Math.PI / 4) - 25, -90 + i * 180.0 / 16, 15 - 10 * Math.cos(i * Math.PI / 4)); arc(f, 0, 100, 25, 25, 300, 420, 8, 10, 4); for (int i = 0; i <= 8; i++) p(f, 25 + 12 * Math.sin(i * Math.PI / 2), 80 - i * 20, 12 + 4 * Math.sin(i * Math.PI / 4)); break;
            case 11: f = mk(5, FlightPlan.C_SMOOTH, 6); fast(f); f.loops = 2; f.mode = FlightPlan.M_AIR; for (int i = 0; i <= 32; i++) { double t = 2 * Math.PI * (i % 32) / 32, r = 5 + 18 * Math.abs(Math.sin(2 * t)); p(f, r * Math.sin(t), r * Math.cos(t), 6 - 2 * Math.cos(2 * t)); } break;
            case 12: f = mk(6, FlightPlan.C_SMOOTH, 8); fast(f); f.mode = FlightPlan.M_CAR; arc(f, 0, 0, 18, 5, 0, 900, 0, 0, 31); pts(f, 3, -8, 0, 8, -14, 0, 18, -18, 0, 34, -20, 0, 52, -20, 0); f.pts.get(f.pts.size() - 1).speed = 12; f.pts.get(f.pts.size() - 2).speed = 12; break;
            case 14: return build(5, 2);
            case 16: f = mk(8, FlightPlan.C_SMOOTH, 6); f.mode = FlightPlan.M_DJI; f.yawMode = FlightPlan.Y_POI; f.poiLat = DemoWorld.lat(0); f.poiLon = DemoWorld.lon(0); f.poiAlt = 5; arc(f, 0, 0, 40, 40, 180, 540, 15, 35, 13); f.end = FlightPlan.E_RTH; break;
            case 17: f = mk(8, FlightPlan.C_LINE, 8); f.mode = FlightPlan.M_DJI; f.gimbal = -90; f.shot = 15; for (int i = 0; i < 5; i++) { int s = i % 2 == 0 ? -1 : 1; pts(f, s * 100, -60 + i * 30, 50, -s * 100, -60 + i * 30, 50); } f.end = FlightPlan.E_RTH; break;
            case 15: f = mk(7, FlightPlan.C_SMOOTH, 16); f.mode = FlightPlan.M_RACE; pts(f, 0, -24, 2, 0, -16, 2); for (int q = 0; q < 3; q++) { double r = 2 + q * 0.8, n = -10 + q * 9; for (int i = 0; i < 8; i++) { double a = Math.PI * 2 * i / 8; p(f, q * 1.2 + i * 0.15, n + r * Math.sin(a), 2 + r - r * Math.cos(a)); } p(f, q * 1.2 + 1.2, n + 4.5, 2); } pts(f, 3.6, 22, 2); return f;
            default: f = mk(6, FlightPlan.C_SMOOTH, 12); fast(f); f.loops = 3; f.mode = FlightPlan.M_CAR; pts(f, -40, -20, 0, -15, -20, 0, 15, -20, 0, 34, -18, 0, 43, -8, 0, 38, 3, 0, 26, 4, 0, 16, -3, 0, 5, -5, 0, -4, 2, 0, -2, 13, 0, -10, 21, 0, -22, 18, 0, -28, 8, 0, -38, 4, 0, -47, -5, 0, -48, -14, 0); close(f);
        }
        return f;
    }
    /** Oval: polokruhy r, rovinky 2 * l; na zapadni strane o dh vys, na vychodni o dh niz. */
    private static void oval(FlightPlan f, double r, double l, double h, double dh) {
        p(f, r, 0, h - dh); int a = f.pts.size(); arc(f, 0, l, r, r, 90, -90, h, h, 5); p(f, -r, 0, h + dh); arc(f, 0, -l, r, r, 270, 90, h, h, 5);
        for (int i = a; i < f.pts.size(); i++) { FlightPlan.P q = f.pts.get(i); q.alt = h - dh * DemoWorld.e(q.lon) / r; } close(f);
    }
    /** Osmicka ze dvou kruhu r se stredy +-c na vychod, spojenych tecnami; uprostred o dh niz. */
    private static void eight(FlightPlan f, double r, double c, double h, double dh) { double b = Math.toDegrees(Math.acos(r / c)); p(f, 0, 0, h - dh); arc(f, c, 0, r, r, 270 + b, 630 - b, h, h, 9); p(f, 0, 0, h - dh); arc(f, -c, 0, r, r, 90 - b, b - 270, h, h, 9); close(f); }

    static FlightPlan build(int mode, int no) {
        FlightPlan f; double te = GameWorld.TOWN_E, tn = GameWorld.TOWN_N, he = GameWorld.HILL_E, hn = GameWorld.HILL_N, se = GameWorld.STAD_E, sn = GameWorld.STAD_N;
        switch (mode * 10 + no) {
            case 0: f = mk(0, FlightPlan.C_LINE, 5); home(f, 0, 0); pts(f, 30, -30, 15, 35, 35, 15, -35, 35, 15, -38, -38, 15, 0, -45, 15); f.end = FlightPlan.E_RTH; return f;
            case 1: f = mk(0, FlightPlan.C_LINE, 7); home(f, te, tn + 95); f.yawMode = FlightPlan.Y_FIXED; f.yawFix = 0; for (int i = 0; i < 5; i++) { double n = tn + 80 - i * 40; int s = i % 2 == 0 ? -1 : 1; pts(f, te + s * 120, n, 25, te - s * 120, n, 25); } f.end = FlightPlan.E_RTH; return f;
            case 2: f = mk(0, FlightPlan.C_SMOOTH, 8); home(f, he + 95, hn - 110); f.loops = 2; f.yawMode = FlightPlan.Y_POI; f.poiLat = DemoWorld.lat(hn); f.poiLon = DemoWorld.lon(he); arc(f, he, hn, 70, 70, 140, 500, 60, 60, 13); f.end = FlightPlan.E_RTH; return f;
            case 3: f = mk(0, FlightPlan.C_SMOOTH, 12); fast(f); home(f, he + 95, hn - 110); arc(f, he, hn, 150, 25, 140, 140 + 1260, 25, 75, 43); f.end = FlightPlan.E_RTH; return f;
            case 10: { f = mk(0, FlightPlan.C_BEZIER, 5); home(f, se, sn); double[][] q = { { -50, -25, 4, 15, 25, 0 }, { -25, 15, 6, 18, 0, 0 }, { 0, 0, 8, 6, -22, 3 }, { 25, -20, 10, 20, 0, 2 }, { 45, 10, 14, -5, 22, 0 }, { 10, 32, 8, -25, 0, -3 } }; for (double[] x : q) { FlightPlan.P w = p(f, se + x[0], sn + x[1], x[2]); w.hSet = true; w.hE = x[3]; w.hN = x[4]; w.hU = x[5]; } return f; }
            case 11: { f = mk(0, FlightPlan.C_SMOOTH, 5); f.altRef = FlightPlan.AGL; home(f, te, tn - 78); p(f, te, tn - 74, 3); for (int k = 0; k < 6; k++) { p(f, te + 8.5, tn - 65 + k * 26, 3); p(f, te - 8.5, tn - 52 + k * 26, 3); } p(f, te, tn + 90, 3); f.end = FlightPlan.E_LAND; return f; }
            case 12: f = mk(0, FlightPlan.C_SMOOTH, 6); home(f, 0, 0); arc(f, -30, -30, 15, 15, 45, 45 + 720, 2.5, 20, 25); arc(f, -30, -30, 18, 20, 90, 45 - 540, 22, 3, 21); f.end = FlightPlan.E_LAND; return f;
            case 13: f = mk(0, FlightPlan.C_SMOOTH, 11); fast(f); home(f, se, sn - 12); arc(f, se, sn, 7, 34, 180, 180 + 1260, 2, 45, 36); pts(f, se + 18, sn + 26, 38, se + 8, sn + 14, 22, se, sn, 9, se - 6, sn - 14, 4); f.end = FlightPlan.E_LAND; return f;
            case 20: f = mk(0, FlightPlan.C_SMOOTH, 7); home(f, -24, 20); f.loops = 2; gate(f, 2.6, -16, 20, 1.6); pts(f, -8, 20, 1.7); gate(f, 2.8, 0, 20, 1.8); pts(f, 9, 20, 3, 15, 13, 5, 8, 6, 6); gate(f, 4, -14, 3, 6.5); pts(f, -30, 5, 5, -33, 14, 3, -26, 20, 1.8); close(f); return f;
            case 21: f = mk(0, FlightPlan.C_SMOOTH, 5); home(f, -20, 34); pts(f, -24, 38, 4, -33.9, 41, 5.4); gate(f, 2.4, -33.9, 47.5, 5.6); pts(f, -34.6, 52.5, 5.5, -38, 56, 5.4); gate(f, 2.4, -42.5, 56.4, 5.3); pts(f, -47.5, 53.5, 6, -50, 45, 6, -50.5, 37, 6, -46, 32, 5, -39, 31, 4); slow(f, 2.8); f.end = FlightPlan.E_LAND; return f;
            case 22: { f = mk(0, FlightPlan.C_SMOOTH, 9); fast(f); f.loops = 2; home(f, -4, 20);
                gate(f, 2.8, 0, 20, 1.8); pts(f, 17, 19.6, 1.7, 29, 20.4, 1.8, 41, 20, 1.8); gate(f, 2.6, 52, 20, 1.6); pts(f, 63, 20.4, 3.2); gate(f, 2.6, 68, 26, 4.4); pts(f, 68, 34, 9, 64, 39.6, 13, 60, 40, 12); gate(f, 3.2, 60, 40, 9.1); pts(f, 59.6, 40, 5.4, 55, 41, 3.4, 52, 50, 3, 48, 60, 2.6); gate(f, 2.8, 40, 62, 2.2); pts(f, 30, 58, 3, 20, 60, 4); gate(f, 8, 12, 66, 6);
                pts(f, 9.5, 73, 10, 10, 74, 15.5, 12, 66, 19.5, 13, 58, 17, 8, 48, 10, -8, 40, 7, -16, 37, 6, -29, 37.5, 5.5, -33.9, 42, 5.5); gate(f, 2.4, -33.9, 47.5, 5.6); pts(f, -34.6, 52.5, 5.5, -38, 56, 5.4); gate(f, 2.4, -42.5, 56.4, 5.3); pts(f, -47.5, 53.5, 6, -50, 45, 6, -52.5, 32, 6, -53, 14, 6, -52, -4, 5, -52, -12, 2.4); gate(f, 3.6, -52, -18, 1.6); pts(f, -52, -29, 1.8, -46, -37, 2.5, -34, -42, 5, -20, -46, 6.6, -12.5, -44.5, 6); gate(f, 2.8, -12, -38, 2); pts(f, -9, -30, 2.4, 7, -21, 2.2, 24, -21, 2.2, 37, -30.5, 2.4); gate(f, 2.6, 40, -22, 1.7);
                pts(f, 38, -10, 4, 26, -6, 6, 0, -5, 7, -24, -3, 7, -36, 6, 5, -34, 17, 2.4, -25, 20, 1.7); gate(f, 2.6, -16, 20, 1.6); pts(f, -8, 20, 1.7); close(f);
                slow(f, 3); return f; }
            case 23: f = mk(0, FlightPlan.C_SMOOTH, 12); fast(f); f.altRef = FlightPlan.REL; f.loops = 2; home(f, 0, 0); gate(f, 5, 0, 8, 4); pts(f, 12, 24, 9); gate(f, 5, 34, 32, 13); pts(f, 100, 22, 12, 160, -20, 9); gate(f, 5, 205, -52, 4); pts(f, 245, -70, 3); gate(f, 5, 290, -62, 5); pts(f, 312, -48, 10, 300, -36, 12); gate(f, 5, 260, -40, 6); pts(f, 200, -48, 10, 120, -40, 14, 50, -46, 12, 8, -30, 6); close(f); return f;
            case 30: f = mk(1, FlightPlan.C_SMOOTH, 13); home(f, 0, 0); arc(f, 0, 0, 330, 330, 90, 450, 90, 90, 13); return f;
            case 31: f = mk(2, FlightPlan.C_SMOOTH, 16); home(f, 0, 0); { double r = 110, c = 150, a = Math.toRadians(135); FlightPlan g = mk(2, FlightPlan.C_SMOOTH, 16); eight(g, r, c, 88, 14); for (FlightPlan.P q : g.pts) { double x = DemoWorld.e(q.lon), y = DemoWorld.n(q.lat); p(f, he + 40 + x * Math.sin(a) + y * Math.cos(a), hn - 40 + x * Math.cos(a) - y * Math.sin(a), q.alt); } } return f;
            case 32: f = mk(4, FlightPlan.C_SMOOTH, 11); fast(f); home(f, 0, 0); pts(f, 0, 4, 6, -60, 60, 25, -200, 190, 55); p(f, he + 5, hn - 5, 56).hold = 6; pts(f, -190, 220, 50, -40, 90, 30); p(f, 30, 30, 11).hold = 4; return f;
            case 33: f = mk(3, FlightPlan.C_SMOOTH, 20); f.loops = 2; home(f, 0, 0); oval(f, 150, 200, 30, 0); f.transform(150 - 0, 0, 0, 1, 0); return f;
            case 40: f = mk(6, FlightPlan.C_SMOOTH, 5); home(f, 0, 0); f.loops = 2; arc(f, 0, 0, 26, 26, 0, 360, 0, 0, 13); return f;
            case 41: f = mk(6, FlightPlan.C_LINE, 7); home(f, te, tn + 80); f.loops = 2; { double l = 110, w = 80, k = 6; pts(f, te, tn + w, 0, te + l - k, tn + w, 0, te + l, tn + w - k, 0, te + l, tn - w + k, 0, te + l - k, tn - w, 0, te - l + k, tn - w, 0, te - l, tn - w + k, 0, te - l, tn + w - k, 0, te - l + k, tn + w, 0); } close(f); f.curve = FlightPlan.C_LINE; return f;
            case 42: f = mk(6, FlightPlan.C_SMOOTH, 9); fast(f); home(f, se, sn); f.loops = 2; for (int i = 0; i <= 16; i++) { double t = 2 * Math.PI * (i % 16) / 16; p(f, se + 50 * Math.sin(t), sn + 24 * Math.sin(2 * t), 0); } return f;
            case 60: f = mk(8, FlightPlan.C_LINE, 5); home(f, 0, 0); pts(f, 25, -25, 18, 45, 35, 22, -20, 50, 25, -50, -10, 22, 0, -30, 18); f.end = FlightPlan.E_RTH; return f;
            case 61: f = mk(8, FlightPlan.C_SMOOTH, 7); home(f, he + 95, hn - 110); f.loops = 2; f.yawMode = FlightPlan.Y_POI; f.poiLat = DemoWorld.lat(hn); f.poiLon = DemoWorld.lon(he); f.poiAlt = 40; f.shot = 20; arc(f, he, hn, 75, 75, 140, 500, 62, 62, 13); f.end = FlightPlan.E_RTH; return f;
            case 62: f = mk(8, FlightPlan.C_SMOOTH, 9); home(f, 0, 0); f.wind = 8; f.windDir = 270; pts(f, 20, 20, 30, 150, 28, 32, 280, 20, 32, 295, 0, 32, 280, -20, 32, 150, -28, 32, 20, -20, 30); f.end = FlightPlan.E_RTH; return f;
            case 63: f = mk(8, FlightPlan.C_SMOOTH, 14); f.aLat = 3.5; f.aLong = 2.5; home(f, 0, 0); pts(f, 0, -20, 20, 60, -45, 24, 160, -60, 26, se, sn, 24, se + 70, sn + 60, 28, se - 40, sn + 150, 35, 60, 170, 45); arc(f, he, hn, 130, 130, 60, -120, 62, 62, 6); pts(f, -120, 40, 40, -20, 10, 24); f.end = FlightPlan.E_RTH; return f;
            case 50: f = mk(7, FlightPlan.C_SMOOTH, 13); home(f, -14, -3.5); pts(f, -14, -3.5, 1.5, -7, -3.5, 1.6, -1, -3.5, 1.6, 2, -3.4, 3.7, -1, -3.3, 6, -4, -3.2, 3.8, -1, -3.1, 1.8, 6, -3, 1.6, 13, -3, 1.6); return f;
            case 51: f = mk(7, FlightPlan.C_SMOOTH, 12); home(f, 13, 9.5); pts(f, 13, 9.5, 2, 7, 9.5, 4.6); gate(f, 1.5, 2, 9.5, 4.7); pts(f, -1.2, 9.5, 4.55, -2.5, 9.5, 3.1, -1.2, 9.5, 1.65); gate(f, 1.5, 2, 9.5, 1.5); pts(f, 7, 9.5, 1.7, 13, 9.5, 2); return f;
            case 52: f = mk(7, FlightPlan.C_SMOOTH, 20); f.loops = 3; home(f, -11.1, -9); pts(f, -11, -9, 2.0); hg(f, 0); pts(f, 2.8, -9.4, 2.7); hg(f, 1); pts(f, 12, -4, 2.4); hg(f, 2); pts(f, 9.4, 7.4, 3.2, 6, 9.4, 4.5); hg(f, 3); pts(f, -1.2, 9.5, 4.55, -2.5, 9.5, 3.1, -1.2, 9.5, 1.65); hg(f, 4); pts(f, 6.2, 8.8, 1.8, 7.8, 5, 2.2, 5, 1.6, 2.3); hg(f, 5); pts(f, -7, 1.6, 2.8); hg(f, 6); pts(f, -13.4, -6.2, 2.6); close(f); return f;
            case 53: { f = mk(7, FlightPlan.C_SMOOTH, 24); f.loops = 2; home(f, -4, 20); for (FlightPlan.P q : build(2, 2).pts) { FlightPlan.P w = q.copy(); w.speed = w.speed > 0 ? 5 : 0; f.pts.add(w); } return f; }
            default: f = mk(6, FlightPlan.C_SMOOTH, 12); fast(f); home(f, se, 0); pts(f, 235, 0, 0, 180, 0, 0, 110, 0, 0, 50, 0, 0); arc(f, 0, 0, 27, 27, 70, -140, 0, 0, 6); pts(f, -9, -38, 0, 0, -52, 0, 0, -100, 0, 0, -165, 0, 0, -230, 0, 0, -290, 0, 0, -328, 0, 10, -340, 0, 50, -340, 0, 96, -340, 0, 110, -328, 0, 110, -260, 0, 110, -194, 0, 98, -180, 0, 60, -180, 0, 16, -180, 0); return f;
        }
    }
    /** Splnil uzivatel ukol lekce? */
    public static boolean done(int task, FlightPlan was, FlightPlan now, boolean simRun) {
        switch (task) {
            case T_READ: case T_REAL: return true;
            case T_SIM: return simRun;
            case T_WIND: return now.wind != was.wind || now.windDir != was.windDir;
            case T_CAM: return now.gimbal != was.gimbal || now.shot != was.shot || now.poiAlt != was.poiAlt;
            case T_ADD: return now.pts.size() > was.pts.size();
            case T_SPEED: if (now.speed != was.speed) return true; break;
            default: break;
        }
        int n = Math.min(was.pts.size(), now.pts.size()), g0 = 0, g1 = 0; double w0 = 0, w1 = 0; boolean mv = now.pts.size() != was.pts.size(), al = false, sp = false, ve = false;
        for (FlightPlan.P q : was.pts) if (q.gate) { g0++; w0 += q.gateW; } for (FlightPlan.P q : now.pts) if (q.gate) { g1++; w1 += q.gateW; }
        for (int i = 0; i < n; i++) { FlightPlan.P a = was.pts.get(i), b = now.pts.get(i); mv |= Math.hypot(a.lat - b.lat, a.lon - b.lon) > 5e-6; al |= Math.abs(a.alt - b.alt) > 0.4; sp |= a.speed != b.speed; ve |= Math.abs(a.hE - b.hE) + Math.abs(a.hN - b.hN) + Math.abs(a.hU - b.hU) > 0.3 || a.hSet != b.hSet; }
        return task == T_MOVE ? mv : task == T_ALT ? al : task == T_SPEED ? sp : task == T_VEC ? ve : task == T_GATE && (g0 != g1 || w0 != w1);
    }
    public static Chapter find(String id) { for (Chapter[] m : CH) for (Chapter c : m) if (c.id().equals(id)) return c; return null; }
    /** Trate pro stroje daneho rezimu. */
    public static List<Track> tracks(int mode) { List<Track> l = new ArrayList<Track>(); for (Track t : TR) for (int v : FlightPlan.MODE_VEH[mode]) if (v == t.veh) l.add(t); return l; }
}
