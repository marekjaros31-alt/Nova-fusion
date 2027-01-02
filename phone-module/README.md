# MAROS Phone Module

Jedna APK pro Samsung Galaxy W (GT-I8150, Android 2.3) i pro moderní telefony až po Android 15
(POCO X6 5G s HyperOS). Starý telefon používá původní cesty, nový zase SurfaceTexture náhled kamery,
foreground službu s typem kamera/poloha, systémový instalátor balíčků a přístup ke všem souborům.
Telefon se stane Wi-Fi modulem s webovým serverem. Ovládá se z prohlížeče na PC.

## Co umí

| Záložka | Funkce |
|---|---|
| **Živě** | MJPEG stream z kamery, foto v plném rozlišení (5 Mpx, ukládá do `DCIM/MAROS`), snímek z náhledu, světlo (LED), ostření, zoom, expozice, rozlišení, FPS, kvalita, otočení a zrcadlení obrazu |
| | IMU: umělý horizont, kompas, zrychlení s grafem za 15 s, tlačítko „Nastavit nulu“ (dvojklik nulu zruší) |
| | GPS: poloha, výška, rychlost, přesnost, satelity, odkaz na mapu |
| | Ovládání: joystick (myš nebo šipky/WASD) → UDP příkazy, vibrace, pípnutí, rozsvícení displeje |
| **Fotky** | náhledy z `DCIM/MAROS` a `DCIM/Camera`, zobrazení, stažení, mazání |
| **Soubory** | procházení interní paměti i microSD, nahrávání (přetažením), stahování, přejmenování, mazání, nové složky, **instalace APK** |
| **Stav** | všechno o telefonu a modulu (baterie, Wi-Fi, kamera, senzory, úložiště) |

Kamera, senzory a GPS běží jen ve chvíli, kdy je někdo potřebuje. Vypnou se samy (kamera po 15 s, senzory po 30 s), aby šetřily baterii.
Modul se spustí sám po zapnutí telefonu.

## Síť

| Co | Adresa |
|---|---|
| Web GUI | `http://<ip-telefonu>:8080` (IP je velkým písmem na displeji telefonu) |
| Stream | `http://<ip>:8080/stream` (MJPEG, jde přidat i do Home Assistanta jako MJPEG kamera) |
| Snímek | `http://<ip>:8080/snapshot.jpg` |
| Data | `/api/status` (JSON), `/api/events` (živý stream 10×/s) |
| Beacon | UDP broadcast port **4210** každé 2 s: `{"maros":"phone-module","ip":…,"http":8080}` |
| Příkazy | UDP broadcast port **4211**: `{"src":"maros-phone","cmd":"drive","x":0.5,"y":1}`. Když GUI přestane posílat, do 0,6 s odejde `x:0,y:0` |

Server přijímá jen adresy z místní sítě (10.x, 192.168.x, 172.16–31.x).

## Sestavení APK (GitHub Actions)

V projektu MAROS sestavuje APK workflow `.github/workflows/phone-module-apk.yml` (v kořeni repozitáře) po každé změně v `android/MarosPhoneModule`
(nebo ručně přes *Run workflow*). APK najdeš v Artifacts jako `MAROS_Phone_Module_<verze>`. Místně: `bash build.sh` (potřebuje Android SDK).
Zapojení do systému (kokpit, MAROS Mobile, PC aplikace): `TELEFONNI-MODUL-CZ.md` v kořeni projektu.

Build běží bez Gradle (aapt2 + javac + d8 + apksigner). Java se kompiluje proti API 10, takže se do kódu nedostane nic, co Android 2.3 neumí.
Verze je v souboru `VERSION`. Podpisový klíč je v `keystore/`, a protože je stále stejný, další verze půjde nainstalovat přes starou.

## První instalace na telefon

1. V telefonu: Nastavení → Aplikace → zaškrtni **Neznámé zdroje**.
2. Zkopíruj APK do telefonu (USB nebo stažení) a otevři ho.
3. Spusť **MAROS Phone**. Na displeji uvidíš adresu, kterou otevřeš na PC.
4. Pro GPS zapni Nastavení → Poloha → **Satelity GPS**.

Další verze už jdou přes web: Soubory → nahrát APK → **Instalovat** a pak potvrdit na displeji telefonu.

## POCO X6 5G a další Androidy 6+

Při prvním spuštění se aplikace zeptá na **kameru, polohu a oznámení**. Všechno povol (u polohy zvol „Při používání aplikace“).
Na hlavní obrazovce aplikace pak uvidíš žlutá tlačítka jen pro to, co ještě chybí:

| Tlačítko | Proč |
|---|---|
| Přístup ke všem souborům | Záložky Soubory a Fotky v GUI (celá paměť i SD karta) |
| Instalace APK z webového GUI | Instalace nových verzí přes prohlížeč |
| Vypnout omezení baterie | Aby HyperOS modul nezabíjel na pozadí |

Na HyperOS/MIUI navíc doporučuju: Nastavení → Aplikace → MAROS Phone → **Autostart: zapnout**
a v přehledu posledních aplikací kartu MAROS Phone podržet a **zamknout** (zámek).

Po restartu telefonu se modul spustí sám, ale kameru a GPS mu Android 14 povolí až po jednom otevření aplikace.

Aktualizace přes web: nahraj APK → **Instalovat** → na telefonu se objeví potvrzení (nebo oznámení „Potvrď instalaci“, na které klepneš).

## Režim Operátor (POCO ovládá Samsung)

Na hlavní obrazovce aplikace klepni na **Režim Operátor**. Telefon pak nespouští vlastní modul,
při dalším spuštění jde rovnou do operátoru a po restartu se modul nespustí.

- Modul v síti najde sám podle UDP beaconu (port 4210) a připojí se k němu. Pamatuje si posledního.
- Na celé obrazovce je živý obraz s HUD: čára horizontu, kurz, náklon a klopení, GPS, baterie a Wi-Fi modulu, FPS.
- Vlevo dole je joystick (příkazy jdou do modulu a ten je pošle UDP broadcastem na port 4211).
- Vpravo jsou tlačítka Foto (plné rozlišení, uloží se v modulu), Světlo, Ostřit a Snímek (uloží se do POCO: Stažené/MAROS).
- Soubory, Fotky a Stav otevřou GUI modulu přímo v aplikaci. Odtud jde nahrávat z POCO do Samsungu
  (třeba nové APK) a stahovat ze Samsungu do POCO.
- V Menu: výběr modulu, ruční IP, kvalita obrazu (úsporná / standard / vysoká / HD), otočení a zrcadlení obrazu,
  nula IMU, vibrace a pípnutí modulu, rozsvícení jeho displeje a návrat do režimu Modul.

## Jízda podvozku přes Wi-Fi (od 1.4.0)

Joystick je **vpravo dole přímo v obraze** (webové GUI, a tedy i MAROS Mobile › Moduly) a v **režimu Operátor**
(tlačítka jsou tam vlevo, nahoře je červené STOP). Povely jdou UDP broadcastem na port 4211 a poslouchá je
**Robot007** (`robot007-chassis.yaml`) i **RC auto** (`rc-car-chassis.yaml`) přes `phone_drive.h`:
- kokpit (ESP-NOW) má vždy přednost; když jede, GUI ukáže „jede kokpit (má přednost)“,
- bez povelu 0,5 s podvozek zastaví (puštění joysticku, výpadek Wi-Fi, zavřený prohlížeč),
- výkon je omezený `phone_max_power` (Robot007 700 ‰, RC auto 600 ‰ plynu), vypnutí: `phone_drive_enabled: "false"`,
- podvozek odpovídá na port 4212 a GUI ukazuje jeho jméno a výkon motorů L/R. Když podvozek neodpovídá, GUI zobrazí „podvozek neodpovídá“.

Povely nejsou šifrované ani podepsané. Kdokoli v téže síti může podvozku poslat povel, takže to používej jen v domácí síti.

## IMU
Nula je osa zadní kamery, když telefon stojí na šířku. Stará „nula“ uložená v prohlížeči nebo v operátoru z verzí 1.0–1.3 (počítala se jinak
a horizont pak ukazoval špatně) se od 1.4.0 zahazuje. Graf a hodnoty zrychlení jsou v osách kamery: vpřed, vlevo a nahoru.

## LiDAR z LiDAR Bridge (od 1.5.0)

LiDAR Bridge (`lidarbridge.yaml`, `lidar_wifi.h`) zjistí modul podle jeho beaconu (UDP 4210) a každou hotovou otáčku mu pošle
po Wi-Fi na **UDP 4213** (nejvýš 5× za sekundu, 360 vzdáleností v mm). Kokpit dostává skeny přes ESP-NOW dál beze změny.
- **Webové GUI** (a tím i MAROS Mobile › Moduly): malý radar vlevo dole v obraze (dosah 4 m, vzdálenost vpředu) a karta **LiDAR**
  s velkým radarem. Dosah se nastaví sám, nebo ručně 1/2/4/8/12 m. Karta ukazuje i počet bodů, ot/min, Hz a IP bridge.
- **Režim Operátor:** mini radar v HUD.
- **API:** `GET /api/lidar` (JSON s `r` = 360 vzdáleností v mm, úhel 0 = vpřed, po směru hodin), v `/api/events` jde celý sken při každé nové otáčce.
- Vypnutí v bridge: `lidar_wifi_enabled: "false"`. V Home Assistantu jsou senzory „LDS WiFi Scans Sent“ a „LDS WiFi Phone Modules“.

## Mapa, operátor a obě ToF (od 1.7.0)

Nová záložka **Mapa** (webové GUI, MAROS Mobile › Moduly › Mapa, v režimu Operátor Menu › Mapa modulu (web)):
- **Modul:** poloha z GPS, šipka a záběr kamery podle kurzu z IMU (kamera = předek robota) a stopa.
  Bez GPS fixu se mapa přepne na místní mřížku v metrech s robotem uprostřed.
- **Operátor:** poloha telefonu POCO, kterou posílá MAROS Mobile (otevřený modul) nebo režim Operátor (`POST /api/operator?lat=&lon=&acc=`).
  Mapa ukáže přesnost polohy, spojnici s modulem a vzdálenost a v tabulce i azimut.
- **Data modulu v mapě:**
  - sken LiDARu (otočený podle kurzu),
  - **ToF podvozku** (oranžový paprsek ve směru natočení hlavy podvozku),
  - **ToF Pan-Tilt hlavy** (azurový paprsek ve směru PAN) a cíle jejích radarů LD2451 a LD2461.
- Podklad OSM se načítá z internetu, když je dostupný. Jinak zůstane jen mřížka. Ovládání: kolečko nebo +/− přiblíží, tažením posuneš,
  ◎ zapne sledování modulu, ⤢ ukáže modul i operátora najednou.
- **Obě ToF i jinde:** ToF podvozku je v řádku podvozku v obraze a v HUD operátora, ToF hlavy v řádku hlavy.
  Podvozek posílá stav (výkon, ToF, IMU HW-290) všem modulům z beaconu 5× za s, i když zrovna nejede.

## Vlastní mapa v režimu Operátor (od 1.8.0)

Tlačítko **Mapa** v režimu Operátor otevře nativní mapu přímo v aplikaci. Nezávisí na webové mapě modulu: dlaždice si telefon stahuje sám
a ukládá je do mezipaměti, takže už navštívené místo zobrazí i bez signálu.
- **Operátor (tento telefon):** poloha z GPS s kruhem přesnosti a výseč směru, kam míří horní hrana telefonu (vlastní kompas a akcelerometr).
  Kurz, náklon a klopení telefonu jsou vypsané v rohu.
- **Z modulu:** poloha, kurz (IMU modulu, jinak IMU podvozku) a stopa robota, sken LiDARu, ToF podvozku, směr a ToF Pan-Tilt hlavy a cíle radarů.
  Spojnice operátor–robot s vzdáleností a azimutem.
- **Ovládání:** dvěma prsty nebo +/− přiblížení, tažením posun. Tlačítko R / JÁ / ◎ přepíná sledování robota, sledování operátora a volný pohyb.
  Bez GPS obou stran se mapa přepne na místní mřížku s robotem uprostřed.
- Video běží v malém náhledu vpravo nahoře, klepnutím na náhled se vrátíš na video. Joystick vpravo a tlačítka vlevo zůstávají.
  Webová mapa modulu je v Menu › Mapa modulu (web).

## Letecká mapa a 3D (od 1.9.0)

V mapě operátora přibyla tlačítka v řadě pod náhledem videa (zprava): **R/JÁ/◎** (sledování), **LET/MAP** (vrstva), **3D/2D**, kompas a **− +**.
- **Letecká mapa:** v Česku ortofoto ČÚZK (úrovně dlaždic se načtou ze služby, stejně jako v PC aplikaci), mimo Česko Esri World Imagery.
  Dlaždice se ukládají do mezipaměti telefonu zvlášť pro každou vrstvu.
- **3D:** skloněný pohled (55°) natočený podle kurzu toho, koho mapa sleduje: robota (IMU modulu) nebo operátora (kompas telefonu).
  Blízko kamery se kreslí podrobné dlaždice, v dálce hrubší, nad horizontem je obloha.
  Ve 3D mají věci výšku: LiDAR jako stěny 0,4 m, robot jako hranol, operátor jako špendlík, cíle radarů jako sloupky, ToF podvozku a hlavy ve své výšce.
- **Gesta:** jedním prstem posun, roztažením dvou prstů přiblížení, otočením dvou prstů natočení mapy, posunem dvou prstů nahoru/dolů sklon (0–70°).
  Kompas vrátí sever nahoru, tlačítko 3D/2D vrátí automatické natočení.
- Vrstva a 3D se pamatují i po zavření aplikace.

## Mapa jen v nejvyšším rozlišení, trvalá mezipaměť, průběh a paměť (od 1.10.0)

- **Jen nejvyšší rozlišení:** mapa se stahuje a ukládá jen v nejvyšší úrovni zdroje (OSM a Esri z19, ortofoto ČÚZK podle služby, obvykle z20).
  Oddálení až o 2 úrovně skládá pohled zmenšením těchto dlaždic přímo v telefonu (nic hrubšího se nestahuje), přiblížení nad nejvyšší úroveň je zvětšení.
  Při úplném oddálení je tak na obrazovce zhruba 1,5–2 km. Ve 3D sahá mapa do vzdálenosti asi 1,5 šířky obrazovky.
- **Trvalé uložení:** režim Operátor ukládá dlaždice do vlastní paměti aplikace (ne do dočasné mezipaměti, kterou Android maže), limit 500 MB,
  nad limitem se mažou nejdéle nepoužité. Dříve stažené dlaždice z verzí 1.8–1.9 se přesunou samy.
  Mapa si pamatuje poslední zobrazené místo a zoom, takže se při dalším otevření ukáže hned, ještě než přijde GPS.
- **Mezipaměť v modulu:** modul ukládá dlaždice na SD kartu (`MAROS/tiles`, limit 500 MB). Webové GUI, MAROS Mobile i režim Operátor
  berou dlaždice nejdřív z modulu, a co stáhnou z internetu, do modulu uloží. Mapa se tak ukáže i na zařízení bez internetu.
  API: `GET /tiles?s=osm&z=&x=&y=`, `POST /api/tile?s=&z=&x=&y=` (tělo PNG/JPEG), `GET /api/tiles` (počet, MB, volno).
- **Průběh a paměť:** při stahování je dole proužek „Stahuji mapu N/M“. Mapa operátora vypisuje obsazení paměti v telefonu, počet dlaždic v RAM,
  volné místo a kolik dlaždic přišlo z internetu, z modulu a kolik se do modulu uložilo. Webová mapa ukazuje stav mezipaměti modulu.

### Optimalizace mapy (1.10.1)

- Dlaždice se načítají nejdřív ty, které jsou na obrazovce teď (fronta LIFO). Co po posunu odjelo z obrazovky, se už nestahuje.
- Dlaždice nejvyššího rozlišení se stahují 4 najednou přímo (dřív je brzdila společná fronta se skládáním).
- Počet dlaždic v RAM podle paměti telefonu (POCO stovky, starý Samsung ~100), aby se viditelné dlaždice nevyhazovaly.
- Oddálený pohled se skládá postupně, hned je vidět, co už je načtené.
- Bez spár mezi dlaždicemi; mřížka jedním tahem na čáru (ve 3D dřív tisíce čárek na snímek).
- Sledování robota/operátora je plynulé (šum GPS mapou necuká) a 3D se neotáčí při šumu kompasu do 2°.
- Webová mapa: překreslení nejvýš jednou za snímek, správné dlaždice přes 180. poledník, omezený počet dlaždic v prohlížeči.

## Pořadí načítání a trasy (od 1.11.0)

- **Pořadí dlaždic:** nejdřív se načítají dlaždice nejblíž robotu (nebo operátorovi, když mapa sleduje jeho) a ve směru jízdy
  (dopředu dvakrát dřív než do stran, za zády nejpozději). Směr jízdy je z posledního pohybu po trase, jinak z kurzu IMU / kompasu telefonu.
  Mapa operátora navíc přednačítá pás dlaždic dopředu ve směru jízdy (asi 2 obrazovky). Co není na obrazovce, se nestahuje.
- **Online jako dřív:** s internetem se dlaždice berou přímo z internetu a do modulu se ukládají na pozadí (neblokuje zobrazení).
  Mezipaměť modulu se použije, když internet nejde (po 3 chybách 30 s bez internetu).
- **Trasy:** modul zaznamenává trasu robota (GPS modulu, bod po 1 m) a operátora (poloha z MAROS Mobile / režimu Operátor, bod po 2 m),
  nejvýš 5000 bodů, ukládá je a po restartu pokračuje. Mapa operátora i webová mapa je kreslí: robot oranžově, operátor modře čárkovaně,
  s tečkou na začátku. Smazání: webová mapa „Smazat trasy“, režim Operátor Menu › Smazat trasy na mapě.
  API: `GET /api/track` (`robot`, `operator` = [[lat, lon, čas], …]), `POST /api/track?clear=1`.

## Satelity a náhled mapy na hlavní obrazovce (od 1.12.0)

- **Počet satelitů** v mapě: modul (GPS modulu) a operátor (GPS telefonu POCO, posílá se s polohou), jako použité/viditelné.
  Barva: zelená 6 a víc použitých, oranžová 4–5, červená méně. Mapa operátora: štítky vlevo pod informacemi; webová mapa: vlevo nahoře a v tabulce.
- **Náhled mapy na hlavní řídicí obrazovce:** v režimu Operátor je vpravo nahoře malá mapa (sleduje robota, trasy, LiDAR, satelity robota),
  klepnutím se otevře celá mapa a video přejde do náhledu (klepnutím na něj zpět). Webové GUI má náhled mapy v obraze kamery vpravo pod STOP,
  klepnutím přejde na záložku Mapa.

## Nadmořská výška a 3D terén (od 1.13.0)

- **Nadmořská výška z GPS:** modul i režim Operátor čtou výšku z NMEA věty GGA (nad geoidem = metry nad mořem, sedí s výškovou mapou).
  Android sám dává výšku nad elipsoidem WGS84, v Česku asi o 45 m vyšší; ta se ukáže jen tehdy, když NMEA není („GPS … m (elipsoid)“).
  `/api/status` › `gps`: `altMsl` a `geoid`; operátor posílá `alt` v `POST /api/operator`. Trasy v modulu mají u bodu i výšku.
- **V mapě:** výška robota a operátora, terén pod nimi, výškový rozdíl a 3D vzdálenost (webová mapa v tabulce „Nadmořská výška“).
- **3D terén:** ve 3D režimu mapy operátora je krajina z výškových dat Terrarium (AWS, celý svět, ~3 m/px v Česku; stejný zdroj jako PC aplikace)
  potažená mapou nebo leteckým snímkem, se stínováním svahů. Mřížka, trasy a operátor leží na terénu, robot (s LiDARem, ToF a hlavou) na terénu pod sebou.
  Dokud výšková data nejsou, staví se podle nadmořské výšky z GPS. Výšková data se ukládají trvale (`tiles/terr/15`) i do mezipaměti modulu.
  Plný 3D terén potřebuje Android 10+ (POCO ano); starší telefony s HW akcelerací kreslí dlaždice po ploškách.

### Ovládání 3D mapy (1.13.2)

- **Dotyk ve 3D:** jedním prstem otáčíš pohledem kolem středu (do stran) a měníš sklon (nahoru/dolů, 15–70°); sledování robota zůstává.
  **Dvěma prsty** se po mapě pohybuješ (posun), roztažením přibližuješ, otočením prstů natáčíš. Ve 2D posouvá mapu i jeden prst.
- **Sledování** (tlačítko vpravo): **R** sleduje robota, **JÁ** operátora, **VŠE** ukáže robota, operátora i obě trasy najednou
  a průběžně přizpůsobuje střed a zoom. Posunutím mapy přejde na volný pohyb (◎), klepnutím se vrátíš na R.
- **Tlačítka 3D** (druhá řada, jen ve 3D): **◀ ▶** otočení o 15°, **SK+ / SK−** sklon o 10°, **TER / ROV** terén / rovina,
  **AUTO** výchozí pohled (sklon 55°, natáčení podle kurzu). Terén je ve skutečném měřítku (×1).

### Větší přiblížení (1.13.3)

Mapa jde přiblížit až na zoom 25 (dřív 22): to je 64× zvětšená nejpodrobnější dlaždice, asi 3 mm na pixel, takže je vidět detail
kolem robota (LiDAR, ToF). Mřížka a měřítko jdou od 10 cm. Bez GPS (místní mřížka) až 3000 px na metr. Platí pro mapu operátora i webovou mapu.

## Kamera: rychlejší start a výběr kamery (od 1.14.0)

- **Výběr kamery:** webové GUI (Kamera › výběr vedle Rozlišení, tedy i MAROS Mobile › Moduly) a režim Operátor (Menu › Kamera modulu…).
  Android 5+ používá Camera2 a nabídne všechny kamery, které telefon aplikacím zpřístupní: zadní hlavní, ultraširokou, tele, makro, přední,
  u vícekamery i jednotlivé čipy (Android 9+) a ultraširokou přes zoom pod 1× (Android 11+, např. POCO). Popisek má ohnisko v mm (kinofilmový ekvivalent) a MP.
  Na Androidu 2.3–4.4 (Samsung) se vybírá zadní/přední kamera. Volba se pamatuje.
- **Rychlejší a spolehlivější start:** kamera běží ve vlastním vlákně (ne v hlavním), seznam kamer se načte předem. Když se otevření nepovede
  (kameru drží jiná aplikace, pomalý ovladač), zkusí to znovu po 0,5 / 1 / 2 / 4 s a pak každých 5 s, dokud o obraz někdo stojí.
  Když Camera2 třikrát selže, přepne se samo na starší rozhraní kamery. Stream čeká na start až 60 s. Doba startu je v `/api/status` › `cam.startMs`.
- **Zoom** u Camera2 plynule od nejmenšího poměru (ultraširoká) po největší, v GUI jako „1.0×“. Fotka v plném rozlišení do 12,6 MP.
- API: `GET /api/cameras` (`cameras`: [{key, label, facing, mm, api}], `selected`), `POST /api/camera?select=<key>`.
- Které kamery jsou vidět, rozhoduje výrobce: některé telefony (i Xiaomi/POCO) část čipů aplikacím neukazují.

## Více modulů v režimu Operátor (od 1.15.0)

- **Tlačítko „⇄ Modul“** (vlevo pod STOP) ukazuje jméno připojeného modulu a počet modulů v síti.
  **Klepnutí** otevře seznam: moduly, které se hlásí v síti, i dříve použité (i ručně zadané IP), u každého stav zjištěný z `/api/status`
  (online / nedostupný, baterie, běžící kamera, verze). Klepnutím na modul se přepneš; v seznamu je i „Zadat IP ručně…“ a „Zapomenout nedostupné“.
  **Podržení** přepne rovnou na další modul v síti.
- **Čisté přepnutí:** starému modulu se pošle STOP podvozku, data starého modulu (HUD, mapa, trasa robota) se zahodí a načtou se z nového
  (obraz, události, trasy, mezipaměť mapy).
- **Poloha operátora** se posílá všem modulům v síti, takže každý ukáže operátora v mapě a zaznamená jeho trasu.
  Jízda (joystick) jde vždy jen do právě vybraného modulu.
- Pamatuje se až 12 modulů (Menu › Vybrat modul… otevře stejný seznam).

## SLAM v modulu a všichni roboti v mapě (od 1.16.0)

**SLAM v modulu.** Modul sám skládá 2D mapu ze skenů LiDAR Bridge (UDP 4213) a kurzu z IMU (IMU podvozku, když je, jinak kompas modulu).
Poloha se hledá porovnáním každého skenu s mapou (hrubě 2° / 5 cm, pak jemně 0,5° / 2 cm) kolem odhadu z posledního pohybu a kurzu,
mapa je mřížka obsazenosti 5 cm, nejvýš 51 × 51 m, osy východ/sever (s kompasem natočená na sever). Odometrie se nepoužívá.
SLAM běží sám, jakmile chodí skeny; dá se pozastavit, začít znovu a uložit.
- **Webové GUI › záložka SLAM:** mapa s trajektorií, posledním skenem a robotem (zoom kolečkem/prsty, posun tažením, sledování, celá mapa)
  a **panel vyhodnocení**: počet skenů, přijato %, shoda skenu s mapou (poslední, průměr, graf posledních 120), čas výpočtu, poloha, ujeto,
  zmapovaná plocha, zdroj kurzu, geo kotva (GPS v počátku), varování u okraje mapy. Tlačítka: pozastavit/spustit, nová mapa, uložit
  (SD karta `MAROS/slam`: PNG + ROS mapa PGM/YAML) a **⧉ Nové okno** – samostatné okno jen s náhledem SLAM (`/#slamwin`).
- **Režim Operátor › tlačítko SLAM:** okno se SLAM mapou vedle náhledu mapy; klepnutím na celou obrazovku (s vyhodnocením a grafem shody),
  dalším klepnutím zpět. Prsty zoom a posun, roh ◎ vrátí pohled na robota.
- API: `GET /api/slam` (stav, poloha, trajektorie, sken, vyhodnocení), `GET /api/slam/map.png`, `POST /api/slam?run=1|0&reset=1&save=1`.
- Ověřeno simulací (místnost, jízda po čtverci, kompas se šumem 3°): odchylka polohy do 15 cm, mapa konzistentní; bez kompasu drží
  polohu také, mapa je jen pootočená. Na skutečném LiDARu neověřeno.

**Všichni roboti v mapě operátora.** Ostatní moduly v síti se ukazují v mapě operátora (i v náhledu) barevnou šipkou podle kurzu,
jménem, svou trasou a vzdáleností v informacích; ve 3D stojí na terénu. Stav se bere z jejich `/api/status` každé 2 s, trasa z `/api/track`.
Režim VŠE zahrne i je. Když se modul 10 s neozve, zešedne; po minutě zmizí.

### Displej modulu a kamera na starém telefonu (1.16.1)

Android 2.3 (Galaxy W) při zhasnutém displeji kameru zastaví a systém dovolí nejvýš 10 minut do zhasnutí. Modul proto drží displej sám:
- **Displej modulu** (webové GUI › Kamera, režim Operátor › Menu › Displej modulu…):
  **při používání** (výchozí) – ztlumený displej svítí, dokud běží kamera, stream nebo je připojené GUI, a ještě 2 minuty potom;
  **vždy zapnutý** – svítí ztlumeně pořád (vhodné na nabíječce); **podle systému** – modul displej nedrží.
- Když displej mezitím zhasne (třeba tlačítkem), modul ho při potřebě sám znovu rozsvítí.
- **Hlídač kamery:** když kamera 5 s nedává obraz, sama se restartuje (s opakováním startu).

## Pokročilé ovládání SLAM, SLAM v Operátoru, aktualizace modulu (od 1.17.0)

- **Webové GUI › SLAM › Pokročilé ovládání SLAM** (mění se za běhu, ukládá se v modulu): zdroj kurzu (auto / IMU podvozku / kompas modulu /
  jen skeny), váha kompasu, rozsah a krok hledání (otočení, posun), práh shody pro přijetí skenu, použitý dosah LiDARu (od–do),
  zápis do mapy po posunu/otočení, váhy zásahu a volna (log-odds), nejvýš skenů za sekundu, rozlišení mapy 2,5 / 5 / 10 cm (= 25 / 51 / 102 m,
  začne novou mapu) a „Výchozí nastavení“. Vyhodnocení navíc ukazuje graf času výpočtu, odchylku kurzu SLAM − kompas a počet bodů ve skenu;
  graf shody má čáru prahu. API: `POST /api/slam?heading=&compassW=&thRange=&tRange=&thStep=&tStep=&accept=&minMm=&maxMm=&insMove=&insTurn=&occ=&free=&rate=&res=` a `defaults=1`.
- **Režim Operátor:** okno SLAM je vidět hned (vpravo nahoře vedle náhledu mapy; tlačítko SLAM ho skryje/ukáže). Na celé obrazovce má
  tlačítka ▶/⏸, NOVÁ a ULOŽIT. Levý sloupec je kratší (STOP, ⇄ Modul, Foto, Světlo, Mapa, SLAM, Menu), aby se vešel; Ostřit, Snímek,
  Soubory, Fotky a Stav jsou v Menu.
- **Verze modulu:** když má modul starší aplikaci než telefon operátora, Operátor to po připojení nabídne opravit – **Aktualizovat modul**
  nahraje aplikaci z telefonu operátora (stejné univerzální APK) do modulu a spustí instalaci; potvrzuje se na displeji modulu.
  Ručně: Menu › Aktualizovat modul na verzi tohoto telefonu. SLAM a další nové funkce běží v modulu, takže musí mít stejnou verzi.

## Autonomní jízda: auto mapování a jízda na cíl (od 1.18.0)

Modul umí s robotem jezdit sám po SLAM mapě. Povely jdou do podvozku stejně jako z joysticku (phone_drive, UDP 4211).
- **🧭 Auto mapování** (webové GUI › SLAM, Operátor › SLAM na celé obrazovce › AUTO MAP): robot jezdí k nejvýhodnější **hranici
  neprozkoumaného prostoru** (cesta po známém volnu, větší hranice má přednost), dokud je co mapovat; nedosažitelné nebo zablokované hranice
  přeskočí. Hranice jsou v mapě fialově.
- **📍 Cíl kliknutím** (Operátor: CÍL a klepnout): klik do mapy, i **mimo prozkoumanou oblast**. Modul naplánuje **nejlepší bezpečnou trasu**:
  překážky nafoukne o poloměr robota (tam nesmí), v bezpečnostním pásu dál od stěn je trasa dražší (drží odstup), neprozkoumaným
  prostorem projede s vyšší cenou; trasa se zkrátí na přímé úseky a **každé 2 s se přeplánuje** podle rostoucí mapy. Cíl v překážce se posune
  na nejbližší bezpečné místo. Trasa je azurová čárkovaná, cíl červený kříž.
- **Mapa se ukládá** tlačítkem Uložit (PNG + ROS mapa na SD kartu modulu), jako dosud.
- **Bezpečnost:** LiDAR vpředu (±30°) blíž než „Zastavit před překážkou“ = stát a přeplánovat (po 6 s jiná hranice / konec);
  špatná shoda SLAM 2 s = stát; LiDAR bez skenů = stát; 15 s bez pohybu = zaseknutí; **joystick, STOP nebo ⏹ Zastavit jízdu autonomii
  okamžitě ukončí**, kokpit má přednost (firmware), bez povelu 0,5 s podvozek zastaví sám. Před první jízdou je potvrzení.
- **Parametry** (webové GUI › Pokročilé ovládání › Autonomní jízda, ukládají se v modulu): poloměr robota, bezpečný odstup, rychlost,
  otáčení, vzdálenost zastavení, dohled trasy, tolerance cíle, jízda neprozkoumaným ano/ne a jeho cena.
- API: `GET /api/nav`, `POST /api/nav?goto=x,y | explore=1 | stop=1 | radius=…&margin=…&speed=…&turn=…&stopDist=…&look=…&goalTol=…&unknown=…&unknownCost=…`;
  stav navigace je i v `GET /api/slam` › `nav`.
- Ověřeno: plánovač na mapě dvou místností se dveřmi a sloupem (trasa dveřmi, odstup ≥ poloměr, cíl ve sloupu i v neprozkoumaném,
  průzkum hranic, ~2 ms), řízení v kinematické simulaci diferenciálního podvozku (dojel do 0,2 m od cíle). Na skutečném robotu neověřeno –
  první jízdy pomalu a s rukou na STOP.

## Vzdálený přístup přes ZeroTier (od 1.19.0)

Modul i Operátor poznají ZeroTier/VPN rozhraní; modul hlásí beacon i do ZeroTier sítě; klienti mimo místní síť potřebují heslo
(webové GUI › Stav › Vzdálený přístup: jen s heslem / bez hesla / vypnuto); Operátor má Menu › Vzdálený přístup (ZeroTier)… a sám se zeptá
na heslo. Podrobně v `ZEROTIER-CZ.md` (kapitola Telefonní modul).

## Robustní SLAM a navigace s fúzí senzorů (od 1.20.0)

Přepsané jádro SLAM (`SlamCore`) i autonomní jízdy (`NavCore`), obojí čistá Java, odladěné v simulaci domu 12 × 8 m se třemi
dveřmi 0,8 m, nábytkem a překážkami.

**SLAM – fúze LiDAR + gyroskop + kompas**
- **Gyroskop modulu** (rotace kolem osy gravitace, takže nezáleží na tom, jak je telefon upevněn) předpovídá otočení mezi skeny.
  Měřítko i znaménko gyra se **samo kalibrují** porovnáním s otočením ze SLAM; drift (bias) se odhaduje, když robot stojí.
- **Kompas** (IMU podvozku, jinak modulu) jen jemně drží dlouhodobý kurz. Odchylka od SLAM se průběžně učí a měření s rušením
  nad 15° (u kalibrovaného gyra) se zahodí, takže železo v podlaze ani motory mapu nestočí.
- **Párování skenu na pravděpodobnostní pole** (vzdálenostní transformace mapy, Gaussova shoda, bilineární interpolace):
  hrubé hledání kolem předpovědi a pak jemné doladění na 5 mm / 0,1°. Filtr odlehlých bodů skenu.
- **Ochrana mapy:** při rychlém otáčení (> 60°/s, rozmazaný sken) a při slabé shodě se do mapy nezapisuje.
- **Relokalizace:** po 5 špatných skenech hledá polohu v okolí ±1 m / ±45° a po nalezení naváže; v GUI je „Lokalizace: ztracená“.
- Webové GUI › SLAM: nové řádky **Fúze senzorů, Gyro / šum, Lokalizace**; pokročilé ovládání: gyroskop ano/ne, šum skenu σ,
  „nevkládat při otáčení nad“.

**Navigace – bez nárazu a průjezd dveřmi**
- Globální trasa (A* s nafouknutými překážkami a odstupem od stěn), každé 2 s přeplánování; cíl uzavřený v neznámu
  → jede na nejbližší dosažitelné místo.
- **Lokální plánovač DWA**: 7 × 13 kombinací rychlost/otáčení se simuluje 1,4 s dopředu proti **aktuálním bodům LiDARu**
  (a ToF podvozku a hlavy), kolize se počítá s rezervou; v úzkém místě (dveře) práh i rychlost klesnou, robot projede středem.
- **Hlídač** ještě jednou ověří zvolený povel na 0,6 s; když nic nevyhovuje: natočit se k cíli, jinak **zotavení**
  (couvnout, je-li vzadu volno, a otočit se); po 6 zotaveních bez postupu jiná hranice / konec.
- **Ztráta lokalizace = stát**, pak pomalu otáčet na místě, aby SLAM polohu našel; po 12 s konec.
- Rychlost a otáčení podvozku se **kalibrují za jízdy** (vCal, wCal) a ukládají.
- API navíc: `nav.clear` (nejmenší volno), `nav.recoveries`, `params.vCal/wCal/calib`; `slam.gyroScale/gyroBias/sigma/lost/relocs`.

**Ověření (simulace, ne skutečný robot):** dům se třemi průjezdy dveřmi, auto mapování a 3 cíle (i cíl uvnitř skříně),
gyro s opačným znaménkem a driftem 0,8°/s, kompas rušený ±35°, LiDAR se šumem 1 cm + 1 % a 3 % výpadků:
**0 nárazů**, nejmenší odstup od překážky ~0,28 m (poloměr 0,18), chyba polohy max 0,12 m (průměr 5 cm), kurz do 2°, 3/3 cíle,
zmapováno 88 z 96 m². Zátěžový test s trojnásobným šumem LiDARu (až 15 cm na 4 m) a 10 % výpadků: 0 nárazů, 3/3 cíle,
chyba polohy max 0,40 m (průměr 16 cm). Výchozí šum σ = 0,20 m vyšel z porovnání variant v simulaci (vážení bodů, adaptivní σ
a penalizace skoků dopadly hůř). Na skutečném robotu neověřeno: první jízdy pomalu, s rukou na STOP.

## Řízení otáčení PID s gyroskopem – bez přestřelení (od 1.21.0)

Původně se otáčení řídilo podle kurzu ze SLAM, který je zpožděný (sken 5 Hz + výpočet, ~0,2–0,3 s) a k tomu má podvozek
vlastní zpoždění (UDP, firmware, rozběh motorů). Robot proto točil dál, i když už byl na místě, a přestřeloval.
- **Kurz bez zpoždění:** kurz ze SLAM se posune o otočení naměřené gyroskopem od okamžiku skenu; poloha o ujetou dráhu.
- **Kaskádový PID:** vnější smyčka kurz → chtěná rychlost otáčení (P kurzu, brzdný profil √(2·a·e), takže robot dobrzdí přesně
  do cíle), vnitřní smyčka chtěná vs. skutečná rychlost z gyra: dopředná vazba + **P**, **I** (dorovná tření, baterii, zatížení),
  **D** (tlumení podle úhlového zrychlení z gyra). Řízení běží 25 Hz, plánování a DWA ~8 Hz.
- **Předpověď o zpoždění podvozku:** brzdí se podle kurzu, který robot bude mít za dobu zpoždění; DWA počítá směr k trase
  také z předpovězeného kurzu. Zpoždění se **samo měří** (od povelu do rozjezdu podle gyra) a při větším zpoždění se zesílení
  automaticky zmírní, aby regulace zůstala stabilní.
- **Tření:** práh povelu, pod kterým se podvozek neotočí, se učí (stojí-li robot na prahu, zvýší se; kmitá-li, sníží se).
  Když robot kolem cíle přesto kmitá, tolerance se postupně rozšíří a natočení skončí (nejpozději po 8 s).
- Bez gyroskopu nebo před jeho kalibrací (prvních pár otočení) se jede postaru, jen s předpovědí podle chtěného otáčení.
- Webové GUI › SLAM › Pokročilé ovládání › **Řízení otáčení (PID s gyroskopem)**: zapnout/vypnout, zpoždění, P kurzu, brzdění,
  P/I/D, práh tření, tolerance, tlačítko „výchozí“. V tabulce stavu řádek **Otáčení** (chtěná a skutečná rychlost, zbývá do cíle,
  přestřelení). API: `POST /api/nav?pid=1&lag=…&hKp=…&hAcc=…&rKp=…&rKi=…&rKd=…&minTurn=…&hTol=…`, `pidDefaults=1`.
- Průzkum: když jsou hranice dočasně nedosažitelné (robot stojí ve dveřích), zkouší to 8 s, místo aby mapování ukončil.

**Ověření (simulace):** model podvozku se zpožděním povelu 0,1–0,4 s, setrvačností motorů (τ 0,2 s), třením (pod 7 % povelu
se neotočí), šumem a driftem gyra a opačným znaménkem gyra. Natočení o 20–170°: dosavadní řízení přestřelilo o 6–14°,
PID **0°** (konečná odchylka do 3°, při zpoždění 0,4 s do 5°) za 2–6 s; nekalibrovaný robot o 60 % rychlejší než výchozí
odhad při zpoždění 0,25 s kmital, po kalibraci rychlosti (dělá se za jízdy) už ne.

## Nativní zoom podle rozlišení senzoru a přisvětlení (od 1.22.0)

- **Zoom výřezem senzoru** (Camera2: `CONTROL_ZOOM_RATIO` / `SCALER_CROP_REGION`, starý Android: zoom Camera1) se nastavuje
  jako poměr (1×, 2,5×, …). Modul spočítá **nativní (bezeztrátový) zoom** = do jakého poměru má výřez senzoru (aktivní pole,
  v poměru stran streamu) ještě aspoň tolik pixelů jako stream. Např. senzor 4000×3000 a stream 1280×720 → nativně až 3,1×;
  dál už se obraz jen zvětšuje. U Camera1 se rozlišení senzoru bere z největší fotky.
- **Webové GUI › Živě:** logaritmický posuvník zoomu, tlačítka **1×** a **◎ nativní N×**, kolečko myši nad videem,
  údaj „výřez 1600×900 z 4000×3000 px · ✓ bez ztráty / ⚠ jen zvětšuje“ (zoom nad nativním je oranžově).
- **Operátor:** **dva prsty na videu = zoom**, **dvojklepnutí = 1× ↔ nativní**, tlačítko **Zoom** (1×, nativní, 2×, 4×, 8×,
  širokoúhlá pod 1×); HUD ukazuje „ZOOM 2,0×“.
- **Přisvětlení zap/vyp:** webové GUI tlačítko 💡 (klávesa **L**), Operátor tlačítko **Světlo** (svítí-li, je oranžové „Světlo ●“).
  Když otevřená kamera vlastní LED nemá (přední kamera, samostatný čip), rozsvítí se **zadní LED telefonu** (Android 6+).
- API: `POST /api/camera?zoomRatio=2.5` nebo `zoomRatio=native`, `torch=1|0`; stav kamery má navíc `zoomMin, zoomMax,
  nativeZoom, sensorW, sensorH, cropW, cropH, torchVia`.
- Poznámka: některé telefony pro náhled čtou senzor s binningem (sloučené pixely); skutečně bezeztrátový zoom pak může být nižší
  než vypočtený. Fotka (📷) se vždy pořizuje v plném rozlišení.

## Mapa operátora: vrstvy budov, silnic, letecký provoz, Slunce a Měsíc; simulace 3D (od 1.23.0)

**Vrstvy mapy** (tlačítko **VRS** na mapě operátora, volby se pamatují):
- **3D modely budov** z OpenStreetMap (obrys + výška z `height` / `building:levels`, jinak odhad podle druhu stavby). Ve 3D
  zobrazení vytažené modely (stěny stínované podle světových stran, odvrácené stěny se nekreslí, střechy), ve 2D obrysy.
  Volba **„Budovy jen ve 3D zobrazení“** (výchozí zapnuto) je ve 2D skryje.
- **Silnice** z OSM (šířka podle druhu a počtu pruhů, barevně podle třídy, mosty nad terénem) – hodí se hlavně na leteckou mapu.
- Data se stahují z Overpass API po dlaždicích ~0,8 km kolem pohledu (nejbližší první) a ukládají se do telefonu,
  podruhé fungují i bez internetu. Zobrazují se od přiblížení 14,5.
- **Letecký provoz (ADS-B)** jako v kokpitech a PC aplikaci: stejné veřejné zdroje (adsb.lol, airplanes.live, adsb.fi, adsb.one),
  dotaz po 10 s, při chybě/429 přepnutí zdroje a delší odstup, poloha mezi dotazy se dopočítává. Letadla v okruhu 40 NM
  jako siluety natočené podle kurzu se jménem a výškou; ve 3D ve skutečné výšce se svislicí k zemi. **Nejbližší letadlo**
  (k robotovi, jinak k operátorovi) je zvýrazněné a v informacích je jeho volací znak, typ, vzdálenost, azimut, výška, rychlost,
  stoupání/klesání a zda se přibližuje; nízko (< 1 500 m) a blíž než 3 km = červeně „NÍZKO“.
- **Slunce a Měsíc:** azimut, výška nad obzorem, východ a západ, fáze Měsíce; ukazatel oblohy (kruh = obzor, střed = zenit,
  natočený s mapou) a ve 3D Slunce i Měsíc (s fází) na obloze ve skutečném směru.

**Hra** (Operátor › tlačítko **Hra 🎮** pod Simulací) – barevná hra nad enginem simulace (stejná fyzika aut, letadel, dronů):
- **Svět:** *Herní ostrov* (~1,3 km: náměstí se startem, městečko s domy a chodci, stadion, park skoků, Kopec, okružní silnice s provozem, pláž, moře)
  nebo *Moje okolí* (skutečná mapa, hra přidá rampy, bedny a stromy kolem startu). Volba v lobby.
- **Ničitelné prostředí:** auto porazí strom, lampu, plot, rozbije bedny a lavičky (z beden padají mince a nitro), sudy vybuchují.
  **Raketomet** dělá krátery a boří domy, **plamenomet** zapaluje (oheň se šíří na stromy a domy), **voda** hasí, **kuličky** se kutálejí z kopce,
  **bagr** kope a sype terén lžící (jámy, valy) a bourá stavby, **stavění** ramp, beden, bariér, stromů, domů a kruhů (na ostrově se ukládá; v pauze „Obnovit svět“).
- **Scénáře (hvězdy 1–3, rekordy):** Pískoviště · Útěk před policií · Policajt · Demolice · Obrana základny · Závody (kruhy, 2 kola) · Kurýr ·
  Kaskadér (skoky, otočky, combo) · Autofotbal · Na honěnou · Hasič · Záchranář (vrtulník) · Kuličky z kopce.
- **Stroje:** auto, policejní auto, hasičské auto (vodní dělo), bagr, motorka, kolo, chodec, dron, FPV, vrtulník, stíhačka, letadlo, RC auto, robot – výběr s obrázky.
- **Ovládání:** páčka vlevo (auto: plyn/brzda + volant), létající stroje dvě páčky; vpravo velká tlačítka AKCE (nástroj), NITRO, 🔧 nástroj, 🧱 co stavět, 🎥 kamera, ↺ obnovit; ⏸ pauza.
- **S kamarády** (👥, stejná Wi-Fi, stejný kód místnosti a svět): kdo spustí scénář první, je hostitel. Společně: demolice, autofotbal (míč počítá hostitel),
  na honěnou, závody, útěk před policií a obrana základny (jako v simulaci). Bez kamarádů hrají počítačoví soupeři.
- Omezení: ostatní hráči nevidí ničení prostředí, oheň ani stavby (každý telefon má svůj svět); sdílí se stroje, srážky, míč, honěná, policie a nálet.

**Simulace 3D** (samostatný panel: Operátor › tlačítko **Simulace** nebo Menu, i z úvodní obrazovky aplikace):
- Svět: letecká nebo OSM mapa na výškovém terénu, 3D budovy a silnice z OSM, Slunce a Měsíc podle skutečného času
  (stínování terénu, budov i vozidel a stín vozidla podle Slunce), skutečná letadla v okolí. Start = střed mapy operátora.
- Režimy: **volná kamera** (let nad mapou, ▲▼ výška, tažení prstem rozhled), **dron** (ovládání režim 2: levá páčka stoupání
  a otáčení, pravá náklon dopředu/do stran; omezení náklonu 25°, ~15 m/s), **robot na podvozku** (diferenciální, 1 m/s, otáčení
  na místě), **RC auto 1:10** (do ~65 km/h, smyk při překročení přilnavosti), **auto** (do ~180 km/h), **letadlo** (plyn,
  výškovka, křidélka, směrovka; přetažení pod ~94 km/h, vzlet od 108 km/h, přistání s kontrolou rychlosti klesání a náklonu).
- Terén pod vozidly (sklon a náklon podle svahu), srážky s budovami (pozemní vozidla zastaví, dron/letadlo havaruje
  a po 2 s se obnoví na zemi).
- Pohledy (tlačítko **Kamera**): **3. osoba** (kamera plynule za vozidlem), **kokpit / FPV** (s náklonem, u letadla
  vidíš křídla), **obíhání** (tažením kolem vozidla, dva prsty = vzdálenost).
- Tlačítka: Režim, Kamera, Reset (na zemi / ve vzduchu), Vrstvy (letecká mapa, silnice, budovy, terén, letecký provoz), Zpět.
- Mapové mezipaměti (dlaždice, výšková data, OSM, ADS-B) sdílí simulace s mapou operátora, takže co se jednou načte, je hned v obou.
- Ověřeno: překlad, rozbor dat OSM a ADS-B a uložení/načtení dlaždic OSM v testu na PC; samotná simulace a kreslení
  na telefonu zatím vyzkoušené nejsou (výkon závisí na telefonu – na slabším vypni silnice nebo budovy).

## Silnice jako osa na terénu, sledování letadel, kamery operátora a modulu, autopilot (od 1.24.0)

**Mapa operátora**
- **Silnice** jsou tenká osa jako v navigaci (šířka podle třídy 1–3 dp); ve 3D leží na terénu (body po 15 m s výškami
  z mezipaměti). Při oddálení se kreslí jen hlavní silnice.
- Tlačítko **INF** skryje/ukáže informační texty na mapě (zůstane režim a sledované letadlo).
- **Letadla:** z radaru ADS-B se počítá průběžná **filtrovaná trajektorie** (alfa-beta filtr polohy a rychlosti s odhadem
  zatáčení, výška se stoupáním); mezi měřeními (10 s) se poloha plynule předpovídá po oblouku. Stopa (až 20 min),
  ve 3D **3D model letadla** natočený podle kurzu, stoupání a náklonu v zatáčce. **Klepnutí na letadlo = sledování**
  (tlačítko sledování ukáže „LET“, mapa jde s letadlem, ve 3D kamera obíhá kolem něj v jeho výšce). Další klepnutí nebo tlačítko
  sledování ho zruší. Test filtru: letadlo 830 km/h v zatáčce 1,5°/s, šum polohy 150 m → chyba předpovědi průměrně ~200 m.
- Optimalizace: výšky terénu pro dlaždice se počítají jednou a drží v paměti (místo tisíců dotazů za snímek), výška terénu
  pod budovami a pod silnicemi se ukládá, kreslí se nejvýš 900 nejbližších budov.

**Simulace**
- **Letadlo startuje za letu** (300 m nad terénem, 180 km/h) **směrem k nejbližšímu skutečnému letadlu**; když data ADS-B
  přijdou později, autopilot ho k němu nasměruje. Start na zemi je v Resetu.
- **Páka výkonu** (vlevo vedle páčky, drží polohu), **AP** = autopilot (drží kurz a výšku, pravou páčkou se mění cílový kurz
  a výška, s ochranou proti přetažení), **A/T** = automatický plyn (drží rychlost, páka se hýbe sama; pohyb pákou ho vypne).
- **Auto a RC auto** se postaví na nejbližší silnici (do 600 m), natočené po směru silnice, auto do pravého pruhu.
- **Pohledy** (Kamera): 3. osoba, kokpit, obíhání, **pozorovatel 10 m nad zemí** v místě vozidla/kamery dívající se na skutečné
  letadlo, **za skutečným letadlem** (3. osoba v jeho aktuální poloze), **kamera operátora** (GPS a natočení tohoto telefonu,
  zadní kamera), **kamera vzdáleného modulu** (poloha z GPS modulu, kurz/sklon/náklon z jeho IMU a natočení hlavy
  z `/api/status` jeho web serveru; vlevo nahoře pro porovnání skutečný obraz z kamery modulu). „Vybrat skutečné letadlo…“.
- Skutečný robot (modul) je v simulaci vidět jako model na své GPS poloze.
- Simulace spuštěná z Operátora zná adresu modulu; z úvodní obrazovky aplikace kamera modulu není k dispozici.

## 3D modely podle skutečných vzorů (od 1.25.0)

Modely jsou složené z konvexních dílů (válce a kužele, zužující se kvádry, křídla se šípem a vzepětím, ocasní plochy, vzpěry)
se stínováním podle Slunce; odvrácené stěny se nekreslí, ostatní od nejvzdálenější.
- **Letadlo z radaru: Airbus A320** – válcový trup, nos s okny kokpitu, zvednutá záď, křídla se šípem 25° a sharklety,
  motory CFM56 na pylonech, ocasní plochy; v dálce zjednodušená verze. Vidět v mapě operátora (3D) i v simulaci.
- **Letadlo v simulaci: Cessna 172** – horní křídlo se vzpěrami, kryt motoru, kužel a kotouč vrtule, okna, ocas, pevný podvozek.
- **Dron:** kvadrokoptéra typu DJI Mavic (ramena, motory, vrtule, nohy, gimbal s kamerou, LED).
- **Robot MAROS:** podvozek 4×4 s koly, LiDAR, stožár s telefonem, světla.
- **RC auto 1:10:** cestovní karoserie, kabina, zadní spoiler, široká kola s disky, světla.
- **Auto:** liftback ~4,7 m (typ Škoda Octavia) – kapota, kabina se skly, kola s disky, světla, maska, zrcátka, SPZ.
- **Pohled z kokpitu:** auto – řidič vlevo, palubní deska, volant, A-sloupky, zpětné zrcátko, kapota; letadlo – pilot vlevo,
  přístrojová deska, sloupky, knipl, vrtule a křídla; skla se zevnitř nekreslí. Dron/RC/robot – kamera FPV vpředu.
- Ověřeno vykreslením modelů na PC (stejný kód kreslení) z několika úhlů a z kokpitu.

## Kamerové simulace jako samostatné režimy (od 1.26.0)

Pohledy, které nesouvisí s řízeným vozidlem, jsou samostatné **režimy simulace** (Režim): vozidlo zůstane stát, páčky se skryjí.
- **Pozorovatel 10 m → skutečné letadlo** – stojíš 10 m nad zemí v místě, kde bylo vozidlo / volná kamera, a díváš se na letadlo.
- **Za skutečným letadlem (3. osoba)** – kamera letí za letadlem podle jeho filtrované trajektorie.
- **Z letadla na modul / operátora** – kamera nad a za letadlem, pohled přes letadlo směrem na aktuální polohu modulu
  (GPS z jeho web serveru) nebo operátora (GPS tohoto telefonu); tlačítka **Další letadlo**, **Letadlo…** (seznam podle
  vzdálenosti k cíli) a **Cíl: modul / operátor**. Nad modulem a operátorem je vidět maják se vzdáleností a spojnice z letadla k cíli.
- **Telefon operátora (GPS + IMU)** – kamera jde s tímto telefonem: poloha z GPS, směr, sklon a náklon zadní kamery z IMU.
- **Kamera vzdáleného modulu** – poloha z GPS modulu, kurz/sklon/náklon z jeho IMU a natočení hlavy; vlevo nahoře skutečný obraz.
Pohledy vozidel (Kamera) jsou: 3. osoba, kokpit / FPV, obíhání.

## Názvy ulic a silnic (od 1.27.0)

U silnic a ulic se zobrazují **názvy** z OpenStreetMap (`name`, jinak číslo silnice `ref`) – v mapě operátora (2D i 3D)
i v simulaci. Popisek leží podél nejdelšího viditelného úseku, je vždy čitelný (ne vzhůru nohama), stejný název se opakuje
nejvýš jednou na ~180 px a hlavní silnice mají přednost (nejvýš 45 popisků najednou). Data OSM uložená starší verzí se kvůli
názvům jednou stáhnou znovu.

## Oprava pádu simulace, nastavení před spuštěním, zvuk (od 1.28.0)

- **Oprava:** simulace padala po spuštění, když byl naposledy zvolený kamerový režim (pozorovatel, za letadlem, z letadla,
  telefon, kamera modulu) – kreslení stínu sahalo na rozměr vozidla, které v těchto režimech není. Ověřeno spuštěním všech
  11 režimů × 3 pohledů po 200 snímcích na PC (kreslicí a fyzikální kód simulace s náhradními třídami Androidu).
  Chyba v jednom snímku už aplikaci neshodí (vypíše se na obrazovku) a případný pád se uloží a ukáže v nastavení při dalším spuštění
  (klepnutím se zkopíruje).
- **Panel nastavení před spuštěním:** režim, pohled vozidla, start (výchozí / ve vzduchu / letadlo na zemi), místo startu
  (střed mapy operátora nebo GPS telefonu), cíl pohledu z letadla, vrstvy, **detail a výkon** (úsporný 20 snímků/s s menším
  dohledem pro starší telefony, střední 30, vysoký 60), zvuk a hlasitost; pak ▶ Spustit simulaci.
- **Zvuk** syntetizovaný v reálném čase (stereo):
  - auto: čtyřválec, otáčky z automatické převodovky (6 stupňů, řazení podle plynu), zatížení podle plynu, pneumatiky, pískání ve smyku;
  - RC auto a robot: elektromotor (hvízdání roste s rychlostí, PWM), robot tichý;
  - dron: čtyři rotory s mírně odlišnými otáčkami podle tahu, při přistání vypne motory;
  - letadlo: pístový motor (600–2 700 ot/min podle páky výkonu) a vrtule, vítr podle rychlosti, varování před přetažením;
  - nejbližší skutečné letadlo z radaru (do 15 km): hukot proudových motorů;
  - náraz / havárie;
  - **poloha kamery vůči zdroji:** hlasitost podle vzdálenosti, vzdálenost ubírá výšky, stereo podle směru, Doppler při přibližování
    a vzdalování, v kokpitu tlumený motor. Tlačítko **Zvuk** v simulaci zapíná/vypíná.

## Oprava pádu při čištění mezipaměti mapy (1.28.1)

Simulace (a stejně tak mapa operátora) mohla spadnout chybou „Comparison method violates its general contract“ při mazání
nejdéle nepoužitých dlaždic, když mezipaměť přesáhla 500 MB: dlaždice se řadily podle času posledního použití, který se během
řazení měnil (právě čtené dlaždice). Časy se teď nejdřív zachytí a řadí se podle nich, čištění běží vždy jen jedno a jeho
chyba aplikaci neshodí. Stejně opraveno úložiště dlaždic v modulu, výpis souborů podle data a řazení letadel v simulaci.

## Chytrý panel nastavení simulace a lepší 3D grafika (od 1.29.0)

**Panel nastavení před startem** (na šířku, vlevo režimy, vpravo jen volby vybraného režimu):
- Aplikace zjistí, co je k dispozici: připojení k internetu, připojený modul, GPS, senzor orientace a výkon telefonu
  (jádra, paměť, verze Androidu). Nedostupné režimy jsou zašedlé s důvodem (např. „spusť z Operátora“, „zapni GPS“,
  „letadla potřebují internet“), offline se vypne letecký provoz.
- Ke každému režimu krátký popis a jen jeho volby: pohled jen u vozidel, start jen u dronu a letadla, místo startu
  (moje GPS jen když je GPS zapnutá), cíl jen u pohledu z letadla, letecký provoz povinný u kamerových režimů.
- **Detail a výkon: Automaticky** podle telefonu (doporučená úroveň se ukáže), nebo ručně úsporný / střední / vysoký.

**Grafika**
- **Hloubkový buffer terénu** (hrubá mřížka 8 px): budovy, silnice, názvy ulic, letadla a majáky za kopcem se už nekreslí
  přes terén.
- **Terén se kreslí od vzdálenější strany dlaždice ke kameře**, takže svah nezakryje to, co je před ním.
- **Ořez přední rovinou kamery** u terénu, budov a silnic: žádné díry v zemi pod nízkou kamerou (robot, auto) a budovy
  těsně u kamery už nemizí (dřív zmizela celá budova, když jeden roh byl za kamerou).
- Rychlé vyřazení budov mimo obrazovku a za kopcem; počet budov a dohled podle úrovně detailu.
- Ověřeno vykreslením scén na PC (stejný kód): hřeben 40 m mezi kamerou a budovami, nízká kamera dívající se dolů,
  pohled z kokpitu; všech 11 režimů × 3 pohledy bez chyby.

## Opravy a optimalizace (1.29.1)

- **Mapa operátora 3D:** stejný hloubkový buffer terénu jako v simulaci – budovy, silnice a letadla za kopcem se nekreslí
  přes terén; trojúhelníky terénu od vzdálenější strany ke kameře.
- **Simulace:** texty HUD se skládají jen 4× za sekundu (méně práce a paměti každý snímek), srážky s budovami hledají
  budovy v okolí jednou za snímek (dřív v každém kroku fyziky), senzor natočení a GPS běží jen v režimech, které je
  potřebují (šetří baterii), páka výkonu se nepřekresluje, když není vidět, zachytávání pádů se nastaví jen jednou.
- Ověřeno na PC: všech 11 režimů × 3 pohledy bez chyby; výpočet snímku bez kreslení 0,7–1,4 ms.

## Dlaždice při oddálení a pohled nahoru (1.29.2)

- **Oddálení mapy:** dlaždice se už nevolí zbytečně jemné (dřív se při nejmenším zoomu kreslily v polovičním rozlišení
  a jejich počet přesáhl paměť, takže část mapy zmizela). Když se dlaždic na obrazovce vejde víc než paměť, mapa
  plynule přejde na hrubší úroveň místo vynechání. Chybějící dlaždice se hned po oddálení zobrazí z jemnějších
  dlaždic v paměti a rozpracované složené dlaždice mají podklad z okolních úrovní místo tmavých čtverců.
- **3D mapa – náklon nahoru:** tahem prstem (nebo tlačítkem náklonu) lze kameru naklonit až 10° nad horizont.
  Do 78° kamera obíhá kolem středu jako dřív, dál zůstává nízko nad terénem a už jen zvedá pohled k obloze
  (slunce, měsíc, letadla).

## Oddálené dlaždice v telefonu, větší paměť (1.29.3)

- **Oddálené (složené) dlaždice se ukládají do telefonu** (`tiles/ov`, JPEG ~20 kB). Jakmile se jednou poskládají
  celé, příští oddálení je načte rovnou z úložiště na pozadí – i offline, bez skládání z 16 dlaždic.
- **Rozpracovaná dlaždice se nekreslí s tmavými dírami:** dokud není hotová, kreslí se místo ní jemnější dlaždice
  z paměti nebo výřez z hrubší; teprve když nic není, rozpracovaná.
- **Větší paměť:** aplikace žádá velkou haldu (`largeHeap`), dlaždic v RAM je až 1200 (polovina paměti aplikace,
  dřív třetina a nejvýš 700). Offline úložiště dlaždic až 4 GB (nejvýš polovina volného místa, dřív pevně 500 MB).
  Fronta stahování drží požadavky 4 s (dřív 2 s), 5 vláken.

## Finalizace (1.29.4)

- 3D mapa při pohledu nahoru nekreslí ani nestahuje dlaždice, které leží celé za kamerou.
- Simulace: poloha operátora (GPS, 1 s) běží ve všech režimech kvůli značce operátora a cíli; senzor natočení
  jen v režimu kamera operátora.
- Kontrola: překlad pro API 10, test simulace na PC (11 režimů × 3 pohledy bez chyby), 477 testů PC aplikace.
  Na skutečném telefonu neověřeno.

## Velké oddálení mapy (1.30.0)

- Mapu operátora (2D i 3D) jde oddálit až na zoom 4 (celá Evropa); dřív jen o 2 úrovně pod nejvyšší rozlišení.
- Do 2 úrovní oddálení se dlaždice dál skládají z nejvyššího rozlišení (a ukládají do telefonu); při větším
  oddálení se stahují přímo hrubé dlaždice dané úrovně a také se ukládají do offline úložiště.
  Ortofoto ČÚZK hrubé úrovně nemá, tam se při velkém oddálení použije Esri.
- Při velkém oddálení se nekreslí 3D terén (pod zoomem 14 je plochý) ani budovy a silnice a nepřednačítají se
  detailní dlaždice ve směru jízdy.

## Kalmanův filtr polohy GPS (1.31.0)

Nová třída `GeoKalman` – filtr polohy s fúzí senzorů, stejný pro modul i telefon operátora.

- **Stav:** poloha a rychlost (východ/sever) v místní rovině, výška a stoupání zvlášť.
- **Váhy měření:** přesnost fixu, počet použitých satelitů (pod 4 trojnásobná nejistota), zdroj (GPS / síť),
  náhlé zhoršení přesnosti; po výpadku signálu jsou první 2 fixy brané jako nedůvěryhodné.
- **Doppler:** rychlost a kurz z GPS (přesnější než rozdíl poloh); hlásí-li přijímač ~0 m/s, bod se nehýbe.
- **Klid z IMU:** akcelerometr bez chvění a gyro bez otáčení = nulová rychlost a poloha se jen zpřesňuje
  průměrováním. Odstraní „bloudění“ stojícího robota/operátora.
- **Odskoky:** hradlo podle Mahalanobisovy vzdálenosti zahodí odrazy a skoky; když nová poloha drží
  konzistentně 4 fixy (v klidu 6), filtr se na ni přesune (skutečný přesun, např. převezení).
- **Ztráta satelitů:** odhad pokračuje s tlumenou rychlostí (zastaví se během ~3–6 s), nic neujíždí; nejistota roste.
- **Plynulost:** mapa operátora kreslí polohu robota i operátora předpovězenou na každý snímek (20–25 Hz),
  rozdíly po novém fixu dorovná během ~0,25 s.

Zapojení: modul filtruje svou GPS (`/api/status` → `gps` je filtrovaná, navíc `ve`, `vn`, `kf`, `kfInfo`
a `raw` = surový fix); trasa robota, kotva SLAM, simulace a web GUI tak dostávají filtrovanou polohu.
Operátor filtruje GPS telefonu a filtrovanou polohu posílá i modulům. Web GUI ukazuje řádek „Filtr polohy“,
mapa operátora stav filtru robota i operátora.

PC simulace (GPS šum 3 m + pomalé bloudění 2–4 m): chůze RMS 4,8 → 2,4 m, stání s IMU rozptyl 24×22 → 5×4 m,
odrazy 50 m zahozeny (RMS 8,4 → 2,3 m), málo satelitů 12 → 2,6 m, převezení o 360 m přijato po 4 fixech.
Na skutečném telefonu neověřeno.

## Názvy obcí, plánování tras, navigace a adresy (1.32.0)

**Názvy měst a obcí** (vrstva „Názvy měst a obcí“, výchozí zapnuto): z OpenStreetMap (uzly `place=*`), uložené
v telefonu (`files/places`), takže fungují i offline. Města od zoomu ~5, obce od 11,5, části obcí a osady zblízka;
větší místa mají přednost, popisky se nepřekrývají, ve 3D se nekreslí za kopcem.

**Plánování trasy** – tlačítko **TRS** (vpravo pod tlačítky mapy):
- klepnutím na mapu přidáš bod, bod jde přetáhnout, klepnutím na bod: výška, smazat, adresa, vložit bod před;
- lišta dole: **VZDUCH/SILNICE**, profil **AUTO/KOLO/PĚŠKY** (silnice) nebo **VÝŠKA** (výška nad terénem a rychlost letu),
  ZPĚT, SMAZAT, **NAVIG**, **SIM**, **MODUL**, HOTOVO;
- po silnici: OSRM (FOSSGIS – auto, kolo, pěšky); bez internetu náhradní výpočet A* po silnicích a cestách,
  které už jsou v telefonu (vrstva Silnice; bez jednosměrek);
- vzduchem: přímo mezi body, výška nad terénem v každém bodě, ve 3D čára ve výšce se sloupky a stínem na zemi;
- trasa se ukládá (`files/route.json`) a po spuštění se načte.

**Adresy** – tlačítko **ADR**: hledání adresy nebo místa (Nominatim / OpenStreetMap, přednostně v okolí);
výsledek: trasa sem po silnici, let sem vzduchem, přidat do trasy. **Dlouhé podržení na mapě**: adresa místa,
trasa sem, let sem, přidat jako bod.

**Navigace** (NAVIG → já nebo robot/dron): panel s šipkou manévru, vzdálenost, pokyn, zbývá, čas a příjezd;
hlasové pokyny česky (pokud je v telefonu čeština pro převod textu na řeč), mimo trasu po 4 s → nová trasa
z aktuální polohy přes zbývající body; projetá část šedě.

**Simulace po trase** (SIM): simulace dostane trasu, nabídne vozidlo podle druhu trasy (auto / RC / robot / dron /
letadlo) a **autopilot po trase** – vozidlo jede/letí samo od startu (páčky ho přeruší, po 3 s pokračuje,
tlačítko „Trasa AP“). Autopilot používá stejné sledování trasy (`RouteFollower`, pure pursuit) jako navigace.

**Do modulu** (MODUL): `POST /api/route` uloží trasu v modulu (`GET /api/route` ji vrátí) – příprava pro řízení
podvozku podle GPS a mise letového kontroléru; samotné řízení podvozku/FC z trasy zatím není.

Ověřeno na PC: dekódování a pokyny OSRM, JSON, sledování trasy (šum GPS, mimo trasu, cíl), náhradní A* na mřížce
ulic; autopilot v simulaci dojel do cíle ve všech vozidlech (robot 98 m s odchylkou 0,5 m, RC 350 m / 1,3 m,
auto 1,3 km / 2,4 m, dron 0,7 km / 2,3 m a výška ±0,4 m, letadlo 8 km). Živé služby (OSRM, Nominatim, Overpass)
a telefon neověřeny.

## Diagnostika GPS, IMU a RTK (1.33.0)

Operátor: tlačítko **GPS/RTK** (nebo Menu › GPS, IMU a RTK – diagnostika). Sleduje tento telefon, aktuální modul
a další moduly / drony nalezené v síti; data se obnovují každou sekundu.

- **Přehled** – pro každý zdroj: typ fixu (bez fixu / GPS / DGPS / RTK FLOAT / RTK FIX), satelity použité/viditelné,
  přesnost, HDOP, stáří korekcí a ID základny, **graf driftu** (rozptyl polohy za 10 min kolem průměru, kroužky v m/cm,
  CEP50, CEP95, maximum, posun za minutu; u modulu i filtrovaná stopa), satelity po systémech a průběh počtu
  satelitů a přesnosti za 5 min.
- **Satelity** – tabulka systém × pásmo (L1/E1/B1, L2/G2, L5/E5a/B2a, E5b/B2, E6/B3/L6): použité/viditelné a průměrné
  C/N0; mapa oblohy (elevace, azimut, plné = použité); sloupce síly signálu každého satelitu. Zdroje: Android
  GnssStatus (7+, pásma podle frekvence nosné od Androidu 8), starší GpsStatus (jen L1), NMEA GSV/GSA/GGA
  (externí přijímače, signal ID NMEA 4.10).
- **Horizonty** – umělý horizont (náklon, klopení, stupnice, kompas) pro telefon operátora, IMU modulu, hlavu a
  podvozek (jen kurz) každého modulu.
- **RTK** – stav RTK všech zdrojů; **korekce**: NTRIP klient (caster, bod ze seznamu nejbližší první, jméno/heslo,
  GGA každých 10 s pro VRS) nebo přímé TCP ze základny (ESP32 jako most UART↔TCP); dekodér RTCM 3 (CRC24Q) – zprávy
  a jejich četnost, poloha a ID základny (1005/1006), vzdálenost k telefonu a modulům, satelity a pásma základny (MSM);
  **přeposílání korekcí do roveru** (UDP/TCP, např. ESP32 + LC29H(EA) na dronu); **řízení základny LC29H(BS)** přes
  TCP: survey-in (doba, přesnost), pevná poloha (z výsledku survey-in, z RTCM 1005 nebo ručně – převod na ECEF),
  stav, verze, uložení do NVM, restart, MSM7, efemeridy, vlastní příkaz (kontrolní součet se doplní) a záznam odpovědí.
  RTK spojení běží i po zavření panelu.

Modul: `GET /api/gnss` = satelity po systémech a pásmech, kvalita fixu (GGA), HDOP, stáří korekcí, ID základny;
`/api/status` → `gps` má navíc `q`, `hdop`, `age`. Kalmanův filtr polohy nechává RTK přesnost (přesnost fixu pod
0,5 m se nezaokrouhluje na 1,5 m) a hlásí přesnost odhadu bez přirážky mezi fixy.

Ověřeno na PC: kontrolní součty příkazů Quectel, dekódování RTCM 1005 a MSM (po kouscích, chyba CRC), PQTMSVINSTATUS,
NMEA GSV se signal ID / GSA / GGA (RTK fix), NTRIP proti testovacímu casteru (seznam bodů, přihlášení, špatné heslo,
GGA, přeposílání UDP), RTK fix 2 cm přes Kalmanův filtr (chyba 2,2 cm), vykreslení všech panelů na šířku i na výšku.
Na telefonu a se skutečnou základnou neověřeno.

## A-GNSS a uzly GNSS na ESP32 (1.34.0)

ESP32 s GPS (Sensor Hub, LiDAR Bridge, RTK základna, dron – firmware `gnss_node.h`) posílají stav přijímačů na UDP 4216.
Operátor je přijímá přímo (multicast zámek Wi-Fi) i přes modul; každý přijímač je v panelu **GPS/RTK** samostatný zdroj
(přehled s driftem, satelity podle systému a pásma, horizont z IMU uzlu, RTK).

Nová záložka **A-GNSS**: tabulka tvých modulů (M8N, M8P, M9N, M10, LC29H EA/BS) se službou výrobce a tím, co jde zdarma;
automatika v modulu (zap/vyp, zdroj polohy automaticky / modul / operátor / ručně, AssistNow Autonomous); karta každého
přijímače: čip, fix, TTFF po zapnutí a naměřené, počet asistencí, ACK, poslední akce a odpověď; tlačítka ČAS + POLOHA,
AUTONOMOUS ZAP/VYP (u-blox), STUDENÝ START, STUDENÝ + A-GNSS, ZAPNOUT GSV, PŘÍKAZ.

Modul: `GnssNodes` (příjem 4216, automatika, příkazy na 4217), `GnssAid` (UBX-MGA-INI čas/poloha, CFG-NAVX5 / CFG-VALSET
Autonomous, CFG-RST, `$PAIR590/600/004–006/062`), API `/api/gnss/nodes`, `/api/gnss/agnss`, `/api/gnss/cmd`, nastavení
v `files/agnss.json`. Automatika: přijímač bez fixu dostane čas + polohu 2 s po objevení, pak nejvýš 1× za minutu, po
restartu uzlu hned. AssistNow Online/Offline a Quectel EPO nejsou (potřebují token / přístup od výrobce).

RTK: základna z uzlu (stav RTCM, režim, poloha, odpovědi) a příkazy základny přes Wi-Fi, když není TCP most.
Popis protokolu: `firmware/MAROS-VESC-Cockpit/GNSS-UZEL-AGNSS-CZ.md`.

Ověřeno na PC: zprávy UBX/PAIR (kontrolní součty, pole), paket MGC1 přijatý parserem uzlu (C++), automatika modulu,
vykreslení panelů. Na telefonu a se skutečnými přijímači neověřeno.

## Veřejná doprava IDS JMK a Nastavení (1.35.0)

**Živé polohy** tramvají, trolejbusů, autobusů MHD, regionálních autobusů a vlaků IDS JMK: veřejný proud KORDIS JMK
z otevřených dat Brna (data.brno.cz, licence CC BY, zdroj KORDIS JMK), WebSocket ArcGIS StreamServer. Telefon se
přihlásí jen k oblasti kolem sebe (obdélník 1,5× okruh; když ho server nevezme, bere celý kraj a filtruje sám).
Vůz přijde asi po 10–30 s; mezi tím se poloha dopočítává z rychlosti a po nové zprávě k ní plynule dojede.

- **Mapa:** značka s číslem linky v barvě druhu (tramvaj červeně, trolejbus zeleně, autobus MHD modře, regionální
  oranžově, vlak fialově), šipka směru, zpoždění při přiblížení, klepnutí = popis (druh, linka, nízkopodlažní).
  Ve 3D modely vozů (tramvaj 3 články 31 m, trolejbus se sběrači, autobus 12 m, vlaková jednotka 2 × 26 m).
- **Křížení trasy:** vůz, jehož dráha na příští minutu projde do 15 m od naplánované trasy, je orámovaný a pulzuje;
  v informacích „POZOR tramvaj 4 kříží trasu za 20 s“, při navigaci hlasem.
- **Koleje** (železnice, tramvaj) z OSM: nová vrstva; dřív uložené oblasti mapy se dostahují na pozadí (šetrně).
- **Simulované vozy** (mapa i 3D simulace): tramvaje po tramvajových kolejích, vlaky po železnici, autobusy
  a trolejbusy po hlavních silnicích v okolí 2 km, přednostně na tratích, které kříží trasu; jezdí tam a zpět se
  zastávkami. V simulaci autopilot na trase (robot, RC auto, auto) dává přednost a srážka se ohlásí.
- **Nastavení** (tlačítko vlevo nebo Menu): doprava (živě, druhy, okruh 1–30 km, varování, koleje, zdroj proudu
  včetně vlastní adresy), simulované vozy (mapa, simulace, počet), vrstvy mapy. Vrstvy jdou dál i přes VRS v mapě.

Ověřeno na PC: příjem a rozbor zpráv proudu (atributy i geometrie, neaktivní vozy), dopočet polohy a směru,
plynulý přechod, filtr okruhu a druhů, křížení trasy (čas a místo), simulované vozy (výběr tratí přes trasu, spojení
úseků OSM, pohyb, zastávky), WebSocket klient proti testovacímu serveru (handshake, maska, ping/pong, fragmenty,
delší zprávy), filtr oblasti (platný JSON), 3D modely. **Neověřeno:** spojení se skutečným serverem gis.brno.cz
(z vývojového prostředí nedostupný; adresa a pole podle veřejné dokumentace a otevřeného projektu), TLS na starých
Androidech, vzhled mapy na telefonu.

## Nemovitosti – 3D modely a interiér (1.36.0)

Operátor: tlačítko **Domy** (nebo Menu › Nemovitosti). **Přidat** vybere soubor v telefonu (nebo stáhne z adresy URL):

- **IFC** (IFC2x3 / IFC4, např. z ArchiCADu, Revitu, IfcOpenShell): patra (IfcBuildingStorey), místnosti (IfcSpace – číslo,
  název, plocha z vlastností), dveře (v navigaci průchozí), okna (průhledná), střecha, schodiště, barvy ze stylů, adresa
  a název budovy. Geometrie: vytažené profily (polygon, obdélník, kruh), sítě trojúhelníků a polygonů, B-rep, mapované prvky.
- **GLB / glTF 2.0** (bez komprese Draco/meshopt), **OBJ** (sám, nebo v **ZIPu** s .mtl a texturami – barva z textury
  v těžišti plochy), **STL**. Patra se u nich odhadnou z vodorovných podlah, místnosti nejsou.
- Jednotky se odhadnou podle velikosti (m / cm / mm), IFC je bere ze souboru.

**Umístění:** podle adresy (Nominatim, z IFC předvyplněná), na moji polohu, **zarovnání na budovu z OSM** (posun a natočení
podle nejmenšího opsaného obdélníku; dům otočený o 180° se opraví tlačítkem), ruční natočení, posun po 1 m / 20 cm, výška
nad terénem. V mapě operátora se model kreslí místo budovy z OSM (2D shora, ve 3D celý), klepnutí otevře interiér.

**Interiér:** **2,5D** (rovnoběžné promítání, stěny zaříznuté ve výšce 1,3 m nad podlahou – půdorys s tmavou hranou řezu)
a **3D** (perspektiva, řez pod stropem patra), přepínání pater a celý dům, místnosti barevně s názvem a plochou, body zájmu
(zařízení, čidlo, kamera, světlo, zásuvka, nabíječka robota, Foxtrot…), seznam místností a bodů, posun, přiblížení a otáčení
dvěma prsty. **Roboti a drony** z připojených modulů: přednostně poloha ze SLAM modulu (po navázání: klepni, kde robot stojí,
a zvol, kam se dívá), jinak GPS. **Navigace:** klepnutí na místo / bod › Navigovat robota sem – náhled cesty po patře (A* na mřížce
10 cm se stěnami a odsazením 25 cm) a cíl do navigátoru modulu (`/api/nav?goto=` v souřadnicích SLAM). STOP zastaví.

**Simulace:** model místo budovy z OSM, ve vozidle uvnitř řez nad jeho patrem, podlahy pater (robot, auto, dron přistane na
patře), stěny a stropy jako překážky (dron projde jen schodištěm).

Ověřeno na PC: načtení přiloženého IFC rodinného domu (4 patra, 24 místností, dveře, schodiště, střecha), GLB a OBJ s MTL
a texturou v ZIPu (stejný tvar a rozměry), zjednodušení, mezipaměť, mřížka překážek a cesta mezi místnostmi, zarovnání na
obrys (natočení na 180°), vykreslení 2,5D a 3D. **Neověřeno na telefonu:** výkon kreslení na starých telefonech, výběr souborů
v různých správcích souborů, navázání SLAM se skutečným robotem.

## Data a mapové podklady, jednotný vzhled (1.37.0)

Operátor: tlačítko **Data** (nebo Menu › Data a mapové podklady).

- **Úložiště:** skládaný pruh obsazení podle druhu dat a volného místa, legenda s velikostmi.
- **Druhy dat** (každý s velikostí, počtem souborů, rozsahem dat a tlačítkem Smazat): mapa OpenStreetMap, letecká Esri,
  ortofoto ČÚZK (u dlaždic i sloupcový graf počtu po úrovních přiblížení), přehledové dlaždice, výškový terén, budovy/silnice/
  koleje, názvy obcí, modely nemovitostí (s varováním – nedají se stáhnout znovu), trasy a nastavení (jen přehled).
- **Mez pro dlaždice:** automaticky (polovina volného místa, nejvýš 4 GB) nebo pevně po 250 MB až 10 GB; **Smazat dlaždice
  starší 90 dní**.
- **Oblasti pro offline:** stáhnout okolí středu mapy (okruh 0,5–10 km) – mapa OSM, letecké snímky (ČÚZK v ČR, jinde Esri),
  terén, budovy a silnice – s odhadem počtu a velikosti (co už je v telefonu, se přeskočí); dlaždice v oblasti automatické mazání
  vynechá; oblast jde doplnit / obnovit nebo odebrat; stahování běží dál i po zavření panelu (průběh v panelu).

Vzhled: zaoblená tlačítka s jemným okrajem a stisknutým stavem v levém sloupci operátora (STOP červeně, světlo oranžově),
zaoblená tlačítka a štítky v mapě, karty se světlejším záhlavím v panelech GPS/RTK a A-GNSS, stejné barvy a karty v Nastavení,
Nemovitostech a Datech.

Neověřeno na telefonu: rychlost procházení velké mezipaměti (desítky tisíc souborů), skutečné rychlosti stahování oblastí.

## Simulace pohybu v domě, opravy (1.38.0)

Interiér nemovitosti › **Simulace** (panel nad spodními tlačítky):

- **Robot** (0,5 m/s, jen po patře, poloměr 25 cm) nebo **dron** (1 m/s, poloměr 22 cm, schodiště ho neomezuje, mezi patry
  letí schodištěm – stoupá / klesá v jeho půdorysu).
- **Start:** poloha skutečného robota (SLAM / GPS), jinak klepnutí; **Cíl:** klepnutí, Seznam (místnost, bod zájmu) nebo
  nabídka místa („Simulace: start / cíl sem“).
- Plán A* po mřížce překážek patra (10 cm, dveře průchozí), u dronu tři úseky (ke schodišti, svisle, k cíli); délka a čas.
- Jízda: sledování cesty (pure pursuit), robot se v ostré zatáčce otočí na místě, zrychlení a zpomalení před cílem,
  zastaví u překážky; **lidar** 90 paprsků do 8 m (body odrazu), **Sledovat** = kamera jede za vozidlem a přepíná patra,
  rychlost simulace 1× / 2× / 4×, seznam prošlých místností, **Poslat robotu** = stejný cíl skutečnému robotu (navigátor
  modulu, je-li SLAM navázaný).

Opravy a zrychlení:
- směr skutečného robota ze SLAM: modul posílá azimut (od osy +y po směru hodin) – zobrazení i navázání SLAM na model
  ho teď přepočítávají správně (dřív byl robot pootočený),
- smazání modelů v panelu Data se hned projeví v mapě a simulaci (dřív až po restartu),
- odhad velikosti a zařazení stahování oblasti běží na pozadí a kontrola souborů nedrží zámek mezipaměti (obrazovka nečeká),
- řazení ploch modelů bez objektů (rychlejší kreslení domu v mapě, interiéru a simulaci),
- křížení trasy vozy MHD se počítá 2× za sekundu a jen pro vozy u trasy.

Ověřeno na PC: simulace na přiloženém IFC (robot Hala → Obývací pokoj 5,2 m / 12 s; dron Hala 1.NP → Ložnice 2.NP přes
schodiště 13,6 m), odmítnutí robota do jiného patra, lidar, vykreslení 2,5D a 3D. Neověřeno na telefonu.


## 1.39.0 – procházení domu zevnitř

Jak se dostat dovnitř:
- v mapě klepnout na štítek domu „název ▸ dovnitř“ (nebo tlačítko **Domy** › dům › **Interiér**),
- nahoře přepnout **Procházet** (vedle 2,5D a 3D).

Ovládání v režimu Procházet:
- kříž vlevo dole: ▲ krok 1 m vpřed, ▼ 0,7 m vzad, ◀ ▶ otočení o 30°,
- tažení prstem = rozhlížení (vodorovně otočení, svisle sklon −40…60°),
- klepnutí na podlahu = dojít na místo (A* kolem stěn, 1,3 m/s), roztažení prstů = krok,
- tlačítka pater nahoře přenesou chodce na schodiště zvoleného patra; na schodišti (nebo u modelů bez místností) **Patro výš ▲ / Patro níž ▼**,
- start: u robota, pokud je v domě, jinak v hale/předsíni/chodbě nebo v největší místnosti; pohled se natočí do volného prostoru.

Další změny:
- GLB/OBJ/STL bez pater dostanou patra automaticky z vodorovných podlah („1. podlaží“ …) – řez po patrech v 2,5D/3D i procházení,
- ořez blízkou rovinou kamery (plochy částečně za kamerou se nevynechávají), hrany tvaru stěn místo tmavých čar řezu,
- při procházení se nekreslí barevné výplně místností a popisky jen u viditelných místností,
- 3D simulace: když je kamera uvnitř domu, dům se odřízne nad jejím patrem.

Ověřeno na PC: vykreslení procházení IFC (Hala 1.NP, krok, přechod do 2.NP) a GLB (automatická 4 patra), simulace a 2,5D/3D beze změny. Neověřeno na telefonu (plynulost na starém telefonu není změřená).


## 1.40.0 – chůze v domě, kamery 1./3. osoba a volná, hladší grafika

Oprava: u GLB/OBJ modelů se v režimu Procházet nedalo chodit. Export z modeláře má obrácené pořadí vrcholů
(záporný objem), takže automatická patra vycházela na spodní hraně stropních desek a mřížka překážek označila
desku jako stěnu (64 % patra „zeď“). Model se teď při načtení otočí (`PropModel.fixWinding`), automatická patra
se přepočítají a posunou na horní povrch desky. GLB: 0,30 / 2,80 / 5,70 / 8,65 m (IFC 0,28 / 2,80 / 5,70 / 8,60).

Ovládání Procházet:
- joystick vlevo dole: držet = chůze 1,4 m/s, do strany = úkrok; stěna zastaví, podél stěny se klouže,
- tažení kdekoli jinde = rozhlížení (jde zároveň s joystickem),
- klepnutí: podlaha = dojít tam (A*), stěna/nábytek = dojít k ní (bod z hloubky obrazu),
- kamera **1. osoba** (oči 1,6 m), **3. osoba** (postava, kamera za ní, u stěny se přiblíží, pod stropem),
  **Volná** (let 2,5 m/s ve směru pohledu, Nahoru/Dolů po 0,5 m, bez kolizí, patro a řez podle výšky kamery),
- start u modelů bez místností: nejvolnější místo uvnitř půdorysu.

Grafika:
- 3D a Procházet kreslí `ZRender` – z-buffer do bitmapy (ořez blízkou rovinou a řezem patra, sklo průhledné),
  hrany se dopočítají mezi rovinami ploch (kouty, obrys), stínování Slunce + „čelovka“,
- rozlišení bitmapy se přizpůsobí: při pohybu cca polovina bodů, v klidu ostřejší; pomalý snímek (> 70 ms) sníží počet bodů,
- 2,5D: vyhlazené okraje ploch (bez zubů i bez spár),
- popisky místností a body zájmu zakryté stěnou se nekreslí (podle hloubky obrazu).

Ověřeno na PC: chůze v GLB do 12 směrů 12/12 (dříve 0/12), snímky 1./3. osoby, volné kamery, 3D a 2,5D
(IFC i GLB), simulace beze změny. Neověřeno na telefonu: rychlost z-bufferu na telefonu (na PC 25–65 ms na 1200×800)
a ovládání více prsty.


## 1.41.0 – schody, mezipodesty, ven z domu

Nový `Walk` (fyzika chodce): trojúhelníky v mřížce 0,5 m,
- `ground(x, y, feet)` – nejvyšší pochozí plocha (|nz| > 0,6, ne střecha) do feet + 0,4 m, pod chodidlem do 15 cm
  (mezera mezi podlahou a prvním stupněm); dolů nejvýš 1,3 m; díra v podlaze = nejde,
- `wall(x, y, g)` – válec chodce (R 0,2 m, od g + 0,4 do g + 1,75 m) proti stěnám, zábradlí, stropům, stolům;
  dveře (IFC IfcDoor; GLB/OBJ tenké svislé desky 0,5–7 cm vysoké přes 1,5 m) se projdou,
- východy z domu: body obvodu, kudy jde projít (uvnitř strop, venku nebe, šířka ≥ 0,6 m) na každém patře;
  terén venku = vážený průměr výšek východů (svah), bez východů patro „1.NP“, chodec venku do 40 m.

InteriorView: výška nohou `feet` (kamera ji plynule dohání), patro podle výšky nohou, při chůzi bez řezu,
trávník (prstence kolem půdorysu po svahu) a obloha, popis polohy „+1,4 m“ na mezipodestě, „venku“.
Klepnutí na schod nebo ven: přímá chůze, když A* po patře cestu nenajde.

Ověřeno na PC (IFC i GLB RD Zatloukalova): z haly 1.NP dosažitelné všechny úrovně 0,28 / 1,5 (podesta) / 2,80 /
4,25 (mezipodesta) / 5,70 / 7,2 / 8,60 a okolí domu; chůze z haly po schodech nahoru na mezipodestu 4,25 m;
vstup zvenku vchodem dovnitř. Východy: garáž 1.PP (východ, západ), vchod a terasa 1.NP. Neověřeno na telefonu.


## 1.42.0 – pohyblivá postava, otáčení tahem

- Procházet: vodorovný tah otáčí pohled po směru tahu (doprava = doprava), svislý beze změny.
- Postava (3. osoba, nově i ve volné kameře na místě chodce): 20 částí z eliptických komolých kuželů
  (hlava s vlasy vzadu a nahoře, oči, krk, trup, ramena, opasek, pánev, stehna, holeně, boty, paže, předloktí, dlaně).
  Krok podle ušlé vzdálenosti (cyklus 1,4 m), kyv stehen ±24°, ohyb kolene v kroku vpřed, paže proti nohám,
  ohyb loktů, předklon a pohup těla úměrně rychlosti; po zastavení dojde do klidu (dokreslování 30 ms).
  Hrany se kreslí jen mezi částmi (`PropModel.group`), terén bez čar mezi dílky.
- Ve volné kameře postava drží směr, kterým šla před přepnutím.

Ověřeno na PC: snímky kroku z boku (5 fází) a zezadu; chůze, schody, simulace beze změny. Neověřeno na telefonu.


## 1.43.0 – chodec, kolo, motorka a stíhačka v 3D simulaci

Nové režimy SimView (čísla 11–14 za kamerovými režimy kvůli uloženým nastavením, v nabídce řazené mezi vozidla `SimView.MENU`):
- **Chodec** – `Model3D.walker(fáze, amplituda)` (kloubová postava, 5 × 24 snímků v mezipaměti), diferenciální
  pohyb do 2 m/s, otáčení na místě, krok podle ušlé vzdálenosti, stojí rovně; kamera zezadu 3,4 m nebo z očí 1,66 m,
- **Jízdní kolo** – `Model3D.bike(klika)` s cyklistou (nohy na pedálech přes IK, 24 poloh kliky, 1 otáčka na 5 m),
  max. 9 m/s, zrychlení 1,6 m/s², náklon `atan(v·ω/g)`, staví se na kraj silnice,
- **Motorka** – `M_MOTO` s jezdcem v helmě, max. 55 m/s, náklon, zvuk jednoválce (5 stupňů),
- **Stíhačka typu F-22** – `M_JET` (+ `M_JET_GEAR` pod 40 m), letová fyzika letadla s parametry
  VS 65 / VR 75 / VMAX 320 m/s, tah 16 m/s², náklon 200 °/s až 85°, klopení 45 °/s; AP/A/T (cíl 90–330 m/s),
  start za letu 600 m / 220 m/s bez míření na skutečná letadla,
- výzbroj: `M_MISSILE` ×4 a `M_BOMB` ×2 na závěsech (`JET_MSL`, `JET_BOMB`), střídavě vlevo/vpravo;
  raketa zrychlí na ~750 m/s, letí rovně (nenavádí se), kouřová stopa, po 8 s exploduje; bomba padá s odporem;
  výbuch při dopadu na terén nebo budovu = efekt (ohnivá koule a kouř 4 s, zvuk), bez poškození mapy;
  doplnění na zemi při rychlosti pod 3 m/s.

Ověřeno na PC: vykreslení modelů (chodec stojící a v kroku, kolo s cyklistou, motorka, stíhačka s výzbrojí a podvozkem),
překlad celé aplikace. Samotná 3D simulace se na PC spustit nedá (Android) – fyzika a ovládání nových režimů
nejsou vyzkoušené, ověřit na telefonu.


## 1.43.1 – oprava „Náraz do budovy“ nad domem

`SimView.hitsProp` kontroloval jen půdorys modelu domu, ne výšku: cokoli nad domem (stíhačka 600 m nad startem ve
středu mapy, Cessna, raketa) narazilo do zdí horního patra. Teď vrací srážku jen pro rozsah výšek, který zasahuje
do modelu (minZ … maxZ + 0,1 m). Stíhačka startující ze země se staví na nejbližší silnici (třída ≤ 5).
Neověřeno na telefonu.


## 1.44.0 – chodec v simulaci jako v domě, kamera za vozidlem

- `SimView.stepWalk`: levá páčka vpřed (2 m/s) / vzad (0,9 m/s) a úkrok (1 m/s), pravá páčka do stran a vodorovný tah
  otáčí, svislý tah = sklon pohledu z očí; krok po 5 cm s klouzáním podél zdí.
- U modelu domu (obdélník + 0,6 m) se používá `Walk` z interiéru (podlahy, schody, mezipodesty, dveře, stěny);
  práh vchodu nad terénem do 0,75 m; jinde terén a budovy OSM. Kamera 3. osoby se před zdí zkrátí.
- Start chodce a robota mimo budovy a domy (`freeSpot`, spirála do 300 m).
- Kamera zezadu u všech vozidel drží kurz vozidla (vyhlazený úhel 0,18 s), ne směr pohybu.

Ověřeno: překlad aplikace. Simulace se na PC spustit nedá – neověřeno na telefonu.


## 1.44.1 – chodec v domě v simulaci: hloubková paměť, rozhlížení

- `SimView.drawProp`: chodec u domu (obdélník + 1 m) nebo kamera v domě → dům a postava (`meshToModel`) do `ZRender`
  (souřadnice kamery `toCam` / `scr`), postava se pak nekreslí znovu; kamera v domě bez řezu; počet bodů 100 k–900 k
  podle doby snímku.
- Chodec, 3. osoba: svislý tah mění výšku kamery (úhel −29° … 81°), z očí sklon pohledu −60° … 70°.

Ověřeno: překlad aplikace. Simulace se na PC spustit nedá – neověřeno na telefonu.


## 1.45.0 – výkon a paměť 3D simulace

Nejslabší místa (rozbor):
1. **Terén v SimView** začínal na `TileCache.minLevel` = maxZoom − 2 (z17): každá dlaždice složená z 16 stažených,
   dosah jen 2,5 km a bez hrubých úrovní → z výšky prázdno, při letu stovky stažení a skládání bitmap. Teď kořen z10
   (`FAR_MIN`…10), dosah 1,5–30 km podle výšky, LOD 320 px se při > 260 dlaždicích zhrubí (×1,6, až 3×),
   náhrada rodičem až o 7 úrovní, podklad za dosahem světlejší (opar).
2. **Výšky terénu** (`DemCache`, z15, 36 dlaždic v RAM): vzdálené vrcholy sítě žádaly stovky dlaždic, které se
   v mezipaměti dokola vyměňovaly (stahování + čtení disku). Teď 120 dlaždic (~30 MB) a dál než 8 km od kamery i vozidla
   jen to, co je v paměti (`peekOnly`), jinak výška startu.
3. **Paměť dlaždic** `TileCache.MEM` až 1200 bitmap (+ stejně textur v GPU při HW kreslení) → teď max 600, v jednom
   snímku nejvýš polovina.
4. **ZRender** měnil měřítko bitmapy skoro každý snímek (přizpůsobení rychlosti) → nová bitmapa + pole (MB) každý snímek,
   tlak na GC a nativní paměť. Teď měřítko po 1/8 s hysterezí, stará bitmapa se uvolní.

Zbývá: kreslení budov a dlaždic jde přes Canvas (malíř), ne OpenGL – na rychlém telefonu stačí, ale je to strop výkonu.
Pád simulace se zapíše a ukáže v nastavení simulace při dalším spuštění (stačí poslat).
Ověřeno: překlad aplikace, testy kreslení interiéru. 3D simulace na PC neběží – neověřeno na telefonu.


## 1.46.0 – offline oblasti: náhledy, pokrytí, správa

Jak funguje ukládání (aby se nestahovalo dokola):
- každá stažená dlaždice (mapa, letecké, terén, budovy OSM) se uloží do telefonu a příště se čte odtud
  (s modulem také na jeho SD – bez internetu se bere z modulu),
- mazání jen nad mezí úložiště, nejdéle nepoužité, nikdy v chráněných oblastech pro offline a nikdy hrubé úrovně ≤ z12,
- automatická mez = polovina místa, nově nejvýš 16 GB (dřív 4 GB); ručně po 512 MB až 32 GB.

Panel Data › Oblasti pro offline:
- náhled každé oblasti složený z dlaždic v telefonu (úroveň, kde se oblast vejde do ~1024 px; chybějící nahradí hrubší),
  přes něj mřížka 28 × n pokrytí nejpodrobnější úrovně hlavní vrstvy (červená = nic, oranžová = částečně),
- procenta po vrstvách a místo v telefonu (`TileCache.areaStats`, `DemCache.areaStats`, `OsmLayer.areaStats`),
- Doplnit (jen chybějící), Přejmenovat, Smazat data (`TileCache.deleteArea`, kromě částí jiných oblastí), Odebrat
  (s potvrzením), Doplnit vše,
- nová oblast kolem středu mapy nebo kolem umístěného domu (název „Okolí – dům“),
- stahování přidává hrubé úrovně `prefetchCoarse`: z10–12 v okolí +30 km, z13 až minLevel−1 v oblasti.

Ověřeno: překlad aplikace. Panel Data na PC nespustím – neověřeno na telefonu.


## 1.46.1 – bez stínování podle slunce, stabilní úroveň dlaždic

- terén: barvy vrcholů bílé (bez svahu, slunce, mlhy) – `drawVertices` bez barev,
- budovy a modely: pevné světlo (azimut 150°, výška 50°), bez nočního ztmavení; stín vozidla pevně pod ním,
- obloha vždy denní; Slunce (žlutý bod) a Měsíc (světlý bod) jen na vypočtené poloze, bez záře a fází,
- `lodHold`: při > 220 dlaždicích hned hrubší (×1,35), zjemnění jen po 5 % za snímek pod 55 % meze → žádné
  přepínání úrovní tam a zpět; `TileCache.MEM` max 450.

Pád: Java chyba se uloží a ukáže v nastavení simulace při dalším spuštění. Když tam nic není, šlo o pád mimo Javu
(paměť grafiky) – pak pomůže nižší Detail v nastavení simulace.
Ověřeno: překlad aplikace. Neověřeno na telefonu.


## 1.46.2 – bez stínování všude

`Model3D.SHADING = false`: `Model3D.shade`, `SimView.shade`, `OperatorMapView.shade` vrací barvu beze změny
(→ Model3D, PropRender, ZRender, budovy OSM, tramvaje, letadla), terén v mapě Operátoru bez jasu svahu.
Windows `maros/scene3d.py`: `SHADING = False` (terén, budovy, modely). Vrstva hillshade v mapě zůstává volitelná.
Ověřeno na PC: interiér (procházení, 3D) a modely vozidel bez stínování; testy. Neověřeno na telefonu.


## 1.47.0 – úložiště map, spolehlivé offline oblasti

**Chyba:** `TileCache.take()` zahazoval úlohy starší než 4 s (`STALE_MS`, pro mapu na obrazovce správně) – i dlaždice
offline oblasti. Z oblasti se tak stáhlo jen pár set dlaždic a zbytek tiše zmizel. Teď:
- `enqueueArea` → vlastní fronta `LongQueue` (zabalené zdroj/z/x/y, 8 B na dlaždici), čtvercové prstence od středu ven,
- worker bere frontu oblasti jen když mapa nic nechce, úlohy nezastarávají, stažené jdou jen na disk (bitmapa se hned
  uvolní, mapa se nepřekresluje), `prefetchPending()`, `prefetchCancel()`,
- limit 250 000 dlaždic na vrstvu a stažení (`DataActivity.CAP`), letecké snímky s vlastním okruhem (`kmAer`, `alat0…`),
  odhad po vrstvách s varováním.

**Úložiště** (`cz.maros.phonemodule.MapStorage`): kořen map v `operator_map/maps.root`
- Telefon – složka aplikace (výchozí, dosavadní data),
- Telefon – `/MAROS/mapy` (MANAGE_EXTERNAL_STORAGE), viditelná a přežije odinstalaci,
- SD karta (`getExternalFilesDirs`, s přístupem ke všem souborům `/<karta>/MAROS/mapy`),
- přesun: kopie `tiles/` a `osm/` s průběhem → přepnutí → smazání starých → Operátor se zavře.

**Struktura a popis** (`MapManifest`): `CTI-ME.txt`, `MAROS-mapy.json`; `tiles/<id>/<z>/<x>/<y>.img` (XYZ),
`tiles/ov/…`, `tiles/terr/15/…`, `osm/15_x_y.bin` + `osm/raw/15_x_y.json.gz` (původní Overpass; `fromRaw` přepočítá
starší formát bez sítě). Panel Data vypisuje vrstvy podle složek, i neznámé („kód ji teď nepoužívá“).

Ověřeno: překlad, pořadí prstenců (každá dlaždice jednou). Neověřeno na telefonu (stahování, přesun, SD karta).


## 1.47.1 – postup a rychlost stahování, diagnostika, opravy

- `DataActivity.Task` (celkem zařazeno, start, bajty na začátku) – přežije zavření panelu; procenta = (celkem − fronty
  oblastí, terénu a budov) / celkem; `ProgBar`; rychlost z `TileCache.NET_BYTES` (všechna stažení: dlaždice, terén,
  Overpass) a z přírůstku hotových, vyhlazení 0,8/0,2; odhad času = zbývá / dlaždice za s.
- Diagnostika: `failedCount()` u dlaždic, terénu a budov, `offline()`, `TileCache.lastNetError`, `OsmLayer.lastError`;
  Zastavit (`prefetchCancel`, `DemCache.cancelPending`, `OsmLayer.cancelPrefetch`), Zkusit znovu nedostupné.
- Opravy: fronta oblasti se při `offline()` nebere (dřív by se celá označila jako nedostupná), mezipaměť náhledů
  (`previews`, 10 min, 30 s při stahování), rebuild panelu po návratu jen při změně oprávnění, varování při nedostupném
  úložišti, `dem.peekOnly` v `finally`.
Ověřeno: překlad. Neověřeno na telefonu.


## 1.48.0 – Drift polohy, A-GNSS jednou větou, stahování jako služba

- `GnssActivity`: záložka Drift (panel 5, na liště druhá; `TAB_IDX`). Historie zdroje 30 min / 3600 bodů,
  záznam {t, lat, lon, přesnost, satelity, filtr lat/lon, typ fixu, výška}. Rozptyl (kroužky 1 cm–500 m, CEP50 čárkovaně
  červeně, CEP95 žlutě, šipka posunu za minutu), časový graf (vodorovná odchylka, výška, pás typu fixu), statistika
  z aktuálního typu fixu (body jiného fixu se do čísel nepočítají), `explain()` – vysvětlení a varování,
  `agnssSimple()` – stav A-GNSS jednou větou.
- `MapDownloadService` (foreground, typ dataSync, Android 14+), oznámení s ukazatelem postupu (`Modern.progressNotification`),
  aktualizace po 2 s, sama skončí 3 s po vyprázdnění front, „Mapy staženy“. Spouští se při zařazení oblasti.
Ověřeno na PC: vykreslení záložky Drift (rover GPS→FLOAT→FIX, telefon). Neověřeno na telefonu (oznámení, služba).

## 1.48.1 – stav GPS: základna, poloha ze sítě, posun
- Uzel se základnou (název „base“, čip s „BS“ nebo hlášení PQTMSVINSTATUS) = `Src.base`. Bez fixu se ukazuje stav survey-in
  (probíhá X/Y s, hotovo = pevná poloha), poloha z ECEF (`ecef2lla`) jde do driftu (barva fialová, q 7). Záložně survey-in z TCP (`RtkLink`).
- Modul: `/api/gnss` posílá `locAge`, `locTime`; poloha z `network` bez fixu = štítek „jen síť ±X m“, do historie jen nová poloha.
- Posun m/min jen při ≥ 30 s dat (karta i Drift). Drift bez polohy ukazuje důvod z `explain()`.
- FW 24.11.193: PQTMSVINSTATUS přepisuje `txt`, pokud tam je předchozí PQTMSVINSTATUS (dřív se zasekl na první hodnotě).
Ověřeno na PC: vykreslení Driftu a přehledu se základnou v survey-in a modulem jen se sítí. Neověřeno na telefonu ani s reálnou základnou.

## 1.49.0 – OpenGL terén (beta)
- `GlTerrain` (GLSurfaceView, ES 2, render na vyžádání) leží pod `SimView`. SimView v režimu GL nekreslí oblohu ani dlaždice,
  jen pro každou dlaždici zapíše vrcholy (relativně ke kameře) do `GlTerrain.Frame` a `submit()` s kamerou; trojúhelníky dál plní
  hrubý hloubkový buffer `zb` (popisky, slunce a měsíc za kopcem). Tři snímky v oběhu, GPU kreslí vždy poslední hotový.
- Matice `GlTerrain.matrix` = přesně `SimView.proj` (ověřeno na PC: 20 000 náhodných bodů, odchylka < 0,002 px); obloha ve
  fragment shaderu ze směru paprsku (ověřeno: chyba elevace ~1e-14°). Shadery ověřeny glslangValidatorem (GLSL ES 1.00).
- Textury: LRU 320, max 48 nahrání za snímek, mipmapy pro 2^n, opar ve vertex shaderu (mediump bez přetečení).
- Chyba GL (shader, kontext) → `SimView` přepne zpět na plátno a ukáže důvod v řádku stavu. Volba `sim.gl` v nastavení.
- Plátno: `BitmapShader` pro dlaždice z cache (LRU 300) místo nové alokace každý snímek.
Neověřeno na telefonu (vykreslení GPU, výkon, přechod pauza/obnovení).

## 1.50.0 – sportovní auto, bitevní vrtulník, cvičný nálet
- `Model3D.M_CAR` = sportovní liftback 5,01 × 1,95 × 1,42 m (bez značek); `stepGround` auta: vmax 84 m/s, rozvor 2,93, mu 1,1, zrychlení 8 m/s².
- Režim `HELI = 15` (v nabídce za stíhačkou): `stepHeli` (cyklika ±22°/±32°, kolektiv ±10 m/s, odpor 0,02 + 0,0004 v,
  koordinovaná zatáčka, tvrdý dopad < −5 m/s), `Model3D.M_HELI` (vlastní návrh) + `heliRotor(úhel)` (16 poloh v mezipaměti).
  Zbraně: `fireMissile` = 2 neřízené rakety z `HELI_POD`, `dropBomb` = dávka kanónu 20 ran (15/s, 1000 m/s, stopovky).
- Cvičný nálet (`setRaid`, tlačítko Nálet): `Threat` – útočný dron / střela, přílet od V (50–130°), cíl náhodně 0,3–2,5 km od hráče,
  sledování terénu, závěrečný sestup, dopad = `Boom`. Sestřel: úsečka střely proti cíli (`hitThreat`, kanón 3,5 m, raketa 12 m).
  Siréna v `SimAudio` (550 ± 200 Hz, perioda 8 s, prvních 60 s). Vše jen v simulaci, nic se neposílá ven.
Ověřeno na PC: překlad, vykreslení modelů (auto, vrtulník s rotorem, dron, střela). Neověřeno na telefonu (let vrtulníku, nálet, zvuk).

## 1.51.0 – základna: poloha při survey-in a z RTCM 1005, tok korekcí, stínování budov
- Uzel: survey-in z `svin` (FW 24.11.194), jinak z `txt` (starší FW) nebo z TCP `RtkLink`. Bez survey-in poloha z `rtk.lat/lon/alt`
  (RTCM 1005, `rtk.pos`); do driftu jako bod „základna“ (q 7) jen z nové telemetrie (`up`).
- `Src.corr`: základna {t, B/s, rámců/s, teče, maska typů}, rover {t, stáří korekcí, fix}; 10 min. `corrPanel` v záložce RTK.
- `Model3D.BLD_SHADING = true`: stěny budov 0,6 + 0,5·(normála·světlo), střecha ×1,1, hrany 0x30 (SimView, OperatorMapView 3D).
Ověřeno na PC: vykreslení karty Tok korekcí (základna s výpadkem RTCM, rover GPS→FLOAT→FIX), test firmwaru gnss_node.
Neověřeno na telefonu a s reálnou základnou.

## 1.52.0 – dráhy (efemeridy) pro A-GNSS, zdroje a co kam jde
- `GnssEph`: RTCM 1019 → `UBX-MGA-GPS-EPH` (68 B, jednotky ICD), platnost toe ±4 h a zdraví 0, mezipaměť `eph.json`,
  zdroje `base` (UDP 4218 MEP1 ze základny), `ntrip` (`POST /api/gnss/eph`, hex rámce z `RtkLink` v telefonu operátora), `cache`.
- `GnssNodes`: `ephMode` auto|base|ntrip|off, po čase+poloze u u-bloxu bez fixu dráhy (max 16, 1× za 10 min), ruční `op=eph`,
  JSON: `posCand` (kandidáti polohy, použitý), `ephAvail/ephN/ephSrc/ephAgo`, `eph` (stav mezipaměti a zdrojů).
- `GnssActivity` záložka A-GNSS: zdroje (čas, poloha, dráhy), DRÁHY: přepínač, „posílá se“ a „dopad“ u každého přijímače.
Ověřeno na PC: parsování 1019 a převod na UBX (pole, kontrolní součet), platnost, filtr zdroje, pořadí čas→poloha→dráhy, Quectel bez drah,
vykreslení záložky. Neověřeno na telefonu ani na skutečném u-bloxu (zda přijme MGA-GPS-EPH a o kolik zkrátí TTFF).

## 1.52.1 – oprava survey-in, základna v mapě a simulaci
- `RtkLink.parseSvin` (sdílené s `GnssActivity`): `$PQTMSVINSTATUS,MsgVer,TOW,Valid,Res,Res,Obs,CfgDur,X,Y,Z,Acc`; ECEF podle |r| 6,2–6,5·10⁶ m,
  přesnost mimo 0–100 km = NaN. Dřív posun o jedno pole (Acc = Z ≈ 4,8·10⁶ m).
- `BaseStation.find(/api/gnss/nodes)` → poloha ze survey-in nebo RTCM 1005; `OperatorMapView.setBase` (každých ~6 s), `SimView.setBase` (~5 s).
Ověřeno na PC: parsování (oba tvary), přepočet ECEF→WGS84 (49,2° / 16,6° / 300 m zpět s chybou < 1 mm), výběr RTCM 1005.
Neověřeno na telefonu a se skutečnou základnou.

## 1.52.2 – drift základny, předvyplněné RTK
- Survey-in bod do historie při každé nové telemetrii uzlu (`up`), ne jen při změně `Obs` (pevná poloha = body na místě).
- `rtkSettings`: předvolby služby, výchozí server rtk2go.com:2101 a heslo „none“, `autoMount()` vybere nejbližší bod ze sourcetable,
  `roverCandidates()` z `/api/gnss/nodes` modulů i přímého příjmu; `RtkLink.fwdNodeDev` = přeposílání v MGC1 (op 1) na UDP 4217 uzlu.
Ověřeno na PC: 5 telemetrií pevné základny → 5 bodů driftu, štítek ZÁKLADNA · pevná poloha · RTCM. Neověřeno na telefonu.

## 1.53.0 – základna po Wi-Fi, stav a drift
- `baseEndpoint()` z `rtk.tcp` v telemetrii uzlu; `autoBase()` v každém poll: bez nastavení nebo po změně IP (když bylo nastaveno automaticky)
  přepne `RtkLink` na TCP k základně a spustí ho. Předvolba „Moje základna po Wi-Fi“ v nastavení RTK.
- Drift: body i ze survey-in přes TCP (`rtk.svinAt`), řádek STAV ZÁKLADNY v kartě Co to znamená.
Ověřeno na PC: překlad, vykreslení Driftu základny. Neověřeno na telefonu a se skutečnou základnou.

## 1.53.1 – panel GPS/RTK si pamatuje data
- `srcs`, `me`, `modNodes` jsou statické (žijí s procesem); moduly z intentu se doplní podle URL bez ztráty historie.
- GPS telefonu: `onPause` ho nevypne hned, ale za 15 min (`STOP_GPS`); `onResume` zruší vypnutí a znovu neregistruje, když běží.
Neověřeno na telefonu.

## 1.54.0 – OpenGL pro celou 3D scénu
- `GlTerrain.Frame`: barevné trojúhelníky (`cv`, 7 floatů: x, y, z relativně ke kameře, r, g, b, a) a silnice (`rv`); `poly` (vějíř),
  `polyConcave` (ořezávání uší pro střechy OSM), `road` (pás šířky w). Renderer: terén → silnice (glPolygonOffset) → scéna (blend).
- `SimView`: během kreslení scény `gs = glF`, `Model3D.gl = glF`; `drawBld`, `drawProp` (místo ZRenderu), `drawRoads` (pásy `ROAD_W`, popisky dál
  na plátně), `shadow` posílají do GPU. `Model3D.draw` s `gl != null` posílá stěny (odvrácené vynechá) bez řazení.
Ověřeno na PC: ořezávání uší (L tvar, obě orientace – plocha 75 m²), silnice, model auta přes GL cestu softwarově rasterizovaný s maticí GL
vs. plátno (obrys 10 599 px, rozdíl 225 px = 2 % na hranách), matice GL = projekce plátna (< 0,002 px). Shadery GLSL ES 1.00 přeloženy glslangValidatorem.
Neověřeno na telefonu (výkon, vzhled, chování na konkrétním GPU).

## 1.55.0 – rychloměr, skrytá data, sbalené menu
- `SimView.speedo` (stupnice `speedoMax` podle režimu, 270°, červená nad 80 %), `hudFull` + `compactHud` (pref `sim.hudFull`).
- `SimActivity`: menu vpravo nahoře v `☰ Menu` (sbalí se po volbě), tlačítko Data.
Neověřeno na telefonu (rozložení na konkrétní obrazovce).

## 1.55.1 – autopilot auta podle druhu silnice
- `roadLimitKmh` – nejbližší úsek OSM do 25 m, limit podle `kind` (0 dálnice/rychlostní … 6 cesta); dřív pevně 13,9 m/s.
Neověřeno na telefonu.

## 1.55.2 – silnice v OpenGL
- `Frame.roadStrip` (miter spoje, max 2× šířka), `SimView.glRoad` (zhuštění po 8 m, `ground()` v každém bodu, zdvih 0,25 m + 0,4 % vzdálenosti,
  `ROAD_GL` barvy, středová čára pro druhy 0–2), `glPolygonOffset(-4, -16)`.
Ověřeno na PC: pás přes lomenou čáru bez mezer (obrázek), šířka 8 m. Neověřeno na telefonu.

## 1.56.0 – společná GPS telefonu
- `PhoneGps` (kontext aplikace, hlavní looper): GPS 1 s + síť 5 s, GnssStatus a NMEA; `acquire(sub)` / `release(sub, keepMs)`,
  rozesílá LocationListener / SatSink / SkySink / Nmea.Sink / GpsStatus.Listener; nové obrazovce hned poslední stav.
- OperatorActivity (release 2 min), SimActivity (2 min), GnssActivity (statický `ME_SINK`, odhlášení až za 15 min).
- Diagnostika v přehledu panelu: jak dlouho GPS běží a kolikrát se zapnula.
Neověřeno na telefonu.

## 1.56.1 – interiér v OpenGL
- `Frame.near` + `cn`: dům s kamerou/postavou uvnitř a vozidlo v domě do interiérového průchodu (renderer: `glClear(DEPTH)` a pak `cn`).
- `drawProp` v GL vrací false (postavu kreslí `drawVehicle`), `glNear` 0,08 m pod 5 m nad terénem.
Neověřeno na telefonu.

## 1.56.2 – GPS modulu na starém Androidu
- `SensorHub.startGps()`: při startu, `onProviderEnabled` a v `periodic` (2 s), dokud se nepovede; `force_time_injection` + `force_xtra_injection`;
  `gpsErr` v `/api/gnss`. GnssActivity: vysvětlení „GPS modulu nejede“.
Neověřeno na Galaxy W.

## 1.56.3 – dlaždice od aktuální polohy a ve směru jízdy
- `TileCache.setFocus(lat, lon, kurz)`: mapa (robot s fixem / operátor / střed) i 3D simulace (kamera) posílají polohu každý snímek.
- Priorita každé čekající dlaždice se počítá z polohy znovu při každém výběru (fronta se přeřadí hned po pohybu):
  vzdálenost od okraje dlaždice + 0,25× od středu, ve směru jízdy 0,4×, za zády 1,6×. Dlaždice pod polohou jde první.
- Části složených (oddálených) dlaždic mají vlastní vzdálenost (dřív všechny stejnou jako celek).
- `prefetchAround`: okolí polohy 5×5 dlaždic nejvyššího rozlišení se připraví dopředu (po posunu o dlaždici).
- Volný posun: od polohy robota/operátora, je-li na obrazovce, jinak od středu.
Neověřeno na telefonu.

## 1.56.4 – korekce roveru a u-blox s vypnutým příjmem
- A-GNSS / karta přijímače: řádek „korekce ze základny (ESP-NOW)“ z `corr` uzlu (přicházejí / stojí / žádné, rámců, stáří, hledání rychlosti UARTu),
  „zadrženo … B“ (`held`), a u `UART1 RX disabled` rada vypnout a zapnout napájení.
- RTK: u přeposílání vypíše rovery, které korekce mají přímo ze základny („přeposílání z telefonu není potřeba“).
Neověřeno na telefonu.

## 1.57.0 – rovery v mapě a simulaci, satelity základny a modulu
- `Rovers.find(/api/gnss/nodes)`: jeden záznam na uzel (přijímač s nejlepším fixem: RTK FIX > FLOAT > DGPS > GPS), základna se přeskočí;
  směr z `imu` uzlu (Sensor Hub), jinak z kurzu nad 2 km/h; telemetrie starší než 10 s se nekreslí.
- Mapa operátora: tečka barvy podle fixu, šipka směru ležící na zemi, popisek (uzel · fix · satelity · směr IMU); kruh nejistoty jen u obyčejného GPS.
  Uzly se načítají každé 2 s (dřív základna jen každých 6 s).
- Simulace: tyčka se značkou, šipka na zemi, popisek se vzdáleností; obnova každou ~1 s.
- Panel GNSS: u základny „použité“ = `rtcmSats` (satelity v korekcích MSM), když nejsou příznaky z GSA.
- Modul (starý Android): `satsUsed/satsSeen` z NMEA, když stav satelitů z Androidu nechodí; `gpsStatusN`, `gpsNmeaN`, `gpsDiag`
  („čip nehlásí nic“ / „nevidí žádný satelit“) – panel to ukáže místo 0 / 0 bez vysvětlení.
Neověřeno na telefonu.

## 1.57.1 – A-GNSS roveru z hubu
- Karta přijímače (A-GNSS): řádek z `hubAid` uzlu – kolikrát a kdy hub poslal roveru čas (PAIR590) a polohu (PAIR600), odkud (u-blox / základna / poslední poloha).
Neověřeno na telefonu.

## 1.58.0 – simulace: naváděné rakety (hra)
- Tlačítko **Naváděná** (vrtulník, stíhačka), zásoba 8, doplnění po přistání a zastavení.
- Zámek: nejbližší cíl cvičného náletu (`threats`) v kuželu cos ≥ 0,70 od nosu do 8 km; v obraze žlutý rámeček ZAMČENO. Jiné objekty (letadla, vozidla, budovy) se nezamykají.
- Navedení: míření na předpokládané místo setkání (poloha cíle + rychlost × čas do setkání), otáčení ≤ 35°/s, rychlost do 450 m/s, životnost 16 s; když cíl zmizí, letí rovně.
- PC simulace navedení (200 náhodných cílů 1,5–7,5 km): zásah 164/200.
Neověřeno na telefonu.

## 1.59.0 – nálet: roje šáhidů a FPV drony (hra)
- `Threat.kind`: šáhid (dřívější „dron“), střela, FPV. Složení: 50 % roj šáhidů (2–4, rozestup 250–400 m), 20 % střela, 30 % FPV; nejvýš 14 cílů najednou.
- FPV (`stepFpv`): hledání – body 200–1 500 m kolem hráče, 20–60 m nad zemí, 20 m/s; zpozorování do 700 m → lov 42 m/s s předstihem (odhad rychlosti hráče), otáčení 120°/s; ztráta nad 1,3 km po 4 s; baterie 240–360 s, pak pád. Výbuch do ~4 m od hráče = zásah. Ve volné kameře / pohledu kamery hráč není kořist.
- Model `M_FPV` (X rám 0,5 m, motory, vrtule, baterie, kamera); v obraze popisek „FPV hledá“ / červeně „FPV LOV“ se vzdáleností.
- PC simulace honičky: chodec zasažen za ~16 s, auto 25 i 38 m/s za 15–18 s, vrtulník 70 m/s ve 150 m uletí.
Neověřeno na telefonu.

## 1.60.0 – panel IMU: horizonty a kompasy všech zařízení, kalibrace severu
- Záložka **Horizonty** z panelu GPS/RTK je pryč; nový panel **IMU** (tlačítko „IMU“ vlevo pod GPS/RTK a Menu › „IMU – horizonty a kompasy…“).
- Každé zařízení má vlastní kartu s umělým horizontem a kompasem: podvozek (přes modul, `/api/status` chassis), LiDAR Bridge, Sensor Hub, Sensor Hub rover a další ESP uzly s IMU (telemetrie `imu` z UDP 4216 přímo i přes modul `/api/gnss/nodes`), telefony modulů, hlava Pan-Tilt (natočení ze serv, bez kompasu) a telefon operátora (magnetický kurz + deklinace z GeomagneticField).
- **Kalibrovat sever** u každého kompasu (podvozek, LiDAR Bridge, Sensor Hub, rover, moduly): zařízení míří na sever / srovnat s telefonem operátora / zadat skutečný kurz / zrušit. Korekce se ukládá v telefonu operátora (`HeadingCal`, klíč podle jména podvozku nebo ESP uzlu) a používá se i na mapě operátora (podvozek, rovery) a v simulaci.
- Karta ukazuje kurz s korekcí, surový kurz, velikost korekce a kdy/jak byla nastavena; nekalibrovaný kompas je oranžově.
Neověřeno na telefonu. Korekce je jen v aplikaci operátora; firmware zařízení a kokpity ji zatím nedostávají.

## 1.61.0 – mapování a navigace interiéru (Domy): připravená mapa patra, SLAM lokalizace, trasy, geofencing
**Operátor › Domy › „Mapování a navigace robota“** (u nemovitosti, nebo klepnutím v interiéru):
- **Řez z modelu**: vodorovný řez vybraným podlažím ve výšce LiDARu (10–50 cm, doporučeno 20 cm), dveře (IFC `IfcDoor`) se vynechají = otevřené průchody. Volno = podlahy patra a místnosti (IFC), stěny = svislé plochy v pásu ±8 cm. Automatické vyčištění drobností. Mapa 5 cm/buňka v m modelu, ukládá se v `props/<id>/indoor_<patro>.json` (automaticky po každé změně).
- **Úpravy**: Stěna (tah), Guma / volno (tah), Zákaz = zakázaná zóna / geofence (obdélník tahem), Trasy (klepání bodů, více tras, hlídka dokola), Zpět krok (15), Vyčistit.
- **Start**: klepnutí do místnosti = její střed; tah ze startu = směr robota. Bez směru se vezme kalibrovaný kompas podvozku (panel IMU), jinak robot hledá směr v celém kruhu.
- **Do robota**: mapa se převzorkuje do souřadnic SLAM (x východ, y sever podle natočení domu, počátek = start) a pošle se modulu (`POST /api/slam/prior`); navázání SLAM ↔ model se uloží do nemovitosti (interiér pak ukazuje robota správně).
- **Mapovat…**: nad připravenou mapou s klíči skenů automaticky (posun 30 cm / otočení 15°) nebo ručně (tlačítko „Klíč skenu“), průběžně (původní SLAM), jen lokalizace, automatický průzkum neznámého, smazání naučené mapy.
- **Převzít SLAM**: naučená mapa z robota se promítne do připravené (stěny viděné LiDARem přibudou, volno viděné LiDARem přepíše stěny z modelu – např. dveře zavřené v modelu), zakázané zóny zůstanou, pak vyčištění.
- **Jízda…**: jeď na místo (klepnutí), trasa jednou, hlídka dokola, domů na start, průzkum, nové hledání polohy na startu; **STOP**.
- Na mapě: připravená mapa, naučená mapa robota (poloprůhledně), místnosti, start, trasy, robot (modrý = poloha nalezena, oranžový = hledá), sken LiDARu, trajektorie, plánovaná cesta. Stavový řádek: režim SLAM, klíče, nalezení polohy, shoda, stav jízdy a bod trasy.

**Modul (SLAM a navigace)**:
- `SlamCore`: připravená mapa (`NavMap`: neznámo / volno / stěna / zákaz) je od prvního skenu součástí pole pravděpodobnosti; režimy MAP, LOC (mapa se nemění), MAP_PRIOR. Start: zadaná poloha + globální hledání kurzu (360°, nebo ±25–35° se známým směrem) a polohy ±0,6 m; test nejednoznačnosti (souměrná místnost → čeká na směr nebo kompas). S připravenou mapou se nic nepřijímá „na důvěru“.
- Klíče skenů (auto / ruční) si pamatují body skenu; smazání klíče (`/api/slam?kfdel=id`) mapu znovu sestaví ze zbylých.
- Geofence: zakázané zóny jsou v plánovací mřížce překážka a kolem robota (1,2 m) i virtuální body pro DWA; robot v zóně zastaví.
- `Navigator`: trasy (`/api/nav?route=x,y;x,y&loop=1&name=`), hlídka dokola s počítáním kol, domů (`home=1`); jízda čeká, dokud SLAM nenajde polohu v připravené mapě.
- API: `POST /api/slam/prior` (tělo JSON: map, mode loc|map, pose [x,y,kurz,přesnost], home, name; `?clear=1`), `GET /api/slam/grid` (naučená mapa + klíče), `/api/slam?mapMode=loc|map&keyMode=cont|auto|manual&key=1&kfdel=&pose=x,y,kurz,přesnost`. Připravená mapa se uloží v modulu a po restartu se načte (hledání polohy kolem startu).
- PC simulace (dům 10 × 8 m, 3 místnosti, nábytek mimo model, šum 15 mm): poloha nalezena z 1. skenu při neznámém kurzu 137°, průjezd 2 dveřmi, průměrná chyba 3 mm / max 8 mm; souměrná prázdná místnost správně hlášena jako nejednoznačná, s kompasem nebo směrem startu nalezena; plán do zakázané zóny odmítnut.
Neověřeno na telefonu ani na robotu.

## 1.62.0 – najít robota v místnosti, ruční poloha, klíče skenů, verze map, ruční řízení
- **Najít robota…** (Mapování a navigace robota): „Robot stojí v místnosti…“ (klepnutí do místnosti → robot se hledá v celé místnosti a ve všech směrech; bez IFC místností čtverec 5 × 5 m), „Hledat v celé mapě“, „Ručně posunout a otočit“, „Robot stojí na startu“. Když připravená mapa ještě není v robotu, nahraje se automaticky.
- **Poloha robota** (ruční synchronizace): fialový duch robota se táhne na skutečné místo, tahem okolo se otáčí; aktuální sken LiDARu (červeně) se kreslí v poloze ducha, takže je vidět, kdy sedí na stěny. **Potvrdit polohu** pošle polohu a robot ji upřesní podle mapy (±30 cm, ±8°).
- **Kontrola nalezené polohy**: start u zadaného bodu se přijme jen při ≥ 75 % bodů skenu na stěnách a ≤ 12 % paprsků „skrz zeď“ – robot ve vedlejší místnosti se už nenajde na špatném místě, ale ohlásí „u startu robot není – vyber místnost“. Ve vybrané místnosti stačí 60 % (nábytek mimo model). Dvě podobná místa = nejednoznačné (rozhodne kompas podvozku).
- **Klíče skenů**: čtverečky v mapě (zelená / žlutá / oranžová podle shody), nástroj „Klíče skenů“ – klepnutím klíč smažeš a mapa se ze zbylých sestaví znovu. „Klíč skenu“ přidá jednorázový sken kdykoli (i při jen lokalizaci).
- **Verze mapy…**: uložení celé mapy robota jako pojmenované verze na SD kartu modulu `MAROS/slam/<název>/` (session.json: klíče se skeny, naučená i připravená mapa, start, režimy + plán z telefonu a navázání na dům; export `map.png`, `map.pgm` + `map.yaml` pro ROS), seznam verzí, **načíst a pokračovat** (obnoví i připravenou mapu a trasy v telefonu, pak se zeptá, kde robot stojí), stažení do telefonu (Stažené/MAROS/slam), smazání.
- **Ruční řízení**: joystick v mapě (povel 10× za s, po puštění stop; ruční řízení ukončí autonomii).
- Modul API: `/api/slam?find=all|x,y;x,y;…` (hledání v místnosti / mapě), `pose=x,y,kurz,přesnost,rozsah`, `GET /api/slam/keys`, `GET /api/slam/versions`, `POST /api/slam/version?save=|load=|delete=`; `/api/slam` hlásí `localized`, `search` (místnost, pokusy, podíl bodů na stěně / paprsků skrz zeď) a `version`.
- PC simulace (dům 11 × 8 m, 5 místností různé velikosti, nábytek mimo model): robot ve vedlejší místnosti se start u jiné místnosti odmítne ve 4 z 4 případů; hledání ve vybrané místnosti i v celé mapě najde robota s chybou 2 mm a 0° (≈ 0,2 s na PC, na telefonu modulu odhadem několik sekund); ruční poloha posunutá o 0,2 m a 8° se upřesní na 0 mm; klíče uložené a načtené znovu sestaví stejnou mapu.
Neověřeno na telefonu ani na robotu.

## 1.62.1 – panel IMU: Sensor Hub Drone
- Uzel `sensor-hub-drone` (nový ESP32-S3 hub na dronu) má v panelu IMU vlastní kartu „Sensor Hub Drone“ (dřív by se ukázal jako „Sensor Hub“); kalibrace severu pro něj platí zvlášť.

## 1.63.0 – panel INAV (dron se Sensor Hub Drone)
Operátor › tlačítko **INAV** (nebo Menu › „INAV dron…“). Telefon se připojí k řadiči přes Sensor Hub Drone (MSP po Wi-Fi, TCP 5761); hub dronu najde sám v telemetrii uzlů GNSS, jinak tlačítko **Hub…** (IP).
- **Telemetrie**: umělý horizont, výška a stoupání, rychlost a kurz, GPS řadiče (poloha z RTK hubu jako u-blox M10: fix, družice, HDOP), vzdálenost a směr domů, baterie, aktivní režimy INAV (z BOXNAMES), stav navigace, důvody blokace armování, RC kanály.
- **Konfigurace**: vybraná nastavení INAV podle jména (GPS, RTH, mise, autonomie, náklony, failsafe, senzory…) – čtení, změna (výběr ze seznamu / číslo s rozsahem), **Uložit do EEPROM**; předvolby „GPS ze Sensor Hub Drone“ (UBLOX, auto baud OFF, auto config ON) a „Připravit MSP RC override“ (maska kanálů: páky + spínače režimů navigace, nikdy ARM); kalibrace akcelerometru a kompasu, restart řadiče. Zápis jen u odarmovaného dronu.
- **Mise a autonomie**: mapa (offline dlaždice), body klepnutím, úprava bodu (výška, rychlost, akce čekat / domů a přistát / přistát, smazat), skripty (kruh, čtverec, pás, tam a zpět, na základnu – stejné body jako PC a kokpit), nahrát / načíst / uložit misi v řadiči; **Spustit misi**, **Leť sem** (POSHOLD + GCS NAV, cíl klepnutím), **Drž polohu**, **Drž výšku**, **Domů (RTH)**, **Konec autonomie** – přes spínače režimů v MSP RC override (páky na středu, plyn 50 %).
- **Řízení**: obraz kamery (kamera modulu nebo vlastní MJPEG, např. ESP32-CAM) s HUD (horizont, výška, rychlost, baterie, GPS, domov, režimy, kdo řídí) a dvěma pákami: levá plyn (drží polohu) + yaw, pravá roll/pitch (pruží na střed); Převzít řízení / Pustit, Drž výšku, Drž polohu, Domů.
- **Bezpečnost**: telefon NIKDY nearmuje (kanál ARM se nepřepisuje). Přepis kanálů INAV přijme jen při režimu MSP RC OVERRIDE zapnutém spínačem pilota – vypnutím se řízení okamžitě vrátí vysílači. Plyn při převzetí začíná na hodnotě vysílače. Odchodem z panelu se přepis zastaví.
- Ověřeno na PC: MSP rámce shodné s firmwarem (inav_proto.h) a PC aplikací, skripty bod po bodu shodné s Pythonem/C++, spojení proti simulovanému INAV (telemetrie ~40 dotazů/s, RC override ~16–20 Hz, odpovědi příkazů, chyby). **Neověřeno na skutečném INAV** (čísla zpráv a bity armingFlags jsou z paměti).

## 1.64.0 – panel IMU: nulování akcelerometru a kalibrace kompasu
- Každá karta zařízení má tlačítko **„Akcel. / kompas“** a řádek se stavem (vynulováno, kompas se kalibruje, kompas ve fúzi…); během kalibrace tlačítko svítí žlutě.
- **Sensor Hub, Sensor Hub rover, Sensor Hub Drone, LiDAR Bridge**: nulování akcelerometru (3 s v klidu vodorovně), start a konec kalibrace kompasu (osmička). Příkaz jde uzlu UDP 4217 (`OP_IMU`) přímo, nebo přes modul (`/api/gnss/cmd` op `imu`). Potřebuje firmware 24.11.206.
- **Podvozek**: nulování akcelerometru (a zrušení), nula gyra, kalibrace kompasu (start / dokončit / přerušit / smazat). Přes modul `POST /api/chassis/imu?op=N` → UDP 4211 `{"cmd":"imu","op":N}`. Potřebuje firmware podvozku 24.11.206.
- **Telefon modulu**: nulování náklonu (`POST /api/imu/zero`, `clear=1` zruší; uloží se v telefonu modulu) a návod na kalibraci kompasu Androidu.
- Kalibrace severu („Kalibrovat sever“) beze změny.

## 1.65.0 – kamery ESP32-CAM, jízda na kurz podvozku
- **Operátor › Menu › „Obraz – kamera modulu nebo ESP32-CAM 1/2/3…“**: přepnutí obrazu z kamery modulu na jednu ze tří ESP32-CAM (MJPEG :8080). „Hledat kamery…“ projde podsíť telefonu a 10.0.0.x na portu 8081 (JPEG), najde až tři a seřadí je podle IP; seznam se pamatuje. Kamery jsou i ve výběru obrazu panelu INAV.
- **Panel IMU › podvozek › „Akcel. / kompas“**: držení směru jízdy z IMU zap / vyp a **„Natočit podvozek na kurz…“** (otočí se na místě podle gyra a kompasu; kurz se zadává se severní korekcí z panelu). Na kartě podvozku je stav regulátoru (drží směr 271°, otáčí se, jede na kurz).
- Modul: `GET /api/drive/hdg?h=kurz&p=výkon` (opakovat po < 600 ms), `POST /api/drive/hold?on=1|0`. Potřebuje firmware podvozku 24.11.207.

## 1.66.0 – Lidary a ToF, ochrana dronu, zdroj lidaru pro SLAM
- **Nový panel „Lidary“** (tlačítko vlevo i Menu): nastavení a diagnostika lidaru STL-27L a ToF na strop (Sensor Hub Drone), MTF-01P (přes řadič), lidaru LDS (LiDAR Bridge, motor, korekce dosahu), ToF podvozku a hlavy; radar sektorů a posledního skenu; výběr zdroje lidaru pro SLAM v modulu (automaticky / bridge / dron).
- **Panel INAV**: ochrana při řízení z telefonu – pod stropem nestoupá, k překážce nejede (zap/vyp v Konfiguraci); strop, výška MTF, tok a nejbližší překážka v telemetrii a v obraze; „Senzory MSP (GPS, MTF-01P)“ nastaví `gps_provider`, `rangefinder_hardware`, `opflow_hardware` = MSP.
- Modul: `GET /api/lidar/source?src=auto|bridge|drone`, `GET /api/navsens`; skeny lidaru podle zdroje (bajt 7 paketu MLD1). Potřebuje firmware 24.11.208.

## 1.96.0
- **Nový D800 (STL-27L) – samostatná cesta v plném rozlišení:** přijímač `D800Link` (bezztrátový stream „MD8" po WiFi, UDP 4215, skládání plné otáčky ~2160 bodů s pravými úhly, detekce ztráty paketů). Původní Xiaomi LDS beze změny.
- **Nový ROS2 SLAM `D800Slam` s přepínáním režimů:**
  - **Hector** – korelační scan-to-map + Gauss-Newton, bez uzavírání smyček.
  - **slam_toolbox** – scan-matcher + klíčové snímky v pose-graphu + uzavírání smyček + optimalizace SE(2) grafu; mapa z opravených pozic.
  - **Cartographer** – submapy + branch-and-bound uzavírání smyček + stejná optimalizace.
  - Sdílené jádro: occupancy grid (log-odds), korelační matcher s měkkým priorem z odometrie (brání klouzání podél stěn). Hostový test `D800SlamTest` (všechny režimy + deterministické uzavření smyčky v grafu).
- **API:** `GET /api/d800` (stav, póza, režim), `POST /api/d800?mode=hector|toolbox|cartographer` (přepnutí, `&reset=1`), `GET /api/d800/map.png` (vyhlazená mapa).

## 1.95.0
- **Oprava nárazů při čelním nájezdu pod úhlem (~45°):** v DWA prediktoru (`NavCore.clearance`) se čelní překážka dřív počítala jen v úzkém pásu `|lat| < 0,9·radius`; překážka nabíhající zešikma padala mimo pás a nad tvrdý poloměr, takže se ignorovala. Nově pokrývá celou šířku podvozku + rezervu (`|lat| < radius + 3 cm`) a body mírně vedle nosu, takže se diagonální překážky zachytí včas.
- **Rychlejší jízda v nepřehledném prostoru:** strop rychlosti podle volného místa nabíhá na plnou dřív (plná vůle už od 0,30 m místo 0,20 m) a v těsnu se nespustí pod 45 % (dřív 30 %); robot se tak v místnosti s nábytkem neplazí. Špičková rychlost i přesnost dojezdu zůstávají.
- **D800 / STL-27L:** druhý lidarový zdroj přejmenován na „D800 / STL-27L (dToF, 25 m)"; dosah skenmatchingu zvednut na 14 m, aby se delší dosah dToF využil (LDS dál než ~8 m stejně nevidí). Dva lidary systém přepíná automaticky podle toho, který posílá.
- **Hladší mapa:** PNG SLAM mapy se před odesláním bilineárně nadvzorkuje — stěny vypadají hladce (jako u vysavačových aplikací) místo kostek z jedné buňky na pixel.

## 1.94.0
- **Profily rádiových modulů base station:** 15 nových předvoleb (celkem 49) pro slot 1 EByte E32-400 (UART), slot 2 E80-400M2213S (SPI, 433/470 MHz + 2,4 GHz) a slot 3 E22-900M22S (SPI, 868 MHz) — pro každý RTK korekce, řízení a telemetrie, plus napojení na komunikační funkce.
- **Správa modulu E32** (`U_E32` v `RadioCfg`): průvodce a předvolby nastaví registry E32 (přes M0/M1 na zařízení).
- **Role OpenLRS vysílač a GPS bakon příjem** v průvodci slotem (SPI) a v kontrolách; česká veřejná síť Meshtastic / MeshCore jako předvolba (privátní kanál klíčem PSK v nastavení slotu).
- **GUI vytížení a obousměrná diagnostika v panelu Komunikace:** barevný ukazatel vytížení kanálu (využito vs. zákonný limit), chybovost paketů (PER) a obousměrná kvalita (RSSI/SNR sem i k protějšku, ping RTT) u rádiových slotů. Opraveno zobrazení názvu role a typu UART konfigurace pro nové hodnoty.

## 1.93.0
- **Přímý Meshtastic BLE klient (`MeshtasticActivity`):** připojení k DIY klientům (nRF52 i ESP32) přímo přes Bluetooth, bez base station; až dvě spojení současně. Vyhledání a výběr zařízení (spárovaná + LE sken), stav spojení, zprávy (příchozí i odeslané), seznam uzlů (jméno, SNR, skoky, poloha, naposledy) a kanály; odeslání do kanálu (broadcast) nebo přímo vybranému uzlu přes aktivní spojení.
- **Transport `MeshtasticBle`:** GATT central klientského API Meshtastic (služba 6ba1b218…, FromRadio/ToRadio/FromNum), MTU 512, `want_config` → čtení do prázdna → notifikace FromNum; serializovaná fronta operací, API 18+ (na starších se panel nespustí). Zařízení šifruje kanál samo, takže v telefonu stačí čistý text — bez AES/PKI.
- **Kodek `MeshProto`:** čistá Java (bez závislostí) pro protobuf klientského API — ToRadio (`want_config`, `heartbeat`, `disconnect`, textový paket) a FromRadio (MeshPacket, Data, User, NodeInfo, MyNodeInfo, Position, Channel); hosttest `MeshProtoTest` (round-trip).
- **Panel Meteobalóny (`SondeActivity` + `SondeHub`):** online sledování radiosond přes SondeHub v2 (REST poll v okolí). Mapa s mojí polohou, kruhy vzdálenosti a sondami (zelená stoupá, oranžová klesá, šedá dosedá) + lokální odhad místa dopadu; seznam s výškou, stoupáním, vzdáleností, azimutem a frekvencí; odpočet příštích startů Praha-Libuš (RS41) a Prostějov. Poloha z GPS telefonu.
- Vstupní tlačítka **Mesh BLE** a **Meteobalóny** v panelu operátora; z Komunikačního centra odkaz **Přímé BLE**.
- Oprávnění Bluetooth (BLUETOOTH, BLUETOOTH_ADMIN, BLUETOOTH_SCAN, BLUETOOTH_CONNECT) v manifestu; běhová oprávnění se vyžádají při spuštění panelu.

## 1.92.0
- **Panel Spektrum:** spektrum a vodopád ze spektrálního skeneru; nastavení rozsahu a kroku, vrchol signálu.
- **Panel Drony (Remote ID):** seznam dronů (ID, typ, poloha, výška, rychlost, pilot, vzdálenost od base, signál) a mapka s dronem, pilotem a base.
- **Panel 433 ovladače a IR ovladač:** nauč tlačítko → pojmenuj a ulož → přehraj; seznam uložených s přehráním a smazáním.
- Karty slotů v Komunikaci otevírají příslušný panel; průvodce „+ Přidat slot“ nabízí skener, Remote ID, 433 a IR.
- `RadioCfg` rozšířen o nové funkce a předvolby (34 celkem, hosttest RadioTest).

## 1.91.0
- **Komunikační centrum:**
  - Stav doručení vlastních zpráv (⌛ / ✓ / ✗), 🔒 u přímých zpráv PKI.
  - Soukromé zprávy MeshCore kontaktům (klepnutím na uzel nebo výběrem adresáta).
  - Uzly s klíčem 🔑, ověřeným podpisem ✓ a upozorněním na změnu klíče.
  - Tlačítko **Ohlásit** (NodeInfo / podepsané ohlášení); nastavení MeshCore opakovače a intervalu ohlášení.
- **Logger na pozadí:** `RadioLogSync` ve službě aplikace stahuje body z base i se zavřeným panelem (každých 10 s, s panelem 2 s) a jako jediný zapisuje CSV. Panel jen zobrazuje; velké záznamy kreslí zředěně.

## 1.90.0
- **Komunikace:**
  - Sloty uzlu s průvodcem **+ Přidat slot** (transport → funkce → předvolba → piny, výchozí piny podle volných sad).
  - Úprava pinů, předvolby podle transportu a funkce, smazání slotu, přehled rezervovaných pinů, volných UART a SPI sběrnice.
- **Ovladač ELRS:**
  - Dvě páčky (AETR), ARM s potvrzením a kontrolou plynu, AUX2–4, odesílání 25 Hz.
  - Telemetrie: spojení, baterie, GPS, postoj, režim. Po odchodu z panelu se pošle vypnutí.
- **Komunikační centrum:**
  - Meshtastic a MeshCore ze všech uzlů: zprávy kanálu a přímé zprávy, výběr adresáta, seznam uzlů (signál, skoky, poloha, naposledy slyšen).
  - Nastavení klienta: jméno, kanál, PSK, přeposílání; MeshCore jméno a kanály.
- **Logger:** stahuje body z base, ukládá CSV do `MAROS/logs`, kreslí trasu po zdrojích s měřítkem, export GPX, vymazání záznamu v base.
- `RadioNet` (UDP 4220 s časem telefonu), `RadioCfg` rozšířen o transporty, funkce, piny a 27 předvoleb (hosttest RadioTest).

## 1.89.0
- Nový panel **Operátor → Komunikace**: najde rádiové uzly na Wi-Fi (RTK base station jako hlavní uzel, Sensor Hub Drone jako přijímač) a ukáže sloty A a B.
- Každý slot ukazuje modul, kmitočet, výkon e.r.p., dobu vysílání, propustnost, dosah, povolenost v ČR a provoz (přijato, CRC, RSSI, SNR, ping).
- Tlačítka: předvolby (14), role, ruční nastavení s živým náhledem, ping, restart modulu. Na base navíc „Přijímače stejně“ – nastaví všechny přijímače na stejné rádio s odpovídající rolí.
- `RadioCfg` – výpočty a předvolby shodné s firmwarem (hosttest RadioTest).

## 1.88.0
- Profily „Loď 2× vrtule“ a „Loď vrtule + kormidlo“. Nástroje Loď… (řízení kurzu, rozdíl tahu, zpoždění) a Auto… pro kormidlo.
- RC auto: poloměr otáčení vpravo / vlevo, kalibrace kruhem zvlášť pro každou stranu. Loď s kormidlem: kruh na plné kormidlo.
- Kalibrace u lodi 2× vrtule vysvětlí, co se kalibruje jinde (bez enkodérů). Navigace pro loď s kormidlem plánuje jako auto, loď 2× vrtule jako diferenciální podvozek.

## 1.87.0 – profily podvozku
- Panel Podvozek: volba profilu (Robzone, RC Loader, Small vacuum, Roomba, RC car) s potvrzením a restartem podvozku; stav profilu v diagnostice.
- Roomba…: režim Safe / Full, dokování; stav OI, baterie, nárazníky, schody, padlé kolo.
- Auto…: geometrie RC auta (rozvor, rejd, střed, obrácené servo, pulzy serva, délka popojetí, ESC, korekce); test kol = PLYN / REJD.
- Kalibrace RC auta: 2/2 kruh na plný rejd → efektivní rozvor (náhled, uložení, potvrzení).
- Navigace pro RC auto: oblouky jen do nejmenšího poloměru otáčení, rozjezd obloukem při každé větší odchylce kurzu, body výhledu bez otočky, otočky popojížděním v podvozku; diagnostika nehodnotí rozchod u auta.
- Nastavení: výchozí hodnoty podle profilu.

## 1.86.0
- Panel INAV – Telemetrie přepracovaná: přizpůsobí se displeji (na výšku horizont nahoře a data pod ním, na šířku vedle), písmo se zmenší, aby se vešlo vše.
- Řádky: postoj, kurz + kompas, výška baro + stoupání, GPS, poloha, rychlost, domov, baterie, přijímač, senzory, procesor, armování (důvody), režimy, navigace, senzory hubu.
- U každé hodnoty je vidět, jestli z řadiče opravdu chodí („bez dat – řadič neodpověděl N×“ / „čekám na data“), místo tichých nul.

## 1.85.0 – spolehlivé spojení s podvozkem
- Povely podvozku jdou přímo (unicast) na adresu, ze které podvozek posílá stav – broadcast jen než se podvozek ozve. Broadcast se na Wi-Fi neopakuje při ztrátě, jde nejnižší rychlostí a router ho doručuje jen v DTIM intervalech (ztráty, zpoždění, cukání).
- Přímý beacon podvozku 1× za s: odběr stavu nezávisí na broadcastu.
- Příjem UDP (podvozek, LiDAR, hlava, GNSS, discovery) přežije vadný paket; dřív výjimka shodila smyčku a nový socket na stejném portu už nic nedostal – spojení vypadlo natrvalo.
- Modul opakuje poslední povel joysticku 10× za s (podvozek zastaví po 0,5 s bez povelu); zaseknutý HTTP povel z ovladače se uvolní po 0,7 s, dead-man modulu 0,8 s.
- Wi-Fi zámek FULL_HIGH_PERF (Android 3.1+): Wi-Fi bez úsporného režimu i se zhasnutým displejem.
- Panel Podvozek: kvalita spojení v % (stavy za 2 s), přímé / broadcast povely.

## 1.84.0
- Navigace – pás stopy: dráha se plánuje jako pás šířky podvozku (výchozí 300 mm, parametr width), interpolátor ho jede po přímkách a obloucích.
- Rozjezd ze směru robota: místo otočky na místě rozjezdový oblouk, který stopu naváže na plán (do 100°, jen když je v pásu volno podle mapy i LiDARu).
- Živé body LiDARu před robotem (±110°, do 2,5 m) vstupují do plánování pásu se zmenšenou rezervou; sektory vpřed a 45° vlevo / vpravo dávají rezervu a rychlost.
- Strážce pásu: předpověď kolize ve stopě → lokální objížďka bočním bodem (strana s větší rezervou, přednostně plynulým obloukem), zpomalení, nové plánování; blízko stát.
- Mapa (SLAM i interiér): pás stopy a předpovězené hrozby (oranžově těsně, červeně kolize).
- Panel Diagnostika (Operátor i Podvozek): automatické vyhodnocení měření mezi zastaveními – data senzorů, SLAM, soulad odometrie, směr enkodérů, pojezd (pulzy/m), otáčení (rozchod), gyro IMU, drift kurzu IMU; důvěryhodné / nejisté / chyba, korekce s potvrzením.

## 1.83.0
- OPRAVA: panel Podvozek a kalibrace zahazovaly stav podvozku (hledaly klíč „chassis“, podvozek posílá „maros":"chassis“) – proto „Čekám na podvozek“ a žádná data enkodérů.
- Test kol: každé kolo zvlášť vpřed / vzad, živé pulzy obou enkodérů, výkon, vyhodnocení (počítá / nepočítá / prohozené vstupy).
- Nastavení jízdy: bez spojení předvyplní výchozí hodnoty firmwaru.
- Kalibrace geometrie: živý stav enkodérů, výsledek přepočtu se ukáže PŘED uložením, tlačítko „Uložit do podvozku“ a potvrzení, že podvozek hodnotu opravdu převzal.

## 1.82.0
- Panel INAV: řádek kompasu (kurz, síla pole, varování při chybějícím / nekalibrovaném kompasu), stav senzorů INAV + CPU, signál přijímače s hlášením failsafe, výška označena jako baro od zapnutí.

## 1.81.0
- **Synchronizace času** podvozku a LiDAR Bridge s telefonem (filtr nejrychlejší zprávy z časových značek ve stavu a ve skenu, bez dotazování; restart modulu se pozná).
- **Tři polohy v jednom čase (MotionSync):** skutečná (SLAM), aktuální (odometrie podvozku teď), vazba mapa ↔ odometrie se učí z každého skenu v čase skenu a opravy se rozkládají plynule. Navigace a dráha pracují s polohou „teď“ – bez zpoždění skenu i sítě, při výpadku dál dopočítává odometrie. Simulace: chyba 1,6 cm místo 12,5 cm.
- **Narovnání skenu:** pohyb robota během otáčky LiDARu (odometrie podvozku, jinak gyro bridge) se odečte – při 0,5 m/s a 60 °/s chyba bodů 3 mm místo 69 mm.
- Stav SLAM: fusion.sync (vazba, odchylka, zpoždění podvozku, čas bridge), deskewed.

## 1.80.0
- **Dráha jako CNC (NavPath):** z plánu navigace nejkratší dráha s rezervou od překážek (zkracování přímo k nejvzdálenějšímu bodu s odstupem), rohy zaoblené největším obloukem, který místo dovolí, ostré rohy otočkou na místě. Do podvozku jde fronta bloků (přímka / oblouk / otočka / výdrž) a každých 0,4 s se obnoví z polohy SLAM.
- **Body s výhledem:** roh, za kterým je neznámo (průzkum, nová část mapy) – robot zastaví v rohu, vydrží (ostré skeny, napojení mapy, oprava polohy), pak se otočí a pokračuje.
- **Náraz / zablokování:** couvnout 20 cm, místo nárazu do plánu jako překážka (2 min), nová trasa. Pohyblivé překážky: živé body LiDARu v plánu, čekání a objetí.
- Rychlost naplno (omezí jen podvozek: zrychlení, oblouky, dojezd). Úzká místa a zotavení dál po úsecích.
- Simulace: bludiště 7 chodeb 0,8 m bez dotyku (průměr 0,31 m/s), na bod 14,6 s (po úsecích 85,8 s), pohyblivá a skrytá překážka zvládnuté.

## 1.79.0
- **Kalibrace geometrie podvozku po krocích** (Podvozek → Kalibrace…): 1) rozteč kol, pulzy na metr, zkušební vzdálenost → zkušební jízda vpřed / vzad podle enkodérů → zápis skutečné dráhy → nové pulzy/m (uložit, opakovat); 2) zkušební úhel → otočka po / proti směru hodin → zápis skutečného úhlu (návrh z IMU) → efektivní rozteč pro otáčení.
- **Navigace po úsecích** (výchozí s novým podvozkem): navigace posílá podvozku úseky „otoč o úhel / ujeď vzdálenost do nejbližšího rohu nebo cíle“, za jízdy je každých 0,35 s obnovuje z polohy SLAM; fáze natočení / jízda / dojezd / relokalizace (při nejisté poloze stojí) / zablokováno. Do cíle dojede s přesností ~2 cm (simulace).
- **SLAM s odometrií podvozku:** pohyb mezi skeny z enkodérů + IMU podvozku jako předpověď (přednost před kamerou).
- Panel Podvozek: stav pohybu na pozici a geometrie. API: POST /api/chassis/move (a, d, v, enc, abort), dcfg ppm.

## 1.78.0
- Nový panel **Podvozek** (Operátor → Podvozek): dráha z odometrie ve 2D (mřížka, start, robot, celá dráha / kolem robota, posun tažením), rychlosti kol (cíl / skutečnost / PWM), diagnostika (enkodéry, zaseknuté kolo, prokluz, IMU), joystick, STOP, režim jízdy (auto / closed / open loop), nastavení jízdy (průměr kola, zuby, vmax, zrychlení, PI), autotune jízdy a otáčení, nulování odometrie.
- API modulu: GET /api/chassis, POST /api/chassis/dcfg, /api/chassis/odo, /api/chassis/tune op 3/4 (autotune jízdy / smazat).

## 1.77.0
- IMU panel → karta podvozku: enkodéry kol – rychlost L/P v mm/s, ujetá vzdálenost, počet hran, upozornění „kolo stojí“ (motor má výkon, enkodér nic).

## 1.76.0
- IMU panel → podvozek: „Kalibrace otáčení podvozku (PID)…“ – podvozek se sám otočí ~2× na místě, změří rozjezd, rychlost a dobíhání a nastaví regulátor otáčení i držení směru. Stav a výsledek na kartě podvozku; přerušení joystickem, STOPem nebo z menu.
- Navigace: režim „Pod dohledem“ (výchozí, Nastavení úloh) – menší odstup od překážek (max 8 cm), až 15 zotavení a 30 s na nový plán, než úlohu vzdá. Nastavitelná nejvyšší rychlost.
- Oprava: nulování akcelerometru podvozku z panelu IMU (op 11/12) API odmítalo.

## 1.75.0
- IMU panel: kalibrace kompasu LiDAR Bridge – nový návod (otočit robotem ~1,5× dokola na místě, dokončí se sama).

## 1.74.0 – SLAM mapa vidět: nad plánem, výrazně, i bez plánu na čtvercové síti
- **Panel Domy**: naučená mapa z lidaru se kreslí **nad** půdorysem (dřív pod ním a byla zakrytá): azurové stěny, zelenošedé volno, průhledné pozadí (`/api/slam/map.png?learned=1`).
- **Obrázek mapy modulu**: naučené stěny azurově (sytost podle jistoty), plán domu tlumeně šedě – je poznat, co robot namapoval. Paprsky lidaru už u zdí plánu nic nemažou (zdi plánu nemizí).
- **Panel SLAM**: původní zobrazení – **jen mapa z lidaru na čtvercové síti** (1 m, každých 5 m silněji) je výchozí; **PLÁN ✓/✗** přepne zobrazení s plánem domu; **BEZ PLÁNU** = robot přestane používat plán a mapuje volně jen z lidaru (plán v panelu Domy zůstane).

## 1.73.0 – SLAM znovu kreslí mapu, panel Domy opraven, Vize sleduje barvu s vyhýbáním a hledáním ztraceného cíle
- **SLAM**: příčina „mapa se netvoří“ – panel Domy nahrával plán do robota jako „jen lokalizace“ a to se pamatovalo i po restartu; když robot nestál na startu, polohu nenašel a mapa se nekreslila. Teď: plán se nahrává vždy jako mapování nad plánem; když robot u startu není (12 neúspěšných skenů), SLAM ho hledá v celém plánu (v testu nalezen po 13 skenech v jiné místnosti); po restartu modulu hledá rovnou v celém plánu. Kompas LiDAR Bridge jen na výslovnou volbu (automaticky jen jeho gyro), kompas podvozku jen když je opravdu z kompasu. Panel SLAM ukazuje, když robot hledá polohu v plánu; ÚLOHY → „Mapovat bez plánu domu“.
- **Panel Domy**: tlačítko Start…, klepnutí bez známé polohy se nejdřív zeptá („Robot stojí tady?“) a nic se nenahrává omylem; „Do robota“ = mapování nad plánem.
- **Vize – Sledovat…**: červený předmět (nebo oranžová, žlutá, zelená, modrá, naučená barva) nebo vybraný objekt; nastavení odstupu, výkonu, tolerance odstínu, sytosti, jasu, min. velikosti a objíždění přes SLAM. Robot drží odstup (v simulaci chyba 0,19 m), **vyhýbá se překážkám podle lidaru** (volný směr nejblíž k cíli, šířka podvozku + rezerva), vzdálený cíl (> 2,5 m) objíždí navigací lidarového SLAM modulu. **Ztracený cíl**: chvíli čeká, dojede na poslední známé místo, pak se otáčí na stranu, kde zmizel, až 360°. Jízda na bod také uhýbá překážkám podle lidaru.
- Testy `FollowTest` (odstup, objetí krabice, znovunalezení, vzdání), SlamTest (robot mimo start).

## 1.72.0 – směr drží IMU podvozku (bez zpoždění telefonu), IMU LiDAR Bridge pro SLAM, Vize a panel Domy pro praxi
- **Autonomní jízda bez kličkování**: navigace už neposílá zatáčení podle gyra telefonu (zpoždění ~1 s → kývání zleva doprava). Posílá chtěný kurz a výkon a směr drží podvozek svým IMU / kompasem v motorové smyčce (jako v ručním režimu). Kurz se počítá vůči kurzu podvozku **v okamžiku skenu** (historie kurzu 2 s v modulu) – zpoždění SLAM ani telefonu se do řízení nepromítne. Relativní kurz funguje i bez kalibrovaného kompasu (jen gyro podvozku). Podvozek bez IMU: původní řízení. Parametr `chassisHdg`, stav `steer` (chassis / phone).
- **SLAM bere IMU LiDAR Bridge** (MPU6050 + QMC5883L, lidar pevně na podvozku): kurz a otočení přicházejí přímo v paketu skenu (přesně synchronní se skenem), kompas jen když je fúzovaný. „Kurz z“: automaticky (bridge → podvozek → modul) / IMU LiDAR Bridge / IMU podvozku / kompas modulu. Měřítko gyra se při změně zdroje učí znovu.
- **Vize**: jízda na bod vede směr podvozkem (`/api/drive/hdg?rel=&age=` – odchylka ze snímku se přičte ke kurzu podvozku v okamžiku snímku, zpoždění kamery 250 ms); bez IMU podvozku původní řízení. Sledovač cíle předvídá posun z otočení robota, mění měřítko při přibližování a ztracený cíl hledá v celém obraze. Kamera modulu se ukládá jako „aktuální modul“ – po přepnutí modulu se Vize připojí k novému.
- **Panel Domy – jednoduchý režim (výchozí)**: Připravit (plán z modelu, start = místnost s robotem, nahrát, mapovat nad plánem), Kde je robot, Úlohy (vysát patro, domapovat, sekat, trasy, hlídky), Domů, Ruční, STOP. Klepnutí = jeď sem (nebo „robot je tady“, dokud nezná polohu), podržení prstu na místnosti = jeď / vysát místnost / robot stojí tady / start. Stav po krocích a „lidar sedí na plán X %“. Původní nástroje v „⚙ Úpravy plánu“.
- Pásy pokrytí počítají odstup od skutečné stěny (okraj buňky), plánovací mřížky na společném rastru – konce pásů u stěn se už nepřeskakují (sekání zóny 94 %).

## 1.71.0 – držení trasy, průjezd úzkým místem 350 mm, vysávání a sekání, mise, fúze lidarového a vizuálního SLAM
- **Jízda po trase (`NavCore.follow`)**: robot drží čáru trasy (pure pursuit po trase, ne A* od bodu k bodu), mezi body nezastavuje, hlídá boční odchylku a směr vůči trase; v ostré zatáčce (> 50°) dojede do rohu a otočí se na místě; dohled nikdy neřeže roh přes překážku. Překážku na trase objede (A* k bodu trasy za překážkou) a vrátí se na čáru; zaseknuté místo přeskočí. Hlídka dokola počítá kola. Stav: postup %, odchylka (aktuální, průměr, max), objížďky.
- **Průjezd úzkým místem** (podvozek 350 mm, výchozí poloměr 0,18 m; starý výchozí 0,25 m se sám přepíše): plánovací mřížka 5 cm s tolerancí půl buňky; v DWA vpředu rezerva 3 cm jen v pásu, který robot opravdu přejede, do stran 5 mm. Úzké místo (průjezd < průměr + 14 cm, překážky z obou stran) se pozná na trase: robot zastaví 55 cm před vjezdem, z lidaru změří osu (nejužší průřez = kolmo na stěnu) a skutečnou šířku (medián 10 měření), natočí se a projede pomalu (7 cm/s) po ose se středěním podle stěn. Užší průjezd než robot odmítne. V simulaci projede mezery 400 / 370 / 360 / **350 mm** bez zásahu do stěny.
- **Pokrytí plochy (`Coverage`)**: pásy tam a zpět po volné ploše SLAM mapy (celá mapa, zóna nebo okolí W × H m), směr pásů sám (nejméně otočení) nebo pevně; rozdělené pásy kolem nábytku, přejezdy po A*. Volitelně obvod. Vysávání (šířka 0,22 m, překrytí 15 %, 0,25 m/s) a sekání (0,30 m, překrytí 20 %, 0,35 m/s).
- **Mise a automatické úlohy** (`POST /api/nav mission=`): Automatické mapování (prozkoumat → uložit mapu → domů), Vysávání (celá mapa / okolí), Zmapovat a vysát, Sekání (celá mapa / okolí), Domů; vlastní mise jako JSON kroků `explore | cover | route | goto | home | wait | save` (`speed`, `skip`). Joystick nebo STOP misi ukončí. Tlačítko **ÚLOHY** v panelu SLAM a výběr úlohy na webu modulu; **Nastavení úloh** (poloměr, šířky, překrytí, rychlosti).
- **Fúze lidarového a vizuálního SLAM** (volitelná, výchozí zap.): panel Vize posílá modulu pohyb z optické odometrie (`/api/slam` `voF/voR/voTh`, 5× za s); lidarový SLAM ho bere jako odhad pohybu mezi skeny a drží se ho tam, kde lidar nerozliší (dlouhá chodba, otevřený prostor); při ztrátě skenu pokračuje podle kamery. Obráceně lidarová poloha drží vizuální mapu (přerovnání při odchylce > 25 cm / 5°). V simulované hladké chodbě: jen lidar ujel 15 m, s kamerou 0,2 m.
- Testy: `NavSimTest` (trasa s překážkou, vysávání 98 % plochy, sekání zóny 90 %, mezery 400–350 mm), `FuseTest` (chodba). **Ověřeno v simulaci, ne na robotu.** Vysavač ani žací motor modul zatím nespíná.

## 1.70.0 – Vize: řízení robota z obrazu, jízda na bod, body lidaru a GPS body v obraze
- **⛶ Max**: obraz kamery přes celou obrazovku s řízením robota – joystick vpravo dole (má vždy přednost), STOP, vrstvy, volba klepnutí; stav jízdy a zpracování nahoře. Zpět = zmenšit.
- **Jízda na bod (opraveno a přepracováno)**: klepnutí do obrazu je teď ve výchozím stavu „jeď sem“ (dřív se učila barva). Když běží lidarový SLAM modulu a zná polohu, jede **navigace modulu** (objede překážky z mapy). Jinak telefon jede **sám podle kamery** (`GoPoint`): cíl drží v souřadnicích optické odometrie a sledovač klepnutého místa ho průběžně zpřesňuje; když cíl zmizí pod spodním okrajem obrazu těsně před robotem, je dosažen. Natočí se na místě (> 30°), pak jede s řízením směru, zpomalí u cíle, zastaví 0,3 m před ním. Bezpečnost: příkazy jen z čerstvého snímku (jinak 0), max. 12 m a 90 s, ztráta polohy i cíle = stop, joystick / STOP / odchod z panelu = stop. První jízda se potvrzuje.
- **Body lidaru v obraze** (vrstva „lidar“, 5× za s z `/api/lidar`): barva podle vzdálenosti (červená < 0,5 m … modrá > 4 m), blízké překážky se svislou čarou k zemi, nejbližší překážka vpředu. V Kamera… výška lidaru a posun kamery vůči lidaru.
- **GPS body v obraze**: body trasy z mapy (`/api/route`), uzly GNSS (RTK základna, dron) a vlastní body – v zorném poli špendlík se jménem a vzdáleností, mimo něj šipka u okraje se směrem; trasa jako čára po zemi. Poloha robota z RTK uzlu na robotu (LiDAR Bridge, FIX/FLOAT), jinak z GPS modulu; kurz z kompasu podvozku / modulu, jinak ze směru pohybu.
- **Uložit GPS bod sem**: klepnutí na zem uloží bod se souřadnicemi (poloha robota + kurz + vzdálenost v obraze).
- Testy `GoTest` (jízda na bod s odometrií a sledovačem, jen s odometrií s driftem 5 %, jen se sledovačem, ztráta všeho; promítání GPS bodů). **Ověřeno v simulaci, ne na robotu.**

## 1.69.0 – ostrá SLAM mapa při opakovaných průjezdech, pevné zdi z plánu domu
- **Ostré stěny** (`sharp`, výchozí zap.): zásah lidaru do 10 cm od ověřené stěny (≥ 3 zásahy) ve směru paprsku tu stěnu posílí, místo aby vedle ní vznikla druhá. Konec paprsku ověřenou stěnu nemaže. Stěny zůstávají 1–2 buňky tenké i po mnoha průjezdech.
- **Pevné zdi z plánu domu** (`lock`, výchozí zap.): s připravenou mapou z panelu Domy (režim „mapovat nad plánem“) patří zásahy do 15 cm od zdi plánu té zdi – lidar je nezapisuje ani nezdvojuje. Do mapy přibývá jen nábytek a překážky; tvar domu daný plánem se nemění.
- **ZOSTŘIT** (panel SLAM v aplikaci, web modulu „Zostřit mapu“, `POST /api/slam?sharpen=1`): jednorázově ztenčí už rozmazanou mapu – v každém místě stěny najde její směr a napříč nechá jen nejsilnější řádek, smaže osamělé body a zásahy u zdí plánu.
- Simulace domu (3 místnosti, nábytek, chodící člověk, gyro s chybou měřítka, rušený kompas; `hosttests` `SlamTest`), 6 kol stejnou trasou:

  | | dřív | teď |
  |---|---|---|
  | bez plánu: stěny mimo skutečnou zeď > 10 cm | 2,7 % → 13,3 % | 0,2 % → 0,9 % |
  | bez plánu: průměrná tloušťka / max. chyba polohy | 5,2 cm / 0,24 m | 2,2 cm / 0,07 m |
  | s plánem domu: stěny mimo zeď | 1,4 % → 8,6 % | 0,0 % → 1,2 % |
  | stará rozmazaná mapa po ZOSTŘIT | 13,3 % | 6,8 % |

  Pokrytí stěn a nábytku zůstalo stejné (nic se neztratilo). **Ověřeno v simulaci, ne na robotu.**

## 1.68.0 – kontrola vazeb, opravy a optimalizace
- Panel Lidary: přepnutí zdroje lidaru (most / dron / auto) konečně funguje (`/api/lidar/source` přijímá GET).
- Vize: bez pádu při výměně snímku, mrtvé pásmo proti ujíždění při stání, zarovnání celé mapy se SLAM modulu (bez skoku stopy), smyčky podle vzhledu (rychlejší na dlouhé trase), rozmazání a značky bez zbytečných alokací, pohyb pozná otáčení kamery, u kamery dronu měřítko z výšky MTF-01P, proud se při zavření hned odpojí.
- INAV: „OCHRANA BEZ DAT“, když hub přestane posílat data o stropu a překážkách.
- IMU: natočení podvozku na kurz upozorní, když kurz není z kompasu.
- Test `tests/test_bindings.py` (vazby firmware ↔ modul ↔ aplikace), slabá místa a návrhy v `AUDIT-CZ.md`.

## 1.67.0 – panel Vize (zpracování obrazu z kamer)
- **Operátor › Vize** (tlačítko vlevo i Menu): obraz z kamery modulu, ESP32-CAM 1/2/3 nebo vlastní MJPEG adresy se zpracovává v telefonu operátora (vlastní algoritmy v čisté Javě, bez knihoven):
  - **Optická odometrie**: body obrazu (FAST + ORB) pod horizontem se promítnou na zem, výška kamery dává měřítko v metrech; RANSAC najde posun a otočení robota. Volitelně se otočení spojí s kurzem IMU robota. Funguje i pro dron s kamerou dolů (sklon 90°).
  - **Vizuální SLAM**: klíčové snímky po 25 cm / 12°, uzavírání smyček (chyba se rozloží po trajektorii), znovunalezení po ztrátě.
  - **3D skenování** z pohybu kamery (triangulace stop bodů) a **mapa prostoru** shora (trajektorie, klíčové snímky, body na zemi, 3D body barevně podle výšky, objekty).
  - **Objekty**: značky MAROS (32 čísel, vzdálenost a poloha; „Značky“ uloží PNG k tisku), barevný objekt naučený klepnutím, pohyb v obraze, sledování vybraného objektu (podržet prst), obličeje (Android). Každý objekt má ID a polohu na mapě.
  - **Trasy v obraze (AR)**: trasa a plánovaná cesta navigace modulu, cíl a vlastní ujetá trasa vykreslené na zemi v obraze. **Jet sem**: klepnutí na zem pošle cíl navigaci modulu.
  - **Uložit**: `MAROS/vision/<čas>/` – `sken.ply` (mračno bodů), `trajektorie.csv`, `objekty.csv`, `souhrn.json`.
- Testy na PC: `hosttests/run.sh` (syntetická scéna: odometrie 2 % na 12,7 m, chyba po 2 kolech 3 cm, smyčky, 3D body na stěnách, značky do 3 % vzdálenosti, dron s kamerou dolů).


## 1.213.0 – Plánovač misí
Operátor › tlačítko **Plánovač misí** (nebo Menu › „Plánovač misí…“).
- **Mapa**: klepnutí přidá bod (na čáře ho vloží mezi body), tažením se bod posouvá. Vpravo detail bodu: výška, rychlost, čekání, brána, přesná poloha. Dole výškový profil s terénem a budovami, tažením bodu se mění výška. Zpět / vpřed 80 kroků.
- **Stroj**: TBS Discovery, Bixler 2, Toro 300, F4U Corsair, T-Rex 450 a 250, RC auto. Podle něj se počítá rychlost v zatáčkách a kontroluje poloměr a stoupání. Limity jsou odhad podle simulace a dají se změnit.
- **Efekty**: 14 tvarů (spirála, osmička, kruh, fasáda, FPV trať s branami…), vloží se kolem středu mapy.
- **Křivky (experimentální)**: Bézier s vektorem v každém bodě a B-spline. INAV křivky neumí, při nahrání se nahradí hustšími body.
- **Kontrola**: terén (výškopis), budovy (OpenStreetMap), nejvyšší výška, vzdálenost, limity stroje. Stromy a dráty nevidí.
- **Simulace 3D**: let po trajektorii se zvoleným strojem, úprava bodů přímo ve 3D, „Hotovo“ vrátí změny do plánovače. Pohyb páčkou řízení převezme, po 3 s bez páčky trajektorie pokračuje.
- **Soubory** (`MAROS/missions`): plán MAROS, INAV `.mission`, mise pro PC, GPX, KML, CSV; trasa pro podvozek do `MAROS/routes`.
- **Nahrání do INAV**: jen odarmovaný řadič, po nahrání se celá mise přečte zpět a porovná. Telefon nearmuje ani misi nespouští.
- Test na PC: `FlightPlanTest` v `hosttests/run.sh`. V telefonu a na skutečném stroji zatím nevyzkoušeno.

## 1.214.0 – lobby plánovače misí
- Plánovač začíná výběrem režimu. Režim sám nastaví stroje, křivku, nabídku efektů a co dělá tlačítko pro nahrání. Každý režim si pamatuje svůj rozdělaný plán.
  - **Mise pro INAV**: body, přímé nebo hladké úseky, nahrání do řadiče (TBS Discovery a letadla s INAV).
  - **Vlastní křivky** (experimentální): Bézier s vektory, B-spline, všechny létající stroje. Zatím simulace.
  - **FPV trať**: nový bod je brána, první efekt je FPV trať. Zatím simulace.
  - **Letadla a heli**: Bixler 2, Toro 300, Corsair, T-Rex 450 a 250. Trajektorii letí řadič Fly Unit (od 1.217.0).
  - **RC auto**: trasa po zemi, uloží se pro podvozek do `MAROS/routes`.
  - **Otevřít soubor**: režim se vybere podle obsahu.
- Soubor › „Zkopírovat trasu do jiného režimu…“; křivky, které nový režim neumí, se rozloží na body.
- Tlačítko Zpět v editoru vrací do lobby. Plán rozdělaný v 1.213.0 se převezme.

## 1.215.0 – let po křivce se Sensor Hub Drone
- Plánovač › Vlastní křivky nebo FPV trať › **Do stroje… › Letět po křivce**: panel najde hub v síti, nahraje celou křivku a ověří ji, ukazuje stav a důvod, proč ještě nejde startovat (česky), polohu dronu v mapě, a má tlačítka Vzlétnout a letět, Pauza / Pokračovat, Přistát teď, VYPNOUT MOTORY.
- Limity (výška, geofence, rychlost) hlásí hub, telefon je před nahráním zkontroluje. Trasu nad budovou nebo bez výškových dat nenahraje.
- Vzlet je možný jen při zapnutém přepínači autority na vysílači. Potřebuje firmware Sensor Hub Drone z balíčku 2.9.430.
- Výchozí výšky v těchto režimech jsou 2–7 m (dosah dálkoměru dronu).
- Ověřeno na PC proti skutečnému kódu hubu a napodobenině INAV; na skutečném dronu zatím ne.

## 1.228.0 – nový vzhled celé aplikace

- **Jednotný vzhled:** stejné barvy, zaoblená tlačítka a karty, čitelnější písmo. Dialogy, vstupní pole, zaškrtávátka a posuvníky už nevypadají jako z Androidu 2.3. Zelená znamená spustit, červená zastavit nebo smazat, modrá vybrané a hlavní akce.
- **Operátor:** vlevo úzká lišta s ikonami. STOP je nahoře napevno a neodroluje, ani když je otevřený přehled panelů. Pod ním Panely, Modul, Foto, Světlo, Zoom, Mapa, SLAM a Simulace. Zapnutá mapa a SLAM svítí modře.
- **Panely:** všechno ostatní je v přehledu s ikonami po skupinách (Létání a jízda, Poloha a senzory, Obraz, Rádio a spojení, Modely a data, Připojený modul, Hlava, Aplikace). Nahrazuje dlouhý sloupec tlačítek i textové Menu. Smazání tras se teď ptá.
- **Horní lišta panelů:** šipka zpět vlevo, nadpis, akce vpravo. Co se na úzký displej nevejde, je v další řadě (dřív se nadpis lámal po písmenech).
- **Komunikace:** karta slotu ukazuje jen to podstatné a štítek Běží / Chyba. Piny, statistiky a výpočet dosahu jsou pod „Podrobnosti“, méně časté akce pod „Další…“.
- **Modul (úvodní obrazovka):** adresa a stav nahoře, chybějící povolení jako karty s vysvětlením.
- **Údaje přes obraz:** řádky mají podklad, takže jdou číst i na světlém obrazu, a na výšku se nepřekrývají s náhledy ani s joystickem.
- **Podvozek:** na výšku jsou tlačítka nad joystickem přes celou šířku.
- Popisek, který se do úzkého tlačítka nevejde, se zmenší. Tlačítka a řádky, kterým se nezměnil obsah, se už při každém obnovení nepřekreslují.
- Vzhled se dá měnit na jednom místě: `compat/Look.java` (barvy), `Btn`, `Bar`, `Grid`, `Icon` a `res/values*/styles.xml`.

## 1.227.0 – Meshtastic: víc kanálů a převzetí sítě odkazem
- Komunikační centrum → Nastavení: rychlost sítě, přesný kmitočet a až 8 kanálů s klíči. Tlačítko „Převzít odkazem“ nastaví všechno z odkazu, který sdílí aplikace Meshtastic (ze schránky se předvyplní).
- Zprávy ukazují kanál a dá se vybrat, do kterého psát. Když nic nechodí, panel napíše proč (nic neslyší / jiný kanál nebo klíč).
- Komunikace → karta slotu: „Funkce…“ změní funkci a uzel k ní sám nastaví rádio, „Spojení…“ nastaví hotové spojení na základně i dronu, „Zkontrolovat zapojení“ projde dráty modulu, který neodpovídá. Kmitočet se ukazuje a zadává na 4 desetinná místa.
- Potřebuje firmware základny / hubu 2.9.454.

## 1.226.0 – volba IMU v hubu

- **Sensor Hub Drone umí dvě sady čidel:** GY-80, nebo GY-521 + GY-273 + BMP390. Hub pozná sám, která je připojená, i za chodu. Ručně se vybírá v panelu IMU → „Vybrat čidlo“, nebo na webu hubu v Nastavení.
- Každá sada má vlastní kalibraci, takže se při přepnutí nemusí kalibrovat znovu.
- Panel IMU ukazuje, co hub na I2C našel, i když IMU chybí.

## 1.225.0 – pevná poloha základny

- **Pevná poloha základny natrvalo:** v mapě podrž prst na místě antény → „Tady stojí anténa RTK základny“, nebo GNSS → RTK → POLOHA a vlož souřadnice třeba z Mapy.cz. Základna ji použije hned po zapnutí a sama ji už nepřepíše. Zruší ji SURVEY-IN. (Firmware základny 2.9.445+.)
- **OPRAVA:** slabý příjem hubu se nehlásil, když hub používal 15 a víc družic. Teď je vidět počet silných družic zvlášť u základny, u hubu a společných.

## 1.224.0 – RTK bez modulu Phone

- **Mapa a simulace ukazují základnu i Sensor Hub bez modulu Phone.** Polohy se berou přímo z Wi-Fi (UDP 4216); když je zapnutý i modul, platí čerstvější údaj.
- GNSS → RTK: nahoře je jedna věta, jestli RTK jede, a když ne, kde to vázne (základna uvnitř, nezná polohu, korekce nedochází, slabý příjem hubu) a co s tím.
- FLOAT: ukáže, kolik silných signálů mají základna a hub společných (na FIX zhruba 12 a víc), a upozorní na starý firmware přijímače.
- Karty v Přehledu: texty vpravo už nepřetékají.
- **OPRAVA:** ruční příkazy do základny po TCP končily chybou `odeslání: null` a vůbec neodešly (SURVEY-IN, POLOHA, ULOŽIT, STAV). Teď jdou na pozadí a v pořadí.
- SURVEY-IN má předvyplněno 100 s / 100 m (dřív 3600 s / 1,5 m, což doma u okna nikdy neskončilo).
- Po návratu do aplikace se mrtvé spojení se základnou obnoví hned.

## 1.223.0 – kalibrace stereo kamer

- Stereo → **Kalibrace**: šachovnice 9 × 6 rohů, pole 25 mm (`kalibracni-sachovnice-A4.pdf`, tisk na 100 %). Aplikace sama pozná šachovnici v obou obrazech, vede k potřebným polohám, snímky ukládá v klidu a pípne, po dostatku poloh vše spočítá.
- Výsledek: ohniska, zkreslení objektivů, rozestup a natočení kamer, chyba v pixelech. Rozmazané a nesoučasné snímky vyřadí, prohozenou levou a pravou kameru opraví.
- Hloubka se počítá ze srovnaných obrazů, s přesností pod pixel a rychleji. Oba snímky se stahují najednou.
- **OPRAVA:** výchozí ohnisko 700 px dávalo vzdálenost asi 5× větší. Bez kalibrace se teď bere odhad pro běžný objektiv.
- **OPRAVA:** kontrola jednoznačnosti zahazovala i správné body; daleko je modře (dřív zeleně).

## 1.222.0 – 3D mapa na grafickém čipu, bez mlhy

- Panel Mapa ve 3D kreslí celý grafický čip: terén, silnice, koleje, domy, nemovitosti, letadla i vozidla. Názvy, trasa a značky jsou ve stejném snímku a leží přesně na viditelném terénu, takže při otáčení neujíždějí.
- **Modrá mlha v dálce je pryč**, v mapě i v 3D simulaci. Obraz je čistý až po okraj terénu.
- Silnice, koleje a trasy ve 3D zakryje kopec nebo dům. Domy mají střechy a okna, v dálce okna nezrní. Názvy ulic jsou ve 3D vidět častěji.
- Mezi dlaždicemi terénu nejsou spáry.
- Starý telefon bez OpenGL ES 2 nebo chyba grafiky: mapa se sama vrátí ke kreslení procesorem. Vypnout jde stejnou volbou jako u simulace (Vykreslování 3D přes OpenGL).

## 1.221.0 – D800: konec vypadávání obrazu a kolísání otáček

- **Příčina:** hub posílal každých 12 bodů zvlášť, asi 1800 Wi-Fi paketů za sekundu na každý telefon. Část se ztrácela a aplikace po každé ztrátě zahodila celou rozpracovanou otáčku.
- **Hub (2.9.436):** posílá dávky po 15 paketech lidaru a v každé zopakuje i minulou dávku, asi 120 paketů za sekundu. Ztráta jedné dávky nic nestojí. Telefon, který odešel, už data nedostává. Starší aplikace dostává data postaru.
- **Aplikace (1.221.0):** ztracený paket stojí jen svých 12 bodů, zbytek otáčky zůstane. Funguje i se starým firmwarem hubu. Panel Surová data chybějící úhly dokreslí z minulé otáčky; SLAM bere jen skutečné body.
- **Hz:** otáčky se berou přímo z údaje lidaru. Zvlášť je „přijato/s“ a „úplnost“ otáčky v procentech.
- `/api/d800` má navíc `rxHz` a `cover`. Hub hlásí do logu vadné pakety z lidaru a neodeslané datagramy.

## 1.220.1 – názvy, trasa a silnice drží v 3D na terénu

- Simulace 3D: názvy měst a ulic, značky, trasa, ploty a cíle se kreslí v grafickém čipu ve stejném snímku jako terén (`GlCanvas`, `GPath`). Dřív ležely na samostatné vrstvě a při otáčení pohledu se proti terénu rozjížděly. Na horní vrstvě zůstal jen HUD.
- Silnice, trasa a popisky berou výšku přímo ze sítě terénu, která je v daném snímku vidět; silnice v dálce už nejsou zvednuté nad terén.
- Terén pod silnicemi je jemnější i dál než 450 m (jen kde silnice jsou).
- Mapa ve 3D pohledu (panel Mapa) se nezměnila, kreslí ji zatím procesor.

## 1.220.0 – DJI Mavic Pro v plánovači, export pro Litchi
- **Nový režim Mavic (Litchi)**: stroj DJI Mavic Pro (2016), kamera (video, fotky po metrech, sklon, cíl s výškou), vítr a odhad baterie i s návratem. Kontrola hlídá baterii, vítr a pravidla Litchi.
- **Export `.litchi.csv`** pro Litchi Mission Hub a čtení stejného formátu zpět (metry i stopy). Přímky = Straight Lines, křivky se nahradí nejvýš 99 body s oblouky do 0,5 m od plánu. Po uložení se ukáže postup nahrání; Path Mode, Heading Mode a Finish Action v souboru nejsou a nastavují se v Litchi ručně.
- **Letový model Mavicu** (`Mavic.java`): zpoždění náklonu, rozjezd a brzdění, odpor vzduchu, vítr s nárazy, nepřesnost GPS a spotřeba podle údajů výrobce. Konstanty regulace jsou odhad.
- **Demo**: čtyři kapitoly s Mavicem a dvě hotové tratě (Filmový oblet, Mapování pole).
- **Konec trasy v simulaci**: dron opravdu přistane nebo se vrátí domů, dřív zůstal viset.
- **OPRAVA**: před bodem s čekáním stroj zatáčel už do dalšího úseku a mohl se u něj zdržet.

## 1.219.0 – stíny z grafiky, zvuk bran, rychlejší simulace
- **Zvuk průletu bránou** už není výbuch: krátké měkké pípnutí, za dokončené kolo stoupající znělka, nejlepší kolo má o tón víc. Motory závodního dronu zní podle skutečného tahu.
- **Stíny v simulaci**: dům, budovy, stroje a předměty vrhají stín na zem, silnice i stěny. Stěna modelu domu odvrácená od slunce je tmavší. Slunce je pevné (jihovýchod, 50°).
- **Dům kreslí celý grafický čip**, i zevnitř a v řezu patrem. Dřív ho v těchto pohledech skládal procesor znovu každý snímek.
- Na slabém telefonu se stíny samy uberou, když pomůžou plynulosti.
- Hledání překážek kolem aut na ostrově je výrazně rychlejší, výsledek srážek stejný.

## 1.218.1 – oprava dema Závodní 3D
- **OPRAVA:** v režimu Závodní 3D dron neodstartoval a stále hlásil „Řídíš ručně – trajektorie pokračuje za 3 s bez páčky“. Páčka plynu ve FPV zůstává dole a aplikace to brala jako řízení pilotem. Plyn, který stojí, se teď za zásah nepočítá; platí to i pro potenciometr ovladače MAROS RC Remote.
- Když závodní dron za letu převezmeš, plyn se nastaví na visení, aby hned nespadl.
- Slalom mezi lampami: na cvičné mapě dron nesrazí projíždějící auto.
- Všech 24 kapitol a 16 tratí proletělo na PC skutečným kódem simulace (ne na telefonu).

## 1.218.0 – ovladač MAROS RC Remote v simulaci
- Simulace se sama spojí s MAROS RC Remote, když má na webu vybráno *Simulace v telefonu*. Ukáže „Řídí ovladač“, dotyk na páčce na displeji má přednost.
- Letadlo: plyn je přímo plynová páka. Dron a vrtulník: střed plynu drží výšku, ve FPV řídí tah. Auta, robot a motorky: jízda pravou pákou.

## 1.217.0 – trajektorie do Fly Unit
- **Letadla a heli** a **Vlastní křivky** s letadlem nebo vrtulníkem: *Nahrát…* → *Letět po trajektorii (Fly Unit)*. Panel jednotku sám najde, nahraje trajektorii s ověřením a ukazuje stav, výšku a odchylku. Start, pauza, *Kroužit na místě* / *Přistát teď*.
- Vzlétneš vždy ručně; převzetí hlídá přepínač AUTO na vysílači. Výšky se přepočítají na místo, kde byl model zapnutý.
- Kontrola proti mezím nastaveným ve Fly Unit a proti typu modelu.

## 1.216.0 – demo a lekce plánovače, hotové tratě, Závodní 3D
- **Demo a lekce** u každého režimu v lobby: 4 kapitoly (Tvorba, Ovládání, Simulace, Extrém), dohromady 24. „Ukázka“ rovnou letí v simulaci s titulky, „Lekce“ vede po krocích a pozná splněný úkol. Úpravy kapitoly se pamatují, „Vrátit původní trať“ je zruší.
- **Cvičné mapy**: herní ostrov, FPV park a nová **závodní hala** (7 čtvercových bran, dvojitá brána na Split-S; inspirace výzkumnou tratí v Curychu, vlastní rozvržení). Ve 2D i 3D, bez internetu.
- **Umístit do reality…**: místo (naposledy plánované, telefon, dron), velikost, natočení a rychlost. Trasa z cvičné mapy nejde nahrát do stroje, dokud se neumístí.
- **Hotové tratě** (lobby nebo Efekty): 16 tratí pro TBS Discovery, Bixler 2, Toro 300, Corsair, T-Rex 450 a 250, RC auto a závodní FPV dron.
- **Závodní 3D**: dron řízený směrem tahu (přemet, Split-S, let vzhůru nohama), rychlost podle největšího tahu, čas kola a brány. Jen simulace; skutečný dron potřebuje přímé řízení tahu (Fly Unit) a v hale polohu bez GPS.
- Test `DemoTest`: všechny kapitoly a tratě proletí zjednodušeným modelem stroje bez nárazu.
