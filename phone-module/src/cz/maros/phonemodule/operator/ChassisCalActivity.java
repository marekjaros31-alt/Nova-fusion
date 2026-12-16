package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.InputType;
import android.view.Gravity;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Kalibrace geometrie podvozku po krocich (zaklad odometrie):
 *  1. pojezd: roztec kol, pulzy na metr, testovaci vzdalenost -> testovaci jizda vpred / vzad (podle enkoderu) -> operator zmeri
 *     skutecnou drahu -> nove pulzy/m = puvodni * (draha podle enkoderu / skutecna); ulozit, opakovat.
 *  2. otocka: testovaci uhel (360) -> otocka po / proti smeru hodin podle enkoderu -> operator zada skutecny uhel (napoveda: IMU)
 *     -> novy efektivni rozchod = puvodni * (uhel podle enkoderu / skutecny); ulozit, opakovat.
 * Podvozek jede sam (POST /api/chassis/move, enc=1): profil rozjezdu a dojezdu, vypnuti v toleranci.
 */
public class ChassisCalActivity extends Activity {
    private final Handler h = new Handler();
    private RemoteApi api;
    private float d;
    private String url = "";
    private int step = 1;
    private LinearLayout body;
    private TextView live, title;
    private EditText eTrack, ePpm, eDist, eReal, eAng, eRealA;
    private TextView result;
    private JSONObject last; private long lastAt;
    private boolean busy;
    // probihajici test
    private int testId = -1; private long testAt; private boolean testDrive; private double testTarget;
    private double encDone = Double.NaN;       // draha [mm] / uhel [deg] podle enkoderu po dokonceni
    private double imuAcc, imuPrev = Double.NaN;   // uhel z IMU behem otocky (napoveda)
    private int resendLeft;
    // vychozi hodnoty pred prvnim spojenim: 20 zubu clony, kolo 70 mm, obe hrany -> 2*20/(pi*70 mm) = 181.9 pulzu na metr
    private double ppmNom = 2 * 20 / (Math.PI * 0.070), ppmCur = ppmNom, trackCur = 255;
    private double pendPpm = Double.NaN, pendTrack = Double.NaN;   // spocitano, jeste neulozeno
    private double sentPpm = Double.NaN, sentTrack = Double.NaN;   // odeslano, ceka na potvrzeni ze stavu podvozku
    private long sentAt;
    private Button saveBtn;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        api = new RemoteApi(h);
        String u = getIntent().getStringExtra("url");
        if (u != null) url = u;
        api.setBase(url);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = new LinearLayout(this);
        bar.setGravity(Gravity.CENTER_VERTICAL);
        bar.setBackgroundColor(0xFF1B242C);
        title = new TextView(this);
        title.setTextColor(Color.WHITE); title.setTextSize(16); title.setTypeface(Typeface.DEFAULT_BOLD);
        bar.addView(title, new LinearLayout.LayoutParams(0, -2, 1));
        bar.addView(btn("STOP", 0xFFC62828, new Runnable() { public void run() { stopTest(); } }), new LinearLayout.LayoutParams((int) (90 * d), (int) (46 * d)));
        bar.addView(btn("Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), new LinearLayout.LayoutParams((int) (80 * d), (int) (46 * d)));
        root.addView(bar);
        live = new TextView(this);
        live.setTextColor(0xFFFFE082); live.setTextSize(15); live.setPadding((int) (10 * d), (int) (6 * d), (int) (10 * d), (int) (6 * d)); live.setBackgroundColor(0xFF15202A);
        root.addView(live);
        ScrollView sv = new ScrollView(this);
        body = new LinearLayout(this); body.setOrientation(LinearLayout.VERTICAL); body.setPadding((int) (12 * d), (int) (6 * d), (int) (12 * d), (int) (12 * d));
        sv.addView(body);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
        build();
    }

    @Override protected void onResume() { super.onResume(); h.post(poll); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(poll); }

    // ------------------------------------------------------------ obrazovky

    private void build() {
        body.removeAllViews();
        result = null; eReal = eRealA = null; saveBtn = null; pendPpm = pendTrack = Double.NaN;
        if (isTwin || (isCar && carMode == 1 && step == 1)) {              // lode bez enkoderu: pojezd nejde zmerit; lod s kormidlem jen kruh
            if (isTwin) {
                title.setText("  Kalibrace – loď 2× vrtule");
                note("Loď nemá enkodéry, takže pulzy na metr ani rozchod se nekalibrují. Kurz drží IMU s kompasem – zkalibruj ho v panelu IMU (kalibrace kompasu, otočit loď 360°). "
                        + "Rychlost při plném tahu (model dráhy) nastav ve Nastavení… → vmax, řízení kurzu v Podvozek → Loď…. Polohu za jízdy opravuje SLAM / GPS.");
                LinearLayout r = row(); r.addView(btn("Zavřít", 0xFF37474F, new Runnable() { public void run() { finish(); } }), wl()); body.addView(r, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
                return;
            }
            step = 2;
        }
        if (step == 1) {
            title.setText("  Kalibrace podvozku – 1/2 pojezd");
            note("Zadej rozteč kol a předpokládaný počet pulzů na metr (počítají se obě hrany clony, tj. 2 na zub). Robot ujede zkušební vzdálenost "
                    + "podle enkodérů. Změř skutečně ujetou dráhu (třeba od přední hrany podvozku po značku) a zapiš ji – z toho se spočítají přesné pulzy na metr.");
            eTrack = field("Rozteč kol [mm]", fmt(trackCur, 0));
            ePpm = field("Pulzy na metr" + (ppmNom > 0 ? String.format(Locale.US, " (jmenovitě %.1f z průměru kola a zubů)", ppmNom) : ""), ppmCur > 0 ? fmt(ppmCur, 1) : "");
            eDist = field("Zkušební vzdálenost [mm]", "1000");
            LinearLayout r = row();
            r.addView(btn("▲ Vpřed", 0xFF2E7D32, new Runnable() { public void run() { startDrive(1); } }), wl());
            r.addView(btn("▼ Vzad", 0xFF2E7D32, new Runnable() { public void run() { startDrive(-1); } }), wl());
            body.addView(r, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            eReal = field("Skutečně ujeto – změřeno [mm]", "");
            result = text("");
            LinearLayout r2 = row();
            r2.addView(btn("Spočítat", 0xFF1565C0, new Runnable() { public void run() { calcDrive(); } }), wl());
            r2.addView(saveBtn = btn("Uložit do podvozku", 0xFF455A64, new Runnable() { public void run() { savePending(); } }), wl());
            body.addView(r2, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            r2 = row();
            r2.addView(btn(isCar ? "Dál: kruh ▶" : "Dál: otočka ▶", 0xFF37474F, new Runnable() { public void run() { saveGeometry(null, null); step = 2; build(); } }), wl());
            body.addView(r2, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            note("Tip: opakuj, dokud skutečná dráha nesedí na ±5 mm. Jízda vzad ověří, že obě kola počítají stejně.");
        } else if (isCar) {
            title.setText(carMode == 1 ? "  Kalibrace lodi – kruh na plné kormidlo" : "  Kalibrace RC auta – 2/2 kruh na plný rejd");
            note(String.format(Locale.US, carMode == 1
                    ? "Loď objede kruh s plným kormidlem (%.1f°) – podle modelu o průměru vpravo %.0f / vlevo %.0f mm. Změř průměr kruhu (bóje, břeh, GPS stopa) a zapiš ho – spočítá se poloměr otáčení pro každou stranu zvlášť."
                    : "Auto objede kruh s plným rejdem (%.1f°). Podle modelu má střed zadní nápravy opsat kruh o průměru vpravo %.0f / vlevo %.0f mm. "
                    + "Označ si stopu středu zadní nápravy v nejvzdálenějších bodech, změř skutečný průměr a zapiš ho – spočítá se efektivní rozvor pro každou stranu zvlášť, "
                    + "aby oblouky, otočky popojížděním a odometrie bez IMU seděly. Projeď obě strany.", carSmax, 2 * sideR(1), 2 * sideR(-1)));
            LinearLayout r = row();
            r.addView(btn("↻ Kruh vpravo", 0xFF2E7D32, new Runnable() { public void run() { startCircle(1); } }), wl());
            r.addView(btn("↺ Kruh vlevo", 0xFF2E7D32, new Runnable() { public void run() { startCircle(-1); } }), wl());
            body.addView(r, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            eRealA = field("Skutečný průměr kruhu [mm]", "");
            result = text("");
            LinearLayout r2 = row();
            r2.addView(btn("Spočítat", 0xFF1565C0, new Runnable() { public void run() { calcCircle(); } }), wl());
            r2.addView(saveBtn = btn("Uložit do podvozku", 0xFF455A64, new Runnable() { public void run() { saveCircle(); } }), wl());
            body.addView(r2, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            r2 = row();
            r2.addView(btn("◀ Zpět na pojezd", 0xFF37474F, new Runnable() { public void run() { step = 1; build(); } }), wl());
            r2.addView(btn("Hotovo", 0xFF37474F, new Runnable() { public void run() { finish(); } }), wl());
            body.addView(r2, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            note("Tip: projeď oba směry – rozdíl ukáže nesouměrný rejd (dolaď střed rejdu v panelu Podvozek → Auto…).");
        } else {
            title.setText("  Kalibrace podvozku – 2/2 otočka");
            note("Robot se otočí o zkušební úhel podle enkodérů (z rozteče kol). Sleduj značku na podvozku proti značce na podlaze a zapiš, o kolik se skutečně otočil "
                    + "(např. 350° = nedotočil, 370° = přetočil). Navrženou hodnotu z IMU můžeš převzít. Z toho se spočítá efektivní rozteč pro otáčení (smyk kol).");
            eAng = field("Zkušební úhel [°]", "360");
            LinearLayout r = row();
            r.addView(btn("↻ Po směru hodin", 0xFF2E7D32, new Runnable() { public void run() { startTurn(1); } }), wl());
            r.addView(btn("↺ Proti směru", 0xFF2E7D32, new Runnable() { public void run() { startTurn(-1); } }), wl());
            body.addView(r, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            eRealA = field("Skutečně otočeno [°]", "");
            result = text("");
            LinearLayout r2 = row();
            r2.addView(btn("Spočítat", 0xFF1565C0, new Runnable() { public void run() { calcTurn(); } }), wl());
            r2.addView(saveBtn = btn("Uložit do podvozku", 0xFF455A64, new Runnable() { public void run() { savePending(); } }), wl());
            body.addView(r2, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            r2 = row();
            r2.addView(btn("◀ Zpět na pojezd", 0xFF37474F, new Runnable() { public void run() { step = 1; build(); } }), wl());
            body.addView(r2, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            r2 = row();
            r2.addView(btn("Hotovo", 0xFF37474F, new Runnable() { public void run() { finish(); } }), wl());
            body.addView(r2, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            note("Tip: zkus oba směry – rozdíl ukáže nestejná kola. Rozteč kol se pak používá pro odometrii bez IMU a pro přesné otočky v navigaci.");
        }
    }

    // ------------------------------------------------------------ testy

    private void startDrive(int dir) {
        if (!saveGeometry(eTrack, ePpm)) return;
        double dist = num(eDist, 1000);
        if (dist < 100 || dist > 10000) { toast("Zkušební vzdálenost 100–10000 mm"); return; }
        go(0, dir * dist, true);
    }

    private void startTurn(int dir) {
        double a = num(eAng, 360);
        if (a < 30 || a > 1080) { toast("Zkušební úhel 30–1080°"); return; }
        imuAcc = 0; imuPrev = Double.NaN;
        go(dir * a, 0, false);
    }

    // ---- RC auto: kruh na plny rejd -> efektivni rozvor (rozvor = polomer * tan(rejd))
    private boolean isCar, isTwin; private int carMode, circleDir = 1; private double carWb = 260, carWbL = 260, carWbR = 260, carSmax = 28, carMinR = 489, pendWb = Double.NaN, sentWb = Double.NaN; private String sentKey = "wb";
    private double sideWb(int dir) { return dir > 0 ? carWbR : carWbL; }
    private double sideR(int dir) { return sideWb(dir) / Math.tan(Math.toRadians(carSmax)); }
    private void startCircle(int dir) {
        circleDir = dir; testDrive = false; encDone = Double.NaN; testId = -1; resendLeft = 0; if (eRealA != null) eRealA.setText(""); pendWb = Double.NaN;
        Map<String, String> q = new HashMap<String, String>();
        String path;
        if (carMode == 1) { q.put("a", String.valueOf(dir * 360)); q.put("d", "0"); q.put("v", "0"); q.put("enc", "0"); path = "/api/chassis/move"; }   // lod: otocka = kruh na plne kormidlo
        else { q.put("r", fmt(sideR(dir), 0)); q.put("dir", String.valueOf(dir)); q.put("turn", "360"); path = "/api/chassis/circle"; }
        testAt = SystemClock.uptimeMillis();
        api.postTo(url, path, q, new RemoteApi.Result() { public void done(JSONObject o, String err) { if (o != null) testId = o.optInt("id", -1); else toast("Povel neprošel: " + err); } });
        setLive(dir > 0 ? "Jede kruh vpravo…" : "Jede kruh vlevo…");
    }
    private void calcCircle() {
        double dReal = num(eRealA, Double.NaN);
        if (Double.isNaN(dReal) || dReal < 200) { toast("Zapiš změřený průměr kruhu v mm"); return; }
        double nwb = dReal / 2 * Math.tan(Math.toRadians(carSmax)), wb0 = sideWb(circleDir), r0 = sideR(circleDir);
        if (nwb < 50 || nwb > 3000 || Math.abs(nwb / wb0 - 1) > 0.7) { toast("Výsledek mimo rozumný rozsah – zkontroluj měření"); return; }
        pendWb = nwb;
        result.setText(String.format(Locale.US, "Kruh %s: podle modelu průměr %.0f mm, skutečně %.0f mm (%+.1f %%)\nEfektivní rozvor %s: %.0f → %.0f mm (poloměr otáčení %.0f → %.0f mm)\n\nZatím NEULOŽENO – stiskni „Uložit do podvozku“. Pak změř i druhou stranu.",
                circleDir > 0 ? "vpravo" : "vlevo", 2 * r0, dReal, (dReal / (2 * r0) - 1) * 100, circleDir > 0 ? "vpravo" : "vlevo", wb0, nwb, r0, dReal / 2));
        if (saveBtn != null) saveBtn.setBackgroundColor(0xFF2E7D32);
    }
    private void saveCircle() {
        if (Double.isNaN(pendWb)) { toast("Nejdřív Spočítat"); return; }
        sentKey = circleDir > 0 ? "wbr" : "wbl";
        Map<String, String> q = new HashMap<String, String>(); q.put(sentKey, fmt(pendWb, 0));
        sentWb = pendWb; sentAt = SystemClock.uptimeMillis(); pendWb = Double.NaN;
        if (saveBtn != null) saveBtn.setBackgroundColor(0xFF455A64);
        api.postTo(url, "/api/chassis/car", q, new RemoteApi.Result() { public void done(JSONObject o, String err) { if (o == null) { toast("Uložení neprošlo: " + err); sentAt = 0; } } });
    }

    private void go(final double a, final double dd, boolean drive) {
        testDrive = drive; testTarget = drive ? dd : a; encDone = Double.NaN; testId = -1; resendLeft = 1;
        if (eReal != null) eReal.setText(""); if (eRealA != null) eRealA.setText("");
        sendMove(a, dd);
        setLive(drive ? "Jede…" : "Otáčí se…");
    }

    private double pA, pD;
    private void sendMove(double a, double dd) {
        pA = a; pD = dd;
        Map<String, String> q = new HashMap<String, String>();
        q.put("a", fmt(a, 1)); q.put("d", fmt(dd, 0)); q.put("v", "150"); q.put("enc", "1");
        testAt = SystemClock.uptimeMillis();
        api.postTo(url, "/api/chassis/move", q, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (o != null) testId = o.optInt("id", -1); else toast("Povel neprošel: " + err);
        } });
    }

    private void stopTest() {
        Map<String, String> q = new HashMap<String, String>(); q.put("abort", "1");
        api.postTo(url, "/api/chassis/move", q);
        api.drive(0, 0);
        setLive("Zastaveno");
    }

    private void calcDrive() {
        double real = num(eReal, Double.NaN);
        if (Double.isNaN(encDone)) { toast("Nejdřív proveď zkušební jízdu"); return; }
        if (Double.isNaN(real) || Math.abs(real) < 50) { toast("Zapiš skutečně ujetou dráhu v mm"); return; }
        double ppm = num(ePpm, ppmCur);
        double nppm = ppm * Math.abs(encDone) / Math.abs(real);
        if (nppm < 10 || nppm > 20000 || Math.abs(nppm / ppm - 1) > 0.5) { toast("Výsledek mimo rozumný rozsah – zkontroluj měření"); return; }
        pendPpm = nppm;
        result.setText(String.format(Locale.US, "Podle enkodérů %.0f mm, skutečně %.0f mm (chyba %+.1f %%)\nPulzy na metr: %.1f → %.1f\n\nZatím NEULOŽENO – zkontroluj a stiskni „Uložit do podvozku“ (nebo uprav hodnotu v poli a změř znovu).",
                Math.abs(encDone), Math.abs(real), (Math.abs(encDone) / Math.abs(real) - 1) * 100, ppm, nppm));
        if (saveBtn != null) saveBtn.setBackgroundColor(0xFF2E7D32);
    }

    private void calcTurn() {
        double real = num(eRealA, Double.NaN);
        if (Double.isNaN(encDone)) { toast("Nejdřív proveď zkušební otočku"); return; }
        if (Double.isNaN(real) || Math.abs(real) < 20) { toast("Zapiš skutečný úhel ve stupních"); return; }
        double nt = trackCur * Math.abs(encDone) / Math.abs(real);
        if (nt < 50 || nt > 1000 || Math.abs(nt / trackCur - 1) > 0.6) { toast("Výsledek mimo rozumný rozsah – zkontroluj měření"); return; }
        pendTrack = nt;
        result.setText(String.format(Locale.US, "Podle enkodérů %.1f°, skutečně %.1f°\nRozteč pro otáčení: %.1f → %.1f mm\n\nZatím NEULOŽENO – stiskni „Uložit do podvozku“.",
                Math.abs(encDone), Math.abs(real), trackCur, nt));
        if (saveBtn != null) saveBtn.setBackgroundColor(0xFF2E7D32);
    }

    /** Ulozi spocitany vysledek (nebo rucne upravene pole) a pak ceka, az ho podvozek potvrdi ve stavu (dcfg). */
    private void savePending() {
        Map<String, String> q = new HashMap<String, String>();
        if (step == 1) {
            double v = !Double.isNaN(pendPpm) ? pendPpm : num(ePpm, ppmCur);
            double t = num(eTrack, trackCur);
            if (v < 10 || v > 20000) { toast("Pulzy na metr 10–20000"); return; }
            if (t < 50 || t > 1000) { toast("Rozteč kol 50–1000 mm"); return; }
            q.put("ppm", fmt(v, 1)); q.put("track", fmt(t, 1)); sentPpm = v; sentTrack = t; ppmCur = v; trackCur = t; ePpm.setText(fmt(v, 1));
        } else {
            if (Double.isNaN(pendTrack)) { toast("Nejdřív otočka a Spočítat"); return; }
            q.put("track", fmt(pendTrack, 1)); sentTrack = pendTrack; sentPpm = Double.NaN; trackCur = pendTrack;
        }
        sentAt = SystemClock.uptimeMillis(); pendPpm = pendTrack = Double.NaN;
        if (saveBtn != null) saveBtn.setBackgroundColor(0xFF455A64);
        api.postTo(url, "/api/chassis/dcfg", q, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            if (o == null) { toast("Uložení neprošlo: " + err); sentAt = 0; } else if (result != null) result.setText(result.getText() + "\n\nOdesláno, čekám na potvrzení z podvozku…");
        } });
    }

    /** Ulozi roztec / pulzy na metr (jen zmenene). false = neplatne hodnoty. */
    private boolean saveGeometry(EditText t, EditText p) {
        Map<String, String> q = new HashMap<String, String>();
        if (t != null) { double v = num(t, trackCur); if (v < 50 || v > 1000) { toast("Rozteč kol 50–1000 mm"); return false; } if (Math.abs(v - trackCur) > 0.05) { q.put("track", fmt(v, 1)); trackCur = v; } }
        if (p != null) { double v = num(p, ppmCur); if (v < 10 || v > 20000) { toast("Pulzy na metr 10–20000"); return false; } if (Math.abs(v - ppmCur) > 0.05) { q.put("ppm", fmt(v, 1)); ppmCur = v; } }
        if (!q.isEmpty()) { api.postTo(url, "/api/chassis/dcfg", q); sentAt = SystemClock.uptimeMillis(); sentTrack = q.containsKey("track") ? trackCur : Double.NaN; sentPpm = q.containsKey("ppm") ? ppmCur : Double.NaN; }
        return true;
    }

    // ------------------------------------------------------------ stav podvozku

    private final Runnable poll = new Runnable() {
        public void run() {
            if (!busy && url.length() > 0) {
                busy = true;
                api.getFrom(url, "/api/chassis", 1500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                    busy = false;
                    if (ChassisActivity.isChassis(o)) { last = o; lastAt = SystemClock.uptimeMillis(); update(o); }
                    else if (SystemClock.uptimeMillis() - lastAt > 3000) live.setText("Podvozek neodpovídá");
                } });
            }
            h.postDelayed(this, 200);
        }
    };

    private String encLine = "", liveMsg = "Připraveno";
    private void setLive(String m) { liveMsg = m; live.setText(m + encLine); }
    private boolean geoLoaded;
    private void update(JSONObject o) {
        JSONArray dc = o.optJSONArray("dcfg"), mv = o.optJSONArray("mv");
        if (dc == null || mv == null) { live.setText("Firmware podvozku je starší – nahraj 24.11.219-SYNC (pohyb na pozici)"); return; }
        double chTrack = dc.optInt(5, 255), chPpm = dc.optInt(15) / 10.0;
        if (!geoLoaded && dc.length() >= 17) {
            geoLoaded = true;
            trackCur = chTrack; ppmCur = chPpm > 0 ? chPpm : dc.optInt(16) / 10.0; if (dc.optInt(16) > 0) ppmNom = dc.optInt(16) / 10.0;
            build();
        }
        if (sentAt > 0) {                                    // potvrzeni ulozeni: podvozek hlasi nove hodnoty ve stavu
            boolean okP = Double.isNaN(sentPpm) || Math.abs(chPpm - sentPpm) < 0.3, okT = Double.isNaN(sentTrack) || Math.abs(chTrack - Math.round(sentTrack)) <= 1;
            if (okP && okT) { sentAt = 0; toast("✓ Podvozek potvrdil uložení"); if (result != null) result.setText(result.getText() + "\n✓ Uloženo v podvozku: rozteč " + fmt(chTrack, 0) + " mm, pulzy/m " + fmt(chPpm, 1)); }
            else if (SystemClock.uptimeMillis() - sentAt > 4000) { sentAt = 0; toast("Podvozek uložení nepotvrdil (hlásí rozteč " + fmt(chTrack, 0) + ", pulzy/m " + fmt(chPpm, 1) + ")"); }
        }
        JSONArray ca = o.optJSONArray("car");
        if (ca != null && ca.length() >= 12) {
            boolean was = isCar || isTwin; carMode = ca.length() >= 15 ? ca.optInt(14) : 0;
            isTwin = carMode == 2; isCar = !isTwin; carWb = ca.optInt(1, 260); carSmax = ca.optInt(2, 280) / 10.0; carMinR = ca.optInt(10, 489);
            carWbL = ca.length() >= 14 ? ca.optInt(12, (int) carWb) : carWb; carWbR = ca.length() >= 14 ? ca.optInt(13, (int) carWb) : carWb;
            if (!was) build();
            double got = sentKey.equals("wbr") ? carWbR : sentKey.equals("wbl") ? carWbL : carWb;
            if (!Double.isNaN(sentWb) && Math.abs(got - Math.round(sentWb)) <= 1) { sentWb = Double.NaN; sentAt = 0; toast("✓ Podvozek potvrdil rozvor " + fmt(got, 0) + " mm"); if (result != null) result.setText(result.getText() + "\n✓ Uloženo v podvozku: rozvor " + (sentKey.equals("wbr") ? "vpravo " : sentKey.equals("wbl") ? "vlevo " : "") + fmt(got, 0) + " mm"); }
        } else { isCar = false; isTwin = false; }
        JSONArray en = o.optJSONArray("enc");
        String encTxt = en == null ? "\nEnkodéry: podvozek je nehlásí (starší firmware?)" : String.format(Locale.US, "\nEnkodéry: L %d  P %d pulzů · %d / %d mm/s%s%s · v podvozku: rozteč %.0f mm, pulzy/m %.1f",
                en.optInt(0), en.optInt(1), en.optInt(2), en.optInt(3), (en.optInt(4) & 1) != 0 ? " · L STOJÍ" : "", (en.optInt(4) & 2) != 0 ? " · P STOJÍ" : "", chTrack, chPpm);
        encLine = encTxt; setLive(liveMsg);
        if (o.optBoolean("imu") && o.has("hdg")) {          // IMU uhel behem otocky (napoveda pro operatora)
            double hd = o.optDouble("hdg");
            if (!Double.isNaN(imuPrev)) imuAcc += ((hd - imuPrev + 540) % 360) - 180;
            imuPrev = hd;
        }
        int st = mv.optInt(0), res = mv.optInt(1), id = mv.optInt(2);
        double aT = mv.optInt(3) / 10.0, aD = mv.optInt(4) / 10.0, dT = mv.optInt(5), dD = mv.optInt(6);
        if (testId < 0 && testAt == 0) { setLive("Připraveno – zadej hodnoty a spusť test"); return; }
        boolean mine = testId > 0 && id == testId;
        if (!mine) {
            if (testId > 0 && SystemClock.uptimeMillis() - testAt > 1200 && resendLeft-- > 0) sendMove(pA, pD);   // povel se ztratil
            return;
        }
        if (st != 0) {
            setLive(isCar && !testDrive && step == 2 ? String.format(Locale.US, "Jede kruh… otočeno %.0f°", aD) : testDrive ? String.format(Locale.US, "Jede… podle enkodérů %.0f / %.0f mm", dD, dT)
                    : String.format(Locale.US, "Otáčí se… podle enkodérů %.0f / %.0f° · IMU %.0f°", aD, aT, imuAcc));
            return;
        }
        String[] rn = { "", "dojel v toleranci", "přerušeno", "ZABLOKOVÁNO – kolo se netočí (motory odpočívají 3 s)", "vypršel čas", "odmítnuto – motory odpočívají" };
        String rs = res >= 0 && res < rn.length ? rn[res] : "";
        if (testDrive) {
            encDone = dD;
            setLive(String.format(Locale.US, "Hotovo: podle enkodérů %.0f mm (%s). Změř skutečnou dráhu.", dD, rs));
        } else if (isCar && step == 2) {
            setLive(String.format(Locale.US, "Kruh hotov (%s). Změř průměr stopy středu zadní nápravy a zapiš ho.", rs));
        } else {
            encDone = aD;
            setLive(String.format(Locale.US, "Hotovo: podle enkodérů %.1f°, IMU %.1f° (%s). Zapiš skutečný úhel.", aD, imuAcc, rs));
            if (eRealA != null && eRealA.getText().length() == 0 && Math.abs(imuAcc) > 20) eRealA.setText(fmt(Math.abs(imuAcc), 1));
        }
        testId = -2;    // vysledek prevzat
    }

    // ------------------------------------------------------------ pomocne

    private EditText field(String label, String val) {
        text(label).setTextColor(0xFFB0BEC5);
        EditText e = new EditText(this);
        e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL);
        e.setText(val); e.setTextColor(Color.WHITE); e.setBackgroundColor(0xFF1B242C); e.setPadding((int) (8 * d), (int) (6 * d), (int) (8 * d), (int) (6 * d));
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.bottomMargin = (int) (6 * d);
        body.addView(e, lp);
        return e;
    }
    private TextView text(String t) { TextView v = new TextView(this); v.setText(t); v.setTextColor(0xFFE0E0E0); v.setTextSize(14); v.setPadding(0, (int) (4 * d), 0, (int) (2 * d)); body.addView(v); return v; }
    private void note(String t) { TextView v = text(t); v.setTextColor(0xFF90A4AE); v.setTextSize(13); }
    private Button btn(String t, int bg, final Runnable r) {
        Button b = new Button(this); b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(14); b.setBackgroundColor(bg);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    private LinearLayout row() { LinearLayout r = new LinearLayout(this); r.setOrientation(LinearLayout.HORIZONTAL); return r; }
    private LinearLayout.LayoutParams wl() { LinearLayout.LayoutParams p = new LinearLayout.LayoutParams(0, -1, 1); p.setMargins((int) (3 * d), (int) (3 * d), (int) (3 * d), (int) (3 * d)); return p; }
    private static double num(EditText e, double def) { try { return Double.parseDouble(e.getText().toString().trim().replace(',', '.')); } catch (Exception ex) { return def; } }
    private static String fmt(double v, int dec) { return String.format(Locale.US, "%." + dec + "f", v); }
    private void toast(String s) { Toast.makeText(this, s, Toast.LENGTH_SHORT).show(); }
}
