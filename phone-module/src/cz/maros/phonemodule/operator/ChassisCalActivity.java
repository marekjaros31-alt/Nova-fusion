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
    private double ppmNom = 0, ppmCur = 0, trackCur = 255;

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
        result = null; eReal = eRealA = null;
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
            r2.addView(btn("Spočítat a uložit", 0xFF1565C0, new Runnable() { public void run() { calcDrive(); } }), wl());
            r2.addView(btn("Dál: otočka ▶", 0xFF37474F, new Runnable() { public void run() { saveGeometry(null, null); step = 2; build(); } }), wl());
            body.addView(r2, new LinearLayout.LayoutParams(-1, (int) (52 * d)));
            note("Tip: opakuj, dokud skutečná dráha nesedí na ±5 mm. Jízda vzad ověří, že obě kola počítají stejně.");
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
            r2.addView(btn("Spočítat a uložit", 0xFF1565C0, new Runnable() { public void run() { calcTurn(); } }), wl());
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

    private void go(final double a, final double dd, boolean drive) {
        testDrive = drive; testTarget = drive ? dd : a; encDone = Double.NaN; testId = -1; resendLeft = 1;
        if (eReal != null) eReal.setText(""); if (eRealA != null) eRealA.setText("");
        sendMove(a, dd);
        live.setText(drive ? "Jede…" : "Otáčí se…");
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
        live.setText("Zastaveno");
    }

    private void calcDrive() {
        double real = num(eReal, Double.NaN);
        if (Double.isNaN(encDone)) { toast("Nejdřív proveď zkušební jízdu"); return; }
        if (Double.isNaN(real) || Math.abs(real) < 50) { toast("Zapiš skutečně ujetou dráhu v mm"); return; }
        double ppm = num(ePpm, ppmCur);
        double nppm = ppm * Math.abs(encDone) / Math.abs(real);
        if (nppm < 10 || nppm > 20000 || Math.abs(nppm / ppm - 1) > 0.5) { toast("Výsledek mimo rozumný rozsah – zkontroluj měření"); return; }
        ePpm.setText(fmt(nppm, 1));
        result.setText(String.format(Locale.US, "Podle enkodérů %.0f mm, skutečně %.0f mm (chyba %+.1f %%) → pulzy na metr %.1f → %.1f. Uloženo – můžeš zkusit znovu.",
                Math.abs(encDone), Math.abs(real), (Math.abs(encDone) / Math.abs(real) - 1) * 100, ppm, nppm));
        saveGeometry(eTrack, ePpm);
    }

    private void calcTurn() {
        double real = num(eRealA, Double.NaN);
        if (Double.isNaN(encDone)) { toast("Nejdřív proveď zkušební otočku"); return; }
        if (Double.isNaN(real) || Math.abs(real) < 20) { toast("Zapiš skutečný úhel ve stupních"); return; }
        double nt = trackCur * Math.abs(encDone) / Math.abs(real);
        if (nt < 50 || nt > 1000 || Math.abs(nt / trackCur - 1) > 0.6) { toast("Výsledek mimo rozumný rozsah – zkontroluj měření"); return; }
        result.setText(String.format(Locale.US, "Podle enkodérů %.1f°, skutečně %.1f° → rozteč pro otáčení %.1f → %.1f mm. Uloženo – můžeš zkusit znovu (oba směry).",
                Math.abs(encDone), Math.abs(real), trackCur, nt));
        Map<String, String> q = new HashMap<String, String>(); q.put("track", fmt(nt, 1));
        api.postTo(url, "/api/chassis/dcfg", q);
        trackCur = nt;
    }

    /** Ulozi roztec / pulzy na metr (jen zmenene). false = neplatne hodnoty. */
    private boolean saveGeometry(EditText t, EditText p) {
        Map<String, String> q = new HashMap<String, String>();
        if (t != null) { double v = num(t, trackCur); if (v < 50 || v > 1000) { toast("Rozteč kol 50–1000 mm"); return false; } if (Math.abs(v - trackCur) > 0.05) { q.put("track", fmt(v, 1)); trackCur = v; } }
        if (p != null) { double v = num(p, ppmCur); if (v < 10 || v > 20000) { toast("Pulzy na metr 10–20000"); return false; } if (Math.abs(v - ppmCur) > 0.05) { q.put("ppm", fmt(v, 1)); ppmCur = v; } }
        if (!q.isEmpty()) api.postTo(url, "/api/chassis/dcfg", q);
        return true;
    }

    // ------------------------------------------------------------ stav podvozku

    private final Runnable poll = new Runnable() {
        public void run() {
            if (!busy && url.length() > 0) {
                busy = true;
                api.getFrom(url, "/api/chassis", 1500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                    busy = false;
                    if (o != null && o.has("chassis")) { last = o; lastAt = SystemClock.uptimeMillis(); update(o); }
                    else if (SystemClock.uptimeMillis() - lastAt > 3000) live.setText("Podvozek neodpovídá");
                } });
            }
            h.postDelayed(this, 200);
        }
    };

    private boolean geoLoaded;
    private void update(JSONObject o) {
        JSONArray dc = o.optJSONArray("dcfg"), mv = o.optJSONArray("mv");
        if (dc == null || mv == null) { live.setText("Firmware podvozku je starší – nahraj 24.11.217-MOVE (pohyb na pozici)"); return; }
        if (!geoLoaded && dc.length() >= 17) {
            geoLoaded = true;
            trackCur = dc.optInt(5, 255); ppmCur = dc.optInt(15) / 10.0; ppmNom = dc.optInt(16) / 10.0;
            build();
        }
        if (o.optBoolean("imu") && o.has("hdg")) {          // IMU uhel behem otocky (napoveda pro operatora)
            double hd = o.optDouble("hdg");
            if (!Double.isNaN(imuPrev)) imuAcc += ((hd - imuPrev + 540) % 360) - 180;
            imuPrev = hd;
        }
        int st = mv.optInt(0), res = mv.optInt(1), id = mv.optInt(2);
        double aT = mv.optInt(3) / 10.0, aD = mv.optInt(4) / 10.0, dT = mv.optInt(5), dD = mv.optInt(6);
        if (testId < 0 && testAt == 0) { live.setText("Připraveno – zadej hodnoty a spusť test"); return; }
        boolean mine = testId > 0 && id == testId;
        if (!mine) {
            if (testId > 0 && SystemClock.uptimeMillis() - testAt > 1200 && resendLeft-- > 0) sendMove(pA, pD);   // povel se ztratil
            return;
        }
        if (st != 0) {
            live.setText(testDrive ? String.format(Locale.US, "Jede… podle enkodérů %.0f / %.0f mm", dD, dT)
                    : String.format(Locale.US, "Otáčí se… podle enkodérů %.0f / %.0f° · IMU %.0f°", aD, aT, imuAcc));
            return;
        }
        String[] rn = { "", "dojel v toleranci", "přerušeno", "ZABLOKOVÁNO – kolo se netočí (motory odpočívají 3 s)", "vypršel čas", "odmítnuto – motory odpočívají" };
        String rs = res >= 0 && res < rn.length ? rn[res] : "";
        if (testDrive) {
            encDone = dD;
            live.setText(String.format(Locale.US, "Hotovo: podle enkodérů %.0f mm (%s). Změř skutečnou dráhu.", dD, rs));
        } else {
            encDone = aD;
            live.setText(String.format(Locale.US, "Hotovo: podle enkodérů %.1f°, IMU %.1f° (%s). Zapiš skutečný úhel.", aD, imuAcc, rs));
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
