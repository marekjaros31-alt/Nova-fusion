package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.InputType;
import android.view.Gravity;
import android.view.MotionEvent;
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

import java.util.ArrayList;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Panel Podvozek: odometrie ve 2D (enkodery + IMU), rychlosti kol (chtena / skutecna / PWM), diagnostika, rizeni joystickem,
 * nastaveni jizdy a autotune (jizda = rychlostni regulace kol, otaceni = regulator natoceni).
 * Data: GET /api/chassis modulu (~5 Hz) = stavova zprava podvozku (phone_drive.h status_json): drv, odo, dcfg, enc, tune, hdg.
 */
public class ChassisActivity extends Activity {
    private final Handler h = new Handler();
    private RemoteApi api;
    private float d;
    private String[] urls = new String[0], names = new String[0];
    private int sel = 0;
    private TextView title, diag;
    private OdoView odo;
    private WheelsView wheels;
    private JoystickView joy;
    private Button modeBtn;
    private JSONObject last;
    private long lastAt;
    private boolean busy;
    private String sent = ""; private long sentAt;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        api = new RemoteApi(h);
        String[] u = getIntent().getStringArrayExtra("urls"), n = getIntent().getStringArrayExtra("names");
        if (u != null) urls = u;
        if (n != null) names = n;
        if (urls.length > 0) api.setBase(urls[0]);

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = new cz.maros.phonemodule.compat.Bar(this);
        title = new TextView(this);
        title.setTextColor(Color.WHITE); title.setTextSize(16); title.setTypeface(Typeface.DEFAULT_BOLD);
        title.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { nextModule(); } });
        bar.addView(title, new LinearLayout.LayoutParams(0, -2, 1));
        bar.addView(btn("Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), new LinearLayout.LayoutParams((int) (80 * d), (int) (46 * d)));
        root.addView(bar);
        updateTitle();

        odo = new OdoView(this);
        root.addView(odo, new LinearLayout.LayoutParams(-1, 0, 1.25f));

        LinearLayout mid = new LinearLayout(this);
        mid.setOrientation(LinearLayout.HORIZONTAL);
        wheels = new WheelsView(this);
        mid.addView(wheels, new LinearLayout.LayoutParams(0, -1, 1));
        ScrollView sv = new ScrollView(this);
        diag = new TextView(this);
        diag.setTextColor(0xFFCFD8DC); diag.setTextSize(12); diag.setPadding((int) (6 * d), (int) (4 * d), (int) (6 * d), (int) (4 * d));
        sv.addView(diag);
        mid.addView(sv, new LinearLayout.LayoutParams(0, -1, 1.4f));
        root.addView(mid, new LinearLayout.LayoutParams(-1, 0, 0.9f));

        LinearLayout bottom = new LinearLayout(this);
        bottom.setOrientation(LinearLayout.HORIZONTAL);
        joy = new JoystickView(this);
        joy.setListener(new JoystickView.Listener() { public void onMove(float x, float y, boolean active) { if (!active) { api.drive(0, 0); h.postDelayed(stopAgain, 200); } } });
        bottom.addView(joy, new LinearLayout.LayoutParams((int) (170 * d), (int) (170 * d)));
        LinearLayout btns = new LinearLayout(this);
        btns.setOrientation(LinearLayout.VERTICAL);
        LinearLayout r1 = row(), r2 = row(), r3 = row();
        r1.addView(btn("STOP", 0xFFC62828, new Runnable() { public void run() { stop(); } }), wl());
        modeBtn = btn("Režim: –", 0xFF37474F, new Runnable() { public void run() { modeMenu(); } });
        r1.addView(modeBtn, wl());
        profBtn = btn("Profil: –", 0xFF4527A0, new Runnable() { public void run() { profileMenu(); } });
        r1.addView(profBtn, wl());
        r1.addView(btn("Velikost…", 0xFF00695C, new Runnable() { public void run() { sizeDialog(); } }), wl());
        r2.addView(btn("Kalibrace…", 0xFF2E7D32, new Runnable() { public void run() { tuneMenu(); } }), wl());
        r2.addView(btn("Nastavení…", 0xFF37474F, new Runnable() { public void run() { settingsMenu(); } }), wl());
        r2.addView(btn("Test kol…", 0xFF6A1B9A, new Runnable() { public void run() { wheelTest(); } }), wl());
        r2.addView(btn("Diagnostika", 0xFF00838F, new Runnable() { public void run() {
            android.content.Intent di = new android.content.Intent(ChassisActivity.this, DiagActivity.class); di.putExtra("urls", urls); di.putExtra("names", names); startActivity(di); } }), wl());
        r3.addView(btn("Odometrie…", 0xFF37474F, new Runnable() { public void run() { odoDialog(); } }), wl());
        r3.addView(btn("Nulovat odometrii", 0xFF37474F, new Runnable() { public void run() { odoReset(); } }), wl());
        toolBtn = btn("Profil…", 0xFF4527A0, new Runnable() { public void run() { profileTools(); } });
        r3.addView(toolBtn, wl());
        r3.addView(btn("Přiblížit / celé", 0xFF37474F, new Runnable() { public void run() { odo.toggleZoom(); } }), wl());
        btns.addView(r1, new LinearLayout.LayoutParams(-1, 0, 1)); btns.addView(r2, new LinearLayout.LayoutParams(-1, 0, 1)); btns.addView(r3, new LinearLayout.LayoutParams(-1, 0, 1));
        bottom.addView(btns); root.addView(bottom);
        this.bottom = bottom; this.btns = btns; arrange();
        setContentView(root);
    }
    private LinearLayout bottom, btns;
    /** Na šířku tlačítka vedle joysticku, na výšku nad ním (jinak by se popisky nevešly). */
    private void arrange() {
        boolean tall = getResources().getConfiguration().orientation == android.content.res.Configuration.ORIENTATION_PORTRAIT;
        bottom.setOrientation(tall ? LinearLayout.VERTICAL : LinearLayout.HORIZONTAL); bottom.setGravity(Gravity.CENTER_HORIZONTAL);
        bottom.removeView(btns);
        if (tall) bottom.addView(btns, 0, new LinearLayout.LayoutParams(-1, (int) (144 * d))); else bottom.addView(btns, new LinearLayout.LayoutParams(0, -1, 1));
        bottom.setLayoutParams(new LinearLayout.LayoutParams(-1, (int) ((tall ? 318 : 170) * d)));
    }
    @Override public void onConfigurationChanged(android.content.res.Configuration c) { super.onConfigurationChanged(c); arrange(); }

    @Override protected void onResume() { super.onResume(); h.post(poll); h.post(driveTick); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(poll); h.removeCallbacks(driveTick); if (joy.isActive()) api.drive(0, 0); }

    // ------------------------------------------------------------ data

    private final Runnable poll = new Runnable() {
        public void run() {
            if (!busy && urls.length > 0) {
                busy = true;
                api.getFrom(urls[sel], "/api/chassis", 1500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
                    busy = false;
                    if (isChassis(o)) { last = o; lastAt = SystemClock.uptimeMillis(); odo.feed(o); wheels.feed(o); }
                    render();
                } });
            }
            h.postDelayed(this, 200);
        }
    };

    private final Runnable driveTick = new Runnable() {
        public void run() { if (joy.isActive()) api.drive(joy.getX1(), joy.getY1()); h.postDelayed(this, 100); }
    };
    private final Runnable stopAgain = new Runnable() { public void run() { if (!joy.isActive()) api.drive(0, 0); } };

    /** Stav podvozku z /api/chassis: {"maros":"chassis",...} (prazdne {} = podvozek zatim neodpovedel). */
    static boolean isChassis(JSONObject o) { return o != null && ("chassis".equals(o.optString("maros")) || o.has("drv") || o.has("enc")); }

    private static int[] arr(JSONObject o, String k) {
        JSONArray a = o == null ? null : o.optJSONArray(k);
        if (a == null) return null;
        int[] r = new int[a.length()];
        for (int i = 0; i < r.length; i++) r[i] = a.optInt(i);
        return r;
    }

    private static final String[] DPH = { "rozjezd", "měřím rychlost 1", "měřím rychlost 2", "dobíhání", "pauza" };

    private void render() {
        StringBuilder b = new StringBuilder();
        if (urls.length == 0) { diag.setText("Žádný modul. Otevři panel z Operátora s připojeným modulem."); return; }
        long age = SystemClock.uptimeMillis() - lastAt;
        if (last == null || age > 3000) { diag.setText(last == null ? "Čekám na podvozek…\n(podvozek posílá stav modulu po Wi-Fi, UDP 4212)" : "Podvozek neodpovídá " + age / 1000 + " s"); return; }
        JSONObject o = last;
        int[] dv = arr(o, "drv"), od = arr(o, "odo"), dc = arr(o, "dcfg"), en = arr(o, "enc"), tu = arr(o, "tune");
        {
            int pid = profId(), pk = profKind();
            if (profBtn != null) profBtn.setText("Profil: " + (pid >= 0 ? PROF[pid] : "?"));
            if (toolBtn != null) toolBtn.setText(pk == 1 ? "Roomba…" : pk == 2 ? "Auto…" : pk >= 3 ? "Loď…" : "Profil…");
            if (pid < 0) b.append("Profil: podvozek nehlásí (starší firmware – profily od 24.11.224)\n");
            else b.append("Profil: ").append(PROF[pid]).append(pk == 1 ? " · Roomba Open Interface" : pk == 2 ? " · RC auto (rejd, otočka popojížděním)" : pk == 3 ? " · loď, rozdílový tah, kurz z IMU" : pk == 4 ? " · loď, kormidlo + ESC" : " · diferenciální").append('\n');
            int[] rm = arr(o, "rmb");
            if (rm != null && rm.length >= 11) {
                String[] oi = { "vyp.", "Passive", "Safe", "Full" };
                b.append(String.format(Locale.US, "Roomba: %s · OI %s · %.2f V %+d mA · %d/%d mAh%s%s%s%s\n", rm[0] == 1 ? "spojeno" : "NEODPOVÍDÁ (kabel, BRC, 5 V → dělič na RX)",
                        rm[1] >= 0 && rm[1] < 4 ? oi[rm[1]] : "?", rm[6] / 1000.0, rm[7], rm[8], rm[9], rm[10] == 3 ? " · DOKUJE" : "",
                        (rm[2] & 3) != 0 ? " · NÁRAZ " + ((rm[2] & 3) == 3 ? "vpředu" : (rm[2] & 2) != 0 ? "vlevo" : "vpravo") : "", (rm[2] & 12) != 0 ? " · PADLÉ KOLO" : "", rm[3] != 0 ? " · SCHOD" : ""));
            }
            int[] cr = arr(o, "car");
            if (cr != null && cr.length >= 19 && cr[14] == 2) b.append(String.format(Locale.US, "Loď: rozdíl tahu %+.0f ‰ · max %d ‰ · zesílení %d ‰/° · rychlost z modelu %d mm/s (zpoždění %.1f s)%s\n",
                    cr[0] / 10.0, cr[17], cr[16], cr[18], cr[15] / 100.0, o.optBoolean("imu") ? "" : " · BEZ IMU – autonomie nejde"));
            else if (cr != null && cr.length >= 12) b.append(String.format(Locale.US, "%s: %s %+.1f° · max %.1f° · poloměr vpravo %d / vlevo %d mm%s%s · %s\n", pk == 4 ? "Loď" : "Auto", pk == 4 ? "kormidlo" : "rejd",
                    cr[0] / 10.0, cr[2] / 10.0, cr.length >= 14 ? Math.round(cr[13] / Math.tan(Math.toRadians(cr[2] / 10.0))) : cr[10], cr.length >= 14 ? Math.round(cr[12] / Math.tan(Math.toRadians(cr[2] / 10.0))) : cr[10],
                    pk == 2 ? String.format(Locale.US, " · popojetí %d mm · poslední otočka %d×", cr[7], cr[11]) : "", cr.length >= 19 && pk == 4 ? String.format(Locale.US, " · rychlost z modelu %d mm/s", cr[18]) : "",
                    cr[8] == 1 ? "plyn ESC" : "plyn H-můstek"));
        }
        if (o.has("link")) {
            int lk = o.optInt("link");
            b.append(String.format(Locale.US, "Spojení: %d %% stavů%s · stáří %d ms%s\n", lk, o.optBoolean("unicast") ? " · povely přímo" : " · povely broadcastem (podvozek ještě neznám)", age,
                    lk < 60 ? " – SLABÉ: Wi-Fi signál / vzdálenost od routeru / rušení" : ""));
        }
        if (dv == null) { b.append("Firmware podvozku je starší – nahraj 24.11.219-SYNC (driver jízdy, odometrie, pohyb na pozici).\n\n"); modeBtn.setText("Režim: –"); }
        else {
            String[] mn = { "open loop", "closed loop", "auto" };
            modeBtn.setText("Režim: " + mn[Math.max(0, Math.min(2, dv[1]))]);
            b.append(dv[0] == 1 ? "● Regulace rychlosti kol ZAP (closed loop)" : "○ Přímý výkon (open loop)");
            b.append(dv[2] == 1 ? " · jízda zkalibrována" : " · jízda NEzkalibrována – spusť Autotune → jízda").append('\n');
            if (dv[8] == 1) b.append("AUTOTUNE JÍZDY: ").append(dv[10] >= 5 ? "zpět – " : "vpřed – ").append(DPH[Math.max(0, Math.min(4, dv[10] % 5))]).append(" – nech volno\n");
            else if (dv[8] == 3) b.append("Autotune jízdy selhal: ").append(dv[9] == 1 ? "kola se nerozjela ani na 95 %" : dv[9] == 2 ? "jedno kolo se nerozjelo / enkodér mlčí" : dv[9] == 3 ? "přerušeno" : "nesmyslná data (prokluz? překážka?)").append('\n');
            else if (dv[8] == 2) b.append("Autotune jízdy hotov a uložen.\n");
            int f = dv[7];
            if (f == 0) b.append("Diagnostika: vše OK\n");
            else {
                if ((f & 1) != 0) b.append("⚠ Levý enkodér mlčí (pravé kolo jede) – zkontroluj snímač / clonu / GPIO10\n");
                if ((f & 2) != 0) b.append("⚠ Pravý enkodér mlčí (levé kolo jede) – zkontroluj snímač / clonu / GPIO9\n");
                if ((f & 4) != 0) b.append("⚠ Levé kolo stojí, i když má výkon (zaseknuté / slabý motor)\n");
                if ((f & 8) != 0) b.append("⚠ Pravé kolo stojí, i když má výkon (zaseknuté / slabý motor)\n");
                if ((f & 0x20) != 0) b.append("⚠ Velký prokluz kol (enkodéry vs IMU)\n");
            }
        }
        if (od != null) b.append(String.format(Locale.US, "Odometrie: x %.2f m · y %.2f m · natočení %.1f° · ujeto %.2f m · prokluz při otáčení %d %%%s\n",
                od[0] / 1000.0, od[1] / 1000.0, od[2] / 10.0, od[3] / 1000.0, od[4], od[5] > 0 ? " · rozchod (změřený) " + od[5] + " mm" : ""));
        if (en != null) b.append(String.format(Locale.US, "Enkodéry: L %d hran · P %d hran · %.2f mm/hrana\n", en[0], en[1], en[5] / 100.0));
        int[] mv = arr(o, "mv");
        if (mv != null && (mv[0] != 0 || mv[1] != 0)) {
            String[] sn = { "stojí", "otáčí se", "jede" }, rn = { "", "dojel", "přerušen", "ZABLOKOVÁN", "vypršel čas", "odmítnut (motory odpočívají)" };
            b.append(String.format(Locale.US, "Pohyb na pozici #%d: %s%s · úhel %.1f / %.1f° · dráha %d / %d mm\n", mv[2], sn[Math.max(0, Math.min(2, mv[0]))],
                    mv[0] == 0 && mv[1] > 0 && mv[1] < rn.length ? " – " + rn[mv[1]] : "", mv[4] / 10.0, mv[3] / 10.0, mv[6], mv[5]));
        }
        if (dc != null && dc.length >= 17) b.append(String.format(Locale.US, "Geometrie: %.1f pulzů/m%s · rozteč %d mm\n", dc[15] / 10.0, Math.abs(dc[15] - dc[16]) > 1 ? " (kalibrováno)" : " (jmenovitě – spusť kalibraci geometrie)", dc[5]));
        if (o.has("hdg")) b.append(String.format(Locale.US, "IMU kurz %.1f°%s\n", o.optDouble("hdg"), o.optBoolean("imu") ? "" : " (IMU nehlásí)"));
        if (dc != null) b.append(String.format(Locale.US, "Nastavení: vmax %d mm/s · zrychlení %d · brzdění %d mm/s² · kolo ⌀%.1f mm, %d zubů · rozchod %d mm · PI kp %.2f ki %.2f\n",
                dc[0], dc[1], dc[2], dc[3] / 10.0, dc[4], dc[5], dc[6] / 100.0, dc[7] / 100.0));
        if (dc != null && dc.length >= 15 && dv != null && dv[2] == 1) b.append(String.format(Locale.US, "Kalibrace kol: rozjezd L %d / P %d ‰ · udržení %d / %d ‰ · zesílení %.2f / %.2f mm/s na ‰ · τ %d ms\n",
                dc[8], dc[9], dc[10], dc[11], dc[12] / 100.0, dc[13] / 100.0, dc[14]));
        if (tu != null) b.append(ImuActivity.tuneState(tu).replaceFirst("^ · ", "Otáčení: ")).append('\n');
        if (sent.length() > 0 && SystemClock.uptimeMillis() - sentAt < 4000) b.append("→ ").append(sent).append('\n');
        diag.setText(b.toString().trim());
    }

    // ------------------------------------------------------------ actions

    private void post(String path, Map<String, String> q, String label) {
        if (urls.length == 0) return;
        api.postTo(urls[sel], path, q == null ? new HashMap<String, String>() : q);
        sent = label; sentAt = SystemClock.uptimeMillis();
        Toast.makeText(this, label, Toast.LENGTH_SHORT).show();
    }

    private Map<String, String> m(String k, String v) { Map<String, String> q = new HashMap<String, String>(); q.put(k, v); return q; }

    private void stop() {
        api.drive(0, 0);
        post("/api/chassis/tune", m("op", "0"), "STOP");
        if (urls.length > 0) api.postTo(urls[sel], "/api/nav", m("stop", "1"));
    }

    private void odoReset() { post("/api/chassis/odo", null, "odometrie vynulována"); odo.clear(); }

    private void modeMenu() {
        final String[] it = { "Auto (doporučeno) – regulace kol, když je jízda zkalibrovaná a enkodéry fungují", "Closed loop – vždy regulace rychlosti kol z enkodérů", "Open loop – přímý výkon motorů (jako dřív)" };
        final int[] val = { 2, 1, 0 };
        new AlertDialog.Builder(this).setTitle("Režim jízdy").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            post("/api/chassis/dcfg", m("mode", String.valueOf(val[w])), "režim jízdy uložen");
        } }).show();
    }

    private void tuneMenu() {
        final String[] it = { "Kalibrace geometrie po krocích (pulzy/m, rozteč kol)…", "Autotune jízdy (rychlostní regulace kol)…", "Kalibrace otáčení (natočení na kurz)…", "Přerušit kalibraci", "Smazat kalibraci jízdy", "Smazat kalibraci otáčení" };
        new AlertDialog.Builder(this).setTitle("Kalibrace podvozku (doporučené pořadí shora)").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            if (w == 0) { android.content.Intent ci = new android.content.Intent(ChassisActivity.this, ChassisCalActivity.class); ci.putExtra("url", urls.length > 0 ? urls[sel] : ""); startActivity(ci); return; }
            w--;
            if (w == 0) confirm("Autotune jízdy", "Podvozek sám pojede rovně dopředu a pak zpět (každým směrem asi 0,5–1 m): postupně přidá výkon, zjistí, kdy se každé kolo rozjede, "
                    + "jak rychle jede při dvou výkonech a jak dlouho dobíhá. Z toho nastaví regulaci rychlosti obou kol (feedforward + PI) a nejvyšší rychlost a uloží je.\n\n"
                    + "• před i za robotem aspoň 1,5 m volno, podlaha jako při jízdě\n• enkodéry musí počítat (zkus nejdřív joystick)\n• trvá asi 10 s\n• přerušíš ho joystickem, STOPem nebo z menu\n\nPod dohledem.", "3", "autotune jízdy");
            else if (w == 1) confirm("Kalibrace otáčení", "Podvozek se sám otočí asi 2× na místě (doprava, pak doleva) a nastaví regulátor natočení na kurz a držení směru.\n\n"
                    + "• kolem robota aspoň 1 m volno\n• trvá asi 15 s\n\nPod dohledem.", "1", "kalibrace otáčení");
            else if (w == 2) post("/api/chassis/tune", m("op", "0"), "kalibrace přerušena");
            else if (w == 3) post("/api/chassis/tune", m("op", "4"), "kalibrace jízdy smazána");
            else post("/api/chassis/tune", m("op", "2"), "kalibrace otáčení smazána");
        } }).show();
    }

    private void confirm(String t, String msg, final String op, final String label) {
        new AlertDialog.Builder(this).setTitle(t).setMessage(msg)
                .setPositiveButton("Spustit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) { post("/api/chassis/tune", m("op", op), label); } })
                .setNegativeButton("Zrušit", null).show();
    }

    // ------------------------------------------------------------ test kol (kazde zvlast)

    private int wtWheel; private long wtAt; private int wtMs; private int wtL0, wtR0; private boolean wtBase;
    private TextView wtView;

    private void wheelTest() {
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), (int) (8 * d), (int) (16 * d), 0);
        TextView hint = new TextView(this);
        hint.setText("Podvozek zvedni, aby se kola točila volně (nebo nech volno kolem). Kolo dostane přímý výkon na zadanou dobu, druhé stojí. Sleduj, jestli se točí správné kolo správným směrem a jestli jeho enkodér počítá.");
        l.addView(hint);
        TextView t1 = new TextView(this); t1.setText("Výkon [‰] (100–1000)"); l.addView(t1);
        final EditText pw = new EditText(this); pw.setInputType(InputType.TYPE_CLASS_NUMBER); pw.setText("450"); l.addView(pw);
        TextView t2 = new TextView(this); t2.setText("Doba [ms] (100–5000)"); l.addView(t2);
        final EditText ms = new EditText(this); ms.setInputType(InputType.TYPE_CLASS_NUMBER); ms.setText("2000"); l.addView(ms);
        final boolean car = profKind() == 2 || profKind() == 4;
        if (car) hint.setText("RC auto: PLYN točí hnacím motorem (enkodér musí počítat), REJD natočí servo – zkontroluj, že ▶ natočí kola doprava (jinak Auto… → obrácené servo).");
        String[][] bt = car ? new String[][] { { "PLYN ▲ vpřed", "1", "1" }, { "PLYN ▼ vzad", "1", "-1" }, { "REJD ▶ vpravo", "2", "1" }, { "REJD ◀ vlevo", "2", "-1" } }
                : new String[][] { { "LEVÉ ▲ vpřed", "1", "1" }, { "LEVÉ ▼ vzad", "1", "-1" }, { "PRAVÉ ▲ vpřed", "2", "1" }, { "PRAVÉ ▼ vzad", "2", "-1" } };
        for (int r = 0; r < 2; r++) {
            LinearLayout row = new LinearLayout(this);
            for (int c = 0; c < 2; c++) {
                final String[] b = bt[r * 2 + c];
                row.addView(btn(b[0], 0xFF2E7D32, new Runnable() { public void run() {
                    int p = 450, m = 2000;
                    try { p = Integer.parseInt(pw.getText().toString().trim()); m = Integer.parseInt(ms.getText().toString().trim()); } catch (Exception ignored) { }
                    p = Math.max(100, Math.min(1000, p)) * Integer.parseInt(b[2]); m = Math.max(100, Math.min(5000, m));
                    wtWheel = Integer.parseInt(b[1]) * (p > 0 ? 1 : -1); wtAt = SystemClock.uptimeMillis(); wtMs = m; wtBase = false;
                    post("/api/chassis/wtest", m3("w", b[1], "p", String.valueOf(p), "ms", String.valueOf(m)), b[0]);
                } }), wl());
            }
            l.addView(row, new LinearLayout.LayoutParams(-1, (int) (50 * d)));
        }
        l.addView(btn("STOP", 0xFFC62828, new Runnable() { public void run() { post("/api/chassis/wtest", m3("w", "0", "p", "0", "ms", "100"), "STOP"); wtWheel = 0; } }), new LinearLayout.LayoutParams(-1, (int) (50 * d)));
        wtView = new TextView(this); wtView.setTextSize(15); wtView.setPadding(0, (int) (8 * d), 0, (int) (8 * d)); l.addView(wtView);
        ScrollView sv = new ScrollView(this); sv.addView(l);
        wtWheel = 0; wtTick.run();
        new AlertDialog.Builder(this).setTitle("Test kol – každé zvlášť").setView(sv).setNegativeButton("Zavřít", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            h.removeCallbacks(wtTick); wtView = null; post("/api/chassis/wtest", m3("w", "0", "p", "0", "ms", "100"), "STOP");
        } }).setCancelable(false).show();
    }

    private final Runnable wtTick = new Runnable() {
        public void run() {
            if (wtView == null) return;
            long age = SystemClock.uptimeMillis() - lastAt;
            int[] en = arr(last, "enc"), dv = arr(last, "drv");
            StringBuilder b = new StringBuilder();
            if (last == null || age > 3000) b.append(last == null ? "Čekám na stav podvozku…" : "Podvozek neodpovídá " + age / 1000 + " s");
            else if (en == null) b.append("Firmware podvozku nehlásí enkodéry – nahraj aktuální firmware.");
            else {
                if (wtWheel != 0 && !wtBase && lastAt > wtAt) { wtBase = true; wtL0 = en[0]; wtR0 = en[1]; }
                b.append(String.format(Locale.US, "Enkodér LEVÝ:  %d pulzů · %d mm/s%s\nEnkodér PRAVÝ: %d pulzů · %d mm/s%s\n", en[0], en[2], (en[4] & 1) != 0 ? " · stojí" : "", en[1], en[3], (en[4] & 2) != 0 ? " · stojí" : ""));
                if (dv != null && dv.length >= 7) b.append(String.format(Locale.US, "Výkon motorů: L %d ‰ · P %d ‰\n", dv[5], dv[6]));
                if (wtWheel != 0 && wtBase && (profKind() == 2 || profKind() == 4)) {      // RC auto: plyn = enkodery (oba nebo jeden), rejd = jen vizualne
                    int dl = en[0] - wtL0, dr = en[1] - wtR0, w = Math.abs(wtWheel), sg = wtWheel > 0 ? 1 : -1, mv = Math.abs(dl) > Math.abs(dr) ? dl : dr;
                    boolean running = SystemClock.uptimeMillis() - wtAt < wtMs + 400;
                    if (w == 2) b.append("\nTest REJDU ").append(sg > 0 ? "vpravo" : "vlevo").append(running ? " – běží…" : " – zkontroluj očima směr natočení kol");
                    else {
                        b.append(String.format(Locale.US, "\nTest PLYNU %s: enkodér %+d pulzů%s\n", sg > 0 ? "vpřed" : "vzad", mv, running ? " – běží…" : ""));
                        if (!running) b.append(Math.abs(mv) >= 4 ? (mv * sg > 0 ? "✓ Enkodér hnaného kola počítá." : "⚠ Počítá opačně – prohoď vodiče motoru.") : "⚠ Enkodér nepočítá – snímač na GPIO10 nebo GPIO9, nebo motor nejede (zvyš ‰).");
                    }
                } else if (wtWheel != 0 && wtBase) {
                    int dl = en[0] - wtL0, dr = en[1] - wtR0, w = Math.abs(wtWheel), sg = wtWheel > 0 ? 1 : -1;
                    int mine = w == 1 ? dl : dr, other = w == 1 ? dr : dl;
                    boolean running = SystemClock.uptimeMillis() - wtAt < wtMs + 400;
                    b.append(String.format(Locale.US, "\nTest %s kola %s: %+d pulzů (druhé kolo %+d)%s\n", w == 1 ? "LEVÉHO" : "PRAVÉHO", sg > 0 ? "vpřed" : "vzad", mine, other, running ? " – běží…" : ""));
                    if (!running) {
                        if (Math.abs(mine) >= 4 && Math.abs(other) <= 1) b.append("✓ Enkodér počítá. Zkontroluj očima, že se točilo opravdu " + (w == 1 ? "LEVÉ" : "PRAVÉ") + " kolo " + (sg > 0 ? "dopředu" : "dozadu") + ".");
                        else if (Math.abs(mine) < 4 && Math.abs(other) >= 4) b.append("⚠ Počítal enkodér DRUHÉHO kola – prohozené vstupy enkodérů (GPIO10 / GPIO9), nebo prohozené motory.");
                        else if (Math.abs(mine) < 4) b.append("⚠ Enkodér nepočítá. Točilo se kolo? Ne → motor / driver / slabý výkon (zvyš ‰). Ano → snímač, clona, napájení nebo pin " + (w == 1 ? "GPIO10" : "GPIO9") + ".");
                        else b.append("⚠ Počítala obě kola – rušení na vstupech nebo se pohnul celý podvozek.");
                    }
                }
            }
            wtView.setText(b.toString());
            h.postDelayed(this, 200);
        }
    };

    private static Map<String, String> m3(String a, String av, String b, String bv, String c, String cv) {
        Map<String, String> q = new HashMap<String, String>(); q.put(a, av); q.put(b, bv); q.put(c, cv); return q;
    }

    // ------------------------------------------------------------ profily podvozku
    static final String[] PROF = { "Robzone", "RC Loader", "Small vacuum", "Roomba", "RC car", "Loď 2× vrtule", "Loď vrtule + kormidlo" };
    static final String[] PROF_INFO = { "diferenciální podvozek Robot007 (dosavadní)", "nakladač – smykové řízení, větší prokluz", "malý podvozek z vysavače",
            "Roomba přes Open Interface (UART, nárazníky, baterie, dok)", "auto s rejdem – enkodér na hřídeli, rejd a poloměr z kalibrace, otočka popojížděním",
            "dvě vrtule přes driver (rozdílový tah), bez enkodérů, kurz z IMU + kompasu", "kormidlo servem + modelářské ESC, bez enkodérů, otočka obloukem" };
    // vychozi hodnoty firmwaru (chassis_profile.h): prumer, zuby, vmax, zrychleni, brzdeni, rozchod, kp, ki
    static final String[][] PDEF = { { "70.0", "20", "350", "500", "1200", "255", "0.60", "3.00" }, { "90.0", "20", "300", "300", "800", "200", "0.80", "3.00" },
            { "65.0", "20", "300", "400", "1000", "230", "0.60", "3.00" }, { "72.0", "254.4", "400", "500", "1000", "235", "0.60", "3.00" }, { "65.0", "20", "1000", "800", "1200", "200", "0.60", "3.00" },
            { "65.0", "20", "800", "300", "300", "300", "0.60", "3.00" }, { "65.0", "20", "900", "300", "300", "300", "0.60", "3.00" } };
    private Button profBtn, toolBtn;
    private int profId() { int[] p = arr(last, "prof"); return p != null && p.length >= 1 && p[0] >= 0 && p[0] < PROF.length ? p[0] : -1; }
    private int profKind() { int[] p = arr(last, "prof"); return p != null && p.length >= 2 ? p[1] : 0; }

    private void profileMenu() {
        final int cur = profId();
        String[] items = new String[PROF.length];
        for (int i = 0; i < PROF.length; i++) items[i] = (i == cur ? "● " : "○ ") + PROF[i] + " – " + PROF_INFO[i];
        new AlertDialog.Builder(this).setTitle("Profil podvozku").setItems(cz.maros.phonemodule.compat.Look.items(items), new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, final int w) {
            if (w == cur) { Toast.makeText(ChassisActivity.this, PROF[w] + " už je aktivní", Toast.LENGTH_SHORT).show(); return; }
            new AlertDialog.Builder(ChassisActivity.this).setTitle("Přepnout na " + PROF[w] + "?")
                    .setMessage("Podvozek uloží profil a restartuje se (asi 5 s). Každý profil má vlastní nastavení a kalibraci – přepnutím zpět se vrátí původní."
                            + (w == 3 ? "\n\nRoomba: připoj serial konektor (TXD Roomby přes dělič 1k/2k na GPIO13, RXD na GPIO12, BRC na GPIO2, GND)." : "")
                            + (w == 4 ? "\n\nRC auto: servo rejdu na GPIO38, plyn H-můstkem levého kanálu (nebo ESC na GPIO39 – nastav v Auto…), enkodér na hřídeli na GPIO10." : "")
                            + (w == 5 ? "\n\nLoď 2× vrtule: motory vrtulí na H-můstky jako levé a pravé kolo. Bez enkodérů – rychlost z modelu tahu (vmax v Nastavení), kurz z IMU a kompasu (zkalibruj v panelu IMU)." : "")
                            + (w == 6 ? "\n\nLoď s kormidlem: servo kormidla na GPIO38, ESC na GPIO39 (výchozí). Bez enkodérů – rychlost z modelu tahu, kurz z IMU a kompasu." : ""))
                    .setPositiveButton("Přepnout a restartovat", new DialogInterface.OnClickListener() { public void onClick(DialogInterface d2, int x) {
                        Map<String, String> q = new HashMap<String, String>(); q.put("p", String.valueOf(w)); post("/api/chassis/profile", q, "Profil " + PROF[w] + " – podvozek se restartuje"); } })
                    .setNegativeButton("Zrušit", null).show();
        } }).show();
    }

    private void profileTools() {
        int k = profKind();
        if (k == 1) { roombaTools(); return; }
        if (k == 2 || k == 4) { carTools(); return; }
        if (k == 3) { boatTools(); return; }
        Toast.makeText(this, "Diferenciální podvozek: nastavení v „Nastavení…“, kalibrace v „Kalibrace…“", Toast.LENGTH_LONG).show();
    }

    private void roombaTools() {
        new AlertDialog.Builder(this).setTitle("Roomba – Open Interface").setItems(new String[] { "Režim Safe (zastaví na schodech / padlém kole – doporučeno)", "Režim Full (bez ochran – jen pod dohledem)", "Dokovat (najede do nabíječky)" },
                new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                    Map<String, String> q = new HashMap<String, String>(); q.put("m", String.valueOf(w + 1)); post("/api/chassis/roomba", q, w == 0 ? "Roomba: Safe" : w == 1 ? "Roomba: Full" : "Roomba: dokování"); } }).show();
    }

    private void carTools() {
        int[] cr = arr(last, "car");
        final boolean boat = profKind() == 4;
        final String[] keys = { "wb", "wbr", "wbl", "smax", "trim", "sinv", "umin", "umax", "leg", "esc", "kh", "tau" };
        String[] lab = boat ? new String[] { "Efektivní délka [mm] (poloměr = délka / tan(kormidla))", "  … pro zatáčku vpravo (z kalibrace kruhem)", "  … pro zatáčku vlevo (z kalibrace kruhem)", "Největší výchylka kormidla [°]",
                "Střed kormidla [°] (loď jede rovně)", "Obrácené servo (0/1)", "Puls serva vlevo [µs]", "Puls serva vpravo [µs]", "(nepoužito u lodi)", "Plyn na ESC GPIO39 (1 = ESC)", "Korekce kormidla podle kurzu [°/°]", "Zpoždění rychlosti za plynem [s]" }
                : new String[] { "Rozvor [mm] (osa přední – zadní nápravy)", "  … efektivní pro zatáčku vpravo (z kalibrace kruhem)", "  … efektivní pro zatáčku vlevo (z kalibrace kruhem)", "Největší rejd [°]",
                "Střed rejdu [°] (auto jede rovně)", "Obrácené servo (0/1)", "Puls serva vlevo [µs]", "Puls serva vpravo [µs]", "Délka popojetí při otočce [mm]", "Plyn na ESC GPIO39 (0 = H-můstek / 1 = ESC)", "Korekce rejdu podle kurzu [°/°]", "Zpoždění rychlosti (jen bez enkodéru) [s]" };
        String[] cur = cr != null && cr.length >= 19 ? new String[] { String.valueOf(cr[1]), String.valueOf(cr[13]), String.valueOf(cr[12]), fmt(cr[2] / 10.0, 1), fmt(cr[3] / 10.0, 1), String.valueOf(cr[4]), String.valueOf(cr[5]), String.valueOf(cr[6]), String.valueOf(cr[7]), String.valueOf(cr[8]), fmt(cr[9] / 100.0, 2), fmt(cr[15] / 100.0, 2) }
                : boat ? new String[] { "450", "450", "450", "35.0", "0.0", "0", "1000", "2000", "300", "1", "1.50", "1.20" } : new String[] { "260", "260", "260", "28.0", "0.0", "0", "1000", "2000", "300", "0", "1.50", "0.40" };
        final String[] orig = cur.clone();
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), (int) (8 * d), (int) (16 * d), 0);
        TextView hint = new TextView(this); hint.setText((cr == null ? "⚠ Podvozek zatím neposlal geometrii – výchozí hodnoty.\n" : "") + (boat
                ? "Poloměr otáčení = délka / tan(kormidla), zvlášť vpravo a vlevo – dolaď kalibrací kruhem (Kalibrace… → 2/2). Bez enkodérů se dráha odhaduje z tahu (vmax v Nastavení…)."
                : "Enkodér na hřídeli: pulzy na metr z kalibrace pojezdu. Poloměr otáčení = rozvor / tan(rejd) – efektivní rozvor vpravo a vlevo zvlášť z kalibrace kruhem (Kalibrace… → 2/2). Nový rozvor ručně = obě strany se vynulují.")); l.addView(hint);
        final EditText[] ed = new EditText[keys.length];
        for (int i = 0; i < keys.length; i++) {
            TextView t = new TextView(this); t.setText(lab[i]); l.addView(t);
            ed[i] = new EditText(this); ed[i].setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED); ed[i].setText(cur[i]); l.addView(ed[i]);
        }
        ScrollView sv = new ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle(boat ? "Loď s kormidlem – geometrie a servo" : "RC auto – geometrie a servo").setView(sv).setPositiveButton("Uložit do podvozku", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            Map<String, String> q = new HashMap<String, String>();
            for (int i = 0; i < keys.length; i++) { String v = ed[i].getText().toString().trim().replace(',', '.'); if (v.length() > 0 && !v.equals(orig[i])) q.put(keys[i], v); }
            if (q.isEmpty()) { Toast.makeText(ChassisActivity.this, "Beze změny", Toast.LENGTH_SHORT).show(); return; }
            post("/api/chassis/car", q, "Geometrie auta uložena");
        } }).setNegativeButton("Zrušit", null).show();
    }

    private void boatTools() {
        int[] cr = arr(last, "car");
        final String[] keys = { "kd", "spow", "tau" };
        String[] lab = { "Řízení kurzu [‰ rozdílu tahu na 1° odchylky]", "Největší rozdíl tahu / otočka na místě [‰]", "Zpoždění rychlosti za plynem [s] (model bez enkodérů)" };
        String[] cur = cr != null && cr.length >= 19 ? new String[] { String.valueOf(cr[16]), String.valueOf(cr[17]), fmt(cr[15] / 100.0, 2) } : new String[] { "25", "500", "1.50" };
        final String[] orig = cur.clone();
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), (int) (8 * d), (int) (16 * d), 0);
        TextView hint = new TextView(this); hint.setText("Loď nemá enkodéry: ujetá dráha se odhaduje z tahu (rychlost při plném tahu = vmax v Nastavení…). Polohu opravuje SLAM / GPS, kurz drží IMU s kompasem. "
                + "Když loď kolem kurzu kmitá, sniž řízení kurzu; když se točí líně, zvyš ho."); l.addView(hint);
        final EditText[] ed = new EditText[keys.length];
        for (int i = 0; i < keys.length; i++) {
            TextView t = new TextView(this); t.setText(lab[i]); l.addView(t);
            ed[i] = new EditText(this); ed[i].setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL); ed[i].setText(cur[i]); l.addView(ed[i]);
        }
        new AlertDialog.Builder(this).setTitle("Loď 2× vrtule – řízení").setView(l).setPositiveButton("Uložit do podvozku", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            Map<String, String> q = new HashMap<String, String>();
            for (int i = 0; i < keys.length; i++) { String v = ed[i].getText().toString().trim().replace(',', '.'); if (v.length() > 0 && !v.equals(orig[i])) q.put(keys[i], v); }
            if (q.isEmpty()) { Toast.makeText(ChassisActivity.this, "Beze změny", Toast.LENGTH_SHORT).show(); return; }
            post("/api/chassis/car", q, "Řízení lodi uloženo");
        } }).setNegativeButton("Zrušit", null).show();
    }

    private static String fmt(double v, int dec) { return String.format(Locale.US, "%." + dec + "f", v); }

    /** Nastavení: jízda (kola, rychlosti, regulace), odometrie a kurz, velikost podvozku a rychlost autonomie. */
    private void settingsMenu() {
        String[] it = { "Jízda – kola, rychlosti, regulace…", "Odometrie – kurz z IMU / enkodérů / telefonu, korekce ze SLAM…", "Velikost podvozku a rychlost autonomie (navigace)…" };
        new AlertDialog.Builder(this).setTitle("Nastavení podvozku").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() { public void onClick(DialogInterface dl, int w) {
            if (w == 0) settings(); else if (w == 1) odoDialog(); else sizeDialog();
        } }).show();
    }

    /** Rozměr podvozku pro průjezd navigací a rychlost autonomie 10–300 % (modul /api/nav). */
    private void sizeDialog() {
        if (urls.length == 0) return;
        api.getFrom(urls[sel], "/api/nav", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            final JSONObject pr = o != null ? o.optJSONObject("params") : null;
            if (pr == null) { Toast.makeText(ChassisActivity.this, "Modul neodpovídá" + (err != null ? ": " + err : ""), Toast.LENGTH_LONG).show(); return; }
            ChassisSpeedDialog.show(ChassisActivity.this, pr, pr.optBoolean("car"), pr.optBoolean("car") ? "RC auto" : "robot", new ChassisSpeedDialog.Done() { public void save(Map<String, String> q) {
                post("/api/nav", q, "Velikost a rychlost uloženy v modulu");
            } });
        } });
    }

    /** Odometrie: zdroj natočení (podvozek, uloží se ve flash) a vazba na SLAM (modul). */
    private void odoDialog() {
        if (urls.length == 0) return;
        final int[] dc = arr(last, "dcfg"), od = arr(last, "odo");
        final int curSrc = dc != null && dc.length > 17 ? dc[17] : 0, used = dc != null && dc.length > 18 ? dc[18] : -1;
        api.getFrom(urls[sel], "/api/slam", 2500, new RemoteApi.Result() { public void done(JSONObject o, String err) {
            final JSONObject pr = o != null ? o.optJSONObject("params") : null;
            LinearLayout l = new LinearLayout(ChassisActivity.this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (18 * d), (int) (6 * d), (int) (18 * d), 0);
            TextView h1 = new TextView(ChassisActivity.this); h1.setText("Natočení odometrie (dráha je vždy z enkodérů)"); h1.setTextColor(0xFFFFB300); h1.setTextSize(15); l.addView(h1);
            final android.widget.RadioGroup rg = new android.widget.RadioGroup(ChassisActivity.this);
            String[] lab = { "IMU podvozku – gyro + kompas (doporučeno; bez IMU samo enkodéry)", "Jen enkodéry – rozdíl kol (rozchod z kalibrace otáčení)", "IMU telefonu modulu – telefon pevně na robotu (bez čerstvého kurzu IMU podvozku)" };
            for (int i = 0; i < 3; i++) { android.widget.RadioButton rb = new android.widget.RadioButton(ChassisActivity.this); rb.setText(lab[i]); rb.setId(300 + i); rg.addView(rb); }
            rg.check(300 + Math.max(0, Math.min(2, curSrc)));
            l.addView(rg);
            TextView st = new TextView(ChassisActivity.this); st.setTextColor(0xFF90A4AE); st.setTextSize(12);
            st.setText(dc == null || dc.length <= 17 ? "Podvozek s tímto firmwarem neumí volbu zdroje (nahraj 24.11.234-D800 z balíčku 2.9.325+)."
                    : "Teď se používá: " + (used == 0 ? "IMU podvozku" : used == 1 ? "enkodéry" : used == 2 ? "IMU telefonu modulu" : "–") + (od != null && od.length > 4 ? " · prokluz kol " + od[4] + " %" : ""));
            l.addView(st);
            TextView h2 = new TextView(ChassisActivity.this); h2.setText("Vazba na SLAM (modul)"); h2.setTextColor(0xFFFFB300); h2.setTextSize(15); h2.setPadding(0, (int) (14 * d), 0, 0); l.addView(h2);
            final android.widget.CheckBox fuse = new android.widget.CheckBox(ChassisActivity.this);
            fuse.setText("SLAM bere pohyb mezi skeny z odometrie (odhad + narovnání skenu)"); fuse.setChecked(pr == null || pr.optBoolean("fuse", true)); l.addView(fuse);
            final TextView ft = new TextView(ChassisActivity.this); ft.setTextColor(Color.WHITE); l.addView(ft);
            final android.widget.SeekBar fix = new android.widget.SeekBar(ChassisActivity.this); fix.setMax(100);
            final int fix0 = (int) Math.round((pr != null ? pr.optDouble("odoFix", 0.6) : 0.6) * 100); fix.setProgress(fix0);
            ft.setText("Korekce odometrie ze SLAM: " + fix0 + " % na sken (0 = bez korekce, navigace pak jede jen podle odometrie mezi skeny)");
            fix.setOnSeekBarChangeListener(new android.widget.SeekBar.OnSeekBarChangeListener() {
                public void onProgressChanged(android.widget.SeekBar s, int p, boolean u) { ft.setText("Korekce odometrie ze SLAM: " + p + " % na sken (0 = bez korekce, navigace pak jede jen podle odometrie mezi skeny)"); }
                public void onStartTrackingTouch(android.widget.SeekBar s) { } public void onStopTrackingTouch(android.widget.SeekBar s) { } });
            l.addView(fix);
            TextView nt = new TextView(ChassisActivity.this); nt.setTextColor(0xFF90A4AE); nt.setTextSize(12);
            nt.setText("Kompas pro sever mapy SLAM a kurz SLAM se nastavují v panelu SLAM → ⚙ Nastavení → Kurz robota." + (pr == null ? "\n⚠ Modul neodpověděl – vazba na SLAM se neuloží." : ""));
            l.addView(nt);
            final boolean fuse0 = fuse.isChecked();
            ScrollView sv = new ScrollView(ChassisActivity.this); sv.addView(l);
            new AlertDialog.Builder(ChassisActivity.this).setTitle("Odometrie podvozku").setView(sv).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
                int src = rg.getCheckedRadioButtonId() - 300;
                boolean any = false;
                if (src != curSrc) { post("/api/chassis/dcfg", m("ohdg", String.valueOf(src)), "Odometrie: " + (src == 0 ? "IMU podvozku" : src == 1 ? "enkodéry" : "IMU telefonu modulu")); any = true; }
                if (pr != null && (fix.getProgress() != fix0 || fuse.isChecked() != fuse0)) {
                    Map<String, String> q = new HashMap<String, String>(); q.put("odoFix", String.format(Locale.US, "%.2f", fix.getProgress() / 100.0)); q.put("fuse", fuse.isChecked() ? "1" : "0");
                    post("/api/slam", q, "Vazba odometrie na SLAM uložena"); any = true;
                }
                if (!any) Toast.makeText(ChassisActivity.this, "Beze změny", Toast.LENGTH_SHORT).show();
            } }).setNegativeButton("Zrušit", null).show();
        } });
    }

    private void settings() {
        int[] dc = arr(last, "dcfg");
        final String[] keys = { "dia", "slots", "vmax", "acc", "dec", "track", "kp", "ki" };   // pulzy/m: kalibrace geometrie
        final String[] lab = { "Průměr kola [mm]", "Zubů clony na otáčku", "Nejvyšší rychlost [mm/s] (autotune nastaví sám)", "Zrychlení [mm/s²]", "Brzdění [mm/s²]",
                "Rozchod kol [mm] (jen bez IMU)", "PI kp [‰ na mm/s] (autotune)", "PI ki [‰ na mm] (autotune)" };
        final String[] cur = new String[keys.length];
        final boolean dflt = dc == null || dc.length < 8;
        if (dflt) {                                  // podvozek zatim neodpovedel: vychozi hodnoty firmwaru pro profil (chassis_profile.h)
            int pid = profId(); String[] dv = PDEF[pid >= 0 ? pid : 0];
            System.arraycopy(dv, 0, cur, 0, cur.length);
        } else {
            cur[0] = String.format(Locale.US, "%.1f", dc[3] / 10.0); cur[1] = String.valueOf(dc[4]); cur[2] = String.valueOf(dc[0]); cur[3] = String.valueOf(dc[1]);
            cur[4] = String.valueOf(dc[2]); cur[5] = String.valueOf(dc[5]); cur[6] = String.format(Locale.US, "%.2f", dc[6] / 100.0); cur[7] = String.format(Locale.US, "%.2f", dc[7] / 100.0);
        }
        LinearLayout l = new LinearLayout(this); l.setOrientation(LinearLayout.VERTICAL); l.setPadding((int) (16 * d), 0, (int) (16 * d), 0);
        TextView hint = new TextView(this);
        hint.setText((dflt ? "⚠ Podvozek zatím neposlal stav – v polích jsou VÝCHOZÍ hodnoty firmwaru. Uloží se jen ty, které změníš.\n\n" : "Hodnoty jsou aktuálně uložené v podvozku. ")
                + "Obvykle stačí změřit průměr kola a spustit Autotune jízdy – zbytek nastaví sám. Prázdné pole = beze změny.");
        l.addView(hint);
        final EditText[] ed = new EditText[keys.length];
        for (int i = 0; i < keys.length; i++) {
            TextView t = new TextView(this); t.setText(lab[i]); l.addView(t);
            ed[i] = new EditText(this); ed[i].setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL);
            if (cur[i] != null) ed[i].setText(cur[i]);
            l.addView(ed[i]);
        }
        ScrollView sv = new ScrollView(this); sv.addView(l);
        new AlertDialog.Builder(this).setTitle("Nastavení jízdy").setView(sv).setPositiveButton("Uložit do podvozku", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            Map<String, String> q = new HashMap<String, String>();
            for (int i = 0; i < keys.length; i++) {
                String v = ed[i].getText().toString().trim().replace(',', '.');
                if (v.length() > 0 && !v.equals(cur[i])) q.put(keys[i], v);
            }
            if (q.isEmpty()) { Toast.makeText(ChassisActivity.this, "Beze změny", Toast.LENGTH_SHORT).show(); return; }
            post("/api/chassis/dcfg", q, "nastavení jízdy uloženo");
        } }).setNegativeButton("Zrušit", null).show();
    }

    private void nextModule() {
        if (urls.length < 2) return;
        sel = (sel + 1) % urls.length; api.setBase(urls[sel]); last = null; odo.clear(); updateTitle();
    }

    private void updateTitle() {
        String n = urls.length == 0 ? "–" : sel < names.length && names[sel] != null ? names[sel] : urls[sel];
        title.setText("  Podvozek – " + n + (urls.length > 1 ? "  ▸" : ""));
    }

    // ------------------------------------------------------------ helpers

    private Button btn(String t, int bg, final Runnable r) {
        Button b = new cz.maros.phonemodule.compat.Btn(this);
        b.setText(t); b.setTextColor(Color.WHITE); b.setTextSize(13); b.setBackgroundColor(bg); b.setPadding(2, 2, 2, 2);
        b.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { r.run(); } });
        return b;
    }
    private LinearLayout row() { LinearLayout r = new LinearLayout(this); r.setOrientation(LinearLayout.HORIZONTAL); return r; }
    private LinearLayout.LayoutParams wl() { LinearLayout.LayoutParams p = new LinearLayout.LayoutParams(0, -1, 1); p.setMargins((int) (2 * d), (int) (2 * d), (int) (2 * d), (int) (2 * d)); return p; }

    // ------------------------------------------------------------ 2D odometrie

    /** Draha robota z odometrie (x dopredu pri vynulovani = nahoru, y doleva), mrizka, robot s koly, meritko. */
    private class OdoView extends View {
        private final ArrayList<float[]> trail = new ArrayList<float[]>();
        private float rx, ry, rth; private boolean have; private boolean fit = true;
        private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        private float panX, panY, lastTx, lastTy; private float userScale = 0;
        OdoView(Context c) { super(c); }
        void clear() { trail.clear(); have = false; panX = panY = 0; invalidate(); }
        void toggleZoom() { fit = !fit; userScale = 0; panX = panY = 0; invalidate(); }
        void feed(JSONObject o) {
            int[] od = arr(o, "odo");
            if (od == null) return;
            float x = od[0] / 1000f, y = od[1] / 1000f, th = od[2] / 10f;
            if (!have || Math.hypot(x - rx, y - ry) > 0.02) { trail.add(new float[] { x, y }); if (trail.size() > 6000) trail.subList(0, 1000).clear(); }
            if (have && Math.hypot(x, y) < 0.005 && Math.hypot(rx, ry) > 0.2) trail.clear();   // odometrie vynulovana jinde
            rx = x; ry = y; rth = th; have = true;
            invalidate();
        }
        @Override public boolean onTouchEvent(MotionEvent e) {
            if (e.getAction() == MotionEvent.ACTION_DOWN) { lastTx = e.getX(); lastTy = e.getY(); return true; }
            if (e.getAction() == MotionEvent.ACTION_MOVE) { panX += e.getX() - lastTx; panY += e.getY() - lastTy; lastTx = e.getX(); lastTy = e.getY(); invalidate(); return true; }
            return true;
        }
        @Override protected void onDraw(Canvas c) {
            int w = getWidth(), hh = getHeight();
            c.drawColor(0xFF0F151B);
            // meritko: celé = vejde se cela draha (min 2 m), priblizit = 1,5 m kolem robota
            float minX = -1, maxX = 1, minY = -1, maxY = 1;
            if (fit) for (float[] q : trail) { minX = Math.min(minX, q[0]); maxX = Math.max(maxX, q[0]); minY = Math.min(minY, q[1]); maxY = Math.max(maxY, q[1]); }
            float cxw, cyw, span;
            if (fit) { cxw = 0.5f * (minX + maxX); cyw = 0.5f * (minY + maxY); span = Math.max(maxX - minX, maxY - minY) * 1.15f; }
            else { cxw = rx; cyw = ry; span = 1.5f; }
            final float sc = Math.min(w, hh) / Math.max(span, 0.5f);
            final float ox = w * 0.5f + panX, oy = hh * 0.5f + panY;
            // svet: x dopredu = nahoru, y doleva = doleva
            // obrazovka: sx = ox - (y - cyw)*sc, sy = oy - (x - cxw)*sc
            float step = span > 20 ? 5 : span > 6 ? 1 : span > 2.5f ? 0.5f : 0.25f;
            p.setStrokeWidth(1);
            for (int k = (int) Math.floor((cyw - span) / step); k <= (int) Math.ceil((cyw + span) / step); k++) {
                float sx = ox - (k * step - cyw) * sc; p.setColor(k == 0 ? 0xFF37474F : 0xFF1C262E); c.drawLine(sx, 0, sx, hh, p);
            }
            for (int k = (int) Math.floor((cxw - span) / step); k <= (int) Math.ceil((cxw + span) / step); k++) {
                float sy = oy - (k * step - cxw) * sc; p.setColor(k == 0 ? 0xFF37474F : 0xFF1C262E); c.drawLine(0, sy, w, sy, p);
            }
            // draha
            if (trail.size() > 1) {
                Path path = new Path();
                for (int i = 0; i < trail.size(); i++) { float[] q = trail.get(i); float sx = ox - (q[1] - cyw) * sc, sy = oy - (q[0] - cxw) * sc; if (i == 0) path.moveTo(sx, sy); else path.lineTo(sx, sy); }
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2.5f * d); p.setColor(0xFF4FC3F7); c.drawPath(path, p); p.setStyle(Paint.Style.FILL);
            }
            // start
            p.setColor(0xFF66BB6A); c.drawCircle(ox - (0 - cyw) * sc, oy - (0 - cxw) * sc, 4 * d, p);
            // robot: 0,35 m kruh / obdelnik s koly, sipka smeru
            if (have) {
                float sx = ox - (ry - cyw) * sc, sy = oy - (rx - cxw) * sc;
                c.save(); c.translate(sx, sy); c.rotate(-rth);
                float rr = Math.max(0.175f * sc, 10 * d);
                p.setColor(0x55FFB300); c.drawCircle(0, 0, rr, p);
                p.setColor(0xFF263238); c.drawRect(-rr * 1.05f, -rr * 0.35f, -rr * 0.8f, rr * 0.35f, p); c.drawRect(rr * 0.8f, -rr * 0.35f, rr * 1.05f, rr * 0.35f, p);
                p.setColor(0xFFFFB300); Path a = new Path(); a.moveTo(0, -rr * 1.1f); a.lineTo(-rr * 0.35f, -rr * 0.3f); a.lineTo(rr * 0.35f, -rr * 0.3f); a.close(); c.drawPath(a, p);
                c.restore();
            }
            p.setColor(0xFF90A4AE); p.setTextSize(11 * d);
            c.drawText(String.format(Locale.US, "mřížka %s m · %s · táhni = posun", step >= 1 ? String.valueOf((int) step) : String.valueOf(step), fit ? "celá dráha" : "kolem robota"), 6 * d, hh - 6 * d, p);
            if (have) { p.setColor(Color.WHITE); p.setTextSize(13 * d); c.drawText(String.format(Locale.US, "x %.2f  y %.2f m  %.0f°", rx, ry, rth), 6 * d, 16 * d, p); }
        }
    }

    // ------------------------------------------------------------ kola

    /** Rychlost kol: sloupec chtena (obrys) / skutecna (vypln) v mm/s, pod tim PWM. Cervene = porucha kola. */
    private class WheelsView extends View {
        private int[] dv, en, dc;
        private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        WheelsView(Context c) { super(c); }
        void feed(JSONObject o) { dv = arr(o, "drv"); en = arr(o, "enc"); dc = arr(o, "dcfg"); invalidate(); }
        @Override protected void onDraw(Canvas c) {
            int w = getWidth(), hh = getHeight();
            c.drawColor(0xFF121A21);
            float vmax = dc != null && dc[0] > 0 ? dc[0] : 400;
            float top = 18 * d, bot = hh - 34 * d, mid = 0.5f * (top + bot), half = 0.5f * (bot - top);
            p.setColor(0xFF37474F); p.setStrokeWidth(1); c.drawLine(0, mid, w, mid, p);
            String[] nm = { "L", "P" };
            for (int i = 0; i < 2; i++) {
                float cx = w * (i == 0 ? 0.3f : 0.7f), bw = w * 0.16f;
                float vm = en != null ? en[2 + i] : 0, vr = dv != null ? dv[3 + i] : 0;
                boolean bad = dv != null && ((dv[7] >> i) & 1) != 0 || dv != null && ((dv[7] >> (2 + i)) & 1) != 0;
                float ym = mid - Math.max(-1, Math.min(1, vm / vmax)) * half, yr = mid - Math.max(-1, Math.min(1, vr / vmax)) * half;
                p.setStyle(Paint.Style.FILL); p.setColor(bad ? 0xFFE53935 : 0xFF26A69A);
                c.drawRect(new RectF(cx - bw / 2, Math.min(mid, ym), cx + bw / 2, Math.max(mid, ym)), p);
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2 * d); p.setColor(0xFFFFB300);
                c.drawLine(cx - bw * 0.75f, yr, cx + bw * 0.75f, yr, p);
                p.setStyle(Paint.Style.FILL); p.setColor(Color.WHITE); p.setTextSize(12 * d); p.setTextAlign(Paint.Align.CENTER);
                c.drawText(nm[i] + String.format(Locale.US, " %.0f", vm), cx, 13 * d, p);
                p.setColor(0xFF90A4AE); p.setTextSize(10 * d);
                c.drawText(dv != null ? String.format(Locale.US, "PWM %d‰", dv[5 + i]) : "", cx, hh - 20 * d, p);
                c.drawText(String.format(Locale.US, "cíl %.0f", vr), cx, hh - 8 * d, p);
            }
            p.setTextAlign(Paint.Align.LEFT); p.setColor(0xFF607D8B); p.setTextSize(9 * d);
            c.drawText("mm/s", 2 * d, mid - 2 * d, p);
        }
    }
}
