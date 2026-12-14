package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.content.SharedPreferences;
import android.os.Bundle;
import android.os.Handler;
import android.view.Window;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.RadioButton;
import android.widget.RadioGroup;
import android.widget.ScrollView;
import android.widget.SeekBar;
import android.widget.TextView;

import java.util.Locale;

/**
 * Nastaveni operatora: verejna doprava IDS JMK (zive polohy, druhy, okruh, varovani, zdroj), simulovane vozy
 * v mape a simulaci, vrstvy mapy. Uklada se do stejnych predvoleb jako mapa ("operator_map"), mapa je nacte po navratu.
 */
public class SettingsActivity extends Activity implements TileCache.Listener {
    private SharedPreferences prefs;
    private final Handler h = new Handler();
    private TextView status;
    private Transit transit;
    private final CheckBox[] types = new CheckBox[6];
    private CheckBox live, warn, rails, synthMap, synthSim, aerial, roads, bld, bld3d, air, sky, places, terrain;
    private SeekBar radius, synthN;
    private RadioGroup src;
    private EditText custom;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        prefs = getSharedPreferences("operator_map", MODE_PRIVATE);
        SharedMaps.acquire(this, this);
        transit = SharedMaps.transit();
        float d = Ui.dp(this);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(Ui.BG);
        Ui.header(this, root, "Nastavení", new Runnable() { public void run() { finish(); } });
        ScrollView sv = new ScrollView(this);
        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        col.setPadding(0, (int) (6 * d), 0, (int) (20 * d));
        sv.addView(col);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));

        // ---- verejna doprava
        LinearLayout k = Ui.card(this, col, "Veřejná doprava IDS JMK", "Živé polohy tramvají, trolejbusů, autobusů a vlaků v mapě, simulaci a navigaci");
        status = Ui.text(this, k, "", 12.5f, Ui.ACCENT, false);
        status.setPadding(0, 0, 0, (int) (6 * d));
        live = Ui.toggle(this, k, "Živé polohy vozů", "Proud KORDIS JMK (data.brno.cz, CC BY). Server dostává jen oblast kolem tebe – podle provozu desítky kB za minutu.", prefs.getBoolean("transit", true));
        String[] tn = { "Tramvaje", "Trolejbusy", "Autobusy MHD Brno", null, "Regionální autobusy a MHD ostatních měst", "Vlaky" };
        for (int i = 0; i < tn.length; i++) if (tn[i] != null) types[i] = Ui.toggle(this, k, tn[i], null, prefs.getBoolean("transit.t" + i, true));
        radius = Ui.slider(this, k, "Okruh", 1, 30, prefs.getInt("transit.radius", 8), new Ui.Fmt() { public String f(int v) { return v + " km"; } });
        warn = Ui.toggle(this, k, "Varovat, když vůz kříží trasu", "Vůz, jehož dráha na příští minutu projde do 15 m od naplánované trasy, je v mapě orámovaný; při navigaci hlasové upozornění.", prefs.getBoolean("transit.warn", true));
        rails = Ui.toggle(this, k, "Koleje v mapě (vlak, tramvaj)", "Z OpenStreetMap; dřív uložené oblasti se doplní na pozadí.", prefs.getBoolean("rails", true));
        Ui.text(this, k, "Zdroj živých dat", 13.5f, Ui.TEXT, true).setPadding(0, (int) (10 * d), 0, 0);
        src = new RadioGroup(this);
        String cur = prefs.getString("transit.url", Transit.STREAMS[0]);
        int sel = -1;
        for (int i = 0; i < Transit.STREAMS.length; i++) {
            RadioButton r = new RadioButton(this);
            r.setId(100 + i); r.setTextColor(Ui.DIM); r.setTextSize(12);
            r.setText(i == 0 ? "KORDIS proud (výchozí)" : "Záložní proud " + i);
            src.addView(r);
            if (Transit.STREAMS[i].equals(cur)) sel = i;
        }
        RadioButton rc = new RadioButton(this);
        rc.setId(199); rc.setTextColor(Ui.DIM); rc.setTextSize(12); rc.setText("Vlastní adresa (wss://…)");
        src.addView(rc);
        src.check(sel >= 0 ? 100 + sel : 199);
        k.addView(src);
        custom = new EditText(this);
        custom.setSingleLine(true); custom.setTextSize(12); custom.setText(sel >= 0 ? "" : cur); custom.setHint("wss://…/StreamServer/subscribe");
        k.addView(custom);

        // ---- simulovane vozy
        k = Ui.card(this, col, "Simulované vozy", "Tramvaje po tramvajových kolejích, vlaky po železnici, autobusy po hlavních silnicích – přednostně tam, kde kříží tvoji trasu");
        synthMap = Ui.toggle(this, k, "V mapě operátora", "Přerušovaný obrys, popisek „sim“.", prefs.getBoolean("transit.synth", false));
        synthSim = Ui.toggle(this, k, "V 3D simulaci", "Autopilot na trase dává přednost; srážka se ohlásí.", prefs.getBoolean("sim.transitSynth", true));
        synthN = Ui.slider(this, k, "Počet vozů", 1, 30, prefs.getInt("transit.synthN", 8), new Ui.Fmt() { public String f(int v) { return String.valueOf(v); } });

        // ---- vrstvy mapy
        k = Ui.card(this, col, "Mapa", "Vrstvy mapy operátora (totéž jako tlačítko VRS v mapě)");
        aerial = Ui.toggle(this, k, "Letecká mapa (místo OSM)", null, prefs.getBoolean("aerial", false));
        roads = Ui.toggle(this, k, "Silnice a názvy ulic", null, prefs.getBoolean("roads", false));
        bld = Ui.toggle(this, k, "3D modely budov", null, prefs.getBoolean("bld", true));
        bld3d = Ui.toggle(this, k, "Budovy jen ve 3D zobrazení", null, prefs.getBoolean("bld3dOnly", true));
        terrain = Ui.toggle(this, k, "Výškový terén ve 3D", null, prefs.getBoolean("terrain", true));
        air = Ui.toggle(this, k, "Letecký provoz (ADS-B)", null, prefs.getBoolean("air", true));
        sky = Ui.toggle(this, k, "Slunce a Měsíc", null, prefs.getBoolean("sky", true));
        places = Ui.toggle(this, k, "Názvy měst a obcí", null, prefs.getBoolean("places", true));

        LinearLayout r = Ui.row(this, col);
        r.setPadding((int) (10 * d), (int) (10 * d), 0, 0);
        Ui.add(r, Ui.button(this, "Uložit", true, new Runnable() { public void run() { save(); finish(); } }));
        Ui.add(r, Ui.button(this, "Zrušit", false, new Runnable() { public void run() { finish(); } }));
        setContentView(root);
        h.post(tick);
    }

    private final Runnable tick = new Runnable() { public void run() {
        if (transit != null) status.setText(String.format(Locale.US, "Stav: %s · zpráv %d · %.1f MB · simulace %d vozů",
                transit.enabled() ? transit.status : "vypnuto", transit.messages, transit.bytes / 1048576.0, transit.synthCount()));
        h.postDelayed(this, 1000);
    } };

    private void save() {
        SharedPreferences.Editor e = prefs.edit();
        e.putBoolean("transit", live.isChecked()).putBoolean("transit.warn", warn.isChecked()).putBoolean("rails", rails.isChecked())
                .putInt("transit.radius", radius.getProgress() + 1).putBoolean("transit.synth", synthMap.isChecked())
                .putBoolean("sim.transitSynth", synthSim.isChecked()).putInt("transit.synthN", synthN.getProgress() + 1);
        for (int i = 0; i < types.length; i++) if (types[i] != null) e.putBoolean("transit.t" + i, types[i].isChecked());
        int id = src.getCheckedRadioButtonId();
        String url = id >= 100 && id < 100 + Transit.STREAMS.length ? Transit.STREAMS[id - 100] : custom.getText().toString().trim();
        if (!url.startsWith("ws://") && !url.startsWith("wss://")) url = Transit.STREAMS[0];
        e.putString("transit.url", url);
        e.putBoolean("aerial", aerial.isChecked()).putBoolean("roads", roads.isChecked()).putBoolean("bld", bld.isChecked()).putBoolean("bld3dOnly", bld3d.isChecked())
                .putBoolean("terrain", terrain.isChecked()).putBoolean("air", air.isChecked()).putBoolean("sky", sky.isChecked()).putBoolean("places", places.isChecked());
        e.commit();
        if (transit != null && !url.equals(transit.url)) { transit.url = url; transit.setEnabled(false); }   // mapa ho po navratu spusti s novou adresou
    }

    public void onTile() { }

    @Override
    protected void onDestroy() {
        h.removeCallbacks(tick);
        SharedMaps.release(this);
        super.onDestroy();
    }
}
