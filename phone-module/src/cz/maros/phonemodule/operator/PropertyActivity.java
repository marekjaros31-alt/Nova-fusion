package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.content.Intent;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.location.Location;
import android.location.LocationManager;
import android.net.Uri;
import android.os.Bundle;
import android.os.Handler;
import android.view.View;
import android.view.Window;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import org.json.JSONObject;

import java.io.InputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Nemovitosti: seznam, import 3D modelu (IFC, GLB/glTF, OBJ v ZIPu s texturami, STL), umisteni na mapu (adresa,
 * moje poloha, zarovnani na budovu z OSM, natoceni) a interierovy rezim (InteriorView: 2,5D a 3D, patra, mistnosti,
 * body zajmu, poloha robota / dronu, navigace robota uvnitr).
 */
public class PropertyActivity extends Activity implements TileCache.Listener {
    static Props store;                           // sdilene s mapou operatora
    static final int PICK = 41, PICK_REPLACE = 42;

    public static synchronized Props store(android.content.Context c) {
        if (store == null) { store = new Props(c.getApplicationContext().getFilesDir()); Props.syncPrefs = SyncActivity.prefs(c); }
        return store;
    }

    private final Handler h = new Handler();
    private LinearLayout list;
    private FrameLayout frame;
    private InteriorView view;
    private Props.Prop replaceTarget;
    private String[] urls = new String[0], names = new String[0];

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        store(this);
        SharedMaps.acquire(this, this);
        String[] u = getIntent().getStringArrayExtra("urls"), n = getIntent().getStringArrayExtra("names");
        if (u != null) { urls = u; names = n != null ? n : u; }
        frame = new FrameLayout(this);
        setContentView(frame);
        String plc = getIntent().getStringExtra("place");
        Props.Prop pp = plc != null ? store.get(plc) : null;
        if (pp != null && view == null) { fill(); placeMenu(pp); getIntent().removeExtra("place"); return; }
        String open = getIntent().getStringExtra("open");
        Props.Prop p = open != null ? store.get(open) : null;
        if (p != null && p.model != null) openInterior(p); else showList();
        if (!store.loaded) h.postDelayed(waitLoad, 300); else importFromIntent();
    }

    /** Sken z 3D skeneru (ARCore / Vize): importFile = cesta ke GLB, importUnit = délka jednotky v m, walk = rovnou chůze po modelu. */
    private boolean imported;
    private void importFromIntent() {
        final String f = getIntent().getStringExtra("importFile");
        if (f == null || imported) return;
        imported = true;
        String nm = getIntent().getStringExtra("importName");
        importUnit = getIntent().getDoubleExtra("importUnit", 0); importWalk = getIntent().getBooleanExtra("walk", false);
        importAsync(nm != null ? nm : new java.io.File(f).getName(), new Src() { public InputStream open() throws Exception { return new java.io.FileInputStream(f); } }, null);
    }
    private double importUnit; private boolean importWalk;

    private final Runnable waitLoad = new Runnable() { public void run() {
        if (!store.loaded) { h.postDelayed(this, 300); return; }
        importFromIntent();
        String open = getIntent().getStringExtra("open");
        Props.Prop p = open != null ? store.get(open) : null;
        if (view == null && p != null && p.model != null) openInterior(p); else if (view == null) fill();
    } };

    public void onTile() { }

    @Override
    protected void onDestroy() {
        if (view != null) view.stop();
        SharedMaps.release(this);
        super.onDestroy();
    }

    @Override
    public void onBackPressed() {
        if (view != null) { view.stop(); view = null; showList(); } else super.onBackPressed();
    }

    // ------------------------------------------------------------ seznam

    void showList() {
        frame.removeAllViews();
        float d = Ui.dp(this);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(Ui.BG);
        Ui.header(this, root, "Nemovitosti", new Runnable() { public void run() { finish(); } });
        ScrollView sv = new ScrollView(this);
        list = new LinearLayout(this);
        list.setOrientation(LinearLayout.VERTICAL);
        list.setPadding(0, (int) (6 * d), 0, (int) (20 * d));
        sv.addView(list);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        frame.addView(root);
        fill();
    }

    private void fill() {
        list.removeAllViews();
        List<Props.Prop> all = store.all();
        LinearLayout k = Ui.card(this, list, "Přidat nemovitost", "3D model: IFC (s patry a místnostmi), GLB / glTF, OBJ (v ZIPu i s .mtl a texturami), STL. Model z IFC umí nejvíc – patra, místnosti, dveře.");
        LinearLayout r = Ui.row(this, k);
        Ui.add(r, Ui.button(this, "Vybrat soubor…", true, new Runnable() { public void run() { pick(PICK); } }));
        Ui.add(r, Ui.button(this, "Z adresy URL…", false, new Runnable() { public void run() { fromUrl(null); } }));
        for (final Props.Prop p : all) {
            String sub = (p.address.length() > 0 ? p.address + "\n" : "") + (p.model != null ? p.model.info : "bez modelu")
                    + (p.model != null && !p.model.storeys.isEmpty() ? "\n" + p.model.storeys.size() + " patra · " + p.model.rooms.size() + " místností" : "")
                    + "\n" + (p.placed() ? String.format(Locale.US, "na mapě: %.6f, %.6f · natočení %.0f°", p.lat, p.lon, p.yaw) : "zatím neumístěno na mapě")
                    + (p.pois.isEmpty() ? "" : " · " + p.pois.size() + " bodů zájmu");
            LinearLayout c = Ui.card(this, list, p.name, sub);
            LinearLayout rr = Ui.row(this, c);
            Ui.add(rr, Ui.button(this, "Interiér", true, new Runnable() { public void run() { if (p.model != null) openInterior(p); } }));
            Ui.add(rr, Ui.button(this, "Umístit…", false, new Runnable() { public void run() { placeMenu(p); } }));
            LinearLayout r3 = Ui.row(this, c);
            Ui.add(r3, Ui.button(this, "Mapování a navigace robota", true, new Runnable() { public void run() { if (p.model != null) indoor(p); } }));
            LinearLayout r2 = Ui.row(this, c);
            Ui.add(r2, Ui.button(this, "Přejmenovat", false, new Runnable() { public void run() { rename(p); } }));
            Ui.add(r2, Ui.button(this, "Nový model…", false, new Runnable() { public void run() { replaceTarget = p; pick(PICK_REPLACE); } }));
            Ui.add(r2, Ui.button(this, "Smazat", false, new Runnable() { public void run() { confirm("Smazat " + p.name + "?", "Model, umístění i body zájmu se smažou.", new Runnable() { public void run() { store.remove(p); fill(); } }); } }));
        }
        if (all.isEmpty()) Ui.text(this, list, "   Zatím žádná nemovitost.", 13, Ui.DIM, false);
    }

    void toast(String s) { android.widget.Toast.makeText(this, s, android.widget.Toast.LENGTH_LONG).show(); }

    void confirm(String t, String m, final Runnable ok) {
        new AlertDialog.Builder(this).setTitle(t).setMessage(m).setPositiveButton("Ano", new DialogInterface.OnClickListener() { public void onClick(DialogInterface dd, int w) { ok.run(); } })
                .setNegativeButton("Zrušit", null).show();
    }

    private void rename(final Props.Prop p) {
        final EditText e = new EditText(this);
        e.setText(p.name);
        new AlertDialog.Builder(this).setTitle("Název").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Uložit", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) { p.name = e.getText().toString().trim(); store.save(p); fill(); }
        }).setNegativeButton("Zrušit", null).show();
    }

    // ------------------------------------------------------------ import

    private void pick(int code) {
        Intent i = new Intent(Intent.ACTION_GET_CONTENT);
        i.setType("*/*");
        i.addCategory(Intent.CATEGORY_OPENABLE);
        try { startActivityForResult(Intent.createChooser(i, "3D model (IFC, GLB, glTF, OBJ/ZIP, STL)"), code); }
        catch (Exception e) { toast("Telefon nemá výběr souborů – použij adresu URL"); }
    }

    @Override
    protected void onActivityResult(int req, int res, Intent data) {
        super.onActivityResult(req, res, data);
        if (res != RESULT_OK || data == null || data.getData() == null) return;
        final Uri u = data.getData();
        final boolean repl = req == PICK_REPLACE;
        importAsync(name(u), new Src() { public InputStream open() throws Exception { return getContentResolver().openInputStream(u); } }, repl ? replaceTarget : null);
    }

    interface Src { InputStream open() throws Exception; }

    private String name(Uri u) {
        String n = null;
        try {
            android.database.Cursor c = getContentResolver().query(u, new String[] { "_display_name" }, null, null, null);
            if (c != null) { if (c.moveToFirst()) n = c.getString(0); c.close(); }
        } catch (Throwable ignored) { }
        if (n == null) { n = u.getLastPathSegment(); if (n == null) n = "model"; n = n.substring(n.lastIndexOf('/') + 1); }
        return n;
    }

    private void fromUrl(final Props.Prop target) {
        final EditText e = new EditText(this);
        e.setHint("https://…/dum.ifc (nebo .glb, .zip)");
        new AlertDialog.Builder(this).setTitle("Model z adresy").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Stáhnout", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                final String url = e.getText().toString().trim();
                if (url.length() == 0) return;
                String nm = url.substring(url.lastIndexOf('/') + 1);
                if (nm.indexOf('?') > 0) nm = nm.substring(0, nm.indexOf('?'));
                importAsync(nm, new Src() { public InputStream open() throws Exception {
                    java.net.HttpURLConnection c = (java.net.HttpURLConnection) new java.net.URL(url).openConnection();
                    c.setConnectTimeout(15000); c.setReadTimeout(60000);
                    if (c.getResponseCode() != 200) throw new Exception("HTTP " + c.getResponseCode());
                    return c.getInputStream();
                } }, target);
            }
        }).setNegativeButton("Zrušit", null).show();
    }

    static final PropModel.Tex TEX = new PropModel.Tex() {
        public int[] decode(byte[] img, int[] wh) {
            try {
                BitmapFactory.Options o = new BitmapFactory.Options();
                o.inJustDecodeBounds = true;
                BitmapFactory.decodeByteArray(img, 0, img.length, o);
                int s = 1;
                while (Math.max(o.outWidth, o.outHeight) / s > 512) s *= 2;
                o = new BitmapFactory.Options(); o.inSampleSize = s;
                Bitmap b = BitmapFactory.decodeByteArray(img, 0, img.length, o);
                if (b == null) return null;
                wh[0] = b.getWidth(); wh[1] = b.getHeight();
                int[] px = new int[wh[0] * wh[1]];
                b.getPixels(px, 0, wh[0], 0, 0, wh[0], wh[1]);
                b.recycle();
                return px;
            } catch (Throwable t) { return null; }
        }
    };

    private void importAsync(final String fname, final Src src, final Props.Prop target) {
        final AlertDialog wait = new AlertDialog.Builder(this).setTitle("Načítám model").setMessage(fname + "\nPřevádím na trojúhelníky…").setCancelable(false).show();
        new Thread("prop-import") { public void run() {
            String err = null; Props.Prop made = null;
            try {
                InputStream in = src.open();
                byte[] data;
                try { data = PropModel.readAll(in, 300L << 20); } finally { in.close(); }
                PropModel m = PropModel.load(fname, data, TEX, importUnit, true);
                if (m.tris() > 200000) m = m.simplify(200000);
                if (target != null) { store.replaceModel(target, fname, m); made = target; }
                else made = store.add("", fname, m);
            } catch (Throwable t) { err = t.getMessage() != null ? t.getMessage() : t.toString(); }
            final String e2 = err; final Props.Prop p2 = made;
            h.post(new Runnable() { public void run() {
                try { wait.dismiss(); } catch (Throwable ignored) { }
                if (e2 != null) { toast("Model se nepodařilo načíst: " + e2); return; }
                fill();
                toast(p2.model.info);
                if (importWalk) {                                  // sken: rovnou procházet; umístit na mapu jde později v seznamu
                    importWalk = false;
                    openInterior(p2);
                    h.postDelayed(new Runnable() { public void run() { if (view != null) { view.enterWalk(); toast("Procházení skenu: joystick = chůze, táhni = rozhlédnout. Umístění na mapu a simulace robota: v seznamu Nemovitostí."); } } }, 400);
                    return;
                }
                if (!p2.placed()) placeMenu(p2);
            } });
        } }.start();
    }

    // ------------------------------------------------------------ umisteni

    void placeMenu(final Props.Prop p) {
        String[] it = { "Podle adresy" + (p.address.length() > 0 ? " (" + p.address + ")" : "") + "…", "Na moji polohu (GPS telefonu)", "Zarovnat na budovu z mapy (OSM)",
                "Otočit o 90°", "Otočit o 180°", "Natočení ručně…", "Posunout…", "Výška nad terénem…" };
        new AlertDialog.Builder(this).setTitle("Umístění: " + p.name).setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                switch (w) {
                    case 0: geocode(p); break;
                    case 1: here(p); break;
                    case 2: alignOsm(p, true); break;
                    case 3: p.yaw = (p.yaw + 90) % 360; store.save(p); changed(p); break;
                    case 4: p.yaw = (p.yaw + 180) % 360; store.save(p); changed(p); break;
                    case 5: number(p, "Natočení [°] (po směru hodin)", p.yaw, new Num() { public void set(double v) { p.yaw = ((v % 360) + 360) % 360; } }); break;
                    case 6: nudge(p); break;
                    case 7: number(p, "Výška podlahy přízemí nad terénem [m]", p.alt, new Num() { public void set(double v) { p.alt = v; } }); break;
                }
            }
        }).show();
    }

    interface Num { void set(double v); }

    private void number(final Props.Prop p, String title, double cur, final Num n) {
        final EditText e = new EditText(this);
        e.setText(String.format(Locale.US, "%.2f", cur));
        e.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL | android.text.InputType.TYPE_NUMBER_FLAG_SIGNED);
        new AlertDialog.Builder(this).setTitle(title).setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("OK", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) { try { n.set(Double.parseDouble(e.getText().toString().replace(',', '.'))); store.save(p); changed(p); } catch (Exception ex) { toast("Špatné číslo"); } }
        }).setNegativeButton("Zrušit", null).show();
    }

    private void nudge(final Props.Prop p) {
        if (!p.placed()) { toast("Nejdřív umísti podle adresy nebo polohy"); return; }
        String[] it = { "Sever +1 m", "Jih +1 m", "Východ +1 m", "Západ +1 m", "Sever +0,2 m", "Jih +0,2 m", "Východ +0,2 m", "Západ +0,2 m" };
        new AlertDialog.Builder(this).setTitle("Posunout").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                double s = w < 4 ? 1 : 0.2, dn = w % 4 == 0 ? s : w % 4 == 1 ? -s : 0, de = w % 4 == 2 ? s : w % 4 == 3 ? -s : 0;
                p.lat += dn / 111320.0; p.lon += de / (111320.0 * Math.cos(Math.toRadians(p.lat)));
                store.save(p); changed(p); nudge(p);
            }
        }).show();
    }

    private void changed(Props.Prop p) { if (view != null) view.invalidate(); else fill(); }

    private void geocode(final Props.Prop p) {
        final EditText e = new EditText(this);
        e.setText(p.address);
        e.setHint("ulice číslo, obec");
        new AlertDialog.Builder(this).setTitle("Adresa nemovitosti").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Hledat", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                final String q = e.getText().toString().trim();
                if (q.length() == 0) return;
                p.address = q; store.save(p);
                toast("Hledám adresu…");
                Router.search(q, Double.NaN, Double.NaN, new Router.Found() { public void found(final List<Router.Place> l, final String err) {
                    h.post(new Runnable() { public void run() {
                        if (l.isEmpty()) { toast("Adresa nenalezena" + (err != null ? ": " + err : "")); return; }
                        String[] it = new String[l.size()];
                        for (int i = 0; i < it.length; i++) it[i] = l.get(i).name + "\n" + l.get(i).detail;
                        new AlertDialog.Builder(PropertyActivity.this).setTitle("Vyber místo").setItems(cz.maros.phonemodule.compat.Look.items(it), new DialogInterface.OnClickListener() {
                            public void onClick(DialogInterface d2, int k) { p.lat = l.get(k).lat; p.lon = l.get(k).lon; store.save(p); changed(p); alignOsm(p, false); }
                        }).show();
                    } });
                } });
            }
        }).setNegativeButton("Zrušit", null).show();
    }

    private void here(Props.Prop p) {
        try {
            LocationManager lm = (LocationManager) getSystemService(LOCATION_SERVICE);
            Location l = lm.getLastKnownLocation(LocationManager.GPS_PROVIDER);
            if (l == null) l = lm.getLastKnownLocation(LocationManager.NETWORK_PROVIDER);
            if (l == null) { toast("Poloha telefonu zatím není – zapni GPS"); return; }
            p.lat = l.getLatitude(); p.lon = l.getLongitude(); store.save(p); changed(p);
            toast(String.format(Locale.US, "Umístěno na %.6f, %.6f (±%.0f m) – zarovnej na budovu", p.lat, p.lon, l.getAccuracy()));
        } catch (Throwable t) { toast("Poloha nedostupná: " + t.getMessage()); }
    }

    /** Nejblizsi budova z OSM k mistu nemovitosti: posun a natoceni modelu na jeji obrys. */
    void alignOsm(final Props.Prop p, final boolean verbose) {
        if (!p.placed() || p.model == null) { toast("Nejdřív umísti podle adresy"); return; }
        OsmLayer osm = SharedMaps.osm();
        if (osm == null) return;
        double[] w = OperatorMapView.world(p.lat, p.lon, OsmLayer.ZW);
        double k = 1 / (156543.03392 * Math.cos(Math.toRadians(p.lat)) / (1 << OsmLayer.ZW));
        List<OsmLayer.Tile> ts = osm.around(w[0], w[1], 80 * k);
        OsmLayer.Bld best = null; double bd = 60;
        for (OsmLayer.Tile t : ts) for (OsmLayer.Bld b : t.b) {
            double dd = OsmLayer.inside(b, w[0], w[1]) ? 0 : Math.hypot(b.cx - w[0], b.cy - w[1]) / k;
            double area = (b.x1 - b.x0) * (b.y1 - b.y0) / (k * k);
            if (area < 30) continue;                                        // ne garaz / kulna, kdyz je blizko dum
            if (dd < bd) { bd = dd; best = b; }
        }
        if (best == null) {
            if (verbose) toast(ts.isEmpty() ? "Budovy z OSM se teprve stahují – zkus za chvíli" : "Do 60 m není budova z OSM");
            if (ts.isEmpty()) h.postDelayed(new Runnable() { public void run() { alignOsm(p, false); } }, 4000);
            return;
        }
        double[] en = new double[best.x.length * 2];
        for (int i = 0; i < best.x.length; i++) { en[i * 2] = (best.x[i] - w[0]) / k; en[i * 2 + 1] = -(best.y[i] - w[1]) / k; }
        double[] a = Props.align(p.foot, en);
        if (a == null) return;
        p.yaw = a[0];
        p.lat += a[2] / 111320.0; p.lon += a[1] / (111320.0 * Math.cos(Math.toRadians(p.lat)));
        store.save(p); changed(p);
        toast(String.format(Locale.US, "Zarovnáno na budovu z OSM (natočení %.0f°). Když je dům otočený o 180°, použij Otočit o 180°.", p.yaw));
    }

    // ------------------------------------------------------------ interier

    /** Prostredi mapovani a navigace interieru (pripravena mapa patra, SLAM, autonomni jizda). */
    void indoor(Props.Prop p) {
        android.content.Intent i = new android.content.Intent(this, IndoorActivity.class);
        i.putExtra("prop", p.id);
        if (urls.length > 0) { i.putExtra("url", urls[0]); i.putExtra("name", names.length > 0 ? names[0] : urls[0]); }
        startActivity(i);
    }

    void openInterior(Props.Prop p) {
        frame.removeAllViews();
        view = new InteriorView(this, p, urls, names);
        frame.addView(view);
    }

    /** Nabidka pro misto v interieru (klepnuti). */
    void tapMenu(final Props.Prop p, final int storey, final double x, final double y) {
        PropModel.Room r = p.roomAt(x, y, storey);
        final String where = r != null ? r.name : String.format(Locale.US, "%.1f, %.1f m", x, y);
        List<String> it = new ArrayList<String>();
        it.add("Navigovat robota sem");
        it.add("Přidat bod zájmu sem…");
        it.add("Robot (SLAM) teď stojí tady – navázat mapu");
        it.add("Mapování a navigace robota (připravená mapa patra)…");
        it.add("Simulace: start sem");
        it.add("Simulace: cíl sem");
        new AlertDialog.Builder(this).setTitle(where).setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                if (w == 0) view.navigate(storey, x, y, where);
                else if (w == 1) addPoi(p, storey, x, y);
                else if (w == 2) view.anchorSlam(storey, x, y);
                else if (w == 3) indoor(p);
                else if (w == 4) { if (!view.simOn) view.simToggle(); view.sim.place(storey, x, y); view.pick = 2; view.invalidate(); }
                else { if (!view.simOn) view.simToggle(); view.simGoal(storey, x, y); }
            }
        }).show();
    }

    void addPoi(final Props.Prop p, final int storey, final double x, final double y) {
        LinearLayout l = new LinearLayout(this);
        l.setOrientation(LinearLayout.VERTICAL);
        int pd = (int) (16 * Ui.dp(this)); l.setPadding(pd, pd / 2, pd, 0);
        final EditText e = new EditText(this);
        e.setHint("název (např. Kotel, Čidlo teploty, Nabíječka)");
        l.addView(e);
        final String[] types = { "bod", "zařízení", "čidlo", "kamera", "světlo", "zásuvka", "nabíječka robota", "Foxtrot", "dveře", "jiné" };
        final android.widget.Spinner sp = new android.widget.Spinner(this);
        sp.setAdapter(new android.widget.ArrayAdapter<String>(this, android.R.layout.simple_spinner_item, types));
        l.addView(sp);
        new AlertDialog.Builder(this).setTitle("Bod zájmu").setView(l).setPositiveButton("Přidat", new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                Props.Poi q = new Props.Poi();
                q.name = e.getText().toString().trim(); if (q.name.length() == 0) q.name = types[sp.getSelectedItemPosition()];
                q.type = types[sp.getSelectedItemPosition()]; q.storey = storey; q.x = x; q.y = y;
                p.pois.add(q); store.save(p); view.invalidate();
            }
        }).setNegativeButton("Zrušit", null).show();
    }

    void poiMenu(final Props.Prop p, final Props.Poi q) {
        new AlertDialog.Builder(this).setTitle(q.name + " (" + q.type + ")").setItems(new String[] { "Navigovat robota sem", "Přejmenovat…", "Smazat" }, new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                if (w == 0) view.navigate(q.storey, q.x, q.y, q.name);
                else if (w == 1) {
                    final EditText e = new EditText(PropertyActivity.this); e.setText(q.name);
                    new AlertDialog.Builder(PropertyActivity.this).setTitle("Název").setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("OK", new DialogInterface.OnClickListener() {
                        public void onClick(DialogInterface d2, int k) { q.name = e.getText().toString().trim(); store.save(p); view.invalidate(); } }).show();
                } else { p.pois.remove(q); store.save(p); view.invalidate(); }
            }
        }).show();
    }

    /** Seznam mistnosti a bodu (rychly vyber cile). */
    void listMenu(final Props.Prop p) {
        final List<Object> obj = new ArrayList<Object>();
        List<String> it = new ArrayList<String>();
        for (PropModel.Room r : p.model.rooms) {
            obj.add(r);
            it.add((r.storey >= 0 && r.storey < p.model.storeys.size() ? p.model.storeys.get(r.storey).name + " · " : "") + (r.number.length() > 0 ? r.number + " " : "") + r.name
                    + (r.area > 0 ? String.format(Locale.US, " · %.1f m²", r.area) : ""));
        }
        for (Props.Poi q : p.pois) { obj.add(q); it.add("● " + q.name + " (" + q.type + ")"); }
        new AlertDialog.Builder(this).setTitle("Místnosti a body").setItems(cz.maros.phonemodule.compat.Look.items(it.toArray(new String[0])), new DialogInterface.OnClickListener() {
            public void onClick(DialogInterface dd, int w) {
                Object o = obj.get(w);
                if (o instanceof PropModel.Room) {
                    PropModel.Room r = (PropModel.Room) o;
                    view.focusRoom(r);
                    if (view.simOn) view.simGoal(r.storey, r.cx, r.cy);
                } else {
                    Props.Poi q = (Props.Poi) o;
                    view.focus(q.storey, q.x, q.y);
                    if (view.simOn) view.simGoal(q.storey, q.x, q.y); else poiMenu(p, q);
                }
            }
        }).show();
    }

    static JSONObject j(String s) { try { return new JSONObject(s); } catch (Exception e) { return null; } }
}
