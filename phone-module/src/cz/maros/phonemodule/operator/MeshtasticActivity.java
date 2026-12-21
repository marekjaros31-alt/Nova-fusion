package cz.maros.phonemodule.operator;

import android.annotation.TargetApi;
import android.app.Activity;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothManager;
import android.content.Context;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.view.Gravity;
import android.view.View;
import android.view.Window;
import android.widget.EditText;
import android.widget.HorizontalScrollView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Přímý Meshtastic BLE klient v aplikaci – připojení k DIY klientům (nRF52 / ESP32) přes Bluetooth bez base station.
 * Umí dvě spojení současně. Zobrazuje stav spojení, zprávy (příchozí i odeslané), seznam uzlů (jméno, signál, skoky,
 * poloha, naposledy) a kanály. Odesílání textu do kanálu (broadcast) nebo přímo vybranému uzlu přes aktivní spojení.
 * Vyžaduje API 18+ (BLE central); na starších systémech se panel nespustí a jen to oznámí.
 */
@TargetApi(18)
public class MeshtasticActivity extends Activity implements MeshtasticBle.Listener {
    private final Handler h = new Handler();
    private float d;
    private BluetoothAdapter ad;
    private SharedPreferences prefs;

    private LinearLayout connRow, list; private TextView head, targetTv; private EditText input; private ScrollView sv;
    private int view = 0; // 0=zprávy 1=uzly 2=kanály
    private boolean scanning;

    private final LinkedHashMap<String, MeshtasticBle> conns = new LinkedHashMap<String, MeshtasticBle>();
    private final LinkedHashMap<String, String> connState = new LinkedHashMap<String, String>();
    private String activeAddr = "";
    private long toNode = MeshProto.BCAST; private int toCh = 0;

    private final TreeMap<Long, MeshProto.Node> nodes = new TreeMap<Long, MeshProto.Node>();
    private final TreeMap<Integer, MeshProto.Chan> channels = new TreeMap<Integer, MeshProto.Chan>();
    private final List<Msg> msgs = new ArrayList<Msg>();
    private final Map<String, BluetoothDevice> found = new LinkedHashMap<String, BluetoothDevice>();
    private long myNum = 0;

    static final class Msg { long from; int ch; String text; long at; boolean out; }

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        d = getResources().getDisplayMetrics().density;
        prefs = getSharedPreferences("maros", MODE_PRIVATE);

        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);

        if (Build.VERSION.SDK_INT < 18) {
            TextView t = RadioNet.tv(this, "Přímé Bluetooth spojení vyžaduje Android 4.3 (API 18) nebo novější.", 0xFFFFCDD2, 15, false);
            t.setPadding((int) (12 * d), (int) (24 * d), (int) (12 * d), 0); root.addView(t); setContentView(root); return;
        }
        if (Build.VERSION.SDK_INT >= 18) {
            BluetoothManager bm = (BluetoothManager) getSystemService(Context.BLUETOOTH_SERVICE);
            if (bm != null) ad = bm.getAdapter();
        }
        if (ad == null) ad = BluetoothAdapter.getDefaultAdapter();
        reqPerms();

        LinearLayout bar = RadioNet.bar(this, "Meshtastic (BLE)");
        bar.addView(RadioNet.btn(this, "Hledat", 0xFF2E7D32, new Runnable() { public void run() { pickDevice(); } }), RadioNet.fixed(this, 72));
        bar.addView(RadioNet.btn(this, "Zprávy", 0xFF37474F, new Runnable() { public void run() { view = 0; render(); } }), RadioNet.fixed(this, 66));
        bar.addView(RadioNet.btn(this, "Uzly", 0xFF37474F, new Runnable() { public void run() { view = 1; render(); } }), RadioNet.fixed(this, 56));
        bar.addView(RadioNet.btn(this, "Kanály", 0xFF37474F, new Runnable() { public void run() { view = 2; render(); } }), RadioNet.fixed(this, 66));
        root.addView(bar);

        connRow = new LinearLayout(this); connRow.setOrientation(LinearLayout.HORIZONTAL); connRow.setPadding((int) (4 * d), (int) (4 * d), (int) (4 * d), 0);
        HorizontalScrollView hs = new HorizontalScrollView(this); hs.addView(connRow); root.addView(hs);

        head = RadioNet.tv(this, "", 0xFF90A4AE, 12, false); head.setPadding((int) (8 * d), (int) (4 * d), 0, (int) (2 * d)); root.addView(head);

        sv = new ScrollView(this); list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL); list.setPadding((int) (8 * d), 0, (int) (8 * d), (int) (8 * d));
        sv.addView(list); root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));

        LinearLayout send = new LinearLayout(this); send.setOrientation(LinearLayout.HORIZONTAL); send.setPadding((int) (6 * d), (int) (4 * d), (int) (6 * d), (int) (6 * d)); send.setBackgroundColor(0xFF1B242C);
        targetTv = RadioNet.btn(this, "Kanál 0", 0xFF455A64, new Runnable() { public void run() { toNode = MeshProto.BCAST; render(); Toast.makeText(MeshtasticActivity.this, "Cíl: kanál " + toCh, Toast.LENGTH_SHORT).show(); } });
        send.addView(targetTv, RadioNet.fixed(this, 96));
        input = new EditText(this); input.setHint("Zpráva…"); input.setTextColor(Color.WHITE); input.setHintTextColor(0xFF607D8B); input.setSingleLine(true);
        send.addView(input, new LinearLayout.LayoutParams(0, -2, 1));
        send.addView(RadioNet.btn(this, "Odeslat", 0xFF1565C0, new Runnable() { public void run() { doSend(); } }), RadioNet.fixed(this, 80));
        root.addView(send);

        setContentView(root);
        render();
    }

    @Override protected void onDestroy() {
        super.onDestroy();
        if (scanning && ad != null) try { ad.stopLeScan(leScan); } catch (Exception ignored) { }
        for (MeshtasticBle c : conns.values()) c.close();
        conns.clear();
    }

    private void reqPerms() {
        if (Build.VERSION.SDK_INT < 23) return;
        List<String> p = new ArrayList<String>();
        if (Build.VERSION.SDK_INT >= 31) {
            add(p, "android.permission.BLUETOOTH_SCAN"); add(p, "android.permission.BLUETOOTH_CONNECT");
        } else {
            add(p, "android.permission.ACCESS_FINE_LOCATION");
        }
        if (!p.isEmpty()) try { requestPermissions(p.toArray(new String[0]), 71); } catch (Exception ignored) { }
    }
    @TargetApi(23) private void add(List<String> p, String perm) {
        try { if (checkSelfPermission(perm) != android.content.pm.PackageManager.PERMISSION_GRANTED) p.add(perm); } catch (Exception ignored) { }
    }

    // ---- výběr a připojení zařízení -----------------------------------------

    private final BluetoothAdapter.LeScanCallback leScan = new BluetoothAdapter.LeScanCallback() {
        public void onLeScan(final BluetoothDevice dev, int rssi, byte[] rec) {
            h.post(new Runnable() { public void run() { if (dev != null && dev.getAddress() != null) { found.put(dev.getAddress(), dev); } } });
        }
    };

    private void pickDevice() {
        if (ad == null || !ad.isEnabled()) { Toast.makeText(this, "Zapni Bluetooth", Toast.LENGTH_LONG).show(); return; }
        found.clear();
        try { for (BluetoothDevice dv : ad.getBondedDevices()) found.put(dv.getAddress(), dv); } catch (Exception ignored) { }
        // krátký LE sken, pak nabídni
        if (!scanning) { scanning = true; try { ad.startLeScan(leScan); } catch (Exception ignored) { } }
        Toast.makeText(this, "Hledám…", Toast.LENGTH_SHORT).show();
        h.postDelayed(new Runnable() { public void run() {
            if (scanning) { scanning = false; try { ad.stopLeScan(leScan); } catch (Exception ignored) { } }
            showDeviceDialog();
        } }, 4000);
    }

    private void showDeviceDialog() {
        final List<BluetoothDevice> devs = new ArrayList<BluetoothDevice>(found.values());
        if (devs.isEmpty()) { Toast.makeText(this, "Nic nenalezeno – zařízení musí být spárované nebo viditelné", Toast.LENGTH_LONG).show(); return; }
        String[] names = new String[devs.size()];
        for (int i = 0; i < devs.size(); i++) {
            BluetoothDevice dv = devs.get(i); String nm = null; try { nm = dv.getName(); } catch (Exception ignored) { }
            names[i] = (nm == null ? "?" : nm) + "  " + dv.getAddress() + (conns.containsKey(dv.getAddress()) ? "  ✓" : "");
        }
        new android.app.AlertDialog.Builder(this).setTitle("Vyber klienta (lze 2)").setItems(names, new android.content.DialogInterface.OnClickListener() {
            public void onClick(android.content.DialogInterface di, int which) { connect(devs.get(which)); }
        }).setNegativeButton("Zavřít", null).show();
    }

    private void connect(BluetoothDevice dev) {
        String a = dev.getAddress();
        if (conns.containsKey(a)) { conns.remove(a).close(); connState.remove(a); render(); return; }
        if (conns.size() >= 2) { Toast.makeText(this, "Už jsou připojeni 2 klienti", Toast.LENGTH_LONG).show(); return; }
        String nm = null; try { nm = dev.getName(); } catch (Exception ignored) { } if (nm == null) nm = a;
        MeshtasticBle c = new MeshtasticBle(this, h, dev, nm, this);
        conns.put(a, c); if (activeAddr.isEmpty()) activeAddr = a;
        render();
    }

    // ---- MeshtasticBle.Listener (na UI vlákně) -------------------------------

    public void onState(String msg, boolean connected) {
        connState.clear();
        for (Map.Entry<String, MeshtasticBle> e : conns.entrySet()) connState.put(e.getKey(), e.getValue().ready() ? "● " + e.getValue().label() : "○ " + e.getValue().label());
        head.setText(msg);
        render();
    }
    public void onMyNode(long num) { myNum = num; }
    public void onNode(MeshProto.Node n) { if (n != null) { MeshProto.Node old = nodes.get(n.num); if (old != null && !n.hasPos && old.hasPos) n.pos = old.pos; nodes.put(n.num, n); if (view == 1) render(); } }
    public void onChannel(MeshProto.Chan c) { if (c != null) { channels.put(c.index, c); if (view == 2) render(); } }
    public void onText(long from, int channel, String text, long rxTime, int rssi) {
        Msg m = new Msg(); m.from = from; m.ch = channel; m.text = text; m.at = rxTime > 0 ? rxTime * 1000L : System.currentTimeMillis(); m.out = false;
        msgs.add(m); if (view == 0) render();
    }
    public void onConfigComplete() { head.setText("Konfigurace načtena · uzlů: " + nodes.size()); }

    // ---- odeslání ------------------------------------------------------------

    private void doSend() {
        String t = input.getText().toString().trim(); if (t.length() == 0) return;
        MeshtasticBle c = conns.get(activeAddr); if (c == null) { for (MeshtasticBle x : conns.values()) if (x.ready()) { c = x; break; } }
        if (c == null || !c.ready()) { Toast.makeText(this, "Žádný připojený klient", Toast.LENGTH_SHORT).show(); return; }
        c.sendText(toNode, toCh, t);
        Msg m = new Msg(); m.from = myNum; m.ch = toCh; m.text = t; m.at = System.currentTimeMillis(); m.out = true; msgs.add(m);
        input.setText(""); render();
    }

    // ---- vykreslení ----------------------------------------------------------

    private final SimpleDateFormat tf = new SimpleDateFormat("HH:mm", Locale.US);

    private void render() {
        // lišta spojení
        connRow.removeAllViews();
        if (conns.isEmpty()) connRow.addView(RadioNet.tv(this, "  Nepřipojeno – stiskni Hledat", 0xFF607D8B, 12, false));
        for (Map.Entry<String, MeshtasticBle> e : conns.entrySet()) {
            final String a = e.getKey(); MeshtasticBle c = e.getValue();
            String s = connState.get(a); if (s == null) s = (c.ready() ? "● " : "○ ") + c.label();
            int bg = a.equals(activeAddr) ? 0xFF1565C0 : (c.ready() ? 0xFF2E7D32 : 0xFF455A64);
            connRow.addView(RadioNet.btn(this, s, bg, new Runnable() { public void run() { activeAddr = a; render(); } }), RadioNet.fixed(this, 150));
            connRow.addView(RadioNet.btn(this, "✕", 0xFF7F1D1D, new Runnable() { public void run() { MeshtasticBle x = conns.remove(a); if (x != null) x.close(); connState.remove(a); if (a.equals(activeAddr)) activeAddr = conns.isEmpty() ? "" : conns.keySet().iterator().next(); render(); } }), RadioNet.fixed(this, 34));
        }
        targetTv.setText(toNode == MeshProto.BCAST ? ("Kanál " + toCh) : ("→ " + nodeName(toNode)));

        list.removeAllViews();
        if (view == 1) {
            list.addView(RadioNet.tv(this, "Uzly (" + nodes.size() + ") — ťukni pro přímou zprávu", 0xFF90A4AE, 12, true));
            for (MeshProto.Node n : nodes.values()) {
                final long num = n.num;
                String nm = n.hasUser && n.user.longName.length() > 0 ? n.user.longName : MeshProto.nodeId(n.num);
                StringBuilder sb = new StringBuilder(nm);
                if (n.hasUser && n.user.shortName.length() > 0) sb.append(" [").append(n.user.shortName).append("]");
                if (n.snr != 0) sb.append("  SNR ").append(String.format(Locale.US, "%.1f", n.snr));
                if (n.hops >= 0) sb.append("  ").append(n.hops).append(" skoků");
                if (n.hasPos && n.pos.valid) sb.append("  ").append(String.format(Locale.US, "%.5f,%.5f", n.pos.latI / 1e7, n.pos.lonI / 1e7));
                if (n.lastHeard > 0) sb.append("  ").append(RadioNet.age((System.currentTimeMillis() / 1000) - n.lastHeard));
                TextView t = RadioNet.tv(this, sb.toString(), num == myNum ? 0xFF80CBC4 : 0xFFCFD8DC, 13, false);
                t.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { toNode = num; render(); Toast.makeText(MeshtasticActivity.this, "Cíl: " + nodeName(num), Toast.LENGTH_SHORT).show(); } });
                list.addView(t);
            }
        } else if (view == 2) {
            list.addView(RadioNet.tv(this, "Kanály (" + channels.size() + ") — ťukni pro volbu cíle", 0xFF90A4AE, 12, true));
            for (final MeshProto.Chan c : channels.values()) {
                TextView t = RadioNet.tv(this, c.index + ": " + (c.name.length() > 0 ? c.name : "(bez názvu)"), toCh == c.index ? 0xFF80CBC4 : 0xFFCFD8DC, 14, false);
                t.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { toCh = c.index; toNode = MeshProto.BCAST; render(); } });
                list.addView(t);
            }
        } else {
            list.addView(RadioNet.tv(this, "Zprávy", 0xFF90A4AE, 12, true));
            int from = Math.max(0, msgs.size() - 200);
            for (int i = from; i < msgs.size(); i++) {
                Msg m = msgs.get(i);
                String who = m.out ? "já" : nodeName(m.from);
                TextView t = RadioNet.tv(this, tf.format(new Date(m.at)) + "  " + who + " [k" + m.ch + "]:  " + m.text, m.out ? 0xFF90CAF9 : 0xFFE0E0E0, 14, false);
                list.addView(t);
            }
            h.post(new Runnable() { public void run() { sv.fullScroll(View.FOCUS_DOWN); } });
        }
    }

    private String nodeName(long num) {
        if (num == MeshProto.BCAST) return "vše";
        MeshProto.Node n = nodes.get(num);
        if (n != null && n.hasUser && n.user.longName.length() > 0) return n.user.longName;
        return MeshProto.nodeId(num);
    }
}
