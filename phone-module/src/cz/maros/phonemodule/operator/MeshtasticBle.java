package cz.maros.phonemodule.operator;

import android.annotation.TargetApi;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothGatt;
import android.bluetooth.BluetoothGattCallback;
import android.bluetooth.BluetoothGattCharacteristic;
import android.bluetooth.BluetoothGattDescriptor;
import android.bluetooth.BluetoothGattService;
import android.bluetooth.BluetoothProfile;
import android.content.Context;
import android.os.Build;
import android.os.Handler;
import android.os.Looper;

import java.util.ArrayDeque;
import java.util.UUID;

/**
 * Přímý Meshtastic BLE klient (GATT central) – připojí se k DIY klientovi přes Bluetooth a mluví s ním
 * přes klientské API (bez prostředníka base station). Zařízení samo šifruje kanál, takže decoded.payload
 * dostáváme v čitelné podobě – není třeba AES/PKI v telefonu.
 *
 * Tok: connect → MTU 512 → discover → zápis ToRadio{want_config_id} → čtení FromRadio dokud není prázdné
 * → zapnout notifikaci FromNum → při notifikaci znovu vyčíst FromRadio. GATT operace jsou serializované frontou.
 *
 * Vyžaduje API 18+ (BLE central). Třída se nenačítá na starších systémech – vstup hlídá {@link MeshtasticActivity}.
 */
@TargetApi(18)
public final class MeshtasticBle {
    public static final UUID SVC   = UUID.fromString("6ba1b218-15a8-461f-9fa8-5dcae273eafd");
    public static final UUID C_FROM = UUID.fromString("2c55e69e-4993-11ed-b878-0242ac120002"); // FromRadio (read)
    public static final UUID C_TO   = UUID.fromString("f75c76d2-129e-4dad-a1dd-7866124401e7"); // ToRadio (write)
    public static final UUID C_NUM  = UUID.fromString("ed9da18c-a800-4f66-a670-aa7547e34453"); // FromNum (notify)
    public static final UUID CCCD   = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb");

    public interface Listener {
        void onState(String msg, boolean connected);
        void onMyNode(long num);
        void onNode(MeshProto.Node n);
        void onChannel(MeshProto.Chan c);
        void onText(long from, int channel, String text, long rxTime, int rssi);
        void onConfigComplete();
    }

    private final Context ctx; private final Handler ui; private final Listener lsn;
    private final String addr; private final String label;
    private BluetoothGatt gatt;
    private BluetoothGattCharacteristic cFrom, cTo, cNum;
    private final ArrayDeque<Runnable> q = new ArrayDeque<Runnable>();
    private boolean busy, closed, ready;
    private int configId;

    public MeshtasticBle(Context ctx, Handler ui, BluetoothDevice dev, String label, Listener lsn) {
        this.ctx = ctx.getApplicationContext(); this.ui = ui; this.lsn = lsn;
        this.addr = dev.getAddress(); this.label = label;
        state("Připojuji…", false);
        BluetoothGatt g;
        if (Build.VERSION.SDK_INT >= 23) g = dev.connectGatt(this.ctx, false, cb, BluetoothDevice.TRANSPORT_LE);
        else g = dev.connectGatt(this.ctx, false, cb);
        gatt = g;
    }

    public String address() { return addr; }
    public String label() { return label; }
    public boolean ready() { return ready; }

    public void close() {
        closed = true; ready = false;
        final BluetoothGatt g = gatt; gatt = null;
        if (g != null) { try { g.disconnect(); } catch (Exception ignored) { } try { g.close(); } catch (Exception ignored) { } }
    }

    /** Odeslat textovou zprávu (kanál, nebo konkrétní uzel když to != BCAST). */
    public void sendText(long to, int channel, String text) {
        if (!ready) { state("Nepřipojeno", false); return; }
        final byte[] pkt = MeshProto.textPacket(to, channel, text, (int) (System.currentTimeMillis() & 0x7FFFFFFF), to != MeshProto.BCAST);
        enqueueWrite(pkt);
    }

    public void requestConfig() { if (ready) startConfig(); }

    // ---- fronta GATT operací -------------------------------------------------

    private void enqueueWrite(final byte[] data) {
        enqueue(new Runnable() { public void run() {
            BluetoothGatt g = gatt; if (g == null || cTo == null) { opDone(); return; }
            cTo.setValue(data);
            cTo.setWriteType(BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT);
            if (!g.writeCharacteristic(cTo)) opDone();
        } });
    }

    private void enqueueReadFrom() {
        enqueue(new Runnable() { public void run() {
            BluetoothGatt g = gatt; if (g == null || cFrom == null) { opDone(); return; }
            if (!g.readCharacteristic(cFrom)) opDone();
        } });
    }

    private void enqueue(Runnable r) { synchronized (q) { q.add(r); } pump(); }

    private void pump() {
        Runnable r = null;
        synchronized (q) { if (!busy && !closed && !q.isEmpty()) { busy = true; r = q.poll(); } }
        if (r != null) r.run();
    }

    private void opDone() { synchronized (q) { busy = false; } pump(); }

    // ---- posloupnost konfigurace --------------------------------------------

    private void startConfig() {
        configId = (int) (System.nanoTime() & 0x7FFFFFFF); if (configId == 0) configId = 1;
        enqueueWrite(MeshProto.wantConfig(configId));
        enqueueReadFrom();
    }

    private void enableNotify() {
        enqueue(new Runnable() { public void run() {
            BluetoothGatt g = gatt; if (g == null || cNum == null) { opDone(); return; }
            g.setCharacteristicNotification(cNum, true);
            BluetoothGattDescriptor d = cNum.getDescriptor(CCCD);
            if (d == null) { opDone(); return; }
            d.setValue(BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE);
            if (!g.writeDescriptor(d)) opDone();
        } });
    }

    // ---- GATT callback -------------------------------------------------------

    private final BluetoothGattCallback cb = new BluetoothGattCallback() {
        @Override public void onConnectionStateChange(BluetoothGatt g, int status, int newState) {
            if (newState == BluetoothProfile.STATE_CONNECTED) {
                state("Zjišťuji služby…", false);
                boolean mtu = false;
                if (Build.VERSION.SDK_INT >= 21) { try { mtu = g.requestMtu(512); } catch (Exception ignored) { } }
                if (!mtu) g.discoverServices();
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                ready = false;
                state(closed ? "Odpojeno" : "Spojení ztraceno", false);
                synchronized (q) { q.clear(); busy = false; }
            }
        }

        @Override public void onMtuChanged(BluetoothGatt g, int mtu, int status) { g.discoverServices(); }

        @Override public void onServicesDiscovered(BluetoothGatt g, int status) {
            BluetoothGattService s = g.getService(SVC);
            if (s == null) { state("Meshtastic služba nenalezena", false); return; }
            cFrom = s.getCharacteristic(C_FROM); cTo = s.getCharacteristic(C_TO); cNum = s.getCharacteristic(C_NUM);
            if (cFrom == null || cTo == null || cNum == null) { state("Chybí charakteristiky", false); return; }
            ready = true; state("Připojeno · " + label, true);
            enableNotify();
            startConfig();
        }

        @Override public void onCharacteristicWrite(BluetoothGatt g, BluetoothGattCharacteristic c, int status) { opDone(); }

        @Override public void onDescriptorWrite(BluetoothGatt g, BluetoothGattDescriptor d, int status) { opDone(); }

        @Override public void onCharacteristicRead(BluetoothGatt g, BluetoothGattCharacteristic c, int status) {
            byte[] v = c.getValue();
            if (status == BluetoothGatt.GATT_SUCCESS && v != null && v.length > 0) {
                handleFromRadio(v);
                enqueueReadFrom(); // čti dál, dokud není prázdné
            }
            opDone();
        }

        @Override public void onCharacteristicChanged(BluetoothGatt g, BluetoothGattCharacteristic c) {
            // FromNum notifikace → na rádiu čeká nový paket, vyčti FromRadio
            enqueueReadFrom();
        }
    };

    private void handleFromRadio(byte[] v) {
        final MeshProto.FromRadio fr;
        try { fr = MeshProto.parseFromRadio(v); } catch (Exception e) { return; }
        if (fr == null) return;
        if (fr.myNum >= 0) post(new Runnable() { public void run() { lsn.onMyNode(fr.myNum); } });
        if (fr.nodeInfo != null) post(new Runnable() { public void run() { lsn.onNode(fr.nodeInfo); } });
        if (fr.channel != null) post(new Runnable() { public void run() { lsn.onChannel(fr.channel); } });
        if (fr.configCompleteId != 0 && fr.configCompleteId == configId) post(new Runnable() { public void run() { lsn.onConfigComplete(); } });
        final MeshProto.Packet p = fr.packet;
        if (p != null && p.hasData && p.data != null && p.portnum == MeshProto.PORT_TEXT && p.data.payload != null) {
            final String txt; String t; try { t = new String(p.data.payload, "UTF-8"); } catch (Exception e) { t = ""; } txt = t;
            post(new Runnable() { public void run() { lsn.onText(p.from, p.channel, txt, p.rxTime, p.rxRssi); } });
        } else if (p != null && p.hasData && p.data != null && p.portnum == MeshProto.PORT_NODEINFO && p.data.payload != null) {
            // NodeInfo přenášený v paketu (User) – doplň uzel
            try {
                final MeshProto.User u = MeshProto.parseUser(p.data.payload, 0, p.data.payload.length);
                final MeshProto.Node n = new MeshProto.Node(); n.num = p.from; n.user = u; n.hasUser = true;
                post(new Runnable() { public void run() { lsn.onNode(n); } });
            } catch (Exception ignored) { }
        }
    }

    private void state(final String m, final boolean c) { post(new Runnable() { public void run() { lsn.onState(m, c); } }); }

    private void post(Runnable r) { if (ui != null) ui.post(r); else new Handler(Looper.getMainLooper()).post(r); }
}
