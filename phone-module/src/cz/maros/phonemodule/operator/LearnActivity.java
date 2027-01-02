package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.graphics.Color;
import android.os.Bundle;
import android.os.Handler;
import android.os.SystemClock;
import android.text.InputType;
import android.view.View;
import android.view.Window;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

/**
 * Panel učení a přehrávání ovladačů: 433 MHz OOK (mode "rf433") nebo IR (mode "ir"). Nauč tlačítko → pojmenuj a ulož → přehraj.
 * Pro VLASTNÍ zařízení uživatele (zásuvky, vrata, žaluzie, IR spotřebiče). Data z UDP 4220 (op "rf433"/"ir", a=learn/save/send/del).
 */
public class LearnActivity extends Activity implements RadioNet.Listener {
    private final Handler h = new Handler();
    private RadioNet net; private float d; private String ip, node, mode; private int slot; private boolean ir;
    private TextView head, lastTv; private LinearLayout list; private boolean learning;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(android.view.WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        d = getResources().getDisplayMetrics().density;
        ip = getIntent().getStringExtra("ip"); node = getIntent().getStringExtra("node"); slot = getIntent().getIntExtra("slot", 0);
        mode = getIntent().getStringExtra("mode"); if (mode == null) mode = "rf433"; ir = "ir".equals(mode);
        net = new RadioNet(h, this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL); root.setBackgroundColor(0xFF0B1015);
        LinearLayout bar = RadioNet.bar(this, (ir ? "IR transceiver" : "433 MHz ovladače") + " · slot " + (slot + 1));
        bar.addView(RadioNet.btn(this, "Zpět", 0xFF1565C0, new Runnable() { public void run() { finish(); } }), RadioNet.fixed(this, 62));
        root.addView(bar);
        head = RadioNet.tv(this, "Připojuji…", 0xFFB0BEC5, 12, false); head.setPadding((int) (10 * d), (int) (4 * d), (int) (10 * d), (int) (2 * d)); root.addView(head);
        LinearLayout learn = new LinearLayout(this); learn.setBackgroundColor(0xFF141C24); learn.setPadding((int) (8 * d), (int) (6 * d), (int) (8 * d), (int) (6 * d)); learn.setOrientation(LinearLayout.VERTICAL);
        lastTv = RadioNet.tv(this, ir ? "Stiskni tlačítko „Učit" + "“ a pak zamiř ovladačem na přijímač a zmáčkni tlačítko." : "Stiskni „Učit“ a pak zmáčkni tlačítko na ovladači poblíž přijímače.", 0xFFCFD8DC, 13, false);
        learn.addView(lastTv);
        LinearLayout r = new LinearLayout(this);
        r.addView(RadioNet.btn(this, "● Učit", 0xFFC62828, new Runnable() { public void run() { learning = true; net.send(ip, mode, a("learn")); Toast.makeText(LearnActivity.this, "Čekám na signál z ovladače…", Toast.LENGTH_SHORT).show(); } }), RadioNet.wl(this));
        r.addView(RadioNet.btn(this, "Uložit…", 0xFF2E7D32, new Runnable() { public void run() { saveDlg(); } }), RadioNet.wl(this));
        learn.addView(r, new LinearLayout.LayoutParams(-1, (int) (46 * d)));
        root.addView(learn);
        root.addView(RadioNet.tv(this, "  Uložené (klepni = přehrát):", 0xFF90A4AE, 12, true));
        ScrollView sv = new ScrollView(this); list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL); list.setPadding((int) (8 * d), 0, (int) (8 * d), (int) (8 * d)); sv.addView(list);
        root.addView(sv, new LinearLayout.LayoutParams(-1, 0, 1));
        setContentView(root);
    }
    private JSONObject a(String act) { JSONObject o = RadioNet.slot(slot); try { o.put("a", act); } catch (Exception ignored) { } return o; }
    @Override protected void onResume() { super.onResume(); net.start(); h.post(tick); }
    @Override protected void onPause() { super.onPause(); h.removeCallbacks(tick); net.stop(); }
    private final Runnable tick = new Runnable() { public void run() { net.send(ip, mode, RadioNet.slot(slot)); h.postDelayed(this, 800); } };

    private JSONObject lastMsg;
    @Override public void onMsg(String from, JSONObject o) {
        if (!mode.equals(o.optString("maros")) || o.optInt("slot", -1) != slot) return;
        lastMsg = o;
        if (o.has("err")) { head.setText(o.optString("err")); return; }
        head.setText(String.format("přijato %d · odesláno %d%s · uložených %d", o.optInt("rx"), o.optInt("tx"), ir ? " · " + o.optInt("khz") + " kHz" : "", o.optJSONArray("saved") != null ? o.optJSONArray("saved").length() : 0));
        boolean cap = o.optBoolean("captured"); String last = o.optString("last");
        if (cap && last.length() > 0) { lastTv.setText("Načteno: " + last + "  — teď to pojmenuj a ulož."); lastTv.setTextColor(0xFFA5D6A7); if (learning) { learning = false; } }
        else if (!learning) lastTv.setTextColor(0xFFCFD8DC);
        JSONArray sv = o.optJSONArray("saved"); list.removeAllViews();
        if (sv != null) for (int i = 0; i < sv.length(); i++) {
            final int idx = i; JSONObject e = sv.optJSONObject(i); if (e == null) continue;
            LinearLayout row = new LinearLayout(this); cz.maros.phonemodule.compat.Look.card(row); row.setGravity(android.view.Gravity.CENTER_VERTICAL);
            LinearLayout txt = new LinearLayout(this); txt.setOrientation(LinearLayout.VERTICAL); txt.setPadding((int) (8 * d), (int) (6 * d), (int) (6 * d), (int) (6 * d));
            txt.addView(RadioNet.tv(this, e.optString("n"), 0xFFECEFF1, 15, true));
            txt.addView(RadioNet.tv(this, e.optString("c"), 0xFF90A4AE, 11, false));
            txt.setOnClickListener(new View.OnClickListener() { public void onClick(View v) { net.send(ip, mode, send(idx)); Toast.makeText(LearnActivity.this, "Přehrávám „" + e.optString("n") + "“", Toast.LENGTH_SHORT).show(); } });
            row.addView(txt, new LinearLayout.LayoutParams(0, -2, 1));
            row.addView(RadioNet.btn(this, "Přehrát", 0xFF00838F, new Runnable() { public void run() { net.send(ip, mode, send(idx)); } }), RadioNet.fixed(this, 78));
            row.addView(RadioNet.btn(this, "✕", 0xFF8E2424, new Runnable() { public void run() { net.send(ip, mode, del(idx)); } }), RadioNet.fixed(this, 44));
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2); lp.topMargin = (int) (4 * d); list.addView(row, lp);
        }
    }
    private JSONObject send(int i) { JSONObject o = a("send"); try { o.put("idx", i); } catch (Exception ignored) { } return o; }
    private JSONObject del(int i) { JSONObject o = a("del"); try { o.put("idx", i); } catch (Exception ignored) { } return o; }

    private void saveDlg() {
        if (lastMsg == null || !lastMsg.optBoolean("captured")) { Toast.makeText(this, "Nejdřív nauč signál tlačítkem „Učit“", Toast.LENGTH_SHORT).show(); return; }
        final EditText e = new EditText(this); e.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_FLAG_CAP_SENTENCES); e.setHint(ir ? "např. TV zapnout" : "např. zásuvka obývák");
        new AlertDialog.Builder(this).setTitle("Uložit: " + lastMsg.optString("last")).setView(cz.maros.phonemodule.compat.Look.pad(e)).setPositiveButton("Uložit", new DialogInterface.OnClickListener() { public void onClick(DialogInterface di, int w) {
            try { JSONObject o = a("save"); o.put("name", e.getText().toString().trim()); net.send(ip, mode, o); } catch (Exception ignored) { }
        } }).setNegativeButton("Zrušit", null).show();
    }
}
