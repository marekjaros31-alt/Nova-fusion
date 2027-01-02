package cz.maros.phonemodule.compat;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.text.TextUtils;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

/**
 * Horní lišta panelu: vlevo šipka zpět, nadpis, vpravo akce. Panely do ní přidávají tlačítka jako do obyčejného LinearLayout;
 * tlačítko „Zpět“ se samo změní na šipku vlevo a akce, které se na úzký displej nevejdou, se zalomí do další řady.
 */
public class Bar extends LinearLayout {
    private View back; private TextView title; private final float d; private final Paint line = new Paint(), arrow = new Paint(Paint.ANTI_ALIAS_FLAG);

    public Bar(Context c) {
        super(c);
        d = Look.dp(c); super.setBackgroundColor(Look.BAR); line.setColor(Look.LINE); setWillNotDraw(false);
    }
    @Override public void setBackgroundColor(int c) { }           // barvu lišty určuje Look

    public TextView title(String s) {
        TextView t = new TextView(getContext()); t.setText(s); t.setTextColor(Look.TEXT); t.setTextSize(17); addView(t); return t;
    }

    @Override public void addView(View v, int index, ViewGroup.LayoutParams p) {
        if (v instanceof Button) {
            CharSequence s = ((Button) v).getText();
            if (back == null && s != null && s.toString().equals("Zpět")) {
                back = v; Button b = (Button) v; b.setText(""); b.setContentDescription("Zpět");
                b.setBackgroundDrawable(Look.press(getContext(), 0, 0, 22, 0, 0));
                b.setCompoundDrawables(null, null, null, null);
            }
        } else if (title == null && v instanceof TextView) {
            title = (TextView) v; title.setTypeface(Look.medium()); title.setTextSize(17); title.setTextColor(Look.TEXT);
            title.setMaxLines(2); title.setEllipsize(TextUtils.TruncateAt.END); title.setGravity(Gravity.CENTER_VERTICAL);
        }
        super.addView(v, index, p);
    }

    private int H() { return (int) (52 * d); }
    private int P() { return (int) (6 * d); }

    /** place = false jen měří. Vrací výšku. */
    private int flow(int W, boolean place) {
        int P = P(), x = P, rh = H(), bh = (int) (42 * d), y = 0, n = getChildCount();
        if (back != null && back.getVisibility() != GONE) {
            int s = (int) (44 * d); if (!place) back.measure(MeasureSpec.makeMeasureSpec(s, MeasureSpec.EXACTLY), MeasureSpec.makeMeasureSpec(s, MeasureSpec.EXACTLY));
            else back.layout(x, (rh - s) / 2, x + s, (rh + s) / 2);
            x += s;
        }
        int sum = 0, cnt = 0;
        for (int i = 0; i < n; i++) {
            View v = getChildAt(i); if (v == back || v == title || v.getVisibility() == GONE) continue;
            if (!place) v.measure(MeasureSpec.makeMeasureSpec(W - 2 * P, MeasureSpec.AT_MOST), MeasureSpec.makeMeasureSpec(bh, MeasureSpec.EXACTLY));
            sum += v.getMeasuredWidth(); cnt++;
        }
        boolean one; int right = W - P;
        if (title != null && title.getVisibility() != GONE) {
            int tx = x + (back == null ? P : (int) (2 * d)), room = right - tx;
            float want = android.text.Layout.getDesiredWidth(title.getText(), title.getPaint()) + 4 * d;
            one = Math.min(want, room * 0.62f) + sum + P <= room;
            int tw = one ? room - sum - P : room;
            if (!place) title.measure(MeasureSpec.makeMeasureSpec(tw, MeasureSpec.EXACTLY), MeasureSpec.makeMeasureSpec(rh, MeasureSpec.EXACTLY));
            else title.layout(tx, 0, tx + tw, rh);
            x = one ? tx + tw + P : P;
        } else one = x + sum <= right;
        if (cnt == 0) return rh + 1;
        if (one) {
            for (int i = 0; i < n; i++) {
                View v = getChildAt(i); if (v == back || v == title || v.getVisibility() == GONE) continue;
                int w = v.getMeasuredWidth(); if (place) v.layout(x, (rh - bh) / 2, x + w, (rh + bh) / 2); x += w;
            }
            return rh + 1;
        }
        // víc řad: každá se roztáhne přes celou šířku
        if (title != null) { y = rh - (int) (3 * d); x = P; } else y = (rh - bh) / 2;
        int i = 0;
        while (i < n) {
            int j = i, w = 0, k = 0, x0 = x;
            for (; j < n; j++) {
                View v = getChildAt(j); if (v == back || v == title || v.getVisibility() == GONE) continue;
                if (k > 0 && x0 + w + v.getMeasuredWidth() > right) break;
                w += v.getMeasuredWidth(); k++;
            }
            if (k == 0) break;
            float extra = Math.max(0, right - x0 - w) / (float) k, fx = x0;
            for (int q = i; q < j; q++) {
                View v = getChildAt(q); if (v == back || v == title || v.getVisibility() == GONE) continue;
                float vw = v.getMeasuredWidth() + extra;
                if (place) {
                    int l = Math.round(fx), r = Math.round(fx + vw);
                    v.measure(MeasureSpec.makeMeasureSpec(r - l, MeasureSpec.EXACTLY), MeasureSpec.makeMeasureSpec(bh, MeasureSpec.EXACTLY));
                    v.layout(l, y, r, y + bh);
                }
                fx += vw;
            }
            y += bh; x = P; i = j;
        }
        return y + (int) (5 * d);
    }

    private int lastW;
    @Override protected void onMeasure(int w, int h) {
        int W = MeasureSpec.getSize(w);
        if (MeasureSpec.getMode(w) == MeasureSpec.UNSPECIFIED) W = 100000;
        lastW = W; int ht = flow(W, false);
        if (W == 100000) { W = 2 * P(); for (int i = 0; i < getChildCount(); i++) if (getChildAt(i).getVisibility() != GONE) W += getChildAt(i).getMeasuredWidth(); }
        setMeasuredDimension(W, ht);
    }
    @Override protected void onLayout(boolean ch, int l, int t, int r, int b) { if (lastW == 100000 || lastW != r - l) flow(r - l, false); flow(r - l, true); }

    @Override protected void dispatchDraw(Canvas c) {
        super.dispatchDraw(c);
        c.drawRect(0, getHeight() - Math.max(1, d), getWidth(), getHeight(), line);
        if (back != null) {                                       // šipka zpět
            Paint p = arrow; p.setColor(Look.TEXT); p.setStrokeWidth(2 * d); p.setStrokeCap(Paint.Cap.ROUND);
            float x = back.getLeft() + back.getWidth() / 2f, y = back.getTop() + back.getHeight() / 2f, a = 7 * d;
            c.drawLine(x - a, y, x + a, y, p); c.drawLine(x - a, y, x - 1 * d, y - 6 * d, p); c.drawLine(x - a, y, x - 1 * d, y + 6 * d, p);
        }
    }
}
