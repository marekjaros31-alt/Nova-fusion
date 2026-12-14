package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.RectF;
import android.view.MotionEvent;
import android.view.View;

/** Paka vykonu (svisla, drzi polohu): nahore = plny vykon. Hodnota se cte i nastavuje v SimView (A/T s ni hybe sam). */
public class ThrottleView extends View {
    private final SimView sim;
    private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final float d;

    public ThrottleView(Context c, SimView s) {
        super(c);
        sim = s;
        d = c.getResources().getDisplayMetrics().density;
    }

    @Override
    protected void onDraw(Canvas c) {
        float w = getWidth(), h = getHeight(), pad = 14 * d, v = sim.lever;
        p.setStyle(Paint.Style.FILL); p.setColor(0x66000000);
        c.drawRoundRect(new RectF(0, 0, w, h), 10 * d, 10 * d, p);
        p.setColor(0xFF263238); c.drawRect(w / 2 - 4 * d, pad, w / 2 + 4 * d, h - pad, p);
        p.setColor(sim.atOn ? 0xFF66BB6A : 0xFF4FC3F7);
        float y = h - pad - (h - 2 * pad) * v;
        c.drawRect(w / 2 - 4 * d, y, w / 2 + 4 * d, h - pad, p);
        c.drawRoundRect(new RectF(4 * d, y - 9 * d, w - 4 * d, y + 9 * d), 5 * d, 5 * d, p);
        p.setColor(0xFFFFFFFF); p.setTextSize(11 * d);
        String t = Math.round(v * 100) + "%";
        c.drawText(t, (w - p.measureText(t)) / 2, y + 4 * d, p);
        p.setTextSize(9 * d);
        c.drawText(sim.atOn ? "A/T" : "PLYN", 4 * d, 11 * d, p);
        if (getVisibility() == VISIBLE) postInvalidateDelayed(120);
    }

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        float h = getHeight(), pad = 14 * d;
        float v = 1 - (e.getY() - pad) / (h - 2 * pad);
        sim.leverMoved(Math.max(0, Math.min(1, v)));
        invalidate();
        return true;
    }
}
