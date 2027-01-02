package cz.maros.phonemodule.operator;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.view.MotionEvent;
import android.view.View;

/** Touch joystick: x = turn, y = forward, both -1..1. Springs back to 0 on release. */
public class JoystickView extends View {

    public interface Listener {
        void onMove(float x, float y, boolean active);
    }

    private final Paint ring = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint fill = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint knob = new Paint(Paint.ANTI_ALIAS_FLAG);
    private float x, y;
    private boolean active;
    /** Svislá osa po puštění zůstane (plyn FPV dronu, režim 2). */
    public boolean holdY;
    public void setY(float v) { y = v; invalidate(); }
    private Listener listener;

    public JoystickView(Context c) {
        super(c);
        float d = c.getResources().getDisplayMetrics().density;
        ring.setStyle(Paint.Style.STROKE);
        ring.setStrokeWidth(2 * d);
        ring.setColor(0x664FC3F7);
        fill.setColor(0x660B1015);
        knob.setColor(0x994FC3F7);
    }

    public void setListener(Listener l) { listener = l; }
    public float getX1() { return x; }
    public float getY1() { return y; }
    public boolean isActive() { return active; }

    @Override
    protected void onDraw(Canvas c) {
        float cx = getWidth() / 2f, cy = getHeight() / 2f, r = Math.min(cx, cy) - 4;
        c.drawCircle(cx, cy, r, fill);
        c.drawCircle(cx, cy, r, ring);
        for (int i = 0; i < 4; i++) {                             // šipky směrů místo kříže
            float a = r * 0.10f, e = r * 0.86f; c.save(); c.rotate(90 * i, cx, cy);
            c.drawLine(cx - a, cy - e + a, cx, cy - e, ring); c.drawLine(cx, cy - e, cx + a, cy - e + a, ring); c.restore();
        }
        knob.setColor(active ? 0xEE4FC3F7 : 0x994FC3F7);
        c.drawCircle(cx + x * r, cy - y * r, r * 0.3f, knob);
    }

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        float cx = getWidth() / 2f, cy = getHeight() / 2f, r = Math.min(cx, cy) - 4;
        switch (e.getAction() & MotionEvent.ACTION_MASK) {
            case MotionEvent.ACTION_DOWN:
            case MotionEvent.ACTION_MOVE:
                float nx = (e.getX() - cx) / r, ny = -(e.getY() - cy) / r;
                float m = (float) Math.sqrt(nx * nx + ny * ny);
                if (m > 1) { nx /= m; ny /= m; }
                x = nx; y = ny; active = true;
                break;
            case MotionEvent.ACTION_UP:
            case MotionEvent.ACTION_CANCEL:
                x = 0; if (!holdY) y = 0; active = false;
                break;
            default:
                return true;
        }
        invalidate();
        if (listener != null) listener.onMove(x, y, active);
        return true;
    }
}
