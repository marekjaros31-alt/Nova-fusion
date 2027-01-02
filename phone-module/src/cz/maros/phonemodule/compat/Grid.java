package cz.maros.phonemodule.compat;

import android.content.Context;
import android.view.View;
import android.view.ViewGroup;

/** Mřížka dlaždic: počet sloupců podle šířky displeje, všechny stejně velké. */
public class Grid extends ViewGroup {
    private final int minW, cellH, gap; private int cols = 1;
    public Grid(Context c, int minWidthDp, int heightDp, int gapDp) { super(c); float d = Look.dp(c); minW = (int) (minWidthDp * d); cellH = (int) (heightDp * d); gap = (int) (gapDp * d); }

    private int shown() { int n = 0; for (int i = 0; i < getChildCount(); i++) if (getChildAt(i).getVisibility() != GONE) n++; return n; }
    @Override protected void onMeasure(int w, int h) {
        int W = MeasureSpec.getSize(w), in = W - getPaddingLeft() - getPaddingRight(); cols = Math.max(1, (in + gap) / (minW + gap));
        int cw = (in - gap * (cols - 1)) / cols;
        for (int i = 0; i < getChildCount(); i++) getChildAt(i).measure(MeasureSpec.makeMeasureSpec(cw, MeasureSpec.EXACTLY), MeasureSpec.makeMeasureSpec(cellH, MeasureSpec.EXACTLY));
        int rows = (shown() + cols - 1) / cols;
        setMeasuredDimension(W, getPaddingTop() + getPaddingBottom() + Math.max(0, rows * (cellH + gap) - gap));
    }
    @Override protected void onLayout(boolean ch, int l, int t, int r, int b) {
        int k = 0;
        for (int i = 0; i < getChildCount(); i++) {
            View v = getChildAt(i); if (v.getVisibility() == GONE) continue;
            int x = getPaddingLeft() + k % cols * (v.getMeasuredWidth() + gap), y = getPaddingTop() + k / cols * (cellH + gap);
            v.layout(x, y, x + v.getMeasuredWidth(), y + cellH); k++;
        }
    }
}
