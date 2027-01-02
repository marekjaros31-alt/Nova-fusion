package cz.maros.phonemodule.compat;

import android.content.Context;
import android.graphics.drawable.Drawable;
import android.os.Build;
import android.text.Layout;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;

/**
 * Tlačítko aplikace. setBackgroundColor() neudělá plochý obdélník, ale zaoblené tlačítko v odstínu ze společné palety (Look.tone).
 * Popisek, který se do úzkého tlačítka nevejde, se zmenší (nikdy se neláme uprostřed slova).
 */
public class Btn extends Button {
    private int color = 1; private float sp = 13; private boolean sizing;
    private final float d;

    public Btn(Context c) {
        super(c);
        d = Look.dp(c);
        if (Build.VERSION.SDK_INT >= 14) setAllCaps(false);
        if (Build.VERSION.SDK_INT >= 21) setStateListAnimator(null);
        setTypeface(Look.medium()); setTextColor(Look.TEXT); setTextSize(13); setGravity(Gravity.CENTER);
        setMinWidth(0); setMinimumWidth(0); setMinHeight(0); setMinimumHeight((int) (44 * d));
        setBackgroundColor(0xFF263238);
    }

    @Override public void setBackgroundColor(int c) {
        if (c == color) return;                                   // panely barvu nastavují v každém obnovení: beze změny nic nekreslit
        int[] t = Look.tone(c); int x = Math.round(1.5f * d), y = Math.round(2 * d);
        setBackgroundDrawable(Look.press(getContext(), t[0], t[1], 9, x, y)); color = c;
    }

    /** Pozadí nesmí měnit odsazení textu (InsetDrawable by ho jinak přepsal). */
    @Override public void setBackgroundDrawable(Drawable b) {
        int l = getPaddingLeft(), t = getPaddingTop(), r = getPaddingRight(), o = getPaddingBottom();
        super.setBackgroundDrawable(b); color = 1; super.setPadding(l, t, r, o);
    }

    @Override public void setText(CharSequence s, BufferType t) { if (s != null && getText() != null && s.toString().equals(getText().toString())) return; super.setText(s, t); }

    private String icon;
    /** Ikona nad popiskem (čárová, v barvě textu). */
    public void icon(String name, int sizeDp, int col) {
        String k = name + sizeDp + ":" + col; if (k.equals(icon)) return; icon = k;
        setCompoundDrawables(null, new Icon(getContext(), name, sizeDp, col), null, null); setCompoundDrawablePadding((int) ((sizeDp > 24 ? 7 : 3) * d)); setGravity(Gravity.TOP | Gravity.CENTER_HORIZONTAL);
    }

    @Override public void setTextSize(float v) { sp = v; super.setTextSize(v); }
    @Override public void setEnabled(boolean e) { super.setEnabled(e); if (Build.VERSION.SDK_INT >= 11) setAlpha(e ? 1f : 0.45f); }

    @Override public void requestLayout() { if (!sizing) super.requestLayout(); }

    @Override protected void onMeasure(int w, int h) {
        boolean fixed = View.MeasureSpec.getMode(w) == View.MeasureSpec.EXACTLY; int W = View.MeasureSpec.getSize(w);
        int pad = (int) ((fixed && W < 110 * d ? 5 : 13) * d);
        sizing = true;                                            // změny odsazení a písma uvnitř měření: bez nového kola rozvržení
        if (icon == null && (getPaddingLeft() != pad || getPaddingRight() != pad)) super.setPadding(pad, Math.min(getPaddingTop(), (int) (10 * d)), pad, Math.min(getPaddingBottom(), (int) (8 * d)));
        float full = TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_SP, sp, getResources().getDisplayMetrics()), size = full;
        if (fixed && W > 0 && getText().length() > 0) {
            getPaint().setTextSize(full);
            float word = 0; for (String s : getText().toString().split("[ \n]")) word = Math.max(word, Layout.getDesiredWidth(s, getPaint()));
            float room = W - 2 * pad - getCompoundPaddingLeft() + getPaddingLeft() - 1;
            if (word > room) size = Math.max(full * 0.68f, full * room / word);
        }
        getPaint().setTextSize(size + 0.01f);                     // vynutí, aby TextView velikost opravdu převzal
        super.setTextSize(TypedValue.COMPLEX_UNIT_PX, size);
        super.onMeasure(w, h);
        if (icon != null && getLayout() != null) {                // ikona i popisek jako jeden blok doprostřed
            int top = Math.max((int) (4 * d), (getMeasuredHeight() - getLayout().getHeight() - getCompoundPaddingTop() + getPaddingTop()) / 2);
            if (top != getPaddingTop()) { super.setPadding(pad, top, pad, (int) (2 * d)); super.onMeasure(w, h); }
        }
        sizing = false;
    }
}
