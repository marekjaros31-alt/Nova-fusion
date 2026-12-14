package cz.maros.phonemodule.compat;

import android.app.Activity;
import android.content.Intent;
import android.net.Uri;
import android.webkit.ValueCallback;
import android.webkit.WebChromeClient;
import android.webkit.WebView;

/** Lets <input type=file> in the WebView open the phone's file picker (Android 5+). */
public class FileChooserClient extends WebChromeClient {

    public static final int REQ = 4242;

    private final Activity activity;
    private ValueCallback<Uri[]> pending;

    public FileChooserClient(Activity a) { activity = a; }

    @Override
    public boolean onShowFileChooser(WebView view, ValueCallback<Uri[]> cb, FileChooserParams params) {
        if (pending != null) pending.onReceiveValue(null);
        pending = cb;
        Intent i = new Intent(Intent.ACTION_GET_CONTENT);
        i.addCategory(Intent.CATEGORY_OPENABLE);
        i.setType("*/*");
        if (params.getMode() == FileChooserParams.MODE_OPEN_MULTIPLE) i.putExtra(Intent.EXTRA_ALLOW_MULTIPLE, true);
        try {
            activity.startActivityForResult(Intent.createChooser(i, "Vyber soubory pro modul"), REQ);
        } catch (Exception e) {
            pending = null;
            return false;
        }
        return true;
    }

    /** Call from Activity.onActivityResult. */
    public void onResult(int resultCode, Intent data) {
        if (pending == null) return;
        Uri[] out = null;
        if (resultCode == Activity.RESULT_OK && data != null) {
            if (data.getClipData() != null) {
                int n = data.getClipData().getItemCount();
                out = new Uri[n];
                for (int k = 0; k < n; k++) out[k] = data.getClipData().getItemAt(k).getUri();
            } else if (data.getData() != null) {
                out = new Uri[] { data.getData() };
            }
        }
        pending.onReceiveValue(out);
        pending = null;
    }
}
