package cz.maros.phonemodule.operator;

import android.app.Activity;
import android.app.DownloadManager;
import android.content.Context;
import android.content.Intent;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Environment;
import android.view.KeyEvent;
import android.view.Window;
import android.webkit.DownloadListener;
import android.webkit.URLUtil;
import android.webkit.WebChromeClient;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.Toast;

import cz.maros.phonemodule.compat.FileChooserClient;

/** The module's own web GUI (Files / Photos / Status) inside the operator app. */
public class OperatorWebActivity extends Activity {

    private WebView web;
    private WebChromeClient chrome;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        web = new WebView(this);
        WebSettings s = web.getSettings();
        s.setJavaScriptEnabled(true);
        s.setDomStorageEnabled(true);
        s.setBuiltInZoomControls(false);
        s.setUseWideViewPort(true);
        s.setLoadWithOverviewMode(true);
        web.setWebViewClient(new WebViewClient());
        // file upload from this phone (Android 5+)
        chrome = Build.VERSION.SDK_INT >= 21 ? new FileChooserClient(this) : new WebChromeClient();
        web.setWebChromeClient(chrome);
        // downloads from the module land in Downloads/MAROS on this phone
        web.setDownloadListener(new DownloadListener() {
            public void onDownloadStart(String url, String ua, String disp, String mime, long len) {
                try {
                    String name = URLUtil.guessFileName(url, disp, mime);
                    DownloadManager.Request r = new DownloadManager.Request(Uri.parse(url));
                    r.setTitle("MAROS " + name);
                    r.setDestinationInExternalPublicDir(Environment.DIRECTORY_DOWNLOADS, "MAROS/" + name);
                    ((DownloadManager) getSystemService(Context.DOWNLOAD_SERVICE)).enqueue(r);
                    Toast.makeText(OperatorWebActivity.this, "Stahuji do Stažené/MAROS: " + name, Toast.LENGTH_SHORT).show();
                } catch (Exception e) {
                    Toast.makeText(OperatorWebActivity.this, "Stažení selhalo: " + e.getMessage(), Toast.LENGTH_LONG).show();
                }
            }
        });
        setContentView(web);
        String url = getIntent().getStringExtra("url");
        if (url != null) web.loadUrl(url);
    }

    /** No @Override: compiled against Android 2.3. */
    protected void onActivityResult(int req, int res, Intent data) {
        super.onActivityResult(req, res, data);
        if (req == FileChooserClient.REQ && Build.VERSION.SDK_INT >= 21) ((FileChooserClient) chrome).onResult(res, data);
    }

    @Override
    public boolean onKeyDown(int code, KeyEvent e) {
        if (code == KeyEvent.KEYCODE_BACK && web.canGoBack()) {
            web.goBack();
            return true;
        }
        return super.onKeyDown(code, e);
    }

    @Override
    protected void onDestroy() {
        web.destroy();
        super.onDestroy();
    }
}
