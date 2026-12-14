package cz.maros.phonemodule;

import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;

/** Result of a PackageInstaller session (Android 5+). */
public class InstallReceiver extends BroadcastReceiver {

    // PackageInstaller constants (literal so this class compiles against API 10)
    private static final String EXTRA_STATUS = "android.content.pm.extra.STATUS";
    private static final String EXTRA_MSG = "android.content.pm.extra.STATUS_MESSAGE";
    private static final int STATUS_PENDING_USER_ACTION = -1;
    private static final int STATUS_SUCCESS = 0;

    /** Last install result, shown in the web GUI. */
    static volatile String last = "";

    @Override
    public void onReceive(Context ctx, Intent intent) {
        int st = intent.getIntExtra(EXTRA_STATUS, 1);
        if (st == STATUS_PENDING_USER_ACTION) {
            Intent confirm = (Intent) intent.getParcelableExtra(Intent.EXTRA_INTENT);
            if (confirm == null) return;
            confirm.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK);
            last = "čeká na potvrzení na telefonu";
            ModuleService s = ModuleService.get();
            if (s != null) s.wakeScreen(30000);
            try { ctx.startActivity(confirm); } catch (Throwable ignored) { }
            // Android 10+ may block starting it from the background: notification as a fallback
            try {
                PendingIntent pi = PendingIntent.getActivity(ctx, 7, confirm,
                        PendingIntent.FLAG_UPDATE_CURRENT | Compat.immutable());
                android.app.NotificationManager nm =
                        (android.app.NotificationManager) ctx.getSystemService(Context.NOTIFICATION_SERVICE);
                nm.notify(7, Compat.notification(ctx, "MAROS: potvrď instalaci", "Klepni pro instalaci nové verze", pi, true));
            } catch (Throwable ignored) { }
        } else if (st == STATUS_SUCCESS) {
            last = "nainstalováno";
            cancel(ctx);
        } else {
            String m = intent.getStringExtra(EXTRA_MSG);
            last = "chyba " + st + (m != null ? ": " + m : "");
            cancel(ctx);
        }
    }

    private static void cancel(Context ctx) {
        try {
            ((android.app.NotificationManager) ctx.getSystemService(Context.NOTIFICATION_SERVICE)).cancel(7);
        } catch (Throwable ignored) { }
    }
}
