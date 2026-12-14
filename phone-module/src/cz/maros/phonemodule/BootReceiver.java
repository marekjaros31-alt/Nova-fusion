package cz.maros.phonemodule;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;

/** Starts the module automatically after the phone boots. */
public class BootReceiver extends BroadcastReceiver {
    @Override
    public void onReceive(Context ctx, Intent intent) {
        // a phone used as operator does not run its own module
        String mode = ctx.getSharedPreferences("maros", Context.MODE_PRIVATE).getString("mode", "module");
        if ("operator".equals(mode)) return;
        Compat.startService(ctx, new Intent(ctx, ModuleService.class));
    }
}
