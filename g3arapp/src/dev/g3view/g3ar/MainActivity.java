package dev.g3view.g3ar;

import android.app.Activity;
import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.graphics.Color;
import android.graphics.Typeface;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.Log;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;

/**
 * G3AR: AR sky gates over the DJI Goggles 3's live feed, run from an Android device over USB (on a
 * two-screen device, live view runs on the second screen). "Start AR" roots the goggles if they are
 * stock, sets SELinux permissive (verified kernels only), pushes g3ar from this APK and starts it.
 * Buttons talk to the running g3ar; the map shows the course, the drone and the bugs from the goggles'
 * status.txt. No USB auto-launch filter on purpose: attaching the goggles stays with whatever app the
 * pilot opens.
 */
public class MainActivity extends Activity {
    static final String TAG = "G3AR";
    static final String ACTION_PERM = "dev.g3view.g3ar.USB_PERMISSION";
    static final int AR_SECS = 600;

    private UsbManager usb;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private TextView state, logView;
    private Button sizeBtn, bugsBtn, menuBtn;
    private SpotterView map;
    private volatile boolean alive, busy, startAfterPermission;
    private volatile String lastLog = "";

    // one adb connection, shared by the poller and the buttons
    private final Object adbLock = new Object();
    private AdbUsb adb;
    private UsbDeviceConnection conn;

    private final BroadcastReceiver usbRx = new BroadcastReceiver() {
        @Override public void onReceive(Context c, Intent i) {
            if (ACTION_PERM.equals(i.getAction())) {
                boolean ok = i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false);
                log("USB permission " + (ok ? "granted" : "denied"));
                if (ok && startAfterPermission) { startAfterPermission = false; startAr(); }
            } else if (UsbManager.ACTION_USB_DEVICE_DETACHED.equals(i.getAction())) {
                closeAdb();
            }
        }
    };

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        usb = (UsbManager) getSystemService(USB_SERVICE);

        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        col.setBackgroundColor(Color.rgb(12, 16, 20));

        state = new TextView(this);
        state.setTextSize(20);
        state.setTextColor(Color.WHITE);
        state.setPadding(24, 12, 24, 12);
        state.setText("G3AR");
        col.addView(state);

        String g = Goggles.DIR + "/g3ar cmd ";
        LinearLayout top = new LinearLayout(this);
        top.addView(button("Start AR", Color.rgb(0, 140, 60), v -> startAr()), new LinearLayout.LayoutParams(0, 140, 2f));
        Button stopBtn = button("Stop AR", Color.rgb(170, 40, 40), null);
        wireConfirm(stopBtn, "Stop AR", Color.rgb(170, 40, 40), "Confirm Stop?",
                () -> run(g + "stop || kill $(pidof g3ar) 2>/dev/null; echo stop sent"));
        top.addView(stopBtn, new LinearLayout.LayoutParams(0, 140, 1f));
        col.addView(top);

        LinearLayout row1 = new LinearLayout(this);
        row1.addView(button("Drop HERE", Color.rgb(40, 60, 80), v -> run(g + "drop 0")), new LinearLayout.LayoutParams(0, 120, 1f));
        row1.addView(button("Drop 15 m", Color.rgb(40, 60, 80), v -> run(g + "drop 15")), new LinearLayout.LayoutParams(0, 120, 1f));
        row1.addView(button("Undo", Color.rgb(40, 60, 80), v -> run(g + "undo")), new LinearLayout.LayoutParams(0, 120, 0.8f));
        sizeBtn = button("Size 4m", Color.rgb(40, 60, 80), v -> run(g + "size +"));
        row1.addView(sizeBtn, new LinearLayout.LayoutParams(0, 120, 0.9f));
        Button clearBtn = button("Clear gates", Color.rgb(85, 50, 50), null);
        wireConfirm(clearBtn, "Clear gates", Color.rgb(85, 50, 50), "Confirm Clear?", () -> run(g + "clear"));
        row1.addView(clearBtn, new LinearLayout.LayoutParams(0, 120, 1f));
        col.addView(row1);

        LinearLayout row2 = new LinearLayout(this);
        bugsBtn = button("Bugs!", Color.rgb(40, 60, 80), v -> run(g + "bugs"));
        row2.addView(bugsBtn, new LinearLayout.LayoutParams(0, 120, 1f));
        row2.addView(button("Reset lap", Color.rgb(40, 60, 80), v -> run(g + "race")), new LinearLayout.LayoutParams(0, 120, 1f));
        menuBtn = button("Menu", Color.rgb(40, 75, 65), v -> run(g + "menu toggle"));
        row2.addView(menuBtn, new LinearLayout.LayoutParams(0, 120, 0.9f));
        // Two-screen device: live view goes on the second screen automatically. One screen: button swaps map/live view.
        android.hardware.display.DisplayManager dm = (android.hardware.display.DisplayManager) getSystemService(DISPLAY_SERVICE);
        android.view.Display[] pres = dm.getDisplays(android.hardware.display.DisplayManager.DISPLAY_CATEGORY_PRESENTATION);
        secondScreen = pres.length > 0 ? pres[0] : null;
        if (secondScreen == null)
            row2.addView(button("Live view", Color.rgb(90, 60, 120), v -> toggleLiveHere()), new LinearLayout.LayoutParams(0, 120, 1f));
        Button logB = button("Log", Color.rgb(40, 40, 40), v -> toggleLog());
        row2.addView(logB, new LinearLayout.LayoutParams(0, 120, 0.7f));
        col.addView(row2);

        FrameLayout body = new FrameLayout(this);
        map = new SpotterView(this);
        body.addView(map, new FrameLayout.LayoutParams(-1, -1));
        liveHere = new LiveView(this);
        liveHere.setVisibility(View.GONE);
        body.addView(liveHere, new FrameLayout.LayoutParams(-1, -1));
        logView = new TextView(this);
        logView.setTypeface(Typeface.MONOSPACE);
        logView.setTextSize(12);
        logView.setTextColor(Color.rgb(200, 220, 200));
        logView.setBackgroundColor(Color.argb(220, 0, 0, 0));
        logView.setPadding(16, 8, 16, 8);
        logView.setGravity(android.view.Gravity.BOTTOM);
        logView.setVisibility(View.GONE);
        body.addView(logView, new FrameLayout.LayoutParams(-1, -1));
        col.addView(body, new LinearLayout.LayoutParams(-1, 0, 1f));
        setContentView(col);

        IntentFilter f = new IntentFilter(ACTION_PERM);
        f.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        registerReceiver(usbRx, f, Context.RECEIVER_NOT_EXPORTED);
    }

    private Button button(String text, int color, View.OnClickListener l) {
        Button b = new Button(this);
        b.setText(text);
        b.setTextSize(16);
        b.setAllCaps(false);
        b.setTextColor(Color.WHITE);
        b.setBackgroundColor(color);
        if (l != null) b.setOnClickListener(l);
        LinearLayout.LayoutParams p = new LinearLayout.LayoutParams(0, 120, 1f);
        b.setLayoutParams(p);
        return b;
    }

    /** Require a second tap within 3 s before running a destructive or mid-flight action. */
    private void wireConfirm(Button b, String idleText, int idleColor, String confirmText, Runnable action) {
        final boolean[] armed = {false};
        final int[] gen = {0};
        b.setOnClickListener(v -> {
            if (usbState() != Usb.ADB) { log("goggles not ready (not rooted or not connected)"); return; }
            if (!armed[0]) {
                armed[0] = true;
                final int myGen = ++gen[0];
                b.setText(confirmText);
                b.setBackgroundColor(Color.rgb(210, 110, 0));
                log("Tap again within 3 s to confirm: " + idleText);
                ui.postDelayed(() -> {
                    if (gen[0] == myGen && armed[0]) {
                        armed[0] = false;
                        b.setText(idleText);
                        b.setBackgroundColor(idleColor);
                    }
                }, 3000);
            } else {
                armed[0] = false;
                gen[0]++;
                b.setText(idleText);
                b.setBackgroundColor(idleColor);
                action.run();
            }
        });
    }

    @Override protected void onResume() {
        super.onResume();
        alive = true;
        new Thread(this::pollLoop, "g3ar-poll").start();
        if (secondScreen != null) {
            presentation = new android.app.Presentation(this, secondScreen);
            liveSecond = new LiveView(presentation.getContext());
            presentation.setContentView(liveSecond);
            try {
                presentation.show();
                startLive(liveSecond);
            } catch (WindowManager.InvalidDisplayException e) {
                log("second screen not available: " + e.getMessage());
                presentation = null;
            }
        } else if (liveHere.getVisibility() == View.VISIBLE) {
            startLive(liveHere);
        }
    }

    // ---------------------------------------------------------------- live view (g3cap stream)

    private android.view.Display secondScreen;
    private android.app.Presentation presentation;
    private LiveView liveHere, liveSecond;
    private volatile LiveView liveTarget;
    private volatile int liveGen;

    private void toggleLiveHere() {
        boolean on = liveHere.getVisibility() != View.VISIBLE;
        liveHere.setVisibility(on ? View.VISIBLE : View.GONE);
        map.setVisibility(on ? View.GONE : View.VISIBLE);
        if (on) startLive(liveHere); else stopLive();
    }

    private void startLive(LiveView v) {
        liveTarget = v;
        final int gen = ++liveGen;
        new Thread(() -> liveLoop(v, gen), "g3ar-live").start();
    }

    private void stopLive() {
        liveGen++;
        liveTarget = null;
    }

    /** Keep a g3cap stream running into v while this generation is current; reconnects as needed. */
    private void liveLoop(LiveView v, int gen) {
        while (alive && gen == liveGen) {
            if (usbState() != Usb.ADB) {
                v.clear();
                v.setNote(usbState() == Usb.NONE ? "Live view: goggles not connected" : "Live view: tap Start AR to root the goggles first");
                sleepMs(1000);
                continue;
            }
            AdbUsb.Stream s = null;
            final boolean[] ended = {false};
            try {
                synchronized (adbLock) {
                    sh("true", 3000); // opens the shared connection
                    Goggles.ensure(adb, getAssets(), "g3cap");
                    v.setNote("Live view: starting");
                    s = adb.listen("exec:sh -c '" + Goggles.DIR + "/g3cap 15 70 1 2>/dev/null'", d -> {
                        if (d == null) ended[0] = true; else v.feed(d);
                    });
                }
                while (alive && gen == liveGen && !ended[0]) {
                    synchronized (adbLock) {
                        if (adb == null) break;
                        adb.pump(200);
                    }
                    sleepMs(1); // let the poller and the buttons in
                }
            } catch (Exception e) {
                v.setNote("Live view: " + e.getMessage());
                closeAdb();
                sleepMs(1000);
            } finally {
                synchronized (adbLock) { if (adb != null && s != null) adb.unlisten(s); }
            }
            if (ended[0]) sleepMs(500); // g3cap exited (30 min limit or killed): start a new one
        }
        v.clear();
    }

    private static void sleepMs(long ms) {
        try { Thread.sleep(ms); } catch (InterruptedException ignored) { }
    }

    @Override protected void onPause() {
        alive = false; // the poller and live view let go of the goggles' adb, so another app can have it
        stopLive();
        if (presentation != null) { presentation.dismiss(); presentation = null; }
        super.onPause();
    }

    @Override protected void onDestroy() {
        alive = false;
        unregisterReceiver(usbRx);
        closeAdb();
        super.onDestroy();
    }

    // ---------------------------------------------------------------- goggles connection

    private enum Usb { NONE, NO_PERMISSION, STOCK, ADB }

    private Usb usbState() {
        UsbDevice d = Goggles.find(usb);
        if (d == null) return Usb.NONE;
        if (!usb.hasPermission(d)) return Usb.NO_PERMISSION;
        return AdbUsb.findAdbInterface(d) == null ? Usb.STOCK : Usb.ADB;
    }

    /** Run a shell command on the shared connection, opening it if needed. */
    private String sh(String cmd, int timeoutMs) throws Exception {
        synchronized (adbLock) {
            if (adb == null) {
                UsbDevice d = Goggles.find(usb);
                if (d == null || !usb.hasPermission(d) || AdbUsb.findAdbInterface(d) == null)
                    throw new java.io.IOException("goggles not ready");
                conn = usb.openDevice(d);
                if (conn == null) throw new java.io.IOException("openDevice failed");
                adb = new AdbUsb(conn, AdbUsb.findAdbInterface(d));
                try { adb.connect(); } catch (Exception e) { closeAdb(); throw e; }
            }
            try { return adb.shell(cmd, timeoutMs); }
            catch (Exception e) { closeAdb(); throw e; }
        }
    }

    private void closeAdb() {
        synchronized (adbLock) {
            if (adb != null) adb.close();
            if (conn != null) conn.close();
            adb = null;
            conn = null;
        }
    }

    /** Twice a second: goggles state for the status line, status.txt for the map. */
    private void pollLoop() {
        while (alive) {
            String line, status = "";
            int color = Color.WHITE;
            int gateSize = 0, remSec = -1;
            boolean bugsOn = false, menuOpen = false;
            switch (usbState()) {
                case NONE: line = "Goggles not found: plug them in and turn them on"; color = Color.LTGRAY; break;
                case NO_PERMISSION: line = "Goggles found: tap Start AR (allow USB access)"; break;
                case STOCK: line = "Goggles in stock mode: Start AR roots them first"; break;
                default:
                    try {
                        String out = sh("pidof g3ar >/dev/null && echo RUN || echo IDLE; cat /sys/fs/selinux/enforce; "
                                + "cat " + Goggles.DIR + "/status.txt 2>/dev/null", 3000);
                        String[] parts = out.split("\n", 3);
                        boolean running = parts[0].trim().equals("RUN");
                        status = parts.length > 2 ? parts[2] : "";
                        for (String sl : status.split("\n")) {
                            String[] f = sl.trim().split("\\s+");
                            try {
                                if ("C".equals(f[0]) && f.length >= 6) {
                                    gateSize = Math.round(Float.parseFloat(f[1]));
                                    remSec = Math.round(Float.parseFloat(f[4]));
                                    menuOpen = !"0".equals(f[5]);
                                } else if ("L".equals(f[0]) && f.length >= 6) {
                                    bugsOn = Integer.parseInt(f[5]) >= 0;
                                }
                            } catch (RuntimeException ignored) { }
                        }
                        if (running) {
                            line = remSec >= 0 ? String.format("AR running (%d:%02d left)", remSec / 60, remSec % 60) : "AR running";
                            color = remSec >= 0 && remSec <= 60 ? Color.rgb(255, 210, 64) : Color.rgb(0, 255, 100);
                        } else {
                            line = "Goggles rooted" + ("0".equals(parts.length > 1 ? parts[1].trim() : "") ? ", SELinux permissive" : "")
                                    + ": AR stopped";
                        }
                    } catch (Exception e) {
                        line = "Goggles: " + e.getMessage();
                    }
            }
            if (busy) { line = "Working: " + lastLog; color = Color.YELLOW; }
            final String l = line;
            final int c = color, gs = gateSize;
            final boolean bo = bugsOn, mo = menuOpen;
            ui.post(() -> {
                state.setText(l);
                state.setTextColor(c);
                if (gs > 0) sizeBtn.setText("Size " + gs + "m");
                bugsBtn.setText(bo ? "Bugs ON" : "Bugs!");
                bugsBtn.setBackgroundColor(bo ? Color.rgb(180, 95, 20) : Color.rgb(40, 60, 80));
                menuBtn.setText(mo ? "Menu ON" : "Menu");
                menuBtn.setBackgroundColor(mo ? Color.rgb(20, 120, 65) : Color.rgb(40, 75, 65));
            });
            map.setStatus(status, status.trim().isEmpty() ? "AR is not running" : "");
            try { Thread.sleep(500); } catch (InterruptedException ignored) { }
        }
        closeAdb();
    }

    // ---------------------------------------------------------------- actions

    private void startAr() {
        if (busy) { log("already working"); return; }
        UsbDevice d = Goggles.find(usb);
        if (d == null) { log("Goggles not found on USB"); return; }
        if (!usb.hasPermission(d)) { askPermission(d, true); return; }
        busy = true;
        new Thread(() -> {
            try {
                UsbDevice g = d;
                if (AdbUsb.findAdbInterface(g) == null) {
                    log("1/4 root: goggles are stock, sending the root command");
                    closeAdb();
                    if (!Goggles.sendRoot(usb, g, this::log)) return;
                    g = null;
                    for (int i = 0; i < 40 && g == null; i++) { // wait for them to come back with adb
                        Thread.sleep(500);
                        UsbDevice n = Goggles.find(usb);
                        if (n != null && AdbUsb.findAdbInterface(n) != null) g = n;
                    }
                    if (g == null) { log("goggles did not come back with adb within 20 s"); return; }
                    if (!usb.hasPermission(g)) { askPermission(g, true); return; }
                    log("goggles back in root adb mode");
                } else {
                    log("1/4 root: already rooted");
                }
                String owner = sh("for p in g3view g3st3d g3ar; do [ -n \"$(pidof $p)\" ] && echo $p; done", 5000).trim();
                if (!owner.isEmpty()) {
                    log("not starting: " + owner + " has the goggles display" + (owner.contains("g3ar") ? " (AR already running)" : ""));
                    return;
                }
                log("2/4 SELinux");
                boolean ok;
                synchronized (adbLock) { sh("true", 3000); ok = Goggles.selinuxPermissive(adb, this::log); }
                if (!ok) return;
                log("3/4 deploy");
                synchronized (adbLock) { Goggles.deploy(adb, getAssets(), this::log); }
                log("4/4 start");
                synchronized (adbLock) { Goggles.start(adb, AR_SECS, this::log); }
            } catch (Exception e) {
                log("ERROR: " + e);
                closeAdb();
            } finally {
                busy = false;
            }
        }, "g3ar-start").start();
    }

    private void askPermission(UsbDevice d, boolean thenStart) {
        startAfterPermission = thenStart;
        Intent pi = new Intent(ACTION_PERM).setPackage(getPackageName());
        usb.requestPermission(d, PendingIntent.getBroadcast(this, 0, pi, PendingIntent.FLAG_MUTABLE));
        log("Allow USB access in the system dialog");
    }

    private void run(String cmd) {
        if (usbState() != Usb.ADB) { log("goggles not ready (not rooted or not connected)"); return; }
        new Thread(() -> {
            try { String o = sh(cmd, 15000).trim(); log(o.isEmpty() ? "ok" : o); }
            catch (Exception e) { log("ERROR: " + e.getMessage()); }
        }, "g3ar-cmd").start();
    }

    private void toggleLog() {
        logView.setVisibility(logView.getVisibility() == View.VISIBLE ? View.GONE : View.VISIBLE);
    }

    private void log(String s) {
        Log.i(TAG, s);
        ui.post(() -> {
            logView.append(s + "\n");
            CharSequence t = logView.getText();
            if (t.length() > 6000) logView.setText(t.subSequence(t.length() - 4000, t.length()));
        });
        lastLog = s;
    }
}
