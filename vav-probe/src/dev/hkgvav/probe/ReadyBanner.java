package dev.hkgvav.probe;

import android.content.Context;
import android.graphics.Color;
import android.graphics.PixelFormat;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.Handler;
import android.os.Looper;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.LinearLayout;
import android.widget.TextView;
import hmgapi.hook.Notices;

/**
 * Compact KitKat API 19 top-center Gen5W overlay banner that notifies the driver
 * once per boot when Virtual Around View is ready, then auto-dismisses after 3.0s
 * (or immediately on reverse entry).
 */
public final class ReadyBanner {
    public static final long DEFAULT_DURATION_MS = 3000L;

    public static final int ACCENT_READY = 0xFF23E4C5;
    public static final int ACCENT_SAVING = 0xFFF59E0B;
    public static final int ACCENT_SAVED = 0xFF22C55E;
    public static final int ACCENT_PARTIAL = 0xFF84CC16;
    public static final int ACCENT_DISCARDED = 0xFF94A3B8;
    public static final int ACCENT_ERROR = 0xFFEF4444;

    private static final int TYPE_REAR_CAMERA_OVERLAY = 2035;
    private static final int TYPE_SPLIT_FLOATING_OVERLAY = 2045;
    private static final int TYPE_FLOATING_OVERLAY = 2046;

    private static final Handler MAIN_HANDLER = new Handler(Looper.getMainLooper());
    private static final Object LOCK = new Object();

    private static WindowManager activeWm;
    private static View activeView;
    private static Runnable pendingDismiss;

    private ReadyBanner() {
    }

    public static void show(final Context ctx, final String message, final long durationMs) {
        show(ctx, message, ACCENT_READY, durationMs);
    }

    public static void show(final Context ctx, final String message, final int accentColor, final long durationMs) {
        if (ctx == null || message == null || message.length() == 0) {
            return;
        }
        final long showMs = durationMs > 0L ? durationMs : DEFAULT_DURATION_MS;
        Runnable task = new Runnable() {
            @Override
            public void run() {
                showOnMain(ctx, message, accentColor, showMs);
            }
        };
        if (Looper.myLooper() == Looper.getMainLooper()) {
            task.run();
        } else {
            MAIN_HANDLER.post(task);
        }
    }

    public static void dismiss() {
        Runnable task = new Runnable() {
            @Override
            public void run() {
                dismissOnMain();
            }
        };
        if (Looper.myLooper() == Looper.getMainLooper()) {
            task.run();
        } else {
            MAIN_HANDLER.post(task);
        }
    }

    @SuppressWarnings("deprecation")
    private static void showOnMain(Context ctx, String message, int accentColor, long durationMs) {
        dismissOnMain();
        try {
            WindowManager wm = (WindowManager) ctx.getSystemService(Context.WINDOW_SERVICE);
            if (wm == null) {
                Notices.toast(ctx, message);
                return;
            }

            LinearLayout box = new LinearLayout(ctx);
            box.setOrientation(LinearLayout.HORIZONTAL);
            box.setGravity(Gravity.CENTER_VERTICAL);
            box.setPadding(dp(ctx, 22), dp(ctx, 12), dp(ctx, 24), dp(ctx, 12));

            GradientDrawable bg = new GradientDrawable();
            bg.setColor(Color.parseColor("#E8101926"));
            bg.setCornerRadius(dp(ctx, 22));
            bg.setStroke(dp(ctx, 2), accentColor);
            box.setBackgroundDrawable(bg);

            View dot = new View(ctx);
            GradientDrawable dotBg = new GradientDrawable();
            dotBg.setShape(GradientDrawable.OVAL);
            dotBg.setColor(accentColor);
            dot.setBackgroundDrawable(dotBg);
            LinearLayout.LayoutParams dotLp = new LinearLayout.LayoutParams(dp(ctx, 10), dp(ctx, 10));
            dotLp.rightMargin = dp(ctx, 12);
            box.addView(dot, dotLp);

            TextView tv = new TextView(ctx);
            tv.setText(message);
            tv.setTextColor(Color.parseColor("#F0F6FC"));
            tv.setTextSize(TypedValue.COMPLEX_UNIT_SP, 18);
            tv.setTypeface(Typeface.DEFAULT_BOLD);
            tv.setSingleLine(true);
            box.addView(tv);

            WindowManager.LayoutParams lp = new WindowManager.LayoutParams(
                    WindowManager.LayoutParams.WRAP_CONTENT,
                    WindowManager.LayoutParams.WRAP_CONTENT,
                    0,
                    dp(ctx, 26),
                    TYPE_SPLIT_FLOATING_OVERLAY,
                    WindowManager.LayoutParams.FLAG_NOT_FOCUSABLE
                            | WindowManager.LayoutParams.FLAG_NOT_TOUCHABLE
                            | WindowManager.LayoutParams.FLAG_NOT_TOUCH_MODAL
                            | WindowManager.LayoutParams.FLAG_LAYOUT_IN_SCREEN,
                    PixelFormat.TRANSLUCENT);
            lp.gravity = Gravity.TOP | Gravity.CENTER_HORIZONTAL;

            if (!addWithFallback(wm, box, lp)) {
                Notices.toast(ctx, message);
                return;
            }

            Runnable dismissTask = new Runnable() {
                @Override
                public void run() {
                    dismissOnMain();
                }
            };
            synchronized (LOCK) {
                activeWm = wm;
                activeView = box;
                pendingDismiss = dismissTask;
            }
            MAIN_HANDLER.postDelayed(dismissTask, durationMs);
        } catch (Throwable t) {
            RearCameraHooks.logBoot("ReadyBanner show err: " + t);
            try {
                Notices.toast(ctx, message);
            } catch (Throwable ignored) {
            }
        }
    }

    private static boolean addWithFallback(WindowManager wm, View view, WindowManager.LayoutParams lp) {
        int[] order = new int[] {
                TYPE_SPLIT_FLOATING_OVERLAY,
                TYPE_FLOATING_OVERLAY,
                TYPE_REAR_CAMERA_OVERLAY,
                WindowManager.LayoutParams.TYPE_SYSTEM_OVERLAY
        };
        for (int i = 0; i < order.length; i++) {
            lp.type = order[i];
            try {
                wm.addView(view, lp);
                return true;
            } catch (Throwable ignored) {
            }
        }
        return false;
    }

    private static void dismissOnMain() {
        WindowManager wm;
        View v;
        Runnable prev;
        synchronized (LOCK) {
            wm = activeWm;
            v = activeView;
            prev = pendingDismiss;
            activeWm = null;
            activeView = null;
            pendingDismiss = null;
        }
        if (prev != null) {
            MAIN_HANDLER.removeCallbacks(prev);
        }
        if (wm != null && v != null) {
            try {
                wm.removeViewImmediate(v);
            } catch (Throwable ignored) {
                try {
                    wm.removeView(v);
                } catch (Throwable ignored2) {
                }
            }
        }
    }

    private static int dp(Context ctx, int value) {
        return Math.round(TypedValue.applyDimension(
                TypedValue.COMPLEX_UNIT_DIP, value, ctx.getResources().getDisplayMetrics()));
    }
}
