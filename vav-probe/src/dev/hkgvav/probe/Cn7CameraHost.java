package dev.hkgvav.probe;

import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.view.SurfaceView;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowManager;
import android.widget.FrameLayout;
import android.widget.RelativeLayout;
import java.lang.reflect.Field;
import java.util.List;
import java.util.concurrent.Callable;
import java.util.concurrent.FutureTask;
import java.util.concurrent.TimeUnit;

/** Find only this process's existing OEM camera window, before releasing the OEM camera. */
final class Cn7CameraHost {
    private Cn7CameraHost() {}

    static ViewGroup find(Handler main) {
        if (Looper.myLooper() == main.getLooper()) return findOnMain();
        FutureTask<ViewGroup> lookup = new FutureTask<ViewGroup>(new Callable<ViewGroup>() {
            public ViewGroup call() { return findOnMain(); }
        });
        main.post(lookup);
        try {
            return lookup.get(120, TimeUnit.MILLISECONDS);
        } catch (Exception e) {
            lookup.cancel(false);
            if (e instanceof InterruptedException) Thread.currentThread().interrupt();
            return null;
        }
    }

    private static ViewGroup findOnMain() {
        try {
            // API 19 has no public per-process window enumeration API.
            Class<?> cls = Class.forName("android.view.WindowManagerGlobal");
            Object wm = cls.getMethod("getInstance").invoke(null);
            Field views = cls.getDeclaredField("mViews");
            views.setAccessible(true);
            Object roots = views.get(wm);
            Object[] snapshot = roots instanceof List ? ((List<?>) roots).toArray() : (Object[]) roots;
            for (Object item : snapshot) {
                if (!(item instanceof FrameLayout || item instanceof RelativeLayout)) continue;
                ViewGroup v = (ViewGroup) item;
                if (usable(v)) return v;
            }
        } catch (Exception e) {
            RearCameraHooks.logBoot("cn7_host_lookup " + e.getClass().getSimpleName());
        }
        return null;
    }

    private static boolean usable(ViewGroup v) {
        if (v == null || v.getWindowToken() == null || v.getWindowVisibility() != View.VISIBLE
                || v.getPaddingLeft() != 0 || v.getPaddingTop() != 0
                || !v.isShown() || v.getWidth() != 1920 || v.getHeight() != 720
                || !(v.getLayoutParams() instanceof WindowManager.LayoutParams)) return false;
        WindowManager.LayoutParams p = (WindowManager.LayoutParams) v.getLayoutParams();
        return "RearCamera".equals(String.valueOf(p.getTitle()));
    }

    static void attach(ViewGroup host, SurfaceView surface) {
        if (!usable(host)) throw new IllegalStateException("CN7 stock camera window unavailable");
        // Media overlay is above stock video but below the window drawing warnings and buttons.
        // Insert first so SurfaceView's transparent hole is drawn before any OEM child views.
        surface.setZOrderMediaOverlay(true);
        ViewGroup.MarginLayoutParams p = host instanceof FrameLayout
                ? new FrameLayout.LayoutParams(1780, 720, Gravity.TOP | Gravity.LEFT)
                : new RelativeLayout.LayoutParams(1780, 720);
        p.leftMargin = 140;
        host.addView(surface, 0, p);
    }
}
