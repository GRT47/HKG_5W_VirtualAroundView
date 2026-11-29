package dev.hkgvav.probe;

import android.content.Context;
import android.graphics.Color;
import android.graphics.ImageFormat;
import android.graphics.PixelFormat;
import android.graphics.Typeface;
import android.hardware.Camera;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.view.SurfaceHolder;
import android.view.SurfaceView;
import android.view.ViewGroup;
import android.view.WindowManager;
import android.widget.FrameLayout;
import android.widget.TextView;
import java.util.List;
import java.util.Locale;

/**
 * Replaces stock Direct Display with standard android.hardware.Camera.open(cameraId)
 * in a non-touchable overlay window while capturing YUV frames at target FPS.
 */
@SuppressWarnings("deprecation")
public final class StdCameraBridge {
    private static final int DEFAULT_OVERLAY_X = 140;
    private static final int DEFAULT_OVERLAY_Y = 0;
    private static final int DEFAULT_OVERLAY_W = 1140;
    private static final int DEFAULT_OVERLAY_H = 720;
    private static final int TYPE_REAR_CAMERA_OVERLAY = 2035;

    public interface FallbackHandler {
        void onFallback(String reason);
    }

    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final Object lock = new Object();

    private Camera stdCamera;
    private ProbeSession session;
    private WindowManager windowManager;
    private FrameLayout overlayRoot;
    private TextView hudView;
    private Runnable hudTicker;
    private volatile boolean stopped;
    private volatile boolean previewStarted;
    private volatile boolean fallbackInvoked;
    private int previewW = 720;
    private int previewH = 480;
    private int previewFmt = ImageFormat.NV21;

    public boolean start(final Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                         final int cameraId, int overlayX, int overlayY, int overlayW, int overlayH,
                         final FallbackHandler fallbackHandler) {
        if (ctx == null || sess == null) {
            return false;
        }
        final int ovX = overlayX >= 0 ? overlayX : DEFAULT_OVERLAY_X;
        final int ovY = overlayY >= 0 ? overlayY : DEFAULT_OVERLAY_Y;
        final int ovW = overlayW > 0 ? overlayW : DEFAULT_OVERLAY_W;
        final int ovH = overlayH > 0 ? overlayH : DEFAULT_OVERLAY_H;

        this.session = sess;
        this.stopped = false;
        this.fallbackInvoked = false;

        Camera cam = openWithRetry(cameraId);
        if (cam == null) {
            sess.addEvent("std_cam_open_failed id=" + cameraId);
            return false;
        }
        synchronized (lock) {
            this.stdCamera = cam;
        }

        try {
            cam.setErrorCallback(new Camera.ErrorCallback() {
                @Override
                public void onError(int error, Camera camera) {
                    sess.addEvent("std_cam_error=" + error);
                    RearCameraHooks.logBoot("StdCamera(" + cameraId + ") onError=" + error);
                }
            });
            Camera.Parameters p = cam.getParameters();
            if (p != null) {
                applyPreferredSize(p, cfg.previewSize, cam, sess);
                p = cam.getParameters();
                if (p != null) {
                    Camera.Size sz = p.getPreviewSize();
                    if (sz != null && sz.width > 0 && sz.height > 0) {
                        previewW = sz.width;
                        previewH = sz.height;
                    }
                    int pf = p.getPreviewFormat();
                    if (pf > 0) {
                        previewFmt = pf;
                    }
                }
            }
            String diag = SystemInspector.collectStdCamera(cam, cameraId);
            sess.appendExtraDiag(diag);
            RearCameraHooks.logBoot("StdCamera(" + cameraId + ") opened: " + previewW + "x" + previewH + " fmt=" + previewFmt);
            sess.updateCameraFormat(previewW, previewH, previewFmt);
        } catch (Throwable t) {
            sess.addEvent("std_cam_params_err: " + t);
            RearCameraHooks.logBoot("StdCamera params err: " + t);
        }

        mainHandler.post(new Runnable() {
            @Override
            public void run() {
                createOverlayOnMain(ctx, sess, cfg, cameraId, ovX, ovY, ovW, ovH, fallbackHandler);
            }
        });
        return true;
    }

    private Camera openWithRetry(int cameraId) {
        for (int attempt = 0; attempt < 3; attempt++) {
            if (stopped) return null;
            try {
                return Camera.open(cameraId);
            } catch (Throwable t) {
                RearCameraHooks.logBoot("Camera.open(" + cameraId + ") attempt " + attempt + " err: " + t);
                try {
                    Thread.sleep(60L);
                } catch (InterruptedException ignored) {
                    return null;
                }
            }
        }
        return null;
    }

    private static void applyPreferredSize(Camera.Parameters p, String pref, Camera cam, ProbeSession sess) {
        if (pref == null || "default".equals(pref)) {
            return;
        }
        int reqW;
        int reqH;
        if ("1280x720".equals(pref)) {
            reqW = 1280;
            reqH = 720;
        } else if ("800x480".equals(pref)) {
            reqW = 800;
            reqH = 480;
        } else if ("640x480".equals(pref)) {
            reqW = 640;
            reqH = 480;
        } else {
            reqW = 720;
            reqH = 480;
        }
        try {
            List<Camera.Size> sizes = p.getSupportedPreviewSizes();
            boolean supported = false;
            if (sizes != null) {
                for (int i = 0; i < sizes.size(); i++) {
                    Camera.Size s = sizes.get(i);
                    if (s.width == reqW && s.height == reqH) {
                        supported = true;
                        break;
                    }
                }
            }
            if (supported) {
                p.setPreviewSize(reqW, reqH);
                cam.setParameters(p);
                sess.addEvent("std_cam_set_size=" + reqW + "x" + reqH);
            } else {
                sess.addEvent("std_cam_size_unsupported=" + reqW + "x" + reqH);
            }
        } catch (Throwable t) {
            sess.addEvent("std_cam_set_size_err: " + t);
        }
    }

    private void triggerFallbackAsync(final FallbackHandler fallbackHandler, final String reason) {
        if (stopped || fallbackHandler == null) return;
        synchronized (lock) {
            if (fallbackInvoked || stopped) return;
            fallbackInvoked = true;
        }
        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    fallbackHandler.onFallback(reason);
                } catch (Throwable ignored) {
                }
            }
        }, "vav-std-fb");
        t.setDaemon(true);
        t.start();
    }

    private void createOverlayOnMain(Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                                     final int cameraId, final int ovX, final int ovY, final int ovW, final int ovH,
                                     final FallbackHandler fallbackHandler) {
        if (stopped) return;
        try {
            WindowManager wm = (WindowManager) ctx.getSystemService(Context.WINDOW_SERVICE);
            if (wm == null) {
                sess.addEvent("std_overlay_wm_null");
                if (cfg.autoFallback) triggerFallbackAsync(fallbackHandler, "std_wm_null");
                return;
            }
            FrameLayout root = new FrameLayout(ctx);
            root.setBackgroundColor(Color.BLACK);

            SurfaceView sv = new SurfaceView(ctx);
            sv.setZOrderMediaOverlay(true);
            SurfaceHolder holder = sv.getHolder();
            holder.addCallback(new SurfaceHolder.Callback() {
                @Override
                public void surfaceCreated(SurfaceHolder h) {
                    startCameraPreview(h, sess, cfg, cameraId, fallbackHandler);
                }

                @Override
                public void surfaceChanged(SurfaceHolder h, int format, int width, int height) {
                }

                @Override
                public void surfaceDestroyed(SurfaceHolder h) {
                    sess.addEvent("std_surface_destroyed");
                }
            });
            root.addView(sv, new FrameLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.MATCH_PARENT));

            if (cfg.showHudBadge) {
                TextView tv = new TextView(ctx);
                tv.setBackgroundColor(0xAA000000);
                tv.setTextColor(0xFF4ADE80);
                tv.setTextSize(14f);
                tv.setTypeface(Typeface.MONOSPACE, Typeface.BOLD);
                tv.setPadding(14, 8, 14, 8);
                tv.setText(sess.hudLine());
                FrameLayout.LayoutParams hlp = new FrameLayout.LayoutParams(
                        ViewGroup.LayoutParams.WRAP_CONTENT,
                        ViewGroup.LayoutParams.WRAP_CONTENT,
                        Gravity.TOP | Gravity.LEFT);
                hlp.leftMargin = 16;
                hlp.topMargin = 16;
                root.addView(tv, hlp);
                this.hudView = tv;
            }

            WindowManager.LayoutParams lp = new WindowManager.LayoutParams(
                    ovW,
                    ovH,
                    ovX,
                    ovY,
                    TYPE_REAR_CAMERA_OVERLAY,
                    WindowManager.LayoutParams.FLAG_NOT_FOCUSABLE
                            | WindowManager.LayoutParams.FLAG_NOT_TOUCHABLE
                            | WindowManager.LayoutParams.FLAG_NOT_TOUCH_MODAL
                            | WindowManager.LayoutParams.FLAG_LAYOUT_IN_SCREEN,
                    PixelFormat.TRANSLUCENT);
            lp.gravity = Gravity.TOP | Gravity.LEFT;

            try {
                wm.addView(root, lp);
            } catch (Throwable t) {
                sess.addEvent("std_overlay_ty2035_err: " + t);
                lp.type = WindowManager.LayoutParams.TYPE_SYSTEM_OVERLAY;
                wm.addView(root, lp);
            }

            synchronized (lock) {
                this.windowManager = wm;
                this.overlayRoot = root;
            }
            sess.addEvent("std_overlay_added " + ovW + "x" + ovH + "@" + ovX + "," + ovY + " ty=" + lp.type);

            if (cfg.showHudBadge && hudView != null) {
                startHudTicker();
            }
        } catch (Throwable t) {
            sess.addEvent("std_overlay_add_err: " + t);
            RearCameraHooks.logBoot("StdCamera overlay err: " + t);
            if (cfg.autoFallback) triggerFallbackAsync(fallbackHandler, "std_overlay_err");
        }
    }

    private void startCameraPreview(SurfaceHolder holder, final ProbeSession sess,
                                    final ProbeSession.Config cfg, final int cameraId,
                                    final FallbackHandler fallbackHandler) {
        final Camera cam;
        synchronized (lock) {
            if (stopped || previewStarted || stdCamera == null) return;
            cam = stdCamera;
            previewStarted = true;
        }
        try {
            cam.setPreviewDisplay(holder);
            int bufSize = FrameEncoder.expectedSize(previewW, previewH, previewFmt);
            cam.setPreviewCallbackWithBuffer(new Camera.PreviewCallback() {
                @Override
                public void onPreviewFrame(byte[] data, Camera c) {
                    try {
                        sess.onCameraFrame(data);
                    } finally {
                        if (!stopped && data != null && c != null) {
                            try {
                                c.addCallbackBuffer(data);
                            } catch (Throwable ignored) {
                            }
                        }
                    }
                }
            });
            for (int i = 0; i < 3; i++) {
                cam.addCallbackBuffer(new byte[bufSize]);
            }
            cam.startPreview();
            sess.setActiveCallbackKind(String.format(Locale.US, "std_cam%d_buffer(3x%d)", cameraId, bufSize));
            sess.addEvent("std_cam_startPreview ok id=" + cameraId + " buf=" + bufSize);
            RearCameraHooks.logBoot("StdCamera(" + cameraId + ") startPreview ok buf=" + bufSize);

            Thread watchdog = new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        Thread.sleep(2000L);
                    } catch (InterruptedException ignored) {
                        return;
                    }
                    if (stopped || !sess.isActive() || sess.rxFrames() > 0) return;
                    synchronized (lock) {
                        if (stopped || stdCamera != cam) return;
                        try {
                            sess.markFallbackTriggered();
                            sess.addEvent("std_cam_watchdog_plain_fallback");
                            RearCameraHooks.logBoot("StdCamera 0 frames with buffer; switching to plain setPreviewCallback");
                            cam.setPreviewCallback(new Camera.PreviewCallback() {
                                @Override
                                public void onPreviewFrame(byte[] data, Camera c) {
                                    sess.onCameraFrame(data);
                                }
                            });
                            sess.setActiveCallbackKind("std_cam" + cameraId + "_plain");
                        } catch (Throwable t) {
                            sess.addEvent("std_cam_plain_err: " + t);
                        }
                    }
                    try {
                        Thread.sleep(2000L);
                    } catch (InterruptedException ignored) {
                        return;
                    }
                    if (stopped || !sess.isActive() || sess.rxFrames() > 0) return;
                    sess.dumpLogcatNow("std_cam_zero_frames_4000ms");
                    sess.addEvent("std_cam_watchdog_0frames_fallback");
                    RearCameraHooks.logBoot("StdCamera(" + cameraId + ") 0 frames after 4s; triggering fallback");
                    if (cfg.autoFallback) {
                        triggerFallbackAsync(fallbackHandler, "std_cam_zero_frames_4000ms");
                    }
                }
            }, "vav-std-wd");
            watchdog.setDaemon(true);
            watchdog.start();
        } catch (Throwable t) {
            sess.addEvent("std_cam_startPreview_err: " + t);
            RearCameraHooks.logBoot("StdCamera startPreview err: " + t);
            sess.dumpLogcatNow("std_cam_startPreview_err");
            if (cfg.autoFallback) {
                triggerFallbackAsync(fallbackHandler, "std_cam_startPreview_err");
            }
        }
    }

    private void startHudTicker() {
        Runnable r = new Runnable() {
            @Override
            public void run() {
                if (stopped) return;
                TextView tv = hudView;
                ProbeSession s = session;
                if (tv != null && s != null) {
                    tv.setText(s.hudLine());
                }
                mainHandler.postDelayed(this, 250L);
            }
        };
        this.hudTicker = r;
        mainHandler.postDelayed(r, 250L);
    }

    public void stop() {
        final Camera camToStop;
        final WindowManager wm;
        final FrameLayout root;
        final Runnable ticker;
        synchronized (lock) {
            if (stopped) return;
            stopped = true;
            previewStarted = false;
            camToStop = stdCamera;
            stdCamera = null;
            wm = windowManager;
            windowManager = null;
            root = overlayRoot;
            overlayRoot = null;
            ticker = hudTicker;
            hudTicker = null;
            hudView = null;
            session = null;
        }

        if (ticker != null) {
            mainHandler.removeCallbacks(ticker);
        }

        if (camToStop != null) {
            try { camToStop.setPreviewCallbackWithBuffer(null); } catch (Throwable ignored) {}
            try { camToStop.setPreviewCallback(null); } catch (Throwable ignored) {}
            try { camToStop.stopPreview(); } catch (Throwable ignored) {}
            try { camToStop.release(); } catch (Throwable ignored) {}
            RearCameraHooks.logBoot("StdCamera(0) released");
        }

        if (wm != null && root != null) {
            Runnable removeTask = new Runnable() {
                @Override
                public void run() {
                    try {
                        wm.removeViewImmediate(root);
                    } catch (Throwable ignored) {
                        try { wm.removeView(root); } catch (Throwable ignored2) {}
                    }
                }
            };
            if (Looper.myLooper() == Looper.getMainLooper()) {
                removeTask.run();
            } else {
                mainHandler.post(removeTask);
            }
        }
    }
}
