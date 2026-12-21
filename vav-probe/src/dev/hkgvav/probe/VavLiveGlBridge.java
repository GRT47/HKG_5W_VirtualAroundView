package dev.hkgvav.probe;

import android.content.Context;
import android.graphics.ImageFormat;
import android.graphics.PixelFormat;
import android.graphics.SurfaceTexture;
import android.hardware.Camera;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.view.Gravity;
import android.view.SurfaceHolder;
import android.view.SurfaceView;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowManager;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Zero-copy Camera(0) -> SurfaceTexture -> Mali GLES 2.0 split-screen Virtual Around View bridge (P3).
 * Uses VavGlEngine's persistent EGLContext + Pbuffer surface so Camera(0) capture starts at
 * RearCamera.open() while WindowManager attaches the visible SurfaceView at startPreview().
 */
@SuppressWarnings("deprecation")
public final class VavLiveGlBridge {
    private static final int TYPE_REAR_CAMERA_OVERLAY = 2035;
    private static final int TYPE_SPLIT_FLOATING_OVERLAY = 2045;
    private static final int TYPE_FLOATING_OVERLAY = 2046;

    private static final long POST_RELEASE_SETTLE_MS = 35L;
    private static final long RETRY_WAIT_MS = 350L;
    private static final long RETRY_REOPEN_PAUSE_MS = 80L;
    private static final long FALLBACK_WAIT_MS = 3000L;
    private static final long ORPHAN_ATTACH_TIMEOUT_MS = 5000L;

    private static final Object CAMERA_HW_LOCK = new Object();
    private static volatile boolean cameraClosing;

    public interface FallbackHandler {
        void onFallback(String reason);
    }

    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final Object lock = new Object();
    private final AtomicBoolean overlayAttached = new AtomicBoolean(false);

    private ProbeSession session;
    private WindowManager windowManager;
    private SurfaceView surfaceView;
    private ViewGroup stockHost;

    boolean prepareCn7Host() {
        stockHost = Cn7CameraHost.find(mainHandler);
        return stockHost != null;
    }
    private int engineGen;
    private SurfaceTexture activeSurfaceTexture;
    private Camera activeCamera;

    private volatile boolean stopped;
    private volatile boolean fallbackInvoked;
    private volatile long availCount;
    private volatile boolean blackFrameDetected;
    private volatile boolean retriedReopen;
    private volatile long overlayAttachedAtMs;
    private volatile int attachedOverlayType = -1;
    private volatile String stCbThreadName = "none";

    private final int cameraId = 0;
    private int previewW = 720;
    private int previewH = 480;
    private int previewFmt = ImageFormat.YUY2;

    public static boolean awaitCameraClosed(long timeoutMs) {
        if (!cameraClosing) return true;
        long deadline = SystemClock.uptimeMillis() + Math.max(0L, timeoutMs);
        synchronized (CAMERA_HW_LOCK) {
            while (cameraClosing) {
                long rem = deadline - SystemClock.uptimeMillis();
                if (rem <= 0L) return false;
                try {
                    CAMERA_HW_LOCK.wait(rem);
                } catch (InterruptedException ignored) {
                    return !cameraClosing;
                }
            }
            return !cameraClosing;
        }
    }

    /**
     * Serializes a one-shot camera HAL operation (e.g. cold-boot prewarm) with open/close locks
     * without holding CAMERA_HW_LOCK monitor during blocking JNI calls.
     */
    public static boolean runWithCameraHwGuard(Runnable op, long postReleaseSettleMs) {
        if (op == null) return false;
        synchronized (CAMERA_HW_LOCK) {
            long deadline = SystemClock.uptimeMillis() + 1500L;
            while (cameraClosing) {
                long rem = deadline - SystemClock.uptimeMillis();
                if (rem <= 0L) return false;
                try {
                    CAMERA_HW_LOCK.wait(rem);
                } catch (InterruptedException ignored) {
                    return false;
                }
            }
            cameraClosing = true;
        }
        try {
            op.run();
            return true;
        } finally {
            if (postReleaseSettleMs > 0L) {
                try {
                    Thread.sleep(postReleaseSettleMs);
                } catch (InterruptedException ignored) {
                }
            }
            synchronized (CAMERA_HW_LOCK) {
                cameraClosing = false;
                CAMERA_HW_LOCK.notifyAll();
            }
        }
    }

    public int attachedOverlayType() {
        return attachedOverlayType;
    }

    public boolean start(final Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                         int stockOverlayX, int stockOverlayY,
                         final FallbackHandler fallbackHandler) {
        return start(ctx, sess, cfg, stockOverlayX, stockOverlayY,
                POST_RELEASE_SETTLE_MS, true, false, fallbackHandler);
    }

    public boolean start(final Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                         int stockOverlayX, int stockOverlayY,
                         long postReleaseSettleMs, boolean attachOverlayNow,
                         final FallbackHandler fallbackHandler) {
        return start(ctx, sess, cfg, stockOverlayX, stockOverlayY,
                postReleaseSettleMs, attachOverlayNow, false, fallbackHandler);
    }

    public boolean start(final Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                         int stockOverlayX, int stockOverlayY,
                         long postReleaseSettleMs, boolean attachOverlayNow,
                         boolean forceAboveStock,
                         final FallbackHandler fallbackHandler) {
        if (ctx == null || sess == null) {
            return false;
        }
        this.session = sess;
        this.stopped = false;
        this.fallbackInvoked = false;
        this.availCount = 0L;
        this.blackFrameDetected = false;
        this.retriedReopen = false;
        this.overlayAttached.set(false);
        this.overlayAttachedAtMs = 0L;
        this.attachedOverlayType = -1;
        this.stCbThreadName = "none";

        sess.setActiveCallbackKind("vav_live_gl");

        final VavGlEngine engine = VavGlEngine.get();
        final int[] genBox = new int[1];
        VavGlRenderer.Callbacks cb = new VavGlRenderer.Callbacks() {
            @Override
            public void onSurfaceTextureReady(final SurfaceTexture st) {
                st.setOnFrameAvailableListener(new SurfaceTexture.OnFrameAvailableListener() {
                    @Override
                    public void onFrameAvailable(SurfaceTexture surfaceTexture) {
                        long nowMs = SystemClock.uptimeMillis();
                        if ("none".equals(stCbThreadName)) {
                            stCbThreadName = Thread.currentThread().getName();
                        }
                        int prevPending = engine.renderer().markFrameArrived();
                        sess.perf().onFrameArrival(prevPending >= 2, nowMs);
                        long c = ++availCount;
                        if (c == 1L) {
                            sess.perf().markFirstAvail(nowMs, retriedReopen);
                            sess.addEvent("vav_gl_first_frame stCb=" + stCbThreadName);
                        }
                        if (!stopped) {
                            engine.notifyFrameAvailable(genBox[0]);
                        }
                    }
                });
                synchronized (lock) {
                    activeSurfaceTexture = st;
                    lock.notifyAll();
                }
            }

            @Override
            public void onBlackFrameDetected() {
                blackFrameDetected = true;
                sess.addEvent("vav_gl_black_frame_detected");
            }

            @Override
            public void onFrame30Reached() {
                if (sess.isPersistSession()) {
                    sess.requestSurfaceFlingerDumpAsync();
                }
            }

            @Override
            public void onGlError(String detail) {
                RearCameraHooks.logBoot("VavGlEngine err: " + detail);
                if (cfg.autoFallback) {
                    triggerFallbackAsync(fallbackHandler, "vav_gl_err");
                }
            }
        };
        int gen = engine.beginSession(ctx, sess.odometry(), sess, cb);
        genBox[0] = gen;
        synchronized (lock) {
            this.engineGen = gen;
        }

        launchCameraOpenThread(sess, cfg, postReleaseSettleMs, fallbackHandler);

        if (attachOverlayNow) {
            attachOverlayWindow(ctx, sess, cfg, stockOverlayX, stockOverlayY, forceAboveStock, fallbackHandler);
        }
        return true;
    }

    public void attachOverlayWindow(final Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                                    int stockOverlayX, int stockOverlayY,
                                    final FallbackHandler fallbackHandler) {
        attachOverlayWindow(ctx, sess, cfg, stockOverlayX, stockOverlayY, false, fallbackHandler);
    }

    public void attachOverlayWindow(final Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                                    int stockOverlayX, int stockOverlayY,
                                    final boolean forceAboveStock,
                                    final FallbackHandler fallbackHandler) {
        if (ctx == null || sess == null || stopped) return;
        if (!overlayAttached.compareAndSet(false, true)) return;

        final boolean fullscreen = "fullscreen_split".equals(cfg.layoutMode);
        final int ovX = fullscreen ? 0 : (stockOverlayX >= 0 ? stockOverlayX : 140);
        final int ovY = fullscreen ? 0 : (stockOverlayY >= 0 ? stockOverlayY : 0);
        final int ovW = 1920 - ovX;
        final int ovH = 720;

        Runnable createTask = new Runnable() {
            @Override
            public void run() {
                createOverlayOnMain(ctx, sess, cfg, ovX, ovY, ovW, ovH, forceAboveStock, fallbackHandler);
            }
        };
        if (Looper.myLooper() == Looper.getMainLooper()) {
            createTask.run();
        } else {
            mainHandler.post(createTask);
        }
    }

    private void createOverlayOnMain(Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                                     final int ovX, final int ovY, final int ovW, final int ovH,
                                     final boolean forceAboveStock,
                                     final FallbackHandler fallbackHandler) {
        if (stopped) return;
        try {
            WindowManager wm = (WindowManager) ctx.getSystemService(Context.WINDOW_SERVICE);
            if (wm == null) {
                sess.addEvent("vav_overlay_wm_null");
                if (cfg.autoFallback) triggerFallbackAsync(fallbackHandler, "vav_wm_null");
                return;
            }

            final int myGen;
            synchronized (lock) {
                myGen = this.engineGen;
            }
            final SurfaceView sv = new SurfaceView(ctx);
            sv.getHolder().setFormat(VavGlEngine.get().preferredPixelFormat());
            if (!cfg.cn7StockUi) sv.setZOrderOnTop(true);
            sv.getHolder().addCallback(new SurfaceHolder.Callback() {
                @Override
                public void surfaceCreated(SurfaceHolder holder) {
                    if (!stopped) {
                        VavGlEngine.get().onWindowSurfaceCreated(myGen, holder);
                    }
                }

                @Override
                public void surfaceChanged(SurfaceHolder holder, int format, int width, int height) {
                    if (!stopped) {
                        VavGlEngine.get().onWindowSurfaceChanged(myGen, holder, width, height);
                    }
                }

                @Override
                public void surfaceDestroyed(SurfaceHolder holder) {
                    VavGlEngine.get().onWindowSurfaceDestroyed(myGen, holder);
                }
            });

            if (cfg.cn7StockUi) {
                sv.addOnAttachStateChangeListener(new View.OnAttachStateChangeListener() {
                    public void onViewAttachedToWindow(View v) {}
                    public void onViewDetachedFromWindow(View v) {
                        if (stopped) return;
                        mainHandler.post(new Runnable() {
                            public void run() {
                                if (!stopped && sv.getWindowToken() == null) RearCameraHooks.cn7HostDetached(sess);
                            }
                        });
                    }
                });
                synchronized (lock) {
                    if (stopped) return;
                    surfaceView = sv;
                    Cn7CameraHost.attach(stockHost, sv);
                }
                this.overlayAttachedAtMs = SystemClock.uptimeMillis();
                sess.addEvent("cn7_stock_ui media_overlay=1780x720@140,0");
                mainHandler.postDelayed(new Runnable() {
                    public void run() {
                        if (stopped) return;
                        int[] origin = new int[2];
                        sv.getLocationOnScreen(origin);
                        if (origin[0] != 140 || origin[1] != 0 || sv.getWidth() != 1780 || sv.getHeight() != 720
                                || !sv.isShown() || !sv.getHolder().getSurface().isValid()) {
                            triggerFallbackAsync(fallbackHandler, "cn7_surface_unavailable");
                        }
                    }
                }, 750L);
                return;
            }
            int reqType = (forceAboveStock || "above_split".equals(cfg.overlayLayer))
                    ? TYPE_SPLIT_FLOATING_OVERLAY
                    : TYPE_REAR_CAMERA_OVERLAY;
            WindowManager.LayoutParams lp = new WindowManager.LayoutParams(
                    ovW,
                    ovH,
                    ovX,
                    ovY,
                    reqType,
                    WindowManager.LayoutParams.FLAG_NOT_FOCUSABLE
                            | WindowManager.LayoutParams.FLAG_NOT_TOUCHABLE
                            | WindowManager.LayoutParams.FLAG_NOT_TOUCH_MODAL
                            | WindowManager.LayoutParams.FLAG_LAYOUT_IN_SCREEN,
                    PixelFormat.OPAQUE);
            lp.gravity = Gravity.TOP | Gravity.LEFT;
            addOverlayWithFallback(wm, sv, lp, sess);

            synchronized (lock) {
                this.windowManager = wm;
                this.surfaceView = sv;
            }
            this.attachedOverlayType = lp.type;
            this.overlayAttachedAtMs = SystemClock.uptimeMillis();
            sess.addEvent("vav_overlay_added " + ovW + "x" + ovH + "@" + ovX + "," + ovY + " ty=" + lp.type);
        } catch (Throwable t) {
            sess.addEvent("vav_overlay_err: " + t);
            RearCameraHooks.logBoot("VavLive overlay err: " + t);
            if (cfg.autoFallback) {
                triggerFallbackAsync(fallbackHandler, "vav_overlay_err");
            }
        }
    }

    private static void addOverlayWithFallback(WindowManager wm, SurfaceView sv,
                                               WindowManager.LayoutParams lp, ProbeSession sess) {
        int[] order = (lp.type == TYPE_SPLIT_FLOATING_OVERLAY)
                ? new int[]{TYPE_SPLIT_FLOATING_OVERLAY, TYPE_FLOATING_OVERLAY, TYPE_REAR_CAMERA_OVERLAY, WindowManager.LayoutParams.TYPE_SYSTEM_OVERLAY}
                : new int[]{TYPE_REAR_CAMERA_OVERLAY, WindowManager.LayoutParams.TYPE_SYSTEM_OVERLAY};
        Throwable lastErr = null;
        for (int i = 0; i < order.length; i++) {
            lp.type = order[i];
            try {
                wm.addView(sv, lp);
                return;
            } catch (Throwable t) {
                lastErr = t;
                sess.addEvent("vav_overlay_ty" + lp.type + "_err: " + t);
            }
        }
        throw new RuntimeException("All overlay addView attempts failed", lastErr);
    }

    private void launchCameraOpenThread(final ProbeSession sess,
                                        final ProbeSession.Config cfg,
                                        final long postReleaseSettleMs,
                                        final FallbackHandler fallbackHandler) {
        Thread openThread = new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_DISPLAY);
                } catch (Throwable ignored) {
                }
                if (postReleaseSettleMs > 0L) {
                    try {
                        Thread.sleep(postReleaseSettleMs);
                    } catch (InterruptedException ignored) {
                        return;
                    }
                }
                if (stopped || !sess.isActive()) return;

                boolean started = openAndStartCamera(sess, cfg, false);
                if (!started && !stopped && sess.isActive()) {
                    try { Thread.sleep(100L); } catch (InterruptedException ignored) { return; }
                    if (!stopped && sess.isActive()) {
                        started = openAndStartCamera(sess, cfg, true);
                    }
                }
                if (!started) {
                    if (!stopped && sess.isActive()) {
                        sess.dumpLogcatNow("vav_cam_start_failed");
                        if (cfg.autoFallback) {
                            triggerFallbackAsync(fallbackHandler, "vav_cam_start_failed");
                        }
                    }
                    return;
                }

                long camStartedMs = SystemClock.uptimeMillis();

                if (cfg.forceFallbackTest) {
                    long attachWaitEnd = SystemClock.uptimeMillis() + 2000L;
                    while (overlayAttachedAtMs == 0L && !stopped && sess.isActive()
                            && SystemClock.uptimeMillis() < attachWaitEnd) {
                        try { Thread.sleep(20L); } catch (InterruptedException ignored) { return; }
                    }
                    try {
                        Thread.sleep(1000L);
                    } catch (InterruptedException ignored) {
                        return;
                    }
                    if (!stopped && sess.isActive()) {
                        sess.addEvent("vav_force_fallback_test");
                        RearCameraHooks.logBoot("VavLiveGl force_fallback_test triggering stock fallback");
                        triggerFallbackAsync(fallbackHandler, "force_fallback_test");
                    }
                    return;
                }

                // Watchdog 1: 350 ms -> reopen Camera(0) in YUY2 if 0 frames arrived
                try {
                    Thread.sleep(RETRY_WAIT_MS);
                } catch (InterruptedException ignored) {
                    return;
                }
                if (stopped || !sess.isActive()) return;

                if (availCount == 0L && !retriedReopen) {
                    retryCameraReopen(sess, cfg, "0frames_" + RETRY_WAIT_MS + "ms");
                }

                // Wait for overlay attachment, black-frame check, and healthy stream flow (>= 20 frames)
                long orphanDeadline = camStartedMs + ORPHAN_ATTACH_TIMEOUT_MS;
                long fallbackDeadline = camStartedMs + FALLBACK_WAIT_MS;
                boolean checkedBlackFrame = false;
                long lastProgressAvail = availCount;
                long lastProgressMs = SystemClock.uptimeMillis();
                while (!stopped && sess.isActive()) {
                    long now = SystemClock.uptimeMillis();
                    long curAvail = availCount;
                    if (curAvail > lastProgressAvail) {
                        lastProgressAvail = curAvail;
                        lastProgressMs = now;
                    }
                    if (curAvail == 0L && now >= fallbackDeadline) {
                        sess.dumpLogcatNow("vav_gl_0frames_3000ms");
                        sess.addEvent("vav_gl_watchdog_0frames_fallback");
                        RearCameraHooks.logBoot("VavLiveGl 0 frames after 3s; triggering stock fallback");
                        if (cfg.autoFallback) {
                            triggerFallbackAsync(fallbackHandler, "vav_gl_0frames_3000ms");
                        }
                        return;
                    }
                    long attachedAt = overlayAttachedAtMs;
                    if (attachedAt > 0L) {
                        if (!checkedBlackFrame && now >= attachedAt + 250L) {
                            checkedBlackFrame = true;
                            if (blackFrameDetected && !retriedReopen) {
                                retryCameraReopen(sess, cfg, "black_frame5");
                                lastProgressAvail = 0L;
                                lastProgressMs = SystemClock.uptimeMillis();
                                fallbackDeadline = lastProgressMs + FALLBACK_WAIT_MS;
                            }
                        }
                        long stallAgeMs = now - Math.max(lastProgressMs, attachedAt);
                        if (curAvail < 20L && stallAgeMs >= 1200L) {
                            if (!retriedReopen) {
                                retryCameraReopen(sess, cfg, "stream_stalled_" + curAvail + "f");
                                lastProgressAvail = 0L;
                                lastProgressMs = SystemClock.uptimeMillis();
                                fallbackDeadline = lastProgressMs + FALLBACK_WAIT_MS;
                            } else if (stallAgeMs >= 2200L) {
                                sess.dumpLogcatNow("vav_gl_stalled_" + curAvail + "f");
                                sess.addEvent("vav_gl_watchdog_stalled_fallback frames=" + curAvail);
                                RearCameraHooks.logBoot("VavLiveGl stream stalled at " + curAvail + " frames; triggering stock fallback");
                                if (cfg.autoFallback) {
                                    triggerFallbackAsync(fallbackHandler, "vav_gl_stalled_" + curAvail + "f");
                                }
                                return;
                            }
                        }
                        if (curAvail >= 20L && checkedBlackFrame) {
                            return;
                        }
                    } else if (now >= orphanDeadline) {
                        sess.addEvent("vav_gl_orphan_timeout");
                        RearCameraHooks.logBoot("VavLiveGl overlay never attached; stopping orphan session");
                        stop();
                        return;
                    }
                    try {
                        Thread.sleep(50L);
                    } catch (InterruptedException ignored) {
                        return;
                    }
                }
            }
        }, "vav-cam-open");
        openThread.setDaemon(true);
        openThread.start();
    }

    private void retryCameraReopen(ProbeSession sess, ProbeSession.Config cfg, String reason) {
        retriedReopen = true;
        sess.perf().markRetryTriggered(SystemClock.uptimeMillis(), reason);
        sess.addEvent("vav_cam_retry_yuy2 reason=" + reason);
        RearCameraHooks.logBoot("VavLiveGl retrying Camera(0) YUY2 reason=" + reason);
        releaseActiveCameraSync();
        try {
            Thread.sleep(RETRY_REOPEN_PAUSE_MS);
        } catch (InterruptedException ignored) {
            return;
        }
        if (!stopped && sess.isActive()) {
            availCount = 0L;
            blackFrameDetected = false;
            VavGlEngine.get().renderer().resetPacer();
            openAndStartCamera(sess, cfg, true);
        }
    }

    private boolean openAndStartCamera(final ProbeSession sess,
                                       ProbeSession.Config cfg, boolean isRetry) {
        synchronized (CAMERA_HW_LOCK) {
            long waitDeadline = SystemClock.uptimeMillis() + 1500L;
            while (cameraClosing && !stopped) {
                long rem = waitDeadline - SystemClock.uptimeMillis();
                if (rem <= 0L) break;
                try { CAMERA_HW_LOCK.wait(rem); } catch (InterruptedException ignored) { return false; }
            }
            if (stopped) return false;

            Camera cam = openWithRetry(cameraId);
            if (cam == null) {
                sess.addEvent("vav_cam_open_null id=" + cameraId);
                return false;
            }
            if (!isRetry) {
                sess.perf().markCam0OpenOk(SystemClock.uptimeMillis());
            }
            synchronized (lock) {
                if (stopped) {
                    try { cam.release(); } catch (Throwable ignored) {}
                    return false;
                }
                activeCamera = cam;
            }

            try {
                cam.setErrorCallback(new Camera.ErrorCallback() {
                    @Override
                    public void onError(int error, Camera camera) {
                        sess.addEvent("vav_cam_err=" + error);
                        RearCameraHooks.logBoot("VavLiveGl Camera error=" + error);
                    }
                });

                Camera.Parameters p = cam.getParameters();
                if (p != null) {
                    boolean changed = applyPreviewParams(p, cam, cfg, sess);
                    if (changed) {
                        p = cam.getParameters();
                    }
                    if (p != null) {
                        Camera.Size sz = p.getPreviewSize();
                        if (sz != null && sz.width > 0 && sz.height > 0) {
                            previewW = sz.width;
                            previewH = sz.height;
                        }
                        int pf = p.getPreviewFormat();
                        if (pf > 0) previewFmt = pf;
                    }
                }
                sess.updateCameraFormat(previewW, previewH, previewFmt);

                SurfaceTexture st;
                synchronized (lock) {
                    long stDeadline = SystemClock.uptimeMillis() + 2000L;
                    while (activeSurfaceTexture == null && !stopped) {
                        long rem = stDeadline - SystemClock.uptimeMillis();
                        if (rem <= 0L) break;
                        try { lock.wait(rem); } catch (InterruptedException ignored) { break; }
                    }
                    st = activeSurfaceTexture;
                }
                if (stopped || st == null) {
                    releaseActiveCameraLocked();
                    return false;
                }

                cam.setPreviewTexture(st);
                final int myGen;
                synchronized (lock) {
                    myGen = this.engineGen;
                }
                boolean winReady = VavGlEngine.get().awaitWindowSurfaceReady(myGen, 1200L);
                if (!winReady && !stopped) {
                    sess.addEvent("vav_cam_win_wait_timeout");
                }
                if (stopped) {
                    releaseActiveCameraLocked();
                    return false;
                }
                cam.startPreview();
                sess.perf().markCam0StartOk(SystemClock.uptimeMillis(), previewFmt, isRetry);
                sess.addEvent(String.format(Locale.US,
                        "vav_cam_startPreview ok id=%d %dx%d fmt=%d retry=%s",
                        cameraId, previewW, previewH, previewFmt, isRetry));
                RearCameraHooks.logBoot("VavLiveGl Camera(" + cameraId + ") started " + previewW + "x" + previewH + " fmt=" + previewFmt);
                return true;
            } catch (Throwable t) {
                sess.addEvent("vav_cam_start_err: " + t);
                RearCameraHooks.logBoot("VavLiveGl startPreview err: " + t);
                releaseActiveCameraLocked();
                return false;
            }
        }
    }

    private Camera openWithRetry(int id) {
        for (int attempt = 0; attempt < 3; attempt++) {
            if (stopped) return null;
            try {
                return Camera.open(id);
            } catch (Throwable t) {
                RearCameraHooks.logBoot("VavLiveGl Camera.open(" + id + ") attempt=" + attempt + " err=" + t);
                try {
                    Thread.sleep(60L);
                } catch (InterruptedException ignored) {
                    return null;
                }
            }
        }
        return null;
    }

    private static boolean applyPreviewParams(Camera.Parameters p, Camera cam,
                                              ProbeSession.Config cfg,
                                              ProbeSession sess) {
        boolean changed = false;
        int[] req = VavCalibration.resolvePreviewSize(cfg.previewSize, SystemInspector.boardPlatform());
        if (req == null) {
            sess.addEvent("vav_size_native_default");
        } else {
            int reqW = req[0];
            int reqH = req[1];
            try {
                Camera.Size cur = p.getPreviewSize();
                if (cur == null || cur.width != reqW || cur.height != reqH) {
                    List<Camera.Size> sizes = p.getSupportedPreviewSizes();
                    boolean ok = false;
                    if (sizes != null) {
                        for (int i = 0; i < sizes.size(); i++) {
                            Camera.Size s = sizes.get(i);
                            if (s.width == reqW && s.height == reqH) {
                                ok = true;
                                break;
                            }
                        }
                    }
                    if (ok) {
                        p.setPreviewSize(reqW, reqH);
                        changed = true;
                        sess.addEvent("vav_set_size=" + reqW + "x" + reqH);
                    }
                }
            } catch (Throwable ignored) {}
        }

        int reqFmt;
        if ("nv21".equals(cfg.previewFormat)) {
            reqFmt = ImageFormat.NV21;
        } else if ("yv12".equals(cfg.previewFormat)) {
            reqFmt = ImageFormat.YV12;
        } else {
            reqFmt = ImageFormat.YUY2;
        }
        try {
            if (p.getPreviewFormat() != reqFmt) {
                List<Integer> fmts = p.getSupportedPreviewFormats();
                if (fmts != null && fmts.contains(Integer.valueOf(reqFmt))) {
                    p.setPreviewFormat(reqFmt);
                    changed = true;
                    sess.addEvent("vav_set_fmt=" + reqFmt);
                }
            }
        } catch (Throwable ignored) {}

        if (changed) {
            try {
                cam.setParameters(p);
            } catch (Throwable t) {
                sess.addEvent("vav_set_params_err=" + t);
            }
        }
        return changed;
    }

    private void releaseActiveCameraSync() {
        synchronized (CAMERA_HW_LOCK) {
            releaseActiveCameraLocked();
        }
    }

    private void releaseActiveCameraLocked() {
        final Camera cam;
        synchronized (lock) {
            cam = activeCamera;
            activeCamera = null;
        }
        if (cam != null) {
            try { cam.stopPreview(); } catch (Throwable ignored) {}
            try { cam.release(); } catch (Throwable ignored) {}
            RearCameraHooks.logBoot("VavLiveGl Camera(" + cameraId + ") released");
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
        }, "vav-live-fb");
        t.setDaemon(true);
        t.start();
    }

    public void stop() {
        final WindowManager wm;
        final SurfaceView sv;
        final ProbeSession sess;
        final SurfaceTexture st;
        final Camera cam;
        final int myGen;
        synchronized (lock) {
            if (stopped) return;
            stopped = true;
            wm = windowManager;
            windowManager = null;
            sv = surfaceView;
            surfaceView = null;
            myGen = engineGen;
            st = activeSurfaceTexture;
            activeSurfaceTexture = null;
            cam = activeCamera;
            activeCamera = null;
            sess = session;
            session = null;
            lock.notifyAll();
        }

        if (sess != null) {
            sess.addEvent(VavGlEngine.get().renderer().pacerStatsEvent(stCbThreadName));
        }

        if (myGen > 0) {
            VavGlEngine.get().cancelSessionWait(myGen);
        }

        if (st != null) {
            try { st.setOnFrameAvailableListener(null); } catch (Throwable ignored) {}
        }

        // Hide view immediately (<16 ms); SurfaceView surfaceDestroyed detaches ONLY windowSurface
        // while keeping SurfaceTexture + EGLContext intact until Camera(0) closes cleanly (174353 invariant).
        if (sv != null) {
            Runnable hideTask = new Runnable() {
                @Override
                public void run() {
                    try {
                        sv.setVisibility(View.INVISIBLE);
                        if (wm == null && sv.getParent() instanceof ViewGroup) {
                            ((ViewGroup) sv.getParent()).removeView(sv);
                        }
                    } catch (Throwable ignored) {}
                }
            };
            if (Looper.myLooper() == Looper.getMainLooper()) {
                hideTask.run();
            } else {
                mainHandler.post(hideTask);
            }
        }

        if (cam != null || st != null || myGen > 0) {
            cameraClosing = true;
            Thread closeThread = new Thread(new Runnable() {
                @Override
                public void run() {
                    synchronized (CAMERA_HW_LOCK) {
                        try {
                            if (cam != null) {
                                try { cam.stopPreview(); } catch (Throwable ignored) {}
                                try { cam.release(); } catch (Throwable ignored) {}
                                RearCameraHooks.logBoot("VavLiveGl Camera(" + cameraId + ") released (async)");
                            }
                            if (myGen > 0) {
                                VavGlEngine.get().endSessionAndReleaseSt(myGen);
                            }
                        } finally {
                            cameraClosing = false;
                            CAMERA_HW_LOCK.notifyAll();
                        }
                    }
                    if (wm != null && sv != null) {
                        mainHandler.post(new Runnable() {
                            @Override
                            public void run() {
                                try {
                                    wm.removeViewImmediate(sv);
                                } catch (Throwable ignored) {
                                    try { wm.removeView(sv); } catch (Throwable ignored2) {}
                                }
                            }
                        });
                    }
                }
            }, "vav-cam-close");
            closeThread.setDaemon(true);
            closeThread.start();
        }
    }
}
