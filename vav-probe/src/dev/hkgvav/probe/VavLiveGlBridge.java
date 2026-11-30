package dev.hkgvav.probe;

import android.content.Context;
import android.graphics.ImageFormat;
import android.graphics.PixelFormat;
import android.graphics.SurfaceTexture;
import android.hardware.Camera;
import android.opengl.GLSurfaceView;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicBoolean;
import javax.microedition.khronos.egl.EGL10;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.egl.EGLDisplay;

/**
 * Zero-copy Camera(0) -> SurfaceTexture -> Mali GLES 2.0 split-screen Virtual Around View bridge (v0.5.0).
 * Optimizations:
 *  - Direct GLSurfaceView added to WindowManager (RGB_565, depth=0, stencil=0, no FrameLayout/TextView overdraw).
 *  - Parallel Camera(0) open overlapping with EGL/GL shader initialization.
 *  - CAMERA_HW_LOCK serialization + instant async close on stop().
 */
@SuppressWarnings("deprecation")
public final class VavLiveGlBridge {
    private static final int TYPE_REAR_CAMERA_OVERLAY = 2035;
    private static final int TYPE_SPLIT_FLOATING_OVERLAY = 2045;
    private static final int TYPE_FLOATING_OVERLAY = 2046;

    private static final long POST_RELEASE_SETTLE_MS = 35L;
    private static final long RETRY_WAIT_MS = 600L;
    private static final long RETRY_REOPEN_PAUSE_MS = 80L;
    private static final long FALLBACK_WAIT_MS = 3000L;

    private static final Object CAMERA_HW_LOCK = new Object();
    private static volatile boolean cameraClosing;

    public interface FallbackHandler {
        void onFallback(String reason);
    }

    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final Object lock = new Object();

    private ProbeSession session;
    private WindowManager windowManager;
    private GLSurfaceView glView;
    private VavGlRenderer renderer;
    private HandlerThread callbackThread;
    private Handler callbackHandler;
    private SurfaceTexture activeSurfaceTexture;
    private Camera activeCamera;

    private volatile boolean stopped;
    private volatile boolean fallbackInvoked;
    private volatile long availCount;
    private volatile boolean blackFrameDetected;
    private volatile boolean retriedNv21;
    private volatile String stCbThreadName = "none";
    private final AtomicBoolean consumeQueued = new AtomicBoolean(false);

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

    public boolean start(final Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                         int stockOverlayX, int stockOverlayY,
                         final FallbackHandler fallbackHandler) {
        if (ctx == null || sess == null) {
            return false;
        }
        this.session = sess;
        this.stopped = false;
        this.fallbackInvoked = false;
        this.availCount = 0L;
        this.blackFrameDetected = false;
        this.retriedNv21 = false;
        this.stCbThreadName = "none";
        this.consumeQueued.set(false);

        HandlerThread cbThread = new HandlerThread("vav-st-cb", android.os.Process.THREAD_PRIORITY_DISPLAY);
        cbThread.start();
        Handler cbHandler = new Handler(cbThread.getLooper());
        synchronized (lock) {
            if (this.callbackThread != null) {
                try {
                    this.callbackThread.quit();
                } catch (Throwable ignored) {}
            }
            this.callbackThread = cbThread;
            this.callbackHandler = cbHandler;
        }

        final boolean fullscreen = "fullscreen_split".equals(cfg.layoutMode);
        final int ovX = fullscreen ? 0 : (stockOverlayX >= 0 ? stockOverlayX : 140);
        final int ovY = fullscreen ? 0 : (stockOverlayY >= 0 ? stockOverlayY : 0);
        final int ovW = 1920 - ovX; // 1780 (1140+640) or 1920 (1280+640)
        final int ovH = 720;

        sess.setActiveCallbackKind("vav_live_gl");

        // Launch Camera(0) open in parallel with WindowManager + EGL/GL initialization.
        launchCameraOpenThread(sess, cfg, fallbackHandler);

        Runnable createTask = new Runnable() {
            @Override
            public void run() {
                createOverlayOnMain(ctx, sess, cfg, ovX, ovY, ovW, ovH, fallbackHandler);
            }
        };
        if (Looper.myLooper() == Looper.getMainLooper()) {
            createTask.run();
        } else {
            mainHandler.post(createTask);
        }
        return true;
    }

    private void createOverlayOnMain(Context ctx, final ProbeSession sess, final ProbeSession.Config cfg,
                                     final int ovX, final int ovY, final int ovW, final int ovH,
                                     final FallbackHandler fallbackHandler) {
        if (stopped) return;
        try {
            WindowManager wm = (WindowManager) ctx.getSystemService(Context.WINDOW_SERVICE);
            if (wm == null) {
                sess.addEvent("vav_overlay_wm_null");
                if (cfg.autoFallback) triggerFallbackAsync(fallbackHandler, "vav_wm_null");
                return;
            }

            final GLSurfaceView gv = new GLSurfaceView(ctx);
            gv.setEGLContextClientVersion(2);
            gv.setEGLConfigChooser(new FastRgb565ConfigChooser());
            gv.getHolder().setFormat(PixelFormat.RGB_565);
            gv.setZOrderOnTop(true);

            final Handler cbHandler;
            synchronized (lock) {
                cbHandler = this.callbackHandler;
            }
            final Runnable consumeTask = new Runnable() {
                @Override
                public void run() {
                    consumeQueued.set(false);
                    if (stopped) return;
                    VavGlRenderer rnd = renderer;
                    if (rnd == null || rnd.hasLatchedFrame()) return;
                    boolean shouldRender = rnd.consumeQueuedFrameOnGlThread();
                    if (shouldRender && !stopped) {
                        gv.requestRender();
                    } else if (!stopped && rnd.pendingFrameCount() > 0) {
                        if (consumeQueued.compareAndSet(false, true)) {
                            gv.queueEvent(this);
                        }
                    }
                }
            };
            final VavGlRenderer r = new VavGlRenderer(ctx, sess.odometry(), sess, cbHandler, new VavGlRenderer.Callbacks() {
                @Override
                public void onSurfaceTextureReady(final SurfaceTexture st) {
                    st.setOnFrameAvailableListener(new SurfaceTexture.OnFrameAvailableListener() {
                        @Override
                        public void onFrameAvailable(SurfaceTexture surfaceTexture) {
                            long nowMs = SystemClock.uptimeMillis();
                            if ("none".equals(stCbThreadName)) {
                                stCbThreadName = Thread.currentThread().getName();
                            }
                            VavGlRenderer rnd = renderer;
                            int prevPending = (rnd != null) ? rnd.markFrameArrived() : 0;
                            sess.perf().onFrameArrival(prevPending >= 2, nowMs);
                            long c = ++availCount;
                            if (c == 1L) {
                                sess.perf().markFirstAvail(nowMs, retriedNv21);
                                sess.addEvent("vav_gl_first_frame stCb=" + stCbThreadName);
                            }
                            if (!stopped && consumeQueued.compareAndSet(false, true)) {
                                gv.queueEvent(consumeTask);
                            }
                        }
                    });
                    synchronized (lock) {
                        activeSurfaceTexture = st;
                        lock.notifyAll();
                    }
                    if (!stopped) gv.requestRender();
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
                public void onPendingConsumeNeeded() {
                    if (!stopped && consumeQueued.compareAndSet(false, true)) {
                        gv.queueEvent(consumeTask);
                    }
                }

                @Override
                public void onGlError(String detail) {
                    RearCameraHooks.logBoot("VavGlRenderer err: " + detail);
                    if (cfg.autoFallback) {
                        triggerFallbackAsync(fallbackHandler, "vav_gl_err");
                    }
                }
            });
            gv.setRenderer(r);
            gv.setRenderMode(GLSurfaceView.RENDERMODE_WHEN_DIRTY);

            int reqType = "above_split".equals(cfg.overlayLayer)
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
            addOverlayWithFallback(wm, gv, lp, sess);

            synchronized (lock) {
                this.windowManager = wm;
                this.glView = gv;
                this.renderer = r;
            }
            sess.addEvent("vav_overlay_added " + ovW + "x" + ovH + "@" + ovX + "," + ovY + " ty=" + lp.type);
        } catch (Throwable t) {
            sess.addEvent("vav_overlay_err: " + t);
            RearCameraHooks.logBoot("VavLive overlay err: " + t);
            if (cfg.autoFallback) {
                triggerFallbackAsync(fallbackHandler, "vav_overlay_err");
            }
        }
    }

    private static void addOverlayWithFallback(WindowManager wm, GLSurfaceView gv,
                                               WindowManager.LayoutParams lp, ProbeSession sess) {
        int[] order = (lp.type == TYPE_SPLIT_FLOATING_OVERLAY)
                ? new int[]{TYPE_SPLIT_FLOATING_OVERLAY, TYPE_FLOATING_OVERLAY, TYPE_REAR_CAMERA_OVERLAY, WindowManager.LayoutParams.TYPE_SYSTEM_OVERLAY}
                : new int[]{TYPE_REAR_CAMERA_OVERLAY, WindowManager.LayoutParams.TYPE_SYSTEM_OVERLAY};
        Throwable lastErr = null;
        for (int i = 0; i < order.length; i++) {
            lp.type = order[i];
            try {
                wm.addView(gv, lp);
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
                                        final FallbackHandler fallbackHandler) {
        Thread openThread = new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    Thread.sleep(POST_RELEASE_SETTLE_MS);
                } catch (InterruptedException ignored) {
                    return;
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

                if (cfg.forceFallbackTest) {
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

                // Watchdog 1: 600 ms -> retry Camera(0) with NV21 if 0 frames or black
                try {
                    Thread.sleep(RETRY_WAIT_MS);
                } catch (InterruptedException ignored) {
                    return;
                }
                if (stopped || !sess.isActive()) return;

                if ((availCount == 0L || blackFrameDetected) && !retriedNv21) {
                    retriedNv21 = true;
                    String why = (availCount == 0L) ? "0frames_600ms" : "black_frame5";
                    sess.perf().markRetryTriggered(SystemClock.uptimeMillis(), why);
                    sess.addEvent("vav_cam_retry_nv21 reason=" + why);
                    RearCameraHooks.logBoot("VavLiveGl retrying Camera(0) NV21 reason=" + why);
                    releaseActiveCameraSync();
                    try {
                        Thread.sleep(RETRY_REOPEN_PAUSE_MS);
                    } catch (InterruptedException ignored) {
                        return;
                    }
                    if (!stopped && sess.isActive()) {
                        availCount = 0L;
                        blackFrameDetected = false;
                        consumeQueued.set(false);
                        VavGlRenderer rnd = renderer;
                        if (rnd != null) rnd.resetPacer();
                        openAndStartCamera(sess, cfg, true);
                    }
                }

                // Watchdog 2: remaining wait to 3000 ms -> fallback to stock Direct Display if still 0 frames
                long rem = Math.max(400L, FALLBACK_WAIT_MS - RETRY_WAIT_MS);
                try {
                    Thread.sleep(rem);
                } catch (InterruptedException ignored) {
                    return;
                }
                if (stopped || !sess.isActive()) return;

                if (availCount == 0L) {
                    sess.dumpLogcatNow("vav_gl_0frames_3000ms");
                    sess.addEvent("vav_gl_watchdog_0frames_fallback");
                    RearCameraHooks.logBoot("VavLiveGl 0 frames after 3s; triggering stock fallback");
                    if (cfg.autoFallback) {
                        triggerFallbackAsync(fallbackHandler, "vav_gl_0frames_3000ms");
                    }
                }
            }
        }, "vav-cam-open");
        openThread.setDaemon(true);
        openThread.start();
    }

    private boolean openAndStartCamera(final ProbeSession sess,
                                       ProbeSession.Config cfg, boolean forceNv21) {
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
            if (!forceNv21) {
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
                    boolean changed = applyPreviewParams(p, cam, cfg, forceNv21, sess);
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
                cam.startPreview();
                sess.perf().markCam0StartOk(SystemClock.uptimeMillis(), previewFmt, forceNv21);
                sess.addEvent(String.format(Locale.US,
                        "vav_cam_startPreview ok id=%d %dx%d fmt=%d nv21Retry=%s",
                        cameraId, previewW, previewH, previewFmt, forceNv21));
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
                                              ProbeSession.Config cfg, boolean forceNv21,
                                              ProbeSession sess) {
        boolean changed = false;
        String prefSize = cfg.previewSize;
        if (prefSize != null && !"default".equals(prefSize)) {
            int reqW = 720;
            int reqH = 480;
            if ("1280x720".equals(prefSize)) {
                reqW = 1280;
                reqH = 720;
            } else if ("640x480".equals(prefSize)) {
                reqW = 640;
                reqH = 480;
            } else if ("800x480".equals(prefSize)) {
                reqW = 800;
                reqH = 480;
            }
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

        int reqFmt = -1;
        if (forceNv21 || "nv21".equals(cfg.previewFormat)) {
            reqFmt = ImageFormat.NV21;
        } else if ("yv12".equals(cfg.previewFormat)) {
            reqFmt = ImageFormat.YV12;
        } else if ("yuy2".equals(cfg.previewFormat)) {
            reqFmt = ImageFormat.YUY2;
        }
        if (reqFmt > 0) {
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
        }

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
        final GLSurfaceView gv;
        final VavGlRenderer rnd;
        final ProbeSession sess;
        final HandlerThread cbThread;
        final SurfaceTexture st;
        final Camera cam;
        synchronized (lock) {
            if (stopped) return;
            stopped = true;
            wm = windowManager;
            windowManager = null;
            gv = glView;
            glView = null;
            rnd = renderer;
            renderer = null;
            cbThread = callbackThread;
            callbackThread = null;
            callbackHandler = null;
            st = activeSurfaceTexture;
            activeSurfaceTexture = null;
            cam = activeCamera;
            activeCamera = null;
            sess = session;
            session = null;
            lock.notifyAll();
        }

        if (sess != null && rnd != null) {
            sess.addEvent(rnd.pacerStatsEvent(stCbThreadName));
        }

        if (st != null) {
            try { st.setOnFrameAvailableListener(null); } catch (Throwable ignored) {}
        }

        // Hide view immediately (<16 ms) while keeping SurfaceTexture alive until Camera(0) closes cleanly.
        if (gv != null) {
            Runnable hideTask = new Runnable() {
                @Override
                public void run() {
                    try {
                        gv.setVisibility(View.INVISIBLE);
                    } catch (Throwable ignored) {}
                }
            };
            if (Looper.myLooper() == Looper.getMainLooper()) {
                hideTask.run();
            } else {
                mainHandler.post(hideTask);
            }
        }

        if (cam != null) {
            cameraClosing = true;
        }
        if (cam != null || gv != null || st != null || cbThread != null) {
            Thread closeThread = new Thread(new Runnable() {
                @Override
                public void run() {
                    if (cam != null) {
                        synchronized (CAMERA_HW_LOCK) {
                            try {
                                try { cam.stopPreview(); } catch (Throwable ignored) {}
                                try { cam.release(); } catch (Throwable ignored) {}
                                RearCameraHooks.logBoot("VavLiveGl Camera(" + cameraId + ") released (async)");
                            } finally {
                                cameraClosing = false;
                                CAMERA_HW_LOCK.notifyAll();
                            }
                        }
                    }
                    if (gv != null) {
                        try { gv.onPause(); } catch (Throwable ignored) {}
                    }
                    if (st != null) {
                        try { st.release(); } catch (Throwable ignored) {}
                    }
                    if (cbThread != null) {
                        try {
                            cbThread.quitSafely();
                        } catch (Throwable ignored) {
                            try { cbThread.quit(); } catch (Throwable ignored2) {}
                        }
                    }
                    if (wm != null && gv != null) {
                        mainHandler.post(new Runnable() {
                            @Override
                            public void run() {
                                try {
                                    wm.removeViewImmediate(gv);
                                } catch (Throwable ignored) {
                                    try { wm.removeView(gv); } catch (Throwable ignored2) {}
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

    private static final class FastRgb565ConfigChooser implements GLSurfaceView.EGLConfigChooser {
        @Override
        public EGLConfig chooseConfig(EGL10 egl, EGLDisplay display) {
            int[][] specs = new int[][]{
                    {
                            EGL10.EGL_RED_SIZE, 5,
                            EGL10.EGL_GREEN_SIZE, 6,
                            EGL10.EGL_BLUE_SIZE, 5,
                            EGL10.EGL_ALPHA_SIZE, 0,
                            EGL10.EGL_DEPTH_SIZE, 0,
                            EGL10.EGL_STENCIL_SIZE, 0,
                            EGL10.EGL_RENDERABLE_TYPE, 4,
                            EGL10.EGL_NONE
                    },
                    {
                            EGL10.EGL_RED_SIZE, 8,
                            EGL10.EGL_GREEN_SIZE, 8,
                            EGL10.EGL_BLUE_SIZE, 8,
                            EGL10.EGL_ALPHA_SIZE, 0,
                            EGL10.EGL_DEPTH_SIZE, 0,
                            EGL10.EGL_STENCIL_SIZE, 0,
                            EGL10.EGL_RENDERABLE_TYPE, 4,
                            EGL10.EGL_NONE
                    },
                    {
                            EGL10.EGL_RED_SIZE, 8,
                            EGL10.EGL_GREEN_SIZE, 8,
                            EGL10.EGL_BLUE_SIZE, 8,
                            EGL10.EGL_ALPHA_SIZE, 8,
                            EGL10.EGL_DEPTH_SIZE, 0,
                            EGL10.EGL_STENCIL_SIZE, 0,
                            EGL10.EGL_RENDERABLE_TYPE, 4,
                            EGL10.EGL_NONE
                    },
                    {
                            EGL10.EGL_RENDERABLE_TYPE, 4,
                            EGL10.EGL_NONE
                    }
            };
            int[] numCfg = new int[1];
            EGLConfig[] configs = new EGLConfig[1];
            for (int i = 0; i < specs.length; i++) {
                if (egl.eglChooseConfig(display, specs[i], configs, 1, numCfg)
                        && numCfg[0] > 0 && configs[0] != null) {
                    return configs[0];
                }
            }
            throw new IllegalStateException("No ES2 EGLConfig found");
        }
    }
}
