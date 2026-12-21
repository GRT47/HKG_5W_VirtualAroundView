package dev.hkgvav.probe;

import android.content.Context;
import android.graphics.PixelFormat;
import android.graphics.Rect;
import android.graphics.SurfaceTexture;
import android.opengl.EGL14;
import android.opengl.EGLConfig;
import android.opengl.EGLContext;
import android.opengl.EGLDisplay;
import android.opengl.EGLSurface;
import android.opengl.GLES20;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Process;
import android.os.SystemClock;
import android.view.SurfaceHolder;
import java.nio.ByteBuffer;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

/**
 * Persistent EGL14 + GPU resource owner for Virtual Around View (P3 + FBO video recording).
 * Eliminates per-session EGL context creation and GLSL shader compilation (~430-1550 ms),
 * provides a 1x1 Pbuffer surface for early Camera(0) capture at RearCamera.open(),
 * and feeds an optional VavVideoRecorder via offscreen FBO + glReadPixels.
 */
public final class VavGlEngine {
    private static final int WINDOW_AND_PBUFFER = EGL14.EGL_WINDOW_BIT | EGL14.EGL_PBUFFER_BIT;
    private static final int[] EMPTY_ATTRIBS = new int[] { EGL14.EGL_NONE };

    private static final VavGlEngine INSTANCE = new VavGlEngine();

    public static VavGlEngine get() {
        return INSTANCE;
    }

    private static final class PendingBind {
        final int gen;
        final Context ctx;
        final OdometryTracker odom;
        final ProbeSession sess;
        final VavGlRenderer.Callbacks cb;

        PendingBind(int gen, Context ctx, OdometryTracker odom, ProbeSession sess, VavGlRenderer.Callbacks cb) {
            this.gen = gen;
            this.ctx = ctx;
            this.odom = odom;
            this.sess = sess;
            this.cb = cb;
        }
    }

    private final Object stateLock = new Object();
    private final VavGlRenderer renderer = new VavGlRenderer();

    private HandlerThread cbThread;
    private Handler cbHandler;
    private Thread engineThread;
    private volatile boolean threadsStarted;

    private Context prewarmCtx;
    private boolean prewarmRequested;
    private boolean prewarmDone;

    private int sessionGen;
    private boolean sessionActive;
    private PendingBind pendingBind;
    private boolean wantEarlySt;

    private SurfaceHolder pendingHolder;
    private int pendingViewW = 1780;
    private int pendingViewH = 720;
    private boolean windowSurfaceDirty;
    private boolean windowSurfaceReady;
    private boolean viewportDirty;

    private boolean windowDestroyRequested;
    private SurfaceHolder destroyHolder;
    private CountDownLatch windowDestroyLatch;

    private boolean endSessionRequested;
    private int endSessionTargetGen;
    private CountDownLatch endSessionLatch;

    private boolean recordVideoWanted;
    private boolean recorderStartDispatched;
    private VavVideoRecorder pendingRecorder;
    private int pendingRecorderGen = -1;

    private boolean hasWork;

    // Single-context EGL14 + recorder state — mutated only on engineThread.
    private EGLDisplay eglDisplay = EGL14.EGL_NO_DISPLAY;
    private EGLConfig eglConfig;
    private EGLContext eglContext = EGL14.EGL_NO_CONTEXT;
    private EGLSurface pbufferSurface = EGL14.EGL_NO_SURFACE;
    private EGLSurface windowSurface = EGL14.EGL_NO_SURFACE;
    private VavVideoRecorder activeRecorder;

    private EGLSurface currentSurface = EGL14.EGL_NO_SURFACE;
    private SurfaceHolder currentAttachedHolder;
    private volatile boolean eglHasRgb565 = true;
    private boolean glResourcesReady;
    private int boundGen;
    private boolean recFboPending;
    private long recFboPtsNs;

    private VavGlEngine() {
    }

    public VavGlRenderer renderer() {
        return renderer;
    }

    public int preferredPixelFormat() {
        return eglHasRgb565 ? PixelFormat.RGB_565 : PixelFormat.RGBA_8888;
    }

    public void prewarmAsync(Context ctx) {
        if (ctx == null) return;
        synchronized (stateLock) {
            ensureThreadsLocked();
            if (!prewarmDone) {
                prewarmCtx = ctx;
                prewarmRequested = true;
                hasWork = true;
                stateLock.notifyAll();
            }
        }
    }

    public int beginSession(Context ctx, OdometryTracker odom, ProbeSession sess, VavGlRenderer.Callbacks cb) {
        VavVideoRecorder stalePending;
        int gen;
        synchronized (stateLock) {
            ensureThreadsLocked();
            sessionGen++;
            gen = sessionGen;
            sessionActive = true;
            pendingBind = new PendingBind(gen, ctx, odom, sess, cb);
            wantEarlySt = true;
            pendingHolder = null;
            windowSurfaceDirty = false;
            windowSurfaceReady = false;
            viewportDirty = false;
            endSessionRequested = false;
            endSessionLatch = null;
            recordVideoWanted = (sess != null && sess.config().recordVideo);
            recorderStartDispatched = false;
            stalePending = pendingRecorder;
            pendingRecorder = null;
            pendingRecorderGen = -1;
            hasWork = true;
            stateLock.notifyAll();
        }
        if (stalePending != null) {
            stalePending.abortAsync("superseded");
        }
        return gen;
    }

    public void onWindowSurfaceCreated(int gen, SurfaceHolder holder) {
        if (holder == null) return;
        int w = 0;
        int h = 0;
        try {
            Rect frame = holder.getSurfaceFrame();
            if (frame != null) {
                w = frame.width();
                h = frame.height();
            }
        } catch (Throwable ignored) {
        }
        synchronized (stateLock) {
            if (!sessionActive || gen != sessionGen) return;
            pendingHolder = holder;
            if (w > 0 && h > 0) {
                pendingViewW = w;
                pendingViewH = h;
            }
            windowSurfaceDirty = true;
            hasWork = true;
            stateLock.notifyAll();
        }
    }

    public void onWindowSurfaceChanged(int gen, SurfaceHolder holder, int w, int h) {
        synchronized (stateLock) {
            if (!sessionActive || gen != sessionGen) return;
            if (holder != null && pendingHolder == null) {
                pendingHolder = holder;
                windowSurfaceDirty = true;
            }
            if (w > 0 && h > 0) {
                pendingViewW = w;
                pendingViewH = h;
                viewportDirty = true;
            }
            hasWork = true;
            stateLock.notifyAll();
        }
    }

    /**
     * Synchronously detaches ONLY the View's EGL window surface when Android destroys the SurfaceHolder,
     * preserving SurfaceTexture and EGLContext until Camera(0) releases cleanly (174353 invariant).
     */
    public void onWindowSurfaceDestroyed(int gen, SurfaceHolder holder) {
        final CountDownLatch latch;
        synchronized (stateLock) {
            if (gen == sessionGen) {
                if (holder == null || pendingHolder == holder) {
                    pendingHolder = null;
                    windowSurfaceDirty = false;
                }
            }
            if (!threadsStarted) return;
            latch = new CountDownLatch(1);
            destroyHolder = holder;
            windowDestroyLatch = latch;
            windowDestroyRequested = true;
            hasWork = true;
            stateLock.notifyAll();
        }
        try {
            latch.await(250L, TimeUnit.MILLISECONDS);
        } catch (InterruptedException ignored) {
        }
    }

    public void notifyFrameAvailable(int gen) {
        synchronized (stateLock) {
            if (!sessionActive || gen != sessionGen) return;
            hasWork = true;
            stateLock.notifyAll();
        }
    }

    /**
     * Releases the session's SurfaceTexture, recorder, and window surface AFTER Camera(0) is closed,
     * keeping the persistent EGLContext, shader programs, world FBO, and static textures alive.
     */
    public void endSessionAndReleaseSt(int gen) {
        final CountDownLatch latch;
        VavVideoRecorder stalePending = null;
        synchronized (stateLock) {
            if (!threadsStarted) return;
            if (gen == sessionGen) {
                sessionActive = false;
                pendingBind = null;
                wantEarlySt = false;
                pendingHolder = null;
                windowSurfaceDirty = false;
                windowSurfaceReady = false;
                viewportDirty = false;
                recordVideoWanted = false;
                if (pendingRecorder != null) {
                    stalePending = pendingRecorder;
                    pendingRecorder = null;
                    pendingRecorderGen = -1;
                }
            }
            latch = new CountDownLatch(1);
            endSessionTargetGen = gen;
            endSessionLatch = latch;
            endSessionRequested = true;
            hasWork = true;
            stateLock.notifyAll();
        }
        if (stalePending != null) {
            stalePending.abortAsync("session_end");
        }
        try {
            latch.await(500L, TimeUnit.MILLISECONDS);
        } catch (InterruptedException ignored) {
        }
    }

    /**
     * Blocks camera startup until the overlay Window SurfaceView EGLSurface is attached and current,
     * avoiding Mali-400 Pbuffer BufferQueue stalls on KitKat when frames arrive pre-window.
     */
    public boolean awaitWindowSurfaceReady(int gen, long timeoutMs) {
        long deadline = SystemClock.uptimeMillis() + Math.max(0L, timeoutMs);
        synchronized (stateLock) {
            while (!windowSurfaceReady && sessionActive && gen == sessionGen) {
                long rem = deadline - SystemClock.uptimeMillis();
                if (rem <= 0L) {
                    return windowSurfaceReady && sessionActive && gen == sessionGen;
                }
                try {
                    stateLock.wait(rem);
                } catch (InterruptedException ignored) {
                    return windowSurfaceReady && sessionActive && gen == sessionGen;
                }
            }
            return windowSurfaceReady && sessionActive && gen == sessionGen;
        }
    }

    /**
     * Wakes any thread blocked in awaitWindowSurfaceReady() immediately when a session stops.
     */
    public void cancelSessionWait(int gen) {
        synchronized (stateLock) {
            if (gen == sessionGen) {
                sessionActive = false;
                stateLock.notifyAll();
            }
        }
    }

    private void onRecorderPrepared(int targetGen, VavVideoRecorder rec) {
        if (rec == null) return;
        VavVideoRecorder displaced = null;
        boolean accepted;
        synchronized (stateLock) {
            if (!sessionActive || targetGen != sessionGen || !recordVideoWanted) {
                accepted = false;
            } else {
                displaced = pendingRecorder;
                pendingRecorder = rec;
                pendingRecorderGen = targetGen;
                accepted = true;
                hasWork = true;
                stateLock.notifyAll();
            }
        }
        if (displaced != null) {
            displaced.abortAsync("displaced");
        }
        if (!accepted) {
            rec.abortAsync("stale_session");
        }
    }

    private void launchRecorderInit(final int targetGen, final ProbeSession sess) {
        Thread recInitThread = new Thread(new Runnable() {
            @Override
            public void run() {
                VavVideoRecorder rec = VavVideoRecorder.createAndPrepare(sess);
                if (rec != null) {
                    onRecorderPrepared(targetGen, rec);
                }
            }
        }, "vav-rec-init");
        recInitThread.setPriority(Thread.MIN_PRIORITY + 2);
        recInitThread.setDaemon(true);
        recInitThread.start();
    }

    private void ensureThreadsLocked() {
        if (threadsStarted) return;
        threadsStarted = true;

        cbThread = new HandlerThread("vav-st-cb", Process.THREAD_PRIORITY_URGENT_DISPLAY);
        cbThread.setDaemon(true);
        cbThread.start();
        cbHandler = new Handler(cbThread.getLooper());

        engineThread = new Thread(new Runnable() {
            @Override
            public void run() {
                runLoop();
            }
        }, "vav-gl-engine");
        engineThread.setDaemon(true);
        engineThread.start();
    }

    private void runLoop() {
        try {
            Process.setThreadPriority(Process.THREAD_PRIORITY_URGENT_DISPLAY);
        } catch (Throwable ignored) {
            try {
                Process.setThreadPriority(Process.THREAD_PRIORITY_DISPLAY);
            } catch (Throwable ignored2) {
            }
        }

        while (true) {
            boolean doEnd = false;
            CountDownLatch endLatch = null;
            int endGen = -1;

            boolean doWinDestroy = false;
            CountDownLatch winDestroyLatch = null;
            SurfaceHolder winDestroyHolder = null;

            PendingBind bind = null;
            Context pwCtx = null;
            boolean doPrewarm = false;
            boolean doEarlySt = false;
            boolean doWinAttach = false;
            SurfaceHolder attachHolder = null;
            int attachW = 0;
            int attachH = 0;
            VavVideoRecorder attachRec = null;
            int attachRecGen = -1;
            boolean doViewport = false;
            int vpW = 0;
            int vpH = 0;
            boolean activeNow = false;
            int activeGen = 0;

            synchronized (stateLock) {
                if (endSessionRequested) {
                    doEnd = true;
                    endLatch = endSessionLatch;
                    endGen = endSessionTargetGen;
                    endSessionRequested = false;
                    endSessionLatch = null;
                } else if (windowDestroyRequested) {
                    doWinDestroy = true;
                    winDestroyLatch = windowDestroyLatch;
                    winDestroyHolder = destroyHolder;
                    windowDestroyRequested = false;
                    windowDestroyLatch = null;
                    destroyHolder = null;
                } else if (pendingBind != null) {
                    bind = pendingBind;
                    pendingBind = null;
                } else if (prewarmRequested && !prewarmDone) {
                    doPrewarm = true;
                    pwCtx = prewarmCtx;
                    prewarmRequested = false;
                } else if (wantEarlySt && sessionActive) {
                    doEarlySt = true;
                    wantEarlySt = false;
                    activeGen = sessionGen;
                } else if (windowSurfaceDirty && sessionActive && pendingHolder != null) {
                    doWinAttach = true;
                    attachHolder = pendingHolder;
                    attachW = pendingViewW;
                    attachH = pendingViewH;
                    windowSurfaceDirty = false;
                    viewportDirty = false;
                    activeGen = sessionGen;
                } else if (pendingRecorder != null) {
                    attachRec = pendingRecorder;
                    attachRecGen = pendingRecorderGen;
                    pendingRecorder = null;
                    pendingRecorderGen = -1;
                } else if (viewportDirty && sessionActive) {
                    doViewport = true;
                    vpW = pendingViewW;
                    vpH = pendingViewH;
                    viewportDirty = false;
                    activeGen = sessionGen;
                } else {
                    activeNow = sessionActive;
                    activeGen = sessionGen;
                    boolean hasFrameWork = activeNow
                            && renderer.surfaceTexture() != null
                            && renderer.pendingFrameCount() > 0
                            && (windowSurface != EGL14.EGL_NO_SURFACE || pbufferSurface != EGL14.EGL_NO_SURFACE);
                    if (!hasFrameWork) {
                        hasWork = false;
                        while (!hasWork) {
                            try {
                                stateLock.wait();
                            } catch (InterruptedException ignored) {
                            }
                        }
                        continue;
                    }
                }
            }

            if (doEnd) {
                try {
                    if (endGen == boundGen) {
                        detachEncoderOnGlThread("session_end");
                        makeAnyContextCurrentOnGlThread();
                        renderer.releaseSessionSurfaceTexture();
                        detachWindowSurfaceOnGlThread();
                        renderer.unbindSession();
                        unbindCurrentOnGlThread();
                    }
                } catch (Throwable t) {
                    RearCameraHooks.logBoot("VavGlEngine endSession err: " + t);
                } finally {
                    if (endLatch != null) endLatch.countDown();
                }
                continue;
            }

            if (doWinDestroy) {
                try {
                    if (winDestroyHolder == null || winDestroyHolder == currentAttachedHolder) {
                        detachWindowSurfaceOnGlThread();
                    }
                } catch (Throwable ignored) {
                } finally {
                    if (winDestroyLatch != null) winDestroyLatch.countDown();
                }
                continue;
            }

            if (bind != null) {
                try {
                    detachEncoderOnGlThread("rebind");
                    if (renderer.surfaceTexture() != null) {
                        makeAnyContextCurrentOnGlThread();
                        renderer.releaseSessionSurfaceTexture();
                    }
                    detachWindowSurfaceOnGlThread();
                    renderer.bindSession(bind.ctx, bind.odom, bind.sess, bind.cb);
                    boundGen = bind.gen;
                } catch (Throwable t) {
                    RearCameraHooks.logBoot("VavGlEngine bindSession err: " + t);
                }
                continue;
            }

            if (doPrewarm) {
                try {
                    VavMesh.forProfileAndPitch(CalibrationOverride.loadCached(SystemInspector.detectVehicleProfile()), VavCalibration.DEFAULT_PITCH_OFFSET_DEG);
                    VavGlRenderer.ensureStaticAssets(pwCtx);
                    boolean eglOk = ensureEglInitializedOnGlThread();
                    boolean didGl = false;
                    String glRendererName = "na";
                    if (eglOk && pbufferSurface != EGL14.EGL_NO_SURFACE
                            && makeCurrentOnGlThread(pbufferSurface)) {
                        if (!glResourcesReady) {
                            renderer.initGlResourcesOnGlThread(pwCtx, null);
                            glResourcesReady = true;
                        }
                        glRendererName = String.valueOf(GLES20.glGetString(GLES20.GL_RENDERER));
                        didGl = true;
                        unbindCurrentOnGlThread();
                    }
                    synchronized (stateLock) {
                        prewarmDone = true;
                    }
                    RearCameraHooks.logBoot("VavGlEngine prewarm ok (eglPrewarm=" + didGl
                            + " rgb565=" + eglHasRgb565
                            + " oemCar=" + VavGlRenderer.isOemCarCached()
                            + " renderer=" + glRendererName + ")");
                } catch (Throwable t) {
                    synchronized (stateLock) {
                        prewarmDone = true;
                    }
                    RearCameraHooks.logBoot("VavGlEngine prewarm err: " + t);
                }
                continue;
            }

            if (doEarlySt) {
                try {
                    if (ensureEglInitializedOnGlThread() && pbufferSurface != EGL14.EGL_NO_SURFACE
                            && makeCurrentOnGlThread(pbufferSurface)) {
                        boolean reused = glResourcesReady;
                        if (!glResourcesReady) {
                            renderer.initGlResourcesOnGlThread(renderer.appContext(), renderer.currentSession());
                            glResourcesReady = true;
                        }
                        SurfaceTexture st = renderer.createSessionSurfaceTextureOnGlThread(cbHandler, reused);
                        synchronized (stateLock) {
                            prewarmDone = true;
                        }
                        if (st != null && isGenActive(activeGen)) {
                            renderer.notifySurfaceTextureReady(st);
                        }
                    }
                } catch (Throwable t) {
                    RearCameraHooks.logBoot("VavGlEngine earlySt err: " + t);
                    renderer.notifyGlError("vav_gl_early_st_err: " + t);
                }
                continue;
            }

            if (doWinAttach) {
                handleWindowAttach(activeGen, attachHolder, attachW, attachH);
                continue;
            }

            if (attachRec != null) {
                if (!isGenActive(attachRecGen)) {
                    attachRec.abortAsync("gen_mismatch");
                } else {
                    attachRecorderOnGlThread(attachRec);
                }
                continue;
            }

            if (doViewport) {
                renderer.onViewportChanged(vpW, vpH);
                if (windowSurface != EGL14.EGL_NO_SURFACE && makeCurrentOnGlThread(windowSurface)) {
                    if (renderer.hasEverReceivedFrame() || renderer.hasLatchedFrame()) {
                        renderer.drawLatchedFrameOnGlThread();
                    } else {
                        renderer.drawBackdropOnlyOnGlThread();
                    }
                    swapBuffersOnGlThread();
                }
                continue;
            }

            if (activeNow && isGenActive(activeGen)) {
                handlePendingFrame(activeGen);
            }
        }
    }

    private boolean isGenActive(int gen) {
        synchronized (stateLock) {
            return sessionActive && gen == sessionGen;
        }
    }

    private void handleWindowAttach(int activeGen, SurfaceHolder holder, int w, int h) {
        try {
            detachWindowSurfaceOnGlThread();
            if (!isGenActive(activeGen)) return;
            if (!ensureEglInitializedOnGlThread()) {
                renderer.notifyGlError("vav_gl_egl_init_failed");
                return;
            }
            EGLSurface ws = EGL14.eglCreateWindowSurface(eglDisplay, eglConfig, holder, EMPTY_ATTRIBS, 0);
            int createErr = EGL14.eglGetError();
            if (ws == null || ws == EGL14.EGL_NO_SURFACE || createErr != EGL14.EGL_SUCCESS) {
                renderer.notifyGlError("vav_gl_create_win_err=0x" + Integer.toHexString(createErr));
                return;
            }
            windowSurface = ws;
            currentAttachedHolder = holder;
            if (!makeCurrentOnGlThread(ws)) {
                int err = EGL14.eglGetError();
                if (err == EGL14.EGL_CONTEXT_LOST) {
                    recoverLostContextOnGlThread();
                    ws = EGL14.eglCreateWindowSurface(eglDisplay, eglConfig, holder, EMPTY_ATTRIBS, 0);
                    if (ws == null || ws == EGL14.EGL_NO_SURFACE || !makeCurrentOnGlThread(ws)) {
                        renderer.notifyGlError("vav_gl_recover_win_failed");
                        return;
                    }
                    windowSurface = ws;
                    currentAttachedHolder = holder;
                } else {
                    renderer.notifyGlError("vav_gl_makecurrent_err=0x" + Integer.toHexString(err));
                    return;
                }
            }

            boolean reused = glResourcesReady;
            if (!glResourcesReady) {
                renderer.initGlResourcesOnGlThread(renderer.appContext(), renderer.currentSession());
                glResourcesReady = true;
            }
            if (w > 0 && h > 0) {
                renderer.onViewportChanged(w, h);
            }

            boolean needNotifySt = false;
            SurfaceTexture st = renderer.surfaceTexture();
            if (st == null) {
                st = renderer.createSessionSurfaceTextureOnGlThread(cbHandler, reused);
                needNotifySt = (st != null);
            }
            synchronized (stateLock) {
                prewarmDone = true;
            }
            if (needNotifySt && isGenActive(activeGen)) {
                renderer.notifySurfaceTextureReady(st);
            }

            if (renderer.hasLatchedFrame()) {
                renderer.resetPacerForVisibleStart();
                renderer.drawLatchedFrameOnGlThread();
            } else {
                renderer.drawBackdropOnlyOnGlThread();
            }
            swapBuffersOnGlThread();
            synchronized (stateLock) {
                if (sessionActive && activeGen == sessionGen) {
                    windowSurfaceReady = true;
                    stateLock.notifyAll();
                }
            }
        } catch (Throwable t) {
            RearCameraHooks.logBoot("VavGlEngine winAttach err: " + t);
            renderer.notifyGlError("vav_gl_win_attach_err: " + t);
        }
    }

    private void attachRecorderOnGlThread(VavVideoRecorder rec) {
        detachEncoderOnGlThread("replace");
        recFboPending = false;
        activeRecorder = rec;
        ProbeSession sess = renderer.currentSession();
        if (sess != null) {
            sess.setRecordingActive(true);
        }
    }

    private void detachEncoderOnGlThread(String reason) {
        recFboPending = false;
        VavVideoRecorder rec = activeRecorder;
        activeRecorder = null;
        if (rec != null) {
            rec.stopAsync(reason);
        } else {
            ProbeSession sess = renderer.currentSession();
            if (sess != null) {
                sess.setRecordingActive(false);
            }
        }
    }

    private void completePendingEncoderReadbackOnGlThread() {
        if (!recFboPending) {
            return;
        }
        recFboPending = false;
        VavVideoRecorder rec = activeRecorder;
        if (rec == null || !rec.isActive()) {
            return;
        }
        ByteBuffer rb = rec.readbackBuffer();
        if (renderer.readbackEncoderFbo(rec.width(), rec.height(), rb)) {
            rec.submitRgbaFrame(rb, recFboPtsNs);
        }
    }

    private void handlePendingFrame(int activeGen) {
        try {
            if (windowSurface != EGL14.EGL_NO_SURFACE) {
                if (!makeCurrentOnGlThread(windowSurface)) {
                    int err = EGL14.eglGetError();
                    if (err == EGL14.EGL_CONTEXT_LOST) {
                        recoverLostContextOnGlThread();
                    }
                    return;
                }
                boolean shouldDraw = renderer.consumeQueuedFrameOnGlThread();
                if (!shouldDraw) {
                    completePendingEncoderReadbackOnGlThread();
                    return;
                }
                if (recFboPending) {
                    completePendingEncoderReadbackOnGlThread();
                }
                boolean didFuse = renderer.drawLatchedFrameOnGlThread();
                swapBuffersOnGlThread();

                boolean dispatchRecInit = false;
                ProbeSession sessForRec = null;
                synchronized (stateLock) {
                    if (sessionActive && activeGen == sessionGen
                            && recordVideoWanted && !recorderStartDispatched
                            && renderer.frameCount() >= 2L) {
                        sessForRec = renderer.currentSession();
                        if (sessForRec != null && sessForRec.isActive()) {
                            recorderStartDispatched = true;
                            dispatchRecInit = true;
                        }
                    }
                }
                if (dispatchRecInit) {
                    launchRecorderInit(activeGen, sessForRec);
                }

                VavVideoRecorder rec = activeRecorder;
                if (rec != null) {
                    long nowMs = SystemClock.uptimeMillis();
                    if (!isGenActive(activeGen)) {
                        detachEncoderOnGlThread("gen_inactive");
                    } else if (rec.isDurationExceeded(nowMs)) {
                        detachEncoderOnGlThread("max_duration");
                    } else if (!rec.isActive()) {
                        detachEncoderOnGlThread("encoder_stopped");
                    } else if (!recFboPending) {
                        long nowNs = System.nanoTime();
                        rec.notePreviewRender(nowNs);
                        if ((!didFuse || rec.isOverdue(nowNs)) && rec.shouldAcceptFrame(nowNs)) {
                            if (renderer.drawEncoderFrameToFbo(rec.width(), rec.height())) {
                                recFboPending = true;
                                recFboPtsNs = nowNs;
                            }
                        }
                    }
                }
            } else if (pbufferSurface != EGL14.EGL_NO_SURFACE && renderer.surfaceTexture() != null) {
                if (makeCurrentOnGlThread(pbufferSurface)) {
                    renderer.drainPreWindowFrameOnGlThread();
                    GLES20.glFlush();
                    EGL14.eglSwapBuffers(eglDisplay, pbufferSurface);
                }
            }
        } catch (Throwable t) {
            if (isGenActive(activeGen)) {
                RearCameraHooks.logBoot("VavGlEngine frame err: " + t);
            }
        }
    }

    private boolean ensureEglInitializedOnGlThread() {
        if (eglDisplay != EGL14.EGL_NO_DISPLAY && eglContext != EGL14.EGL_NO_CONTEXT) {
            return true;
        }
        eglDisplay = EGL14.eglGetDisplay(EGL14.EGL_DEFAULT_DISPLAY);
        if (eglDisplay == null || eglDisplay == EGL14.EGL_NO_DISPLAY) {
            eglDisplay = EGL14.EGL_NO_DISPLAY;
            return false;
        }
        int[] major = new int[1];
        int[] minor = new int[1];
        if (!EGL14.eglInitialize(eglDisplay, major, 0, minor, 0)) {
            eglDisplay = EGL14.EGL_NO_DISPLAY;
            return false;
        }
        boolean[] allowPbufferOut = new boolean[1];
        boolean[] isRgb565Out = new boolean[1];
        eglConfig = choosePrimaryConfig(eglDisplay, allowPbufferOut, isRgb565Out);
        if (eglConfig == null) {
            return false;
        }
        eglHasRgb565 = isRgb565Out[0];
        int[] ctxAttribs = new int[] { EGL14.EGL_CONTEXT_CLIENT_VERSION, 2, EGL14.EGL_NONE };
        eglContext = EGL14.eglCreateContext(eglDisplay, eglConfig, EGL14.EGL_NO_CONTEXT, ctxAttribs, 0);
        if (eglContext == null || eglContext == EGL14.EGL_NO_CONTEXT) {
            eglContext = EGL14.EGL_NO_CONTEXT;
            return false;
        }
        pbufferSurface = EGL14.EGL_NO_SURFACE;
        if (allowPbufferOut[0]) {
            int[] pbAttribs = new int[] { EGL14.EGL_WIDTH, 1, EGL14.EGL_HEIGHT, 1, EGL14.EGL_NONE };
            EGLSurface pb = EGL14.eglCreatePbufferSurface(eglDisplay, eglConfig, pbAttribs, 0);
            if (pb != null && pb != EGL14.EGL_NO_SURFACE && EGL14.eglGetError() == EGL14.EGL_SUCCESS) {
                pbufferSurface = pb;
            }
        }
        return true;
    }

    private static EGLConfig choosePrimaryConfig(EGLDisplay display,
                                                   boolean[] allowPbufferOut, boolean[] isRgb565Out) {
        int[][] specs = new int[][] {
                // 0: Window + Pbuffer RGB_565
                {
                        EGL14.EGL_SURFACE_TYPE, WINDOW_AND_PBUFFER,
                        EGL14.EGL_RED_SIZE, 5,
                        EGL14.EGL_GREEN_SIZE, 6,
                        EGL14.EGL_BLUE_SIZE, 5,
                        EGL14.EGL_ALPHA_SIZE, 0,
                        EGL14.EGL_DEPTH_SIZE, 0,
                        EGL14.EGL_STENCIL_SIZE, 0,
                        EGL14.EGL_RENDERABLE_TYPE, EGL14.EGL_OPENGL_ES2_BIT,
                        EGL14.EGL_NONE
                },
                // 1: Window + Pbuffer RGB_888
                {
                        EGL14.EGL_SURFACE_TYPE, WINDOW_AND_PBUFFER,
                        EGL14.EGL_RED_SIZE, 8,
                        EGL14.EGL_GREEN_SIZE, 8,
                        EGL14.EGL_BLUE_SIZE, 8,
                        EGL14.EGL_ALPHA_SIZE, 0,
                        EGL14.EGL_DEPTH_SIZE, 0,
                        EGL14.EGL_STENCIL_SIZE, 0,
                        EGL14.EGL_RENDERABLE_TYPE, EGL14.EGL_OPENGL_ES2_BIT,
                        EGL14.EGL_NONE
                },
                // 2: Window + Pbuffer RGBA_8888
                {
                        EGL14.EGL_SURFACE_TYPE, WINDOW_AND_PBUFFER,
                        EGL14.EGL_RED_SIZE, 8,
                        EGL14.EGL_GREEN_SIZE, 8,
                        EGL14.EGL_BLUE_SIZE, 8,
                        EGL14.EGL_ALPHA_SIZE, 8,
                        EGL14.EGL_DEPTH_SIZE, 0,
                        EGL14.EGL_STENCIL_SIZE, 0,
                        EGL14.EGL_RENDERABLE_TYPE, EGL14.EGL_OPENGL_ES2_BIT,
                        EGL14.EGL_NONE
                },
                // 3: Window-only RGB_565
                {
                        EGL14.EGL_SURFACE_TYPE, EGL14.EGL_WINDOW_BIT,
                        EGL14.EGL_RED_SIZE, 5,
                        EGL14.EGL_GREEN_SIZE, 6,
                        EGL14.EGL_BLUE_SIZE, 5,
                        EGL14.EGL_ALPHA_SIZE, 0,
                        EGL14.EGL_DEPTH_SIZE, 0,
                        EGL14.EGL_STENCIL_SIZE, 0,
                        EGL14.EGL_RENDERABLE_TYPE, EGL14.EGL_OPENGL_ES2_BIT,
                        EGL14.EGL_NONE
                },
                // 4: Window-only RGBA_8888
                {
                        EGL14.EGL_SURFACE_TYPE, EGL14.EGL_WINDOW_BIT,
                        EGL14.EGL_RED_SIZE, 8,
                        EGL14.EGL_GREEN_SIZE, 8,
                        EGL14.EGL_BLUE_SIZE, 8,
                        EGL14.EGL_ALPHA_SIZE, 8,
                        EGL14.EGL_DEPTH_SIZE, 0,
                        EGL14.EGL_STENCIL_SIZE, 0,
                        EGL14.EGL_RENDERABLE_TYPE, EGL14.EGL_OPENGL_ES2_BIT,
                        EGL14.EGL_NONE
                },
                // 5: Any ES2
                {
                        EGL14.EGL_RENDERABLE_TYPE, EGL14.EGL_OPENGL_ES2_BIT,
                        EGL14.EGL_NONE
                }
        };
        int[] numCfg = new int[1];
        EGLConfig[] configs = new EGLConfig[1];
        for (int i = 0; i < specs.length; i++) {
            if (EGL14.eglChooseConfig(display, specs[i], 0, configs, 0, 1, numCfg, 0)
                    && numCfg[0] > 0 && configs[0] != null) {
                allowPbufferOut[0] = (i <= 2);
                isRgb565Out[0] = (i == 0 || i == 3);
                return configs[0];
            }
        }
        return null;
    }

    private boolean makeCurrentOnGlThread(EGLSurface surface) {
        if (eglDisplay == EGL14.EGL_NO_DISPLAY || eglContext == EGL14.EGL_NO_CONTEXT
                || surface == null || surface == EGL14.EGL_NO_SURFACE) {
            return false;
        }
        if (currentSurface == surface && EGL14.eglGetCurrentContext().equals(eglContext)) {
            return true;
        }
        if (EGL14.eglMakeCurrent(eglDisplay, surface, surface, eglContext)) {
            currentSurface = surface;
            return true;
        }
        currentSurface = EGL14.EGL_NO_SURFACE;
        return false;
    }

    private boolean makeAnyContextCurrentOnGlThread() {
        if (windowSurface != EGL14.EGL_NO_SURFACE) {
            return makeCurrentOnGlThread(windowSurface);
        }
        if (pbufferSurface != EGL14.EGL_NO_SURFACE) {
            return makeCurrentOnGlThread(pbufferSurface);
        }
        return false;
    }

    private void unbindCurrentOnGlThread() {
        if (eglDisplay != EGL14.EGL_NO_DISPLAY) {
            EGL14.eglMakeCurrent(eglDisplay, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_CONTEXT);
        }
        currentSurface = EGL14.EGL_NO_SURFACE;
    }

    private void detachWindowSurfaceOnGlThread() {
        synchronized (stateLock) {
            windowSurfaceReady = false;
            stateLock.notifyAll();
        }
        if (windowSurface != EGL14.EGL_NO_SURFACE && eglDisplay != EGL14.EGL_NO_DISPLAY) {
            if (currentSurface == windowSurface) {
                unbindCurrentOnGlThread();
            }
            EGL14.eglDestroySurface(eglDisplay, windowSurface);
        }
        windowSurface = EGL14.EGL_NO_SURFACE;
        currentAttachedHolder = null;
    }

    private void swapBuffersOnGlThread() {
        if (eglDisplay == EGL14.EGL_NO_DISPLAY || windowSurface == EGL14.EGL_NO_SURFACE) {
            return;
        }
        if (!EGL14.eglSwapBuffers(eglDisplay, windowSurface)) {
            int err = EGL14.eglGetError();
            if (err == EGL14.EGL_CONTEXT_LOST) {
                recoverLostContextOnGlThread();
            }
        }
    }

    private void recoverLostContextOnGlThread() {
        detachEncoderOnGlThread("context_lost");
        recFboPending = false;
        glResourcesReady = false;
        renderer.onGlContextLost();
        detachWindowSurfaceOnGlThread();
        if (eglDisplay != EGL14.EGL_NO_DISPLAY) {
            unbindCurrentOnGlThread();
            if (pbufferSurface != EGL14.EGL_NO_SURFACE) {
                EGL14.eglDestroySurface(eglDisplay, pbufferSurface);
                pbufferSurface = EGL14.EGL_NO_SURFACE;
            }
            if (eglContext != EGL14.EGL_NO_CONTEXT) {
                EGL14.eglDestroyContext(eglDisplay, eglContext);
                eglContext = EGL14.EGL_NO_CONTEXT;
            }
            EGL14.eglTerminate(eglDisplay);
            eglDisplay = EGL14.EGL_NO_DISPLAY;
        }
        ensureEglInitializedOnGlThread();
    }
}
