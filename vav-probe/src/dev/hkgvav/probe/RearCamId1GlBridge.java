package dev.hkgvav.probe;

import android.content.Context;
import android.graphics.Color;
import android.graphics.PixelFormat;
import android.graphics.SurfaceTexture;
import android.graphics.Typeface;
import android.hardware.RearCamera;
import android.opengl.GLES11Ext;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.view.Gravity;
import android.view.ViewGroup;
import android.view.WindowManager;
import android.widget.FrameLayout;
import android.widget.TextView;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.util.Locale;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * OpenGL ES 2.0 SurfaceTexture + FBO readback bridge for RearCamera(1/2).
 */
public final class RearCamId1GlBridge {
    private static final int DEFAULT_OVERLAY_X = 140;
    private static final int DEFAULT_OVERLAY_Y = 0;
    private static final int DEFAULT_OVERLAY_W = 1140;
    private static final int DEFAULT_OVERLAY_H = 720;
    private static final int READ_W = 720;
    private static final int READ_H = 480;
    private static final int TYPE_REAR_CAMERA_OVERLAY = 2035;
    private static final long WATCHDOG_MS = 3500L;

    private static final String VS_SRC =
            "attribute vec2 aPos;\n"
            + "attribute vec2 aTex;\n"
            + "uniform mat4 uTexMatrix;\n"
            + "uniform float uFlipY;\n"
            + "varying vec2 vTex;\n"
            + "void main() {\n"
            + "  gl_Position = vec4(aPos, 0.0, 1.0);\n"
            + "  vec2 uv = vec2(aTex.x, uFlipY > 0.5 ? (1.0 - aTex.y) : aTex.y);\n"
            + "  vTex = (uTexMatrix * vec4(uv, 0.0, 1.0)).xy;\n"
            + "}\n";

    private static final String FS_SRC =
            "#extension GL_OES_EGL_image_external : require\n"
            + "precision mediump float;\n"
            + "uniform samplerExternalOES sTex;\n"
            + "varying vec2 vTex;\n"
            + "void main() {\n"
            + "  gl_FragColor = texture2D(sTex, vTex);\n"
            + "}\n";

    private static final float[] QUAD = {
            -1f, -1f, 0f, 0f,
             1f, -1f, 1f, 0f,
            -1f,  1f, 0f, 1f,
             1f,  1f, 1f, 1f
    };

    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final Object lock = new Object();

    private ProbeSession session;
    private WindowManager windowManager;
    private FrameLayout overlayRoot;
    private GLSurfaceView glView;
    private TextView hudView;
    private Runnable hudTicker;
    private volatile SurfaceTexture activeSurfaceTexture;
    private volatile boolean stopped;
    private volatile long availCount;
    private volatile boolean fallbackInvoked;

    public interface PreviewStarter {
        void onSurfaceTextureReady(RearCamera cam, SurfaceTexture st) throws Throwable;
    }

    public interface FallbackHandler {
        void onFallback(String reason);
    }

    public boolean start(final Context ctx, final RearCamera cam, final ProbeSession sess,
                         final ProbeSession.Config cfg,
                         int overlayX, int overlayY, int overlayW, int overlayH,
                         final PreviewStarter starter,
                         final FallbackHandler fallbackHandler) {
        if (ctx == null || cam == null || sess == null || starter == null) {
            return false;
        }
        final int ovX = overlayX >= 0 ? overlayX : DEFAULT_OVERLAY_X;
        final int ovY = overlayY >= 0 ? overlayY : DEFAULT_OVERLAY_Y;
        final int ovW = overlayW > 0 ? overlayW : DEFAULT_OVERLAY_W;
        final int ovH = overlayH > 0 ? overlayH : DEFAULT_OVERLAY_H;

        this.session = sess;
        this.stopped = false;
        this.availCount = 0L;
        this.fallbackInvoked = false;
        sess.updateCameraFormat(READ_W, READ_H, FrameEncoder.FORMAT_RGBA8888);
        sess.setActiveCallbackKind("rearcam_gl_fbo");

        mainHandler.post(new Runnable() {
            @Override
            public void run() {
                createGlOverlay(ctx, cam, sess, cfg, ovX, ovY, ovW, ovH, starter, fallbackHandler);
            }
        });
        return true;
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
        }, "vav-gl-fb");
        t.setDaemon(true);
        t.start();
    }

    private void createGlOverlay(Context ctx, final RearCamera cam, final ProbeSession sess,
                                 final ProbeSession.Config cfg,
                                 final int ovX, final int ovY, final int ovW, final int ovH,
                                 final PreviewStarter starter,
                                 final FallbackHandler fallbackHandler) {
        if (stopped) return;
        try {
            WindowManager wm = (WindowManager) ctx.getSystemService(Context.WINDOW_SERVICE);
            if (wm == null) {
                sess.addEvent("gl_overlay_wm_null");
                if (cfg.autoFallback) triggerFallbackAsync(fallbackHandler, "gl_wm_null");
                return;
            }

            FrameLayout root = new FrameLayout(ctx);
            root.setBackgroundColor(Color.BLACK);

            final GLSurfaceView gv = new GLSurfaceView(ctx);
            gv.setEGLContextClientVersion(2);
            gv.setZOrderMediaOverlay(true);
            final long intervalMs = Math.max(30L, 1000L / Math.max(1, cfg.targetFps));

            gv.setRenderer(new GLSurfaceView.Renderer() {
                private int prog;
                private int aPosLoc;
                private int aTexLoc;
                private int uMatLoc;
                private int uFlipLoc;
                private int uTexLoc;
                private int oesTexId;
                private int fboId;
                private int fboTexId;
                private SurfaceTexture st;
                private final float[] texMat = new float[16];
                private FloatBuffer quadBuf;
                private ByteBuffer readBuf;
                private byte[] rgbaBytes;
                private int viewW = ovW;
                private int viewH = ovH;
                private long lastCaptureMs;
                private volatile boolean hasNewFrame;
                private boolean hasEverReceivedFrame;

                @Override
                public void onSurfaceCreated(GL10 gl, EGLConfig config) {
                    try {
                        Matrix.setIdentityM(texMat, 0);
                        quadBuf = ByteBuffer.allocateDirect(QUAD.length * 4)
                                .order(ByteOrder.nativeOrder()).asFloatBuffer();
                        quadBuf.put(QUAD).position(0);
                        readBuf = ByteBuffer.allocateDirect(READ_W * READ_H * 4)
                                .order(ByteOrder.nativeOrder());
                        rgbaBytes = new byte[READ_W * READ_H * 4];

                        prog = buildProgram(VS_SRC, FS_SRC);
                        aPosLoc = GLES20.glGetAttribLocation(prog, "aPos");
                        aTexLoc = GLES20.glGetAttribLocation(prog, "aTex");
                        uMatLoc = GLES20.glGetUniformLocation(prog, "uTexMatrix");
                        uFlipLoc = GLES20.glGetUniformLocation(prog, "uFlipY");
                        uTexLoc = GLES20.glGetUniformLocation(prog, "sTex");

                        int[] t = new int[1];
                        GLES20.glGenTextures(1, t, 0);
                        oesTexId = t[0];
                        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, oesTexId);
                        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
                        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
                        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
                        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);

                        // Offscreen FBO for 720x480 readback (NPOT requires CLAMP_TO_EDGE on ES 2.0 Mali)
                        int[] ft = new int[1];
                        GLES20.glGenTextures(1, ft, 0);
                        fboTexId = ft[0];
                        GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, fboTexId);
                        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
                        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
                        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
                        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
                        GLES20.glTexImage2D(GLES20.GL_TEXTURE_2D, 0, GLES20.GL_RGBA, READ_W, READ_H, 0,
                                GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, null);

                        int[] fb = new int[1];
                        GLES20.glGenFramebuffers(1, fb, 0);
                        fboId = fb[0];
                        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, fboId);
                        GLES20.glFramebufferTexture2D(GLES20.GL_FRAMEBUFFER, GLES20.GL_COLOR_ATTACHMENT0,
                                GLES20.GL_TEXTURE_2D, fboTexId, 0);
                        int fbStatus = GLES20.glCheckFramebufferStatus(GLES20.GL_FRAMEBUFFER);
                        int glErr = GLES20.glGetError();
                        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);

                        sess.addEvent(String.format(Locale.US,
                                "gl_init renderer=%s ver=%s fbo=0x%x err=0x%x",
                                GLES20.glGetString(GLES20.GL_RENDERER),
                                GLES20.glGetString(GLES20.GL_VERSION),
                                fbStatus, glErr));

                        st = new SurfaceTexture(oesTexId);
                        activeSurfaceTexture = st;
                        st.setOnFrameAvailableListener(new SurfaceTexture.OnFrameAvailableListener() {
                            @Override
                            public void onFrameAvailable(SurfaceTexture surfaceTexture) {
                                long c = ++availCount;
                                if (c == 1L) {
                                    sess.addEvent("gl_first_frame_available");
                                }
                                hasNewFrame = true;
                                if (!stopped) gv.requestRender();
                            }
                        });
                        starter.onSurfaceTextureReady(cam, st);
                        sess.addEvent("gl_id1_preview_started");
                    } catch (Throwable err) {
                        sess.addEvent("gl_id1_init_err: " + err);
                        RearCameraHooks.logBoot("GL id1 init err: " + err);
                        sess.dumpLogcatNow("gl_init_err");
                        if (cfg.autoFallback) {
                            triggerFallbackAsync(fallbackHandler, "gl_init_err");
                        }
                    }
                }

                @Override
                public void onSurfaceChanged(GL10 gl, int width, int height) {
                    viewW = width > 0 ? width : ovW;
                    viewH = height > 0 ? height : ovH;
                }

                @Override
                public void onDrawFrame(GL10 gl) {
                    if (stopped || st == null) return;
                    boolean consume = hasNewFrame;
                    if (consume) {
                        hasNewFrame = false;
                        try {
                            st.updateTexImage();
                            st.getTransformMatrix(texMat);
                            hasEverReceivedFrame = true;
                        } catch (Throwable ignored) {
                            return;
                        }
                    }

                    if (!hasEverReceivedFrame) {
                        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
                        GLES20.glViewport(0, 0, viewW, viewH);
                        GLES20.glClearColor(0f, 0f, 0f, 1f);
                        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
                        return;
                    }

                    // 1) Draw live video to display
                    GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
                    GLES20.glViewport(0, 0, viewW, viewH);
                    drawQuad(0f);

                    // 2) Throttled readback via 720x480 FBO (only on newly arrived camera frames)
                    long now = SystemClock.uptimeMillis();
                    if (consume && (now - lastCaptureMs >= intervalMs) && sess.isActive()) {
                        lastCaptureMs = now;
                        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, fboId);
                        GLES20.glViewport(0, 0, READ_W, READ_H);
                        drawQuad(1f);
                        readBuf.position(0);
                        GLES20.glReadPixels(0, 0, READ_W, READ_H, GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, readBuf);
                        readBuf.position(0);
                        readBuf.get(rgbaBytes);
                        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
                        sess.onRgbaFrame(rgbaBytes, READ_W, READ_H);
                    }
                }

                private void drawQuad(float flipY) {
                    GLES20.glUseProgram(prog);
                    GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
                    GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, oesTexId);
                    GLES20.glUniform1i(uTexLoc, 0);
                    GLES20.glUniform1f(uFlipLoc, flipY);
                    GLES20.glUniformMatrix4fv(uMatLoc, 1, false, texMat, 0);

                    quadBuf.position(0);
                    GLES20.glEnableVertexAttribArray(aPosLoc);
                    GLES20.glVertexAttribPointer(aPosLoc, 2, GLES20.GL_FLOAT, false, 16, quadBuf);
                    quadBuf.position(2);
                    GLES20.glEnableVertexAttribArray(aTexLoc);
                    GLES20.glVertexAttribPointer(aTexLoc, 2, GLES20.GL_FLOAT, false, 16, quadBuf);
                    GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
                }
            });
            gv.setRenderMode(GLSurfaceView.RENDERMODE_WHEN_DIRTY);
            root.addView(gv, new FrameLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.MATCH_PARENT));

            if (cfg.showHudBadge) {
                TextView tv = new TextView(ctx);
                tv.setBackgroundColor(0xAA000000);
                tv.setTextColor(0xFF38BDF8);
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
                lp.type = WindowManager.LayoutParams.TYPE_SYSTEM_OVERLAY;
                wm.addView(root, lp);
            }

            synchronized (lock) {
                this.windowManager = wm;
                this.overlayRoot = root;
                this.glView = gv;
            }
            sess.addEvent("gl_overlay_added " + ovW + "x" + ovH + "@" + ovX + "," + ovY + " ty=" + lp.type);

            if (cfg.showHudBadge && hudView != null) {
                startHudTicker();
            }

            Thread watchdog = new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        Thread.sleep(WATCHDOG_MS);
                    } catch (InterruptedException ignored) {
                        return;
                    }
                    if (stopped || !sess.isActive() || sess.rxFrames() > 0) return;
                    sess.dumpLogcatNow("gl_zero_frames_3500ms");
                    sess.addEvent("gl_watchdog_0frames avail=" + availCount);
                    RearCameraHooks.logBoot("GL watchdog 0 frames after 3.5s avail=" + availCount);
                    if (cfg.autoFallback) {
                        triggerFallbackAsync(fallbackHandler, "gl_zero_frames_3500ms");
                    }
                }
            }, "vav-gl-wd");
            watchdog.setDaemon(true);
            watchdog.start();
        } catch (Throwable t) {
            sess.addEvent("gl_overlay_err: " + t);
            RearCameraHooks.logBoot("GL overlay err: " + t);
            sess.dumpLogcatNow("gl_overlay_err");
            if (cfg.autoFallback) {
                triggerFallbackAsync(fallbackHandler, "gl_overlay_err");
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

    private static int buildProgram(String vs, String fs) {
        int v = compileShader(GLES20.GL_VERTEX_SHADER, vs);
        int f = compileShader(GLES20.GL_FRAGMENT_SHADER, fs);
        int p = GLES20.glCreateProgram();
        GLES20.glAttachShader(p, v);
        GLES20.glAttachShader(p, f);
        GLES20.glLinkProgram(p);
        return p;
    }

    private static int compileShader(int type, String src) {
        int s = GLES20.glCreateShader(type);
        GLES20.glShaderSource(s, src);
        GLES20.glCompileShader(s);
        return s;
    }

    public void stop() {
        final WindowManager wm;
        final FrameLayout root;
        final GLSurfaceView gv;
        final SurfaceTexture st;
        final Runnable ticker;
        synchronized (lock) {
            if (stopped) return;
            stopped = true;
            wm = windowManager;
            windowManager = null;
            root = overlayRoot;
            overlayRoot = null;
            gv = glView;
            glView = null;
            st = activeSurfaceTexture;
            activeSurfaceTexture = null;
            ticker = hudTicker;
            hudTicker = null;
            hudView = null;
            session = null;
        }
        if (ticker != null) {
            mainHandler.removeCallbacks(ticker);
        }
        if (gv != null) {
            try { gv.onPause(); } catch (Throwable ignored) {}
        }
        if (st != null) {
            try { st.setOnFrameAvailableListener(null); } catch (Throwable ignored) {}
            try { st.release(); } catch (Throwable ignored) {}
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
